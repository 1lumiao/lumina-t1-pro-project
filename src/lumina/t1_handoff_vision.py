"""Run the pinned EfficientTAM-S and its live handoff initializers."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from functools import partial
import hashlib
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from .t1_handoff_prompts import BAG_QUERY, HANDOFF_QUERIES, Detection, find_bag_pair, find_forearm, find_helper


CONFIG = 'configs/efficienttam/efficienttam_s_512x512.yaml'
CHECKPOINT_SHA256 = '67b5840012737ed2c94a4cb8787c5c1b27b3a946045d2e602e65ef77230b6085'
OBJECTS = ('bag', 'forearm', 'handle', 'helper_hand')


def chunked_deformable_attention(value, shapes, locations, weights):
    """Accumulate the same per-level samples without materializing all queries and levels."""
    from torch.nn.functional import grid_sample

    batch, _, heads, channels = value.shape
    shapes = shapes.tolist()
    chunks = value.split([height * width for height, width in shapes], dim=1)
    levels = [values.flatten(2).transpose(1, 2).reshape(batch * heads, channels, height, width)
              for values, (height, width) in zip(chunks, shapes, strict=True)]
    queries, points = locations.shape[1], locations.shape[-2]
    result = value.new_empty((batch, queries, heads * channels))
    for start in range(0, queries, 1024):
        end = min(start + 1024, queries)
        length = end - start
        combined = value.new_zeros((batch * heads, channels, length))
        for level, pixels in enumerate(levels):
            grid = locations[:, start:end, :, level].transpose(1, 2).flatten(0, 1)
            sample = grid_sample(pixels, 2 * grid - 1, mode='bilinear', padding_mode='zeros', align_corners=False)
            coefficient = weights[:, start:end, :, level].transpose(1, 2).reshape(
                batch * heads, 1, length, points)
            combined.add_((sample * coefficient).sum(-1))
        result[:, start:end] = combined.reshape(batch, heads * channels, length).transpose(1, 2)
    return result


def cache_grounding_text(model, captions, normalize, make_masks):
    """Bake the original encoder's exact features for the fixed handoff captions."""
    import torch

    class EncodedCaptions(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.features = {}

        def forward(self, input_ids, **_):
            if input_ids.shape[0] != 1:
                raise ValueError('GroundingDINO 交接定位一次使用一条提示词')
            key = tuple(input_ids[0].tolist())
            name = self.features.get(key)
            if name is None:
                raise ValueError('GroundingDINO 交接定位收到未编码的提示词')
            return {'last_hidden_state': getattr(self, name)}

    encoder = EncodedCaptions()
    with torch.inference_mode():
        for index, caption in enumerate(captions):
            tokens = model.tokenizer([normalize(caption)], padding='longest', return_tensors='pt')
            if tokens.input_ids.shape[1] > model.max_text_len:
                raise ValueError('GroundingDINO 交接提示词超过编码长度')
            key = tuple(tokens.input_ids[0].tolist())
            if model.sub_sentence_present:
                masks, positions, _ = make_masks(tokens, model.specical_tokens, model.tokenizer)
                tokens = {**tokens, 'attention_mask': masks, 'position_ids': positions}
            feature = model.bert(**tokens)['last_hidden_state']
            name = f'caption_{index}'
            encoder.register_buffer(name, feature, persistent=False)
            encoder.features[key] = name
    model.bert = encoder


class GroundingDetector:
    def __init__(self, source, assets, device, image_size=800, *, half=False):
        sys.path.insert(0, str(source))
        import torch
        from groundingdino.datasets import transforms
        from groundingdino.models import build_model
        from groundingdino.models.GroundingDINO import ms_deform_attn
        from groundingdino.models.GroundingDINO.bertwarper import generate_masks_with_special_tokens_and_transfer_map
        from groundingdino.util import box_ops
        from groundingdino.util import get_tokenlizer
        from groundingdino.util.inference import predict, preprocess_caption
        from groundingdino.util.misc import clean_state_dict
        from groundingdino.util.slconfig import SLConfig
        from transformers import BertConfig, BertModel
        from transformers.modeling_utils import no_init_weights

        class TorchAttention:
            @staticmethod
            def apply(value, shapes, starts, locations, weights, step):
                return chunked_deformable_attention(value, shapes, locations, weights)

        ms_deform_attn.MultiScaleDeformableAttnFunction = TorchAttention
        ms_deform_attn.multi_scale_deformable_attn_pytorch = chunked_deformable_attention
        args = SLConfig.fromfile(str(assets / 'GroundingDINO_SwinB.cfg.py'))
        args.device = 'cpu'
        args.use_checkpoint = False
        args.use_transformer_ckpt = False
        args.bert_base_uncased_path = str(assets / 'bert-base-uncased')
        if not Path(args.bert_base_uncased_path).is_dir():
            raise ValueError('板端缺少本地 GroundingDINO 文本编码器')
        # The complete checkpoint includes the detection and BERT parameters.
        # Build their shapes without touching random weights or loading a second BERT checkpoint.
        original_bert = get_tokenlizer.get_pretrained_language_model
        bert_config = BertConfig.from_pretrained(args.bert_base_uncased_path)
        get_tokenlizer.get_pretrained_language_model = lambda *_: BertModel(bert_config)
        try:
            with no_init_weights():
                self.model = build_model(args)
        finally:
            get_tokenlizer.get_pretrained_language_model = original_bert
        checkpoint = torch.load(assets / 'groundingdino_swinb_cogcoor.pth',
                                map_location='cpu', weights_only=True, mmap=True)
        state = self.model.load_state_dict(clean_state_dict(checkpoint['model']), strict=False, assign=True)
        if state.missing_keys:
            raise ValueError(f'GroundingDINO 权重缺项：{state.missing_keys}')
        del checkpoint
        self.model.eval()
        cache_grounding_text(self.model, HANDOFF_QUERIES, preprocess_caption,
                             generate_masks_with_special_tokens_and_transfer_map)
        self.model.to(device=device, dtype=torch.float16 if half else None).eval()
        self.inference_context = nullcontext
        if half:
            self.inference_context = partial(torch.autocast, 'cuda', dtype=torch.float16, cache_enabled=False)
            # The pinned decoder explicitly disables autocast inside its feed-forward network.
            for layer in self.model.transformer.decoder.layers:
                layer.linear1.register_forward_pre_hook(self.match_linear_input)
        self.device, self.predict, self.box_ops = device, predict, box_ops
        max_size = round(image_size * 1333 / 800)
        self.transform = transforms.Compose([transforms.RandomResize([image_size], max_size=max_size), transforms.ToTensor(),
            transforms.Normalize([.485, .456, .406], [.229, .224, .225])])

    @staticmethod
    def match_linear_input(module, inputs):
        return (inputs[0].to(dtype=module.weight.dtype),)

    def __call__(self, frame, query, threshold, region=None):
        height, width = frame.shape[:2]
        x1, y1, x2, y2 = region or (0, 0, width, height)
        image, _ = self.transform(Image.fromarray(frame[y1:y2, x1:x2]), None)
        with self.inference_context():
            boxes, scores, phrases = self.predict(self.model, image, caption=query, box_threshold=threshold,
                                                  text_threshold=.18, device=self.device)
        pixels = self.box_ops.box_cxcywh_to_xyxy(boxes) * boxes.new_tensor([x2 - x1, y2 - y1] * 2)
        pixels += boxes.new_tensor([x1, y1, x1, y1])
        pixels = np.clip(pixels.cpu().numpy(), [x1, y1, x1, y1], [x2 - 1, y2 - 1, x2 - 1, y2 - 1])
        return [Detection(tuple(box), float(score), phrase) for box, score, phrase in
                zip(pixels.tolist(), scores.tolist(), phrases, strict=True)]


class HandLandmarks:
    def __init__(self, path):
        import mediapipe as mp

        self.mp = mp
        self.last_ms = 0
        options = mp.tasks.vision.HandLandmarkerOptions(
            base_options=mp.tasks.BaseOptions(model_asset_path=str(path)),
            running_mode=mp.tasks.vision.RunningMode.VIDEO, num_hands=3,
            min_hand_detection_confidence=.30, min_hand_presence_confidence=.30, min_tracking_confidence=.40)
        self.detector = mp.tasks.vision.HandLandmarker.create_from_options(options)

    def __call__(self, frame, stamp_ns):
        left, top, right, bottom = 30, 160, 485, 480
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB,
                              data=np.ascontiguousarray(frame[top:bottom, left:right]))
        self.last_ms = max(self.last_ms + 1, stamp_ns // 1_000_000)
        detected = self.detector.detect_for_video(image, self.last_ms)
        return [[[left + point.x * (right - left), top + point.y * (bottom - top)] for point in hand]
                for hand in detected.hand_landmarks]


class HandoffVision:
    def __init__(self, checkout, checkpoint, dino_source, dino_assets, hand_weights, *,
                 device, grounding_device=None, grounding_size=800, grounding_half=False):
        sys.path.insert(0, str(checkout))
        import torch
        from efficient_track_anything.build_efficienttam import build_efficienttam_video_predictor

        with checkpoint.open('rb') as stream:
            digest = hashlib.sha256()
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        if digest.hexdigest() != CHECKPOINT_SHA256:
            raise ValueError('EfficientTAM-S 权重与已验证版本不符')
        self.torch = torch
        self.device = device
        grounding_device = grounding_device or device
        self.detector = GroundingDetector(dino_source, dino_assets, grounding_device, grounding_size,
                                          half=grounding_half)
        self.predictor = build_efficienttam_video_predictor(
            CONFIG, str(checkpoint), device=device, apply_postprocessing=False,
            hydra_overrides_extra=['++model.compile_image_encoder=false'])
        self.hands = HandLandmarks(hand_weights)
        self.prompt_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='handoff-grounding')
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        if grounding_device.startswith('cuda'):
            self.prompt_worker.submit(self.detector, blank, BAG_QUERY, .25).result()
        self.mean = torch.tensor([.485, .456, .406])[:, None, None]
        self.std = torch.tensor([.229, .224, .225])[:, None, None]
        self.autocast = device.startswith('cuda') and torch.cuda.is_bf16_supported()
        self.memory_frames = max(self.predictor.max_obj_ptrs_in_encoder,
                                 self.predictor.num_maskmem * self.predictor.memory_temporal_stride_for_eval)
        self.warm_tracking()

    def inference_context(self):
        if self.autocast:
            return self.torch.autocast(device_type='cuda', dtype=self.torch.bfloat16)
        return nullcontext()

    def warm_tracking(self):
        size = self.predictor.image_size
        with self.torch.inference_mode(), self.inference_context():
            pixels = self.torch.zeros((1, 3, size, size), device=self.device)
            self.predictor.forward_image(pixels)

    def start(self, *, track_bag=False):
        return HandoffTrack(self, track_bag=track_bag)

    def close(self):
        self.prompt_worker.shutdown(cancel_futures=True)
        self.hands.detector.close()


class HandoffTrack:
    def __init__(self, vision, *, track_bag=False):
        self.vision = vision
        self.track_bag = track_bag
        self.state = None
        self.boxes = {}
        self.index = 0
        self.helper_checked = False
        self.empty = np.zeros((480, 640), dtype=bool)
        self.pending = None
        self.last_seed_index = -4
        self.grounding_updates = 0
        self.grounding_capture_ns = None

    def seed_boxes(self, rgb, hands, existing):
        detector = self.vision.detector
        found = {}
        if not self.track_bag and 'handle' not in existing and (pair := find_bag_pair(detector, rgb, hands)):
            # The bag locates the handle during initialization. Once the
            # handle has a prompt, the validated rule reads the handle mask.
            found['handle'] = pair[1].box
        if 'forearm' not in existing and (arm := find_forearm(detector, rgb)):
            found['forearm'] = arm.box
        arm_box = found.get('forearm', existing.get('forearm'))
        if self.track_bag and 'bag' not in existing and arm_box:
            if pair := find_bag_pair(detector, rgb, hands, support_box=arm_box):
                found['bag'], found['handle'] = pair[0].box, pair[1].box
        checked = bool(arm_box and 'helper_hand' not in existing)
        if checked:
            if helper := find_helper(detector, rgb, arm_box):
                found['helper_hand'] = helper.box
        return found, checked

    def tensor(self, image):
        vision = self.vision
        size = vision.predictor.image_size
        resized = np.asarray(image.resize((size, size)), dtype=np.float32)
        rgb = vision.torch.from_numpy(resized).permute(2, 0, 1) / 255
        return (rgb - vision.mean) / vision.std

    def __call__(self, rgb, stamp_ns):
        if rgb.shape != (480, 640, 3):
            raise ValueError('右目分辨率与挂稳判据使用的 640×480 画幅不符')
        hands = self.vision.hands(rgb, stamp_ns)
        index = self.index
        self.index += 1
        found = {}
        if self.pending and self.pending[0].done():
            job, seed_index, seed_pixels, seed_stamp = self.pending
            found, checked = job.result()
            self.grounding_updates += 1
            self.grounding_capture_ns = seed_stamp
            self.helper_checked |= checked
            self.boxes.update(found)
            self.pending = None
        expected_objects = len(OBJECTS) if self.track_bag else len(OBJECTS) - 1
        if self.pending is None and len(self.boxes) < expected_objects and index - self.last_seed_index >= 4:
            job = self.vision.prompt_worker.submit(self.seed_boxes, rgb, hands, self.boxes.copy())
            self.pending = job, index, rgb, stamp_ns
            self.last_seed_index = index
        masks = dict.fromkeys(OBJECTS, self.empty)
        if self.state is None and not found:
            return hands, masks, self.helper_checked
        model, torch = self.vision.predictor, self.vision.torch
        image = Image.fromarray(rgb)
        with torch.inference_mode(), self.vision.inference_context():
            if self.state is None:
                # The pinned vendor public initializer accepts a JPEG directory.
                # Only the first image goes through it. Later frames are passed in memory.
                with TemporaryDirectory(prefix='t1-handoff-') as directory:
                    Image.fromarray(seed_pixels).save(Path(directory) / '0.jpg', quality=97)
                    self.state = model.init_state(directory, offload_video_to_cpu=True)
                self.state['cached_features'].clear()
            frames = {index: self.tensor(image)}
            if found:
                frames[seed_index] = self.tensor(Image.fromarray(seed_pixels))
            self.state['images'] = frames
            self.state['num_frames'] = index + 1
            for name, box in found.items():
                model.add_new_points_or_box(self.state, frame_idx=seed_index, obj_id=name,
                                            box=np.asarray(box, dtype=np.float32))
            _, ids, logits = next(model.propagate_in_video(self.state, start_frame_idx=index,
                                                           max_frame_num_to_track=0))
            masks.update(zip(ids, (logits[:, 0] > 0).cpu().numpy(), strict=True))
            oldest = index - self.vision.memory_frames
            if oldest >= 0:
                for obj in self.state['output_dict_per_obj'].values():
                    obj['non_cond_frame_outputs'].pop(oldest, None)
                for tracked in self.state['frames_tracked_per_obj'].values():
                    tracked.pop(oldest, None)
        return hands, masks, self.helper_checked
