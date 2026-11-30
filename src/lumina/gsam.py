"""Local, version-pinned GroundingDINO and HQ-SAM for BUMBLE replay."""

import ast
import hashlib
import json
import os
import subprocess
import sys

import cv2
import numpy as np

from .bumble_prompts import COMMIT


WRAPPER = "bumble/tiago/prompters/wrappers.py"
QUERIES = {
    "selection": ("all objects", "all objects and floor"),
    "scene": ("all objects",),
    "buttons": ("buttons",),
}


class NoMasks(ValueError):
    pass


def verify_assets(root, config):
    assets = root / config["asset_directory"]
    evidence = {}
    errors = []
    for name, spec in config["assets"].items():
        path = assets / name
        if not path.is_file():
            errors.append(f"missing {name}")
            continue
        sha = hashlib.sha256()
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                sha.update(chunk)
        digest = sha.hexdigest()
        if spec["sha256"] != digest:
            errors.append(f"SHA256 mismatch for {name}")
        evidence[name] = digest
    return assets, evidence, errors


def verify_source(root, config):
    checkout = root / config["checkout"]
    if not (checkout / ".git").exists():
        raise ValueError("missing pinned Grounded-SAM checkout")

    def git(*args):
        result = subprocess.run(["git", "-C", str(checkout), "-c", f"core.excludesFile={root / '.gitignore'}",
                                 *args], capture_output=True, text=True,
                                env={**os.environ, "GIT_NO_LAZY_FETCH": "1", "GIT_OPTIONAL_LOCKS": "0"})
        if result.returncode:
            raise ValueError(f"Grounded-SAM checkout check failed: {result.stderr.strip()}")
        return result.stdout.strip()

    if git("rev-parse", "HEAD") != config["commit"]:
        raise ValueError("Grounded-SAM checkout commit differs from the lock")
    for directory, expected in config["trees"].items():
        if git("rev-parse", f"HEAD:{directory}") != expected or not (checkout / directory).is_dir():
            raise ValueError(f"missing or unexpected Grounded-SAM tree: {directory}")
    if git("status", "--porcelain", "--untracked-files=normal", "--", *config["trees"]):
        raise ValueError("Grounded-SAM source trees contain local changes")
    return checkout


def _wrapper_helpers(root, transforms, image):
    lock = json.loads((root / "references/bumble/source-lock.json").read_bytes())
    digest = next(item["sha256"] for item in lock["files"] if item["path"] == WRAPPER)
    source = (root / "third_party/bumble" / WRAPPER).read_bytes()
    if lock["commit"] != COMMIT or hashlib.sha256(source).hexdigest() != digest:
        raise ValueError("pinned BUMBLE GSAM wrapper changed")
    original = next(node for node in ast.parse(source).body
                    if isinstance(node, ast.ClassDef) and node.name == "GroundedSamWrapper")
    names = {"transform", "split_connected_components", "combine_masks"}
    methods = [node for node in original.body if isinstance(node, ast.FunctionDef) and node.name in names]
    if {method.name for method in methods} != names:
        raise ValueError("pinned BUMBLE GSAM helper is missing")
    bindings = {"np": np, "cv2": cv2, "T": transforms, "Image": image}
    exec(compile(ast.Module(body=methods, type_ignores=[]), WRAPPER, "exec"), bindings)
    return type("GsamPreprocessing", (), {name: bindings[name] for name in names}), digest


class BumbleGsam:
    def __init__(self, root, evidence, dino_device, *, sam_device="cuda"):
        config = json.loads((root / "configs/gsam.json").read_bytes())
        assets, digests, errors = verify_assets(root, config)
        evidence.update(source_commit=config["source"]["commit"], asset_sha256=digests,
                        dino_device=dino_device, sam_device=sam_device, queries=[])
        try:
            checkout = verify_source(root, config["source"])
        except ValueError as error:
            errors.append(str(error))
        if errors:
            raise ValueError("GSAM assets unavailable: " + "; ".join(errors))

        # Prevent Transformers from filling any missing cache files over the network.
        os.environ["HF_HUB_OFFLINE"] = "1"
        os.environ["TRANSFORMERS_OFFLINE"] = "1"
        os.environ["USE_TF"] = "0"  # GroundingDINO uses the PyTorch backend.
        os.environ["HF_HOME"] = str(root / ".cache/gsam-hf")
        os.environ["HF_HUB_CACHE"] = str(root / ".cache/gsam-hf/hub")
        os.environ.pop("TRANSFORMERS_CACHE", None)
        sys.path[:0] = [str(checkout / "GroundingDINO"), str(checkout / "segment_anything")]
        import torch
        from PIL import Image
        from groundingdino.datasets import transforms
        from groundingdino.models import build_model
        from groundingdino.util import box_ops
        from groundingdino.util.inference import predict
        from groundingdino.util.misc import clean_state_dict
        from groundingdino.util.slconfig import SLConfig
        if "cuda" in (dino_device, sam_device) and not torch.cuda.is_available():
            raise RuntimeError("the selected GSAM devices require the project CUDA runtime")
        if dino_device == "cuda":
            from groundingdino import _C
            if not hasattr(_C, "ms_deform_attn_forward"):
                raise RuntimeError("GroundingDINO CUDA extension is unavailable")

        helpers, digest = _wrapper_helpers(root, transforms, Image)

        class Preprocessing(helpers):
            def split_connected_components(self, masks):
                split = super().split_connected_components(masks)
                if not len(split):
                    raise NoMasks()
                if len(split) > 255:
                    raise ValueError("GSAM returned more components than its uint8 mask can represent")
                return split

        self.preprocess = Preprocessing()
        self.torch, self.predict, self.box_ops = torch, predict, box_ops
        self.dino_device = dino_device
        self.sam_device = sam_device
        config_path = assets / "GroundingDINO_SwinB.cfg.py"
        values = {}
        for entry in ast.parse(config_path.read_bytes()).body:
            if not isinstance(entry, ast.Assign) or len(entry.targets) != 1 or not isinstance(entry.targets[0], ast.Name):
                raise ValueError("expected literal assignments in the pinned Swin-B config")
            values[entry.targets[0].id] = ast.literal_eval(entry.value)
        if values.get("backbone") != "swin_B_384_22k" or values.get("text_encoder_type") != "bert-base-uncased":
            raise ValueError("unexpected backbone or language encoder in the Swin-B config")
        args = SLConfig(values)
        args.device = dino_device
        args.bert_base_uncased_path = str(assets / "bert-base-uncased")
        self.dino = build_model(args)
        checkpoint = torch.load(assets / "groundingdino_swinb_cogcoor.pth", map_location="cpu", weights_only=True)
        state = self.dino.load_state_dict(clean_state_dict(checkpoint["model"]), strict=False)
        evidence.update(torch=torch.__version__, bumble_wrapper_sha256=digest,
                        dino_missing_keys=state.missing_keys, dino_unexpected_keys=state.unexpected_keys)
        self.dino.to(dino_device).eval()
        if sam_device is None:
            return
        from segment_anything import SamPredictor, build_sam_hq_vit_b

        sam = build_sam_hq_vit_b()
        # The upstream checkpoint was saved with CUDA tensor locations.
        sam.load_state_dict(torch.load(assets / "sam_hq_vit_b.pth", map_location="cpu", weights_only=True))
        self.sam = SamPredictor(sam.to(sam_device).eval())

    def segment(self, rgb, query):
        source, image = self.preprocess.transform(rgb)
        boxes, _, _ = self.predict(self.dino, image, caption=query + ".", box_threshold=0.3,
                                   text_threshold=0.25, device=self.dino_device)
        if not len(boxes):
            return np.zeros(rgb.shape[:2], dtype=np.uint8)
        source = np.asarray(source)
        height, width = source.shape[:2]
        pixels = self.box_ops.box_cxcywh_to_xyxy(boxes) * boxes.new_tensor([width, height, width, height])
        self.sam.set_image(source)
        transformed = self.sam.transform.apply_boxes_torch(pixels, (height, width)).to(self.sam_device)
        masks, _, _ = self.sam.predict_torch(point_coords=None, point_labels=None, boxes=transformed,
                                             multimask_output=False)
        try:
            combined = self.preprocess.combine_masks(masks)
        except NoMasks:
            return np.zeros((height, width), dtype=np.uint8)
        final = np.zeros_like(combined)
        kept = 0
        for label, area in enumerate(np.bincount(combined.ravel())[1:], start=1):
            if area >= 200:
                kept += 1
                final[combined == label] = kept
        return final


def segment_frame(rgb, kind, segment, attempts):
    for query in QUERIES[kind]:
        attempt = {"query": query}
        attempts.append(attempt)
        instances = np.asarray(segment(rgb, query))
        if instances.dtype != np.uint8 or instances.shape != rgb.shape[:2]:
            raise ValueError("GSAM mask must be uint8 on the frozen RGB grid")
        count = len(np.unique(instances[instances != 0]))
        attempt["instance_count"] = count
        if count:
            return instances
    if kind == "selection":
        raise ValueError("GSAM found no objects after both selection queries")
    return instances
