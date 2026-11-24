"""Serve the published InternVLA-N1 System 2 pixel planner on localhost."""

import argparse
from base64 import b64decode
from http.server import BaseHTTPRequestHandler, HTTPServer
from io import BytesIO
import json
from pathlib import Path
import re
import time

import numpy as np
from PIL import Image


# Pixel prompting and image history from InternNav's InternVLAN1Net.s2_step.
PROMPT = (
    "You are an autonomous navigation assistant. Your task is to {instruction} "
    "Where should you go next to stay on track? Please output the next waypoint's coordinates in the image. "
    "Please output STOP when you have successfully completed the task."
)
IMAGE_SIZE = 384
HISTORY_SIZE = 8
ACTION_NAMES = {"STOP": "stop", "↑": "forward", "←": "left", "→": "right", "↓": "look_down"}


def decode_selection(text, width, height):
    coordinates = re.findall(r"-?\d+", text)
    if len(coordinates) == 2:
        u, v = map(int, coordinates)
        if 0 <= u < width and 0 <= v < height:
            return {"action": "pixel", "pixel_uv": [u, v]}
    elif not coordinates:
        actions = re.findall(r"\bSTOP\b|[↑←→↓]", text)
        if actions:
            first = actions[0]
            count = next((i for i, action in enumerate(actions) if action != first), len(actions))
            return {"action": ACTION_NAMES[first], "action_count": count}
    return {"action": "invalid"}


class System2:
    def __init__(self, weights, precision):
        import torch
        from transformers import AutoProcessor, BitsAndBytesConfig, Qwen2_5_VLForConditionalGeneration

        self.torch = torch
        self.precision = precision
        quantization = None
        if precision == "nf4":
            quantization = BitsAndBytesConfig(
                load_in_4bit=True, bnb_4bit_quant_type="nf4", bnb_4bit_compute_dtype=torch.bfloat16,
                bnb_4bit_use_double_quant=True, llm_int8_skip_modules=["visual", "lm_head"],
            )
        self.processor = AutoProcessor.from_pretrained(weights, local_files_only=True, use_fast=False)
        self.processor.tokenizer.padding_side = "left"
        self.model = Qwen2_5_VLForConditionalGeneration.from_pretrained(
            weights, dtype=torch.bfloat16, device_map={"": 0}, quantization_config=quantization,
            local_files_only=True, attn_implementation="sdpa",
        ).eval()
        self.reset("")

    def reset(self, instruction):
        self.instruction = instruction
        self.history = []
        self.messages = []
        self.context_images = []
        self.last_output = ""

    def select(self, image, observation_id, look_down):
        current = (observation_id, image)
        if look_down:
            self.messages.append({"role": "assistant", "content": [{"type": "text", "text": self.last_output}]})
            self.context_images.append(current)
            content = [{"type": "text", "text": "you can see "}, {"type": "image", "image": image}]
        else:
            image = image.resize((IMAGE_SIZE, IMAGE_SIZE))
            current = (observation_id, image)
            content = [{"type": "text", "text": PROMPT.format(instruction=self.instruction)}]
            self.context_images = []
            if self.history:
                previous = np.unique(np.linspace(0, len(self.history) - 1, HISTORY_SIZE, dtype=np.int32))
                self.context_images = [self.history[i] for i in previous]
                content.append({"type": "text", "text": " These are your historical observations: "})
                content.extend({"type": "image", "image": frame} for _, frame in self.context_images)
            self.context_images.append(current)
            self.history.append(current)
            self.messages = []
            content.extend([{"type": "text", "text": " you can see "}, {"type": "image", "image": image}])
        self.messages.append({"role": "user", "content": content})
        text = self.processor.apply_chat_template(self.messages, tokenize=False, add_generation_prompt=True)
        inputs = self.processor(
            text=[text], images=[frame for _, frame in self.context_images], return_tensors="pt",
        ).to("cuda:0")
        started = time.perf_counter()
        with self.torch.inference_mode():
            output = self.model.generate(**inputs, max_new_tokens=128, do_sample=False, use_cache=True)
        self.last_output = self.processor.tokenizer.decode(
            output[0][inputs.input_ids.shape[1]:], skip_special_tokens=True,
        )
        selected = decode_selection(self.last_output, *image.size)
        return {
            **selected, "raw_output": self.last_output, "image_size_wh": list(image.size),
            "observation_ids": [identifier for identifier, _ in self.context_images],
            "prompt": text, "generate_s": time.perf_counter() - started, "precision": self.precision,
        }


class Handler(BaseHTTPRequestHandler):
    def send_json(self, status, document):
        content = json.dumps(document, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        if self.path == "/health":
            self.send_json(200, {"ready": True})
        else:
            self.send_json(404, {"error": "unknown endpoint"})

    def do_POST(self):
        try:
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if self.path == "/reset":
                self.server.policy.reset(payload["instruction"])
                self.send_json(200, {"ready": True})
            elif self.path == "/select":
                with Image.open(BytesIO(b64decode(payload["rgb_png"], validate=True))) as frame:
                    result = self.server.policy.select(
                        frame.convert("RGB"), payload["observation_id"], payload["look_down"],
                    )
                self.send_json(200, result)
            else:
                self.send_json(404, {"error": "unknown endpoint"})
        except (ValueError, KeyError, OSError, RuntimeError) as error:
            self.log_error("%s", error)
            self.send_json(500, {"error": str(error)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--precision", choices=("nf4", "bf16"), default="nf4")
    parser.add_argument("--port", type=int, default=8892)
    args = parser.parse_args()
    policy = System2(args.weights, args.precision)
    with HTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.policy = policy
        print(f"InternVLA-N1 System 2 ready on {args.port}, {args.precision}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
