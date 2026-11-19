"""ACE Hub Responses transport for single or ordered multimodal prompt images."""
import base64
import json
import time
from pathlib import Path
from http.client import HTTPException
from urllib.error import HTTPError
from urllib.request import Request, urlopen


ACE_URL = "https://acehub.acerobotics.com/v1/responses"
ACE_KEY_ENV = "LUMINA_ACE_API_KEY"
SELECTION_FORMAT = (
    '\n\nReturn only one valid JSON object with two non-empty string fields, '
    '"subtask" and "skill_name". Choose the skill from the provided list. '
    'Do not include prose or Markdown.'
)


class AceResponses:
    def __init__(self, key, model, *, selection_format_hint=False):
        self.key = key
        self.model = model
        self.selection_format_hint = selection_format_hint

    def __call__(self, stage, prompt, image, output, record):
        images = [image] if isinstance(image, Path) else list(image)
        if not images:
            raise ValueError("ACE requires at least one image")
        task = prompt.task
        if stage == "selection" and self.selection_format_hint:
            task += SELECTION_FORMAT
        request_text = output / f"{stage}.ace-request.json"
        request_text.write_text(json.dumps({
            "url": ACE_URL, "model": self.model, "store": False,
            "instructions": prompt.instructions, "task": task,
            "image": images[0].name, "images": [path.name for path in images],
            "instruction_role": "system",
            "selection_format_hint": task != prompt.task,
        }, ensure_ascii=False, indent=2), encoding="utf-8")
        response_path = output / f"{stage}.ace-response.json"
        record.update(request=request_text.name, model_requested=self.model, provider="ace")
        content = [{"type": "input_text", "text": task}]
        for path in images:
            if len(images) > 1:
                content.append({"type": "input_text", "text": path.name})
            content.append({"type": "input_image", "image_url": "data:image/png;base64,"
                            + base64.b64encode(path.read_bytes()).decode("ascii")})
        payload = {
            "model": self.model, "store": False,
            "input": [
                {"role": "system", "content": [
                    {"type": "input_text", "text": prompt.instructions},
                ]},
                {"role": "user", "content": content},
            ],
        }
        request = Request(ACE_URL, data=json.dumps(payload).encode("utf-8"), method="POST",
                          headers={"Authorization": f"Bearer {self.key}", "Content-Type": "application/json"})
        started = time.monotonic()
        try:
            with urlopen(request, timeout=120) as response:
                record["http_status"] = getattr(response, "status", 200)
                raw = response.read()
        except HTTPError as error:
            error_path = output / f"{stage}.ace-error.txt"
            error_path.write_bytes(error.read().replace(self.key.encode(), b"[REDACTED]"))
            record.update(http_status=error.code, response=error_path.name)
            raise ValueError(f"ACE Hub HTTP {error.code}; see {error_path.name}") from None
        except HTTPException as error:
            raise ValueError(f"ACE response could not be read: {error}") from None
        finally:
            record["latency_ms"] = round((time.monotonic() - started) * 1000)

        response_path.write_bytes(raw.replace(self.key.encode(), b"[REDACTED]"))
        record["response"] = response_path.name
        result = json.loads(raw)
        if not isinstance(result, dict):
            raise ValueError("ACE response must be a JSON object")
        record.update(model_returned=result.get("model"), response_id=result.get("id"),
                      response_status=result.get("status"), usage=result.get("usage"))
        if result.get("status") != "completed":
            raise ValueError(f"ACE response status: {result.get('status')!r}")
        try:
            reply = "\n".join(
                part["text"] for item in result.get("output", []) if item.get("type") == "message"
                for part in item.get("content", []) if part.get("type") == "output_text"
            )
        except (AttributeError, KeyError, TypeError):
            raise ValueError("ACE response has an invalid output structure") from None
        if not reply.strip():
            raise ValueError("ACE response has no output_text")
        reply_path = output / f"{stage}.ace-reply.txt"
        reply_path.write_text(reply.replace(self.key, "[REDACTED]"), encoding="utf-8")
        record["reply"] = reply_path.name
        return reply
