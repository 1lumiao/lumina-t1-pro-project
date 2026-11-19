"""Validate the semantic target of a taught button operation."""


def _require_fields(value, fields, name):
    if not isinstance(value, dict) or value.keys() != fields:
        raise ValueError(f"{name} must contain exactly: {', '.join(sorted(fields))}")


def _require_text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be nonempty text")


def validate_press_button_target(record):
    """Check a version-1 operation record without resolving its source footage."""
    _require_fields(record, {"schema_version", "skill", "target", "success", "evidence"}, "record")
    if type(record["schema_version"]) is not int or record["schema_version"] != 1:
        raise ValueError("unsupported operation schema version")
    if record["skill"] != "press_button":
        raise ValueError("expected the press_button skill")

    target = record["target"]
    _require_fields(target, {"panel_hint", "button_kind", "button_value"}, "target")
    _require_text(target["panel_hint"], "target.panel_hint")
    _require_text(target["button_value"], "target.button_value")
    if target["button_kind"] not in ("direction", "floor"):
        raise ValueError("target.button_kind must be direction or floor")
    if target["button_kind"] == "direction" and target["button_value"] not in ("up", "down"):
        raise ValueError("a direction button must be up or down")

    success = record["success"]
    _require_fields(success, {"kind", "cue"}, "success")
    if success["kind"] not in ("target_button_lit", "target_panel_response"):
        raise ValueError("success must identify the target button light or panel response")
    _require_text(success["cue"], "success.cue")

    evidence = record["evidence"]
    _require_fields(evidence, {"run_id", "stream_id", "start_ns", "end_ns", "outcome"}, "evidence")
    _require_text(evidence["run_id"], "evidence.run_id")
    _require_text(evidence["stream_id"], "evidence.stream_id")
    start_ns, end_ns = evidence["start_ns"], evidence["end_ns"]
    if type(start_ns) is not int or type(end_ns) is not int or not 0 <= start_ns < end_ns:
        raise ValueError("evidence requires an ordered interval in integer nanoseconds")
    if evidence["outcome"] not in ("observed", "not_observed", "unclear"):
        raise ValueError("evidence.outcome must be observed, not_observed or unclear")
