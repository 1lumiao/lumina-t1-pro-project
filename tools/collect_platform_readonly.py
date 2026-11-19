"""Board-side inventory or localization capture; contains no SSH/login operation."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.platform.capture import validate_profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("inventory", "localization"))
    parser.add_argument("--board", required=True, choices=("brain", "motion_control"))
    parser.add_argument("--output", type=Path, required=True, help="New output directory; never overwrites an old run")
    parser.add_argument("--profile", type=Path, default=ROOT / "configs/readonly_capture.json")
    parser.add_argument("--expected-map", type=Path, help="Independent map identity/geometry, required for localization")
    parser.add_argument("--duration", type=float, default=8.0)
    args = parser.parse_args()
    try:
        profile = json.loads(args.profile.read_text(encoding="utf-8-sig"))
        validate_profile(profile)
        expected = json.loads(args.expected_map.read_text(encoding="utf-8-sig")) if args.expected_map else None
        if args.mode == "localization" and expected is None:
            parser.error("localization requires --expected-map; observed geometry is not its own ground truth")
        from lumina.platform.ros_capture import collect
        metadata = collect(profile, args.output, args.board, args.mode, expected, args.duration)
        print(json.dumps({"output": str(args.output), "mode": args.mode,
                          "motion_commands_sent": False, "errors": metadata["errors"]}, ensure_ascii=False))
        return 0
    except (OSError, ValueError, RuntimeError) as error:
        print(json.dumps({"error_type": type(error).__name__, "message": str(error), "motion_commands_sent": False}, ensure_ascii=False))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
