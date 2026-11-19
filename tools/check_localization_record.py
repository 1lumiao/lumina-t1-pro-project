"""Check an exported localization record; no ROS imports or robot connection."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lumina.platform.localization import check_localization


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    args = parser.parse_args()
    try:
        snapshot = json.loads(args.record.read_text(encoding="utf-8"))
        result = check_localization(snapshot)
    except (OSError, ValueError) as error:
        print(json.dumps({"mode": "offline_record_check", "error": str(error)}, ensure_ascii=False))
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if result["localization_consistency_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
