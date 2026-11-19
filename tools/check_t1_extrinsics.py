"""Check a T1 extrinsic candidate offline and record fit and holdout residuals."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from lumina.t1_extrinsics import check_extrinsics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("--output", type=Path, required=True, help="new directory under runs")
    args = parser.parse_args()
    output = args.output.resolve()
    if (not output.is_relative_to((ROOT / "runs").resolve())
            or output == (ROOT / "runs").resolve()):
        parser.error("output must be a new subdirectory of runs")
    output.mkdir(parents=True, exist_ok=False)

    receipt = {"status": "invalid_input", "calibration_accepted": False}
    try:
        raw = args.measurements.read_bytes()
        (output / "measurements.json").write_bytes(raw)
        receipt["input_sha256"] = hashlib.sha256(raw).hexdigest()
        with np.errstate(over="raise", invalid="raise"):
            receipt.update(check_extrinsics(json.loads(raw)))
    except (OSError, ValueError, TypeError, KeyError, ArithmeticError, np.linalg.LinAlgError) as error:
        receipt["error"] = str(error)
    (output / "result.json").write_text(json.dumps(receipt, indent=2, allow_nan=False) + "\n",
                                        encoding="utf-8")
    print(receipt["status"])
    return 0 if receipt["status"] == "within_declared_limits" else 1


if __name__ == "__main__":
    sys.exit(main())
