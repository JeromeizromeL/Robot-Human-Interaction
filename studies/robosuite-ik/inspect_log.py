"""Read a local JSON command log and check a known-size limiter group.

Print a result and two possible explanations, or a single explanation if
the group size leaves no choice. No network access or simulator required.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from membership import certify

DEFAULT = Path(__file__).resolve().parent / "data" / "membership" / "before-case-524.json"


def inspect_log(data):
    """Accept the documented JSON fields, rejecting ambiguous axis labels."""
    required = {"names", "position", "observed", "max_step", "scale", "size", "corrupt", "error"}
    if not isinstance(data, dict) or not required.issubset(data):
        raise ValueError("required fields are " + ", ".join(sorted(required)))
    extra = sorted(set(data) - required - {"bounds"})
    if extra:
        raise ValueError("unknown fields " + ", ".join(extra))
    names = data["names"]
    if (
        not isinstance(names, list)
        or not all(isinstance(x, str) and x.strip() for x in names)
        or len(set(names)) != len(names)
    ):
        raise ValueError("names must be an array of distinct nonempty strings")
    position = np.asarray(data["position"], dtype=float)
    if position.ndim != 2 or position.shape[1] != len(names):
        raise ValueError("one name required per axis")
    cert = certify(
        position,
        data["observed"],
        data["max_step"],
        data["scale"],
        size=data["size"],
        corrupt=data["corrupt"],
        bounds=data.get("bounds"),
    )
    error = data["error"]

    def report(witness):
        if witness is None:
            return None
        return {
            "threshold": witness.threshold,
            "names": [names[j] for j in witness.group],
            "ignored_rows_zero_based": list(witness.removed),
        }

    identified = cert.members(error)
    return {
        "status": cert.status(error),
        "error": error,
        "identified": [names[j] for j in identified] if identified is not None else None,
        "closest": report(cert.first),
        "alternative": report(cert.second),
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument(
        "file", nargs="?", type=Path, default=DEFAULT, help="a local JSON file, default GR1 case 524"
    )
    args = cli.parse_args()
    try:
        data = json.loads(args.file.read_text(encoding="utf-8"))
        result = inspect_log(data)
    except (OSError, TypeError, ValueError, OverflowError, FloatingPointError) as exc:
        cli.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
