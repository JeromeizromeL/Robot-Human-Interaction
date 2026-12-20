"""Cross-check a captured GR1 assignment and the saved experiment structure."""

import gzip
import json
from itertools import islice
from math import comb

import numpy as np
import pytest

from audit_groups import check_design, library_design, recorded
from group_example import diagnose
from verify import DATA, read_json


def test_read_selected_measurements_with_missing_and_wrong_rows():
    assert diagnose("before").limited == (1, 4, 6)
    assert diagnose("after").limited == (0, 1, 2)


def test_recorded_counts_and_design_library():
    totals = read_json(DATA / "groups" / "summary.json")
    assert totals["library"] == json.loads(json.dumps(library_design(DATA)))
    for name, n, k in (("tiago", 15, 1), ("gr1", 32, 3)):
        for side in ("before", "after"):
            measurement = totals[side][name]
            assert measurement["placements"] == measurement["clean_decisions"] == comb(n, k)
            assert measurement["stressed_decisions"] == 12 * comb(n, k)
            assert measurement["mislabeled_group"] == (comb(n, k) - 1 if side == "before" else 0)
            info = read_json(DATA / "groups" / side / f"{name}.json")
            *_, delta = check_design(info, name)
            assert delta / 2 == pytest.approx(measurement["radius"], abs=1e-12)


def test_corrupt_reference_fails_the_independent_check():
    info = read_json(DATA / "groups" / "before" / "gr1.json")
    info["probes"][1]["reference"][8] += 0.01
    with pytest.raises(AssertionError):
        check_design(info, "gr1")


def test_duplicate_probe_is_rejected(tmp_path):
    path = tmp_path / "sample.csv.gz"
    original = DATA / "groups" / "before" / "tiago.csv.gz"
    with gzip.open(original, "rt", encoding="utf-8") as f:
        first = list(islice(f, 5))
    first[2] = first[1]
    with gzip.open(path, "wt", encoding="utf-8") as f:
        f.writelines(first)
    with pytest.raises((ValueError, AssertionError), match="incorrect placement or probe number"):
        next(recorded(path, 15, 1))


def test_near_boundary_counterexample_in_the_actual_calibration():
    """Use the least visible GR1 axis to synthesize an exact ambiguity."""
    info = read_json(DATA / "groups" / "before" / "gr1.json")
    q, ref, _, step, travel, _, delta = check_design(info, "gr1")
    # Column 4 is head roll. Compare the empty and head-roll-only groups.
    singleton = ref.copy()
    singleton[:, 4] = np.clip(singleton[:, 4], q[:, 4] - step[4], q[:, 4] + step[4])
    y = (singleton + ref) / 2
    y[1], y[2] = singleton[1], ref[2]
    # Erase row 0. On row 3 the midpoint is exactly at half the margin,
    # up to roundoff. Either interpretation needs just one arbitrary row.
    for truth in (singleton, ref):
        normalized = np.max(np.abs(y[1:] - truth[1:]) / travel, axis=1)
        assert normalized[2] == pytest.approx(delta / 2, abs=1e-12)
        assert np.sum(normalized > delta / 2 + 1e-12) == 1
