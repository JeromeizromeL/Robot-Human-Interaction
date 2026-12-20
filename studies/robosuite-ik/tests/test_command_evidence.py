"""Validate the example logs and the 90 versus 91 row ambiguity construction."""

from copy import deepcopy

import numpy as np
import pytest

from audit_commands import audit
from inspect_log import inspect_log
from membership import certify
from verify import DATA, read_json


def test_observed_tiago_boundary_and_different_starts():
    result = audit(DATA, DATA / "commands")
    assert result == read_json(DATA / "commands" / "summary.json")
    for side, slot in (("before", 3), ("after", 0)):
        r = result[side]
        assert sorted(r["reset"]["eligible_slots"]) == sorted([1, 2, slot])
        assert r["turned"]["eligible_slots"] == [slot]
        assert r["combined"]["eligible_slots"] == [slot]
        witness = r["boundary_example"]
        assert witness["exceeding_budget_rows"] == [90, 91]
        assert witness["nominal_margin"] > 0.008 > witness["next_margin"]
        assert witness["alternative_slot"] == 1
        assert witness["next_status"] == "ambiguous"


@pytest.mark.parametrize("side,group", [("before", (1, 4, 6)), ("after", (0, 1, 2))])
def test_example_with_both_error_thresholds(side, group):
    record = read_json(DATA / "membership" / f"{side}-case-524.json")
    result = inspect_log(record)
    assert result["status"] == "unique"
    assert result["identified"] == [record["names"][i] for i in group]
    assert result["closest"]["ignored_rows_zero_based"] == [0]
    assert result["closest"]["threshold"] <= 0.004 < result["alternative"]["threshold"]
    record["error"] = result["alternative"]["threshold"]
    assert inspect_log(record)["status"] == "ambiguous"
    assert inspect_log(record)["identified"] is None
    record["error"] = 0.0
    assert inspect_log(record)["status"] == "inconsistent"
    assert inspect_log(record)["identified"] is None


def test_measurement_units_and_axis_order_do_not_change_an_identified_group():
    raw = read_json(DATA / "membership" / "before-case-524.json")
    n = len(raw["names"])
    order = np.random.default_rng(95159).permutation(n)
    # Each coordinate can be reported in a different positive unit system.
    change = np.geomspace(0.001, 1000, n)
    changed = deepcopy(raw)
    changed["names"] = [raw["names"][i] for i in order]
    for key in ("position", "observed", "max_step", "scale"):
        changed[key] = (np.array(raw[key]) * change)[..., order].tolist()
    changed["bounds"] = (np.array(raw["bounds"]) * change[:, None])[order].tolist()
    original, rescaled = inspect_log(raw), inspect_log(changed)
    assert set(original["identified"]) == set(rescaled["identified"])
    for choice in ("closest", "alternative"):
        assert original[choice]["threshold"] == pytest.approx(rescaled[choice]["threshold"], abs=1e-12)


def test_malformed_log_and_uncertain_result():
    raw = read_json(DATA / "membership" / "before-case-524.json")
    for bad in (dict(names=["a", "a"]), dict(names=["x"]), dict(guess=True)):
        with pytest.raises(ValueError):
            inspect_log({**raw, **bad})
    with pytest.raises(ValueError):
        inspect_log({})
    record = {key: value for key, value in raw.items() if key not in {"names", "error"}}
    record["observed"] = record["position"]
    assert certify(**record).status(0) == "ambiguous"
