"""Cross-check the exported simulator observations against the public tools."""
import json
from pathlib import Path

import numpy as np
import pytest

from limit_probe import decode, distances, templates, visibility
from verify import audit

DATA = Path(__file__).resolve().parents[1] / "data"


def test_recompute_summary():
    assert audit(DATA) == json.loads((DATA / "summary.json").read_text())


@pytest.mark.parametrize("side", ["before", "after"])
def test_replay_real_outputs(side):
    info = json.loads((DATA / side / "diagnosis.json").read_text())
    plan = info["plans"][0]
    q = np.array(plan["position"])
    ref = np.array(plan["reference"])
    steps = np.array(info["max_step"])
    scale = np.array(info["scales"])
    scores = visibility(q, ref, steps, scale)
    r = scores.min() / 2
    pred = templates(q, ref, steps)
    # Fixed states, output error less than the worst-case radius.
    rng = np.random.default_rng(248)
    for i, trial in enumerate(plan["checks"]):
        expected = (i - 1,) if i else ()
        if side == "after" and i:
            expected = (0,)
        y = np.array(trial["actual"])
        for noise in (np.zeros_like(y), np.ones_like(y), -np.ones_like(y), rng.uniform(-1, 1, y.shape)):
            observation = y + 0.99 * r * noise * scale
            result = decode(q, ref, observation, steps, scale, error=0.995 * r)
            assert result.count == 1
            assert result.limited == expected
            assert result.uncertain == ()
    # At equality there need not be a unique answer.
    j = scores.argmin()
    midpoint = (pred[0] + pred[j + 1]) / 2
    result = decode(q, ref, midpoint, steps, scale, error=r + 1e-12)
    assert result.count == 2
    assert result.uncertain == (j,)
    assert np.sum(distances(midpoint, pred, scale) < r - 1e-12) == 0


@pytest.mark.parametrize("tag", ["before", "after"])
def test_both_physics_versions_and_sampling(tag):
    from verify import check_physics, read_table

    for root in (DATA, DATA / "mujoco-3.9.0"):

        def trace(stem):
            name = tag + "-" + stem + ".csv" if root != DATA else tag + "/" + stem + ".csv"
            return read_table(root / name)

        physics = trace("physics")
        control = trace("rollout")
        summary = json.loads((root / "summary.json").read_text(encoding="utf-8"))[tag]
        stats = check_physics(physics, control)
        assert stats == summary["physics"]
        if tag == "after":
            assert stats["peak_speed"] > summary["motion"]["max_sampled_velocity"] + 0.01
        else:
            assert stats["peak_speed"] == summary["motion"]["max_sampled_velocity"]
        damaged = [dict(r) for r in physics]
        damaged[13]["velocity"] = "0.5"
        with pytest.raises(ValueError, match="values differ"):
            check_physics(damaged, control)
