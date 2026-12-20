"""Independent checks on the paired tracking metrics and file integrity."""

import csv
import gzip
import math
from pathlib import Path

import pytest

from audit_motion import GOALS, assess, compare, paired, reaches_band
from replay_motion import run
from verify import DATA, read_json, read_table


def illustrated_case(side):
    index = GOALS.index(("vertical", 200))
    mark = {"trial": index, "kind": "vertical", "case": 200}
    table = DATA / side
    command = [{**r, **mark} for r in read_table(table / "rollout.csv")]
    motion = [{**r, **mark} for r in read_table(table / "physics.csv")]
    return index, read_table(table / "goals.csv")[index], command, motion


def test_dwell_and_transient_examples():
    assert reaches_band([0.025] * 51) == (None, False)
    assert reaches_band([0.0249] * 50) == (0, False)
    assert reaches_band([0.025] + [0.0249] * 51) == (1, True)
    assert reaches_band([0.001] + [0.040] * 51) == (0, False)
    assert reaches_band([0.001] * 50 + [0.025]) == (0, False)
    assert reaches_band([0.040] * 30 + [0.020] * 51) == (30, True)


def test_two_second_reach():
    before = assess(*illustrated_case("before"))
    after = assess(*illustrated_case("after"))
    assert before["peak_tick"] == 25 and after["peak_tick"] == 355
    assert before["first_below_tick"] == 253 and after["first_below_tick"] == 428
    assert before["peak_speed"] == pytest.approx(0.52529914)
    assert abs(after["peak_speed"] - 0.08413656) < 1e-7
    assert before["peak_speed"] == before["sampled_peak"]
    assert after["peak_speed"] > after["sampled_peak"] + 0.01
    assert before["terminal_100ms"] and after["terminal_100ms"]
    assert before["over_commands"] > 0 and after["over_commands"] == 0
    result = paired([before], [after])
    assert result["lower_speed_higher_rms"] == 1
    assert result["differences"]["final_m"]["lower"] == 1
    assert result["both_terminal"] == 1


def test_tampering_caught():
    args = illustrated_case("after")
    args[-1][811]["velocity"] = 0.5
    with pytest.raises(ValueError, match="values differ"):
        assess(*args)
    args = illustrated_case("before")
    args[-2][0]["torso_command"] = 0.2
    with pytest.raises(ValueError, match="values differ"):
        assess(*args)
    args = illustrated_case("after")
    args[-1][1]["trial"] = "19"
    with pytest.raises(ValueError, match="wrong trial"):
        assess(*args)
    args = illustrated_case("before")
    args[-1].pop()
    with pytest.raises(ValueError, match="wrong sample count"):
        assess(*args)


def test_pairwise_differences_are_aligned():
    row = assess(*illustrated_case("after"))
    changed = dict(row, final_m=row["final_m"] + 5e-12)
    diffs = paired([row], [changed])["differences"]
    assert all(q["tied"] == 1 for q in diffs.values())
    with pytest.raises(ValueError, match="pairing mismatch"):
        paired([row], [dict(row, trial=29)])
    with pytest.raises(ValueError, match="lengths"):
        paired([row], [row, row])
    with pytest.raises(ValueError):
        compare({"count": 1}, {"count": True})
    with pytest.raises(ValueError):
        compare(0.003, math.nan)


def test_published_trajectories():
    """Compare a sample from each half with an independent RMS calculation."""
    root = DATA / "motion"
    summaries = read_json(root / "summary.json")
    saved = read_json(root / "trials.json")
    for side in ("before", "after"):
        info = summaries["all"][side]
        assert info["trials"] == 199
        assert info["commands"] == 7960
        assert len(saved[side]) == 199
        assert summaries["vertical"][side]["trials"] == 71
        assert summaries["pose"][side]["trials"] == 128
        with gzip.open(root / f"{side}-motion.csv.gz", "rt", encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            lookup = {i: [] for i in (0, 60, 198)}
            total = 0
            for row in reader:
                total += 1
                i = int(row["trial"])
                if i in lookup:
                    lookup[i].append(row)
        assert total == 199 * 1001
        for i, trace in lookup.items():
            assert len(trace) == 1001
            raw = [float(row["error_m"]) for row in trace]
            assert math.hypot(*raw) / math.sqrt(len(raw)) == pytest.approx(saved[side][i]["rms_m"])
    assert summaries["all"]["after"]["over_commands"] == 0
    assert summaries["all"]["before"]["over_commands"] >= 179


def test_replay_refuses_existing_destination(tmp_path: Path):
    with pytest.raises(FileExistsError):
        run(tmp_path, tmp_path)
    with pytest.raises(ValueError, match="workers"):
        run(tmp_path, tmp_path / "result", workers=0)
