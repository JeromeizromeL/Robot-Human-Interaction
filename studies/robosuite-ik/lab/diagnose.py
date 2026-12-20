"""Blind localization of a single misplaced IK limiter on the TIAGo model.

Calibrate using uncapped *simulation outputs*. Never disable hardware
safeguards. The estimator uses only position goals and the specified step.
"""

from itertools import combinations

import mujoco
import numpy as np
from robosuite.utils.ik_utils import IKSolver

from limit_probe import design, distances, separation, templates, visibility

from .reference import values, write_joints
from .tiago import TORSO, targets


def setup(model, state, policy, order, enabled):
    """Construct an isolated solver. Do not reconfigure the live environment."""
    names = [policy.joint_names[j] for j in order]
    config = dict(joint_names=names, end_effector_sites=policy.site_names, nullspace_gains=policy.Kn[order])
    solver = IKSolver(
        model,
        state,
        config,
        damping=policy.damping,
        integration_dt=policy.integration_dt,
        max_dq=policy.max_dq,
        max_dq_torso=policy.max_dq_torso if enabled else 0.0,
        input_rotation_repr=policy.input_rotation_repr,
        input_ref_frame=policy.input_ref_frame,
    )
    solver.q0[:] = policy.q0[order]
    return solver


def collect(env):
    """Return scored probes and a replay certificate for the best designs."""
    policy = env.robots[0].composite_controller.joint_action_policy
    model, state = policy.full_model, policy.full_model_data
    names = policy.joint_names
    n = len(names)
    scale = np.array([np.ptp(model.joint(s).range) for s in names])
    step = np.full(n, policy.integration_dt * policy.max_dq_torso)
    probe = mujoco.MjData(model)
    probe.qpos[:] = state.qpos
    probe.mocap_pos[:] = state.mocap_pos
    probe.mocap_quat[:] = state.mocap_quat
    initial = values(state, names)
    base = setup(model, probe, policy, list(range(n)), False)
    cases, qs, refs, goals = [], [], [], []
    for posture in ("reset", "turned"):
        q = initial.copy()
        if posture == "turned":
            q[names.index("robot0_head_1_joint")] = 0.50
            q[names.index("robot0_head_2_joint")] = -0.45
        write_joints(probe, names, q)
        mujoco.mj_forward(model, probe)
        for kind, case, goal in targets(model, probe, names, policy.site_names):
            refs.append(base.solve(goal.ravel().copy()).copy())
            goals.append(goal)
            qs.append(q)
            cases.append(dict(row=len(cases), posture=posture, kind=kind, case=case))
    qs, refs, goals = np.stack(qs), np.stack(refs), np.stack(goals)
    scores = visibility(qs, refs, step, scale)
    for row, score, ref in zip(cases, scores, refs):
        row.update({f"d{j}": val for j, val in enumerate(score)})
        row.update({f"ref{j}": val for j, val in enumerate(ref)})

    # Compare the threshold-cover routine to direct enumeration for B = 1, 2.
    plans = [design(scores, b) for b in (1, 2, 3)]
    one = np.max(np.min(scores, axis=1))
    two = max(np.max(np.min(np.maximum(scores[i], scores[i + 1 :]), axis=1)) for i in range(len(cases) - 1))
    np.testing.assert_allclose([p.separation for p in plans[:2]], [one, two], atol=1e-12)
    vertical = [r["row"] for r in cases if r["posture"] == "reset" and r["kind"] == "vertical"]
    nominal = [r["row"] for r in cases if r["posture"] == "reset"]
    report = dict(
        joint_names=names,
        scales=scale,
        max_step=step,
        probes=len(cases),
        states=dict(reset=initial, turned=qs[-1]),
        vertical_max=scores[vertical].max(axis=0),
        reset_max=scores[nominal].max(axis=0),
        library_max=scores.max(axis=0),
        all_separation=separation(scores),
        pair_enumeration=dict(count=len(cases) * (len(cases) - 1) // 2, optimum=two),
        plans=[],
    )
    for budget, plan in enumerate(plans, 1):
        choice = list(plan.rows)
        prediction = templates(qs[choice], refs[choice], step)
        sep = min(float(np.max(np.abs(a - b) / scale)) for a, b in combinations(prediction, 2))
        np.testing.assert_allclose(sep, plan.separation, atol=1e-12)
        outcome = dict(
            budget=budget,
            rows=choice,
            separation=sep,
            worst_axis=np.argmin(scores[choice].max(axis=0)),
            reference=refs[choice],
            position=qs[choice],
            goals=goals[choice],
            peaks=scores[choice].max(axis=0),
            checks=[],
        )
        # Negative control plus one solver permutation for every physical
        # joint placed at the old, incorrect slot. No source edits or mocks.
        misplaced = model.joint(TORSO).id
        for axis in [None, *range(n)]:
            order = list(range(n))
            if axis is not None:
                order[axis], order[misplaced] = order[misplaced], order[axis]
            ik = setup(model, probe, policy, order, axis is not None)
            actual = []
            for row in choice:
                write_joints(probe, names, qs[row])
                mujoco.mj_forward(model, probe)
                output = ik.solve(goals[row].ravel().copy())
                actual.append(output[np.argsort(order)])
            actual = np.stack(actual)
            error = distances(actual, prediction, scale)
            ranked = np.argsort(error)
            label = ["disabled"] + list(names)
            winner = ranked[0]
            # Keep all matches. Never convert ambiguity into a diagnosis.
            compatible = [label[i] for i in np.flatnonzero(error <= 1e-9)]
            outcome["checks"].append(
                dict(
                    slot="disabled" if axis is None else names[axis],
                    compatible=compatible,
                    error=error[winner],
                    second=error[ranked[1]],
                    actual=actual,
                )
            )
        # An adversarial midpoint belongs to two uncertainty boxes at d/2.
        j = int(outcome["worst_axis"])
        midpoint = (prediction[0] + prediction[j + 1]) / 2
        boundary = distances(midpoint, prediction, scale)
        np.testing.assert_allclose(boundary[[0, j + 1]], [sep / 2] * 2, atol=1e-12)
        outcome["midpoint_errors"] = boundary[[0, j + 1]]
        report["plans"].append(outcome)
    return cases, report
