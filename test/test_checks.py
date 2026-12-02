import math
import random

from armdoc.core import (HINTS, Config, State, estimate_noise, evaluate, feed_joints, format_findings)


def codes(f):
    return {x.code for x in f}


def stream(s, seconds, hz=50, sigma=0.0, joint_hz=0.5, lag=None, seed=1, t_start=0.0):
    """Feed a smooth sinusoid (plus gaussian noise) as joint_states and return the last time fed."""
    rng = random.Random(seed)
    t = t_start
    for _ in range(int(seconds * hz)):
        pos = [math.sin(2 * math.pi * joint_hz * t + i) + rng.gauss(0.0, sigma) for i in range(3)]
        feed_joints(s, t, ["j0", "j1", "j2"], pos, [0.0] * 3, [0.0] * 3, lag=lag)
        t += 1.0 / hz
    return t - 1.0 / hz


def test_noise_estimate_recovers_sigma_and_ignores_motion():
    s = State(t0=0.0)
    now = stream(s, 3.0, sigma=0.02)
    est = estimate_noise(s, now, Config())
    assert all(0.012 < v < 0.03 for v in est.values()), est     # true sigma is 0.02
    s = State(t0=0.0)
    now = stream(s, 3.0, sigma=0.0, joint_hz=2.0)               # fast smooth motion, no noise
    assert max(estimate_noise(s, now, Config()).values()) < 1e-3


def test_noisy_joints_fires_only_when_noisy():
    s = State(t0=0.0)
    now = stream(s, 3.0, sigma=0.0)
    assert "NOISY_JOINTS" not in codes(evaluate(s, now, Config(grace=1000)))
    s = State(t0=0.0)
    now = stream(s, 3.0, sigma=0.02)
    out = evaluate(s, now, Config(grace=1000))
    assert "NOISY_JOINTS" in codes(out)
    assert "NOISY_JOINTS" not in codes(evaluate(s, now, Config(grace=1000, noise_rad=0.1)))    # configurable


def stream_with_drops(s, seconds, drop_every, hz=50, sigma=0.0, joint_hz=0.5, seed=1):
    """Like stream() but loses every `drop_every`-th message (the timestamps keep their gap)."""
    rng = random.Random(seed)
    last = 0.0
    for k in range(int(seconds * hz)):
        t = k / hz
        pos = [math.sin(2 * math.pi * joint_hz * t + i) + rng.gauss(0.0, sigma) for i in range(3)]
        if k % drop_every == drop_every - 1:
            continue
        feed_joints(s, t, ["j0", "j1", "j2"], pos, [0.0] * 3, [0.0] * 3)
        last = t
    return last


def test_dropped_messages_on_a_clean_moving_stream_are_not_noise():
    for joint_hz in (0.5, 2.0):
        s = State(t0=0.0)
        now = stream_with_drops(s, 3.0, drop_every=40, joint_hz=joint_hz)    # a few drops per window
        assert max(estimate_noise(s, now, Config()).values(), default=0.0) < 1e-3
        assert "NOISY_JOINTS" not in codes(evaluate(s, now, Config(grace=1000)))


def test_noisy_stream_with_drops_is_still_noisy():
    s = State(t0=0.0)
    now = stream_with_drops(s, 3.0, drop_every=40, sigma=0.02)
    est = estimate_noise(s, now, Config())
    assert all(0.012 < v < 0.03 for v in est.values()), est
    assert "NOISY_JOINTS" in codes(evaluate(s, now, Config(grace=1000)))


def test_too_many_drops_leave_too_few_groups_and_no_estimate():
    s = State(t0=0.0)
    now = stream_with_drops(s, 3.0, drop_every=3, sigma=0.05)      # every third message lost: no regular 5-groups
    assert estimate_noise(s, now, Config()) == {}


def test_noise_check_skips_slow_streams_and_short_history():
    s = State(t0=0.0)
    now = stream(s, 30.0, hz=5, sigma=0.02)                     # 5 Hz: too coarse to separate noise from motion
    assert estimate_noise(s, now, Config()) == {}
    s = State(t0=0.0)
    now = stream(s, 0.1, sigma=0.05)
    assert estimate_noise(s, now, Config()) == {}


def test_noise_check_only_looks_at_arm_joints():
    s = State(t0=0.0)
    s.arm_joints = {"j1"}
    rng = random.Random(3)
    t = 0.0
    for _ in range(150):
        feed_joints(s, t, ["j0", "j1"], [rng.gauss(0, 0.05), 0.0], [0.0, 0.0], [0.0, 0.0])
        t += 0.02
    assert "NOISY_JOINTS" not in codes(evaluate(s, t, Config(grace=1000)))


def test_stream_lag():
    s = State(t0=0.0)
    now = stream(s, 3.0, lag=0.05)
    assert "STREAM_LAG" not in codes(evaluate(s, now, Config(grace=1000)))
    s = State(t0=0.0)
    now = stream(s, 3.0, lag=2.5)
    out = evaluate(s, now, Config(grace=1000))
    assert "STREAM_LAG" in codes(out)
    assert "2.50s" in next(x.msg for x in out if x.code == "STREAM_LAG")
    s = State(t0=0.0)
    now = stream(s, 3.0, lag=None)                              # no stamp information: no verdict
    assert "STREAM_LAG" not in codes(evaluate(s, now, Config(grace=1000)))


def test_stream_lag_uses_median_so_one_late_sample_does_not_fire():
    s = State(t0=0.0)
    now = stream(s, 3.0, lag=0.02)
    feed_joints(s, now + 0.02, ["j0"], [0.0], [0.0], [0.0], lag=5.0)
    assert "STREAM_LAG" not in codes(evaluate(s, now + 0.02, Config(grace=1000)))


def test_moveit_plan_failed_only_when_moveit_requested_and_recent():
    s = State(t0=0.0)
    feed_joints(s, 9.0, ["j0"], [0.0], [0.0], [0.0])
    s.moveit_aborts.append(8.0)
    assert "MOVEIT_PLAN_FAILED" not in codes(evaluate(s, 9.5, Config(grace=1000)))      # moveit_nodes is None: not asked
    s.moveit_nodes = True
    assert "MOVEIT_PLAN_FAILED" in codes(evaluate(s, 9.5, Config(grace=1000)))
    assert "MOVEIT_PLAN_FAILED" not in codes(evaluate(s, 80.0, Config(grace=1000)))     # outside the 30 s window
    s.moveit_aborts.extend([81.0, 82.0])
    assert "MOVEIT_PLAN_FAILED" not in codes(evaluate(s, 83.0, Config(grace=1000, moveit_abort_count=3)))
    assert "MOVEIT_PLAN_FAILED" in codes(evaluate(s, 83.0, Config(grace=1000, moveit_abort_count=2)))


def test_no_planning_scene():
    s = State(t0=0.0)
    s.moveit_nodes = True
    s.planning_scene = False
    assert "NO_PLANNING_SCENE" not in codes(evaluate(s, 5.0))        # still inside the startup grace
    assert "NO_PLANNING_SCENE" in codes(evaluate(s, 30.0))
    s.planning_scene = True
    assert "NO_PLANNING_SCENE" not in codes(evaluate(s, 30.0))
    s.planning_scene, s.moveit_nodes = False, False                 # no move_group: NO_MOVE_GROUP says it, not this
    assert "NO_PLANNING_SCENE" not in codes(evaluate(s, 30.0))
    s.planning_scene, s.moveit_nodes = False, None                  # --moveit not given
    assert "NO_PLANNING_SCENE" not in codes(evaluate(s, 30.0))


def test_new_codes_have_hints():
    for code in ("NOISY_JOINTS", "STREAM_LAG", "MOVEIT_PLAN_FAILED", "NO_PLANNING_SCENE"):
        assert code in HINTS


JTC = "joint_trajectory_controller/JointTrajectoryController"


def ctrl_state(controllers, **kw):
    s = State(t0=0.0)
    s.controllers = controllers
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def test_active_trajectory_controller_without_action_server_is_an_error():
    s = ctrl_state([("arm_controller", JTC, "active")], traj_action_pubs={"arm_controller": 0})
    out = evaluate(s, 100.0, Config(grace=1))
    assert "NO_TRAJ_ACTION" in codes(out)
    assert "NO_TRAJ_ACTION" in HINTS
    ok = ctrl_state([("arm_controller", JTC, "active")], traj_action_pubs={"arm_controller": 1})
    assert "NO_TRAJ_ACTION" not in codes(evaluate(ok, 100.0, Config(grace=1)))
    unknown = ctrl_state([("arm_controller", JTC, "active")])      # count not read yet: stay quiet
    assert "NO_TRAJ_ACTION" not in codes(evaluate(unknown, 100.0, Config(grace=1)))
    inactive = ctrl_state([("arm_controller", JTC, "inactive")], traj_action_pubs={"arm_controller": 0})
    assert "NO_TRAJ_ACTION" not in codes(evaluate(inactive, 100.0, Config(grace=1)))   # CTRL_INACTIVE says it


def test_moveit_controller_names_must_exist_in_ros2_control():
    ctrls = [("arm_controller", JTC, "active"), ("joint_state_broadcaster", "joint_state_broadcaster/JointStateBroadcaster", "active")]
    bad = ctrl_state(ctrls, moveit_ctrl_names=["scaled_joint_trajectory_controller"], traj_action_pubs={"arm_controller": 1})
    out = [x for x in evaluate(bad, 100.0, Config(grace=1)) if x.code == "MOVEIT_CTRL_MISMATCH"]
    assert out and "scaled_joint_trajectory_controller" in out[0].msg
    good = ctrl_state(ctrls, moveit_ctrl_names=["arm_controller"], traj_action_pubs={"arm_controller": 1})
    assert "MOVEIT_CTRL_MISMATCH" not in codes(evaluate(good, 100.0, Config(grace=1)))
    assert "MOVEIT_CTRL_MISMATCH" in HINTS


def test_gripper_at_its_closed_limit_is_not_flagged_before_arm_joints_are_known():
    s = State(t0=0.0)
    s.limits = {"gripper_joint": dict(lower=0.0, upper=1.3), "shoulder_pan_joint": dict(lower=-3.0, upper=3.0)}
    feed_joints(s, 9.0, ["gripper_joint", "shoulder_pan_joint"], [0.0, 2.999], [0.0, 0.0], [0.0, 0.0])
    out = evaluate(s, 9.0, Config(grace=1))
    msgs = [x.msg for x in out if x.code == "NEAR_LIMIT"]
    assert any("shoulder_pan_joint" in m for m in msgs) and not any("gripper_joint" in m for m in msgs)


def stream_across_wrap(s, continuous, position, sigma=0.0, hz=50, seconds=3.0, seed=1):
    """Feed one joint whose reading is wrapped into [-pi, pi]; return the last time fed."""
    rng = random.Random(seed)
    s.limits = {"j0": dict(lower=-math.pi, upper=math.pi, velocity=None, effort=None, continuous=continuous)}
    for k in range(int(seconds * hz)):
        t = k / hz
        p = math.remainder(position(k, t) + rng.gauss(0.0, sigma), 2 * math.pi)
        feed_joints(s, t, ["j0"], [p], [0.0], [0.0])
    return t


def test_wrap_flips_on_a_continuous_joint_are_not_noise():
    for position in (lambda k, t: 3.1415 if k % 3 == 0 else -3.1415,       # still, flickering across the wrap
                     lambda k, t: math.pi + 0.5 * (t - 2.5)):              # moving through the wrap
        s = State(t0=0.0)
        now = stream_across_wrap(s, True, position)
        assert estimate_noise(s, now, Config())["j0"] < 1e-3
        assert "NOISY_JOINTS" not in codes(evaluate(s, now, Config(grace=1000)))


def test_noisy_continuous_joint_at_the_wrap_is_still_noisy():
    s = State(t0=0.0)
    now = stream_across_wrap(s, True, lambda k, t: math.pi, sigma=0.02)
    assert 0.012 < estimate_noise(s, now, Config())["j0"] < 0.03


def test_noise_estimate_keeps_raw_differences_on_a_limited_joint():
    s = State(t0=0.0)
    now = stream_across_wrap(s, False, lambda k, t: 3.1415 if k % 3 == 0 else -3.1415)
    assert estimate_noise(s, now, Config())["j0"] > 1.0


def _goal(err_at, dur=10.0, hz=20):
    return [(i / hz, err_at(i / hz)) for i in range(int(dur * hz))]


def test_stall_then_succeeded_clean_goal_is_quiet():
    from armdoc.core import stall_then_succeeded
    assert stall_then_succeeded(_goal(lambda t: 0.3), 0.0, 10.0) is None          # normal UR3-scale error stays under 1 rad


def test_stall_then_succeeded_warns_on_short_stall_and_errors_on_long():
    from armdoc.core import ERROR, WARN, stall_then_succeeded
    short = stall_then_succeeded(_goal(lambda t: 4.0 if 3.0 <= t < 4.0 else 0.1), 0.0, 10.0)
    assert short and short[0] == WARN
    long = stall_then_succeeded(_goal(lambda t: 4.0 if 3.0 <= t < 7.0 else 0.1), 0.0, 10.0)
    assert long and long[0] == ERROR


def test_stall_then_succeeded_ignores_blip_and_tail():
    from armdoc.core import stall_then_succeeded
    assert stall_then_succeeded(_goal(lambda t: 3.0 if 2.0 <= t < 2.3 else 0.1), 0.0, 10.0) is None   # under 0.5 s
    assert stall_then_succeeded(_goal(lambda t: 3.0 if t >= 9.85 else 0.1), 0.0, 10.0) is None        # settling after the last point


def test_stall_then_succeeded_degenerate_input():
    from armdoc.core import stall_then_succeeded
    assert stall_then_succeeded([], 0.0, 10.0) is None
    assert stall_then_succeeded([(1.0, 5.0)], 0.0, 10.0) is None
    assert stall_then_succeeded(_goal(lambda t: float('nan')), 0.0, 10.0) is None


def test_stall_event_is_reported_then_expires():
    s = State(t0=0.0)
    s.stall_events.append((5.0, "WARN", "x"))
    assert "STALL_THEN_SUCCEEDED" in codes(evaluate(s, 6.0, Config(grace=1000)))
    assert "STALL_THEN_SUCCEEDED" not in codes(evaluate(s, 40.0, Config(grace=1000)))
    assert "STALL_THEN_SUCCEEDED" in HINTS
