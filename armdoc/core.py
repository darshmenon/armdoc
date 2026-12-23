"""ROS-free diagnosis logic for armdoc: turns a snapshot of an arm's state into findings."""
import json
import math
import re
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, field

ERROR, WARN = "ERROR", "WARN"

# /rosout lines worth naming: (regex on the message, finding code). Patterns follow the MoveIt 2 and
# joint_trajectory_controller sources; checked against the pattern text, not yet against a stack that emits them.
LOG_PATTERNS = (
    (re.compile(r"unable to sample any valid states for goal tree|goal state is in collision|goal state .*invalid", re.I),
     "LOG_PLAN_GOAL_INVALID"),
    (re.compile(r"start state (appears to be )?in collision|start state .*(invalid|out of bounds)", re.I), "LOG_START_STATE_BAD"),
    (re.compile(r"start point deviates from current robot state|trajectory.*deviates", re.I), "LOG_START_DEVIATES"),
    (re.compile(r"unable to identify any set of controllers|no controller .*(found|available)|controller .* is not known", re.I),
     "LOG_NO_CONTROLLER"),
    (re.compile(r"action client not connected|timed out waiting for .*(action|controller)", re.I), "LOG_ACTION_NOT_CONNECTED"),
    (re.compile(r"didn'?t receive(d)? robot state|failed to fetch current robot state|couldn'?t receive full current joint state", re.I),
     "LOG_ROBOT_STATE_STALE"),
    (re.compile(r"(goal|path)[ _]tolerance[ _]?(violat|failed)|aborted due to .*tolerance|tolerance violat", re.I), "LOG_TOLERANCE_VIOLATED"),
    (re.compile(r"controller handle .* reports status (aborted|canceled|rejected)|trajectory execution .*(failed|aborted)", re.I),
     "LOG_EXEC_ABORTED"),
)
LOG_NODES = ("move_group", "moveit", "controller_manager", "ros2_control_node", "controller")   # substring of the logger name
LOG_WINDOW_S = 30.0


def classify_log(msg):
    """Finding code for a /rosout message, or None."""
    for rx, code in LOG_PATTERNS:
        if rx.search(msg):
            return code
    return None


def log_from(name):
    """True for a logger name that belongs to the arm stack (move_group, a controller, the controller manager)."""
    low = (name or "").lower()
    return any(n in low for n in LOG_NODES)


@dataclass
class Finding:
    level: str
    code: str
    msg: str

    def __str__(self):
        return f"{self.level:5} [{self.code}] {self.msg}"


@dataclass
class Config:
    stale: float = 2.0            # s without joint_states / state topic before it counts as dead
    grace: float = 20.0           # s after start before missing things are errors
    near_limit: float = 0.01      # fraction of the joint range that counts as "at the limit"
    vel_margin: float = 1.05
    effort_frac: float = 0.95
    effort_time: float = 2.0
    track_err: float = 0.05       # rad of trajectory tracking error
    track_time: float = 3.0
    stall_time: float = 5.0       # goal active this long with no joint motion
    stall_dist: float = 0.005     # rad
    abort_count: int = 3
    abort_window: float = 30.0
    noise_rad: float = 0.002      # estimated per-sample position noise (rad) that counts as noisy
    noise_window: float = 1.0     # s of joint_states used for the noise estimate
    noise_min_samples: int = 10
    noise_max_dt: float = 0.05    # skip the noise check below 20 Hz: coarse sampling aliases real motion
    lag_max: float = 0.5          # s between a joint_states header stamp and its arrival
    lag_window: float = 2.0
    moveit_abort_count: int = 1   # aborted /move_action goals inside moveit_window that raise MOVEIT_PLAN_FAILED
    moveit_window: float = 30.0
    stall_err: float = 1.0        # rad of tracking error that counts as a stall inside a goal (starting value, see README)
    stall_min_time: float = 0.5   # s above stall_err for a WARN
    stall_frac: float = 0.25      # fraction of the goal's duration above stall_err for an ERROR
    stall_tail: float = 0.2       # s at the end of the goal ignored (the error settles after the last point)
    stall_report_window: float = 30.0
    cm_overrun_frac: float = 0.2  # mean controller-manager period error above this fraction of the target period warns
    cm_window: float = 10.0       # s of periodicity samples used
    cm_min_samples: int = 3


@dataclass
class State:
    t0: float = 0.0
    joints: dict = field(default_factory=dict)       # name -> (pos, vel, effort)
    joint_t: float = None
    limits: dict = field(default_factory=dict)       # name -> dict(lower, upper, velocity, effort)
    controllers: list = None                          # [(name, type, state)] or None if never answered
    arm_joints: set = None                            # joints claimed by arm controllers; None = check all
    cm_missing: bool = False
    track: dict = field(default_factory=dict)         # controller -> (t, max abs error)
    track_bad_since: dict = field(default_factory=dict)
    err_hist: deque = field(default_factory=lambda: deque(maxlen=20000))   # every tracking-error sample, for --learn
    goal_err: list = field(default_factory=list)      # (t, max abs error) samples while a goal is executing
    stall_events: list = field(default_factory=list)  # (time reported, level, message) from goals that ended SUCCEEDED
    moveit_nodes: bool = None                         # None = not asked to check
    goal_active_since: float = None
    pos_hist: deque = field(default_factory=lambda: deque(maxlen=4000))
    js_times: deque = field(default_factory=lambda: deque(maxlen=6000))      # /joint_states receive times, for baselines
    logs: dict = field(default_factory=dict)          # LOG_* code -> [last message, [times]]
    baseline: dict = None                             # learned per-robot rates (baseline.py), or None
    aborts: deque = field(default_factory=deque)
    lag_hist: deque = field(default_factory=lambda: deque(maxlen=2000))   # (receive time, header-stamp lag in s)
    moveit_aborts: deque = field(default_factory=deque)                    # receive times of aborted /move_action goals
    planning_scene: bool = None                       # None = unknown; False = move_group is up but no scene is served
    eff_sat_since: dict = field(default_factory=dict)
    traj_action_pubs: dict = field(default_factory=dict)   # trajectory controller -> publishers on its action status topic
    cm_periods: deque = field(default_factory=lambda: deque(maxlen=500))   # (time, measured period s, target period s)
    moveit_ctrl_names: list = None                    # controller_names move_group was configured with (None = unknown)


JSON_SCHEMA = 1   # bump when a key of the --json finding objects is renamed or removed; adding keys does not bump it


def findings_json(findings):
    """The --json report line: a list of {schema, level, code, msg}. Consumers (armchaos) read `code`."""
    return json.dumps([{"schema": JSON_SCHEMA, "level": x.level, "code": x.code, "msg": x.msg} for x in findings])


def findings_envelope(findings):
    """The --json-envelope report line: the shared doctor schema (ros2-doctor-tools/docs/json_schema.md)."""
    from armdoc import _doctor_json as dj
    return json.dumps(dj.envelope("armdoc", dj.pkg_version("armdoc"), [(x.level, x.code, x.msg) for x in findings]))


def _num(v):
    """A finite float from a URDF attribute, None when it is missing or not a number (e.g. an unexpanded xacro ${...})."""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def parse_limits(urdf_xml):
    """Joint limits from a URDF string: {joint: {lower, upper, velocity, effort, continuous}} for joints with a <limit>,
    plus continuous joints without one (their values are None), so that their readings can be angle-wrapped."""
    out = {}
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return out
    for j in root.iter("joint"):
        lim = j.find("limit")
        if j.get("type") in ("fixed", "floating", "planar") or (lim is None and j.get("type") != "continuous"):
            continue
        g = lambda k: _num(lim.get(k)) if lim is not None else None
        out[j.get("name")] = dict(lower=g("lower"), upper=g("upper"), velocity=g("velocity"), effort=g("effort"),
                                  continuous=j.get("type") == "continuous")
    return out


def feed_log(s, msg, now):
    code = classify_log(msg)
    if code:
        entry = s.logs.setdefault(code, [msg, deque(maxlen=200)])
        entry[0] = msg
        entry[1].append(now)


def feed_cm_period(s, now, measured_s, target_s):
    """Record one controller-manager update-period sample: measured and target period in seconds."""
    if all(isinstance(x, (int, float)) and math.isfinite(x) and x > 0 for x in (measured_s, target_s)):
        s.cm_periods.append((now, float(measured_s), float(target_s)))


def parse_cm_diagnostic(values):
    """Pull (measured_s, target_s) out of a controller-manager diagnostic key/value dict, or None.
    Looks for a key with 'periodicity' and 'mean' (seconds or Hz is decided by the 'hz' suffix) and a 'rate'/'update_rate' key;
    the exact key names differ between ros2_control releases and are NOT yet checked against a running controller manager."""
    mean = rate = None
    unit_hz = False
    for k, v in values.items():
        kl = k.lower()
        try:
            x = float(v)
        except (TypeError, ValueError):
            continue
        if "periodicity" in kl and "mean" in kl:
            mean, unit_hz = x, "hz" in kl
        elif kl in ("update_rate", "rate", "controller_manager.update_rate"):
            rate = x
    if mean is None or rate is None or rate <= 0 or mean <= 0:
        return None
    return (1.0 / mean if unit_hz else mean), 1.0 / rate


def feed_joints(s, now, names, pos, vel, eff, lag=None):
    """Record one joint_states sample. `lag` is receive time minus header stamp in seconds, when known."""
    s.joint_t = now
    s.js_times.append(now)
    if lag is not None and math.isfinite(lag):
        s.lag_hist.append((now, lag))
    for i, n in enumerate(names):
        g = lambda a: a[i] if i < len(a) else float("nan")
        s.joints[n] = (g(pos), g(vel), g(eff))
    s.pos_hist.append((now, {n: s.joints[n][0] for n in names}))


def is_continuous(s, name):
    """True only when the URDF says the joint is continuous. A joint of unknown type is treated as limited."""
    return bool(s.limits.get(name, {}).get("continuous"))


def angle_step(a, b):
    """Shortest signed angle from a to b (rad), for readings that may jump by whole turns."""
    return math.remainder(b - a, 2 * math.pi)


def _moved(s, now, window):
    """Largest joint displacement over the last `window` seconds.

    On continuous joints the angle-wrapped steps between samples are summed, so a reading that flips between +pi and -pi
    is not motion, while a full turn still is (comparing only the two end poses would miss it).
    """
    win = [p for t, p in s.pos_hist if t >= now - window]
    if not win:
        return None
    old, cur = win[0], s.pos_hist[-1][1]

    def displacement(n):
        if not (is_continuous(s, n) and math.isfinite(old[n]) and math.isfinite(cur[n])):
            return abs(cur[n] - old[n])
        xs = [p[n] for p in win if n in p and math.isfinite(p[n])]
        return abs(sum(angle_step(a, b) for a, b in zip(xs, xs[1:])))

    return max((displacement(n) for n in cur if n in old), default=0.0)


def estimate_noise(s, now, c, joints=None):
    """Per-joint position noise (rad, one sigma) from the fourth difference over the last `noise_window` seconds.

    For white noise of sigma e the fourth difference (1, -4, 6, -4, 1) has variance 70 e^2, while smooth motion (even a
    fast acceleration) cancels out of it, so this separates jitter from movement.
    Samples are treated as evenly spaced, so groups of five that contain a gap (a dropped message: one interval above
    1.5x the median) are skipped, since a drop otherwise looks like a jump in a moving joint. On continuous joints each
    group is unwrapped first, so a reading that crosses +pi / -pi is not a jump either.
    Returns {} when there are too few samples or the stream is too slow (`noise_max_dt`).
    """
    win = [(t, p) for t, p in s.pos_hist if t >= now - c.noise_window]
    if len(win) < max(c.noise_min_samples, 6):
        return {}
    gaps = [win[i + 1][0] - win[i][0] for i in range(len(win) - 1)]
    dts = sorted(gaps)
    if not dts or dts[len(dts) // 2] > c.noise_max_dt:
        return {}
    max_gap = 1.5 * dts[len(dts) // 2]
    out = {}
    for n in win[-1][1]:
        if joints is not None and n not in joints:
            continue
        xs = [p.get(n, math.nan) for _, p in win]
        wrap = is_continuous(s, n)
        acc, k = 0.0, 0
        for i in range(len(xs) - 4):
            if max(gaps[i:i + 4]) > max_gap:
                continue
            group = xs[i:i + 5]
            if not all(math.isfinite(v) for v in group):
                continue
            if wrap:
                for j in range(1, 5):
                    group[j] = group[j - 1] + angle_step(group[j - 1], group[j])
            a, b, d, e, g = group
            h = a - 4 * b + 6 * d - 4 * e + g
            acc += h * h
            k += 1
        if k >= 5:
            out[n] = math.sqrt(acc / k / 70.0)
    return out


def is_arm_controller(name, typ):
    """Controllers that drive arm joints (not broadcasters, not grippers)."""
    if "broadcaster" in typ or "gripper" in name.lower() or "gripper" in typ.lower():
        return False
    return any(k in typ for k in ("trajectory", "effort", "position", "velocity", "impedance", "admittance"))


def looks_like_gripper(name):
    n = name.lower()
    return "gripper" in n or "finger" in n


def stall_then_succeeded(samples, t_start, t_end, c=Config()):
    """Did a goal that ended SUCCEEDED spend a long time far off its trajectory?

    `samples` is [(t, max abs tracking error in rad)] taken while the goal ran, `t_start`/`t_end` its bounds, all on one
    clock (use sim time in simulation). Samples in the last `stall_tail` seconds are ignored. Each sample holds its error
    until the next one. Returns None, or (level, message): WARN when the error stayed above `stall_err` for at least
    `stall_min_time`, ERROR when that was more than `stall_frac` of the goal's duration.
    """
    end = t_end - c.stall_tail
    dur = t_end - t_start
    pts = sorted(p for p in samples if t_start <= p[0] <= end and math.isfinite(p[1]))
    if dur <= 0 or len(pts) < 2:
        return None
    over, peak = 0.0, 0.0
    for (t, e), (t2, _) in zip(pts, pts[1:] + [(end, 0.0)]):
        peak = max(peak, e)
        if e > c.stall_err:
            over += max(0.0, min(t2, end) - t)
    if over < c.stall_min_time:
        return None
    level = ERROR if over > c.stall_frac * dur else WARN
    return level, (f"a goal reported SUCCEEDED but its tracking error was above {c.stall_err:g} rad for {over:.1f}s of "
                   f"{dur:.1f}s (peak {peak:.2f} rad): the joints stalled and the result hides it")


def update_arm_joints(previous, claimed):
    """Joints to check after a controller poll. An inactive controller claims no interfaces, so an empty `claimed`
    keeps the last known set instead of widening the checks to every joint (which would judge gripper fingers resting
    at their closed limit as arm joints). None until an arm controller has been seen active."""
    return set(claimed) if claimed else previous


def evaluate(s, now, c=Config()):
    f = []
    up = now - s.t0
    late = up > c.grace

    if s.joint_t is None:
        if late:
            f.append(Finding(ERROR, "JOINT_STATES_NONE", "no /joint_states received (joint_state_broadcaster not running, or the sim is paused)"))
    elif now - s.joint_t > c.stale:
        f.append(Finding(ERROR, "JOINT_STATES_STALE", f"/joint_states silent for {now - s.joint_t:.1f}s "
                         "(controller manager or joint_state_broadcaster is down)"))

    for code, (msg, times) in s.logs.items():
        recent = [t for t in times if now - t <= LOG_WINDOW_S]
        if recent:
            f.append(Finding(WARN, code, f"{len(recent)}x in the last {LOG_WINDOW_S:.0f}s: {msg[:140]}"))

    live = s.joint_t is not None and now - s.joint_t <= c.stale
    if live and s.baseline:
        from armdoc import baseline as bl
        f.extend(Finding(lv, code, msg) for lv, code, msg in bl.check(s.baseline, {'joint_states': s.js_times}, now))
    if live:
        for n, (p, v, e) in s.joints.items():
            if s.arm_joints is not None and n not in s.arm_joints:
                continue
            if not math.isfinite(p):
                f.append(Finding(ERROR, "JOINT_NAN", f"{n} position is NaN/inf (diverged controller or bad state)"))
                continue
            lim = s.limits.get(n)
            if not lim:
                continue
            lo, hi = lim.get("lower"), lim.get("upper")
            if lo is not None and hi is not None and not lim.get("continuous") and hi > lo:
                m = c.near_limit * (hi - lo)
                if p < lo or p > hi:
                    f.append(Finding(ERROR, "LIMIT_POS", f"{n} at {p:.3f} is outside its limits [{lo:.3f}, {hi:.3f}]"))
                elif (p < lo + m or p > hi - m) and not (s.arm_joints is None and looks_like_gripper(n)):
                    # arm joints not learned yet (e.g. attached while the arm controller was down): a gripper
                    # resting at its closed limit is normal, not a planning hazard
                    f.append(Finding(WARN, "NEAR_LIMIT", f"{n} at {p:.3f} is within {c.near_limit:.0%} of its "
                                     f"limit [{lo:.3f}, {hi:.3f}]; planners often fail here"))
            if lim.get("velocity") and math.isfinite(v) and abs(v) > lim["velocity"] * c.vel_margin:
                f.append(Finding(WARN, "LIMIT_VEL", f"{n} moving at {v:.2f} rad/s, limit {lim['velocity']:.2f}"))
            em = lim.get("effort")
            if em and math.isfinite(e) and abs(e) >= c.effort_frac * em:
                t0 = s.eff_sat_since.setdefault(n, now)
                if now - t0 >= c.effort_time:
                    f.append(Finding(WARN, "EFFORT_SAT", f"{n} pinned at {abs(e):.1f} of {em:.1f} N*m for "
                                     f"{now - t0:.0f}s (blocked by contact, or payload too heavy)"))
            else:
                s.eff_sat_since.pop(n, None)

    if live:
        noisy = {n: v for n, v in estimate_noise(s, now, c, s.arm_joints).items() if v > c.noise_rad}
        if noisy:
            n, v = max(noisy.items(), key=lambda kv: kv[1])
            more = f" (and {len(noisy) - 1} more)" if len(noisy) > 1 else ""
            f.append(Finding(WARN, "NOISY_JOINTS", f"{n} position jitter is about {v:.4f} rad{more}, above "
                             f"{c.noise_rad:g} rad (encoder or driver noise, or a loose connection)"))
        recent = sorted(l for t, l in s.lag_hist if t >= now - c.lag_window)
        if len(recent) >= 3 and recent[len(recent) // 2] > c.lag_max:
            f.append(Finding(WARN, "STREAM_LAG", f"/joint_states arrive {recent[len(recent) // 2]:.2f}s after their "
                             f"header stamp (limit {c.lag_max:g}s): controllers and planners see old data"))

    if s.cm_missing:
        if late:
            f.append(Finding(WARN, "NO_CONTROLLER_MANAGER", "/controller_manager/list_controllers is not answering"))
    elif s.controllers is not None:
        arm = [x for x in s.controllers if is_arm_controller(x[0], x[1])]
        for name, typ, st in s.controllers:
            if st != "active" and name in [a[0] for a in arm] and late:
                f.append(Finding(ERROR, "CTRL_INACTIVE", f"controller {name} ({typ}) is {st}, not active"))
        if arm and not any(x[2] == "active" for x in arm) and late:
            f.append(Finding(ERROR, "NO_ACTIVE_ARM_CTRL", "no arm controller is active, so nothing can move the arm"))

    if s.controllers is not None and late:
        active_traj = [n for n, t, st in s.controllers if st == "active" and "joint_trajectory" in t]
        for name in active_traj:
            if s.traj_action_pubs.get(name) == 0:
                f.append(Finding(ERROR, "NO_TRAJ_ACTION", f"controller {name} is active but its follow_joint_trajectory "
                                 "action server is not on the graph; MoveIt reports 'Action client not connected'"))
        if s.moveit_ctrl_names:
            known = {n for n, _, _ in s.controllers}
            missing = [n for n in s.moveit_ctrl_names if n not in known]
            if missing:
                f.append(Finding(ERROR, "MOVEIT_CTRL_MISMATCH", f"move_group is configured for controller(s) {missing} "
                                 f"that ros2_control does not have (it has {sorted(known)}); MoveIt cannot execute"))

    if s.moveit_nodes is False and late:
        f.append(Finding(ERROR, "NO_MOVE_GROUP", "no move_group node on the graph; MoveIt requests will time out"))

    if s.moveit_nodes is not None:
        while s.moveit_aborts and now - s.moveit_aborts[0] > c.moveit_window:
            s.moveit_aborts.popleft()
        if len(s.moveit_aborts) >= c.moveit_abort_count:
            f.append(Finding(WARN, "MOVEIT_PLAN_FAILED", f"{len(s.moveit_aborts)} MoveIt request(s) aborted in the "
                             f"last {c.moveit_window:.0f}s (planning or execution failed)"))
    if s.moveit_nodes and s.planning_scene is False and late:
        f.append(Finding(WARN, "NO_PLANNING_SCENE", "move_group is running but no planning scene is being "
                         "published or served; planning requests will fail or see an empty world"))

    for ctrl, (t, err) in s.track.items():
        if now - t > c.stale:
            continue
        if err > c.track_err:
            t0 = s.track_bad_since.setdefault(ctrl, now)
            if now - t0 >= c.track_time:
                f.append(Finding(WARN, "TRACKING_ERROR", f"{ctrl} tracking error {err:.3f} rad for {now - t0:.0f}s "
                                 "(gains too low, a collision, or the commanded path is too fast)"))
        else:
            s.track_bad_since.pop(ctrl, None)

    if s.goal_active_since is not None and now - s.goal_active_since >= c.stall_time:
        mv = _moved(s, now, c.stall_time)
        if mv is not None and mv < c.stall_dist:
            f.append(Finding(ERROR, "TRAJ_STALLED", f"a trajectory goal has been active for "
                             f"{now - s.goal_active_since:.0f}s but the joints moved {mv:.4f} rad"))

    recent = [(t, m, tg) for t, m, tg in s.cm_periods if now - t <= c.cm_window]
    if len(recent) >= c.cm_min_samples:
        err = sum(abs(m - tg) / tg for _, m, tg in recent) / len(recent)
        if err > c.cm_overrun_frac:
            f.append(Finding(WARN, "CM_OVERRUN", f"controller manager update period is off by {err * 100:.0f}% on average "
                             f"over {len(recent)} samples (target {recent[-1][2]:.4f}s, last measured {recent[-1][1]:.4f}s)"))

    s.stall_events[:] = [e for e in s.stall_events if now - e[0] <= c.stall_report_window]
    for _, lv, msg in s.stall_events:
        f.append(Finding(lv, "STALL_THEN_SUCCEEDED", msg))

    while s.aborts and now - s.aborts[0] > c.abort_window:
        s.aborts.popleft()
    if len(s.aborts) >= c.abort_count:
        f.append(Finding(WARN, "GOAL_ABORTS", f"{len(s.aborts)} trajectory goals aborted or cancelled in "
                         f"{c.abort_window:.0f}s (check limits, collisions and controller tolerances)"))
    return f


HINTS = {
    "LOG_PLAN_GOAL_INVALID": "MoveIt cannot sample a valid goal: the target pose is in collision, out of reach or outside joint limits; try another pose, check the planning scene and the IK solver settings",
    "LOG_START_STATE_BAD": "the planning start state is in collision or out of bounds: the arm is touching something in the scene, or joint_states disagrees with the model; check the planning scene and the joint limits",
    "LOG_START_DEVIATES": "the trajectory starts away from where the arm really is: stale joint_states, a controller that moved after planning, or too tight allowed_start_tolerance; re-plan, or check the joint_states rate",
    "LOG_NO_CONTROLLER": "move_group has no controller for the planned joints: compare moveit_controllers.yaml joint lists with the ros2_control controllers (armdoc also flags MOVEIT_CTRL_MISMATCH)",
    "LOG_ACTION_NOT_CONNECTED": "move_group cannot reach the controller's follow_joint_trajectory action: the controller is inactive or named differently from moveit_controllers.yaml; `ros2 control list_controllers`, `ros2 action list`",
    "LOG_ROBOT_STATE_STALE": "move_group is not getting fresh joint_states: the broadcaster is down, a clock mismatch (use_sim_time), or a remapped topic",
    "LOG_TOLERANCE_VIOLATED": "the arm did not follow the trajectory within tolerance: too tight path or goal tolerances, a slow or saturated joint, or load; loosen constraints.*_tolerance or slow the trajectory",
    "LOG_EXEC_ABORTED": "the controller aborted or rejected the trajectory: read the joint_trajectory_controller log just before this line (tolerance, invalid start, or an inactive state)",
    "RATE_DROP": "/joint_states is much slower than this arm's learned normal: check CPU load, the controller manager update rate or a throttled bridge; re-learn with --learn if the change is intended",
    "RATE_SPIKE": "/joint_states is much faster than this arm's learned normal: a duplicate publisher or a changed update_rate; re-learn with --learn if intended",
    "JOINT_STATES_NONE": "start joint_state_broadcaster (ros2 control load_controller --set-state active joint_state_broadcaster)",
    "JOINT_STATES_STALE": "check the controller manager and that the simulator is not paused",
    "JOINT_NAN": "restart the controller; lower gains or the control period if it diverged",
    "NEAR_LIMIT": "move the arm away from the joint limit before planning",
    "LIMIT_POS": "the arm is outside its URDF limits; reset the joint or widen the limit",
    "LIMIT_VEL": "slow the trajectory (velocity scaling) or raise the URDF velocity limit",
    "EFFORT_SAT": "something is blocking the joint, or the payload is too heavy",
    "NO_CONTROLLER_MANAGER": "start ros2_control_node, or pass --ns for a namespaced arm",
    "CTRL_INACTIVE": "ros2 control set_controller_state <name> active",
    "NO_ACTIVE_ARM_CTRL": "activate an arm controller (ros2 control list_controllers shows the state)",
    "NO_MOVE_GROUP": "launch move_group, or drop --moveit",
    "NO_TRAJ_ACTION": "the controller is active but did not create its action server: check its action_monitor / allow_partial_joints params and its log",
    "MOVEIT_CTRL_MISMATCH": "make controller_names in moveit_controllers.yaml match `ros2 control list_controllers` exactly",
    "TRACKING_ERROR": "raise controller gains, check for collisions, or slow the path",
    "STALL_THEN_SUCCEEDED": "the action result cannot be trusted here: check the goal tolerances (goal_time, stopped_velocity) and whether the arm hit something",
    "TRAJ_STALLED": "the controller accepted the goal but the joints do not move; check hardware or sim and the goal tolerances",
    "NOISY_JOINTS": "check the encoder cable and driver; if the arm is fine, raise --noise-rad or filter the joint states",
    "STREAM_LAG": "the driver or network is delaying joint states; check the CPU load, the DDS settings and the clock (use_sim_time)",
    "MOVEIT_PLAN_FAILED": "ros2 topic echo /move_action/_action/status, then check the start state, limits and collisions in the planning scene",
    "NO_PLANNING_SCENE": "check that move_group loaded its planning scene monitor (publish_planning_scene, robot_description_semantic)",
    "CM_OVERRUN": "the control loop misses its period: reduce CPU load, lower update_rate, or use a real-time kernel and priority for ros2_control_node",
    "GOAL_ABORTS": "check joint limits, collisions and goal_time / path tolerances in the controller config",
}


def verdict(findings):
    """READY when nothing blocks motion; the second item names blocking codes and warnings."""
    errors = [x.code for x in findings if x.level == ERROR]
    warns = [x.code for x in findings if x.level == WARN]
    return (not errors), errors, warns


def verdict_line(findings):
    ok, errors, warns = verdict(findings)
    if not ok:
        return f"NOT READY - {len(errors)} blocking: {', '.join(errors)}"
    return "READY" + (f" - {len(warns)} warning(s): {', '.join(warns)}" if warns else "")


def format_findings(findings, hints=False):
    out = []
    for x in findings:
        out.append(str(x))
        if hints and x.code in HINTS:
            out.append(f"        -> {HINTS[x.code]}")
    return "\n".join(out) if out else "OK    arm looks healthy"
