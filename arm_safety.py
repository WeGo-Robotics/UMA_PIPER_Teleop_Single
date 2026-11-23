"""One Piper arm's command safety: what the gate (teleop_gate.py) sends to the arm. numpy only, no ROS, no SDK.

Taken from WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/arm_safety.py and pico_teleop_safety.py, with the cap
unscrew and the two-arm collision guard removed. Limits and behaviour are unchanged.

States:
  follow    targets accepted, stepped toward at <= 1 rad/s (MAX_STEP_RAD per 50 Hz tick), optionally smoothed
  held      nothing sent: the arm keeps its last target; still watched, an overload HOLDs it as in follow
  overload  a joint over OVERLOAD_A: the measured joints backed off up to 1 deg along the way the arm came, re-sent for
            HOLD_RESEND_S, then the arm gives way to what pushes it, up to 10 deg. Inputs dropped until rearm()
Stops never e-stop or disable: they hold in place (a Piper dropped by a disable falls).
"""
from __future__ import annotations

import math

import numpy as np

JOINT_NAMES = [f'joint{i}' for i in range(1, 7)]
# pyAgxArm's PIPER limits: J1 +-150, J2 0..180, J3 -170..0, J4 +-100, J5 +-70, J6 +-120 deg
LO = np.array([-2.617994, 0.0, -2.967060, -1.745330, -1.221730, -2.094396])
HI = np.array([2.617994, 3.141593, 0.0, 1.745330, 1.221730, 2.094396])
GRIP_MAX_M = 0.07       # AgileX standard gripper: 70 mm (the gate's gripper_max_m parameter overrides it)

JUMP_REJECT_RAD = 0.5   # an input this far from the same stream's last one is a glitch / IK branch flip: refused
MAX_STEP_RAD = 0.02     # largest-joint step per 50 Hz tick = 1 rad/s
TICK_S = 0.02           # the 50 Hz control tick MAX_STEP_RAD is per
HOLD_RESEND_S = 0.5     # the HOLD target is re-sent this long, so one lost frame cannot leave the arm on the old target
# per-joint |motor current| (A) that HOLDs the arm (a collision or a push). At rest J2 0.6, J3 0.9, J5 1.2-1.4 A.
# Current, not the SDK's effort (piper_sdk and pyAgxArm scale J1-J3 4x apart).
OVERLOAD_A = (3.0, 3.0, 3.0, 2.0, 2.5, 2.0)
OVERLOAD_BACKOFF_RAD = 0.017   # how far the HOLD backs off along the way the arm came (1 deg per joint)
# after an overload, a joint still over OVERLOAD_RELEASE x its limit moves its target OVERLOAD_YIELD_STEP_RAD per tick
# against its current (10 deg/s), at most OVERLOAD_YIELD_RAD (10 deg) from the HOLD's target
OVERLOAD_RELEASE, OVERLOAD_YIELD_STEP_RAD, OVERLOAD_YIELD_RAD = 0.9, 0.0035, 0.1745


def ik_reject(previous, solution, lo, hi, reject: float = JUMP_REJECT_RAD) -> str | None:
    """Why a target cannot be used, None if it can: ik_invalid (NaN, wrong size, past a limit) or ik_jump."""
    solution = None if solution is None else np.asarray(solution, dtype=float)
    if (solution is None or solution.shape != np.shape(previous) or not np.isfinite(solution).all()
            or np.any(solution < lo - 1e-5) or np.any(solution > hi + 1e-5)):
        return 'ik_invalid'
    if np.any(np.abs(solution - previous) > reject):
        return 'ik_jump'
    return None


def step_toward(current, target, max_step: float = MAX_STEP_RAD) -> np.ndarray:
    """At most max_step on the joint that moves most, every joint by the same fraction (the step keeps its direction)."""
    current, target = np.asarray(current, dtype=float), np.asarray(target, dtype=float)
    delta = target - current
    peak = float(np.max(np.abs(delta)))
    return target.copy() if peak <= max_step else current + delta * (max_step / peak)


def overload_joint(current, limit=OVERLOAD_A) -> int | None:
    """The first joint (0-based) whose |motor current| is over its limit, None if none is (a NaN never is)."""
    over = np.flatnonzero(np.abs(np.asarray(current, dtype=float)) > np.asarray(limit, dtype=float))
    return int(over[0]) if over.size else None


def overload_yield(current, q, q_hold, lo, hi, limit=OVERLOAD_A):
    """The next target of an arm held by an overload, None if nothing moves: each joint still over OVERLOAD_RELEASE x its
    limit steps against its current's sign (it gives way to what pushes it), within OVERLOAD_YIELD_RAD of q_hold."""
    current, q = np.asarray(current, dtype=float), np.asarray(q, dtype=float)
    push = np.abs(current) > OVERLOAD_RELEASE * np.asarray(limit, dtype=float)  # a NaN never pushes
    if not push.any():
        return None
    target = np.clip(q - np.where(push, np.sign(current) * OVERLOAD_YIELD_STEP_RAD, 0.0),
                     np.maximum(lo, q_hold - OVERLOAD_YIELD_RAD), np.minimum(hi, q_hold + OVERLOAD_YIELD_RAD))
    return None if np.array_equal(target, q) else target


def validate(names, positions, prev=None):
    """(q, None) for a usable arm target, else (None, reason). Joints are taken by name (others ignored: the bridge's
    9-value home, the gripper), NaN is refused (the driver turns it into 0), values are clipped to the limits (J2 and J3
    sit on theirs at J = 0), and a jump over 0.5 rad from prev (the same stream's last input) is refused."""
    pos = dict(zip(names, positions))
    if any(n not in pos for n in JOINT_NAMES):
        return None, 'missing_joint'
    q = np.array([pos[n] for n in JOINT_NAMES], dtype=float)
    if not np.isfinite(q).all():
        return None, 'nan'
    q = np.clip(q, LO, HI)
    reason = None if prev is None else ik_reject(prev, q, LO, HI)
    return (None, reason) if reason else (q, None)


def gripper_width(names, positions, max_m=GRIP_MAX_M):
    """The 'gripper' width (m) clipped to 0..max_m; None if absent or not finite."""
    w = dict(zip(names, positions)).get('gripper')
    return None if w is None or not math.isfinite(w) else min(max(float(w), 0.0), max_m)


class ArmSafety:
    def __init__(self, q0, smooth_hz=0.0):
        self.state = 'follow'
        self.q_cmd = np.array(q0, dtype=float)    # where the 1 rad/s command is
        self.sent = self.q_cmd.copy()              # what the arm was last told (or is at, before anything was sent)
        self.tau = 1.0 / (2 * math.pi * smooth_hz) if smooth_hz else 0.0
        self.alpha = TICK_S / (self.tau + TICK_S)  # per tick, not per second: a late tick must not step further
        self.lag = None                            # (y1, y2) of the output filter
        self.goal = self.q_cmd.copy()              # where follow heads
        self.q_hold = None
        self.hold_until = 0.0
        self.yielding = False
        self.yield_deg = 0.0
        self.at_end = False
        self.events = []                           # (kind, ...) for the gate's alerts; the gate drains it

    def command(self, q):
        """A validated target (clipped to the limits once more). Dropped (False) unless following."""
        if self.state != 'follow':
            return False
        self.goal = np.clip(np.asarray(q, dtype=float), LO, HI)
        return True

    def tick(self, now, q_meas, current):
        """50 Hz: the target to send now, or None (send nothing, the arm keeps its last target). No fresh joints or current
        (None) -> None: never move blind."""
        if q_meas is None or current is None:
            return None
        cur = np.asarray(current, dtype=float)
        if self.state == 'overload':
            out = self._overload_tick(now, cur)
            if out is not None:
                self.sent, self.lag = out.copy(), None
            return out
        j = overload_joint(cur, OVERLOAD_A)        # follow and held alike: a held arm can be pushed too
        if j is not None:
            self._enter_overload(now, q_meas)
            self.events.append(('overload', j, float(cur[j])))
            self.sent, self.lag = self.q_cmd.copy(), None
            return self.q_cmd.copy()
        if self.state == 'held':
            return None
        self.q_cmd = step_toward(self.q_cmd, self.goal, MAX_STEP_RAD)
        out = self._smooth() if self.tau else self.q_cmd
        if np.array_equal(out, self.sent):
            return None
        self.sent = out.copy()
        return out.copy()

    def _smooth(self):
        """Two first-order lags of q_cmd, one step a tick: never a bigger step than q_cmd takes, always on its way."""
        y1, y2 = self.lag if self.lag is not None else (self.sent, self.sent)
        y1 = y1 + self.alpha * (self.q_cmd - y1)
        y2 = y2 + self.alpha * (y1 - y2)
        if np.abs(y2 - self.q_cmd).max() < 1e-4:   # settled: land on it, then nothing more to send
            y1, y2 = self.q_cmd.copy(), self.q_cmd.copy()
        self.lag = (y1, y2)
        return y2

    def _enter_overload(self, now, q_meas):
        q_meas = np.asarray(q_meas, dtype=float)
        hold = q_meas - np.clip(self.q_cmd - q_meas, -OVERLOAD_BACKOFF_RAD, OVERLOAD_BACKOFF_RAD)
        self.q_hold = np.clip(hold, LO, HI)
        self.q_cmd, self.goal = self.q_hold.copy(), self.q_hold.copy()
        self.hold_until = now + HOLD_RESEND_S
        self.state = 'overload'
        self.yielding, self.yield_deg, self.at_end = False, 0.0, False

    def _overload_tick(self, now, cur):
        if now < self.hold_until:
            return self.q_cmd.copy()
        q = overload_yield(cur, self.q_cmd, self.q_hold, LO, HI, OVERLOAD_A)
        self.yielding = q is not None
        if q is not None:
            self.q_cmd = q
        off = np.abs(self.q_cmd - self.q_hold)
        self.yield_deg = float(np.degrees(off.max()))
        push = np.abs(cur) > OVERLOAD_RELEASE * np.asarray(OVERLOAD_A)
        end = np.flatnonzero(push & (off >= OVERLOAD_YIELD_RAD - 1e-4))
        if end.size and not self.at_end:
            self.events.append(('yield_end', int(end[0])))
        self.at_end = bool(end.size)
        return None if q is None else q.copy()

    def rearm(self, q_meas):
        """Follow again from where the arm is (the operator's teleop off -> on). A measured joint can sit a hair past its
        limit (J3 at 0, a pushed arm): the command starts from the limit, never past it."""
        self.state = 'follow'
        q = np.clip(np.asarray(q_meas, dtype=float), LO, HI)
        self.q_cmd, self.goal, self.sent, self.lag = q.copy(), q.copy(), q.copy(), None
        self.q_hold, self.yielding, self.yield_deg, self.at_end = None, False, 0.0, False
        self.events.append(('rearm',))

    def hold(self):
        """Stop sending; the arm keeps its last target (with smoothing, behind q_cmd: q_cmd goes back to it)."""
        self.state, self.yielding = 'held', False
        self.q_cmd, self.lag = self.sent.copy(), None
