#!/usr/bin/env python3
"""Offline tests of arm_safety (no ROS, no CAN):  python3 -m unittest discover -s tests  (in the repo root).
Ported from WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/test_arm_safety.py, the cap tests left out."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import arm_safety as S  # noqa: E402

Q0 = np.radians([0.0, 60.0, -60.0, 0.0, 30.0, 0.0])
CALM = [0.1, 0.5, -1.0, 0.1, -1.2, 0.05]          # the bench arm at rest (A)


def names_pos(q, order=S.JOINT_NAMES, extra=()):
    d = dict(zip(S.JOINT_NAMES, q))
    names = list(order) + [n for n, _ in extra]
    return names, [d[n] for n in order] + [v for _, v in extra]


def amps(**joint):
    c = list(CALM)
    for k, v in joint.items():
        c[int(k[1]) - 1] = v
    return c


class HelpersTest(unittest.TestCase):
    def test_step_toward_keeps_direction_and_lands(self):
        step = S.step_toward(np.zeros(3), [0.1, -0.05, 0.0], 0.02)
        self.assertTrue(np.isclose(np.max(np.abs(step)), 0.02))
        np.testing.assert_allclose(step / step[0], [1.0, -0.5, 0.0])
        np.testing.assert_array_equal(S.step_toward([0.1, 0.2, 0.3], [0.11, 0.2, 0.3], 0.02), [0.11, 0.2, 0.3])

    def test_ik_reject(self):
        lo, hi = -np.ones(3), np.ones(3)
        self.assertIsNone(S.ik_reject(np.zeros(3), [0.1, -0.2, 0.3], lo, hi))
        self.assertEqual(S.ik_reject(np.zeros(3), [0.6, 0.0, 0.0], lo, hi), 'ik_jump')
        self.assertEqual(S.ik_reject(np.zeros(3), [np.nan, 0.0, 0.0], lo, hi), 'ik_invalid')
        self.assertEqual(S.ik_reject(np.full(3, 0.9), [1.1, 0.9, 0.9], lo, hi), 'ik_invalid')

    def test_overload_joint(self):
        self.assertIsNone(S.overload_joint([0.5, 2.9, -2.9, 0.0, 2.4, 0.1]))
        self.assertEqual(S.overload_joint([0.5, 1.0, -3.2, 0.0, 2.6, 0.1]), 2)
        self.assertIsNone(S.overload_joint([np.nan] * 6))


class ValidateTest(unittest.TestCase):
    def test_by_name_any_order_extra_ignored(self):
        order = list(reversed(S.JOINT_NAMES))
        q, why = S.validate(*names_pos(Q0, order, extra=(('gripper', 0.03), ('joint7', 1.0))))
        self.assertIsNone(why)
        np.testing.assert_allclose(q, Q0)

    def test_missing_nan_jump(self):
        names, pos = names_pos(Q0)
        self.assertEqual(S.validate(names[:5], pos[:5])[1], 'missing_joint')
        pos_nan = list(pos)
        pos_nan[2] = float('nan')
        self.assertEqual(S.validate(names, pos_nan)[1], 'nan')
        far = Q0 + [0.0, 0.6, 0.0, 0.0, 0.0, 0.0]
        self.assertEqual(S.validate(*names_pos(far), prev=Q0)[1], 'ik_jump')
        self.assertIsNone(S.validate(*names_pos(far))[1])     # no previous input of this stream: no jump test

    def test_clip_on_limits(self):
        q, why = S.validate(*names_pos([0.0, -0.01, 0.02, 0.0, 0.0, 0.0]))   # the bridge's J = 0 home from feedback
        self.assertIsNone(why)
        self.assertEqual((q[1], q[2]), (0.0, 0.0))

    def test_gripper_width(self):
        self.assertEqual(S.GRIP_MAX_M, 0.07)                   # AgileX standard gripper
        self.assertEqual(S.gripper_width(['gripper'], [0.15]), S.GRIP_MAX_M)
        self.assertEqual(S.gripper_width(['gripper'], [0.09], max_m=0.10), 0.09)
        self.assertEqual(S.gripper_width(['gripper'], [-0.01]), 0.0)
        self.assertIsNone(S.gripper_width(['gripper'], [float('nan')]))
        self.assertIsNone(S.gripper_width(['joint1'], [0.0]))


class FollowTest(unittest.TestCase):
    def test_steps_at_most_max_and_idles(self):
        a = S.ArmSafety(Q0)
        self.assertIsNone(a.tick(0.0, Q0, CALM))                      # nothing to do: nothing sent
        a.command(Q0 + [0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
        out = [a.tick(0.02 * k, Q0, CALM) for k in range(1, 7)]
        steps = [np.abs(b - c).max() for b, c in zip([Q0] + out[:-2], out[:-1])]
        self.assertTrue(all(s <= S.MAX_STEP_RAD + 1e-12 for s in steps))
        np.testing.assert_allclose(out[4], Q0 + [0.1, 0, 0, 0, 0, 0])  # lands exactly
        self.assertIsNone(out[5])

    def test_smoothing_starts_and_stops_gently_and_holds_at_once(self):
        a = S.ArmSafety(Q0, smooth_hz=5.0)
        goal = Q0 + [0.5, 0, 0, 0, 0, 0]
        a.command(goal)
        out, last = [], Q0
        for k in range(1, 200):
            q = a.tick(0.02 * k, Q0, CALM)
            if q is not None:
                self.assertLessEqual(np.abs(q - last).max(), S.MAX_STEP_RAD + 1e-12)   # never faster than 1 rad/s
                out.append(q)
                last = q
        steps = np.abs(np.diff(np.vstack([Q0] + out), axis=0)).max(axis=1)
        self.assertLess(steps[0], 0.3 * S.MAX_STEP_RAD)                # eases in
        self.assertLess(steps[-1], 0.1 * S.MAX_STEP_RAD)               # eases out
        np.testing.assert_allclose(out[-1], goal)                      # lands exactly, then sends nothing
        self.assertLess(len(out), 60)
        a.command(Q0)
        for k in range(200, 210):
            a.tick(0.02 * k, Q0, CALM)
        hold = a.tick(0.02 * 210, a.sent, amps(j2=3.1))               # overload: the HOLD goes out unfiltered
        np.testing.assert_allclose(hold, a.q_cmd)
        self.assertEqual(a.state, 'overload')

    def test_no_hold_under_the_limits_either_sign(self):
        a = S.ArmSafety(Q0)
        for c in (amps(j2=2.9), amps(j2=-2.9), amps(j5=-2.4), amps(j6=1.9)):
            a.tick(0.0, Q0, c)
        self.assertEqual(a.state, 'follow')

    def test_stale_sends_nothing(self):
        a = S.ArmSafety(Q0)
        a.command(Q0 + 0.1)
        self.assertIsNone(a.tick(0.0, None, CALM))
        self.assertIsNone(a.tick(0.0, Q0, None))
        self.assertEqual(a.state, 'follow')

    def test_never_commands_past_a_limit(self):
        past = Q0.copy()
        past[4] = S.LO[4] - 0.03
        a = S.ArmSafety(Q0)
        a.rearm(past)
        self.assertGreaterEqual(a.q_cmd[4], S.LO[4])
        a.command(past + [0, 0, 0, 0, -0.1, 0])
        out = a.tick(0.0, past, CALM)
        self.assertTrue(out is None or out[4] >= S.LO[4])


class OverloadTest(unittest.TestCase):
    def pushed(self):
        """Commanded J2 70 deg, the arm stopped at 60 (pushing): J2 3.1 A."""
        a = S.ArmSafety(Q0)
        a.q_cmd = Q0 + np.radians([0, 10, 0, 0, 0, 0])
        a.goal = a.q_cmd.copy()
        return a, a.tick(1.0, Q0, amps(j2=3.1))

    def test_hold_backs_off_along_the_way_and_resends(self):
        a, out = self.pushed()
        self.assertEqual(a.state, 'overload')
        self.assertEqual(a.events, [('overload', 1, 3.1)])
        np.testing.assert_allclose(out, Q0 - [0, S.OVERLOAD_BACKOFF_RAD, 0, 0, 0, 0])
        np.testing.assert_allclose(a.tick(1.2, Q0, CALM), out)         # re-sent for HOLD_RESEND_S
        self.assertFalse(a.command(Q0))                                # inputs dropped
        self.assertIsNone(a.tick(1.6, Q0, CALM))                       # then quiet when nothing pushes

    def test_gives_way_against_the_current_to_10_deg(self):
        a, out = self.pushed()
        first = a.tick(1.6, Q0, amps(j2=3.0))
        self.assertAlmostEqual(first[1], out[1] - 0.0035)              # positive current: J2 target goes down
        self.assertTrue(a.yielding)
        for k in range(100):
            a.tick(1.62 + 0.02 * k, Q0, amps(j2=3.0))
        self.assertAlmostEqual(a.q_cmd[1], a.q_hold[1] - S.OVERLOAD_YIELD_RAD, places=6)
        self.assertTrue(a.at_end)
        self.assertIn(('yield_end', 1), a.events)
        self.assertAlmostEqual(a.yield_deg, math.degrees(S.OVERLOAD_YIELD_RAD), places=3)
        self.assertEqual([e for e in a.events if e[0] == 'overload'], [('overload', 1, 3.1)])   # one HOLD only

    def test_rearm_then_a_new_hold(self):
        a, _ = self.pushed()
        a.tick(1.6, Q0, amps(j3=-3.5))                                 # held: a second overload only yields
        self.assertEqual(sum(e[0] == 'overload' for e in a.events), 1)
        a.rearm(Q0)
        self.assertEqual(a.state, 'follow')
        np.testing.assert_allclose(a.q_cmd, Q0)
        a.tick(2.0, Q0, amps(j3=-3.5))
        self.assertEqual(a.state, 'overload')
        self.assertEqual(sum(e[0] == 'overload' for e in a.events), 2)

    def test_held_arm_is_watched_too(self):
        a = S.ArmSafety(Q0)
        a.hold()
        self.assertIsNone(a.tick(0.0, Q0, CALM))
        self.assertIsNotNone(a.tick(0.02, Q0 + [0, 0, 0, 0, 0.01, 0], amps(j5=-2.7)))
        self.assertEqual((a.state, a.events), ('overload', [('overload', 4, -2.7)]))


if __name__ == '__main__':
    unittest.main()
