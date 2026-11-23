#!/usr/bin/env python3
"""Offline tests of teleop_gate.Gate (no ROS, no CAN):  python3 -m unittest discover -s tests  (in the repo root).
Ported from WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/test_spot_gate.py, the SPOT-only tests (cap unscrew,
collision guard, precision mode, SPOT mount frames) left out."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import arm_safety as S  # noqa: E402
import teleop_gate as G  # noqa: E402

Q = {'left': np.radians([0.0, 60.0, -60.0, 0.0, 30.0, 0.0]), 'right': np.radians([0.0, 60.0, -60.0, 0.0, -30.0, 0.0])}
CALM = np.array([0.1, 0.5, -1.0, 0.1, -1.2, 0.05])
NAMES = list(S.JOINT_NAMES)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def meas(q=None, cur=CALM, width=0.03, fresh=True, enabled=True):
    return dict(q=None if q is None else np.array(q, dtype=float), cur=np.array(cur, dtype=float), width=width,
                fresh=fresh, enabled=enabled)


class Rig:
    """A gate whose arms follow every move_js exactly (the measured joints are the last command)."""

    def __init__(self, sides=('left', 'right'), **kw):
        self.clock = Clock()
        self.q = {s: Q[s].copy() for s in sides}
        self.cur = {s: CALM.copy() for s in sides}
        self.width = {s: 0.03 for s in sides}
        self.gate = G.Gate(sides, self.q, clock=self.clock, **kw)
        self.sent, self.grips, self.alerts = {s: [] for s in sides}, [], []
        self.tick()

    def tick(self, n=1, dt=0.02, **kw):
        for _ in range(n):
            self.gate.control({s: meas(self.q[s], self.cur[s], self.width[s], **kw) for s in self.q})
            out, alerts = self.gate.drain()
            for item in out:
                if item[0] == 'move_js':
                    self.sent[item[1]].append(item[2])
                    self.q[item[1]] = item[2].copy()
                else:
                    self.grips.append(item[1:])
            self.alerts += alerts
            self.clock.t += dt

    def teleop(self, side, on):
        self.gate.on_flag(side, 'teleop', on)

    def send(self, side, q):
        self.gate.on_move_js(side, 'bridge', NAMES, list(q))

    def kinds(self):
        return [a[0] for a in self.alerts]


class StartAndLimitTest(unittest.TestCase):
    def test_waits_for_every_arm_enabled_and_fresh(self):
        clock = Clock()
        g = G.Gate(['left', 'right'], Q, clock=clock)
        g.control({'left': meas(Q['left']), 'right': meas(Q['right'], enabled=False)})
        g.on_move_js('left', 'bridge', NAMES, list(Q['left'] + 0.1))
        self.assertEqual((g.started, g.drain()), (False, ([], [])))
        g.control({'left': meas(Q['left']), 'right': meas(Q['right'])})
        self.assertTrue(g.started)
        self.assertEqual(g.drain()[1][0][0], 'start')

    def test_steps_at_most_1_rad_s_and_the_fast_home_is_slowed(self):
        r = Rig(['right'])
        r.teleop('right', False)
        q0 = Q['right'].copy()
        q0[1] = 1.5
        r.q['right'] = q0.copy()
        r.gate.arm['right'].q_cmd = q0.copy()
        for k in range(30):                                   # the bridge's home: 0.05 rad / 20 ms (2.5 rad/s)
            target = q0.copy()
            target[1] = max(0.0, 1.5 - 0.05 * (k + 1))
            r.send('right', target)
            r.tick()
        r.tick(60)
        steps = np.abs(np.diff(np.array([q0] + r.sent['right']), axis=0)).max(axis=1)
        self.assertLessEqual(steps.max(), S.MAX_STEP_RAD + 1e-12)
        self.assertAlmostEqual(r.q['right'][1], 0.0)
        self.assertGreaterEqual(len(r.sent['right']), 75)     # 1.5 rad at 1 rad/s, not 0.6 s

    def test_bad_inputs_dropped(self):
        r = Rig(['right'])
        r.teleop('right', True)
        bad = list(Q['right'])
        bad[2] = float('nan')
        r.gate.on_move_js('right', 'bridge', NAMES, bad)
        r.gate.on_move_js('right', 'bridge', NAMES[:5], list(Q['right'])[:5])
        r.send('right', Q['right'] + [0.05, 0, 0, 0, 0, 0])
        r.send('right', Q['right'] + [0.7, 0, 0, 0, 0, 0])       # same stream, 0.65 rad later: a glitch
        r.tick(10)
        self.assertAlmostEqual(r.q['right'][0], Q['right'][0] + 0.05)
        self.assertEqual(r.kinds().count('reject'), 1)          # rate-limited

    def test_stale_feedback_sends_nothing(self):
        r = Rig(['left'])
        r.teleop('left', True)
        r.send('left', Q['left'] + 0.05)
        r.tick(5, fresh=False)
        self.assertEqual(r.sent['left'], [])
        self.assertIn('stale', r.kinds())


class HoldTest(unittest.TestCase):
    def test_overload_drops_inputs_and_gripper_until_teleop_off_on(self):
        r = Rig(['left'])
        r.teleop('left', True)
        r.gate.on_gripper('left', ['gripper'], [0.031], [3.0])  # within 5 mm of the measured 30 mm: engaged
        r.cur['left'] = CALM + [0, 2.7, 0, 0, 0, 0]               # 3.2 A on J2
        r.tick()
        self.assertEqual(r.gate.arm['left'].state, 'overload')
        self.assertIn('overload', r.kinds())
        r.cur['left'] = CALM.copy()
        n = len(r.sent['left'])
        r.send('left', Q['left'] + 0.05)
        r.gate.on_gripper('left', ['gripper'], [0.07], [3.0])     # released trigger: must not open the gripper
        r.tick(40)
        self.assertIn(len(r.sent['left']) - n, (24, 25))         # only the HOLD re-send (0.5 s), no input followed
        self.assertEqual(r.grips, [('left', 0.031, 3.0)])
        r.teleop('left', False)
        r.teleop('left', True)                                    # teleop off -> on: re-arm
        self.assertEqual(r.gate.arm['left'].state, 'follow')
        r.gate.on_gripper('left', ['gripper'], [0.07], [3.0])     # still released: not engaged
        r.gate.on_gripper('left', ['gripper'], [0.034], [3.0])    # squeezed back to the measured width
        r.gate.on_gripper('left', ['gripper'], [0.05], [2.0])
        r.tick()
        self.assertEqual(r.grips[1:], [('left', 0.034, 3.0), ('left', 0.05, 2.0)])

    def test_teleop_off_keeps_the_gripper_as_it_is(self):
        r = Rig(['left'])
        r.teleop('left', True)
        r.gate.on_gripper('left', ['gripper'], [0.031], [3.0])    # engaged at the measured 30 mm
        r.teleop('left', False)
        r.gate.on_gripper('left', ['gripper'], [0.07], [3.0])     # teleop off, trigger released: stays closed
        r.teleop('left', True)
        r.gate.on_gripper('left', ['gripper'], [0.07], [3.0])     # back on, still released: not engaged
        r.tick()
        self.assertEqual(r.grips, [('left', 0.031, 3.0)])
        r.gate.on_gripper('left', ['gripper'], [0.033], [3.0])    # squeezed back to the measured width: follows again
        r.tick()
        self.assertEqual(r.grips[1:], [('left', 0.033, 3.0)])

    def test_gripper_clipped_to_the_gripper_max(self):
        r = Rig(['left'], grip_max_m=0.07)
        r.width['left'] = 0.07
        r.tick()
        r.teleop('left', True)
        r.gate.on_gripper('left', ['gripper'], [0.10], [3.0])     # the bridge's 100 mm: this gripper opens 70 mm
        self.assertEqual(r.grips + r.gate.drain()[0], [('grip', 'left', 0.07, 3.0)])

    def test_yield_alerts(self):
        r = Rig(['left'])
        r.cur['left'] = CALM + [0, 2.6, 0, 0, 0, 0]               # 3.1 A
        r.tick(30)                                                # HOLD, its 0.5 s re-send, then giving way
        self.assertIn('pushed', r.kinds())
        r.tick(60)                                                # 10 deg at 10 deg/s, then the end
        self.assertIn('at_end', r.kinds())
        self.assertIn('끝까지 밀림', r.gate.status()['msg'])


class DisplayAndFlagTest(unittest.TestCase):
    def test_stale_teleop_flag_counts_as_off(self):
        r = Rig(['left'])
        r.teleop('left', True)
        r.clock.t += 0.6                                          # no flag for 0.6 s: teleop counts as off
        r.gate.on_gripper('left', ['gripper'], [0.031], [3.0])    # so the trigger does not drive the gripper
        self.assertEqual(r.gate.drain()[0], [])

    def test_no_ready_pose(self):
        self.assertFalse(hasattr(G, 'READY') or hasattr(G.Gate, 'ready') or hasattr(G.Gate, 'on_handle'))

    def test_status_has_no_spot_parts(self):
        st = Rig(['left']).gate.status()
        self.assertEqual(set(st), {'started', 'firmware', 'arms', 'msg'})
        self.assertNotIn('precision', st['arms']['left'])
        self.assertNotIn('fine', st['arms']['left'])
        self.assertFalse(hasattr(G.Gate, 'on_fine'))


if __name__ == '__main__':
    unittest.main()
