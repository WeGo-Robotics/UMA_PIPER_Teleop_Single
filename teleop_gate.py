#!/usr/bin/env python3
"""Piper UMA teleop gate: every arm command of the UMA stack passes here. Without it nothing reaches the arms.

Taken from WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/spot_gate.py with the SPOT-only parts removed (cap
unscrew, two-arm collision guard, precision mode, control PC link).

One arm, named `single`: teleop.launch.py points the AgileX driver at /gate/move_js_single and
/gate/joint_states_single. The bridge (teleop targets, long-press J=0 home) and the trigger's gripper come through this
node (/control/move_js_single, /control/joint_states_single). Per arm (arm_safety.ArmSafety) it adds:
- name / NaN / limit checks and <= 1 rad/s steps (the driver sends a NaN or a missing joint to 0, the home in 0.6 s)
- the overload HOLD from motor current read straight from CAN (read only), the give-way, and alerts (UMA handle buzz,
  PC sound, this window)
- cmd_mode: js (default) sends move_js (the driver's JS mode, no planning); j sends the targets as
  /gate/joint_states_single, the driver's move_j
Stops hold in place. Nothing here sends e-stop or disable.

Keys (UMA_SDK): right handle inner key1 / outer key2, left inner key2 / outer key1; 0x01 single, 0x02 double, 0x03 long.
Inner single click = teleop on/off (vr_teleop), inner long = J=0 home (bridge); the outer key does nothing.
The gate itself takes no key. After a HOLD: teleop off -> on re-arms. Home does not.

    source /opt/ros/humble/setup.bash && source install/setup.bash
    /usr/bin/python3 teleop_gate.py --ros-args -p arm_can:=single_arm
Reads the firmware once at start (one query frame); otherwise the CAN readers only listen.
"""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_safety as S  # noqa: E402

ARM = 'single'           # the arm's name in every topic (/gate/move_js_single, /single_teleop_enable, /uma_single/...)
KO = {ARM: 'Piper', 'left': '왼팔', 'right': '오른팔'}   # the window's / alerts' label per arm name
STATE_KO = {'follow': '따라감', 'held': '고정', 'overload': '과부하 HOLD'}
POWER_W = (3.7, 1.37)    # supply power ~ 3.7 W + 1.37 W/A^2 x sum of motor current^2 (bench fit)

FLAG_STALE_S = 0.5       # an enable flag older than this counts as off (the teleop node publishes it at 20 Hz)
SAME_STREAM_S = 0.1      # an input this soon after the last one of its stream is checked for a > 0.5 rad jump
GRIP_ENGAGE_M = 0.005    # after a stop the trigger drives the gripper again once within this of the measured width
GRIP_EFFORT = (0.5, 3.0)  # N, the driver's range; 3.0 is the bridge's
PUSH_ALERT_S, END_ALERT_S = 1.0, 1.5


def power_w(cur):
    """The supply power estimate (W) from one arm's six motor currents (A)."""
    return POWER_W[0] + POWER_W[1] * float(np.sum(np.square(cur)))


class Gate:
    """The node's logic without ROS: inputs from the callbacks, control() at 50 Hz. Outputs go to self.out, alerts to
    self.alerts; the shell publishes and plays them (drain())."""

    def __init__(self, sides, q0, firmware=None, clock=time.monotonic, smooth_hz=0.0, grip_max_m=S.GRIP_MAX_M):
        self.sides = list(sides)
        self.arm = {s: S.ArmSafety(q0[s], smooth_hz) for s in self.sides}
        self.firmware, self.clock, self.grip_max_m = firmware, clock, grip_max_m
        self.lock = threading.RLock()
        self.flags = {}                    # (side, 'teleop') -> (value, time)
        self.prev = {}                     # (side, source) -> (q, time) of the last accepted input of that stream
        self.engaged = {s: False for s in self.sides}       # the trigger drives the gripper
        self.meas = {}
        self.out, self.alerts, self.alert_t = [], [], {}
        self.started = False
        self.msg = '시작 대기: 팔 enable과 피드백 확인 중'

    # ---- inputs (ROS callbacks) ----
    def flag(self, side, kind, now):
        v, t = self.flags.get((side, kind), (False, -1e9))
        return v and now - t <= FLAG_STALE_S

    def on_flag(self, side, kind, value):
        now = self.clock()
        with self.lock:
            was = self.flag(side, kind, now)
            self.flags[(side, kind)] = (bool(value), now)
            if value and not was and side in self.arm and self.started:
                self._rearm(side, now)

    def _rearm(self, side, now):
        m = self.meas.get(side)
        if not m or not m['fresh']:
            return self._alert('stale', side, f'{KO[side]} 다시 켜기 실패: 피드백 없음')
        self.arm[side].rearm(m['q'])
        self.engaged[side] = False
        for k in [k for k in self.prev if k[0] == side]:
            del self.prev[k]

    def on_move_js(self, side, source, names, positions):
        """The bridge: teleop targets while teleop is on, its long-press home while it is off."""
        now = self.clock()
        with self.lock:
            if side not in self.arm or not self.started:
                return
            p = self.prev.get((side, source))
            q, why = S.validate(names, positions, p[0] if p and now - p[1] <= SAME_STREAM_S else None)
            if q is None:
                return self._alert('reject', side, f'{KO[side]} {source} 명령 버림: {why}', every=1.0)
            self.prev[(side, source)] = (q, now)
            self.arm[side].command(q)

    def on_gripper(self, side, names, positions, efforts=()):
        w = S.gripper_width(names, positions, self.grip_max_m)
        if w is None or side not in self.arm:
            return
        with self.lock:
            # teleop off: the gripper stays as it is (released trigger must not open it); back on, the trigger takes
            # it again once within GRIP_ENGAGE_M of the measured width
            if not self.started or self.arm[side].state != 'follow' or not self.flag(side, 'teleop', self.clock()):
                self.engaged[side] = False
                return
            if not self.engaged[side]:
                meas_w = self.meas.get(side, {}).get('width')
                if meas_w is None or abs(w - meas_w) > GRIP_ENGAGE_M:
                    return
                self.engaged[side] = True
            e = dict(zip(names, efforts)).get('gripper', GRIP_EFFORT[1])
            e = GRIP_EFFORT[1] if not math.isfinite(e) else min(max(e, GRIP_EFFORT[0]), GRIP_EFFORT[1])
            self.out.append(('grip', side, w, e))

    # ---- loop ----
    def control(self, meas):
        """50 Hz: meas = side -> dict(q, cur, width, fresh, enabled) from CAN."""
        now = self.clock()
        with self.lock:
            self.meas = meas
            if not self.started:
                if not all(meas[s]['fresh'] and meas[s]['enabled'] for s in self.sides):
                    return
                self.started = True
                for s in self.sides:
                    q = np.clip(np.asarray(meas[s]['q'], dtype=float), S.LO, S.HI)
                    self.arm[s].q_cmd, self.arm[s].goal, self.arm[s].sent = q.copy(), q.copy(), q.copy()
                self._alert('start', None, '게이트 시작: 명령이 팔로 갑니다')
            for s in self.sides:
                m, a = meas[s], self.arm[s]
                ok = m['fresh'] and m['enabled']
                out = a.tick(now, m['q'] if ok else None, m['cur'] if ok else None)
                if out is not None:
                    self.out.append(('move_js', s, out))
                for e in a.events:
                    if e[0] == 'overload':
                        self._alert('overload', s, f'{KO[s]} 과부하 J{e[1] + 1} {e[2]:+.2f} A '
                                                   f'(한계 {S.OVERLOAD_A[e[1]]:g}) · 텔레옵 껐다 켜기')
                    elif e[0] == 'rearm':
                        self._alert('rearm', s, f'{KO[s]} 다시 따라감')
                a.events.clear()
                if a.state == 'overload' and a.at_end:
                    self._alert('at_end', s, f'{KO[s]} 끝까지 밀림 · 떼기 ({a.yield_deg:.0f}°)', every=END_ALERT_S)
                elif a.state == 'overload' and a.yielding:
                    self._alert('pushed', s, f'{KO[s]} 밀림 {a.yield_deg:.0f}°/10°', every=PUSH_ALERT_S)
                if not ok:
                    self._alert('stale', s, f'{KO[s]} 피드백 또는 enable 없음: 아무것도 안 보냄', every=2.0)

    # ---- outputs ----
    def _alert(self, kind, side, text, every=None):
        now = self.clock()
        if every is not None and now - self.alert_t.get((kind, side), -1e9) < every:
            return
        self.alert_t[(kind, side)] = now
        self.msg = text
        self.alerts.append((kind, side, text))

    def drain(self):
        with self.lock:
            out, alerts = self.out, self.alerts
            self.out, self.alerts = [], []
        return out, alerts

    def status(self):
        now = self.clock()
        with self.lock:
            arms = {}
            for s, a in self.arm.items():
                m = self.meas.get(s, {})
                cur = m.get('cur')
                arms[s] = dict(state=a.state, yield_deg=round(a.yield_deg, 1), at_end=a.at_end,
                               teleop=self.flag(s, 'teleop', now),
                               fresh=bool(m.get('fresh')), enabled=bool(m.get('enabled')), grip=self.engaged[s],
                               cur=None if cur is None else [round(float(c), 2) for c in cur],
                               power=None if cur is None else round(power_w(cur), 1),
                               q_deg=None if m.get('q') is None else [round(float(v), 2) for v in np.degrees(m['q'])])
            return dict(started=self.started, firmware=self.firmware, arms=arms, msg=self.msg)


# ---- the ROS / CAN shell ----
SOUNDS = {'overload': 'dialog-warning', 'pushed': 'bell', 'at_end': 'alarm-clock-elapsed',
          'stale': 'network-connectivity-lost', 'start': 'service-login'}
BUZZ = {'overload': [(0.1, 0.1)] * 3, 'pushed': [(0.08, 0.0)], 'at_end': [(1.0, 0.0)]}   # (on, off) s
WARN = ('overload', 'at_end', 'stale')


def open_reader(can, firmware='v188'):
    """A pyAgxArm connection that only listens (connect() starts the receive threads; nothing is sent)."""
    from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
    fw = getattr(PiperFW, firmware.upper(), PiperFW.V188)
    robot = AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.PIPER, firmeware_version=fw,
                                                           interface='socketcan', channel=can))
    robot.connect()
    gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
    deadline = time.monotonic() + 5.0
    while robot.get_joint_angles() is None:
        if time.monotonic() > deadline:
            raise TimeoutError(f'{can}: 5초 동안 관절 피드백 없음')
        time.sleep(0.02)
    return robot, gripper


def read_arm(robot, gripper, stale_s=0.5):
    now = time.time()                        # python-can stamps frames with the wall clock
    ja = robot.get_joint_angles()
    ms = [robot.get_motor_states(i) for i in range(1, 7)]
    ds = [robot.get_driver_states(i) for i in range(1, 7)]
    gs = gripper.get_gripper_status() if gripper is not None else None
    fresh = ja is not None and all(ms) and now - ja.timestamp < stale_s and all(now - m.timestamp < stale_s for m in ms)
    return dict(q=None if ja is None else np.array(ja.msg, dtype=float),
                cur=np.array([m.msg.current for m in ms]) if all(ms) else None,
                width=None if gs is None else float(gs.msg.value), fresh=bool(fresh),
                enabled=all(d is not None and d.msg.foc_status.driver_enable_status for d in ds))


def firmware_of(robot):
    t0 = time.monotonic()
    while robot.get_fps() <= 0 and time.monotonic() - t0 < 3.0:   # get_firmware drops answers until the FPS counter runs
        time.sleep(0.05)
    info = robot.get_firmware(timeout=3.0)
    m = re.match(r'S-V(\d+)\.(\d+)-(\d+)', (info or {}).get('software_version', ''))
    return tuple(int(x) for x in m.groups()) if m else None


def main(args=None):
    import queue
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool

    sys.path.insert(0, os.path.expanduser(os.environ.get('PYAGXARM_ROOT', str(HERE / 'third_party' / 'pyAgxArm'))))
    rclpy.init(args=args)
    node = Node('teleop_gate')
    P = node.declare_parameter
    sides = [ARM]
    cmd_mode = P('cmd_mode', 'js').value
    if cmd_mode not in ('js', 'j'):
        raise SystemExit(f'cmd_mode: js 또는 j ({cmd_mode})')
    cans = {ARM: P('arm_can', 'single_arm').value}
    fw_name = P('firmware_version', 'v188').value
    grip_max = float(P('gripper_max_m', S.GRIP_MAX_M).value)
    sound, buzz = bool(P('sound', True).value), bool(P('buzz', True).value)
    log = node.get_logger()

    readers = {s: open_reader(cans[s], fw_name) for s in sides}
    meas = {s: read_arm(*readers[s]) for s in sides}
    if any(meas[s]['q'] is None for s in sides):
        raise SystemExit(f'관절 피드백 없음: {cans} (CAN 이름·전원 확인)')
    fws = {s: firmware_of(readers[s][0]) for s in sides}
    log.info(f'펌웨어 {fws}')
    gate = Gate(sides, {s: meas[s]['q'] for s in sides}, fws,
                smooth_hz=float(P('smooth_hz', 5.0).value), grip_max_m=grip_max)

    pub_js = {s: node.create_publisher(JointState, f'/gate/move_js_{s}', 10) for s in sides}
    pub_grip = {s: node.create_publisher(JointState, f'/gate/joint_states_{s}', 10) for s in sides}
    pub_status = node.create_publisher(String, '/gate/status', 10)
    buzzers = {s: node.create_client(SetBool, f'/uma_{s}/enable_handle_motor') for s in sides}
    for s in sides:
        node.create_subscription(JointState, f'/control/move_js_{s}',
                                 lambda m, s=s: gate.on_move_js(s, 'bridge', m.name, m.position), 10)
        node.create_subscription(JointState, f'/control/joint_states_{s}',
                                 lambda m, s=s: gate.on_gripper(s, m.name, m.position, m.effort), 10)
        node.create_subscription(Bool, f'/{s}_teleop_enable', lambda m, s=s: gate.on_flag(s, 'teleop', m.data), 10)


    alive = threading.Event()
    alive.set()
    alerts = queue.Queue()

    def alerter():
        while alive.is_set():
            try:
                kind, side, text = alerts.get(timeout=0.2)
            except queue.Empty:
                continue
            if sound and kind in SOUNDS:
                subprocess.Popen(['paplay', f'/usr/share/sounds/freedesktop/stereo/{SOUNDS[kind]}.oga'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            client = buzzers.get(side)
            if buzz and kind in BUZZ and client is not None and client.service_is_ready():
                for on, off in BUZZ[kind]:
                    client.call_async(SetBool.Request(data=True))
                    time.sleep(on)
                    client.call_async(SetBool.Request(data=False))
                    time.sleep(off)

    def control_step(k):
        gate.control({s: read_arm(*readers[s]) for s in sides})
        out, new = gate.drain()
        stamp = node.get_clock().now().to_msg()
        for item in out:
            msg = JointState()
            msg.header.stamp = stamp
            if item[0] == 'move_js':
                msg.name, msg.position = list(S.JOINT_NAMES), [float(v) for v in item[2]]
                (pub_grip if cmd_mode == 'j' else pub_js)[item[1]].publish(msg)
            else:
                msg.name, msg.position, msg.effort = ['gripper'], [item[2]], [item[3]]
                pub_grip[item[1]].publish(msg)
        for kind, side, text in new:
            if kind in WARN:
                log.warn(text)                       # one call site per severity: rclpy refuses to mix them
            else:
                log.info(text)
            alerts.put((kind, side, text))
        if k % 5 == 0:
            pub_status.publish(String(data=json.dumps(gate.status(), ensure_ascii=False)))

    def control_loop():
        next_t, k, failed = time.monotonic(), 0, 0.0
        while alive.is_set() and rclpy.ok():
            k += 1
            try:
                control_step(k)
            except Exception as exc:                 # keep watching: a dead loop would leave the arms unguarded
                if time.monotonic() - failed > 2.0:
                    failed = time.monotonic()
                    log.error(f'제어 루프 오류 (계속 실행): {type(exc).__name__}: {exc}')
            next_t += 0.02
            delay = next_t - time.monotonic()
            if delay < -0.1:
                next_t = time.monotonic()
            time.sleep(max(0.0, delay))

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:            # Ctrl+C ended the context
            pass

    threads = [threading.Thread(target=f, daemon=True) for f in (spin, alerter, control_loop)]
    for t in threads:
        t.start()
    tau = gate.arm[sides[0]].tau
    log.info(f'게이트 실행: {sides}, 스무딩 {round(1 / (2 * math.pi * tau), 1) if tau else "끔"} Hz, '
             f'명령 {"move_js" if cmd_mode == "js" else "move_j (/gate/joint_states_single)"}, 그리퍼 최대 {grip_max * 1000:.0f} mm. '
             f'HOLD 뒤 텔레옵 껐다 켜기')

    def shutdown():
        alive.clear()
        for robot, _ in readers.values():
            robot.disconnect()
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    try:
        if os.environ.get('DISPLAY'):
            window(gate, sides, rclpy.ok)                    # Ctrl+C: rclpy's handler ends the context -> window closes
        else:
            while alive.is_set() and rclpy.ok():
                time.sleep(0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        shutdown()


def window(gate, sides, running=lambda: True):
    """A small status window: per arm state, current, power and the last message. Closing it stops the gate."""
    import tkinter as tk
    root = tk.Tk()
    root.title('Piper UMA 텔레옵 게이트')
    big, small = ('TkDefaultFont', 22, 'bold'), ('TkDefaultFont', 12)
    rows = {}
    for col, s in enumerate(sides):
        f = tk.Frame(root, padx=10, pady=8, relief='groove', borderwidth=2)
        f.grid(row=0, column=col, sticky='nsew')
        rows[s] = (tk.Label(f, text=KO[s], font=big, width=16), tk.Label(f, font=small, justify='left'))
        rows[s][0].pack()
        rows[s][1].pack()
    info = tk.Label(root, font=small, justify='left')
    info.grid(row=1, column=0, columnspan=len(sides), sticky='w', padx=10)
    msg = tk.Label(root, font=('TkDefaultFont', 14, 'bold'), wraplength=760, justify='left')
    msg.grid(row=2, column=0, columnspan=len(sides), sticky='w', padx=10, pady=6)

    def refresh():
        st = gate.status()
        for s in sides:
            a = st['arms'][s]
            color = {'follow': '#2e7d32', 'held': '#546e7a', 'overload': '#c62828'}[a['state']]
            text = STATE_KO[a['state']] + (f' · 밀림 {a["yield_deg"]:.0f}°' if a['state'] == 'overload' else '')
            if a['at_end']:
                text = '끝까지 밀림 · 떼기'
            rows[s][0].config(text=f'{KO[s]}: {text}', fg='white', bg=color if a['fresh'] else '#9e9e9e')
            rows[s][1].config(text=f'텔레옵 {"켬" if a["teleop"] else "끔"}'
                              + f' · 그리퍼 {"따라감" if a["grip"] else "멈춤"}'
                              + ('' if a['fresh'] and a['enabled'] else ' · 피드백/enable 없음')
                              + ('' if not a['cur'] else
                                 '\n전류 최대 J{0} {1:+.2f} A · 전력 약 {2:.0f} W'.format(
                                     int(np.argmax(np.abs(a['cur']))) + 1, a['cur'][int(np.argmax(np.abs(a['cur'])))],
                                     a['power'])))
        total = sum(st['arms'][s]['power'] or 0.0 for s in sides)
        fw = ', '.join(f'{KO[s]} S-V{".".join(map(str, v))}' if v else f'{KO[s]} ?'
                       for s, v in (st['firmware'] or {}).items())
        info.config(text=f'팔 전력 합 약 {total:.0f} W (추정)   펌웨어: {fw or "?"}')
        msg.config(text=st['msg'])
        if running():
            root.after(200, refresh)
        else:
            root.destroy()

    refresh()
    root.mainloop()


if __name__ == '__main__':
    main()
