#!/usr/bin/env python3
"""텔레옵 신호 추적: UMA 입력 -> vr_teleop 출력 -> 게이트 출력 -> Piper 실제 각도 를 나란히 기록 (읽기 전용).

    python3 teleop_diag.py [seconds]      # 기본 20

화면에 0.5초마다 J1~J6 를 출력하고, 끝나면 CSV(~/teleop_diag_*.csv) 와 요약(관절별 변화량)을 남긴다.
명령을 보내지 않으므로 텔레옵 중에 같이 돌려도 된다.
"""
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

side = "single"
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0

TOPICS = {
    "uma": f"/uma_{side}/joint_piper",       # UMA J1~J3 (Piper 기준으로 변환된 값, uma_sign 적용 전)
    "teleop": f"/control/joint_states_{side}_raw",  # vr_teleop(J1~J3 FK 매핑 + J4~J6 IK) 출력
    "bridge": f"/control/move_js_{side}",       # 텔레옵이 켜져 있을 때 브리지가 넘긴 목표 (게이트 입력)
    "gate": f"/gate/move_js_{side}",            # 게이트가 드라이버로 보낸 목표
    "arm": f"/feedback/joint_states_{side}",    # Piper 실제 각도
}


class Diag(Node):
    def __init__(self):
        super().__init__("teleop_diag")
        self.last = {k: None for k in TOPICS}
        self.count = {k: 0 for k in TOPICS}
        self.enabled = None
        for k, t in TOPICS.items():
            self.create_subscription(JointState, t, lambda m, k=k: self.on(k, m), 10)
        self.create_subscription(Bool, f"/{side}_teleop_enable", self.on_en, 10)

    def on(self, k, m):
        self.last[k] = [math.degrees(v) for v in m.position[:6]]
        self.count[k] += 1

    def on_en(self, m):
        self.enabled = m.data


def fmt(v, n=6):
    if v is None:
        return "  (수신 없음)"
    return " ".join(f"{x:7.1f}" for x in v[:n])


def main():
    rclpy.init()
    node = Diag()
    path = os.path.expanduser(f"~/teleop_diag_{time.strftime('%H%M%S')}.csv")
    rows, t0, next_print = [], time.monotonic(), 0.0
    print(f"{secs:.0f}초 기록. 텔레옵을 켜고 UMA 를 앞뒤/위아래로 크게 움직여 보세요. (단위: deg)\n")
    while rclpy.ok() and time.monotonic() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.02)
        t = time.monotonic() - t0
        row = [round(t, 3), node.enabled]
        for k in TOPICS:
            v = node.last[k] or []
            row += [round(x, 2) for x in v[:6]] + [None] * (6 - len(v[:6]))
        rows.append(row)
        if t >= next_print:
            next_print += 0.5
            print(f"t={t:5.1f}s teleop={'ON ' if node.enabled else 'off'}")
            print(f"   UMA J1~J3 : {fmt(node.last['uma'], 3)}")
            print(f"   텔레옵출력: {fmt(node.last['teleop'])}")
            print(f"   브리지출력: {fmt(node.last['bridge'])}")
            print(f"   게이트출력: {fmt(node.last['gate'])}")
            print(f"   Piper실제 : {fmt(node.last['arm'])}")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "teleop_enable"] + [f"{k}_J{i}" for k in TOPICS for i in range(1, 7)])
        w.writerows(rows)

    print("\n===== 요약: 기록 중 각 관절이 움직인 범위 (max-min, deg) =====")
    print("            " + "".join(f"{'J' + str(i):>8}" for i in range(1, 7)) + "   수신 수")
    for ki, k in enumerate(TOPICS):
        col = 2 + ki * 6
        spans = []
        for j in range(6):
            vals = [r[col + j] for r in rows if r[col + j] is not None]
            spans.append(f"{max(vals) - min(vals):8.1f}" if vals else f"{'-':>8}")
        print(f"{k:>10}: " + "".join(spans) + f"   {node.count[k]}")
    print(f"\nCSV: {path}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
