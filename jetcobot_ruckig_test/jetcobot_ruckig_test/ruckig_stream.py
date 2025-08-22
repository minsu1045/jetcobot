#!/usr/bin/env python3
import time, math, sys, os, yaml
from typing import List
from ament_index_python.packages import get_package_share_directory
from ruckig import Ruckig, InputParameter, OutputParameter, Result
from pymycobot.mycobot280 import MyCobot280

def deg2rad(xs: List[float]) -> List[float]:
    return [math.radians(v) for v in xs]
def rad2deg(xs: List[float]) -> List[float]:
    return [math.degrees(v) for v in xs]

def load_yaml(rel):
    pkg_share = get_package_share_directory('jetcobot_ruckig_test')
    with open(os.path.join(pkg_share, 'config', rel), 'r') as f:
        return yaml.safe_load(f)

def main():
    limits = load_yaml('limits.yaml')
    wp     = load_yaml('waypoints.yaml')

    dof = int(limits['dof'])
    dt  = float(limits['control_dt'])
    port= limits['port']; baud = int(limits['baud'])
    max_vel  = [float(x) for x in limits['max_velocity']]
    max_acc  = [float(x) for x in limits['max_acceleration']]
    max_jerk = [float(x) for x in limits['max_jerk']]

    start_deg = [float(x) for x in wp['start_deg']]
    waypoints_deg = [[float(y) for y in x] for x in wp['waypoints_deg']]
    speed = int(wp.get('speed', 50))

    if len(sys.argv) > 1:
        port = sys.argv[1]

    mc = MyCobot280(port, baud)
    time.sleep(0.3)
    try: mc.power_on()
    except Exception: pass
    time.sleep(0.3)

    otg = Ruckig(dof, dt)
    ip, op = InputParameter(dof), OutputParameter(dof)

    ip.current_position     = deg2rad(start_deg)
    ip.current_velocity     = [0.0]*dof
    ip.current_acceleration = [0.0]*dof
    ip.max_velocity, ip.max_acceleration, ip.max_jerk = max_vel, max_acc, max_jerk

    print(f"▶ Ruckig streaming | port={port}, dt={dt}, speed={speed}")
    try:
        for idx, wpd in enumerate(waypoints_deg, start=1):
            ip.target_position     = deg2rad(wpd)
            ip.target_velocity     = [0.0]*dof
            ip.target_acceleration = [0.0]*dof

            while True:
                res = otg.update(ip, op)
                mc.send_angles(rad2deg(op.new_position), speed)
                ip.current_position     = op.new_position
                ip.current_velocity     = op.new_velocity
                ip.current_acceleration = op.new_acceleration
                if res == Result.Finished:
                    print(f"  ✓ waypoint {idx} done")
                    break
                time.sleep(dt)
            time.sleep(0.2)
        print("✅ All waypoints finished")
    except KeyboardInterrupt:
        print("\n⛔ Interrupted")
    finally:
        pass
