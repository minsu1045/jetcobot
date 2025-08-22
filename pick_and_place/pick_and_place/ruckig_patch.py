# ruckig_patch.py — 안정/부드러움 강화판
import math
import time
from typing import List
from ruckig import Ruckig, InputParameter, OutputParameter, Result

DOF = 6

# ===== 튜닝 파라미터 =====
DT = 0.02                       # Ruckig 내부 주기(권장: 0.02 → 50Hz)
TARGET_STREAM_HZ = 15         # 실제 컨트롤러로 보내는 전송 주파수(권장: 18~20Hz)
INNER_SPEED = 60                # pymycobot 전달 속도(권장: 50~70)
MIN_SPEED_SCALE = 0.35          # send_* speed가 너무 낮아도 최소 이 정도로 스케일

# 데드밴드(미세 변화는 전송 생략)
EPS_ANG = 0.5               # deg


# --- Joint limits (deg 기반) : 급발진 방지용 완만값 ---
MAX_VEL_DEG  = [50, 50, 50, 90, 90, 120]
MAX_ACC_DEG  = [150, 150, 150, 250, 250, 350]
MAX_JERK_DEG = [600, 600, 600, 900, 900, 1200]

# --- Pose-space limits [mm,mm,mm,deg,deg,deg] ---
POSE_VEL  = [70, 70, 70, 25, 25, 25]
POSE_ACC  = [160,160,160,80,80,80]
POSE_JERK = [900, 900, 900, 400, 400, 400]

def _swap_or_copy(inp: InputParameter, out: OutputParameter):
    try:
        inp.swap(out)
    except AttributeError:
        inp.current_position     = list(out.new_position)
        inp.current_velocity     = list(out.new_velocity)
        inp.current_acceleration = list(out.new_acceleration)

def _wrap_rpy(curr_xyzrpy: List[float], tgt_xyzrpy: List[float]) -> List[float]:
    # RPY 연속성 유지
    out = list(tgt_xyzrpy[:3])
    for i in range(3):
        c = float(curr_xyzrpy[3+i])
        t = float(tgt_xyzrpy[3+i])
        delta = ((t - c + 180.0) % 360.0) - 180.0
        out.append(c + delta)
    return out

def _need_send_angles(a: List[float], b: List[float]) -> bool:
    return any(abs(x - y) > EPS_ANG for x, y in zip(a, b))

def _need_send_coords(a: List[float], b: List[float]) -> bool:
    # a,b: [x,y,z, r,p,y]
    for i in range(3):
        if abs(a[i] - b[i]) > EPS_XYZ:
            return True
    for i in range(3, 6):
        if abs(a[i] - b[i]) > EPS_RPY:
            return True
    return False

def apply_ruckig_patch(mc, dt: float = DT, step_speed: int = INNER_SPEED):
    print("[Ruckig] apply_ruckig_patch() 시작")

    original_send_coords = mc.send_coords
    original_send_angles = mc.send_angles

    joint_otg = Ruckig(DOF, dt)
    pose_otg  = Ruckig(6, dt)

    # 전송 간격: dt 대비 목표 스트림 주파수에 맞춰 샘플 건너뛰기
    send_every = max(1, int(round(1.0 / (dt * TARGET_STREAM_HZ))))

    last_sent_angles = None
    last_sent_coords = None

    def ruckig_send_angles(angles: List[float], speed: int = 20):
        nonlocal last_sent_angles
        print("[Ruckig] ruckig_send_angles 호출됨")

        current = mc.get_angles()
        if not current or len(current) < DOF:
            return original_send_angles(angles, speed, _async=True)

        tgt_deg = list(angles[:DOF]) + current[len(angles[:DOF]):DOF] if len(angles) < DOF else list(angles[:DOF])

        if all(abs(t - c) < 1e-3 for t, c in zip(tgt_deg, current[:DOF])):
            return 0

        q0 = [math.radians(v) for v in current[:DOF]]
        qT = [math.radians(v) for v in tgt_deg]

        inp = InputParameter(DOF)
        out = OutputParameter(DOF)
        inp.current_position     = q0
        inp.current_velocity     = [0.0]*DOF
        inp.current_acceleration = [0.0]*DOF
        inp.target_position      = qT
        inp.target_velocity      = [0.0]*DOF
        inp.target_acceleration  = [0.0]*DOF

        s = max(MIN_SPEED_SCALE, min(float(speed)/100.0, 1.0))
        inp.max_velocity     = [math.radians(v*s) for v in MAX_VEL_DEG]
        inp.max_acceleration = [math.radians(a*s) for a in MAX_ACC_DEG]
        inp.max_jerk         = [math.radians(j*s) for j in MAX_JERK_DEG]

        k = 0
        while True:
            res = joint_otg.update(inp, out)
            q_next_deg = [round(math.degrees(v), 2) for v in out.new_position]

            k += 1
            if k % send_every == 0:
                if last_sent_angles is None or _need_send_angles(q_next_deg, last_sent_angles):
                    original_send_angles(q_next_deg, step_speed, _async=True)
                    last_sent_angles = q_next_deg

            if res == Result.Finished:
                break
            elif res == Result.Working:
                _swap_or_copy(inp, out)
                time.sleep(dt)
            else:
                print(f"[Ruckig] WARN: angles unexpected result={res}")
                break

        # 최종 스냅
        final_deg = [round(v, 2) for v in tgt_deg]
        if last_sent_angles is None or _need_send_angles(final_deg, last_sent_angles):
            original_send_angles(final_deg, max(30, step_speed), _async=True)
            last_sent_angles = final_deg

        # 잔여 응답 바이트 플러시(혼선 방지)
        try:
            mc._serial_port.reset_input_buffer()
        except Exception:
            pass
        return 0

    mc.send_angles = ruckig_send_angles
    #mc.send_coords = ruckig_send_coords
    mc._ruckig_patched = True
    print("[Ruckig] send_coords / send_angles 패치 완료 (stable-smooth)")
