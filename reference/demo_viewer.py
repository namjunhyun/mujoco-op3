"""ROBOTIS OP3 대화형 뷰어 데모.

실행: conda run -n mujoco_op3 python demo_viewer.py
조작: 마우스 드래그=회전, 스크롤=줌, 더블클릭=대상 추적, Space=일시정지

동작 시퀀스(무한 반복):
  0~2s  차렷 자세로 균형
  2~6s  스쿼트 2회
  6~9s  팔 흔들기 + 고개 좌우
"""
import time
import numpy as np
import mujoco
import mujoco.viewer
import op3_control as op3


def target_at(t):
    """시간 t(초, 0~9 반복)에서의 목표 자세."""
    t = t % 9.0
    ctrl = op3.STAND_POSE.copy()
    if 2.0 <= t < 6.0:
        depth = 0.5 * (1 - np.cos((t - 2.0) * np.pi))
        ctrl += op3.squat_offset(np.clip(depth, 0, 1))
    elif 6.0 <= t < 9.0:
        swing = 0.6 * np.sin((t - 6.0) * 2 * np.pi)
        ctrl[op3.IDX["l_sho_pitch"]] = swing
        ctrl[op3.IDX["r_sho_pitch"]] = -swing
        ctrl[op3.IDX["head_pan"]] = 0.5 * np.sin((t - 6.0) * np.pi)
    return ctrl


def main():
    model, data = op3.load()
    mujoco.mj_resetData(model, data)
    data.ctrl[:] = op3.STAND_POSE
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start = time.time()
        while viewer.is_running():
            t = time.time() - start
            data.ctrl[:] = target_at(t)
            mujoco.mj_step(model, data)
            viewer.sync()
            # 실시간 속도에 맞춰 살짝 쉬기
            time.sleep(max(0, model.opt.timestep - (time.time() - start - t)))


if __name__ == "__main__":
    main()
