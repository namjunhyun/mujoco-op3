"""동작 시퀀스가 안정적인지(넘어지지 않는지) headless로 검증."""
import numpy as np
import mujoco
import op3_control as op3


def target_at(t):
    """시간 t(초)에서의 목표 자세(20차원 ctrl)."""
    ctrl = op3.STAND_POSE.copy()
    # 0~2s: 그냥 서기
    # 2~6s: 스쿼트 2회 (sin)
    if 2.0 <= t < 6.0:
        depth = 0.5 * (1 - np.cos((t - 2.0) * np.pi))  # 0->1->0 ... 2주기
        ctrl += op3.squat_offset(np.clip(depth, 0, 1))
    # 6~9s: 팔 흔들기 + 고개 좌우 (균형 영향 적음)
    if 6.0 <= t < 9.0:
        swing = 0.6 * np.sin((t - 6.0) * 2 * np.pi)
        ctrl[op3.IDX["l_sho_pitch"]] = swing
        ctrl[op3.IDX["r_sho_pitch"]] = -swing
        ctrl[op3.IDX["head_pan"]] = 0.5 * np.sin((t - 6.0) * np.pi)
    return ctrl


def main():
    model, data = op3.load()
    mujoco.mj_resetData(model, data)
    # 시작 자세를 STAND_POSE로 세팅(관절 초기각도도 맞춰 부드럽게)
    data.ctrl[:] = op3.STAND_POSE
    mujoco.mj_forward(model, data)

    dur = 9.0
    steps = int(dur / model.opt.timestep)
    min_z = 1e9
    for i in range(steps):
        t = i * model.opt.timestep
        data.ctrl[:] = target_at(t)
        mujoco.mj_step(model, data)
        min_z = min(min_z, data.qpos[2])
        if data.qpos[2] < 0.15:           # 몸통이 너무 내려감 = 넘어짐
            print(f"[t={t:.2f}s] 넘어짐! z={data.qpos[2]:.3f}")
            return
    print(f"전체 {dur}s 완주. 몸통 최저 높이 z={min_z:.3f} m (>0.15 이면 안정)")
    print("=> 동작 시퀀스 안정적, 뷰어 데모 OK")


if __name__ == "__main__":
    main()
