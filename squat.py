import time
import numpy as np
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("mujoco_menagerie/robotis_op3/scene.xml")
data = mujoco.MjData(model)

# passive 뷰어 = 물리를 "우리가 직접" 돌리는 모드
with mujoco.viewer.launch_passive(model, data) as viewer:
    start = time.time()
    while viewer.is_running():          # 창이 열려있는 동안 반복
        t = time.time() - start         # 시작 후 경과 시간(초)

        # --- 1) 차렷 자세 유지 (팔 내리기) ---
        data.ctrl[3] = 1.4
        data.ctrl[6] = -1.4
        data.ctrl[4] = -0.3
        data.ctrl[7] = 0.3

        # --- 2) 스쿼트: 시간에 따라 다리 관절을 굽혔다 폈다 ---
        depth = 0.5 * (1 - np.cos(t * 1.5))   # 0~1 사이를 천천히 왕복
        data.ctrl[11] = 1.2 * depth   # 왼 무릎   (l_knee)
        data.ctrl[17] = 1.2 * depth   # 오른 무릎 (r_knee)
        data.ctrl[10] = -0.6 * depth  # 왼 엉덩이 (l_hip_pitch)
        data.ctrl[16] = -0.6 * depth  # 오른 엉덩이(r_hip_pitch)
        data.ctrl[12] = -0.6 * depth   # 왼 발목   (l_ank_pitch)
        data.ctrl[18] = -0.6 * depth   # 오른 발목 (r_ank_pitch)

        # --- 3) 물리 한 스텝 진행 + 화면 갱신 ---
        mujoco.mj_step(model, data)     # 물리 1칸 전진
        viewer.sync()                   # 화면에 반영
        time.sleep(model.opt.timestep)  # 실시간 속도 맞추기
