import mujoco
import mujoco.viewer



 # 1) 로봇 "설계도"를 XML에서 읽어온다  -> MjModel

model = mujoco.MjModel.from_xml_path("mujoco_menagerie/robotis_op3/scene.xml")

  # 2) 로봇의 "현재 상태"(관절 각도, 속도 등)를 담는 그릇 -> MjData
data = mujoco.MjData(model)


# --- 차렷 자세: 양팔을 몸통 옆으로 내리기 ---
data.ctrl[3] = 1.4    # 왼쪽 어깨 roll  (l_sho_roll) → 팔 내림
data.ctrl[6] = -1.4   # 오른쪽 어깨 roll (r_sho_roll) → 팔 내림
data.ctrl[4] = -0.3   # 왼쪽 팔꿈치  (l_el) 살짝 굽힘
data.ctrl[7] = 0.3    # 오른쪽 팔꿈치 (r_el) 살짝 굽힘

  # 3) 뷰어를 열어 시뮬레이션을 보여준다 (중력이 작동함!)
mujoco.viewer.launch(model, data)