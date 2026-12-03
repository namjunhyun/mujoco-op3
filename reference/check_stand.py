"""OP3가 기본 자세로 서 있는지 headless로 검증 + 렌더 이미지 저장."""
import numpy as np
import mujoco

MODEL = "mujoco_menagerie/robotis_op3/scene.xml"

model = mujoco.MjModel.from_xml_path(MODEL)
data = mujoco.MjData(model)
mujoco.mj_resetData(model, data)
mujoco.mj_forward(model, data)

# 시작 몸통 높이 (free joint의 z 위치 = qpos[2])
start_z = data.qpos[2]

# 목표 자세 = 0 (곧게 선 자세). position 액추에이터라 ctrl=목표각.
target = np.zeros(model.nu)
data.ctrl[:] = target

# 3초 시뮬레이션
steps = int(3.0 / model.opt.timestep)
for _ in range(steps):
    mujoco.mj_step(model, data)

end_z = data.qpos[2]
print(f"timestep = {model.opt.timestep}s, 총 {steps} 스텝 (3초)")
print(f"시작 몸통 높이 z = {start_z:.3f} m")
print(f"3초 후 몸통 높이 z = {end_z:.3f} m")
print("=> 넘어짐" if end_z < start_z - 0.1 else "=> 서 있음(안정)")

# 렌더 이미지 저장 (headless)
renderer = mujoco.Renderer(model, height=480, width=640)
renderer.update_scene(data, camera=-1)
pixels = renderer.render()
try:
    from PIL import Image
    Image.fromarray(pixels).save("op3_render.png")
    print("렌더 이미지 저장: op3_render.png")
except ImportError:
    np.save("op3_render.npy", pixels)
    print("PIL 없음 -> op3_render.npy 저장")
