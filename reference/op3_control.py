"""ROBOTIS OP3 제어 공통 모듈.

- position 액추에이터(kp=21.1, 토크 ±5N·m)를 사용하므로
  data.ctrl[i] 에 '목표 관절각(rad)' 을 넣으면 내장 PD 제어기가 추종한다.
- 관절 이름으로 ctrl 인덱스를 찾아 직관적으로 자세를 만든다.
"""
import numpy as np
import mujoco

MODEL_PATH = "mujoco_menagerie/robotis_op3/scene.xml"

# 액추에이터(=관절) 이름 목록. 순서가 곧 ctrl 인덱스.
ACT_NAMES = [
    "head_pan", "head_tilt",
    "l_sho_pitch", "l_sho_roll", "l_el",
    "r_sho_pitch", "r_sho_roll", "r_el",
    "l_hip_yaw", "l_hip_roll", "l_hip_pitch", "l_knee", "l_ank_pitch", "l_ank_roll",
    "r_hip_yaw", "r_hip_roll", "r_hip_pitch", "r_knee", "r_ank_pitch", "r_ank_roll",
]
IDX = {name: i for i, name in enumerate(ACT_NAMES)}


def load():
    """모델/데이터 로드."""
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)
    return model, data


def make_pose(**joint_angles):
    """관절 이름=각도(rad) 로 20차원 ctrl 벡터를 만든다. 지정 안 한 관절은 0."""
    ctrl = np.zeros(len(ACT_NAMES))
    for name, angle in joint_angles.items():
        ctrl[IDX[name]] = angle
    return ctrl


# 안정적으로 서 있는 '차렷' 자세: 팔을 몸통 옆으로 내림.
# (0자세는 팔을 T자로 벌린 상태이므로 sho_roll 로 내린다)
STAND_POSE = make_pose(
    l_sho_roll=1.4,  l_el=-0.3,
    r_sho_roll=-1.4, r_el=0.3,
)


def squat_offset(depth):
    """스쿼트 깊이(0~1)에 따른 다리 관절 오프셋. 무릎 굽힘+발목/엉덩이 보상."""
    knee = 1.2 * depth          # 무릎 굽힘
    hip = -0.6 * depth          # 엉덩이로 상체 앞 보상
    ank = 0.6 * depth           # 발목으로 발바닥 유지 (부호: 시뮬로 검증됨)
    return make_pose(
        l_hip_pitch=hip, l_knee=knee, l_ank_pitch=ank,
        r_hip_pitch=hip, r_knee=knee, r_ank_pitch=ank,
    )
