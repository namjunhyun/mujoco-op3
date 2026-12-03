# ROBOTIS OP3 휴머노이드 제어 (MuJoCo)

MuJoCo 물리 시뮬레이터에서 ROBOTIS OP3 휴머노이드(20 자유도)를
position 제어로 균형 유지 및 동작 시퀀스를 수행하는 프로젝트.

![stand](shot_1_stand.png)

## 환경

- MuJoCo 3.9.0 (DeepMind, 오픈소스)
- Python 3.11 (conda env: `mujoco_op3`)
- 모델: [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) `robotis_op3`

## 설치

```bash
conda create -y -n mujoco_op3 python=3.11
conda activate mujoco_op3
pip install mujoco numpy pillow
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git
```

## 구성

| 파일 | 설명 |
|------|------|
| `reference/op3_control.py` | 공통 모듈: 모델 로드, 관절 이름↔인덱스 매핑, 자세 생성, 스쿼트 오프셋 |
| `reference/demo_viewer.py` | 대화형 3D 뷰어 데모 (차렷 → 스쿼트 → 팔 흔들기 → 고개) |
| `reference/verify_motion.py` | headless 안정성 검증 (넘어지지 않는지 몸통 높이로 판정) |
| `reference/check_stand.py` | 모델 로드/렌더 동작 확인 |
| `my_op3.py` · `my_op3_squat.py` · `squat.py` | 직접 작성한 차렷·스쿼트 실험 스크립트 |

## 실행

저장소 맨 위에서 실행합니다 (`mujoco_menagerie/` 를 여기에 clone).

```bash
conda activate mujoco_op3
python reference/demo_viewer.py     # 대화형 뷰어 (마우스 드래그=회전, 스크롤=줌, Space=정지)
python reference/verify_motion.py   # GUI 없이 안정성 검증
```

## 제어 방식

OP3의 20개 액추에이터는 모두 **position 타입**(`kp=21.1`, 토크한계 ±5 N·m)이라
`data.ctrl[i]`에 목표 관절각(rad)을 넣으면 내장 PD 제어기가 추종한다.

- **차렷 자세(STAND_POSE)**: 어깨 roll로 양팔을 몸통 옆으로 내려 안정화
- **스쿼트**: 무릎 굽힘 + 엉덩이/발목 보상으로 무게중심을 발 위에 유지
  (관절 부호는 시뮬레이션 탐색으로 안정 조합 `knee+ / hip− / ank+` 확정)
- **상체 동작**: 어깨 pitch sin파(팔 흔들기), head_pan(고개 좌우)

## 동작 스냅샷

| 차렷 | 스쿼트 | 팔 흔들기 |
|------|--------|-----------|
| ![](shot_1_stand.png) | ![](shot_2_squat.png) | ![](shot_3_swing.png) |
