# Gazebo SITL 브링업 파일 (PX4-Autopilot 쪽 작업분)

이 파일들은 `da-daka_Ai` 레포가 아니라 별도의 `PX4-Autopilot` 클론
(`Tools/simulation/gz`, detached HEAD)에서 작업한 실기체-조건 재현용
Gazebo 커스터마이징이다. 시간순 배경은 `project-log` 브랜치의
`PROJECT_LOG.md`를 참고.

## 구조

`original/`과 `modified/`를 분리해뒀다 — 둘 다 PX4-Autopilot 로컬
클론의 같은 detached HEAD 커밋 기준이고, `original/`은 이 브링업
작업을 시작하기 전 PX4가 원래 배포하는 파일 그대로(수정 원복용),
`modified/`은 지금 실제로 쓰고 있는 커스터마이징 버전이다.

- `original/models/x500/model.sdf`,
  `original/models/x500_base/model.sdf`,
  `original/worlds/default.sdf`,
  `original/airframes/4001_gz_x500`: PX4 기본 배포판 원본. 커스텀
  모델이 깨졌을 때 여기서 복사해서 복구하면 된다.
- `modified/models/x500/model.sdf`: 기본 x500 모델에 하향 LW20
  LiDAR와 mono_cam을 추가한 버전. PX4 자체 참조 모델
  `models/x500_lidar_down/model.sdf`와 라이다 pose를 바이트 단위로
  대조해 orientation은 정상임을 먼저 확인한 뒤 진행했다.
- `modified/models/x500_base/model.sdf`: 실측 질량/관성값 반영 +
  커스텀 `HaniumJetForce` 분사반동 플러그인 연결.
- `modified/worlds/default.sdf`: 태양광 패널 4개(정적 오브젝트,
  `solar_panel_1..4`, (5,5)/(5,-5)/(-5,5)/(-5,-5) 배치)를 추가한 월드.
  실기체 `panel_movement` 테스트의 패널 좌표가 여기서 그대로 옴.
- `modified/airframes/4001_gz_x500`: `param set-default
  SIM_GZ_EN_LIDAR 0` 추가. QGC 고도가 이륙 시 -300 m로 튀던 버그의
  근본 원인 (`GZBridge.cpp::laserScantoLidarSensorCallback`이 하향
  LiDAR 원시값을 검증 없이 EKF2 높이융합에 바로 먹임, 스폰 직후 불량
  판독값이 EKF 높이 추정을 오염) 수정을 위한 임시 조치. LiDAR를
  거리제어 실험에 실제로 쓰게 되면 `SIM_GZ_EN_LIDAR`를 다시 켜기 전에
  GZBridge 쪽에 range 유효성 검사를 추가해야 한다. `model.sdf` 값이
  바뀌면 `make px4_sitl gz_x500` 재빌드가 필요하다.
- `hanium_force_plugin/`: 분사 시 발생하는 반동력을 Gazebo 물리엔진에
  주입하는 커스텀 플러그인 소스 (`HaniumJetForce.cc` + 빌드용
  `CMakeLists.txt`). PX4 기본 배포판엔 없는 완전 신규 파일이라
  `original/`이 따로 없다. 실기체 분사 반동 보상 제어를 시뮬레이션에서
  먼저 실험하기 위한 것.

## 주의

- 이 파일들은 PX4-Autopilot 저장소를 대체하지 않는다 — 실제 빌드는
  로컬 `~/PX4-Autopilot` 클론에 그대로 적용된 상태에서
  `make px4_sitl gz_x500`로 진행한다.
- Gazebo 모터 플러그인 계수(`motorConstant` 등)는 실제 모터 추력
  [N]과 단위가 다르다 — 실기체 값을 그대로 대입하면 안 된다 (한 번
  이 실수로 모델이 깨진 적 있음). 기본 PX4 x500 참조값은
  `project-log` 브랜치의 `PROJECT_LOG.md`에 기록해뒀다.
