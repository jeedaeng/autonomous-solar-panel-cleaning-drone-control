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

`original/models/x500/model.sdf`, `original/models/x500_base/model.sdf`,
`original/worlds/default.sdf`, `original/airframes/4001_gz_x500`는 PX4
기본 배포판 원본이다 — 커스텀 모델이 깨졌을 때 여기서 복사해서
복구하면 된다.

## 파일별 변경 내역 (`original/` → `modified/`)

### `models/x500/model.sdf`

4개 로터 전부 모터 상수를 조정했고, 하향 LiDAR + 카메라를 새로 붙였다.

- 로터 0: `maxRotVelocity` 1000.0 → **1100.0**,
  `motorConstant` 8.54858e-06 → **1.15e-5**
- 로터 1~3: `maxRotVelocity` 1000.0 → **1100.0**,
  `motorConstant` 8.54858e-06 → **1.30e-5** (로터 0과 계수가 다름 —
  실측 추력 밸런스 맞추다 로터별로 값이 갈렸다)
- 파일 끝에 새 블록 추가(기존 로터/질량 설정은 안 건드림):
  - `LW20` 하향 LiDAR: `base_link` 기준 `pose: 0 0 -0.079 0 1.57 0`,
    `lidar_sensor_link`(질량 0.001 kg, `gpu_lidar` 타입, 단일 레이,
    range 0.1~100 m, `update_rate=50`)를 fixed joint로 고정
  - `mono_cam`: `pose: 0 0 .10 0 1.5707 0`, `CameraJoint`로 `base_link`에
    fixed 고정

### `models/x500_base/model.sdf`

질량/관성, 모터암 위치, 분사반동 플러그인까지 세 군데가 바뀌었다.

- 질량: `2.0` → **`2.7`** kg (실측값)
- 관성: `ixx` `0.02166666...` → **`0.11`**, `iyy` 동일하게
  `0.02166666...` → **`0.11`**, `izz` `0.04` → **`0.20`**
- 모터암 4개 pose (대각 배치, 원점 대비 XY 거리 0.174 → **0.24301068**로
  전부 확대, Z는 0.06 → **0.03**로 낮춤):
  - `(0.174, -0.174, 0.06)` → `(0.24301068, -0.24301068, 0.03)`
  - `(-0.174, 0.174, 0.06)` → `(-0.24301068, 0.24301068, 0.03)`
  - `(0.174, 0.174, 0.06)` → `(0.24301068, 0.24301068, 0.03)`
  - `(-0.174, -0.174, 0.06)` → `(-0.24301068, -0.24301068, 0.03)`
- `</model>` 닫기 직전에 `HaniumJetForce` 플러그인 블록 신규 추가:
  ```xml
  <plugin filename="libHaniumJetForce.so" name="HaniumJetForce">
    <link_name>base_link</link_name>
    <force>9.0</force>
    <nozzle_down_deg>90.0</nozzle_down_deg>
    <duration>3.0</duration>
    <trigger_topic>/hanium/spray_trigger</trigger_topic>
  </plugin>
  ```
  `/hanium/spray_trigger` 토픽으로 트리거되면 `base_link`에 9.0 N을
  아래로 90도 방향, 3초간 가하는 방식.

### `worlds/default.sdf`

태양광 패널 4개를 정적 오브젝트로 새로 추가했다 (기존 월드 구성은
그대로 두고 뒤에 이어붙임). 4개 전부 크기 `1.6 × 1.0 × 0.05`,
`-0.5236 rad`(≈ -30°) 기울기로 동일하고 위치만 다르다:

- `solar_panel_1`: `pose: 5 5 0.42 0 -0.5236 0`
- `solar_panel_2`: `pose: 5 -5 0.42 0 -0.5236 0`
- `solar_panel_3`: `pose: -5 5 0.42 0 -0.5236 0`
- `solar_panel_4`: `pose: -5 -5 0.42 0 -0.5236 0`

실기체 `panel_movement` 테스트의 패널 좌표(`(5,5)/(5,-5)/(-5,5)/(-5,-5)`)가
바로 이 4개 pose에서 그대로 옴.

### `airframes/4001_gz_x500`

파일 끝에 6줄 추가, 기존 내용은 안 건드림:

```sh
# x500 model.sdf now has a custom downward LW20 lidar (for future distance-control
# work), but GZBridge feeds its raw range straight into EKF2 height fusion with no
# NaN/out-of-range gating (GZBridge.cpp laserScantoLidarSensorCallback). A bad/no-hit
# reading right after spawn can send the EKF height estimate to -300m in QGC before
# it self-corrects. Disable lidar->EKF2 fusion until the sensor is actually needed.
param set-default SIM_GZ_EN_LIDAR 0
```

QGC 고도가 이륙 시 -300 m로 튀던 버그의 근본 원인
(`GZBridge.cpp::laserScantoLidarSensorCallback`이 하향 LiDAR 원시값을
검증 없이 EKF2 높이융합에 바로 먹임, 스폰 직후 불량 판독값이 EKF 높이
추정을 오염) 수정을 위한 임시 조치. LiDAR를 거리제어 실험에 실제로
쓰게 되면 `SIM_GZ_EN_LIDAR`를 다시 켜기 전에 GZBridge 쪽에 range
유효성 검사를 추가해야 한다. `model.sdf` 값이 바뀌면
`make px4_sitl gz_x500` 재빌드가 필요하다.

### `hanium_force_plugin/`

분사 시 발생하는 반동력을 Gazebo 물리엔진에 주입하는 커스텀 플러그인
소스 (`HaniumJetForce.cc` + 빌드용 `CMakeLists.txt`). PX4 기본
배포판엔 없는 완전 신규 파일이라 `original/`이 따로 없다. 실기체 분사
반동 보상 제어를 시뮬레이션에서 먼저 실험하기 위한 것. `x500_base`의
`libHaniumJetForce.so` 플러그인 블록이 이 소스를 빌드한 결과물을
가리킨다.

## 주의

- 이 파일들은 PX4-Autopilot 저장소를 대체하지 않는다 — 실제 빌드는
  로컬 `~/PX4-Autopilot` 클론에 그대로 적용된 상태에서
  `make px4_sitl gz_x500`로 진행한다.
- Gazebo 모터 플러그인 계수(`motorConstant` 등)는 실제 모터 추력
  [N]과 단위가 다르다 — 실기체 값을 그대로 대입하면 안 된다 (한 번
  이 실수로 모델이 깨진 적 있음). 기본 PX4 x500 참조값은
  `project-log` 브랜치의 `PROJECT_LOG.md`에 기록해뒀다.
