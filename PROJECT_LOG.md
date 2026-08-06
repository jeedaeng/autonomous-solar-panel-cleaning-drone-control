# DA-DAKA 프로젝트 진행 기록

팀 다-닦아(DA-DAKA) 태양광 패널 청소 드론 프로젝트. 목표는 Gazebo에서
실기체 조건을 최대한 재현해 PID를 튜닝한 뒤, 실기체에서 안정적인
호버링 + 분사 실험까지 진행하는 것. 이 문서는 프로젝트를 처음
논의한 시점부터 지금까지의 작업을 시간순으로 정리한 기록이다.

## 기체/배선 구성

- 전력계: Battery → PM07(PDB) → ESC → Motor
- 제어계: Pixhawk(비행controller) + Raspberry Pi(companion computer) +
  GPS/Compass + RC 수신기 + 텔레메트리
- ESC 신호선은 Pixhawk IO PWM OUT M1–M4로, PM07은 ESC 전원 분배,
  Pixhawk 본체 전원은 POWER1, Raspberry Pi는 별도 UBEC으로 급전
- 커스텀 X500 기반 쿼드콥터, 실측 질량 약 2.7–2.8 kg, 모터 대각거리
  687.338 mm, 중심-모터 거리 343.669 mm
- 실기체 모터 암 길이 오차(~1 mm), 무게중심/프레임 레이아웃 관련 이슈
  진행 중 확인됨

## Gazebo/PX4 SITL 브링업

- 커스텀 x500 `model.sdf`에 실기체 추력값을 그대로 넣었다가 깨짐 —
  Gazebo 모터 플러그인 계수와 실제 뉴턴 단위 추력은 같은 값이 아님.
  기본 PX4 x500 모터 플러그인 값(복구용): `timeConstantUp=0.0125`,
  `timeConstantDown=0.025`, `maxRotVelocity=1000.0`,
  `motorConstant=8.54858e-06`, `momentConstant=0.016`,
  `rotorDragCoefficient=8.06428e-05`, `rollingMomentCoefficient=1e-06`,
  `rotorVelocitySlowdownSim=10`, `motorType=velocity`
- Gazebo 튜닝으로 얻은 PID 후보값: `MC_ROLLRATE_P=0.15`,
  `MC_ROLLRATE_I=0.20`, `MC_ROLLRATE_D=0.0030`, `MC_PITCHRATE_P=0.12`,
  `MC_PITCHRATE_D=0.0030`, `MC_ROLL_P=4.0`, `MC_PITCH_P=4.0`,
  `MPC_ACC_HOR_MAX=3.0`, `MPC_JERK_AUTO/MAX=6.0`,
  `MPC_XY_VEL_P_ACC=1.50`, `MPC_XY_VEL_MAX=4.0`
- `x500/model.sdf`에 하향 LW20 LiDAR + mono_cam 추가, `x500_base/model.sdf`에
  실측 질량/관성값과 커스텀 `HaniumJetForce` 분사반동 플러그인 추가,
  `worlds/default.sdf`에 태양광 패널 4개(정적 오브젝트) 배치
- **버그 수정 — QGC 고도가 이륙 시 -300 m로 튀는 문제**: 원인은
  `GZBridge.cpp::laserScantoLidarSensorCallback`이 하향 LiDAR 원시값을
  검증 없이 EKF2 높이융합에 바로 먹이는 것(`EKF2.cpp:2547`,
  `ROTATION_DOWNWARD_FACING` 조건만 검사, NaN/범위체크 없음). 스폰 직후
  불량 판독값이 EKF 높이 추정을 일시적으로 오염시킴. 조치:
  `ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500`에
  `param set-default SIM_GZ_EN_LIDAR 0` 추가로 임시 비활성화
  (`make px4_sitl gz_x500` 재빌드 필요). 나중에 센서 실제로 쓸 때는
  GZBridge에 range 유효성 검사를 추가하는 게 정공법.

## 분사/펌프 시스템

- 지상 펌프가 물을 미리 채우고 가압한 뒤 분사하는 구조. 분사 반동력이
  기체 자세를 흔드는 게 이 프로젝트가 풀어야 할 핵심 제어 문제 —
  PX4 PID 게인을 직접 바꾸는 대신 companion computer에서 feedforward
  보상을 얹는 방향으로 계획.
- 실험 순서: (1) 노즐 없이 기본 호버링 → (2) 분사력 인가 →
  (3) 분사 유무에 따른 자세 편차/PX4 제어성능 비교.

## 2026-07-25 — Raspberry Pi 컴패니언 컴퓨터 이전

- 제어 아키텍처를 "노트북에서 비행명령 송신"에서 "AI/거리제어/분사제어
  코드 전부 Raspberry Pi 5에서 직접 실행, 제어팀 노트북은 동글로 QGC만
  띄워서 상태감시·비상개입" 구조로 이전 (기현, 지훈 팀원과 함께).
  `docs/system_architecture.md`에 문서화된 구조와 일치.
- 목적: 여러 사람/프로그램이 동시에 기체에 비행명령을 보내는 걸 막고
  (mission_manager를 PX4 모드 전환 단일 권한자로 삼는 설계 강제),
  네트워크 병목 감소.
- 완료: Pi 5에 제어 프로그램/거리제어 테스트비행 노드 설치, LiDAR
  연결 확인, Pi 5 ↔ Pixhawk 연결 확인.

## ROS 2 `da_daka_control` 패키지 (`ros2_ws/src/da_daka_control`)

- `distance_filter`: 거리입력 처리 (median + moving average)
- `distance_controller`: 목표거리 유지 PID, `/mavros/setpoint_velocity/cmd_vel`
  발행
- `mission_manager_node`: PX4 모드 전환 단일 권한. Arm → Takeoff →
  Hover 확인 → 센서 확인 → prestream → OFFBOARD → 거리제어 →
  target hold → Loiter → Land → Disarm 순서 관리. override latch로
  QGC/PX4가 OFFBOARD를 해제하면 절대 재진입하지 않고 운전자 개입을
  우선시하는 안전설계.
- `/mission/start`, `/mission/abort` 서비스와 `/mission/state`,
  `/mission/result` 상태 토픽, 자동 CSV 미션 로그.

## 2026-08-05 (팀 레포 반영) — Local Z 이륙 방식 전환 + `altitude_guard` 추가

- GPS 원시 MSL 고도 변동이 자동이륙 목표에 들어가지 않도록 기존 AMSL
  기반 이륙 호출(`/mavros/cmd/takeoff`)을 제거. Arm 시점의 PX4 Local Z를
  기준으로 저장하고 그 기준에서 `+1.1 m`까지 상승하는 방식으로 변경.
- `distance_controller`가 Local Z 이륙 모드와 LiDAR 거리제어 모드를
  모두 제공하는 단일 수직속도 발행자로 통합.
- `altitude_guard`(신규, 독립 노드) 추가: 정상 미션 로직과 무관하게
  출발 Local Z 대비 5 m 상승 또는 telemetry 손실을 감시하다가 자체적으로
  `AUTO.LAND`를 요청.

## 2026-08-06 (오늘) — 이동로직 단독 실기체 브링업

목적: 가제보에서는 기존 미션(분사+거리제어 포함)을 그대로 실험 진행,
실기체에는 **이동(패널 순회 + 접근 + 정지)만** 오늘 먼저 검증하고
분사/거리제어는 나중에 별도 병합.

- `control/panel_movement_only_fsm.py`: `panel_mission_fsm.py`(가제보
  전용, 미변경)에서 SPRAY/DISTANCE_CONTROL/RECOVERY 상태를 제거한 순수
  이동 FSM. PX4 네이티브 TAKEOFF 모드 대신 arm 직후 OFFBOARD 안에서
  Local Z 기준으로 바로 상승 (2026-08-05 아키텍처와 동일 이유 — GPS가
  아직 불안정해서 Local Z만 검증됨). 흐름: `ARM → PRESTREAM → OFFBOARD
  → Local Z 상승/안정화 → 패널 1→2→3→4 순회 → 1번 패널 복귀 → 패널별
  접근+정지 반복 → HANDOFF(제자리 유지, 착륙 명령 없음 — 착륙은 QGC
  운용자 몫)`.
- 안전설계: 이동 중 OFFBOARD가 예기치 않게 풀리면(PX4 failsafe, QGC
  개입 등) 즉시 명령을 멈추고 재진입 시도 안 함 — RC 조종사가 운용
  구조에 없어서(팀 레포 2026-08-05 결정과 동일) 이 부분이 특히 중요.
- `ros2_ws/.../panel_movement_node.py`: 위 FSM을 MAVROS에 연결하는
  브릿지. `altitude_guard`와 동일한 방식으로 disarm+착지 상태에서만
  Local Z 기준점을 캡처해 arm 시점에 latch, 기준점 없으면 arm 요청
  자체를 보류. 20 Hz로 `/mavros/setpoint_position/local` 발행.
- `altitude_guard.py`를 팀 원격 커밋에서 그대로 로컬에 반영 (당시
  로컬 클론엔 없었음).
- 실행 프로파일 2종:
  - `panel_movement_shortrange_test.yaml`/`.launch.py`: 오늘 먼저 할
    저속·근거리 XY 전용 테스트. 좌표는 가제보 `solar_panel_1..4`와
    동일한 (5,5)/(5,-5)/(-5,5)/(-5,-5)로 맞췄지만 고도는 1 m 고정(수직
    이동 없음). `altitude_guard` 상승한도 4.0 m로 타이트하게.
  - `panel_movement.yaml`/`.launch.py`: 전체 테스트, 2 m 순회 / 1 m
    접근 (고도 변화 포함). `altitude_guard` 상승한도 5.0 m.
- `config/geofence_shortrange_test.params` /
  `config/geofence_full_test.params`: QGC "Load from file"용 PX4
  지오펜스 파라미터 (`GF_ACTION=Land`, `GF_SOURCE=GPS`,
  `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST`). 손으로 작성해서 QGC 로드 후
  파라미터 목록에서 값 재확인 필요.
- `README.md`에 "실행 방법" 절 추가: 빌드 → mavros 연결 → launch 순서,
  QGC에서 먼저 끝내야 하는 것(지오펜스 로드, `MPC_XY_VEL_MAX` 저속
  설정, 프로펠러 제거 벤치테스트) 명시.
- 팀 원본 레포(`KiHyeonLee1121/da-daka_Ai`)엔 쓰기 권한이 없어 아직 미반영.
  대신 `jeedaeng/Autonomous-solar-panel-cleaning-drone-control`
  (`main` / `feature/panel-movement-test`)에 스냅샷으로 push해둠 —
  팀 반영은 이후 collaborator 초대 또는 fork+PR로 진행 예정.

## 남은 작업 (오늘 기준)

- `colcon build` 실기체 환경 검증 (여긴 문법체크만 했음)
- QGC에서 지오펜스 파라미터 실제 로드 확인
- PX4 failsafe 파라미터 점검(`COM_OF_LOSS_T` 등) — RC 없는 구조 반영됐는지
- QGC emergency stop/kill switch 실동작 벤치 확인
- 프로펠러 제거 벤치테스트로 arm→OFFBOARD→상승 시퀀스 확인
- 패널 좌표 실측 (현재는 가제보 좌표 그대로)
- `panel_movement_only_fsm.py`/`panel_movement_node.py` 단위 테스트 부재
  (기존 `tests/test_mission_fsm.py` 패턴 참고해서 추가 필요)
- 호버링 판정값(`hover_hold_s`, `hover_altitude_tolerance_m`,
  `hover_max_vertical_speed_mps`)은 실기체에서 검증된 값이 아니라
  기본값 — 벤치/실비행 결과로 조정 필요
