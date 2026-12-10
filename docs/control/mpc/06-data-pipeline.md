# MPC 데이터 수집과 처리

대상은 `2023_Hyundai_Ioniq5`다. 일반 주행은 `R_KR_PR_K-city_2025`에서, 제어 입력을 재현하는 주행은 확인한 포장 시험로에서 수집한다. 관측한 Linux 빌드는 `v.S4.251001.MolitComp03_Linux`이고, run마다 빌드·차량 물리 설정을 저장한다. [실제 수집 상태](15-acquisition-and-lut-progress.md)

MPC의 실시간 입력은 PP와 같은 `/planning/trajectory`와 `/localization/control_kinematic_state`다. 별도 수집기가 Ego, IMU, 화면 데이터를 동시에 기록한다. 이 자료는 차량 파라미터 식별, 상태 추정 검증, 독립 채점에 사용한다. 비교군은 [현재 PP 입출력](01-interface-and-signals.md)을 공유한다.

## 차량 반응을 수집하는 방법

| 목적 | 구동 방법 | 비교할 실제 신호 |
| --- | --- | --- |
| 평상시 가감속과 좌우 선회, K-City 대회 코스 및 차로 변경 | 기존 PP와 종방향 PI를 사용한다. 먼저 확보한 PP bag을 재사용한다. | 실제 바퀴각·페달과 속도, yaw rate, 횡속도, 종·횡가속도, 타이어 횡력과 슬립 |
| 조향 지연·응답 주파수, 풀가속·풀제동, 큰 슬립 및 제동 중 선회 | PP 자료에서 빈 범위에 대해 포장 시험로에서 조향·페달 입력 파형을 직접 준다. 여러 속도와 좌우 방향에서 반복한다. | 송신 조향·페달과 실제 적용값, GT/IMU 및 바퀴 텔레메트리 |
| 후보 횡 MPC의 추종과 안정성 | 현행 캠페인은 보류한 포장 원호와 복합 가감속 기동에서 PP·선형·Pacejka를 같은 참조로 비교한다. [최종 비교 절차](25-pacejka-lateral-mpc-phase-plan.md#페이즈-6-한계-기동-셀별-채점과-오버레이) | 독립 GT 추종 오차, 실제 조향 변화율, 반복 진동, 횡 jerk, 차체 경계, 50 Hz 기한 |

조향기 자체의 지연과 속도 제한은 `조향 명령 → 실제 바퀴각`으로 식별한다. 차량 운동 모델은 `실제 바퀴각·페달·차량 상태 → GT/IMU 응답`으로 맞춘다. PP가 경로를 따라가며 입력을 보정하므로, 관측 범위는 실측 입력·속도·하중·노면으로 집계한다. 목표 조향과 속도도 원본에 보존한다. PP 주행에 빠진 입력 범위는 전용 자극으로 채운다. `004`와 `005`의 진동 구간은 제어기 재현과 고장 진단용으로 분류한다. [기존 PP 식별 결과](11-calibration-evidence.md) · [전용 UDP 수집기](../../../base_ws/src/control/mpc_lateral_controller/scripts/capture_morai_identification.py) · [조향 진동 분석](17-competition-steering-oscillation.md)

## 1. 가지고 있는 데이터와 추가로 뽑을 데이터

| 원본 | 확인된 범위 | 가져갈 데이터와 사용처 |
| --- | --- | --- |
| 12월 9일 `full_source_mix_029` 계획·제어 bag 5회 | 같은 PP 설정, 완주 3회와 충돌 종료 2회. `wave_clean_05`에는 약 255초, Ego 9,900개, IMU 10,275개, Smooth odometry 12,344개, `/ctrl_cmd` 11,549개, trajectory 2,271개. 횡오차·조향 PP debug와 TF 포함 | 오늘의 개선 구간을 정한 자료다. 이 bag에는 `/competition/raw_twist`와 PP `controller_valid`가 빠져 있어, 조향·상태·경로를 정렬한 분석 표본으로 채점했다. 새 실험의 전체 수집 항목은 아래 표를 따른다. [실제 재분석](07-pp-baseline-corners.md) |
| 기존 ROS bag `rosbags/eval/localization/local_mr_stability/261024_035142_full_route.bag` | 약 211초. Ego 8,258개, IMU 8,241개, Smooth odometry 10,549개, `/ctrl_cmd` 10,539개, trajectory 2,098개. TF, Competition, PP 진단, 충돌 토픽도 포함 | 파서 개발과 기준 단위·부호·토픽 연결 점검. 좌우 선회에서 Ego 횡속도·각도·yaw 응답과 IMU/odometry를 대조한다. 해당 기록의 차량 설정과 시간은 당시 기록으로 취급한다. |
| 현재 ROS 관측 | 기존 주행 중 짧은 관측에서 Ego/Competition/IMU 약 40 Hz, Smooth/PP 약 50 Hz, trajectory 약 10 Hz. Ego의 바퀴별 횡력·슬립각 수신 확인. 과거 bag에는 일부 nonzero 강성 표본이 있다. | 기존 주행에서 움직이는 신호부터 재사용한다. 정지/조향 식별 run에서 실제각 신호의 의미와 시간 분해능을 대조한다. |
| 기존 validator 산출물 `base_ws/src/control/trajectory_validator/history/200889_200889_v/` | `metadata.json`, `tracking_samples.csv`, `reference_*.csv`. 과거 가변속도 경로 및 서로 다른 PP 설정의 기록 | 채점기 검산용. `matched_gt_station_m`, `lateral_error_m`, `heading_error_rad`, `target_velocity_mps`, 조향·유효시간과 end reason을 대조한다. 현재 비교 기준은 새 PP run으로 수집한다. |
| MORAI 제원과 `Add More Details` | 현재 Linux 화면에서 4륜 하중을 읽었다. ROS 수직하중과 제원 서비스는 미확인이다. | 빌드·차량·맵·물리 설정과 실제 휠베이스/최대 전륜각 출처를 고정한다. 네 바퀴 `Load (N)`은 브레이크로 안정된 평지 정지 창에서 확보한다. 같은 빌드의 내보내기에 Fz가 있으면 파일을, 화면에만 있으면 영상/캡처를 쓴다. |

### ROS에서 기록할 신호

| 채널 | 추출할 필드 | 쓰임 |
| --- | --- | --- |
| `/planning/trajectory` | header, 포인트 순서, `pose`, `longitudinal_velocity_mps`, `time_from_start`, `front_wheel_angle_rad`, `rear_wheel_angle_rad`, `acceleration_mps2` | 제어 tick 당시 참조와 horizon 재현. 수신마다 `trajectory_id`를 남기고, 시간·조향 필드가 채워졌는지 확인한다. |
| `/localization/control_kinematic_state`, `/localization/kinematic_state` | header, `frame_id`, `child_frame_id`, position/quaternion, `twist.linear.{x,y}`, `twist.angular.z`, covariance | 처음 두 토픽은 각각 현재 Smooth 입력과 Global 비교용이다. 같은 시점의 map pose와 후륜축 기준 body twist를 확인한다. |
| `/Ego_topic` | header, `position.{x,y,z}`, `heading`, `velocity.{x,y,z}`, `acceleration.{x,y,z}`, `wheel_angle`, `accel`, `brake`, 휠별 `tire_lateral_force_*`, `side_slip_angle_*`, `tire_cornering_stiffness_*` | 위치·횡속·적용 조향 후보와 타이어 정보. suffix는 `fl/fr/rl/rr`를 그대로 보관한다. 추종 오차 채점은 같은 시각의 TF로 변환한 Ego 위치를 사용한다. |
| `/Competition_topic`, `/competition/raw_twist`, `/sensor/imu` | Competition pose/steer/속도, raw twist의 선속도·각속도, IMU 자세·gyro·가속도·frame | Ego 축·단위·시차 검증. Competition raw yaw는 현재 수신 계약에 따라 부호 반전과 deg/s→rad/s 변환을 적용한다. |
| `/tf`, `/tf_static` | 부모·자식 frame, stamp, translation, quaternion | `morai_map → map`, 센서 레버암 및 후륜축 기준점 변환. 필요한 변환이 빠지면 해당 구간의 GT 채점을 보류한다. |
| `/control/command/steering`, `/ctrl_cmd` | lateral steering rad, PI 합성 steering rad, `longlCmdType`, pedal | lateral publish부터 PI 합성과 물리 조향까지 연결한다. 두 메시지는 header가 없어 bag 시각을 사용하며, 실제 송신 시간이 필요하면 별도 송신 로그와 매칭한다. |
| `/control/autoware/{controller_valid,failure_reason,target_point}`, `/purepursuit_autoware/debug/controller_state` | validity, 실패 사유, PP 목표점과 lookahead, debug stamp | 준비·정지·재계획 구간 구분과 현재 PP 비교. MPC 후보가 생기면 같은 run ID에 QP 상태, solver 시간, 명령 age를 추가한다. |
| `/CollisionData`, `/vehicle/status/{gear,control_mode}` | 충돌 이벤트·publisher 상태, 기어와 제어 모드 | 충돌·중단·시나리오 전이 판정. 충돌 채널이 비어 있거나 끊긴 경우 `unknown`으로 기록한다. |

현재 그래프의 `/vehicle/status/steering_status`는 구독만 확인됐다. 조향 피드백은 `/Ego_topic.wheel_angle`과 MORAI 화면의 전륜각을 우선 대조한다.

### 기존 ROS 그래프에서 선택 토픽만 녹화하는 예

현재 stack에 이미 접속한 터미널에서 기존 PP가 송출 중일 때 실행한다. 아래 명령은 토픽을 구독해 최대 30초 분량을 기록한다. 토픽이 오지 않는 경우에도 recorder는 45초에 종료를 시작한다. 이 캡처는 타입·시각·연결 점검용이다. 주행 전체가 필요한 시험은 측정 창을 run manifest에 따로 지정한다.

```bash
cd /home/jihun/AjouNice2026
source /opt/ros/noetic/setup.bash
source base_ws/install_aw149/setup.bash

mpc_capture_root=$(mktemp -d /tmp/ajounice-mpc-pp-capture.XXXXXX)
rostopic list > "$mpc_capture_root/topic-list.txt"
rosparam get /use_sim_time > "$mpc_capture_root/use_sim_time.txt" 2>/dev/null \
  || printf 'unset\n' > "$mpc_capture_root/use_sim_time.txt"
rostopic info /planning/trajectory > "$mpc_capture_root/trajectory-topic.txt"
rostopic info /localization/control_kinematic_state > "$mpc_capture_root/control-state-topic.txt"
rostopic info /ctrl_cmd > "$mpc_capture_root/ctrl-cmd-topic.txt"

mpc_topics=(
  /planning/trajectory
  /localization/control_kinematic_state /localization/kinematic_state
  /Ego_topic /Competition_topic /competition/raw_twist /sensor/imu
  /tf /tf_static
  /control/command/steering /ctrl_cmd
  /control/autoware/controller_valid /control/autoware/failure_reason
  /control/autoware/target_point /purepursuit_autoware/debug/controller_state
  /CollisionData /vehicle/status/gear /vehicle/status/control_mode
)
if rg -qx '/clock' "$mpc_capture_root/topic-list.txt"; then
  mpc_topics+=(/clock)
fi

timeout --signal=INT --kill-after=10s 45s rosbag record --duration=30 \
  -O "$mpc_capture_root/ros.bag" "${mpc_topics[@]}"

if [ -s "$mpc_capture_root/ros.bag" ]; then
  rosbag info --yaml "$mpc_capture_root/ros.bag" > "$mpc_capture_root/ros-info.yaml"
  sha256sum "$mpc_capture_root/ros.bag" > "$mpc_capture_root/ros.sha256"
fi
printf '%s\n' "$mpc_capture_root"
```

기존 bag은 `rosbag info rosbags/eval/localization/local_mr_stability/261024_035142_full_route.bag`로 목록을 확인한다. 실제 추출은 오프라인 `rosbag.Bag(..., 'r').read_messages(topics=...)`를 사용한다. 연결 점검 결과에는 누락 토픽과 종료 시각을 남긴다. `.bag.active`만 남으면 캡처 실패다. 필수 채널의 누락은 해당 식별·채점 단계의 품질 실패로 처리한다.

ROS에 없는 휠베이스·roll·pitch·원격 시각이 필요하면, 후속 수집에서 기존 UDP 수신기를 그대로 두고 사용할 NIC의 해당 Ego 포트를 패시브 캡처한다. 실제 network profile과 datagram 크기를 기록하고, 같은 checkout의 패킷 정의와 맞을 때만 디코딩한다. sec/nsec는 원본으로 저장한 뒤 시간 모드와 유효성을 확인한다. [네트워크 설정](../../../configs/network/README.md) · [UDP 구조와 변환](../../../base_ws/src/sensor_interface/src/morai_ego_udp_receiver.cpp)

### 네 바퀴 하중을 bag과 연결하는 방법

1. 전용 계측 run에서 MORAI의 `Add More Details`를 열어 `Load (N)` 네 칸이 동시에 보이게 한다. 현재 Linux X11에서는 창 ID로 캡처에 성공했다. 파일/API에서 normal load와 시각을 얻을 수 있는지 샘플 한 건을 먼저 확인한다.
2. 화면↔bag 공통 run ID를 적고, 화면에 시뮬레이터 시간이나 공통 타임코드를 표시한다. 없으면 같은 캡처의 앞·뒤에 각도 변화가 뚜렷한 사건을 기록해 Ego wheel angle과 대응시킨다. 하중 추정에 쓰는 창은 이 동기화 동작 뒤 중립 조향이 안정된 정지 구간으로 잡는다.
3. 원본 영상의 PTS와 유효 화면 갱신률을 보존한다. 초기에는 FL/FR/RL/RR 값과 단위를 수동 검수하고, 반복이 많아지면 고정 ROI OCR로 추출한다. `frame_pts_ns, t_aligned_ns, wheel_id, Fz_N, source, quality`와 시간축 오차를 기록한다.
4. [평지 정지 시험](02-vehicle-identification.md#4륜-하중으로-cg를-구하는-실험)에서 동일 프레임의 네 바퀴가 모두 읽힌 창만 사용한다. 영상만 확보되고 공통 시각이 없으면 지점·방향별 정지 하중에 사용할 수 있다. 지연이나 과도응답 분석에는 시각이 검증된 ROS/UDP 데이터를 쓴다.

동적 바퀴 계측은 영상의 네 바퀴 `Fy`와 슬립을 UDP의 표시 정밀도까지 맞춰 고유 native 시각을 찾는다. 같은 시각의 `Fx` 부호·`Fz`·RPM은 셀별 판독 근거를 남긴다. 영상 시각만으로 연결한 검산에서는 독립 검증 표본 16개 중 3개의 native 시각이 최대 33 ms 어긋났다. 시각은 탐색 범위를 좁히는 데 사용하고, 학습용 표에는 내용 일치와 판독 확인을 통과한 행을 넣는다.

## 2. 원본에서 사용할 표를 만드는 순서

| 단계 | 처리 | 남겨야 할 파일과 결과 |
| --- | --- | --- |
| 원본 보존 | run마다 차량·맵·MORAI 빌드·network profile·시간 모드·시나리오/경로 hash·설정과 실행 바이너리·진단 시각을 묶는다. Git SHA와 실제 변경 설정을 남긴다. | `manifest.yaml`, `raw/ros.bag`, `raw/ros-info.yaml`, `raw/source_hashes.txt`, 해당 시 `raw/wheel_video.*`, `raw/dynamics.json`, `raw/udp_capture.*`, `raw/validator/` |
| 단위와 프레임 통일 | 토픽별로 우선 원본 값을 유지한다. 각도 rad, 각속도 rad/s, 속도 m/s, 힘 N, 강성 N/rad로 정규화한다. yaw unwrap을 사용하고 `map` pose, 전방 x·좌측 y의 body twist, 후륜축/CG 표기를 명시한다. 좌·우 motion에서 부호와 변환 기준점을 검증한다. | `normalized/ego.csv`, `odometry.csv`, `imu.csv`, `wheel.csv`, `commands.csv`, `trajectory_index.csv`, `trajectory_points.csv`, `events.csv`. 원본 `topic`, 연결 타입·MD5, `t_header_ns`, `t_bag_ns`, native unit, 변환 버전을 남긴다. |
| 시간 정렬 | 동일 run의 시계 영역을 확인하고 상태 source 시각·host receipt 시각·bag 기록 시각을 구분한다. 수신 시각 header는 `receipt`로 표기한다. header 없는 명령은 `t_bag_ns`와 timestamp 종류를 기록한다. `t_tick`별로 당시 수신된 최신 유효 상태와 경로를 연결하고 각 source row와 age를 명시한다. | `aligned/ticks.csv`에 `tick_id, t_tick_ns, state_id, state_age_ms, trajectory_id, trajectory_age_ms, steer_cmd_rad, ctrl_cmd_rad, gt_id, quality_flags`. 기존 자료에서 실제 tick 계측이 빠진 경우 steering 발행 관측을 `publish_proxy`로 표시한다. |
| 시간·신호 품질 | 주기·최대 gap·late/out-of-order·누락·프레임 변환 실패·시각 proxy 비율을 집계한다. TF는 해당 표본 시각에 평가한다. 오프라인 GT 채점은 인접 유효 표본 사이에서만 보간하고, 식별은 실측 조향과 응답의 시간축을 유지한다. | `quality/report.json`, `quality/segments.csv`에 channel별 건수와 사용한 최대 시차, 각 창의 채택 여부와 사유. 전처리 버전도 추가한다. |

수신 주기 약 40 Hz인 Ego와 50 Hz 제어 tick을 연결할 때는 source row가 재사용된 tick을 표시한다. 그 반복을 실제 50 Hz 시뮬레이터 관측으로 집계하면 지연과 표본 수가 달라진다. GT 보간과 centered filter는 오프라인 시계열에만 적용한다. 상태 추정기와 MPC 재현에서는 미래 샘플을 참조하지 않는다. [수신 시각 계약](../../localization/morai_udp_receipt_time.md)

KIAPI 장애물 회피 확인 주행의 65–110 m 구간에서 native 위치를 미분하고 차체 좌표로 돌려 횡속도를 계산했다. Ego의 원본 횡속도와 비교한 차이는 RMS 0.310 m/s였고, `vy_rear = vy_Ego − r·l_r`로 환산했을 때 RMS 0.032 m/s였다. 이 기록은 native 위치의 후륜축 기준과 Ego 횡속도의 CG 기준을 뒷받침한다. 식별에서 CG 횡속도를 사용하고 후륜축 위치를 예측하거나 채점할 때는 동일한 요율·축부호로 레버암을 적용한다.

고속도로에서 차체 pitch가 약 −0.505°일 때 122.66 km/h의 Ego 차체축 `vz`는 −0.301 m/s였다. 같은 시각의 roll·pitch로 돌린 월드 수직속도와 native 위치의 고도 차분은 둘 다 약 0 m/s였다. 실험 수집기의 월드 수직 판정은 `vz_world = −vx·sin(pitch) + cos(pitch)·(vy·sin(roll) + vz·cos(roll))`를 사용한다. 궤적 고도 차분의 과거 58–115 ms도 독립 확인하고, 실제 수직속도 한계 0.30 m/s와 위치·정지 범위 가드를 적용한다. 검증 표에는 UDP에서 읽은 차체축 속도와 월드 변환 값을 각각 남긴다.

### 폐루프 튜닝용 속도와 곡률 기록

| 기록할 값 | 정렬과 사용 |
| --- | --- |
| 실제 속도와 차체 자세 | Ego GT의 차체축 `vx/vy`와 요율을 같은 시각에 연결한다. 원본 기준점과 변환 기준점(CG 또는 후륜축)을 적는다. 차체 슬립각은 유효 속도 구간의 CG 속도에서 `atan2(vy, vx)`로 계산한다. 제어기가 당시 사용한 상태 추정치와 소스 시각·지연은 별도 열에 보존한다. |
| 참조 속도와 참조 곡률 | 제어 시점에 사용한 경로 ID와 그 경로상의 진행거리 `s`에 참조 속도·곡률 `κ_ref`를 연결한다. 곡률의 거리 변화율 `dκ_ref/ds`와 진입·정점·복원 구간 ID를 함께 저장한다. |
| 실제 주행 곡률 | GT 후륜축 XY의 이동 방향각을 실제 이동거리로 미분해 `κ_ego`를 계산한다. 곡률 단위는 m⁻¹이다. 저속·시각 공백·위치 미분이 불안정한 구간에 품질 플래그를 달고, 동일 전처리를 모든 후보에 적용한다. 요율은 별도 응답으로 기록한다. |
| 가속도와 제어 응답 | `ax/ay`와 횡 jerk, 실제·명령 조향, 횡오차·헤딩 오차, 모델 모드, 제어 유효성과 계산 시간을 같은 진행거리와 tick으로 연결한다. 각 기동의 시작부터 종료·중단까지 보존한다. |

### 품질 판정에 실제로 쓰는 조건

- **전체 run**에서 차량·맵·reference hash·시작 조건이 manifest와 맞고 bag이 정상 종료됐는지 확인한다. wheel data의 0을 결측으로 해석하기 전에 각 필드의 단위·publisher·동작 조건을 확인한다. Competition의 타이어 필드 기본값과 Ego의 실제 0을 구분한다.
- **정지 하중**은 네 바퀴가 모두 읽히고 차량이 같은 평면에 안정적으로 접지하며 속도·가속·yaw rate가 안정된 구간을 받는다. OCR 부호/숫자 의심, 맵 경사 미확인, 불완전 접지 상태에는 품질 플래그를 붙이고 CG 집계를 보류한다.
- **동적 식별**은 applied steer·Ego/IMU 시각을 확인하고, gear·control mode가 의도한 상태이며 좌·우 입력과 응답이 관측된 창을 사용한다. 40 Hz Ego의 두 샘플 사이 **50 ms**를 GT 보간 gap의 초기 상한으로 검토하고, 실제 기록의 주기와 지연 분해능에 맞춰 동결한다. gap·시각 오차보다 짧은 조향 지연은 정확한 식별값으로 기록하지 않는다.
- **추종 채점**에는 TF가 유효한 독립 GT, 동시각 경로, 차량 footprint, 진행 방향이 필요하다. GT 일부가 누락되면 metric coverage와 누락 원인을 표시한다. 충돌·이탈·중단 건수는 빠진 추종 표본과 함께 삭제하지 않는다. 상태 stale 및 안전정지 주입 run은 정상 데이터와 다른 예상 결과를 manifest에 둔다.

## 3. 다음 단계에 넘기는 데이터 묶음

| 묶음 | 입력 | 넘기는 결과 |
| --- | --- | --- |
| `ident_static` | 평지 위치·방향별 네 타이어 Fz와 자세/속도, 확인된 휠베이스 | 지점별 질량/축하중비, `m,l_f,l_r` 및 분산, 제외 지점과 이유 |
| `ident_actuator` | 명령·실제 송신·적용 조향각 후보·yaw rate의 시간열, 좌·우 step/chirp | 조향 gain/중립/상한/rate와 `T_d,τ`, 각 추정량의 지연 해상도 및 held-out 오차 |
| `ident_tire_yaw` | 작은 슬립에서 바퀴별 Fy/α, CG 변환한 `v_y`, yaw rate, 적용 조향, `m,l_f,l_r` | `C_f,C_r,I_z`, 추정 범위와 오차, 사용 가능한 속도·슬립·횡가속도 범위. 현재 PP 주행만으로 자극이 부족하면 뒤의 전용 식별 주행에서 채운다. |
| `tune` | 식별에 쓰지 않은 개발 주행의 참조 속도·곡률, 실제 `vx/vy`·요율·가속도, 제어기 상태·명령, 독립 GT | 실제 진입 속도와 참조 곡률·기동별 추종·조향·실시간 지표, 독립 반복 수, 통과·중단과 공통 진행거리 범위. 실시간 제어 입력은 공통 두 토픽으로 재현한다. |
| `test` | 동결한 별도 경로·시나리오/방향/초기조건의 PP와 MPC run, 독립 GT와 충돌·경계 증거 | run별 지표와 원시 건수/분모, 같은 조건의 paired 비교, 최종 합격 여부. 담당 평가자가 동결 후보에 대해 실행한다. |

기록 폴더는 `mpc_data/<campaign_id>/<run_id>/`로 만들고, `run_id`는 시나리오·모델/후보·반복을 구분한다. 재시도는 같은 `run_id`에 `attempt`를 추가한다. `split_manifest.csv`는 `run_id, scenario_id, route_id, direction, split, input_hash`를 고정한다. 긴 기록을 시간행 단위로 섞으면 같은 곡선과 제어 입력이 여러 묶음에 걸치므로, 경로·시나리오 수준으로 분리한다. 최종 보고는 [주행 평가](04-driving-and-evaluation.md)의 절대 기준과 PP 대비 변화량을 이 기록에 연결한다.
