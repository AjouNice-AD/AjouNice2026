# 현재 PP 입출력과 MORAI 신호

## 교체 경계

full-stack의 `traj_fol_a`는 Smooth odometry를 명시한다. `pp_pi_autoware.launch`를 인자 없이 실행하거나 `traj_fol_global`을 쓰면 Global odometry가 들어온다. 모델과 CG 사이 변환의 기준점은 planning 설정상 후륜축 중심 `base_link`다. [실행 순서](../../runbooks/morai_full_stack_by_terminal.md#L366-L370) · [별칭](../../common_alias.txt#L73-L81) · [launch](../../../base_ws/src/control/trajectory_follower/launch/pp_pi_autoware.launch) · [차량 형상](../../../configs/planning/vehicle_info.yaml)

| 방향 | 현재 계약 | MPC에서의 사용 |
| --- | --- | --- |
| 입력 | `/planning/trajectory` · `autoware_planning_msgs/Trajectory` | `map` 경로 pose, 진행 방향, 참조 속도 m/s. 현재점과 미래 구간을 같은 경로에서 추출한다. |
| 입력 | `/localization/control_kinematic_state` · `nav_msgs/Odometry` | `map` 기준 `base_link` pose, body twist m/s·rad/s와 stamp. yaw rate 및 횡속도는 provider별로 품질을 검증한다. |
| 횡제어 출력 | `/control/command/steering` · `std_msgs/Float64`, 전륜 등가 타이어각 rad | PP와 MPC가 공유한다. 명령 부호와 조향 상한은 UDP/차량 계측으로 확인한다. |
| 상태 출력 | `/control/autoware/controller_valid` · Bool, `/control/autoware/failure_reason` · String, `/control/autoware/target_point` · PoseStamped | validity와 실패 사유는 종방향 PI 경로를 유지한다. target point는 시각화 호환용이며 MPC horizon 정보는 별도 진단으로 기록한다. |
| 시뮬레이터 최종 출력 | `/ctrl_cmd` · `morai_msgs/CtrlCmd`, `longlCmdType=1`, accel/brake 0–1, steering rad | 기존 `longi_pi_autoware`가 조향과 pedal을 합쳐 단독 발행한다. UDP sender가 tire rad를 현재 40° scale 기준으로 나눠 −1…+1에 제한한다. |

PP와 PI의 설정 주기는 이미 50 Hz다. 현재 adaptive PP 설정은 전진에서 `clamp(0.45 × abs(v_x), 3.3, 17.0) m`이고, 곡률·횡오차 항은 0이다. 조향 deadband는 0.2°, software rate limit은 꺼져 있다. 튜닝 비교에서는 이 구성을 PP 기준값으로 기록하고, 실행 시 실제 로드된 YAML과 발행 주기를 함께 남긴다. [공통 YAML](../../../base_ws/src/control/trajectory_follower/config/trajectory_follower_autoware.yaml) · [PP YAML](../../../base_ws/src/control/trajectory_follower/config/purepursuit_autoware.yaml) · [PI 안전 검사](../../../base_ws/src/control/trajectory_follower/src/longi_pi_autoware.cpp#L561-L604) · [UDP 정규화](../../../base_ws/src/sensor_interface/src/morai_ctrl_cmd_udp_sender.cpp#L83-L107)

## 데이터 채널

| 후보 | 확인된 필드와 용도 | 해석 시 확인할 점 |
| --- | --- | --- |
| `/Ego_topic` · 개발용 UDP 770 | pose·heading, velocity m/s, accel m/s², `wheel_angle`, pedal feedback. 바퀴마다 `tire_lateral_force_*`, `side_slip_angle_*`, `tire_cornering_stiffness_*`. 위치·횡속도·실제각과 타이어 모델의 1차 취득원 | `morai_map` pose와 차량 기준 velocity를 구분한다. 공개 문서 기준 각도 deg, 힘 N, 강성 N/deg. 실제 조향과 타이어 부호는 좌·우 회전에서 확인한다. 기존 ROS 메시지에는 angular velocity, Roll/Pitch, 휠베이스, 수직하중이 없다. |
| `/Competition_topic` · UDP 295 | heading, 속도, pedal, wheel_angle 등. 현재 상태 표시/대회 신호 비교 | 같은 ROS 타입이어도 181-byte 패킷에 타이어 12개 필드가 없어 기본값 0이다. 기존 bag에는 XY와 횡속도가 0인 사례가 있다. 실제각도 Ego와 부호가 반대인 기록이 있어 두 채널을 섞지 않는다. |
| `/competition/raw_twist` | Competition 원시 선속도 m/s와 각속도. yaw 응답 교차검증 | `angular.z`가 MORAI clockwise deg/s이므로 ROS convention으로 `-π/180`을 곱한다. raw라는 이름과 타입만 보고 rad/s로 사용하면 단위와 부호가 틀어진다. |
| `/sensor/imu`, GPS, TF | IMU gyro, 선가속도, 자세 후보, GPS와 TF를 통한 독립 검증 | IMU yaw 부호·축 방향, 장착 위치와 중력 포함 여부, GPS 장착 오프셋을 확인한다. 원시 GT와 직접 비교할 때 같은 시각의 `map ↔ morai_map`을 적용한다. |
| Global/Smooth `Odometry` | 제어기와 운영 환경에 동일하게 공급할 상태 | Smooth twist는 local estimator 경로에서 온다. 현재 localization에는 `v_y=0` 제약을 쓰는 구성이 있다. 실제 주행의 GT `v_y`와 비교하기 전까지 이 값을 슬립 관측치로 쓸 수 없다. |
| `/ctrl_cmd`, `/CollisionData`, `/vehicle/status/{gear,control_mode}` | 송신 전 조향·가감속, 충돌 이벤트, 시험 유효 상태 기록 | `/ctrl_cmd`는 header가 없어 ROS 수신 시각 및 가능하면 UDP 송신 시각을 기록한다. CollisionData 수신 경로가 확인되어야 0건 판정을 쓸 수 있다. |

소스는 개발용 Ego 229-byte 구조에서 타이어 필드를 ROS로 옮기고, 패킷의 roll/pitch, 휠베이스, 전송 시각 등은 기존 `EgoVehicleStatus`에 실어 보내지 않는다. ROS header는 수신 PC 시각이다. 26.R1 공개 ROS/UDP 정의는 조향 필드와 패킷 크기가 이 checkout과 다르므로, 새 기능을 켤 때 실제 wire layout과 메시지 MD5를 먼저 확인한다. [UDP 변환 코드](../../../base_ws/src/sensor_interface/src/morai_ego_udp_receiver.cpp#L162-L183) · [Ego·Competition 처리](../../../base_ws/src/sensor_interface/src/morai_ego_udp_receiver.cpp#L270-L336) · [Ego 메시지 정의](../../../base_ws/src/morai/morai_msgs/msg/EgoVehicleStatus.msg) · [MORAI 26.R1 ROS](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ros-2) · [MORAI 26.R1 UDP](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1)

개발용 `udp`/`udp_lan`은 Ego·Object를 켜고, 명시적 competition 모드는 이 두 채널을 끈다. 실제 Ego 제원 식별은 개발 연결에서 하고, 운영 입출력 호환 시험에서는 사용하는 profile을 run metadata에 남긴다. [현재 Network profile](../../../configs/network/README.md)

GT pose는 동일 시각 TF로 `map`에 변환하고, pose/twist의 기준점이 실제로 후륜축인지 저속 원선회와 위치 미분으로 확인한다. `v_x,v_y`의 몸체 좌표 여부도 좌·우 회전에서 map상의 위치 미분을 차량축으로 투영해 비교한다. 모라이 차량 좌표계 매뉴얼은 후륜축 중심을 원점으로 정의한다. 각 신호와 IMU 장착 기준은 개별 확인 대상이다. [MORAI 좌표계](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/vehicle-coordinate-system) · [수신 시각 계약](../../localization/morai_udp_receipt_time.md) · [Smooth/Global 계약](../../localization/COMPETITION_LOCALIZATION_CURRENT_STATE.md#L130-L143) · [yaw 부호 변환](../../../base_ws/src/localization/localization_manager/scripts/competition_yaw_rate_imu_adapter.py#L21) · [횡속도 제약 소스](../../../base_ws/src/localization/localization_manager/scripts/morai_gt_motion_adapter.py#L280-L297)

## 읽기 전용으로 확인한 범위

- **현재 ROS** 기존 시나리오 실행이 준비 단계를 지난 뒤 PP와 PI가 Smooth odometry 및 `/planning/trajectory`를 받는 것을 확인했다. 실행 파라미터는 50 Hz, 휠베이스 3.0 m, 조향 상한 40°, 위 adaptive LD 설정과 일치했다. `base_ws/install_aw149`의 PP가 steering, PI가 `/ctrl_cmd`를 각 약 50 Hz로 발행했다. 주행 중 5초 샘플에서 Ego/Competition/IMU는 약 40 Hz, Smooth odometry는 약 50 Hz, planner trajectory는 약 10 Hz였다. Ego의 네 바퀴 횡력과 슬립각이 실제 수치로 들어왔고 해당 프레임의 강성은 0이었다. 별도 정차 관측에서는 Ego가 약 38–45 Hz였다. 이 수치는 짧은 관측 구간의 수신 주기다.
- **기존 주행 bag** `rosbags/eval/localization/local_mr_stability/261024_035142_full_route.bag` (약 211초)에서 Ego 8,258개 중 바퀴별 강성이 0이 아닌 표본은 바퀴에 따라 5,020–5,412개였다. Ego의 `v_y`는 변화했고, 이 기록의 Smooth `v_y`는 0이었다. 회전 표본에서 Ego heading 미분과 IMU `gyro_z`는 같은 부호, Competition raw yaw rate는 반대 부호였다. `/ctrl_cmd.steering`과 Ego `wheel_angle`도 같은 추세였고 Competition `wheel_angle`은 반대였다. 이 결과는 해당 기록에서의 신호 유효성 근거이며 현재 빌드에서의 단위·오프셋 검증에는 별도 좌·우 입력이 필요하다.
- **전체 바퀴 화면** 현재 그래프에는 `/VehicleInfoWithWheel` 또는 수직하중 발행 토픽이 없었다. `/Service_MoraiVehicleSpec`도 현재 연결에는 등록되지 않았다. 저장소의 `EgoVehicleStatusExtended`는 네 바퀴 속도, `EgoDetailStatus`는 네 바퀴 위치를 정의한다. 정의 파일만 있고 현재 발행은 미확인이다. 공개 ROS2 `VehicleInfoWithWheel`도 바퀴 개수와 위치 배열을 제공한다. [확장 상태 메시지](../../../base_ws/src/morai/morai_msgs/msg/EgoVehicleStatusExtended.msg) · [상세 위치 메시지](../../../base_ws/src/morai/morai_msgs/msg/EgoDetailStatus.msg) · [공개 ROS2 정의](https://raw.githubusercontent.com/MORAI-Autonomous/MORAI-ROS2_morai_msgs/main/msg/VehicleInfoWithWheel.msg)

실험 첫 bag에는 trajectory, 두 odometry, Ego/Competition/raw twist, IMU, TF, controller validity·failure reason, steering, `/ctrl_cmd`, 충돌, gear·mode를 함께 담는다. MPC의 solver와 타이밍 진단도 같은 run ID로 보존한다. source/receipt 시각을 각자 보존하고 샘플 간격·누락·최대 공백을 확인한다. 50 Hz 제어 tick은 최신 유효 상태를 읽고 상태 시각과 경과 시간을 기록한다. 기록의 미래 표본을 사용한 보간은 오프라인 채점에 한정한다. UDP 수신주기보다 제어주기가 빠르면 반복 샘플과 새 물리 프레임을 구분한다.
