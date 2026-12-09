# MORAI 고정 경로 PP·MPC 비교

K-City의 코너 A–E를 동일한 경로, 출발 자세, 목표 속도로 반복한다. PP와 MPC 모두 기존 `longi_pi_autoware` 및 MORAI UDP 송신기를 사용한다. 이번 개발 시험은 `/localization/kinematic_state`에 동일한 MORAI GT odometry를 공급하고, 채점은 기록된 `/Ego_topic`으로 다시 계산한다. 코너 후보는 [PP 기록의 오차 분석](07-pp-baseline-corners.md)에서 가져왔다. 기존 Smooth 상태와 실제 planner의 재계획을 포함하는 시험은 이 고정 경로 비교 뒤에 [주행 실험 계획](04-driving-and-evaluation.md)에 따라 수행한다.

| 시험 | `wave_clean_05` 경로 시각 | 경로 길이 | 목표 속도 | 채점 영역 `map` 좌표 |
| --- | ---: | ---: | ---: | --- |
| A · 첫 좌회전 | +35.479 s | 95 m | 30 km/h | `(33.5, 194.0)`에서 16 m |
| B · 중반 좌회전 | +140.256 s | 70 m | 34 km/h | `(132.5, 655.5)`에서 18 m |
| B · 후속 속도 | +140.256 s | 94 m | 41 km/h | B와 동일 |
| C · 중속 우회전 | +128.275 s | 96 m | 36 km/h | `(80.3, 641.7)`에서 14 m |
| D · 고속 우회전 | +178.232 s | 140 m | 58 km/h | `(157.2, 886.0)`에서 16 m |
| E · 고속 우회전 | +155.970 s | 162 m | 58 km/h | `(53.2, 748.5)`에서 17 m |

A·B에서 30단계 키네마틱을 먼저 PP와 비교한다. 이후 A 및 B의 동결 속도별 반복 기록에서 horizon과 동역학 모드를 비교한다. D는 고속 개발 검증에 사용할 수 있다. C·E는 후보를 동결한 뒤 처음 주행하는 방향·속도 검증에 배정한다. 58 km/h 조건은 저속 시험을 통과한 뒤 단계적으로 속도를 올려 사용한다.

## 1. 경로 및 시나리오 동결

`R_KR_PR_K-city_2025`와 `2023_Hyundai_Ioniq5`를 사용한다. `prepare`는 PP 완주 bag의 `/planning/trajectory` 한 장에서 경로를 추출한다. 목표 속도와 종점 감속 프로파일을 부여한다. D의 끝점 계획 감속도는 2.5 m/s²이고 다른 조건은 2 m/s²다. `case.json`에 bag, 실제 snapshot 시각, 출발 자세, map 변환과 yaw 보정, 경로와 Scenario JSON 및 네트워크 sidecar의 SHA-256을 남긴다. 시뮬레이터 로더에 넣을 차량 초기 속도는 0 km/h다.

ROS Noetic, MORAI 브리지·GT·PP를 빌드한 지원 overlay, 대상 MPC를 빌드한 overlay를 같은 터미널에서 순서대로 `source`한다. 모든 실험 터미널에서 동일한 overlay와 아래 환경을 사용한다. `PYTHONPATH`에서 지원 overlay가 제공하는 `trajectory_batch_runner`와 `trajectory_validator`를 import할 수 있어야 한다.

```bash
export AJOUNICE_ROOT=/home/jihun/AjouNice2026_mpc
export MPC_AB="$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/morai_ab.py"
export MPC_CORNER=A  # A, B, C, D, E 중 선택
export MPC_BUNDLE="$AJOUNICE_ROOT/artifacts/evaluation/mpc_ab_${MPC_CORNER,,}_pv_20261209"

# 해당 경로에 bundle이 없을 때만 생성한다. PP와 MPC가 같은 bundle을 사용한다.
python3 "$MPC_AB" prepare --repo-root "$AJOUNICE_ROOT" \
  --bag "$SEALED_PP_BAG" --corner "$MPC_CORNER" --output "$MPC_BUNDLE"
```

B에서 41 km/h를 평가할 때는 `--target-speed-kph 41 --tail-m 60`을 추가하고 새 bundle을 사용한다. 코너 이후 거리를 늘려 채점 구간을 지날 때까지 감속 프로파일의 영향이 작도록 했다.

업데이트한 설정과 설치 버전을 확인한다. `rospack find`로 각 package가 선택된 source/overlay의 package인지 점검하고, 구동 후 실제 `/proc/<pid>/exe`와 parameter dump를 기록한다. 경로를 새로 추출하거나 속도를 바꾸면 새 bundle로 기록하고 PP도 다시 달린다.

## 2. 세션 분리 및 초기화

MORAI 운영자와 실행 시간을 합의해 simulator, UDP 소켓, Ego 차량 조작권을 한 세션에 배정한다. F4에서 [검증기용 로컬 Ego Network](../../../base_ws/src/planning_addons/planning_scenario_validator/config/internal/generated/ego_network_validator_local.json)를 Load하고 `127.0.0.1:9095`가 열렸는지 확인한다. 새 ROS master는 ROS 그래프만 분리한다. `ss -lunp`와 F4 화면을 확인해 기존 수신기·송신기가 정리된 뒤 시작한다.

```bash
export ROS_MASTER_URI=http://127.0.0.1:11441
export ROS_HOSTNAME=127.0.0.1
unset ROS_IP
roscore -p 11441
```

선택한 bundle의 `case.json`에 있는 `scenario_file`과 `network_file`을 MORAI map 시나리오 폴더와 그 `EgoNetwork/`에 각각 같은 이름으로 복사한다. 이미 있는 파일은 체크섬이 같은지 검사하고 다른 경우 새 bundle을 만든다. 예시 폴더와 체크섬을 확인하는 명령은 다음과 같다.

```bash
export MORAI_SCENARIOS=/home/jihun/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/Scenario/R_KR_PR_K-city_2025
export MPC_SCENARIO="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario_file"])' "$MPC_BUNDLE/case.json")"
export MPC_NETWORK="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["network_file"])' "$MPC_BUNDLE/case.json")"

test -d "$MORAI_SCENARIOS/EgoNetwork" &&
  cp -n -- "$MPC_BUNDLE/$MPC_SCENARIO" "$MORAI_SCENARIOS/${MPC_SCENARIO##*/}" &&
  cp -n -- "$MPC_BUNDLE/$MPC_NETWORK" "$MORAI_SCENARIOS/EgoNetwork/${MPC_NETWORK##*/}" &&
  cmp -- "$MPC_BUNDLE/$MPC_SCENARIO" "$MORAI_SCENARIOS/${MPC_SCENARIO##*/}" &&
  cmp -- "$MPC_BUNDLE/$MPC_NETWORK" "$MORAI_SCENARIOS/EgoNetwork/${MPC_NETWORK##*/}"
```

브리지와 GT 제공자는 각각 터미널에서 구동한다. 양쪽 제어기 모두 이 두 프로세스를 공유한다.

```bash
roslaunch sensor_interface morai_udp_interface.launch repo_root:="$AJOUNICE_ROOT" \
  network_config:="$MPC_BUNDLE/$MPC_NETWORK" enable_sensors:=false enable_lidar:=false \
  enable_ego_network:=true enable_ego_vehicle_status:=true enable_object_info:=false \
  enable_control:=false
```

```bash
roslaunch bringup maptf_morai_deg_correction.launch repo_root:="$AJOUNICE_ROOT" \
  heading_yaw_offset_deg:=-1.347 \
  map_file:="$AJOUNICE_ROOT/kcity_map/lanelet_map/lanelet2_map_v101.osm" \
  projector_file:="$AJOUNICE_ROOT/kcity_map/lanelet_map/map_projector_info_v1.yaml"
```

같은 정차·고정 참조 시험에서 native 각속도를 사용하는 경우 위 GT launch 대신 아래 검증 launch 하나를 실행한다. 기존 GT의 자세·속도·stamp를 보존하고, 50 ms 이내에 이미 수신한 `/competition/raw_twist`의 요율을 시계방향 deg/s에서 ROS rad/s로 변환한다. 이 조건을 벗어난 표본은 기존 GT 요율로 발행한다. 두 MPC와 PP는 동일한 `/localization/kinematic_state`를 사용한다. `MPC_GYRO_PROOF`는 해당 실행의 각속도 채택 상태를 기록할 새 경로다.

```bash
roslaunch mpc_lateral_controller morai_validation_odometry.launch repo_root:="$AJOUNICE_ROOT" \
  map_file:="$AJOUNICE_ROOT/kcity_map/lanelet_map/lanelet2_map_v101.osm" \
  projector_file:="$AJOUNICE_ROOT/kcity_map/lanelet_map/map_projector_info_v1.yaml" \
  gyro_proof:="$MPC_GYRO_PROOF"
```

실행기는 로드 전부터 Park와 제동을 유지한다. 로드 패킷은 `127.0.0.1:9095`로 보내고 검증기용 sidecar를 다시 연결한다. 새 GT가 0.5 m·5° 이내이고 속도 ≤0.15 m/s인지 확인한다. Park와 External Control, CollisionData의 새 표본도 필요하다. 복구가 필요하면 F4의 상태와 Ego 수신을 확인한다. 로드 중 제어권과 UDP가 끊긴 경과는 [실제 MORAI 검증](12-morai-results.md)에 기록했다.

## 3. 기록 후 후보 하나만 실행

반복 시험은 `run_morai_trial.py`를 사용한다. 실행기가 bag을 연 뒤 Park와 제동을 확인하고 ScenarioLoad, 시작 자세 검사, 단일 제어기 기동, 고정 참조 발행을 수행한다. 먼저 아래 명령에서 `--execute-exclusive-morai`를 생략해 후보·bundle·출력 경로를 확인할 수 있다.

새 K-City 경로는 MORAI에서 Park 상태로 시작·종료와 25 m 이내의 중간 지점이 포장면에 있는지 확인한다. bundle의 `road_surface.json`에는 참조 SHA와 정차 좌표·사진 SHA를 기록한다. 실행기는 포장면 확인이 있어야 생성 경로를 구동하고, 출발 전과 주행 중 GT 높이 차이가 0.35 m를 넘으면 제동·Park 수순으로 전환한다. 실제 포장과 독립 대조하지 않은 지도 경로는 실측 커버리지 집계에서 빠진다. [포장면 문제와 수정](15-acquisition-and-lut-progress.md#k-city-주행-범위)

K-City 배치의 `pair.json`에서 `eligible`은 공통 station의 궤적·속도 비교 조건이다. `nominal_pass_by_model`에서 각 주행의 완주·포장·차체 외곽 조건을 확인하고 `nominal_pair_pass`에서 두 조건을 함께 확인한다. 정차까지 기록이 온전한 `complete` 주행도 차체 외곽을 넘으면 정상 성능 판정에서 실패로 집계한다.

```bash
python3 "$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/run_morai_trial.py" \
  --repo-root "$AJOUNICE_ROOT" --bundle "$MPC_BUNDLE" --output "$MPC_TRIAL" \
  --master-uri "$ROS_MASTER_URI" --scenario-dir "$MORAI_SCENARIOS" \
  --model kinematic --horizon-steps 30 --execute-exclusive-morai
```

두 후보의 PI는 동일한 실험용 raw 명령 토픽을 쓰고, 실행기의 게이트가 신선한 명령을 `/ctrl_cmd`에 그대로 전달한다. 횡제어기, PI, recorder가 모두 trajectory에 연결되면 첫 참조를 발행해 bag의 초기 경로를 보존한다. 종료 시 게이트가 제동을 계속 전달하는 동안 정차 피드백을 기다린다. 이후 P 송신기로 바꾸어 기어를 확인하고 bag을 닫는다. 한 trial의 `trial.json`에는 시작·도착·정차 확인, 실제 실행물 SHA, bag의 마지막 제동 기록이 남는다. 시작점이 직전 정차 위치와 겹치면 GT 스트림으로 reset을 확인할 수 있는지 점검한다. 종료가 미확인되면 후속 로드를 멈추고 운영자가 MORAI의 정차와 제어 상태를 확인한다.

실제 Smooth 입력 시험은 GPS·IMU와 Competition UDP를 공급한 뒤 동일 명령에 `--smooth-launch "$MPC_SMOOTH_LAUNCH"`를 추가한다. 이 launch는 사설 TF와 `/mpc_ab/smooth_global_state`를 사용하고 `/mpc_ab/smooth/smooth_control_state_publisher`가 `/localization/control_kinematic_state`를 발행해야 한다. 실행기는 정차 시작 위치와 두 후보의 실제 구독을 검사한다. 기존 raw Ego/GT는 독립 채점에 사용한다. A30의 로컬 검증 launch와 재현 정보는 `artifacts/evaluation/mpc_smooth_validation_20261209/`에 있다. [Smooth 입력 결과](12-morai-results.md#실제-smooth-입력으로-a를-비교)

개별 노드나 수동 기동을 점검할 때는 아래 순서를 사용한다. 수동 실행 중에는 자동 실행기를 추가로 기동하지 않는다.

trial 디렉터리와 기록을 먼저 시작한다. `MPC_TRIAL`에는 후보·반복번호를 포함한 새 경로를 지정한다. 자세 확인을 통과한 뒤 고정 경로 publisher를 시작한다. 이 publisher는 `/planning/trajectory` body를 고정한 채 stamp를 갱신한다.

```bash
mkdir -- "$MPC_TRIAL"
rosbag record -O "$MPC_TRIAL/drive.bag" \
  /planning/trajectory /Ego_topic /CollisionData /localization/kinematic_state \
  /ctrl_cmd /control/command/steering /control/autoware/controller_valid \
  /control/autoware/failure_reason /purepursuit_autoware/debug/controller_state \
  /mpc_lateral_controller/debug/timing /mpc_lateral_controller/debug/solver_status \
  /mpc_lateral_controller/debug/active_model /tf /tf_static
```

```bash
python3 "$MPC_AB" publish --bundle "$MPC_BUNDLE" --master-uri "$ROS_MASTER_URI"
```

`/planning/trajectory`에 `/mpc_ab_reference`만 발행 중이고, 해시가 `case.json`과 일치하는지 검증한다. 아래 둘 중 선택한 후보 하나를 실행한다.

```bash
# PP
roslaunch trajectory_follower pp_pi_autoware.launch repo_root:="$AJOUNICE_ROOT" \
  kinematic_state_topic:=/localization/kinematic_state
```

```bash
# 키네마틱 MPC · 첫 pilot의 고정 horizon과 식별 조향 응답
export FOLLOWER_CFG="$AJOUNICE_ROOT/base_ws/src/control/trajectory_follower/config"
export MPC_TUNING="$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/config/ioniq5_effective_test.yaml"
roslaunch mpc_lateral_controller mpc_pi.launch shadow:=false model:=kinematic \
  kinematic_state_topic:=/localization/kinematic_state horizon_steps:=30 prediction_dt_s:=0.05 \
  mpc_config:="$MPC_TUNING" \
  common_config:="$FOLLOWER_CFG/trajectory_follower_autoware.yaml" \
  pi_config:="$FOLLOWER_CFG/longi_pi_autoware.yaml" \
  vehicle_config:="$AJOUNICE_ROOT/configs/vehicle/ioniq5.yaml"
```

`rostopic info /ctrl_cmd`에서 발행자는 `/longi_pi_autoware` 하나이고 구독자는 `/morai_ctrl_cmd_udp_sender`인지 확인한다. `rosparam dump "$MPC_TRIAL/ros_params.yaml"`로 실행 파라미터를 기록한다. 종료 예상 지점에서 정차해 0.25초 이상 상태 메시지가 들어온 뒤 controller와 bag을 정상 종료한다. 충돌·경계 접근·상태 중단이 있으면 운영자가 해당 trial 제어를 중단하고 정지시킨다. 종료 결과와 중단 원인은 trial 기록에 남긴다. 다음 trial에서는 `/ctrl_cmd` 발행자 종료를 확인하고 같은 ScenarioLoad부터 반복한다. 후보 순서는 `PP→MPC`, `MPC→PP`를 교대로 적용한다.

## 4. 독립 채점과 비교

```bash
python3 "$MPC_AB" score --bundle "$MPC_BUNDLE" \
  --bag "$MPC_TRIAL/drive.bag" --output "$MPC_TRIAL/scored"
```

`score`는 기록된 모든 Trajectory body를 고정 데이터와 비교한다. 첫 유효 제어 이후 raw `/Ego_topic`의 `morai_map` 위치·heading을 `map`으로 변환하고, 기존 `TrajectoryMatcher`로 경로 station·부호 있는 횡오차·heading 오차를 계산한다. 코너 영역은 **투영된 경로점**으로 정하므로 차량이 바깥으로 밀려나도 해당 구간 오차에 포함된다. 코너 내 1 m/s 이상 표본에서 RMS, 절댓값 p95와 최대를 산출한다. 종점 3 m, 실제 주행 거리 85% 이상, 0.25 m/s 이하가 0.25초 연속 확인되면 정차 완주로 표시한다. 충돌은 `/CollisionData` 관측 여부와 이벤트 여부를 함께 기록한다.

다음 명령으로 조향과 종방향 지표를 함께 기록한다. 양 후보에 50 Hz 재표본화와 0.1초 차분 구간을 동일하게 적용해 명령·실제 조향 변화율, 횡 jerk p95, 속도 오차 RMS를 비교한다. 제한값은 적용한 설정에서 읽는다. MPC의 각도·변화율 제약은 MPC 노드가 발행한 유효 조향 명령으로 검사한다. PI와 종료 게이트가 정지 구간에서 중립각·제동을 적용할 때의 변화율은 downstream 관측값으로 남긴다. 변화율 비교에는 bag의 수신 시각과 인접 유효 tick을 사용한다.

```bash
python3 "$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/score_control_quality.py" \
  --bag "$MPC_TRIAL/drive.bag" --tracking "$MPC_TRIAL/scored/gt_tracking.csv" \
  --steering-limit-deg 40 --command-rate-limit-radps 3.141592653589793 \
  --output "$MPC_TRIAL/scored/control_quality.json"
```

`compare_paired_runs.py`는 고정 경로의 채점 영역을 0.25 m 간격으로 정렬한다. 공통 경로 커버리지 80% 이상, 같은 위치의 속도 차이 중앙값 2 km/h 이내, 충돌 자료와 정차 완주가 확인된 pair를 비교한다. 외측 편차의 부호는 A·B에서 오른쪽, C–E에서 왼쪽이다. 같은 bundle에서 반복한 PP/MPC 쌍마다 `--pair`를 추가한다. `--require-repeats`를 적용하면 기본 3쌍 이상의 결과를 검사한다. `--timing`을 켜면 주행 중 timing과 코너 영역의 활성 모델 집계도 남는다. [최종 지표와 합격선](04-driving-and-evaluation.md)

```bash
python3 "$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/compare_paired_runs.py" \
  --bundle "$MPC_BUNDLE" --pair "$PP_TRIAL/scored" "$MPC_TRIAL/scored" \
  --timing --output "$MPC_TRIAL/paired.json"
```

v101에서 참조 자세의 차량 사각형이 모두 차로 안에 드는 것을 확인했다. 고정 lanelet ID와 참조 차체의 최소 여유는 다음과 같다.

| 구간 | lanelet 순서 | 최소 여유 |
| --- | --- | ---: |
| A | `200889 → 200392 → 200178` | 0.267 m |
| B · 두 속도 | `200315 → 200445 → 200311` | 0.384 m |
| C | `200258 → 200261 → 200315 → 200445` | 0.202 m |
| D | `201087 → 201086` | 0.620 m |
| E | `200311` | 0.597 m |

아래 예시는 A다. 두 후보에는 같은 lanelet ID 및 차량 설정을 사용한다. `tracking_footprint.footprint_outside_samples`와 완료·샘플 커버리지를 함께 기록한다. 기록된 자세 간 이동과 교차로의 중첩 영역을 고려해 해석한다.

```bash
python3 "$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/check_lane_footprint.py" \
  --reference "$MPC_BUNDLE/reference.csv" --tracking "$MPC_TRIAL/scored/gt_tracking.csv" \
  --map "$AJOUNICE_ROOT/kcity_map/lanelet_map/lanelet2_map_v101.osm" \
  --projector "$AJOUNICE_ROOT/kcity_map/lanelet_map/map_projector_info_v1.yaml" \
  --vehicle "$AJOUNICE_ROOT/configs/vehicle/ioniq5.yaml" \
  --lanelet-id 200889 --lanelet-id 200392 --lanelet-id 200178 \
  --output "$MPC_TRIAL/footprint.json"
```

## 5. 후보별 결과 집계

`campaign.json`의 `cases`에 사전 지정한 코너·참조 SHA·필요 반복 수를 넣고, `candidates`에 후보별 paired JSON 경로를 모은다. 아래는 A만 계획한 예다. B의 두 속도처럼 한 코너의 조건이 둘이면 각 조건을 별개 항목으로 적는다. `baseline`에 `pp`를 지정하면 15% 개선 기준을, `kinematic`을 지정하면 다이나믹의 10% 추가 개선 기준을 적용한다. 자동 실행 캠페인은 `require_supervised_receipts`를 켜 시작·정차·Park와 bag 기록을 함께 평가한다.

```json
{
  "campaign_id": "kcity-fixed-reference",
  "require_supervised_receipts": true,
  "cases": {
    "A": {
      "corner": "A",
      "reference_sha256": "24dbfdcb8ac543a08ac05bf26ee96e552780ea4b05074bb64043f6394d416b93",
      "min_pairs": 3
    }
  },
  "candidates": {
    "kinematic_n30": {"baseline": "pp", "paired_reports": ["A_n30/paired.json"]}
  }
}
```

```bash
python3 "$AJOUNICE_ROOT/base_ws/src/control/mpc_lateral_controller/scripts/summarize_morai_campaign.py" \
  --manifest "$MPC_CAMPAIGN/campaign.json" --output "$MPC_CAMPAIGN/report.json" --require-eligible
```

집계는 계획한 조건별로 통과·실패·증거 부족을 보고한다. 같은 bag이나 tracking CSV를 다른 반복으로 재사용할 수 없다. 고정 참조에서 선택한 후보는 [전체 스택 평가](04-driving-and-evaluation.md#실험을-넓히는-순서)에 전달한다.

## 실행기 검증 범위

독립 ROS master에서 실제 PP·MPC와 기존 PI를 구동했다. 게이트를 연 상태에서는 직렬화된 PI 명령이 그대로 전달됐다. PI만 일시 정지시킨 시험에서 마지막 raw 명령 뒤 약 67 ms에 첫 제동이 발행됐다. MORAI 통신을 모의 처리한 전체 순서에서는 정상 종료와 충돌 주입 모두 정차·Park 피드백과 마지막 제동까지 bag에 남았다. 같은 출발 자세에서 로드 응답이 사라진 시험은 제어기와 송신기를 기동하기 전에 중단됐다. 실행기 검증 기록은 `artifacts/evaluation/mpc_runner_smoke_20261209/`에 있다. 실제 MORAI의 제동 적용과 PP 대비 성능은 운영 세션에서 측정한다.
