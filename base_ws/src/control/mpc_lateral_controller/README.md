# 횡방향 MPC 실행

두 모델은 동일한 횡제어 입출력과 종방향 PI를 사용한다. `dynamic`은 선형 다이나믹 바이시클이고 `dynamic_pacejka`는 앞뒤 축의 Magic Formula 횡력을 적용한다. 두 모델의 실행 주기는 50 Hz다. 저속에서는 키네마틱 모델을 사용한다. Pacejka 설정에는 실측한 속도와 앞뒤 축별 슬립 범위가 필요하다. [모델 설계](../../../../docs/control/mpc/03-controller-design.md) · [Pacejka 검증](../../../../docs/control/mpc/19-pacejka-identification.md)

## 고정 경로에서 두 모델 비교

KIAPI 반경 35 m의 중속 정상 선회에 [선형 후보](config/ioniq5_linear_kiapi_medium_candidate.yaml)와 [Pacejka 후보](config/ioniq5_pacejka_kiapi_medium_candidate.yaml)를 사용했다. 시험의 예측 간격은 0.05초이고 호라이즌은 선형 20단계, Pacejka 24단계다. `mpc_pi.launch`를 사용할 때 `mpc_config`, `model`, `horizon_steps`를 후보에 맞춰 지정한다. 실측 모델 사용 범위와 호라이즌별 조향 변화율은 폐루프 기록에 있다. [KIAPI 폐루프 튜닝](../../../../docs/control/mpc/26-kiapi-lateral-mpc-closed-loop.md)

Highway_1의 140 km/h 직선에는 별도 [선형 고속 후보](config/ioniq5_linear_highway_candidate.yaml)와 [Pacejka 고속 후보](config/ioniq5_pacejka_highway_candidate.yaml)를 사용했다. 두 후보 모두 20단계 × 0.05초다. 고속의 지원 범위와 실제 조향·정지 조건은 시험 기록에 있다. [한계 기동과 고속 시험](../../../../docs/control/mpc/27-kiapi-limit-maneuver-results.md)

| `model` | 검증에 사용한 `mpc_config` |
| --- | --- |
| `dynamic` | [`config/ioniq5_linear_kc922_trial.yaml`](config/ioniq5_linear_kc922_trial.yaml) |
| `dynamic_pacejka` | [`config/ioniq5_pacejka_kc922_trial.yaml`](config/ioniq5_pacejka_kc922_trial.yaml) |

표의 설정은 K-City 41 km/h 포장 차로 변경 폐루프에 사용한 후보들이다. 같은 MORAI 차량, 참조 궤적, 종방향 PI와 odometry를 지정하여 `run_morai_trial.py --model … --mpc-config …`에서 비교한다. 좌우 반복과 다른 속도에서 확인한 범위는 실험 문서에 기록했다. [실행 순서](../../../../docs/control/mpc/10-closed-loop-runbook.md) · [폐루프 결과](../../../../docs/control/mpc/20-dynamic-pilots.md)

632 m 포장 경로 `kr98351`에는 [35 km/h 선형 설정](config/ioniq5_linear_kcity_35_trial.yaml)과 [35 km/h Pacejka 설정](config/ioniq5_pacejka_kcity_35_trial.yaml)을 사용했다. 두 설정은 전진 저속 요율 배율 0.77과 20–28 km/h의 조향 변화율 가중치 0.08→0.9를 사용한다. 35 km/h Pacejka 설정은 직접 CG 횡속도와 native 요율을 보존하는 검증용 `morai_validation_odometry.launch`에 연결한다. 20 km/h 포장 코너 `kr082`와 `kr114`에서 사용한 [선형 설정](config/ioniq5_linear_kcity_20_trial.yaml)과 [Pacejka 설정](config/ioniq5_pacejka_kcity_20_trial.yaml)은 동일한 키네마틱 저속 분기로 동작했다. [저속 및 중속 비교](../../../../docs/control/mpc/20-dynamic-pilots.md#별도-k-city-도로의-2035-kmh-추종)

K-City `200311+` S자의 55 km/h 목표 시험에 사용한 [Pacejka 설정](config/ioniq5_pacejka_kr311_trial.yaml)은 `morai_validation_odometry.launch` 및 순정 PI와 함께 실행했다. 같은 시험의 PP·선형 결과와 운행 범위는 [S자 경로 결과](../../../../docs/control/mpc/20-dynamic-pilots.md#대회-도로에서의-별도-55-kmh-시험)에 있다.

`kc914`·`kc918`의 [18 km/h 가상 게이트 설정](config/ioniq5_linear_moose_18_trial.yaml)은 `dynamic`으로 실행했고, 주행 중 키네마틱 모드에서 좌우 게이트를 통과했다. [무스형 회피 평가](../../../../docs/control/mpc/15-acquisition-and-lut-progress.md#k-city-주행-범위)

C36 급회전에는 [C32 Pacejka 설정](config/ioniq5_pacejka_c32_trial.yaml)과 [C34 선형 설정](config/ioniq5_linear_c34_trial.yaml)을 `morai_validation_odometry.launch` 및 순정 PI와 함께 사용했다. Pacejka는 목표 32 km/h에서 네 번, 선형은 목표 34 km/h에서 세 번 성능 기준을 통과했다. 두 설정의 마지막 주행은 현재 설치본에서 검증했다. [급회전 속도별 결과](../../../../docs/control/mpc/20-dynamic-pilots.md#c36-36-kmh-급회전)

[B32 급회전](config/ioniq5_pacejka_b32_trial.yaml)과 [D58 완만한 고속 우회전](config/ioniq5_pacejka_d58_trial.yaml) 후보도 같은 검증 odometry와 순정 PI를 사용한다. B32의 `vy_estimator/use_cg_twist`는 native Ego에서 보존된 CG 횡속도를 쓰므로 검증용 `/localization/kinematic_state`에 연결한다. `pacejka/max_yaw_bias_radps2`는 native 요율을 사용해 예측을 제한적으로 보정한다. B32의 `pacejka/use_morai_wheel_feedback`은 요율과 원본 시각 차이가 15 ms 미만인 Ego 등가 전륜각을 잔차 계산에 사용한다. 두 수신 토픽은 기본값 `/competition/raw_twist`와 `/Ego_topic`에서 `pacejka/morai_gyro_topic` 및 `pacejka/morai_ego_topic`으로 선택할 수 있다. 기본 설정에서는 요 보정을 끄고 위치 차분 횡속도를 사용한다. [차륜각 채널 대조](../../../../docs/control/mpc/13-morai-telemetry-export.md) · [급회전 및 우회전 실측](../../../../docs/control/mpc/20-dynamic-pilots.md)

## 기존 대회 시나리오에서 횡 MPC 실행

`scripts/run_planning_scenario.py`는 Planning Scenario Validator의 시나리오 로드, 경로 요청, 제동으로 대기하는 절차, ROS bag 녹화와 판정을 이용한다. 기존 PP를 횡 MPC로 교체하는 지점은 `pp_pi_autoware.launch` 호출 한 곳이다. 기존 종방향 PI와 MORAI UDP 송신기를 사용하고, 측위 방식에 따라 원래 제어기와 같은 odometry 토픽을 구독한다.

대회 `005` 완주에 사용한 [선형 다이나믹 바이시클 설정](config/ioniq5_linear_competition_trial.yaml)은 실제 속도 34·36·40 km/h에서 조향 변화 가중치 1.5·2.5·6을 보간한다. 기존 AW149 Smooth와 함께 실행했다. [대회 비교 결과](../../../../docs/control/mpc/20-dynamic-pilots.md#선형-mpc-대회-풀스택-005)

### 실행

아래 예는 검증한 Planning AW149 설치와 MPC 후보 빌드를 사용한다. `MPC_CAMPAIGN`은 시나리오와 목표 자세, 시간 제한, 센서와 네트워크, 녹화 목록을 지정하는 편집용 YAML이다. 대회 기존 YAML로부터 새 캠페인을 만들 때 장면 JSON과 플래닝 설정을 그대로 사용하고, 후보별 결과 경로를 지정한다.

```bash
export AJOUNICE_ROOT=/home/jihun/AjouNice2026
source "$AJOUNICE_ROOT/scripts/workspace/source_aw149.sh"
export PYTHONPATH="$AJOUNICE_ROOT/planner_logs/analysis/planning_simplify_runs/requester-python${PYTHONPATH:+:$PYTHONPATH}"
export MPC_ROOT=/home/jihun/AjouNice2026_mpc
export MPC_PKG="$MPC_ROOT/base_ws/src/control/mpc_lateral_controller"
export MPC_BINARY_PREFIX="$MPC_ROOT/artifacts/mpc_build/lut_candidate_20261209/devel"
export MPC_CONFIG="$MPC_PKG/config/ioniq5_effective_test.yaml"
export ROS_PACKAGE_PATH="$MPC_PKG:$ROS_PACKAGE_PATH"
export CMAKE_PREFIX_PATH="$CMAKE_PREFIX_PATH:$MPC_BINARY_PREFIX"

/usr/bin/python3 "$MPC_PKG/scripts/run_planning_scenario.py" \
  --model dynamic --mpc-config "$MPC_CONFIG" \
  "$MPC_CAMPAIGN" --dry-run
```

`requester-python`은 이 PC의 대회 경로 요청기가 사용하는 `pyproj`를 Validator 환경에 연결한다. `--dry-run`은 시나리오와 두 제어기 실행 경로를 출력한다. 예제의 `ioniq5_effective_test.yaml`은 조향 진동을 재현한 설정이다. 실제 풀코스는 별도 포장 구간의 조향 품질과 추종 기준을 충족한 설정을 `MPC_CONFIG`로 지정한 뒤 실행한다. `--execution`으로 재개할 때도 후보 모델, 조향 설정과 MPC 입출력 파일을 동일하게 지정한다. 실행본의 `localization_contract.json`에는 후보 launch 인자, MPC 바이너리·설정·launch 및 기존 PI 바이너리의 SHA-256을 함께 기록한다. `/ctrl_cmd`의 실행 중 소유자는 원래 검증 절차에서 확인하는 `/longi_pi_autoware`다. [조향 진동 분석](../../../../docs/control/mpc/17-competition-steering-oscillation.md)

원래 대회 시나리오의 녹화 목록과 함께 `/control/autoware/controller_valid`, `/control/autoware/failure_reason`, `/mpc_lateral_controller/debug/{timing,solver_status,active_model,lateral_error,heading_error,estimated_vy,estimated_vy_valid}`를 실제 토픽명으로 지정한다. `/Ego_topic`, `/Object_topic`, `/CollisionData`, `/planning/trajectory`, `/localization/control_kinematic_state`, `/control/command/steering`, `/ctrl_cmd`를 사용해 주행을 재구성하고 계획 경로와 GT를 비교할 수 있다.

수동으로 기존 스택을 구성할 때는 `morai_planning_stack.launch start_controller:=false`와 `mpc_pi.launch shadow:=false`를 사용한다. `/planning/trajectory` 발행자와 MORAI의 `/ctrl_cmd` 수신기를 확인한 뒤 활성 제어기를 실행한다.
