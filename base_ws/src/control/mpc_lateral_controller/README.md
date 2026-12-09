# 기존 대회 시나리오에서 횡 MPC 실행

`scripts/run_planning_scenario.py`는 Planning Scenario Validator의 시나리오 로드, 경로 요청, 제동으로 대기하는 절차, ROS bag 녹화와 판정을 이용한다. 기존 PP를 횡 MPC로 교체하는 지점은 `pp_pi_autoware.launch` 호출 한 곳이다. 기존 종방향 PI와 MORAI UDP 송신기를 사용하고, 측위 방식에 따라 원래 제어기와 같은 odometry 토픽을 구독한다.

## 실행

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
