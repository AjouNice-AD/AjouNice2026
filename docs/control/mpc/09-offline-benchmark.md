# MPC 오프라인 재생과 폐루프 확인

기존 PP 주행의 `/planning/trajectory`와 `/localization/control_kinematic_state`만 뽑아 MPC shadow 입력으로 재생한다. 같은 구간에서 horizon 30/24의 계산 시간, 유효 출력, OSQP 상태를 비교할 수 있다. 저장된 상태는 PP가 만든 주행 결과이므로, 주행 성능 채택은 MPC 명령이 차량에 실제 반영되는 별도 MORAI 폐루프에서 판단한다. [평가 기준](04-driving-and-evaluation.md) · [PP 구간과 좌표](07-pp-baseline-corners.md)

## 제어 노드만 독립 빌드

새 worktree에서 별도의 ROS 설치 공간을 만든다. 프로젝트에 포함된 OSQP를 설치하고, 계획 메시지와 MPC·종방향 PI 패키지의 종속성만 빌드한다. 횡제어 노드는 빌드에서 선택한 OSQP 0.6.3을 정적으로 링크한다. 두 worktree의 ROS 환경이 한 셸에 합쳐지지 않도록 새 터미널에서 실행한다.

```bash
cd /home/jihun/AjouNice2026_mpc
mpc_root=$(git rev-parse --show-toplevel)
mpc_build="$mpc_root/artifacts/mpc_build"

git submodule update --init -- base_ws/src/morai/morai_msgs
source /opt/ros/noetic/setup.bash
python3 planning_ws/tools/prepare_osqp.py

catkin_make_isolated --install --source "$mpc_root/planning_ws/src" \
  --build "$mpc_build/planning_build" --devel "$mpc_build/planning_devel" \
  --install-space "$mpc_build/planning_install" --only-pkg-with-deps autoware_planning_msgs \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  --make-args -j2
source "$mpc_build/planning_install/setup.bash"

catkin_make_isolated --install --source "$mpc_root/base_ws/src" \
  --build "$mpc_build/base_build" --devel "$mpc_build/base_devel" \
  --install-space "$mpc_build/base_install" --only-pkg-with-deps mpc_lateral_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -Dosqp_DIR="$mpc_root/planning_ws/external/install/lib/cmake/osqp" --make-args -j2
source "$mpc_build/base_install/setup.bash"
```

C++ 회귀 검증은 `cmake --build "$mpc_build/base_build/mpc_lateral_controller" --target run_tests_mpc_lateral_controller`로 실행한다. OSQP 제공 위치와 실제 ROS 설치 경로를 확인한 뒤 재생한다.

## 재생 명령

1. MPC를 빌드한 독립 워크스페이스의 `setup.bash`를 source한다.
2. 아래는 완주 기록 `wave_clean_05`의 A 구간을 30단계와 24단계로 비교하는 예시다. 스크립트가 매 후보에 전용 loopback ROS master를 시작하고 그 안에서만 `shadow:=true`로 노드를 실행한다. 기존 운영 ROS master와 Simulator에는 명령을 보내지 않는다.

```bash
cd /home/jihun/AjouNice2026_mpc
mpc_run_root=/home/jihun/AjouNice2026/planner_logs/analysis/planning_simplify_runs
mpc_bag=$(python3 - "$mpc_run_root" <<'PY'
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
runs = list(root.glob("20261209*wave_clean_05/summary.json"))
if len(runs) != 1:
    raise SystemExit("select the verified wave_clean_05 summary explicitly")
run = json.loads(runs[0].read_text())
if run["reason"] != "SUCCESS":
    raise SystemExit("selected bag is not the completed baseline")
print(run["bag"])
PY
)
mpc_output="artifacts/evaluation/mpc_shadow_A_$(date +%Y%m%d_%H%M%S)"
rosrun mpc_lateral_controller replay_benchmark.py \
  --bag "$mpc_bag" --output "$mpc_output" \
  --horizon-steps 30 24 --prediction-dt 0.05 --start 36 --duration 9 --warmup 1
```

추가 bag은 `--bag`을 반복 지정한다. A–E의 아래 창은 `wave_clean_01,03,05`의 PP 분석 CSV 시각을 합친 범위에서 정했다. 재생 시작에 여유를 두고 데이터 수신·초기화에 쓰는 1초는 계측 구간에서 제외한다.

| 구간 | 세 기록의 구간 시각 | 재생 설정 |
| --- | --- | --- |
| A 첫 좌회전 | 38.64–43.18초 | 시작 36초, 길이 9초 |
| B 코스 중반 좌회전 | 149.62–154.52초 | 시작 147초, 길이 10초 |
| C 중속 우회전 | 132.46–136.56초 | 시작 130초, 길이 9초 |
| D 58 km/h 우회전 | 181.52–184.58초 | 시작 179초, 길이 9초 |
| E 58 km/h 우회전 | 159.82–162.84초 | 시작 157초, 길이 8초 |

기본 비교는 키네마틱이다. 다이나믹 시험에는 확인된 차량 `m, l_f, l_r, I_z, C_f, C_r`를 담은 YAML을 `--model dynamic --mpc-config <경로>`로 지정한다. 상태·조향 응답의 식별 조건과 유효 속도 범위를 기록한다. (C_f)와 (C_r)는 축별 합산 강성이다.

## 읽어야 할 결과

- 후보 디렉터리의 `case.json`에는 원본 bag 경로·파일 크기·수정 시각·메시지 수, horizon, 모델, 재생 범위가 있다. `loaded_controller_params.json`은 실제 노드의 ROS 파라미터다.
- `timing.csv`는 ROS stamp와 monotonic 수신 시각, release lateness, tick compute, publish 지연, solver 시간과 상태 age를 남긴다. ROS clock 진행과 초기화 제외 조건을 통과한 행에 `measured=true`가 붙는다. 두 후보의 측정 건수와 유효/무효 명령 건수를 먼저 확인한다.
- `summary.json`에서는 유효 명령 기준 release→publish p50/p95/p99/max, deadline 초과 건수, solver 시간과 반복 수, 유효 명령 빈도를 본다. 다른 debug 토픽의 solver 상태·모델·실패 사유는 각각 수신 집계이며 timing 행과 샘플 단위로 결합하지 않는다.
- `replay_timing_screen`은 측정 중 deadline 초과가 없고 유효 명령의 p99가 15 ms 이하인가만 표시한다. 입력 유효성, 전 구간의 50 Hz 성능, 유효 명령 비율, MORAI 폐루프 기준은 별도로 본다.

## 2026-12-09 실행 결과

`control/mpc`의 OSQP 제어기를 독립 workspace에 빌드·설치했다. 코어 gtest 5개가 통과했다. 별도 ROS master의 active 모드에서는 새 횡제어기와 기존 PI가 연결됐고, PI 한 개만 `/ctrl_cmd`를 발행했다. stale odometry를 주입했을 때 `controller_valid=false`와 기존 PI 제동을 확인했다.

임시 UDP 포트에서 두 후보의 전체 신호 경로를 합성 패킷으로 확인했다. Ego 18 km/h는 GT odometry 5.0 m/s가 됐고, 조향 명령이 기존 PI를 거쳐 40° 기준의 정규화 송신값으로 변환됐다. Ego 패킷을 중단하면 PP와 MPC 모두 UDP 가속·제동·조향 `[0, 1, 0]`을 보냈다. 합성 heading 변화율 0.120 rad/s에서 GT `angular.z` 중앙값은 0.120003 rad/s였고, 다이나믹 모델 활성 진단은 73개였다. 실제 실행 경로와 바이너리 SHA를 `/proc`에서 확인했다. 로그와 증거는 `artifacts/evaluation/mpc_udp_integration_20261209/`에 있다.

완주한 `wave_clean_01/03/05`의 A–E에서 초기 1초를 제외하고 horizon별로 채점했다. p99는 각 구간의 세 run 중 큰 값이다. 아래는 ROS bag의 PP pose를 사용한 계산시간이며 실제 추종 채점은 [폐루프 절차](10-closed-loop-runbook.md)에서 다룬다.

| 구간 | N=30 유효 tick / p99 ms | N=24 유효 tick / p99 ms | 20 ms 초과 |
| --- | --- | --- | --- |
| A | 1,197 / 0.380 | 1,198 / 0.296 | 0 |
| B | 1,350 / 0.356 | 1,349 / 0.296 | 0 |
| C | 1,198 / 0.343 | 1,197 / 0.322 | 0 |
| D | 1,199 / 0.383 | 1,199 / 0.326 | 0 |
| E | 1,049 / 0.400 | 1,049 / 0.296 | 0 |

전체 11,985 tick에서 무효 명령과 deadline miss는 각각 0건이었다. 구간별 유효 명령 빈도는 49.998–50.002 Hz였다. 정확도 확인 전의 첫 폐루프 후보는 N=30으로 둔다. OSQP 교체 조건은 재생 시험에서 발생하지 않았다.

동일한 조향 응답 적합을 적용한 K/D 30단계의 `wave_clean_05` A·B·D 비교에서는 2,495 tick 모두 유효했고 20 ms 초과는 0회였다. 구간별 p99 최대는 K 0.371 ms, D 0.358 ms였다. D의 모델 진단에는 상태/예측 속도 조건에 따른 키네마틱 fallback 표본이 포함된다. 동역학 계수는 [별도 식별 근거](11-calibration-evidence.md)의 잠정 유효값이다.

로컬 산출물은 `artifacts/evaluation/mpc_run_20261209_164825/`, `mpc_effective_20261209_165507/`에 있다. 첫 측정은 동적 링크된 실행물이었고, 기존 worktree의 로더 경로로 잡힌 OSQP와 새 worktree에서 만든 OSQP의 SHA-256이 동일했다. 이후 OSQP를 정적으로 링크하고 설치물·코어 테스트를 다시 확인했다. B 재생에서는 후보 각각 449개 유효 tick, deadline 초과 0회, p99 K **0.326 ms**, D **0.318 ms**였다. [재생 설정](#재생-명령)에 B의 시작·길이와 식별 YAML을 넣으면 재현할 수 있다.

### 조향 응답을 적용한 horizon 비교

정적 링크 설치물과 식별 YAML로 B 구간의 `wave_clean_05`를 다시 재생했다. 예측 간격은 50 ms, 발행 주기는 20 ms다. blocking은 첫 12개 조향을 개별 최적화하고 뒤쪽 4단계씩을 같은 조향 변수로 묶는다. 수치는 타이머 예정 시각부터 유효 조향 발행까지의 p99다.

| 예측 단계 / 시간 | 키네마틱 p99 | 다이나믹 p99 | 다이나믹 blocking p99 |
| --- | ---: | ---: | ---: |
| 20 / 1.0 s | 0.240 ms | 0.254 ms | — |
| 24 / 1.2 s | 0.273 ms | 0.289 ms | — |
| 30 / 1.5 s | 0.345 ms | 0.308 ms | — |
| 40 / 2.0 s | 0.488 ms | 0.473 ms | 0.279 ms |
| 60 / 3.0 s | 0.771 ms | 0.858 ms | 0.368 ms |

12개 후보의 5,394개 tick이 모두 유효했다. 20 ms 초과는 0회, 전체 최대는 0.963 ms였다. 60단계까지 B의 재생에서 시간 여유를 확인했다. 첫 폐루프 기준은 30단계로 두고 24·40을 함께 평가한다. 20·60과 blocking은 실제 추종 차이 또는 최악 부하를 설명할 때 추가한다. 데이터는 `artifacts/evaluation/mpc_horizon_grid_20261209_170416/`에 있다.

## 실제 MORAI 시험 연결

동일한 고정 참조를 반복할 첫 시험은 `trajectory_batch_runner`의 실험용 `iteration_stack.trajectory_follower`에서 launch 패키지/파일/인자를 바꾸는 방식으로 준비할 수 있다. 기존 배치 기본값은 PP를 실행한다. 샘플 생성기의 trajectory 토픽, 두 follower의 state 토픽, validator가 기록하는 PP/MPC 진단을 먼저 일치시킨다. A–E에는 원본 좌표가 들어 있는 동일 참조와 MORAI 시작 pose를 쓴다. [배치 러너](../../../base_ws/src/control/trajectory_batch_runner/README.md) · [실험용 runtime 블록](../../../base_ws/src/control/trajectory_batch_runner/config/runtime/default.yaml)

동일한 planning stack으로 전체 코스를 비교할 때 기존 planning scenario validator의 controller 실행 지점은 PP launch에 고정되어 있다. 전용 캠페인에서 controller launch를 선택하는 연결을 구현한 뒤, 시나리오·속도·초기조건과 기록 토픽을 고정한다. 이 시험에서는 한 Simulator 제어권과 최종 `/ctrl_cmd` 발행자 한 개를 확인한다. [현재 controller 실행 지점](../../../base_ws/src/planning_addons/planning_scenario_validator/src/planning_scenario_validator/runner.py#L737-L748)

기존 `ego_network_competition_local.json` 경로는 UDP를 쓰므로 첫 폐루프는 같은 실시간 경로로 계측한다. 공식 Synchronous Mode는 ROS 프로토콜로 `WaitForTick`을 쓰는 별도 방식이며, 현재 profile의 lockstep 사용 가능 여부는 검증하지 않았다. [MORAI Synchronous Mode](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/synchronous-mode)
