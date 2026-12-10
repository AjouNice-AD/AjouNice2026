# 주행 실험, 튜닝, 완료 기준

이 문서에는 기존 비교 도구와 K-City 평가 기준을 정리했다. 후속 Pacejka의 차량 계측과 한계 기동 비교에는 현행 페이즈별 실행 순서를 적용한다. [Pacejka 횡 MPC 제작 계획](25-pacejka-lateral-mpc-phase-plan.md)

## 기존 도구와 연결

- 고정 참조 시험은 `trajectory_generator → trajectory_validator → follower`를 사용한다. `trajectory_batch_runner`의 ScenarioLoad, Ego 시작 위치 확인, validator armed, controller 실행, `goal_reached` 확인의 순서를 재사용한다. 현재 manifest는 차로 변경 258행, 회피 105행이다. 먼저 적은 수의 유효한 시나리오를 골라 실험용 manifest를 만든다. [배치 러너](../../../base_ws/src/control/trajectory_batch_runner/README.md) · [차로 변경 manifest](../../../base_ws/src/control/trajectory_batch_runner/manifests/highway_lc_manifest.csv) · [회피 manifest](../../../base_ws/src/control/trajectory_batch_runner/manifests/obstacle_avoidance_manifest.csv)
- 실험용 launch에서 generator·validator의 기본 `/control/trajectory`와 Autoware follower의 `/planning/trajectory`를 동일 실험 토픽으로 맞춘다. state provider와 state 토픽도 명시한다. 기존 validator는 첫 trajectory와 생성기 CSV 경로를 요구한다. 기록을 시작하려면 validator의 `~controller/purepursuit_parameter_namespace`를 실제 파라미터가 올라간 MPC namespace에 연결하거나 어댑터를 둔다. 후보 이름과 파라미터 snapshot은 별도 실험 metadata에 같이 저장한다. [배치 runtime 설정](../../../base_ws/src/control/trajectory_batch_runner/config/runtime/default.yaml) · [validator 기록기](../../../base_ws/src/control/trajectory_validator/src/trajectory_validator/recorder.py)
- 재계획이 있는 full stack은 planning과 state provider를 그대로 두고 기존 planning scenario validator 수순을 활용한다. 독립 GT 지표는 bag에서 계산한다. 조향 제어 당시 이용 가능했던 trajectory 버전에 대한 오차와 코스/차로 경계에 대한 결과를 함께 본다. 기존 validator의 odometry 기반 오차, 독립 GT 오차, 규칙 위반 로그는 각각 보관한다. [기존 full-stack validator 순서](../../planning/SCENARIO_VALIDATOR_RUNBOOK.md) · [validator 산출물](../../../base_ws/src/control/trajectory_validator/README.md)

## 실험을 넓히는 순서

기존 K-City PP 분석에서 첫 좌회전 A와 코스 중반 좌회전 B는 **진입 헤딩 피크부터 출구 횡오차 피크까지** 채점한다. 우회전 C와 약 58–59 km/h 구간 D·E가 방향 및 속도 비교 구간이다. 20/30 km/h 직선·정지는 입출력과 저속 동작을 확인하는 시험이다. [기준 주행 분석과 관심 구간](07-pp-baseline-corners.md)

| 단계 | 주행 구성 | 판정 |
| --- | --- | --- |
| PP 기준과 수집 점검 | 20/30 km/h를 시작 후보로 직선→정지 2조건, 좌·우 일정 곡률 4조건, S자 또는 차로 변경 2조건. 같은 8조건을 PP와 키네마틱 각각 3회 도는 예시는 48회다. | repeatability, 시작 위치, 타이어 부호, 경로 점이 끝날 때 동작, 주기와 시간축을 먼저 확인한다. |
| 모델의 열린 루프 평가 | 식별에 쓰지 않은 좌·우 조향, 규정된 속도 및 곡률에서 같은 실제 조향이 주어졌을 때 예측 정확도를 비교한다. | 키네마틱 오차가 커지는 속도·곡률·`v_x²κ` 구간을 고정한다. 키네마틱과 다이나믹 각각의 예측 bias와 구간별 편차를 기록한다. |
| 다이나믹을 포함한 닫힌 루프 | 저속 회귀 8조건과 Dynamic의 개선을 검증할 중고속 곡선, 차로 변경, 회피를 포함한다. 짧은 pilot 뒤 현재 PP의 검증 속도와 경로 제약에 맞춰 속도를 단계적으로 높인다. 초기 횡/각도 편차, stop-and-go, 입력 중단·재시작을 별도로 시험한다. | 동일 `v_x²κ` 범위와 실제 속도에서 matched comparison. 후진이 운영에 필요하면 기하·정지 회귀 시험에 포함한다. |
| 동결 후 최종 평가 | 튜닝에 사용하지 않은 경로, 방향/초기조건 조합 및 full-stack 경로를 test에 배정한다. 훈련에 쓰지 않은 시나리오에서 PP와 고정 후보를 같은 조건으로 재실행한다. | nominal 완주·추종·실시간 게이트와 장애 주입에서의 정지/복귀 조건을 채점한다. 실패와 중단도 집계한다. |

run 단위로 map/차량·물리 설정·참조 경로 hash·초기 pose/gear/speed·목표속도·friction/weather·시드·시뮬레이터 시간 모드·CPU 부하를 고정한다. PP/MPC 실행 순서는 교차하고 warm-up 및 채점 창을 공통 적용한다. 두 run의 속도 차이는 같은 station에서 비교해 주행 구간 중앙값 차이 **2 km/h 이하**를 초기 비교 조건으로 둔다. 속도 불일치 run도 완주·정지·속도 오차 판정에는 남긴다. 매개변수 **식별**, 제어기 **튜닝**, 최종 **test**는 route/시나리오와 run 단위로 분리한다. 최종 지표에는 사용 trajectory와 채점 코드 버전을 남긴다.

### 맵 전체 구간과 식별 영역

v101에서 방향을 포함해 **차량 통과가 허용된 도로 1,209개**를 전수 대조했다. 35개의 연결 그룹과 그래프상 고립 구간 20개가 있으며, 여러 출발 위치와 경로가 필요하다. 현재 Mission Planner의 차단 목록 8개를 적용한 운영 기준 분모는 1,201개다. 양방향 허용 도로의 두 방향, 합류·분기·교차로 접근, 정상 차로 변경을 별도로 기록한다. [대회 경로](../../../base_ws/src/planning_addons/competition_route_requester/config/kcity_v101_competition_route.yaml) · [Mission Planner 제한](../../../base_ws/src/planning_addons/ajounice_planning_integration/config/mission_planner_kcity_v101.yaml)

Autoware planning overlay를 소싱하고 워크트리 루트에서 목록을 생성한다. 이 목록은 맵·투영·정책·확장 모듈의 SHA, 진행 방향, 전이, 연결 그룹, 속도별 대상 ID를 보존한다. [목록 생성기](../../../base_ws/src/control/mpc_lateral_controller/scripts/inventory_kcity_coverage.py)

```bash
python3 base_ws/src/control/mpc_lateral_controller/scripts/inventory_kcity_coverage.py \
  --output artifacts/evaluation/kcity_v101_coverage.json
```

맵에 적힌 속도제한만 적용한 전체 물리 도로의 20/35/55 km/h 도달 후보는 1,209/1,194/1,156개다. 고정 참조 및 실제 planner 시험에서 접근 거리·곡률·정지 거리를 반영해 각 속도에서 주행 가능한 표본 수를 다시 계산한다. PP·MPC가 실제로 통과한 같은 station에서 속도대를 충족했을 때 커버리지로 집계한다. 결과에는 방향별 구간 수와 km, 도달하지 못한 이유 및 재주행 계획을 남긴다.

도로 중심선의 공유 끝점은 지오메트리에서 한 번만 저장하고, 각 도로가 시작하는 station은 따로 기록한다. 이전 `route_station.csv`에서는 공유 끝점 다음의 짧은 연결부에 앞 도로 라벨이 이어질 수 있었다. 보관한 `kr082`·`kr076`·`kr114`·`kr55sw`는 v101의 방향별 도로 외곽을 기준으로 다시 대조했다. `kr55sw`의 0.5 m 공통 표본에서 세 제어기가 모두 55.000 km/h 이상인 위치는 `201444+`의 87.25 m였다. 해당 재생성에서는 기준 자세·속도와 전체 추종 점수가 같았다. 방향별 속도 실적은 원래 bag을 유지하고 이 대조를 거쳐 집계한다.

포장 사진·목표 완주·Park·무충돌·차체 외곽 조건을 만족한 서로 다른 고정 참조 기록 **103건**에서 실제로 관측한 방향은 합집합 **73개**, 세 제어기가 같은 위치를 지난 교집합 **33개**였다. 실제 20/35/55 km/h 이상을 관측한 합집합은 **58/18/2개 방향**, 세 제어기 교집합은 **29/12/1개 방향**이었다. 34.5 km/h 이상을 관측한 합집합·교집합은 30·19개 방향이었다. 같은 지도 방향과 1 m 위치 칸으로 중복을 제거했다. 55 km/h 이상을 관측한 합집합은 4칸이며 세 제어기의 교집합은 2칸이다. `kr98554-55`에서 PP가 차체 외곽 기준을 넘은 표본은 독립 경로 성능표에 남겼다. 현 관측 수는 방향마다 실제로 지지한 위치 칸을 뜻한다. 원본은 `artifacts/evaluation/mpc_kcity_breadth_20261210/actual_observed_fixed_union_0834.json`에 있다.

차량 식별에는 일반 랩과 함께 직선 페달 자극, 일정 곡률 좌·우 조향, 방향 전환, 코너 중 가속과 제동을 수집한다. 속도, 종가속·횡가속의 부호와 크기, jerk, 축별 slip을 실제 기록에서 조합해 coverage를 확인한다. 각 조합의 지원을 독립 run 수와 지속 시간으로 집계한다. 원시 bag, 물리·시나리오 설정, 가능할 때는 네 바퀴 시간계열을 함께 보관한다. [MORAI 원시·화면 계측](13-morai-telemetry-export.md)

## 채점 지표와 합격선 초안

12월 9일 같은 코스의 PP 완주 3회에서 움직이는 유효 표본의 횡오차 RMS는 **0.163–0.168 m**, 절댓값 p95는 **0.380–0.404 m**, 최대치는 **0.797–0.814 m**였다. 구간별 실험 비교에서는 같은 속도와 초기조건으로 PP를 기록한다. 아래 수치는 시작 목표다. baseline 반복 편차, 차로 너비와 차량 외곽 여유를 확인한 뒤 **탐색 시작 전에** 시나리오별 적용 범위와 함께 고정한다. [현재·과거 기준 기록의 적용 범위](07-pp-baseline-corners.md)

| 지표 | 제안하는 최종 확인 기준 |
| --- | --- |
| 완주·외곽·충돌 | 정상 test의 모든 run 완주. 충돌, 지정 drivable corridor 이탈, 의도치 않은 안전정지 각각 0회. 차로 변경은 두 차로와 허용 전이 구간의 corridor를 사용한다. 차량 전체 footprint로 경계를 확인한다. |
| 횡오차 `e_y` | 독립 GT rear-axle pose를 진행이 연속된 기준 경로에 투영한다. 정상 추종에서 횡오차 RMS ≤0.20 m, 절댓값 p95 ≤0.35 m, 절댓값 최대 ≤0.60 m를 시작 목표로 둔다. 차량 폭·heading으로 계산한 경계 여유가 더 작으면 외곽 기준을 우선 적용한다. 초기 오프셋 회복 구간은 합류까지 시간·최대편차를 별도로 보고하되 완주·외곽 집계에 포함한다. |
| heading·조향·종방향 | heading 오차 절댓값 p95 ≤3°를 시작 목표로 둔다. 명령/실제 조향 RMS와 p95 변화율, 좌우 반전 빈도, 횡가속도와 jerk, 속도 오차 RMS, 정지 위치를 기록한다. 각도·rate 한계 위반 0. 조향 p95 변화율이나 횡 jerk p95, 속도 RMS가 PP 대비 10% 넘게 나빠지는지 검사한다. 제로에 가까운 PP 지표는 반복 편차를 기준으로 절대차를 판정한다. 모든 후보에 같은 샘플링과 필터를 적용한다. |
| PP 대비 개선 | 사전 지정 곡선·차로 변경에서 시나리오별 paired 횡오차 RMS의 중앙 개선률 **15% 이상**을 목표로 한다. 최소한 반복 주행 편차보다 큰 개선이어야 하며 저속 직선/정지의 완주율·경계·속도 오차도 함께 통과해야 한다. |
| 다이나믹 추가 채택 | 사전 지정 중고속 구간에서 키네마틱 대비 0.5–1.0 s 위치·heading 예측과 닫힌 루프 횡오차를 비교한다. 주 지표인 닫힌 루프 횡오차 RMS가 **10% 이상** 좋아지고 반복 편차를 넘으며, 공통 저속·제약·실행시간 기준을 만족할 때 채택한다. |
| 50 Hz와 실패 정책 | nominal worst-load 재현에서 solve 실패와 20 ms deadline 초과 0건, tick→steering publish p99 ≤15 ms. release jitter와 poll·송신·실제각 지연은 별도 분포로 보고한다. stale input, pose jump, timeout 주입에서는 지정된 validity·제동·reset 상태로 전이되는지 확인한다. |

한 run에서 일정 거리 간격으로 대응시키고 시나리오별 통계와 최악 run을 함께 보고한다. 정차의 시간 기반 지표와 주행의 거리 기반 지표는 각각 정의한다. 요약에는 횡오차 RMS/p95/max, 완주·충돌·경계·시간 초과의 원시 건수와 분모, 속도 구간별 성능, steering·yaw rate·`e_y` 시계열을 남긴다. 제어기 결함으로 중단된 run은 실패에 포함하고, 인프라 중단은 원인과 재실행을 기록한다.

## 튜닝을 끝내는 방법

1. 단위·조향 반응·state age·경로 참조가 맞는 후보만 튜닝한다. 정적 물리 파라미터와 actuator 파라미터를 먼저 동결한다.
2. 키네마틱에서 조향 변화율/가중치와 횡오차 trade-off를 맞춘 뒤 heading·terminal, horizon을 제한된 순서로 조절한다. 고속 곡선에서 남는 오차는 표준화된 rollout으로 재현한다. 다이나믹에는 같은 규모의 탐색 예산을 배정하고 물리 파라미터 재추정이 필요한 경우 별도 식별 run으로 돌아간다.
3. 절대 게이트를 먼저 통과한 후보 중 paired 추종 성능을 기준으로 고른다. 최종 후보를 고정하고 한 번의 독립 test 캠페인으로 판정한다. 최종 test의 실패를 보고 해당 조건을 튜닝에 쓴 경우 새 미사용 세트를 확보한 뒤 다시 평가한다.
4. 선형·비선형 후보의 독립 차량 모델 검증 및 합의한 폐루프 평가를 끝내면 완료로 기록한다. 한 배치의 예산이 끝나거나 연속 3배치에서 개선폭이 2%와 반복 편차 중 큰 값 이하이면 그 배치를 닫고, 실패 원인을 분류해 수집·모델 식별·제어기 설정 중 다음 변경을 선택한다. 새 조건과 결과를 기록하며 검증을 재개한다. 운용 기준은 통과 후보가 나오기 전까지 기존 PP다.
