# 50 Hz 키네마틱·다이나믹 MPC 설계

## 공통 경로 추종기

1. 입력 시각·프레임·상태를 검사하고 rear-axle `base_link`를 경로 진행 방향과 함께 투영한다. 이전 진행 위치와 heading을 사용해 겹치는 경로나 교차로에서 잘못된 segment를 잡는 경우를 줄인다.
2. `s`를 따라 경로 곡률 `κ`, 진행 방향, 목표속도를 horizon에 샘플링한다. `time_from_start`는 유효하고 증가하는 경우에 사용한다. 종료 정차 중 3개 trajectory에서 시간과 steering 참조가 모두 0인 경우를 확인했다. 기하 기반 진행과 명시적 정지 구간을 기본 경로로 두고, 미리보기 속도는 현재 실제 속도에서 시작해 목표속도와 기존 PI의 응답을 반영한다.
3. 참조 곡률에서 조향 feedforward, 현재 후륜축의 횡오차 `e_y`와 차체 heading 오차 `e_ψ`에서 피드백을 얻는다. 기존 PI가 종방향을 닫으므로 MPC의 결정변수는 **조향**이다. 우선 yaw·좌표·정지 의미를 공유하는 C++ QP로 구성하고 예측 모델만 바꿀 수 있게 한다.
4. 비용은 `e_y²`, `e_ψ²`, feedforward 대비 조향 편차², 조향 변화율² 및 terminal error로 시작한다. 조향각과 명령 변화율은 확인된 가용 범위에서 제약을 둔다. 좁은 구간의 차량 외곽 통과 여부는 별도로 계산한다. 물리 모델과 기준경로 처리 확인을 마치고 나서 가중치와 horizon을 조정한다.

`mpc/weight_front_lateral`은 목표 자세와 비교한 차체 전단의 횡편차도 비용에 반영한다. 전진에서는 `e_y + (휠베이스 + 전방 오버행)·e_ψ`를 소각도에서 사용하고, 후진에서는 방향 부호를 적용한다. 기본 가중치는 0이다. 시험에서 활성화할 때는 IONIQ 5의 `vehicle/front_overhang_m`에 0.845 m를 사용한다. 기준 궤적과 차량 외곽의 관계는 실제 주행에서도 계속 채점한다.
5. 직전 최적해의 시간축을 실제 경과 시간만큼 옮겨 새 예측 grid에 재샘플링하고 매 tick 첫 조향만 발행한다. 불능·NaN·입력 stale·deadline 초과는 사유와 validity를 내보내 기존 PI의 정지 경로로 전달한다. 경로 형상이나 진행 위치가 불연속으로 바뀌면 참조 매칭과 warm start를 초기화한다. 정상 재계획에서 자기가 발행한 조향 명령 이력은 유지하고, 안전 정지나 차량 리셋 후에는 actuator 상태를 재초기화한다. 기존 PI의 정지·신선도 검사와 pose jump 제동은 공통 사용한다.

## 최적화 문제와 솔버

**첫 구현은 키네마틱과 다이나믹 모두 C++에서 OSQP 0.6.3으로 푸는 선형 시변 MPC**로 설계한다. 두 모델을 현재 속도와 참조 궤적 주변에서 선형화·이산화하면 매 tick 한 번의 convex QP가 된다. 로컬 planning provider의 `libosqp.so`는 `osqp_version()`으로 **0.6.3**을 확인했다. 실행 중인 planning path optimizer는 이 라이브러리와 ROS1 `autoware_osqp_interface`를 로드하고, 확인 시점의 `mpt/use_acados`는 false였다. 새 횡제어 노드의 라이브러리 링크와 50 Hz 실행시간은 구현 이후 확인한다. [기존 ROS1 연동](../../../planning_ws/src/autoware_osqp_interface/CMakeLists.txt) · [Autoware MPC 알고리즘](https://autowarefoundation.github.io/autoware_universe/main/control/autoware_mpc_lateral_controller/model_predictive_control_algorithm/)

| 항목 | 첫 구현의 범위 |
| --- | --- |
| 결정변수 | `U = [u₀, …, u₂₉]`. `uᵢ`는 전륜 등가 조향 **명령** [rad]이다. 50 ms × 30단계로 **1.5초**를 예측하고, **20 ms마다** 새로 풀어 `u₀`만 보낸다. 적용각 `δ`는 조향 응답이 확인되면 예측 상태로 둔다. |
| 목적함수 | 예측 `e_y`와 `e_ψ`, `uᵢ−u_ref,ᵢ`, 조향 변화량 `Δuᵢ`, 마지막 상태 오차에 가중치를 주고 제곱합을 최소화한다. 조향 가중치를 양수로 두고, 종방향 예측 속도는 실측 속도와 목표속도 및 기존 PI 응답으로 정한다. |
| 제약 | 각 `uᵢ`의 전륜각 상·하한, `Δuᵢ`의 변화율 상·하한. 첫 항 `Δu₀=u₀−u_prev`에는 직전 명령과 실제 제어 간격을, 나머지 항에는 예측 grid 간격을 적용한다. 초기 QP의 경우 **30개 변수와 60개 양측 제약 행**이다. |
| QP 조립 | 선형 예측식 `xᵢ₊₁=Aᵢxᵢ+Bᵢuᵢ+dᵢ`을 대입해 미래 상태를 `U`의 함수로 표현한다. OSQP에는 `min ½ Uᵀ P U + qᵀ U`와 `l ≤ A_qp U ≤ h`를 전달한다. 키네마틱과 다이나믹의 차이는 예측 행렬에 들어간다. |

**실행 경로**는 OSQP C API에 붙는 C++ 코드로 구성한다. 기존 ROS1 래퍼에는 warm start와 값 갱신 기능이 있다. 시간 제한 설정과 데이터 갱신 오류 확인은 native C API로 처리한다. Workspace와 CSC 행·열 인덱스를 초기화 때 잡고, tick에서는 `q`, 제약 bounds, 필요한 `P` 값만 갱신한다. 초기 조향 제약 행렬 `A_qp`는 고정이다. 이전 해는 실제 경과 시간만큼 옮겨 warm start한다. `P`의 값이 바뀌면 수치 분해가 다시 필요할 수 있으므로, 갱신 비용도 별도로 계측한다. [기존 래퍼 API](../../../planning_ws/src/autoware_osqp_interface/include/autoware/osqp_interface/osqp_interface.hpp#L131-L197) · [OSQP 0.6.3 C API](https://osqp.org/docs/release-0.6.3/interfaces/C.html)

**시간과 해의 검증**은 OSQP 갱신·계산 합계에 **8 ms 예산**을 두고, `time_limit`과 반복수 제한을 설정해 시작한다. 표준 해 `OSQP_SOLVED`와 정상 API 반환, 유한한 명령, 조향각·변화율 제약 만족, 현재 tick의 발행 기한을 함께 확인하고 나서 첫 명령을 사용한다. `solved inaccurate`, 시간 초과, infeasible 등은 개별 사유로 기록하며 초기 구현에서는 validity=false로 기존 PI의 정지 경로에 전달한다. OSQP 시간 제한 외에 monotonic wall clock으로 조립·갱신·solve·발행을 분리 계측한다. [OSQP 0.6.3 설정](https://osqp.org/docs/release-0.6.3/interfaces/solver_settings.html) · [OSQP 0.6.3 상태 코드](https://osqp.org/docs/release-0.6.3/interfaces/status_values.html)

**Pacejka의 초기 시퀀스 복구**는 `pacejka/recover_warm_start`로 켠다. 이동시킨 이전 해의 예측이 앞뒤 슬립 제한을 넘었고 현재 상태의 슬립은 유효할 때, 직전 조향을 유지한 시퀀스와 제한된 변화율로 중립에 돌아가는 시퀀스를 순서대로 평가한다. 전체 예측에서 실측 슬립 범위를 지킨 후보를 기준으로 QP를 조립한 뒤, 최종 조향 시퀀스를 같은 비선형 모델로 다시 검증한다. 같은 틱의 시간 예산을 사용하며, `/mpc_lateral_controller/debug/timing`의 끝에 붙인 인덱스 13이 일반 `0`, 직전 각 유지 `1`, 중립 복귀 `2`를 기록한다. [B32 실제 주행](20-dynamic-pilots.md)

현재 비선형 Pacejka 예측은 RK4로 전개하고 매 틱 지역 선형화를 통해 OSQP로 푼다. 전체 비선형 최적화로 확장할 때 비교할 구조로 기존 planning path optimizer의 **acados SQP + HPIPM** 연결 예가 있다. [저장소의 acados 연결 예](../../../planning_ws/src/autoware_path_optimizer/src/acados_mpc/generators/path_tracking_mpc_spatial_with_body_points.py#L132-L139)

첫 설정의 실행시간이 예산을 넘을 경우 [50 Hz 병목 분석과 솔버 전환 기준](08-solver-benchmark-and-licenses.md#20-ms를-맞추기-위한-순서)을 따른다.

## 1. 후륜축 기준 키네마틱 모델

`v_x`는 기존 odometry의 후륜축 기준 전진 속도, `δ`는 등가 전륜 타이어각이다. 저속 no-slip 근사에서 후륜축 운동과 조향 응답은 다음과 같다.

```text
Ẋ_R = v_x cos ψ
Ẏ_R = v_x sin ψ
ψ̇   = (v_x/L) tan δ
δ̇   = (δ_cmd(t − T_d) − δ) / τ
```

실험에서 조향 응답이 현재 수집 시간 분해능 내에서 즉시 반응하면 actuator 상태를 간소화할 수 있다. 지연이 식별되면 같은 정규화·지연 모델을 두 MPC에 적용한다. 실시간 `δ`는 자신의 발행 명령 이력으로 추정하고, PI가 조향을 덮어쓰는 정지·리셋 구간은 별도 상태로 처리한다. `/ctrl_cmd` 및 실제각 GT는 오프라인에서 명령·응답 추정 오차를 확인하는 데 쓴다.

nominal에서 `δ_ref=atan(Lκ)`를 사용하고, 경로 오차 `[e_y, e_ψ, δ]`를 참조 주위에서 선형화한다. 첫 설정은 **제어 20 ms**, **예측 50 ms × 30단계**다. 지연과 고속 구간 선행거리 대비 horizon을 확인한 뒤 예측 간격을 조정한다. 예측 grid의 변화율·지연 이력은 각 실제 구간 길이로 계산한다. warm start의 시간 이동과 20 ms 단위 시뮬레이션을 함께 확인한다.

전진 키네마틱 설정에서 `vehicle/kinematic_forward_curvature_gain`을 지정할 수 있다. 기본값은 1.0이다. 지정한 값 `g`는 `ψ̇=g(v_x/L)tanδ`와 `δ_ref=atan(Lκ/g)`에 함께 적용한다. 기하 축거는 3.0 m이며, 실제 바퀴각을 받았을 때의 저속 요율 스케일을 `g`로 보정한다. 동역학의 축·CG 거리와 조향각·변화율 제약에는 기존 물리 파라미터를 쓴다. 포장 독립 기록에서 보류한 경로별 실효 역곡률 축거는 3.881–3.917 m로 적합됐다. 속도를 낮춰 새로 수집한 PP 기록의 정상 선회 130점에서 동결한 0.77 보정으로 요율 예측 RMS가 5.108→0.559°/s였다. [실제 주행 검증](20-dynamic-pilots.md#632-m-독립-도로-목표-35-kmh)

이 모델로 직선·저속 원주행·정지를 먼저 검증한다. 중고속 sweep에서 일정한 understeer와 yaw 위상 지연, `v_y` 증가에 따른 예측오차가 확인되면 조향 actuator 모델과 참조 형상을 먼저 검증하고, 남은 오차를 다이나믹 모델과 비교한다.

## 2. CG 기준 선형 타이어 다이나믹 바이시클

차체 좌표는 전방 `x`, 좌측 `y`, 반시계 yaw `r>0`으로 맞춘다. `v_y`는 CG에서의 횡속도이고, `C_f,C_r`는 앞·뒤 **축별 합산** 강성이다. 작은 slip/steer와 `v_x>0` 범위에서 아래 예측식을 사용한다.

```text
α_f ≈ δ − (v_y + l_f r) / v_x
α_r ≈   − (v_y − l_r r) / v_x
F_yf ≈ C_f α_f              F_yr ≈ C_r α_r
v̇_y  ≈ (F_yf + F_yr) / m − v_x r
ṙ    ≈ (l_f F_yf − l_r F_yr) / I_z
```

두 모델은 후륜축 경로 오차로 채점한다. CG 모델을 사용할 때 `p_CG = p_R + l_r[cosψ, sinψ]`, `v_y(CG) = v_y(R) + l_r r`를 적용한다. 후륜축 상태로 오차를 전개하면 `ė_y = v_x sin e_ψ + v_y(R) cos e_ψ`, `ė_ψ = r − κ(s) ṡ`, `ṡ = [v_x cos e_ψ − v_y(R) sin e_ψ] / (1 − κ e_y)`이다. 두 모델의 yaw rate 비교에도 같은 body frame과 시간축을 사용한다. 선형 타이어는 식별한 속도·횡가속도·슬립 범위에서 사용하고, 급조향과 큰 하중이동을 별도 조건으로 기록한다. [Snider 차량 모델 및 경로 추종 비교](https://publications.ri.cmu.edu/automatic-steering-methods-for-autonomous-automobile-path-tracking)

## 다이나믹 모델을 쓸 수 있는 조건

| 조건 | 확인 방법 | 판단 |
| --- | --- | --- |
| `v_y,r,δ` 초기 상태 | Smooth odometry의 pose 및 `twist.angular.z`, 조향 명령 이력을 기본으로 쓴다. `v_y`는 odometry가 실제로 관측하는지 확인하고, 필요하면 같은 입력만 사용하는 causal observer로 추정한다. 추정 오차와 지연을 Ego GT에 대조한다. | 현재 입출력을 유지한 후보는 observer 성능이 충분해야 한다. GT 횡속도·조향 피드백이나 원시 IMU를 추가 구독한 시험은 추가 입력에 따른 성능 차이를 알아보는 별도 실험으로 관리한다. |
| 저속과 정지, 후진 | `1/v_x`가 들어가는 모델의 최저 검증 속도를 결정한다. 정지/저속은 키네마틱을 쓰고, 후진 시 초기 후보는 현재 PP의 방향·정지 동작을 이어받도록 별도 시험한다. | 고속에서만 해당 모델이 이기면 속도/상태 품질 기반 전환을 검토한다. 상·하한 hysteresis, 진입 시 actuator 상태, 조향각/변화율 연속성을 확인한다. |
| 식별 품질과 이득 | 미사용 run에 동일 상태와 적용 조향을 주고 0.2, 0.5, 1.0 s rollout의 후륜축 위치·heading·yaw rate를 비교한다. 양쪽 모델에 같은 실측 `v_x` 궤적을 주는 모델 비교와 causal 속도 예측 비교를 구분한다. | 다이나믹이 예측과 matched closed-loop에서 모두 개선하고 지연·정지·경계 성능을 만족할 때 승격한다. 실패 구간이 경로 불연속이나 명령 지연으로 설명되면 그 원인부터 수정한다. |

## 제어와 기록의 시간 예산

- release는 20 ms 간격으로 설계한다. 최소 기록 항목은 state stamp와 receive time, tick release/start/end, QP status·iterations·solve time, steering publish, PI compose, UDP send, Ego feedback 시각이다. 동기화되지 않은 서로 다른 시계는 시간차 산출 전에 정렬한다.
- 초기 compute 설계 예산은 상태·참조·QP 조립 4 ms, OSQP 데이터 갱신·계산 8 ms, 출력·진단 3 ms로 합계 15 ms다. 정상 stack 부하에서 tick release→steering publish p99 **15 ms 이하**, **20 ms deadline 초과 0건**을 검증한다. 종료 시각을 넘긴 해는 채택하지 않고, 늦은 해가 다음 tick 명령을 덮어쓰지 않도록 cycle ID를 확인한다.
- 횡제어기와 PI는 독립적인 50 Hz 타이머로 실행된다. lateral publish→PI compose→UDP→실제각의 지연·변동을 별도로 측정하고 예측 지연에 반영한다. ROS 시간과 별도로 monotonic wall clock에서 실행시간과 release jitter를 기록한다.
