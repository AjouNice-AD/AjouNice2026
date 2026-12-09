# IONIQ 5 조향 응답과 동역학 초기 식별

2026-12-09 K-City 완료 PP 기록 `wave_clean_01/03`을 식별, `05`를 기존 기록의 분리 검증에 사용했다. 앞·뒤 축 모델은 실제 조향을 준 오프라인 예측이며, 신규 주행을 통한 자극 시험과 별개다. 원본 bag은 기존 플래닝 worktree에 있다. 새 worktree에는 `artifacts/evaluation/mpc_vehicle_identification/` 아래 주행별 입력 추출, 식별 스크립트와 결과 JSON을 저장했다. 시험 설정은 launch의 `mpc_config`에서 명시적으로 선택한다. [시험용 YAML](../../../base_ws/src/control/mpc_lateral_controller/config/ioniq5_effective_test.yaml)

## 차체와 입력 응답

| 항목 | 결과와 적용 조건 |
| --- | --- |
| 화면의 정차 하중 | 기존 MORAI 창을 읽기 전용 캡처했다. IONIQ 5, Park, 0 km/h, 화면상 FL/FR/RL/RR **4,051 / 4,058 / 5,269 / 5,320 N**. 한 장의 정차 스냅샷이다. |
| 질량과 축 거리 후보 | 평지 정적 하중과 L=3.000 m로 환산하면 `m=1906.67 kg`, `l_f=1.69895 m`, `l_r=1.30105 m`이다. 차체 경사 확인과 여러 위치 반복 하중으로 확정한다. |
| 상태 기준점 | 헤딩 미분과 IMU yaw rate 상관은 세 기록에서 약 **0.998**이다. `v_y`를 Ego position 미분으로 계산한 후 UDP 속도와 빼면 yaw rate에 대한 회귀 기울기가 **−1.300~−1.301 m**였다. 이 기록에서는 원시 Ego 속도가 **CG**, position은 후륜축 기준이라는 해석과 일치한다. 동역학 식별에는 raw Ego 횡속도를 CG 값으로 썼다. |
| 명령→Ego 실제 전륜각 | 01/03 적합에서 gain **0.9994**, 바이어스 약 **−0.0016°**, 지연 **35.7 ms**, 1차 시정수 **21.9 ms**. 05에서 명령을 그대로 비교한 실제각 오차 RMS **0.661°**가 적합 모델로 **0.196°**였다. bag 수신 시간과 송신·응답 지연을 함께 반영한 유효 응답이다. 실제 물리 시정수와 통신 지연의 정밀 분리는 별도 조향 자극 시험이 필요하다. |

## 다이나믹 모델은 유효 계수로 검증 중

실제 측정된 조향과 종속도, raw CG 횡속도와 IMU yaw rate를 사용했다. 0.5초 다중 스텝 응답을 적합한 양의 유효 계수는 `C_f=139,205 N/rad`, `C_r=834,943 N/rad`, `I_z=9,539 kg·m²`였다. 05 같은 기록에서 두 모델에 **미래의 기록된 실제 조향과 속도**를 공통 입력했을 때 다음 오차가 나왔다.

| 검증 horizon | 다이나믹 후륜축 횡오차 RMS / heading RMS | no-slip 키네마틱 후륜축 횡오차 RMS / heading RMS |
| --- | --- | --- |
| 0.5 s | 0.014 m / 0.37° | 0.121 m / 1.48° |
| 1.0 s | 0.065 m / 0.60° | 0.450 m / 2.92° |

타이어 횡력 기반으로 구한 축 강성은 유효 계수와 차이가 컸고, 조향 시각을 ±20 ms 이동하면 `I_z`는 약 **7,178–11,918 kg·m²**로 변했다. 따라서 이 값은 해당 기록의 움직임을 설명하는 후보 모델에 사용한다. 다이나믹 기본 진입 속도 후보는 6 m/s이며, 실제 제어 입력 조건에서 오차와 안정성의 개선을 확인할 때까지 키네마틱으로 첫 MORAI 시험을 준비한다.

별도 합성 코너의 공통 차량 모델에서는 lag를 넣은 K24/K30/K40 및 20변수 blocking의 추종 차이가 작았다. 긴 horizon의 유효성, 동역학 모드의 개선 및 최종 조향 가중치는 같은 시작·속도·참조로 얻는 MORAI 폐루프로 결정한다.

## 식별 재현

ROS Noetic의 `rosbag`과 같은 Python 환경의 NumPy·SciPy를 사용한다. 아래의 세 변수에 종료된 `wave_clean_01/03/05`의 bag 경로를 각각 지정한다. 기본 하중은 위 표의 앞축 합계 8,109 N과 뒤축 합계 10,589 N이다. 새로운 정차 계측값을 쓰려면 `--front-axle-load-n`과 `--rear-axle-load-n`을 함께 넘긴다.

```bash
source /opt/ros/noetic/setup.bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 python3 \
  base_ws/src/control/mpc_lateral_controller/scripts/identify_vehicle.py \
  --train-bag "$SEALED_PP_01" --train-bag "$SEALED_PP_03" \
  --holdout-bag "$SEALED_PP_05" \
  --output-dir "artifacts/evaluation/mpc_fit_repro_$(date +%Y%m%d_%H%M%S)"
```

`inputs.json`은 bag, 토픽별 유효 메시지 수와 주행 분할을 남긴다. `fit.json`에서 조향 응답과 위치 기준의 검증값을, `dynamic_fit.json`에서 분리 주행의 예측 오차와 시각 민감도를 확인한다. 원본은 읽기 전용으로 열며 재현 산출물에는 보간 전 토픽 CSV도 포함된다.
