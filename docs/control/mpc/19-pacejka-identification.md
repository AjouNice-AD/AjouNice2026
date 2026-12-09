# MATLAB Pacejka 모델과 50 Hz 횡 MPC

| 모델 | ROS `model` | 예측에서 쓰는 횡력 |
| --- | --- | --- |
| 선형 다이나믹 바이시클 | `dynamic` | 앞뒤 축별 유효 코너링 강성과 슬립각의 곱 |
| Pacejka 다이나믹 바이시클 | `dynamic_pacejka` | 앞뒤 축별 4계수 Magic Formula |

두 모드는 동일한 ROS 궤적과 odometry에서 타이어 조향각을 계산한다. 제어 주기는 20 ms이고 종방향은 기존 PI가 맡는다. Pacejka는 측정한 슬립 범위에서 `Fy = D sin(C atan(Bα − E(Bα − atan(Bα))))`를 계산한다. 여기서 `α`는 rad, `Fy`와 `D`는 N이고 원점 기울기는 `BCD`다. RK4로 조향 지연·차체 횡속도·yaw를 적분하고 해석적 기울기로 OSQP에 넣을 국소 선형 예측을 만든다. 해를 다시 비선형 모델에 넣어 측정 범위를 벗어나는지 확인한다. `dynamic_pacejka`에는 별도의 속도·슬립 보정 YAML이 필요하다. [Magic Formula 원 논문](https://doi.org/10.1080/00423119208969994)

## 실제 계측과 적합

PP와 기존 PI 주행에서 받은 네 바퀴 슬립·횡력, Ego 실제 바퀴각 및 GT 운동, 독립 yaw 입력을 정렬한다. 같은 축의 두 타이어 힘을 축 단위로 합치고 조향 부호·차체 좌표를 맞춘다. 주행 단위로 학습과 보류를 나누며, 학습에서 여러 주행이 채운 연속 슬립 구간만 적합에 쓴다. 주행별로 슬립 구간에 가중치를 배분해 거의 직진인 표본이 적합을 지배하는 현상을 줄인다.

이 PC의 **MATLAB R2026a**에서 **Optimization Toolbox의 `lsqnonlin`**을 `matlab -batch`로 실행했다. Vehicle Dynamics Blockset과 Simulink는 설치돼 있다. System Identification Toolbox와 Extended Tire Features의 클래스는 현재 MATLAB 경로에서 확인되지 않았다. 학습 주행 11개에서 축별 유효 계수를 적합했고, 별도 보류 주행에서 실제 힘과 예측을 계산했다. [MathWorks `lsqnonlin`](https://www.mathworks.com/help/optim/ug/lsqnonlin.html) · [Vehicle Dynamics Blockset `tireModel.fit`](https://www.mathworks.com/help/vdynblks/ug/tiremodel.fit.html)

| 축 | 측정한 부호별 슬립 구간 | 힘 RMS 오차, 소각도 선형 → Pacejka | Pacejka의 제약 경계 |
| --- | --- | ---: | --- |
| 전륜 | −4.00° ~ +3.75° | 1,545 → 1,493 N | E가 하한 |
| 후륜 | −0.75° ~ +0.50° | 717 → 698 N | C와 E가 하한 |

현재 후보는 평가용 속도 범위를 6.00–16.67 m/s로 제한했다. 후륜은 관측한 슬립 안에서 최대 횡력을 확인하지 못했다. 힘 곡선의 보류 오차는 줄었으나, 새 대회 PP `005`의 1.5 s 예측에서 횡위치 오차는 커졌다. 축 힘의 비교에는 같은 표본을 사용하고, 차체 예측에서는 두 모델이 공통으로 평가 가능한 창에 한해 비교했다.

| 보류 주행 | 예측 구간 | 양쪽 모델 공통 / 속도 적격 창 | 횡위치 RMS, 유효 선형 → Pacejka |
| --- | ---: | ---: | ---: |
| 새 대회 PP `005` | 0.5 s | 293 / 538 | 1.00 → 1.27 cm |
| 새 대회 PP `005` | 1.0 s | 178 / 419 | 3.87 → 3.84 cm |
| 새 대회 PP `005` | 1.5 s | 111 / 346 | 8.17 → 9.21 cm |
| 보류 B32 | 0.5 s | 14 / 32 | 1.11 → 0.79 cm |
| 보류 B32 | 1.5 s | 0 / 7 | — |
| 보류 과거 PP `100` | 1.5 s | 107 / 385 | 8.56 → 10.41 cm |

## ROS 기록 재생

릴리스 빌드에서 코어 테스트 12개를 통과했다. K-City 41 km/h PP 차로 변경 세 건을 별도 ROS master에서 재생했다. 측정 3,040틱에서 20 ms 초과는 0건이었다. 유효 출력을 낸 틱의 release→publish p99는 반복별 0.768/0.718/0.709 ms였고, 가장 긴 관측은 0.852 ms였다. 재생은 조향 명령이 시뮬레이터로 연결되지 않은 shadow 실행이다. 비선형 모드에서 최적화 해의 슬립 범위 초과가 88회, 기존 조향 계획의 범위 초과가 15회, 횡속도 상태 누락이 5회 집계됐다. 추가 진단에서 최적화 해의 범위 초과는 주로 0.45–0.55초 예측 지점에서 후륜의 +0.50° 한계를 넘은 경우였다.

새 대회 PP `005`의 197–242초 재생은 96.1 km/h에 도달했다. 현재 Pacejka 속도 범위를 넘은 실패가 942회였고, 제어 주기 초과는 0건이었다. 결과는 `artifacts/evaluation/mpc_pacejka_native_replay_20261210/`에 있다.

후속 구현은 기존 조향 계획이 조향각·변화율·Pacejka 슬립 범위를 만족할 때 최적화 해까지의 갱신 폭을 줄인다. 같은 41 km/h 기록에서 최적화 해의 범위 초과를 88→0회, 기존 조향 계획의 범위 초과를 15→6회로 줄였다. 유효 조향이 나온 2,789틱 중 84틱에서 갱신 폭을 줄였고, 유효 출력의 합산 p99는 1.101 ms였다. 대회 구간에서는 최적화 해의 범위 초과 174→0회, 속도 범위 초과 942회로 집계됐다. 양쪽 재생에서 20 ms 초과 0회였고 C++ 코어 테스트는 14개를 통과했다. `qp_step_fraction`에는 적용한 갱신 비율을 기록한다.

## 새 포장면 계측과 차체 운동 적합

KIAPI 포장 시험로에서 41 km/h 조향 좌우 및 제동 조향 좌우 4회, 45 km/h 유지 조향 좌우 2회를 마쳤다. 피크 횡가속도는 각각 약 0.56 g, 0.50 g, 0.66 g였다. 제동 조향의 종감속 피크는 약 0.42 g였다. native UDP와 지상 영상에서 무충돌·정지·Park를 확인했다. 원본은 `artifacts/evaluation/mpc_pp_controlled_inputs_20261210/`에 있고, 제동 주행은 순수 횡력 적합에서 분리했다.

새 비제동 계측을 합쳐 충분히 반복된 연속 슬립을 전륜 −5.25°~+5.75°, 후륜 −0.75°~+0.75°까지 확보했다. 횡력으로 재구성한 차체 횡가속도의 상관은 0.997이었고, 같은 힘으로 계산한 yaw 가속도의 상관은 0.216이었다. MATLAB에서 계수 적합에 학습 구간의 차체 운동을 함께 사용했다. 결과 후륜의 원점 기울기가 약 556 kN/rad로 올라갔다. 이 값은 현재 모델의 yaw 응답에 맞춘 유효 강성이며, 후륜 타이어 최대 횡력이나 CG 재측정값으로 해석할 수 없다.

보류한 PP `005`의 1초 예측에서 평가 가능 창은 178/419→398/419개로 늘었다. 두 Pacejka 설정이 공통으로 평가 가능한 1.5초 구간에서 횡위치 RMS는 9.21→7.89 cm, 헤딩 RMS는 0.697→0.465°였다. K-City 41 km/h 차로 변경의 1초 예측에서는 유효 선형 모델이 더 작은 횡오차를 보였다. 추가 학습·보류 분할, 그래프와 적합 진단은 `artifacts/evaluation/mpc_pacejka_20261210/new_paved_coverage/`에 있다. [폐루프 파일럿](20-dynamic-pilots.md)

## 큰 슬립과 고속 예측의 독립 검증

B32의 31–32 km/h 보류 PP 주행에서 실제 앞축 슬립은 최고 +10.63°였고, 검토한 237개 표본 중 90개가 현재 앞축 상한 +5.75°를 넘었다. 뒤축은 −0.354°~+0.537°였다. 이 코너를 대상으로는 약 32 km/h에서 독립적으로 재현한 큰 앞축 슬립 표본이 우선이다. 실제 타이어 조향은 22.6°에 도달해 기존 학습용 20° 필터가 적합에 필요한 구간 일부를 잘라냈다.

포장 고속 계측은 80·110·140 km/h에서 각 3회다. 속도별 첫 두 유효 run은 학습에, 세 번째는 보류에 두었다. 140 km/h에서 통신 단절이 있었던 원래 세 번째 기록은 진단으로 보존하고 새 주행을 보류에 사용했다. 아래 1.34초 예측은 실제 조향을 공통 입력한 오프라인 시험이다. 제한을 밖에서도 평가하기 위해 속도 경계만 오프라인에서 해제했다.

| 속도 | 횡위치 RMS, 선형 → 현재 Pacejka | 헤딩 RMS, 선형 → 현재 Pacejka | 유효 횡력 지연, 전축 / 후축 |
| --- | ---: | ---: | ---: |
| 80 km/h | 10.41 → 11.23 cm | 0.806 → 0.802° | 103 / 115 ms |
| 110 km/h | 42.38 → 42.35 cm | 1.170 → 1.113° | 111 / 97 ms |
| 140 km/h | 51.37 → 50.92 cm | 1.188 → 1.130° | 111 / 94 ms |

후륜 힘은 같은 슬립에서도 증가 구간과 감소 구간에 따라 달랐다. 각 속도의 학습 run만 사용해 Pacejka 힘에 1차 지연을 넣자 보류 후륜 힘 RMS가 각각 1,195→212 N, 1,307→208 N, 1,203→206 N으로 줄었다. 그 힘을 현 관성으로 차체에 반영한 예측에서는 약 0.41초부터 관측 슬립 범위를 벗어났고, 헤딩 RMS가 약 3.50°·5.73°·3.75°로 커졌다. 힘 모델의 지연은 추가 식별에 쓰고, 현재 제어기의 속도 범위는 유지한다. 110·140 km/h 직진 구간에서 native 방위와 XY 진행 방향의 차이는 최대 약 0.0013°였고 두 고속 비교 모두 K-City 방위 보정 없이 채점했다. 분할, 비교, 좌표 검산 원본은 `artifacts/evaluation/mpc_pacejka_20261210/new_high_speed_support/`에 있다.

고속 9회에서 네 바퀴 횡력 합과 실제 횡가속도의 상관은 0.998–0.999였다. 현재 CG에서 두 차축 힘을 요 모멘트로 환산하면 0.2초 단위 실제 yaw 변화와 부호가 맞는 비율은 66–71%였다. Ego·Competition yaw rate를 같은 시각에 비교한 오차는 0.014–0.020°/s였다. 140 km/h 두 반복의 화면 16프레임에서 네 바퀴 횡력 정수와 슬립 표시가 UDP 값의 반올림과 모두 일치했다. 해당 프레임의 종방향 힘과 조향을 함께 반영해도 요 모멘트 잔차는 약 4.15–4.27 kN·m RMS였다. 측정한 축 힘에서 차체 요 응답까지의 관계를 다른 주파수의 보류 주행으로 재검증한다. 현 값은 `new_high_speed_support/YAW_MOMENT_AUDIT.md`와 `new_high_speed_support/wheel_ui_waveform/WHEEL_UI_TIMING.md`에 있다.

## 재현과 적용

1. `fit_pacejka.py --source-fit … --output-dir … --prepare-only`로 해시가 확인된 주행에서 `samples.csv`와 분할을 내보낸다. `--holdout-run ID EGO_CSV YAW_CSV`로 새 보류 주행을 추가한다.
2. MATLAB에서 `fit_pacejka_matlab(samplesCsv, outputDir, [minSpeed maxSpeed])`를 실행한다. 속도 범위 단위는 m/s다. 그래프와 계수 JSON, 설정 YAML을 생성한다.
3. `fit_pacejka.py`에 같은 원본·분할과 `--external-parameters-yaml` 및 `--linear-parameters CF CR IZ`를 넘겨 차체 예측을 비교한다. 선형 모델의 유효 동역학 계수와 소각도 힘 기울기는 서로 다른 적합 결과다.
4. 식별한 차량·조향·MPC 값이 있는 `ioniq5_effective_test.yaml`의 복사본에 생성 YAML의 `pacejka` 절을 추가한다. 독립 ROS 재생에는 `replay_benchmark.py --model dynamic_pacejka --mpc-config …`로 전체 설정을 넘긴다. 측정 범위를 넘기는 속도와 슬립, 상태 누락은 진단 토픽에 실패 사유를 남긴다.
5. 실제 주행은 [공통 합격선](04-driving-and-evaluation.md)에 따라 PP 및 선형 MPC와 반복 비교한다. 큰 후륜 슬립이 반복 관측된 포장면, 중고속 좌우, 선회 중 가감속과 휠 하중을 추가 계측해 유효 범위를 넓힌다.

차체 운동 적합은 `export_pacejka_motion.py`에 해시를 기록한 `--source-fit`, 확장한 `--support-yaml`, 독립 횡력 `--prior-yaml`, 식별한 `--mass-kg` 및 `--iz-kgm2`를 넣어 학습 창 `.mat`을 만들고, MATLAB headless에서 `fit_pacejka_motion(matPath, outputDir, 0.3)`를 실행한다. 현재 데이터에는 0.5초 창 964개와 1.0초 창 898개를 사용했다. 동일한 원본과 설정에서 생성한 YAML이 바이트 단위로 일치했다.

실험 원본과 그림은 이 PC의 `artifacts/evaluation/mpc_pacejka_matlab_20261210/weighted/` 및 `artifacts/evaluation/mpc_pacejka_20261210/matlab_weighted_holdout/`에 있다. 축별 그래프는 `heldout_axle_force.png`, 차체 예측 그래프는 `heldout_vehicle_rollout.png`, 정확한 값과 보류 집합은 `pacejka_fit.json`에서 확인할 수 있다.
