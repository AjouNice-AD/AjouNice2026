# MORAI 50 Hz 횡방향 MPC

대상 차량은 **`2023_Hyundai_Ioniq5`**다. MORAI Linux **`v.S4.251001.MolitComp03_Linux`**에서 PP와 입출력 및 종방향 PI를 공유하는 두 50 Hz 횡 MPC를 구현했다. 선형 다이나믹 바이시클은 `dynamic`, Pacejka 비선형 다이나믹 바이시클은 `dynamic_pacejka`로 선택한다. [제어기 패키지](../../../base_ws/src/control/mpc_lateral_controller/README.md)

## 현재 검증 범위

- K-City 41 km/h 좌·우 차로 변경에서 PP와 두 MPC를 각각 세 번 실행했다. 별도 우측 경로에서 대응 주행의 PP 대비 횡오차 RMS 중앙 개선률은 선형 **38.5%**, Pacejka **44.7%**였다. [폐루프 기록과 한계](20-dynamic-pilots.md)
- 실제 약 55 km/h인 포장 S자 `200311+`에서 PP와 선형의 횡오차 RMS는 **10.99·6.54 cm**, native 요율을 사용한 Pacejka 세 반복은 **4.05–4.18 cm**였다. B32의 Pacejka 세 반복은 **12.03–14.63 cm**, D58은 **8.35–8.74 cm**였다. 세 경로의 Pacejka 반복은 모두 무충돌·무이탈 완주했고 제어 무효 및 20 ms 초과가 없었다. [55 km/h와 급코너 결과](20-dynamic-pilots.md)
- 기존 대회 `004`·`005`를 순정 플래닝·Smooth·PI와 선형 MPC 가중치 1.5→6으로 무충돌 완주했다. `004`의 40–65 km/h 공통 위치에서 횡오차 RMS는 **18.17→10.95 cm**였고, `005`의 같은 속도대에서 실제 조향 변화율 p95는 **6.59→4.95°/s**였다. 두 코스의 저속 코너도 독립 판정한다. [대회 원본 비교](16-competition-full-stack.md) · [`005` 폐루프](20-dynamic-pilots.md#선형-mpc-대회-풀스택-005)
- 직선 포장 고속도로에서 80·110·140 km/h를 각 5회 추가 계측했고 실제 최고는 **142.96 km/h**였다. MATLAB의 새 110·140 km/h 예측은 보류 파형에서 개선됐다. Pacejka의 현재 폐루프 지원 범위는 6–16.67 m/s 및 앞뒤 축별 실측 슬립이다. [계측 원본](18-pp-identification-results.md) · [MATLAB 검증과 적용 범위](19-pacejka-identification.md)
- K-City 운영 도로 **1,201개 방향** 중 고정 경로 폐루프 데이터가 조건을 충족한 방향은 **73개**다. PP와 두 MPC가 같은 위치를 통과한 방향은 **33개**다. 별도 `kr98351`의 632 m와 16개 방향에서 0.77 저속 요율 보정을 적용한 두 MPC가 무이탈 완주했다. 기존 실행의 외곽 초과가 집중된 약 15 km/h 코너에서 새 Pacejka·선형 첫 통과의 최소 앞차체 여유는 **5.13·4.74 cm**였다. [긴 주행 비교](20-dynamic-pilots.md#632-m-독립-도로-목표-35-kmh) · [구간 분모와 완료 기준](04-driving-and-evaluation.md)
- 별도 `kr98553`의 503 m 포장 도로와 10개 방향에서 PP·선형·Pacejka가 모두 무이탈 완주했다. 공통 1,006점의 횡오차 RMS는 **1.63·1.42·1.10 cm**였다. 세 모델이 모두 54.5 km/h 이상이었던 공통점은 197개였다. [503 m 비교](20-dynamic-pilots.md#503-m-독립-도로-목표-55-kmh)
- 별도 310 m 포장 도로의 7개 방향에서 목표 20·55 km/h를 비교했다. 목표 55 km/h에서 PP·선형·Pacejka 횡오차 RMS는 **3.91·1.45·1.39 cm**, 차체 경계 초과 표본은 **34·0·0개**였다. 세 제어기의 실측 속도가 모두 55 km/h 이상인 공통점은 5개였다. [310 m 비교](20-dynamic-pilots.md#310-m-독립-도로-목표-55-kmh)
- 톨게이트·터널·회전교차로를 지나는 464 m에서 목표 20·35 km/h의 세 제어기 주행이 모두 무이탈이었다. 목표 35 km/h에서 PP·선형·Pacejka 횡오차 RMS는 **2.36·2.09·1.98 cm**였다. 목표 20 km/h에서는 두 후보의 횡오차가 PP보다 약 0.63 cm 컸고 조향 변화율과 횡 jerk는 더 낮았다. [464 m 비교](20-dynamic-pilots.md#톨게이트터널회전교차로-구간-464-m)
- C36 급회전에서 목표 34 km/h의 선형은 세 번, 목표 32 km/h의 Pacejka는 네 번 성능 기준을 통과했다. 목표 36 km/h에서는 선형의 조향 변화율이 PP 대비 상한을 넘었고 Pacejka의 헤딩 p95 **3.46°·3.38°**가 3° 기준을 넘었다. `kr076`에서는 조향 복원 제약으로 변화율 기준을 통과한 격리 후보에서 횡오차가 증가했다. [급회전과 복원 결과](20-dynamic-pilots.md#c36-36-kmh-급회전)

## 개발 및 검증 순서

1. **현재 PP의 입출력을 고정한다.** `/planning/trajectory`와 Smooth odometry를 사용해 타이어 조향각과 유효 신호를 내보낸다. 종방향 PI와 MORAI UDP 송신기는 공통으로 사용한다.
2. **기존 PP 기록과 전용 입력으로 MORAI 차량 반응을 식별한다.** K-City와 대회 코스의 정상 주행은 PP와 기존 종방향 PI로 수집한다. PP 주행에서 부족한 조향 과도응답, 가감속과 큰 슬립 조건은 확인한 포장 시험로에서 계획 입력으로 채운다. 명령과 실제 바퀴각·페달·차체 응답을 동기화한다. [수집과 데이터 분할](06-data-pipeline.md)
3. **분리한 기록으로 모델을 비교한다.** 먼저 키네마틱 예측의 오차를 측정하고, 다이나믹 바이시클은 바퀴별 횡력·슬립, 축하중과 yaw 응답으로 식별한다. 폐루프의 저속·정지, 조향 품질과 50 Hz 입출력은 고정 경로에서 검증한다. 현재 Smooth odometry의 횡속도는 상태 추정 품질도 확인한다.
4. **폐루프에서 채택을 결정한다.** 동일 경로·목표속도·초기조건에서 PP와 선형·Pacejka MPC를 비교한다. 추종 개선, 조향 변화율, 20 ms 주기와 모델 범위 준수를 주행에서 판정한다.
5. **두 횡방향 제어기의 결과를 기록한다.** 횡 추종 및 조향 한계, 실측 모델 범위, 기존 종방향 PI와의 동작, 전환 조건을 각 모델별로 남긴다.

## 문서

| 문서 | 확인할 내용 |
| --- | --- |
| [현재 입출력과 GT 채널](01-interface-and-signals.md) | 실제 PP 연결, ROS/UDP 신호의 단위·시각, 실시간 샘플과 기존 bag에서 확인한 것 |
| [제원 취득과 차량 모델 식별](02-vehicle-identification.md) | 채널별 취득 순서, 화면 녹화, 하중에서 CG 계산, 조향·타이어·관성 식별 실험 |
| [키네마틱·다이나믹 MPC 설계](03-controller-design.md) | OSQP 0.6.3, 30단계 조향 QP, 후륜축/CG 변환, 저속 처리, 50 Hz 시간 예산 |
| [주행·튜닝·성능 판정](04-driving-and-evaluation.md) | PP 대비 공정 비교, 실험 표본, 합격선과 튜닝 종료 조건 |
| [에이전트와 반복 실행](05-agent-loop.md) | 에이전트별 책임, 시뮬레이터 소유권, 반복 실행·중단·재개 |
| [데이터 수집과 처리](06-data-pipeline.md) | 실제 토픽과 필드, ROS·화면 수집, 시간·좌표 정렬, 품질 판정과 실험 데이터 분할 |
| [PP 기준 주행과 개선 목표 구간](07-pp-baseline-corners.md) | 12월 9일 5회 기록과 과거 고정 경로의 최대 횡·헤딩 오차, 코너 바깥 편차, 선정한 평가 구간 |
| [솔버 비교와 학생 라이선스](08-solver-benchmark-and-licenses.md) | Formula Student 사용 사례, 50 Hz 병목·horizon 조정, ProxQP·HPIPM 전환 기준 |
| [구현 빌드와 기록 재생](09-offline-benchmark.md) | 독립 설치, shadow 검증, 예측 단계별 시간을 재현하는 방법 |
| [MORAI 고정 경로 시험](10-closed-loop-runbook.md) | 같은 출발 자세·경로·목표속도로 PP/MPC를 실행하고 GT와 차체 외곽을 채점하는 방법 |
| [조향 응답과 동역학 초기 식별](11-calibration-evidence.md) | 정차 네 바퀴 하중, 조향 지연, 유효 동역학 계수 및 분리 기록 예측 결과 |
| [K-City 실제 MORAI 주행](12-morai-results.md) | B의 초기 실패를 복구한 조건, PP와 MPC의 실측 폐루프 및 후보 선정 근거 |
| [MORAI 바퀴 텔레메트리 확보](13-morai-telemetry-export.md) | 실제 UDP·gRPC 필드, 공식 동역학 CSV, 화면 프레임 추출 |
| [140 km/h 계측과 비선형 LUT 평가 계획](14-high-speed-lut-evaluation-plan.md) | MORAI 후보 맵, 종횡 통합용 원본, 선형·비선형 모델과 추종 비교 |
| [실제 계측과 비선형 후보 검증 상태](15-acquisition-and-lut-progress.md) | KIAPI와 140 km/h 실측, 요청 기동 원장, K-City 준비 경로와 LUT 한계 |
| [기존 대회 풀스택 시나리오](16-competition-full-stack.md) | 대회 원본 bag과 시나리오, 횡제어기 교체, 실주행 데이터와 판정 |
| [대회 주행 조향 진동 분석](17-competition-steering-oscillation.md) | 40 km/h 이상 실측 조향, 적용 설정, 같은 입력으로 한 오프라인 비교 |
| [PP 기준 차량 식별과 반복 계측](18-pp-identification-results.md) | 새 대회 PP 기록, 독립 PP 주행의 모델 검증, 포장면 기동 반복 |
| [Pacejka 식별과 검증](19-pacejka-identification.md) | MATLAB, 앞뒤 축별 Magic Formula, 보류 주행 비교, ROS 실행 조건 |
| [다이나믹 MPC 폐루프 파일럿](20-dynamic-pilots.md) | 선형 B32·D58 튜닝, Pacejka 41 km/h 폐루프, 반복 평가 항목 |
| [004 첫 코너와 고속 Pacejka 검증](21-004-pacejka-validation.md) | 같은 속도 거리 비교, 40 ms 제어 검증, C36 재시험, 고속 모델의 적용 범위 |
| [횡가속 추종 한계 시험](22-lateral-acceleration-limit.md) | 원래 004 설정, 지속 횡가속과 순간 피크, C36과 포장 원선회의 한계 확인 |

## 첫 평가에 사용할 구간과 데이터

1. **최우선은 첫 좌회전과 코스 중반 좌회전**이다. 오늘 PP에서 코너 진입 헤딩 오차가 먼저 커졌고, 약 1.3–2.2초 뒤 바깥쪽 최대 횡오차가 나왔다. 약 27–42 km/h 조건이다. 약 35–36 km/h 우회전과 약 58–59 km/h 우회전을 방향·속도 비교군으로 둔다. [구간 정의와 좌표](07-pp-baseline-corners.md)
2. **기존 bag에서 PP 기준선을 만들고, 전용 식별 주행으로 부족한 값을 채운다.** MORAI에서 바퀴별 동역학 CSV와 차량 GT를 동시 기록했다. 정차 수직하중은 화면의 네 바퀴 `Load`를 사용했다. 21개 위치에서 세 번씩 얻은 하중으로 질량 1,906.4 kg과 CG에서 앞·뒤 차축까지 1.698·1.302 m를 추정했다. 경사와 접지 위치의 3차원 검증을 추가 평가한다. [데이터 파이프라인](06-data-pipeline.md) · [21개 지점의 반복 하중과 CG](15-acquisition-and-lut-progress.md)

100 km/h 이상에서 과거에 크게 벗어난 위치를 평가 주행은 약 56–62 km/h로 통과했다. 140 km/h까지의 식별 주행은 전용 직선·완만한 곡선에서 진행하고, 운영 평가에서는 K-City의 경로별 속도 범위를 검증한다. [고속 계측 계획](14-high-speed-lut-evaluation-plan.md) · [주행 평가와 합격선](04-driving-and-evaluation.md)
