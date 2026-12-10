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

**실측 종횡가속 수집 설계 → 계측과 데이터 동결 → MATLAB 차량 모델링 → MPC 없는 차량 검증 → 폐루프 튜닝 → 한계 기동 평가** 순서로 진행한다. 포장 지도, 수집·비교 격자 SVG, 단계별 통과 기준과 현재 위치는 [Pacejka 횡 MPC 제작 계획](25-pacejka-lateral-mpc-phase-plan.md)에 있다.

1. **직선 가감속, 좌우 정상 선회, 조향 고정 가감속, 조향 과도응답을 설계한다.** 실측 종횡가속과 타이어 상태의 목표 범위를 정하고, 포장·곡률·제동 여유에 맞춰 시험을 등록한다. [페이즈 1 시험 설계](25-pacejka-lateral-mpc-phase-plan.md#페이즈-1-운용-범위와-시험-원장을-먼저-확정)
2. **하나의 계측 캠페인에서 필요한 데이터를 동결한다.** 명령과 실제 바퀴각·페달·차체 응답을 정합하고, 좌우 한계 표본과 독립 반복, 학습·검증·예비 분할을 확보한다. [수집과 데이터 분할](06-data-pipeline.md)
3. **선형·Pacejka와 조향 응답을 식별한다.** 앞뒤 타이어의 힘과 차체 요 응답에 필요한 계수, 조향 지연과 적용 범위를 기록한다.
4. **MPC 없이 차량 예측을 검증한다.** 별도 주행의 실제 조향과 속도로 횡위치·헤딩·요율을 비교한다. 실측 바퀴 힘을 넣은 대조로 타이어 적합과 차체 요 응답을 검산한다.
5. **검증된 모델로 속도·곡률·기동별 튜닝을 한다.** PP와 같은 입출력과 종방향 PI를 사용한다. 실측 종횡속도, 참조·실제 곡률, 요율과 조향을 기록하고 같은 참조·초기조건에서 비교한다. [페이즈 5 튜닝 주행과 커버리지](25-pacejka-lateral-mpc-phase-plan.md#튜닝-주행과-상태별-커버리지)
6. **한계 기동에서 채택을 판단한다.** 횡가속 크기 6.0–8.0 m/s²와 종가속 −6.0~+4.0 m/s²의 좌우 기동에서 PP·선형·Pacejka를 비교한다. 추종·조향 진동과 모델 범위, 20 ms 마감 및 순·복합 선회의 한계를 기록한다. [주행 평가와 종료 기준](04-driving-and-evaluation.md)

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
| [기존 고속 계측·LUT 탐색 설계](14-high-speed-lut-evaluation-plan.md) | 당시 MORAI 후보 맵, 종횡통합용 원본 요구와 LUT 탐색 |
| [실제 계측과 비선형 후보 검증 상태](15-acquisition-and-lut-progress.md) | KIAPI와 140 km/h 실측, 요청 기동 원장, K-City 준비 경로와 LUT 한계 |
| [기존 대회 풀스택 시나리오](16-competition-full-stack.md) | 대회 원본 bag과 시나리오, 횡제어기 교체, 실주행 데이터와 판정 |
| [대회 주행 조향 진동 분석](17-competition-steering-oscillation.md) | 40 km/h 이상 실측 조향, 적용 설정, 같은 입력으로 한 오프라인 비교 |
| [PP 기준 차량 식별과 반복 계측](18-pp-identification-results.md) | 새 대회 PP 기록, 독립 PP 주행의 모델 검증, 포장면 기동 반복 |
| [Pacejka 식별과 검증](19-pacejka-identification.md) | MATLAB, 앞뒤 축별 Magic Formula, 보류 주행 비교, ROS 실행 조건 |
| [다이나믹 MPC 폐루프 파일럿](20-dynamic-pilots.md) | 선형 B32·D58 튜닝, Pacejka 41 km/h 폐루프, 반복 평가 항목 |
| [004 첫 코너와 고속 Pacejka 검증](21-004-pacejka-validation.md) | 같은 속도 거리 비교, 40 ms 제어 검증, C36 재시험, 고속 모델의 적용 범위 |
| [횡가속 추종 한계 시험](22-lateral-acceleration-limit.md) | 원래 004 설정, 지속 횡가속과 순간 피크, C36과 포장 원선회의 한계 확인 |
| [Pacejka 횡 MPC 제작 계획](25-pacejka-lateral-mpc-phase-plan.md) | 현행 6개 페이즈, 포장면 시험 설계, 모델과 튜닝의 분리 검증, 한계 주행 비교 |
| [KIAPI 횡 MPC 폐루프 튜닝](26-kiapi-lateral-mpc-closed-loop.md) | PP와 두 MPC의 좌우 정상 선회, 1.0–1.5초 호라이즌, 조향 변화율과 50 Hz 마감 |
| [KIAPI 한계 기동 평가](27-kiapi-limit-maneuver-results.md) | 독립 좌우 선회, 순·복합 가속도 유지, 경로 가드와 얇은 SVG |
| [K-City 004 Pacejka 풀코스](28-kcity-pacejka-full-course.md) | 공식 결승선까지의 분할 영상, 계획 횡가속 상한별 완주·차선·조향 결과 |

## 보관 PP 기록과 제원 근거

- 보관 PP 주행의 첫 좌회전과 코스 중반 좌회전에서 진입 헤딩 오차가 먼저 커졌고 약 1.3–2.2초 뒤 바깥쪽 최대 횡오차가 나왔다. 당시 속도는 약 27–42 km/h였다. 35–36 km/h와 58–59 km/h 우회전과 함께 구간별 진단 근거로 보관한다. [구간 정의와 좌표](07-pp-baseline-corners.md)
- 21개 위치에서 세 번씩 얻은 화면의 네 바퀴 정차 하중으로 질량 1,906.4 kg과 CG에서 앞·뒤 차축까지 1.698·1.302 m를 추정했다. 경사·뱅크에서의 실제 접지 위치와 하중은 별도 검증 항목이다. [데이터 파이프라인](06-data-pipeline.md) · [21개 지점의 반복 하중과 CG](15-acquisition-and-lut-progress.md#cg-평지-부분-계측)
