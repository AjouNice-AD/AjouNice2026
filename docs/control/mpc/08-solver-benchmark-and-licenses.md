# MPC 솔버 후보와 50 Hz 성능 기준

2026-12-09 조사. **첫 구현은 OSQP 0.6.3, 제어 20 ms, 예측 30 × 50 ms = 1.5초**로 시작한다. 시간을 줄여야 하면 먼저 계산 경로를 계측하고, **예측 1.5초를 유지한 채 먼 구간의 조향 변수 수**를 줄인다. 같은 QP의 풀이가 계속 병목이면 **ProxQP**, 응축 행렬의 생성·갱신이 병목이면 **단계 구조 HPIPM**을 비교한다. 아래 실행시간과 성능 하한은 이 프로젝트의 시험 계획이다. [첫 구현 설계](03-controller-design.md#최적화-문제와-솔버)

## 학생·대학 팀이 검토할 상용 솔버

| 후보 | 학생·대학 이용 조건 | 우리 프로젝트에서 확인할 사용 범위 |
| --- | --- | --- |
| **Embotech FORCESPRO** | 학위 수여 기관 소속으로 산업 파트너를 위한 연구에 해당하지 않으면 **Engineer 라이선스로 솔버 생성 무료**. 공식 매뉴얼은 desktop/server SiL·CI와 실차·HiL을 별도 테스트 라이선스 및 학술 할인 대상으로 안내한다. 생성용 Engineering Node의 호스트 시뮬레이션도 지원한다. [라이선스 유형과 학술 조건](https://forces.embotech.com/documentation/introduction/index.html) · [실행 플랫폼 옵션](https://forces.embotech.com/documentation/solver_options/index.html) | 임베디드 MPC용 상용 비교 후보. 우리 Linux ROS1/MORAI PC에서 생성된 C 솔버를 팀원이 반복 실행하거나 CI·컨테이너에서 쓰는 조건은 공급사에 확인한다. 과거 MIT Driverless·BCN eMotorsport 등에 대한 후원 발표가 있다. 현재 우리 팀의 무상 실행 권한은 확인되지 않았다. [Embotech 팀 후원 사례](https://www.embotech.com/wp-content/uploads/Newsletter_Summer-2021.pdf#page=5) |
| **MathWorks MPC Toolbox / KWIK** | **Formula Student KSAE 2026** 공식 지원 목록에 MPC Toolbox, Optimization Toolbox, MATLAB Coder, Embedded Coder가 있다. 팀장·지도교수가 대회 지원 프로그램으로 신청한다. 아주대 IT도 MATLAB/Simulink를 제공한다고 안내한다. [KSAE 지원](https://www.mathworks.com/academia/student-competitions/formula-student-ksae.html) · [아주대 소프트웨어](https://ajou.ac.kr/pc119/service/software.do) | `mpcActiveSetSolver`로 작은 dense QP를 풀고 MATLAB Coder로 C/C++를 생성해 비교할 수 있다. 우리 프로젝트의 대회 지원 대상 여부와 학교 계정의 MPC Toolbox·Coder 제공 범위는 확인이 필요하다. [MathWorks QP 및 코드 생성](https://www.mathworks.com/help/mpc/ref/mpcactivesetsolver.html) |
| **Gurobi** | 인정 대학의 학생·교직원은 연구·수업용 Academic 라이선스를 무료로 받을 수 있다. Named-User는 개인 1인·1대에 묶이고 대학망에서 활성화 후 오프라인 사용이 가능하다. WLS는 컨테이너를 지원하며 활성 인터넷이 필요하다. [무료 학술 신청](https://support.gurobi.com/hc/en-us/articles/360040541251-How-do-I-obtain-a-free-academic-license) · [Academic WLS 조건](https://support.gurobi.com/hc/en-us/articles/34672988479633-What-are-the-restrictions-on-using-an-academic-WLS-license) | 저장한 convex QP의 목적값과 제약 만족을 대조하는 오프라인 기준 해 후보. 다른 상용 솔버와의 학술 벤치마크 결과를 공개하는 경우 공급사 정책을 확인한다. [결과 공개 조건](https://support.gurobi.com/hc/en-us/articles/37863600397841-Publishing-Benchmarking-Results) |
| **MOSEK** | 비상업 교육·연구용 **무료 개인 academic**과 기관용 floating 라이선스가 있다. 개인용은 대학 이메일로 신청하고 1년 단위 갱신이 가능하다. [학술 라이선스](https://www.mosek.com/products/academic-licenses/) | Gurobi와 같은 오프라인 기준 해 후보. 팀 공용 실행과 실차 적용은 발급받을 유형의 범위에서 결정한다. |
| **IBM ILOG CPLEX** | IBM Academic Initiative 등록 자격을 충족한 학생·교원에게 기능과 문제 크기 제한 없는 학술판을 무료로 제공한다. [IBM 학술판 안내](https://www.ibm.com/products/ilog-cplex-optimization-studio/pricing) | 저장된 QP를 푸는 오프라인 기준 해 후보다. |

## Formula Student Driverless 사용 사례

| 팀·자료 | 실제 사용한 방식 | 확인한 성능과 시험 범위 |
| --- | --- | --- |
| **ETH Zürich AMZ Driverless** | **FORCESPRO NLP**. 비선형 타이어 모델을 포함한 MPCC가 조향과 종방향 명령을 함께 계산한다. **50 ms × 40단계 = 2.0초**. | FSG 실차 Trackdrive의 solve 시간 약 90%가 50 ms 미만, 최대 약 **65 ms**였다. 논문에서 주기 초과를 허용한 운용 사례다. [AMZ 논문 §5.3–5.4](https://arxiv.org/pdf/1905.05150#page=30) |
| **Politecnico di Torino Squadra Corse Driverless** | **OSQP**. 선형 다이나믹 횡방향 MPC를 C++/ROS2로 Jetson AGX Orin과 dSPACE **HiL**에서 시험했다. 상태 입력에 맞춰 제어 주기는 **50 ms**였다. | Table 4.3의 MPC 노드 계산시간 / 횡오차 RMS는 **20단계 1.029 ms / 0.037 m**, **15단계 0.831 ms / 0.037 m**, **10단계 0.585 ms / 0.039 m**, **5단계 0.294 ms / 0.054 m**다. 저자는 **15단계(0.75초)**를 택했다. 논문 속 실제 차량 기록은 시뮬레이터 검증에 쓰였고, 이 MPC의 horizon 비교는 HiL 결과다. [Di Rosio, 2023, §3.3.1·§4.2 Table 4.3](https://webthesis.biblio.polito.it/29378/1/tesi.pdf#page=72) |
| **KIT KA-RaceIng KIT21d** | FSG 2021 실차의 종방향 PI + 선형 시변 다이나믹 횡 MPC. 경로 계획이 차량 최대 기하 곡률을 이미 고려했고 정상 운용에서 조향 포화가 드물다는 근거로 QP 제약을 생략해 **Eigen Cholesky**로 풀었다. 조향 지연은 2차 모델로 반영했다. | PP와 동일한 입력·출력을 쓰는 경로 추종 설계에서는 구조를 단순화한 참고 사례다. 우리 평가는 조향각·변화율 제약을 포함한다. [KIT 시스템 논문 §VII-A](https://arxiv.org/html/2210.10933#S7.SS1) |
| **FST Lisboa** | FST10d용 학습 기반 비선형 MPC 연구에 **FORCESPRO**를 사용했다. | 인용 결과의 검증 환경은 **FSsim 시뮬레이션**이다. [Costa 외, Robotics and Autonomous Systems 2023](https://doi.org/10.1016/j.robot.2023.104469) |
| **TU Darmstadt DART Racing** | 2024 차량의 **경로 계획**에 `OSQP-EIGEN`을 사용한다고 FSG에 공개했다. | 계획 모듈의 사용 사례다. [Formula Student Germany 팀 자료](https://dev13.fs-g.org/teams/fse/details/tid/276) |

## 20 ms를 맞추기 위한 순서

| 순서 | 변경 | 결과를 보고 내릴 결정 |
| --- | --- | --- |
| **1. 동일한 30단계 QP 계측** | 실제 ROS/MORAI 부하에서 tick wake-up과 입력 age, 예측 행렬·Hessian 조립, OSQP 수치 갱신·분해, 반복 solve, 결과 검사·발행을 따로 기록한다. 고정 CSC, 버퍼 재사용, 실제 경과 시간으로 이동한 warm start를 사용한다. 조립·결과 복사·로그 비용부터 확인한다. 조건수가 문제면 m와 rad 비용·변수를 스케일링한다. | 조립/갱신/풀이 중 큰 항목을 확인한다. 같은 QP의 수치 설정을 바꿀 때 원래 단위에서 제약 위반, 목적값, 첫 조향각을 정밀 기준 해와 대조한다. |
| **2. 예측 1.5초 유지, 조향 변수 30→20→18** | 모델은 50 ms × 30단계를 유지한다. **20변수**는 처음 10단계 각각, 뒤 20단계를 2단계씩 10묶음으로 푼다. **18변수**는 처음 6단계 각각, 뒤 24단계를 12묶음으로 푼다. 먼 구간의 인접 명령이 같도록 `U=M z`로 구성하고, 30단계 속도·곡률 예측과 원래 조향·변화율 제약을 적용한다. 첫 명령 변화량에는 실제 제어 tick 간격을 쓴다. | 20변수부터 비교하고 통과하면 더 줄일 이유가 없다. `ΓM`으로 직접 조립해 30변수 Hessian 생성이 남지 않는지 확인한다. |
| **3. 예측 길이 1.2초까지 시험** | **24 × 50 ms = 1.2초**를 A–E 구간의 제안 하한으로 시험한다. 28/42/59 km/h에서 일정 속도라면 예측 거리가 1.5초일 때 약 **11.7/17.5/24.6 m**, 1.2초일 때 **9.3/14.0/19.7 m**다. 속도가 변할 때는 예측 속도를 적분한다. | 1.2초가 조향 지연과 코너 진입의 곡률 변화를 충분히 포함하는지 확인한다. A·B 피크와 C–E 성능이 아래 기준을 넘으면 1.5초를 유지하고 솔버/문제 표현을 바꾼다. 과거 100 km/h 이상 조건의 최소 예측 길이는 별도 검증한다. |

**솔버 교체는 병목에 따라 2–3단계와 병렬로 비교한다.** 1.5초 전체 문제로 통과하는 솔버가 있으면 짧은 예측 후보와 함께 정확도·시간을 비교해 선택한다.

| 결과 | 다음 솔버 또는 구성 |
| --- | --- |
| **condensed QP의 solve·수렴이 문제** | **ProxQP**를 먼저 비교한다. 저장소 planning install에 ProxSuite **0.6.5**와 ROS1 `autoware_qp_interface`가 있다. OSQP의 `P,q,A,l,h`를 그대로 전달한 dense와 기존 sparse 경로를 동일하게 채점한다. 기존 래퍼의 벡터 복사와 sparse 변환 시간도 구분한다. 사용 버전의 종료 정책과 모델 제약의 원래 단위에서 출력 검사를 포함한다. [기존 ROS1 ProxQP 연동](../../../planning_ws/src/autoware_qp_interface/src/proxqp_interface.cpp#L36-L88) · [ProxSuite](https://simple-robotics.github.io/proxsuite/) |
| **Hessian 조립·행렬 갱신·분해가 문제** | **HPIPM OCP-QP**를 우선 시험한다. 응축해서 조향만 남기는 대신 각 단계의 상태와 조향의 연결을 보존하고, full condensing을 생략하는 단계 구조 또는 부분 응축을 비교한다. 이전 조향을 상태에 포함해 변화율 제약을 동일하게 표현할 수 있다. 저장소에 HPIPM·BLASFEO와 acados 연결이 있다. 선형 모델에서는 HPIPM으로 선형 OCP-QP를 먼저 시험한다. [HPIPM 공식 저장소](https://github.com/giaf/hpipm) · [acados의 단계 구조와 부분 응축](https://docs.acados.org/problem_formulation/index.html) |
| **비선형 타이어·조향 모델이 필요하다는 검증 결과가 생김** | **acados + HPIPM**이나 사용 권한을 확보한 **FORCESPRO**로 NMPC를 별도 비교한다. 키네마틱·다이나믹 선형 QP에서 발생한 시간 병목은 위 두 항목의 비교로 먼저 해결한다. |

## 타협 가능한 성능과 채택 기준

- **유지할 조건**은 50 Hz, worst-load 시험의 tick→steering publish **p99 ≤15 ms**, 정상 동작에서 **20 ms 초과 및 solve 실패 0건**, 조향각·변화율 준수, 완주, 충돌 및 차량 외곽 이탈 0건이다. 속도 입력, 종방향 PI, 차로 기준, 시험 코스를 맞춰 비교한다. 기한이 지난 tick에서는 두 번째 솔버를 연달아 호출하지 않고 기존 validity·정지 경로를 사용한다.
- **줄일 수 있는 것**은 먼 구간의 조향 자유도, 예측 단계 수다. 기존 [채택 기준](04-driving-and-evaluation.md#채점-지표와-합격선-초안)인 횡오차 RMS **0.20 m**, p95 **0.35 m**, 최대 **0.60 m**, 헤딩 p95 **3°**와 PP 대비 주 지표 개선 **15%**를 초기 기준으로 적용한다. 같은 속도의 **1.5초·30변수 기준 MPC**가 유효한 폐루프 비교로 확보되면, A·B 각각에서 계산 단순화로 RMS 상대 악화 **5%**, 피크 증가 **0.05 m** 이내라는 추가 하한을 제안한다. 이 여유 범위 안에서도 절대 기준과 PP 개선 목표를 함께 만족해야 한다.
- **비교 순서**는 실제 제어기의 QP·상태를 고정해 오프라인에서 동일 입력으로 비교하고, 다음에 같은 OS/CPU와 ROS·인식·계획·MORAI 부하에서 폐루프를 비교한다. A·B 진입→출구, C–E 우회전, 제동 직전·저속·새 경로·cold start·조향 포화가 포함된 표본을 쓴다. 단계별 p50/p95/p99/max, 전체 deadline과 solve 실패 건수/분모, 조향 제약 위반, A·B peak와 시나리오별 성능을 남긴다. 30변수 형상의 유효 폐루프 결과가 준비되지 않으면 우선 PP 기준과 절대 기준으로 판정하고, 저장한 QP에서 풀이 성능과 제약을 대조한다.
- 키네마틱만 이 기준을 통과하면 키네마틱을 먼저 채택한다. 다이나믹은 검증한 속도·곡률 범위에서 키네마틱 대비 **10% 이상의 추종 이득**과 같은 실시간·안전 기준을 만족하는 경우에 넣는다. 두 모델 모두 최종 기준에 미달하면 해당 시험 조건의 기준 제어기를 PP로 둔다.

호라이즌과 단계 수는 고정 결론이 아니다. 같은 속도·경로로 주행한 후보 중 실시간·조향·차로 기준을 통과한 후보의 **A·B 횡오차와 헤딩, 전체 추종 성능**을 비교해 결정한다. OSQP가 이 기준을 만족하면 유지한다.
