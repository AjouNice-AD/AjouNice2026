# 현재 상태

- 작업 브랜치 `planning/simplify`, 시작점 `develop@13d0e5e6`. Goal Pursuit를 시작했고 후보는 기준판 측정이 끝난 뒤 적용한다.
- 기존 조사에서 bag 파일 1,158개의 토픽·발행 정보를 확인하고 상세 31개의 메시지를 읽었다. 원본 목록과 결과는 `planner_logs/analysis/planning_simplify_20261207/`에 있다.
- 반복 기준 후보는 `full_source_mix_029`다. 과거 원본 bag에서 Route A → B를 bag 기준 95.744초에 확인했고 당시 결과는 충돌 0건·225초·SUCCESS였다. 그 판정은 당시 종료 조건의 결과다. 기존 빨간 로그는 Validator의 `Invalid Trajectory published` 3건이다.
- 역사적 원본 위치는 `planner_logs/validation/full_course_competition_lap_261031_201910 (풀코스 최종본)/success/full_source_mix_029_20261031_223759_01/`다. 해당 결과는 `ad60dbfd`와 당시 변경 파일을 포함한 스택으로 얻었다. 현재 코드의 기준 run을 새로 수집해야 한다.
- 기존 샘플은 대회 Route Requester의 A→B 전환을 수행하지 않았고 예전 완주 YAML은 설정 검사를 통과하지 않았다. 현재 Validator에 대회 Requester와 방향 있는 종료선 옵션을 연결한 뒤 패키지를 재설치했다.
- Simulator에서 로컬 Validator Ego Network를 로드해 Connect를 확인했다. `029` 스택 설정 사전 검사와 신호등 GPU 검사를 통과했다.
- 첫 기준판 시도 `planner_logs/analysis/planning_simplify_runs/20261207T082247_970423_baseline_01/`는 ScenarioLoad·인지 준비를 통과한 뒤 Route Requester의 `pyproj` import 실패로 출발 전에 종료됐다. 주행 반복 횟수에는 넣지 않는다.
- 이 PC는 `pyproj`를 사용자 Python에 설치했고 Validator가 사용자 site를 차단한다. `planner_logs/analysis/planning_simplify_runs/requester-python`에 설치된 `pyproj`·`pyproj.libs`·버전 메타데이터만 연결해 `PYTHONPATH`에 포함했다. 격리된 상태에서 좌표 변환까지 확인했다.
- 재시도 `planner_logs/analysis/planning_simplify_runs/20261207T082522_356873_baseline_01_retry/`에서는 Requester가 살아났지만, Scene 로드 뒤 Ego가 출발 준비 중 이동해 Route A의 요청 위치를 벗어났다. bag에서 2.9초의 정지 상태 다음 7.0초에 7.6 m/s를 확인했다. 구동 노드의 삭제나 주행 실패로 집계하지 않는다.
- 기존 Validator의 정차·Park 준비 및 제어 소유권 검사를 켠 기준판 `planner_logs/analysis/planning_simplify_runs/20261207T082908_035994_baseline_01_park/`는 A와 B 검증을 통과하고 필수 bag 토픽도 전부 기록했다. 주행 167.64초에 Ego 충돌(ID 28, 보고 거리 5.3 m)로 종료됐다. 삭제 적용 전의 유효한 주행 실패다. 결승선 통과 기록은 없고 주행 중 ROS 오류는 Validator의 `Invalid Trajectory published` 1건이다.
- 같은 설정의 두 번째 실행 `planner_logs/analysis/planning_simplify_runs/20261207T083417_956659_baseline_02/`는 A→B, 결승선, 충돌 0건, 필수 토픽 충족으로 223.01초에 통과했다. Validator 오류는 현재 궤적 사용 경고 2건과 이전 궤적 재사용 3건이다. 첫 충돌 비교 자료는 `planner_logs/analysis/planning_simplify_20261207/baseline_029_contact.txt`에 있다.
- 실행 `planner_logs/analysis/planning_simplify_runs/20261207T084022_402041_baseline_03/`도 A→B, 결승선, 충돌 0건, 필수 토픽 충족으로 215.19초에 통과했다. Validator의 기존 현재 궤적 사용 경고가 2건 있었다. 이로써 연속 두 번의 기준 완주를 확보했다.
- 첫 충돌의 bag에서는 194.05초에 차선 변경 실행이 다시 켜지고 194.06초에 Cruise가 속도 상한을 해제했다. 이후 앞차와 간격이 21 m에서 5 m 안팎으로 줄었고 198.63초에 접촉했다. Cruise의 0 m/s 상한은 198.65초에 기록됐다. 과거 성공 bag은 같은 도로 구간에서 차량 배치와 Ego 통과 차로가 달랐다. 이 관측은 원인 단정이나 기능 변경 승인으로 사용하지 않는다.

## 재개 위치

실행기와 기준판 증거를 커밋 `0062a56b`에 남겼다. 첫 삭제 후보 `ObstacleVelocityLimiter`의 독립 패키지, 범용 launch 기본 목록 2곳, manifest 의존성을 제거했다. `planner_logs/analysis/planning_simplify_runs/20261207T084650_584527_limiter_01/`의 전체 클린 빌드에서 Planning 153개와 base 27개가 설치됐다. 설치 검사에서 패키지·라이브러리 부재, 빌드 ELF 229개의 의존성, 대회 launch 파라미터 일치, Parking 노드 2개를 확인했다. 증거는 같은 폴더의 `structural_verification.json`, `install_audit.json`, `runner.log`에 있다. 기준 비교에는 완료된 세 주행을 다 남기고, 연속 통과 판정은 마지막 두 주행을 사용한다.

후보 첫 주행은 A만 검증한 상태에서 67.85초에 ID 17441 정적 물체와 접촉했다. 첫 후보 출력과 기준판을 대조한 결과, 삭제 라이브러리를 제외한 Planning ELF 229개가 모두 바이트 단위로 동일했다. 제어 시작 시 ROS 파라미터 차이는 실험별 설정 사본 경로와 세션 URI/ID뿐이었다. 접촉 위치에 가장 가까운 기준판 성공 좌표는 0.172 m 차이였고, 두 주행 모두 같은 고정 객체가 있었으나 접촉 직전 방위각이 약 4.8° 달랐다. `elf_comparison.json`, `active_parameter_delta.json`, `contact_comparison.txt`에 남겼다.

후보 두 번째 주행 `planner_logs/analysis/planning_simplify_runs/20261207T092703_868623_limiter_02/`와 세 번째 주행 `planner_logs/analysis/planning_simplify_runs/20261207T093253_751138_limiter_03/`는 각각 207.72초, 211.79초에 A→B, 결승선, 충돌 0건, 필수 토픽 충족으로 통과했다. `limiter_01/comparison.json`에는 기준판에 없던 ROS 오류가 0건으로 기록됐다. 세 번째 주행에서 trajectory shift 및 첫 주기의 lateral jerk 검증 실패로 이전 궤적을 8회 재사용했다. 해당 7초간 최종 궤적과 제어 명령의 최대 관측 간격은 각각 0.201초, 0.022초였고 이후 완주했다. 구조와 실제 주행 결과를 대조해 이 삭제를 채택했다.

`699f6a0d`에 첫 삭제를 반영했다. BVP Template 후보는 패키지 전용 라이브러리, pkg-config, share, build/devel을 기존 install manifest로 확인해 격리했다. `tier4_planning_launch` 재빌드 뒤 대회 파라미터는 그대로이며 설치 감사에서 Planning 패키지 152개와 ELF 228개를 확인했다. 빌드 증거는 `planner_logs/analysis/planning_simplify_runs/template_scoped_install/`에 있다. 두 주행 `planner_logs/analysis/planning_simplify_runs/20261207T094114_639336_template_01/`와 `planner_logs/analysis/planning_simplify_runs/20261207T094702_614906_template_02/`는 각각 210.21초와 210.31초에 A→B, 결승선, 충돌 0건, 필수 토픽 충족으로 통과했다. 비교에서 새 ROS 오류가 없어서 Template 삭제를 채택했다. 채택된 두 변경의 누적 결과를 전체 클린 빌드로 다시 확인한다.

ObstacleSlowDown·ObstacleStop의 포팅 당시 단독 launch와 테스트까지 보존할지는 사용자에게 확인 중이다. 이 답과 독립적인 BVP Template 검증은 계속 진행한다.

두 삭제를 포함한 누적 검증 대상 커밋은 `004a2bce`다. `planner_logs/analysis/planning_simplify_runs/20261207T095403_256144_cumulative_01/`에서 Planning 152개와 base 27개의 전체 클린 빌드를 마쳤다. 두 삭제 패키지와 라이브러리는 설치에 없고, 남은 Planning ELF 228개는 직전 검증본과 바이트 단위로 일치한다. 설치 감사에서 미해결 라이브러리 0건, v101 대회 파라미터 일치, Parking 노드 2개와 주요 소스·설치 사본 일치를 확인했다. 첫 누적 주행에서 이전에 관측한 물체 17441 접촉이 68.26초에 재발했다. 최종 통과 재확인은 `planner_logs/analysis/planning_simplify_runs/20261207T103356_993136_cumulative_02/`에서 실행한다.

두 번째 누적 주행도 68.06초에 같은 정적 물체와 접촉했다. 직전 통과판의 제어 시작 후 ROS 값은 시각 세션 정보와 내용이 같은 설정 사본 경로를 빼면 동일했고, BEVFusion 서버 로그의 실제 Camera TensorRT 엔진 해시와 backend도 일치했다. 첫 누적 실패 위치와 가장 가까운 기준판 궤적 점의 Ego 위치 차이는 0.133 m, 방위각 차이는 약 3.77°였다. 기존 주행 한계와 이번 변경의 영향을 더 구분하기 위해 정적 장애물 제약, 회피 판단, Cruise 선택을 추가 녹화하는 `planner_logs/analysis/planning_simplify_runs/20261207T103742_748032_cumulative_03/`을 시작했다.

추가 녹화한 세 번째 누적 주행은 204.86초에 A→B, 결승선, 충돌 0건, 필수 토픽 충족으로 통과했다. 세 토픽은 각각 정적 장애물 제약 2,201건, 회피 판단 2,201건, Cruise 선택 2,164건 기록됐다. 같은 녹화 구성의 마지막 확인은 `planner_logs/analysis/planning_simplify_runs/20261207T104331_426616_cumulative_04/`에서 진행한다.

## 누적 검증 중 반복된 접촉

네 번째 누적 주행은 68.21초에 같은 정적 물체 17441에 접촉했다. 전체 클린 빌드, 설치 검사와 첫 모듈·두 번째 모듈의 개별 검증은 통과했지만 누적 주행은 4회 중 1회만 완주해 연속 2회 조건을 충족하지 못했다.

네 번째 run과 같은 녹화 구성의 통과 run을 비교했다. 실패 직전 4초 동안 접촉 위치에 가까운 객체가 예측 객체 토픽에 있었고, Cruise는 추정 객체를 `crossing_angle`로 제외했다. 비교한 샘플에서는 해당 위치 근처 StaticObstacleScene 제약도 나오지 않았다. 통과 run도 해당 위치에서 정적 제약이 없었고 Cruise는 `outside_low_velocity` 또는 `crossing_angle`로 제외했다. 같은 위치의 서로 다른 통과 결과를 설명할 수 있는 관측 차이로 자세·궤적 여유가 남아 있다. 삭제된 모듈은 대회에서 로드하지 않았으며 보존한 Planning 바이너리·실행 파라미터가 일치했으므로, 현재까지 두 삭제의 영향으로 좁혀진 항목은 없다. 상세 증거는 네 번째 run의 `contact_diagnostics.jsonl`에 있다.

이 시점에는 029 재시도와 합격 시나리오 교체를 비교했다. 아래 최종 실행에는 원래의 029 기준을 유지했다. 교체 후보 `full_source_mix_002`의 역사적 bag에서는 A→B route UUID, 충돌 0건·SUCCESS, 동일 종료선 정방향 통과 234.524초를 확인했다. 실제 기준 검증을 바꿀 경우 현재 설치본에서 A와 B의 Requester 검증 및 종료선 통과를 새로 두 번 확인한다. 후보 조사 증거는 `planner_logs/analysis/planning_simplify_20261207/alternative_029_runs.jsonl`에 있다.

실패 04와 통과 03의 기록된 BVP path·odom·StaticObstacleScene으로 Elastic Band → Path Optimizer만 별도 ROS master에서 재생했다. 접촉 또는 같은 위치를 지나기 전 4초를 각 40주기 같은 stamp로 비교했다. 물체의 추정 중심까지 경로선 최소 거리는 실패/통과에서 BVP 3.904/3.904 m, Elastic Band 3.902/3.903 m, Path Optimizer 2.047/2.183 m였다. 재생 PO와 원본 PO의 거리 차이 중앙값은 각각 0.008/0.026 m였다. 이 비교는 두 주행 모두 PO 단계에서 경로가 물체 중심에 가까워진 위치를 재현한다. 물체·차체 외형의 실제 간격이나 접촉 원인을 확정하는 검사는 아니다. 재생 입력·출력과 결과는 `planner_logs/analysis/planning_simplify_20261207/focused_029/`에 있다.

사용자가 시작을 승인한 기준선은 MORAI 좌표 `(-58.25, -535.82)`, 통과 방향 `-151.4173°`, 반폭 `4.0 m`다. 과거 029의 Ego 위치로 같은 기준의 정방향 교차를 bag 기준 210.55초에 독립적으로 확인했다.

## 최종 판정

합격 기준은 029와 기존 결승선으로 유지했다. 같은 진단 녹화와 실행 설정으로 진행한 누적 05·06은 각각 209.63초와 212.42초에 Route A 검증 → Route B 검증 → 결승선을 충돌 없이 통과했다. 필수 토픽 누락, ROS FATAL, 기준판에 없던 ROS 오류 패턴은 없었다. 같은 누적 설치본의 전체 6회에는 앞서 기록한 물체 17441 접촉 3회와 완주 3회가 포함된다. 연속 완주 조건을 충족했으나 이 시나리오의 반복 접촉 자체는 남아 있다.

두 주행은 `planner_logs/analysis/planning_simplify_runs/20261207T105407_834968_cumulative_05/`, `planner_logs/analysis/planning_simplify_runs/20261207T105951_267835_cumulative_06/`에 있다. 기준판과 누적 6회 전체 비교는 `planner_logs/analysis/planning_simplify_runs/cumulative_comparison.json`에 보존한다. 마지막 설치 확인에서 두 삭제 패키지·라이브러리 부재, 기준 대회 파라미터 일치, Parking 노드 두 개를 다시 확인했다. 검토한 다른 항목들은 [후보 목록](CANDIDATES.md)의 실행 의존성 또는 증거 범위를 근거로 보존하거나 보류한다.


## ObstacleStop 삭제 검증

기준 커밋은 `ac0dd1af`다. `ObstacleStop` 독립 패키지와 연결된 ROS1 launch·설정·의존성을 제거했다. 단독 MVP 기본 플러그인은 대회에서 사용 중인 `DynamicObstacleStop`으로 설정했다. 범용 호스트의 로드·언로드 테스트를 해당 플러그인으로 이어 갔고, 삭제한 모듈의 정지 동작 전용 테스트는 제거했다. MVP CTest 5개가 통과했다.

대회 launch를 소스에서 펼쳐 직전 기준과 비교했다. 더 이상 로드하지 않는 `ObstacleStop`의 파라미터 72개 항목이 사라졌으며 나머지 파라미터는 동일하다. Parking startup 목록에 costmap과 freespace 노드가 둘 다 나왔다. 기존 029와 같은 녹화 토픽을 사용하는 클린 빌드 및 폐루프 검증은 `planner_logs/analysis/planning_simplify_runs/20261208T144629_878682_obstacle_stop_01/`에서 시작했다.

전체 클린 빌드와 설치 감사에서 Planning 151개·base 27개 패키지, 미해결 라이브러리 0개를 확인했다. 제거된 ELF는 `libautoware_motion_velocity_obstacle_stop_module.so` 하나이며 나머지 227개는 직전 설치본과 바이트 단위로 동일하다. 변경된 소스·설치 설정의 내용이 일치했다. 첫 주행 MVP 프로세스의 실제 실행 경로와 적재 라이브러리에서도 활성 대회 플러그인 6개를 확인했다.

| 029 주행 | 판정 | 관측 |
| --- | --- | --- |
| 01 | 실패 | A→B 확인. 183.31초부터 고주로에서 MPT QP 제한값 역전이 기록됐고 BVP 경로가 양의 속도를 내보낼 때도 Path Optimizer는 0속도 궤적을 출력했다. 242.48초에 Ego가 정지한 상태로 이동 중인 NPC `23`과 접촉했다. |
| 02 | 실패 | A→B 전 68.72초, 이전에도 접촉한 고정 물체 `17441`과 접촉했다. |
| 03 | 통과 | 215.12초, A→B와 결승선. 충돌·필수 토픽 누락·FATAL 0건. |
| 04 | 통과 | 212.55초, A→B와 결승선. 충돌·필수 토픽 누락·FATAL 0건. |

03·04에서 기준판에 없던 ROS 오류 유형은 없었다. 01의 오류를 분리해 동일 실패 bag의 46초 분량을 삭제 전·후 설치본의 Elastic Band와 Path Optimizer에 재생했다. 두 설치본의 실행 파일 경로를 각각 확인했고, 두 재생 모두 궤적 458개 중 전체 속도 0인 궤적 251개와 `Invalid MPT QP bounds` 1,773건을 재현했다. 이 비교는 해당 오류와 정지 궤적이 삭제 전 경로 단계에서도 발생함을 보여 준다. NPC 접촉 자체를 폐루프로 재현하는 검사는 아니다.

대회 프로필과 029 검증 범위에서 삭제를 채택한다. 전체 결과는 첫 실행 폴더의 `results.json`, 설치 감사와 런타임은 `structural_verification.json`, `live_mvp_loaded_libraries.txt`, 오류 재생 비교는 `qp_replay/comparison.json`에 있다.


## 다음 삭제 후보

대회 launch의 노드·파라미터와 029의 실제 ROS 파라미터 네 건을 대조했다. 단독 `autoware_path_sampler`는 대회 노드 목록에 없으며 설치본 역의존성도 발견되지 않았다. 이름이 비슷한 BPP `SamplingPlanner` 매니저는 초기화되지만 현재 어느 BPP 슬롯에도 연결되지 않는다. 보관 bag 1,158개 가운데 BPP 매니저 토픽이 있는 네 건을 열어 계획 요인, 후보 경로, 참조 경로가 모두 비어 있음을 확인했다. 초기화와 디버그 출력은 관측되므로 다음 검증에서 매니저 미로드 시 BPP 출력과 소비처를 확인한다.

먼저 독립 `ObstacleSlowDown`과 단독 `autoware_path_sampler`를 각각 검증하고, 이후 BPP `SamplingPlanner`를 검토한다. Validator Intersection/Rear Checker는 대회에서 클래스가 선택되지 않아도 공용 launch가 각 패키지의 YAML을 직접 읽고 후보 실행기가 두 클래스를 사용하는 만큼 별도 후보로 둔다. bag 조사 증거는 `planner_logs/analysis/planning_simplify_candidate_audit_20261209/`에 있다.


### MVP `ObstacleSlowDown`

독립 패키지, 범용 MVP 기본 목록, 단독 launch와 ROS1 설정을 제거했다. 대회 파라미터 차이는 사용하지 않던 SlowDown 설정 40개 제거다. 029는 2회 중 2회 통과했으며 마지막 두 주행에서 A→B, 결승선, 충돌 0건, 필수 토픽 및 FATAL 검사를 통과했다. 마지막 두 주행의 새 ROS 오류 유형은 0건이다. 전체 실행 경로와 실패는 `planner_logs/analysis/planning_simplify_wave_20261209/wave_slowdown.json`에 남겼다.
- `20261209T041445_702732_wave_slowdown_01` PASS (SUCCESS)
- `20261209T042035_612884_wave_slowdown_02` PASS (SUCCESS)


### 단독 `autoware_path_sampler`

단독 노드 패키지와 ROS1 설정을 제거했다. 설치 감사와 대회 파라미터 일치를 확인했다. 029는 2회 중 2회 통과했으며 마지막 두 주행에서 A→B, 결승선, 충돌 0건, 필수 토픽 및 FATAL 검사를 통과했다. 마지막 두 주행의 새 ROS 오류 유형은 0건이다. 전체 실행 경로와 실패는 `planner_logs/analysis/planning_simplify_wave_20261209/path_sampler_retry_results.json`에 남겼다.
- `20261209T050315_578007_wave_path_sampler_retry_01` PASS (SUCCESS)
- `20261209T050903_348284_wave_path_sampler_retry_02` PASS (SUCCESS)


### BPP `SamplingPlanner`

주행 슬롯에 없던 매니저, 독립 패키지, 기본 launch와 재설치 참조를 제거했다. 출발 시 슬롯 구성과 다른 대회 파라미터는 직전과 일치한다. 029는 6회 중 4회 통과했으며 마지막 두 주행에서 A→B, 결승선, 충돌 0건, 필수 토픽 및 FATAL 검사를 통과했다. 마지막 두 주행의 새 ROS 오류 유형은 0건이다. 전체 실행 경로와 실패는 `planner_logs/analysis/planning_simplify_wave_20261209/bpp_sampling_results.json`에 남겼다.
- `20261209T051613_653002_wave_bpp_sampling_01` PASS (SUCCESS)
- `20261209T052202_029235_wave_bpp_sampling_02` REVIEW (COLLISION), 접촉 물체 [15]
- `20261209T052637_236060_wave_bpp_sampling_03` PASS (SUCCESS)
- `20261209T053231_074542_wave_bpp_sampling_04` REVIEW (COLLISION), 접촉 물체 [15]
- `20261209T054026_417901_wave_bpp_sampling_05` PASS (SUCCESS)
- `20261209T054627_946049_wave_bpp_sampling_06` PASS (SUCCESS)


### 누적 설치본의 17441 접촉 비교

클린 설치 02는 출발 69.00초에 이미 기록한 Route A 고정 물체 `17441`과 접촉했다. 클린 설치 03은 같은 위치를 통과했다. 양쪽 모두 접촉 또는 대응 위치 전 4초 구간의 다섯 샘플에서 물체가 인식됐고 근처 SOA 폴리곤은 없었다. Cruise는 `outside_low_velocity` 또는 `crossing_angle`로 제외했다. 대응 위치 0.25초 전 경로선과 물체 추정 중심의 거리는 실패 1.91 m, 통과 2.33 m였다. 이 수치는 실제 차체 간격과 다르다. 기록은 `planner_logs/analysis/planning_simplify_wave_20261209/clean_contact.jsonl`에 보관했다.


### 최종 누적 클린 설치

Planning과 base를 전체 클린 빌드했다. 029는 9회 중 5회 통과했으며 마지막 두 주행에서 A→B, 결승선, 충돌 0건, 필수 토픽 및 FATAL 검사를 통과했다. 마지막 두 주행의 새 ROS 오류 유형은 0건이다. 전체 실행 경로와 실패는 `planner_logs/analysis/planning_simplify_wave_20261209/clean_results.json`에 남겼다.
- `20261209T055218_829288_wave_clean_01` PASS (SUCCESS)
- `20261209T063343_972536_wave_clean_02` REVIEW (COLLISION), 접촉 물체 [17441]
- `20261209T063706_758116_wave_clean_03` PASS (SUCCESS)
- `20261209T064251_232475_wave_clean_04` REVIEW (COLLISION), 접촉 물체 [15]
- `20261209T064819_160539_wave_clean_05` PASS (SUCCESS)
- `20261209T065416_204086_wave_clean_06` REVIEW (TIMEOUT)
- `20261209T070652_923029_wave_clean_retry_01` REVIEW (COLLISION), 접촉 물체 [17441]
- `20261209T071016_125302_wave_clean_retry_02` PASS (SUCCESS)
- `20261209T071602_543201_wave_clean_retry_03` PASS (SUCCESS)

클린 설치 감사에서 Planning 148개, base 27개, ELF 223개를 확인했다. 제거 패키지 설치 흔적과 미해결 라이브러리는 0개다. 소스에서 펼친 대회 파라미터는 후보판과 동일했고 Parking launch는 costmap·freespace 노드를 모두 포함한다. 제거판과 누적 클린 설치본의 ELF 변경 목록은 `planner_logs/analysis/planning_simplify_runs/20261209T055218_829288_wave_clean_01/structural_verification.json`에 있다.

단독 Path Sampler는 초기 세 주행 중 1회 완주, 2회 타임아웃됐다. 두 정지는 Route B 이후 고주로 lanelet `201439`에서 일어났고, BVP와 하류 궤적이 0속도였다. 해당 QP 경고는 이전 기준 주행에도 있었다. 패키지를 복구한 기준판은 완주했고, BPP·BVP·Path Optimizer 라이브러리 해시는 복구판과 삭제판에서 일치했다. 동일 진단 토픽으로 삭제판을 다시 시험한 두 주행이 연속 통과해 채택했다. 초기 기록과 비교는 `planner_logs/analysis/planning_simplify_wave_20261209/path_sampler_results.json`, `planner_logs/analysis/planning_simplify_wave_20261209/path_sampler_pass_stall_compare.txt`에 있다. 초기 세 번째 타임아웃 bag은 `20261209T044449_932267_wave_path_sampler_03`에 보존돼 있다. 초기 두 번째 실패 run의 ROS 타입 연결 오류 1건은 진단 구독자가 일으켰다.

BPP SamplingPlanner 삭제판에서 재설치 스크립트 테스트 46개와 BPP 플러그인 탐색·SideShift 경로 발행 테스트 2개를 통과했다. 공용 Validator 검사기, DetectionArea·OcclusionSpot과 외부 요청 차선변경은 [후보 목록](CANDIDATES.md)에 남아 있다.
