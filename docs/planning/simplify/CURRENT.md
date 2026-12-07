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

첫 삭제 후보 `ObstacleVelocityLimiter`의 범용 launch 기본 목록과 manifest 의존성을 함께 정리하고 전체 클린 빌드를 시작한다. 기준 비교에는 완료된 세 주행을 다 남기고, 연속 통과 판정은 마지막 두 주행을 사용한다.

사용자가 시작을 승인한 기준선은 MORAI 좌표 `(-58.25, -535.82)`, 통과 방향 `-151.4173°`, 반폭 `4.0 m`다. 과거 029의 Ego 위치로 같은 기준의 정방향 교차를 bag 기준 210.55초에 독립적으로 확인했다.
