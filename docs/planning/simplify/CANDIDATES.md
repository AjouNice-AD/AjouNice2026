# 단순화 후보

상태는 조사 중, 검증 대기, 보류, 채택으로 관리한다. 후보별로 실제 로드 여부와 런타임 역할, 삭제할 범위, 건드리는 의존성, 재현 명령, 기준판/후보판 결과 경로를 결정 시점에 남긴다.

| 대상 | 상태 | 현재 근거와 다음 검증 |
| --- | --- | --- |
| MVP `ObstacleVelocityLimiter` | 채택 | v101에서 로드하지 않던 독립 패키지 44개 파일과 launch/manifest 참조를 제거했다. 전체 클린 빌드와 설치·Parking 검사 뒤 029 두 번 연속 완주를 확인했다. 충돌 1건과 기존 Validator 메시지도 [현재 상태](CURRENT.md)에 기록했다. |
| MVP `ObstacleStop`, `ObstacleSlowDown` | 검증 대기 | v101 통합 launch의 로드 목록에 없다. 독립 launch 및 일반 MVP 테스트가 실제 클래스를 쓰므로 해당 계약을 먼저 확인한다. 현재 로드되는 `DynamicObstacleStop`과 구분한다. |
| Validator Intersection/Rear Collision Checker | 보류 | v101은 두 클래스를 로드하지 않지만 공용 launch가 두 패키지의 YAML을 읽는다. 후보 launch와 별도 검사 경로도 확인해야 한다. |
| 외부 요청 Lane Change | 조사 중 | v101 기본 로드 목록에 없다. 서비스·다른 프로필·일반 Lane Change와 공유하는 패키지 의존성을 먼저 조사한다. |
| BVP Template | 다음 검증 대기 | ROS1 소스에서 패키지 밖의 이름 참조는 `tier4_planning_launch/package.xml` 의존성 하나다. 패키지 전용 설치 파일과 테스트·예제를 조사했다. |
| BVP DetectionArea, OcclusionSpot | 조사 중 | 현재 대회 파라미터에서 선택되지 않는다. 공용 BVP 테스트에서도 실제 로드되므로 적용 프로필과 테스트의 검증 목적을 확인한다. |
| 포팅된 Planning RViz 플러그인과 공통 지원 패키지 | 조사 중 | planner의 `launch_modules` 목록으로 사용을 판정할 수 없다. PlanViz의 실제 RViz 설정과 플러그인 클래스, 다른 시각화 사용 경로, 의존성을 먼저 대조한다. |
| SideShift, SamplingPlanner, AvoidanceByLaneChange, 반대 통행과 미관측 속도 플러그인 | 조사 중 | 활성 launch에 후보가 섞여 있으며, 기존 bag에서 진단 토픽의 커버리지가 좁다. 발동 조건과 실제 출력 소비처, 필요한 재현 시나리오를 확인한다. |
| Parking, ScenarioSelector의 Parking 전환, Start/Goal Planner | 보존 | 다음 주차 미션과 pull-out/목표 경로를 위해 유지한다. |

ObstacleCruise, 외부 속도 제한 선택, SurroundObstacleChecker, 일반 Lane Change, RunOut, RoadUserStop, 정적·동적 회피와 Path Optimizer에는 기존 개입 증거가 있다. 주변 코드의 단순화 후보는 실제 기능과 동작을 보존하는 조건에서 별도 조사한다.
