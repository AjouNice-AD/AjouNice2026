# 단순화 후보

상태는 조사 중, 검증 대기, 보류, 채택으로 관리한다. 후보별로 실제 로드 여부와 런타임 역할, 삭제할 범위, 건드리는 의존성, 재현 명령, 기준판/후보판 결과 경로를 결정 시점에 남긴다.

| 대상 | 상태 | 현재 근거와 다음 검증 |
| --- | --- | --- |
| MVP `ObstacleVelocityLimiter` | 채택 | v101에서 로드하지 않던 독립 패키지 44개 파일과 launch/manifest 참조를 제거했다. 전체 클린 빌드와 설치·Parking 검사 뒤 029 두 번 연속 완주를 확인했다. 충돌 1건과 기존 Validator 메시지도 [현재 상태](CURRENT.md)에 기록했다. |
| MVP `ObstacleStop` | 채택 | 독립 패키지와 ROS1 런타임 참조를 제거했다. 전체 클린 빌드와 Parking launch 검증 후 029에서 A→B 및 결승선 2회 연속 통과를 확인했다. 실패 두 건은 [현재 상태](CURRENT.md#obstaclestop-삭제-검증)에 기록했다. |
| MVP `ObstacleSlowDown` | 채택 | 독립 패키지, 범용 MVP 기본 목록, 단독 launch와 ROS1 설정을 제거했다. 대회 파라미터 차이는 사용하지 않던 SlowDown 설정 40개 제거다. 029를 2회 연속 완주했다. |
| Validator Intersection/Rear Collision Checker | 보류 | v101은 두 클래스를 로드하지 않지만 공용 launch가 두 패키지의 YAML을 읽는다. 후보 launch와 별도 검사 경로도 확인해야 한다. |
| 외부 요청 Lane Change | 보류 | v101 기본 로드 목록에 없다. 운영 스크립트 `update_competition_runtime.sh`의 재설치와 재설치 테스트가 패키지를 포함하고, RTC 식별자 및 별도 RViz 프로필에 참조가 남아 있다. 수동 요청 경로의 필요 여부와 제거 시나리오가 필요하다. |
| BVP Template | 채택 | ROS1 소스에서 패키지 밖의 이름 참조는 `tier4_planning_launch/package.xml` 의존성 하나다. 전용 산출물 격리, 영향 패키지 빌드, 설치 감사와 대회 파라미터 일치 뒤 두 번 연속 완주했다. |
| BVP DetectionArea, OcclusionSpot | 보류 | 현재 대회 파라미터에서 선택되지 않는다. 공용 BVP 테스트는 이 클래스를 실제로 로드해 객체·점군 입력 계약을 검증한다. 별도 프로필 지원 범위와 대체 테스트의 근거가 필요하다. |
| 포팅된 Planning RViz 플러그인과 공통 지원 패키지 | 보류 | MissionDetails와 SignalDisplay는 별도 psim RViz 설정에서 사용된다. PlanningFactor 플러그인은 찾은 대회 RViz 설정에 없지만 수동 진단 도구까지 정리하는 범위는 확인이 필요하다. 공통 Overlay 패키지는 현재 RViz에서도 쓰인다. |
| 단독 `autoware_path_sampler` | 검증 대기 | v101 노드 목록에 없다. ROS1 설치본 역의존성 및 실행 스크립트 참조가 발견되지 않았고, 보관 bag 1,158개에서 해당 이름의 연결을 찾지 못했다. 단독 패키지와 범용 샘플링 라이브러리의 의존성을 분리해 검증한다. |
| BPP `SamplingPlanner` | 검증 대기 | 대회에서 매니저는 로드하지만 실제 주행 네 번의 파라미터에서 `sampling_planner`가 어느 슬롯에도 없다. 보관 bag의 관련 토픽이 있던 네 건에서도 계획 요인·후보 경로·참조 경로가 비어 있었다. 매니저 로드를 끈 상태에서 BPP 출력과 소비처를 먼저 확인한다. |
| SideShift, AvoidanceByLaneChange, 반대 통행과 미관측 속도 플러그인 | 보류 | 활성 launch에 후보가 섞여 있으며, 기존 bag에서 진단 토픽의 커버리지가 좁다. 명시적 lateral offset, 반대 차로 차량, 제한 도로 및 보행자 같은 발동 장면의 재현이 필요하다. |
| Parking, ScenarioSelector의 Parking 전환, Start/Goal Planner | 보존 | 다음 주차 미션과 pull-out/목표 경로를 위해 유지한다. |

ObstacleCruise, 외부 속도 제한 선택, SurroundObstacleChecker, 일반 Lane Change, RunOut, RoadUserStop, 정적·동적 회피와 Path Optimizer에는 기존 개입 증거가 있다. 주변 코드의 단순화 후보는 실제 기능과 동작을 보존하는 조건에서 별도 조사한다.
