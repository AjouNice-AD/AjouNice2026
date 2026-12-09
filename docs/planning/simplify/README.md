# Autoware Planning 단순화

ROS1으로 포팅한 Autoware Planning에서 현재와 예정된 운용에 필요하지 않은 코드·플러그인·패키지를 찾아 제거한다. 작업과 후보 커밋은 `planning/simplify`에서만 진행한다. 첫 기준 커밋은 `13d0e5e6`이다. 작업을 이어받을 때 [현재 상태](CURRENT.md), [후보 목록](CANDIDATES.md), [실행 판정과 종료 조건](GATES.md), 이 문서를 읽고 실제 브랜치와 작업 트리를 확인한다.

## 보존할 기능

- Lane Driving과 Parking, 두 입력을 선택하는 ScenarioSelector 및 공통 하류 연결을 보존한다. 내년 주차 미션이 범위에 들어갈 수 있으므로 Start/Goal Planner도 당분간 보류한다.
- v101 풀스택에서 Route A로 출발해 Route B로 자동 전환하는 흐름을 보존한다. 판정은 Route B UUID와 Requester의 검증 완료를 함께 확인한다. 결승선 통과와 충돌 여부는 별도 결과로 남긴다.
- 변경은 포팅된 Planning에 집중한다. 삭제한 코드에 직접 연결된 launch·패키지 의존성과 검증용 설정은 필요한 만큼 정리한다. 인지·측위·제어 정책과 모델 변경은 단순화 후보에 섞지 않는다.
- 후보 목록은 열려 있다. 새 후보는 기존 모듈 이름에 얽매이지 않고 증거와 검증 경로를 확인해 추가한다.

## 반복 절차

1. **기준판 확보**
   `full_source_mix_029`의 원본 시나리오를 보존하고 검사 설정 사본으로 현재 브랜치에서 기준 run을 만든다. 같은 맵·시나리오·모델·측위·제어 설정과 같은 종료 판정을 후보판에도 적용한다. 각 run의 Git SHA와 diff, 시나리오 해시, 적용 설정, 설치본, 결과 경로를 기록한다. NPC 생성 범위가 있어 동일 JSON에서도 주행이 달라질 수 있으므로 기준판의 반복 성공부터 확인한다.
2. **후보 조사**
   현재 launch와 실제 실행 그래프, bag의 publisher와 메시지 내용, 소비처, plugin XML, 서비스, 설정 및 CMake/package.xml을 대조한다. bag에서 토픽 자체가 빠진 경우와 내용이 비어 있는 경우를 구분한다. 조건부 기능이면 발동 조건을 확인한다. 관측할 근거가 모자라면 검증용 녹화 설정 사본에 토픽을 더하거나 빼고 기준판과 후보판에서 같은 구성으로 저장한다.
3. **한 후보씩 적용**
   코드 또는 패키지와 직접 연결된 참조를 제거한다. 활성 기능을 끄는 데 별도 비교가 필요하면 임시 비활성화와 실제 삭제를 각각 검증한다. 서로 의존하는 변경만 하나로 묶어 결과의 원인을 추적할 수 있게 한다.
4. **빌드·설치와 주행 검증**
   빠른 검사는 영향 패키지 재빌드로 한다. 의존성이 분리된 패키지는 기존 install manifest로 전용 산출물을 모두 격리하고 남은 의존 패키지를 재빌드해 후보를 먼저 검증할 수 있다. 이전 산출물이 결과를 가릴 수 있거나 누적 결과를 검증할 때는 Planning과 base 전체를 로컬에서 클린 빌드·설치한다. `scripts/workspace/build_all.sh --clean`은 기존 Planning 완료 마커가 있으면 Planning을 건너뛸 수 있으므로 Planning의 생성된 build/devel/install 디렉터리도 비운 상태에서 시작한다. 새 설치본에 남은 참조, 라이브러리, plugin 로딩, launch, 실행 중인 프로세스의 설치 경로를 확인한다. 그 상태로 MORAI 풀스택을 띄워 같은 시나리오를 재주행한다. bag replay와 폐루프 주행 결과는 따로 기록한다.
5. **판정하고 다음 후보로 이동**
   Route A와 Route B 검증, 결승선, 충돌, 프로세스 종료와 필수 토픽 누락을 확인한다. 새 오류가 있거나 안전 관련 결과가 달라지면 처음 달라진 구간을 확인한다. 삭제의 영향과 시나리오 변동을 구분할 수 없으면 같은 구간의 기준판 재실행 또는 동일 입력 replay를 추가한다. 판단이 끝나지 않으면 후보를 보류하고 삭제를 채택하지 않는다. 실패 후 되돌릴 때는 해당 후보 변경만 제거한다. 채택 또는 보류 근거를 갱신하고 다음 후보로 넘어간다.

## 녹화와 실패 분석

- 공통 녹화에는 Route Requester 상태와 Mission route, 결승선 방향 판정에 필요한 ego pose와 stamp, 최종 궤적과 Validator 입력·상태, 속도 상한 및 해제, 인지·예측 객체, 제어 명령, 충돌, `/rosout`, `/diagnostics`를 넣는다. 토픽 이름은 실제 launch/ROS graph에서 확인한다. bag 마감 뒤 메시지 수와 구간을 대조한다.
- 이상이 보이면 원인 후보의 입력·출력, planning factor, 전후 단계 궤적, 필요한 센서 또는 GT를 추가한다. 기준판과 후보판에서 같은 검사 토픽을 녹화하고 원본 bag과 시나리오를 보존한다.
- 빨간 로그는 노드·메시지·첫 발생 시각/위치·횟수·동반 출력으로 비교한다. 초기화 중 일시 오류, 기존 주행에서도 나타나는 오류, 새로 나타나고 주행에 영향을 주는 오류는 각각 근거를 남긴다.
- 로스백·원본 로그와 개별 재현 결과는 `planner_logs/analysis/<run_id>/` 또는 Validator run 폴더에 둔다. 이 폴더에는 진행 상태, 판단 규칙, 재개 위치와 결과 경로만 남긴다.

## 사용자에게 물어볼 때

미션을 새로 보존할지, 검증 결과가 충돌하는데 어떤 주행 동작을 의도한 것인지, 결승선 정의의 공식 원천이 무엇인지처럼 자료를 봐도 답이 갈리는 경우에 묻는다. 질문에는 관측한 증거와 답에 따라 달라지는 작업을 붙인다. 소스·로그 확인, 설치 경로 점검, 녹화 토픽 보강, 같은 입력의 재생처럼 답과 독립적인 작업은 먼저 진행한다.

## 실행 명령

저장소 루트에서 설치된 ROS 환경을 소싱한다. 실행기는 매번 같은 원본 시나리오의 해시를 확인하고 별도 실행 폴더를 사용한다. `--execute` 없이 설정 검사만 할 수 있고, `--audit`은 저장한 run을 다시 검증한다. `--extra-topic`과 `--omit-topic`은 빨간 로그나 주행 차이를 분석할 때 쓴다. 후보의 첫 실행에 `--clean-build`를 추가하면 기존 Planning 산출물을 실행 폴더로 옮기고 전체 빌드·설치 감사를 먼저 한다.

```bash
source scripts/workspace/source_aw149.sh
# 이 PC에서 Requester의 pyproj를 격리 환경에 제공한다. 시스템 설치가 있다면 생략한다.
export PYTHONPATH="$PWD/planner_logs/analysis/planning_simplify_runs/requester-python${PYTHONPATH:+:$PYTHONPATH}"
python3 docs/planning/simplify/run.py baseline_01 \
  --install "$HOME/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/Scenario/R_KR_PR_K-city_2025" \
  --execute
python3 docs/planning/simplify/run.py --audit /path/to/run
```

비교할 때는 `--baseline`과 `--candidate`에 각 실행 폴더를 시간순으로 반복해서 넘긴다. 실행기는 연속 통과와 기준판에 없던 ROS 오류를 확인해 검토 상태를 출력한다. 최종 채택은 설치 증거와 이상 구간의 입력·출력까지 확인하고 후보 목록에 기록한다.

### 연속 완주 반복 실행

`repeat.py`는 기존 실행기를 반복 호출한다. 이전 실행의 폴더를 `--baseline`으로 전달하고, `--evidence`는 새 JSON 경로로 지정한다. 연속 두 번 완주하고 새로운 ROS 오류 유형이 없으면 통과하며, 필수 증거가 누락되면 상태를 남기고 점검을 위해 멈춘다. 통과한 주행 사이에 실패하면 연속 횟수를 다시 센다. `--clean-build`를 주면 첫 회 전에 Planning과 base를 전체 클린 빌드한다. `--extra-topic`은 기준과 후보 양쪽에 같은 항목을 전달한다.
