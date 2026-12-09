# PP 기준 차량 식별과 반복 계측

2026-12-10에 기존 대회 `full_source_mix_005`를 PP와 기존 종방향 PI로 다시 주행했다. 실제 조향 발행자 `/purepursuit_autoware`, 가감속 명령 발행자 `/longi_pi_autoware`를 확인했다. Route A→B를 검증했고 235.66초에 충돌 없이 결승선을 통과해 Park로 종료했다.

| 수집·채점 항목 | 확인값 |
| --- | ---: |
| `/Ego_topic` | 10,507개 |
| `/competition/raw_twist` | 10,517개 |
| `/sensor/imu` | 10,885개 |
| `/control/command/steering` | 11,801개 |
| 실제 최고 GT 속도 | 96.07 km/h |
| 40–65 km/h 실제 조향 변화율 p95 | 6.90°/s |

이동 표본 3,990개 중에서 신선한 궤적이 없는 19개를 추종 점수에서 분리했다. 조향 변화율은 기존 `005` 진동 분석과 동일한 100 ms 차분이다. 원본과 해시, 추종·조향 채점 및 휠 횡력·슬립 추출은 `artifacts/evaluation/mpc_competition_fullstack_20261209/pp_identification_005_processed/`에 있다. 기존 검증기의 Route A→B·결승선 증거를 PP bag에도 같은 방식으로 검증한다. [대회 원본 인덱서](../../../base_ws/src/control/mpc_lateral_controller/scripts/index_competition_runs.py)

## 선형 모델의 별도 주행 예측

기존 PP `029`의 `wave_clean_01/03`으로 모델을 적합하고 새 PP `005`를 보류했다. 0.5초 예측 창 945개에 실제 바퀴각과 속도를 같은 입력으로 넣었다. 선형 다이나믹 모델의 후륜축 횡위치 RMS는 1.42 cm, 헤딩 RMS는 0.36°였고 키네마틱은 12.93 cm와 1.57°였다. 같은 대회 노면을 공유하는 별도 주행으로, 정해진 입력에 대한 차량 응답을 검증한 결과다. 결과와 원본 추출은 `artifacts/evaluation/mpc_pp_ident_005_holdout_20261210/`에서 재현할 수 있다.

## 원장에 반영한 계측

- 새 PP 기동 4회에서 충돌 없이 차로 변경과 Park를 확인했다. 우측 LC의 추가 두 주행은 대표 속도 24.54·24.32 km/h였다. 제동 중 좌측 LC의 추가 두 주행은 실제 감속·횡이동이 겹친 구간의 대표 속도가 19.17·19.43 km/h였다. 두 기동 조건 모두 독립 반복 3회를 채웠다. 기동 원장 인정은 12에서 16으로 늘었다.
- 기존 KIAPI·고속도로 실측 7회를 검토해 동적 식별 원장에 14개 슬롯을 추가했다. 0–15 km/h 조향 단계, 직선 가속, 타력, 일반 제동의 반복을 채웠다. 고속도로 80 km/h의 가속과 강제동은 같은 물리 주행 ID에 연결했다. 인정 슬롯은 3에서 17, 반복을 채운 조건은 1에서 5로 늘었다.

- K-City의 `201456+→201457+` 포장 시험로에서 41 km/h 좌측 LC를 세 번 독립 반복했다. 기동 대표 속도는 40.79·40.77·40.79 km/h였고 모두 무충돌 및 Park를 확인했다. 이 경로를 보류 집합에 추가해 기동 원장의 인정이 19로 늘었다. 원본과 노면 영상은 `artifacts/evaluation/mpc_pp_medium_paved_20261210/`에 있다.
- KIAPI의 `A219AR140060` 포장 직선에서 조향 스윕을 세 번 계측했다. 입력은 최대 ±3.8°이며 0.45–1.37 Hz를 포함한다. 실제 최고속도는 11.19·11.03·11.12 km/h였고 모두 무충돌 및 Park를 확인했다. native UDP와 60 fps 요청으로 녹화한 화면은 `artifacts/evaluation/mpc_pp_controlled_inputs_20261210/`에 있다.

저속 PP 기동 원본은 `artifacts/evaluation/mpc_pp_maneuver_repeat_20261210/`, 기존 직접 입력 재검산은 `artifacts/evaluation/mpc_140_identification_archived_review_20261210/`에 있다. [Pacejka 적합 및 검증 상태](19-pacejka-identification.md)

## 80–140 km/h 조향 응답

목표 속도에 들어와 정해진 시간을 유지한 뒤 1.32초 양방향 조향을 가했다. 기존 직진 계측 러너의 초기 Park, 위치·속도 범위, 패킷·충돌 검사와 정차·Park 확인을 사용했다. 목표 도달 확인 직후 보정 입력을 연결할 때 제동 거리도 다시 확인한다. 새 조향 구간은 선형·비선형 모델의 고속 검증용이며, 제동 구간은 추후 종횡통합에 쓸 수 있도록 독립적으로 보존한다.

| 목표 속도 | 장소 | 완료한 조향 반복 | 실제 최고 속도 범위 |
| --- | --- | ---: | ---: |
| 80 km/h | KIAPI 포장 직선 | 3 | 80.95–80.98 km/h |
| 110 km/h | `V_RHT_StraightHighway_1` | 3 | 111.57–111.93 km/h |
| 140 km/h | `V_RHT_StraightHighway_1` | 3 | 142.36–142.48 km/h |

KIAPI에서 420 m까지 포장이 이어졌고 520 m 이후 정차 관측에서 표면이 바뀌었다. 110·140 km/h는 0–1,050 m의 고속도로 정차 사진 6장에 연속 포장이 확인된 별도 맵에서 시행했다. 140 km/h 첫 반복의 조향 구간에서 약 0.60 g를 관측했다. 직후 강한 제동 중 헤딩이 약 33.3° 돌아간 첫 기록을 진단용으로 남겼다. 타력 구간을 둔 뒤 제동량을 단계적으로 높인 다음 반복은 Park 시점 헤딩 변화 약 1.2°였다. 한 시도는 161 ms 수신 공백으로 제동·Park했고 새 시도로 같은 조향을 다시 측정했다.

고속도로의 바퀴 UI는 Ego에서 Ctrl+클릭, `Driving Info`, `Add More Details` 순서로 열었다. 140 km/h 두 번째 반복에서 화면 PTS와 native UDP 수신 시각의 대표 프레임 차이는 최대 약 13 ms였다. 양쪽 횡가속도 피크 부근에서 네 바퀴 수직하중, 마찰 표시(1.00), 힘, 토크, RPM을 화면에 보존했다. 이 차이는 캡처 시각과 수신 시각 사이 값이며 UI 내부 갱신 지연은 미측정이다. 원본과 예시 프레임은 `artifacts/evaluation/mpc_pp_controlled_inputs_20261210/high_speed_paved/`에 있다. 새 속도별 슬립 구간은 확인된 주행 분할로 재평가한다. [MORAI 차량 정보 UI](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/24.R1.0/ui-1)
