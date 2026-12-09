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
