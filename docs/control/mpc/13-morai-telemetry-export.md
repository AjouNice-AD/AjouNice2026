# MORAI 바퀴 텔레메트리 수집 경로

대상은 K-City가 실행 중인 Linux `v.S4.251001.MolitComp03_Linux`와 `2023_Hyundai_Ioniq5`다. 목적은 차량 식별용 숫자와 시각을 얻어, 입력과 차량 반응을 같은 시간축에서 비교하는 것이다.

## 가용 경로

| 경로 | 확보 가능한 값 | 해당 빌드에서 확인한 것 |
| --- | --- | --- |
| Ego Vehicle Status UDP → `/Ego_topic` | 차체 위치·속도·가속도·헤딩·등가 전륜각과 네 바퀴의 횡력·슬립각·코너링 강성 | 현재 수신기는 타이어 확장 포함 229 B 패킷을 사용하며, 세 타이어 물리량을 모두 ROS로 전달한다. |
| Competition UDP → `/competition/raw_twist` | 차체 선속도와 roll·pitch·yaw rate | 현재 181 B 패킷이다. 각속도 원본은 시계방향 deg/s로 보관하므로 ROS 관례와 비교할 때 변환이 필요하다. |
| gRPC `Actor.GetActorState`, `Actor.GetVehicleSpec` | 차체 운동, 등가 전륜각, 페달·기어·경로 상태 및 제원 | `127.0.0.1:7789`에서 실제 읽기 요청에 응답했다. 휠베이스 3.0 m와 최대 조향각 40°를 반환했다. 이 응답의 차량 상태·제원에는 바퀴 수직하중 `Fz`, 구동/제동/반력 토크, 서스펜션 압축량이 없었다. |
| Advanced Vehicle Dynamics Auto Test `Result.csv` | 바퀴별 RPM, `Fx/Fy/Fz`, 구동·제동·반력 토크 및 차체 상태 | 공식 예시 CSV의 시각 간격은 0.02 s다. `v_out_dynamicstest` 전용이며, 실제 실행 중인 빌드의 gRPC 지도 목록 22개에는 해당 맵이 반환되지 않았다. |
| Advanced Vehicle Dynamics 설정 JSON | 선택 차량의 질량, CG 좌표, 타이어·조향 설정 | 공식 문서는 Add-on의 Dynamics Edit Mode에서 저장하는 기능을 설명한다. 현재 계정과 Linux 대회 빌드에서 저장 기능을 구동해야 적용 여부가 확정된다. |
| K-City 바퀴 UI 영상 | 네 바퀴 하중·조향각·슬립·압축량·RPM·토크·힘·마찰계수·코너링 강성 | 기존 20 fps 주행 영상으로 네 바퀴의 수직하중을 추출했다. 화면 값의 갱신률과 영상 fps는 각각 측정한다. |

현재 UDP 구현은 26.R1의 공개 필드 순서와 패킷 크기가 다르다. 실제 사용하는 구조체와 packet length 검사를 기준으로 한다. gRPC는 공식 Python 예제의 protobuf 정의로 읽기 요청만 실행했다. `Actor.GetActorState`와 `GetVehicleSpec` 응답에서 공개 정의 밖의 필드도 관측되지 않았다. [MORAI UDP](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1) · [현재 수신기](../../../base_ws/src/sensor_interface/src/morai_ego_udp_receiver.cpp) · [gRPC 정의](https://morai-autonomous.github.io/grpc-docs/#morai-actor-actor_get-proto)

정적 제원은 Dynamics 설정 JSON이 가능할 때 현재 선택 차량의 값을 직접 조회한다. 시간 응답의 공식 CSV는 전용 맵에서 직선 가속·제동, step steer, 최소 반경, 일정 반경, 경사 테스트에 쓸 수 있다. 이 방법은 동일 차량/물리 프로파일과 별도 라이선스 또는 빌드의 지도 가용성을 확인한 뒤 사용한다. [MORAI Dynamics 설정](https://help-morai-sim.scrollhelp.site/morai-advanced-vehicle-dynamics-add-on-kr/dynamics-settings) · [Auto Test 맵](https://help-morai-sim.scrollhelp.site/morai-advanced-vehicle-dynamics-add-on-kr/vehicle-dynamics-test) · [CSV 예시](https://help-morai-sim.scrollhelp.site/morai-advanced-vehicle-dynamics-add-on-kr/test-results)

SaveSensorData는 장착 센서별 저장이고, 공개 ReplayInfo와 gRPC ActorState는 차체 운동과 제어를 제공한다. K-City에서 매 프레임에 필요한 네 바퀴 수직력과 압축량은 위의 현장 확인 경로를 우선한다. [센서 저장](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/capture-sensor-data) · [ROS ReplayInfo](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/ros-network-settings)

## 화면 수집 검증

`B_PP02`의 20 fps 원본 800프레임을 바퀴별 Load (N) 열의 고정 위치에서 숫자로 변환했다. 네 바퀴가 모두 읽힌 프레임은 765개(95.6%)였으며, 움직이는 일부 구간의 누락이 더 컸다. 독립 수동 판독 24개 프레임의 96개 셀 중 93개가 일치했고 3개는 불확실해 비워뒀다. 도로의 밝은 표시가 투명한 패널 뒤로 지나가면 숫자 검출이 어려워진다. 각 행은 화면 프레임 PTS와 신뢰도를 함께 남기고, bag의 수신 시각에 맞출 때 누락과 동일 갱신 표본 수를 유지한다.

`B32_PP_TEL60_01`에서는 같은 UI 영역 1304×180을 60 fps로 녹화했다. 32.0초, 1,920프레임 가운데 1,781개에서 네 하중을 읽었다. Ego 속도 1 m/s 이상인 약 10.45초를 정렬했을 때에는 627개 중 516개(82.3%, 49.4세트/s)가 유효했다. 인접 유효 프레임에서 하중 벡터가 실제로 바뀐 것은 약 28회/s였고, 인식 누락 구간 앞뒤의 변화를 포함하면 약 32회/s였다. 최장 완전 세트 간격은 0.20초였다. 독립 수동 판독 64개 중 OCR이 채택한 59개가 모두 일치했고 5개는 불확실로 남았다. 화면 해상도, 숫자 반올림, 렌더링 및 OCR 누락이 포함된 관측값이다. 영상 PTS는 스트림 time base 1/15360으로 보존했으며, bag과의 정렬에는 캡처 시작 호스트 시각을 사용했다.

로컬 증거는 `artifacts/evaluation/mpc_live_20261209_205840/`의 `morai_official_grpc_readonly.json`, `wheel_telemetry/` 영상, `wheel_telemetry/load_ocr_proof/`의 고정 레이아웃 추출기 `extract_load.py`와 CSV·검산 시트에 있다. 이번 추출 검증 범위는 네 바퀴의 수직하중이다. 화면값은 휠 하중 이동을 추가 검산할 때 사용하고, 실시간 횡제어의 입출력은 기존 PP와 같은 경로·상태 인터페이스를 유지한다.

추가 포장 계측에서는 인코딩된 프레임의 절대 PTS를 기준으로 Ego 수신 시각과 대응시켰다. 80 km/h 다섯 주행에는 인코더가 건너뛴 입력 프레임 44개가 있어 프레임 번호만으로 대응하면 중간부터 어긋난다. 네 바퀴 모두 `Fy`와 슬립 표시가 같은 native 패킷의 반올림 숫자와 일치한 프레임은 80 km/h에서 **675/807개**, KIAPI C36의 기존 여섯 주행에서 **262/306개**였다. 화면이 열려 있던 모션 프레임을 분모로 사용했다. 정확히 대응한 영상에서 화면의 정보 지연 중앙값은 각각 **62.55·72.45 ms**였다.

같은 시각의 `Fz`, `Fx`, RPM, 서스펜션 압축량과 토크는 OCR 값으로 저장했다. 바퀴별 셀마다 판독 신뢰도와 원본을 남겼다. `Fz`의 높은 신뢰도 셀은 두 자료에서 각각 2,700·1,048개였다. 검증 자료는 분리 작업 폴더의 `pacejka_60_100_support_20261210/wheel_ocr_verified/`에 있다.

## 등가 전륜각과 바퀴별 조향각

C36의 s27–65 m에서 ROS 디버그 193틱을 Ego의 고유 시각 116개에 대응했다. 디버그에 기록한 값은 Ego의 `wheel_angle`을 도에서 라디안으로 바꾼 값이다. Ego의 각도는 과거 `/ctrl_cmd.steering`과 최대 **0.0000011°** 차이로 일치했다. s52–60 m의 25개 고유 표본에서 두 메시지의 수신 시각 차이 중앙값은 **43.13 ms**였다. 이 비교에서 `/ctrl_cmd`는 UDP 송신기 입력이고, 시간 차에는 송신과 시뮬레이터 처리·수신이 포함된다. 동일 차종과 빌드에서 조향 변화율의 비교 채점에는 이 등가 전륜각을 사용했다.

KIAPI 영상의 `Fy`와 슬립 네 행을 native 패킷에 맞춘 별도 확인에서 Ego −12.0°와 개별 전륜 FL −11.6°·FR −12.5°가 대응했다. 다른 과도 프레임에서는 Ego −14.0°에 FL −11.4°·FR −12.3°였다. 개별 바퀴각과 동적 응답을 확인할 때는 네 바퀴 화면의 `Steer`를 원본 프레임 시각과 함께 사용한다. [MORAI 상세 텔레메트리](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ui-1)

C36 같은 설정의 36 km/h 반복에서 60 fps로 다시 캡처했다. 캡처 PTS 1,993개 중 영상에 남은 1,891개의 원래 시각을 보존했다. 네 바퀴 `Fy`와 슬립이 동시에 한 Ego 시각에 일치하고 `Steer`·`Fx`·`Fz` 판독 점검을 통과한 고유 시각은 진입 14개·후반 21개였다. 두 프레임의 32개 셀을 화면과 직접 대조했다. s54.21 m의 좌·우 앞바퀴는 −12.2°·−13.4° 및 수직하중 5,567·2,490 N이었고 Ego는 −12.752°였다. 화면의 앞 두 바퀴에서 계산한 등가각과 Ego의 차는 복원 직전 6시각에서 중앙값 −0.032°, 범위 −0.115~−0.021°였다. Ego에 추가 샘플 지연을 둔 비교에서 두 구간 모두 등가각 오차가 줄지 않았다. 화면 힘을 앞바퀴각으로 회전하면 요가속도 잔차 RMS가 0.04~0.05 rad/s² 줄었다. 이 결과에 따라 조향 지연과 요 보정 설정을 유지했다. 원본 시각, 수동 점검과 그래프는 `recovery_native_pilot_030/optical_repeat60/extracted_repeat_01/`에 있다.
