# 차량 제원과 바퀴 텔레메트리 취득

## 필요한 값과 얻는 순서

| 파라미터 | 필요한 단계 | 우선 취득원 | 검증 또는 차선책 |
| --- | --- | --- | --- |
| 실차 모델 ID, 휠베이스 `L`, 실제 전륜각 범위, 외형·트레드 | 키네마틱·다이나믹 공통 | MORAI 빌드/차량명과 시나리오 `egoVehicle.DataID`, 같은 버전의 차량 목록, `/Service_MoraiVehicleSpec` 또는 raw UDP Ego 제원 | 저속 좌우 원선회의 각도·곡률로 교차검증. planning footprint는 별도 보존 |
| 명령→실제 `δ` 변환, 중립·포화, 조향 속도·지연·시정수 | 공통 | `/ctrl_cmd.steering`, UDP 실제 송신, `/Ego_topic.wheel_angle` | 좌우 전륜 화면 각도와 저속 회전 반경. 지연은 단계 입력의 양쪽 시간축으로 확인 |
| 질량 `m`, CG→앞축 `l_f`·CG→뒤축 `l_r` | 다이나믹 | Dynamics 설정/JSON의 Mass·Center of Mass | 평지 정지 4륜 수직하중 `F_z`로 역산. 좌표 원점과 실제 실험 차량을 대조 |
| 전·후축 코너링 강성 `C_f,C_r` [N/rad] | 다이나믹 | 이동 중 `/Ego_topic`의 바퀴별 횡력·슬립각; 강성 필드를 교차검증에 사용 | 작은 슬립의 양방향 주행에서 힘 기울기, 차체 응답 동시 검증 |
| 요 관성 `I_z` [kg·m²] | 다이나믹 | 같은 차량의 명시적 물리 파라미터, 확인 가능 시 | 실제 전륜각과 yaw 과도응답으로 유효 값을 식별. 관측이 부족하면 범위와 민감도를 보고 |
| 노면 마찰, 경사·뱅크, `h_CG` | 조건 기록 및 확장 모델 | 맵 평면/노면 설정, Dynamics JSON, 바퀴 텔레메트리 | 기본 평면 모델은 검증한 마찰·횡가속도 범위에 적용. 하중 이동 검증에서 높이 필요 |

`configs/vehicle/ioniq5.yaml`에는 예시로 `2023_Hyundai_ioniq5`, `L=3.000 m`, 최대 전륜각 40°, 타이어 반경 0.3705 m가 있다. MORAI 26.R1 차량 목록에도 해당 Ioniq5의 휠베이스와 전륜각이 3.0 m와 40°로 기재돼 있다. 실제 실행 차량과 steering 설정을 확인해 별도 실험 파라미터 표를 만든다. Vehicle Spec 서비스의 사용 가능 여부는 `rosservice list`와 `rosservice type /Service_MoraiVehicleSpec`으로 확인한다. 개발 연결의 raw UDP로 제원을 확인할 경우 기존 NIC의 짧은 패킷 캡처에서 Ego 채널의 길이·시각·휠베이스·오버행·roll/pitch를 확인한다. [프로젝트 제원 YAML](../../../configs/vehicle/ioniq5.yaml) · [MORAI 차량 목록](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/vehicle-specification) · [제원 요청 API](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ros-2) · [UDP 구조](../../../base_ws/src/sensor_interface/src/morai_ego_udp_receiver.cpp#L24-L53)

Advanced Vehicle Dynamics가 있으면 Mass, COM, Max Steer Angle, 조향 Movement Rate를 기록하고 `SaveFile/DynamicsSet/<차량>/` 아래에 저장되는 JSON을 확인한다. 문서의 `Inertia Bias`는 언더스티어 성향 설정이다. [Dynamics Settings와 JSON](https://help-morai-sim.scrollhelp.site/morai-advanced-vehicle-dynamics-add-on-kr/dynamics-settings)

현재 Linux MolitComp03 창은 `Add More Details`가 열린 상태였다. 창에 입력하지 않고 캡처한 주행 중 한 프레임에서 전방 속도 36.28 km/h, 전륜 등가 표시 0.39°, 핸들 표시 4.43°, FL/FR/RL/RR 하중 4,038/4,320/5,188/5,247 N을 읽었다. 이는 화면 취득 가능성을 확인한 표본이다. 정적 CG에는 아래의 평지 정차 표본을 사용한다. 현재 빌드의 Dynamics Edit Mode 활성화와 Fz 내보내기는 미확인이다.

## `Add More Details`를 직접 봐야 하는 범위

1. **횡력, 슬립각, 코너링 강성은 우선 bag으로 수집한다.** 동일 시각의 화면 몇 프레임을 대조해 단위·바퀴 순서·부호·필드 의미를 확인한다. UI 문서상 0속도에서는 코너링 강성이 표시되지 않으며 AV-MORAI Built-In에서는 상세 토글이 비활성화된다. [MORAI 차량 정보 UI](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/24.R2/ui-1)
2. **수직하중은 파일과 API를 먼저 확인한다.** 현재 Ego UDP/ROS와 공개 ROS2 wheel 메시지에서 `Load (N)` 필드는 확인되지 않았다. 스크린샷에 보이는 per-wheel μ, rpm, steer, suspension compression, torque, 종방향 force도 현재 패킷에서 빠져 있다. 해당 빌드의 Network Settings·Dynamics export·SDK에서 per-wheel **normal load**와 시각을 담은 예제 한 건을 먼저 찾는다. Scenario JSON의 `contactDepth`와 `lastTireForce.x/y`는 저장 예가 있다. Sensor Save·Re-Sim·Scenario Runner CSV는 출력 schema에서 `F_z`와 물리 프레임 시각을 확인한 경우에만 취득원으로 채택한다. [기존 scenario 저장 예](../../../configs/scenario/start_pos.json#L43-L88) · [MORAI Scenario Runner 로그](https://help-morai-sim-en.scrollhelp.site/morai-scenario-runner-en/checking-the-simulation-results)
3. **하중이 화면에만 있으면 녹화한다.** 현재처럼 Linux에서 실행하면 `wmctrl -lp`로 `Simulator` 창 ID를 찾고 `xwd -silent -id <창 ID>`로 해당 창을 포커스 변경 없이 읽을 수 있다. 전용 계측에서 UI를 연 상태로 해상도와 글자 크기를 고정한다. 정차 시험은 짧은 원본 영상 또는 시각이 있는 연속 스크린샷이면 충분하다. 시간에 따라 변하는 값도 볼 경우 60 fps 이상 원본과 frame PTS를 보존하고, 실제 UI 갱신률을 따로 측정한다. bag과 같은 run ID를 쓰고 시뮬레이터 tick/공통 타임코드를 우선 사용한다. 그 표시가 없으면 화면과 bag 양쪽에서 보이는 정차 상태의 조향을 여러 번 바꿔 시각 오프셋과 드리프트를 추정한다.
4. **프레임에서 숫자를 추출하고 검수한다.** FL/FR/RL/RR의 ROI를 고정해 OCR하고 프레임 시각, 바퀴, 원문, 숫자, OCR 신뢰도를 함께 남긴다. 프레임 중복과 화면 값의 유효 갱신을 구분하고 음수·소수점·단위·바퀴 순서를 사람이 첫/말 프레임 및 표본에서 확인한다. 정적 하중은 안정 구간의 네 바퀴 동시값을 수동 전사해 교차검증한다. OCR에서 누락된 값은 결측으로 표시한다. 영상의 시간 오차나 UI 갱신률이 조향 응답 식별에 비해 거칠면 영상은 정적 하중 및 시각 비교 자료로 쓴다.

권장 보존 단위는 `run_manifest + rosbag + camera_original + wheel_samples`다. `wheel_samples`에는 `frame_pts, aligned_time, wheel_id, field, value, unit, source, quality`를 기록한다. 송수신 시각과 영상 시간 정렬 오차를 따로 보고하면 주기 차이를 지연으로 잘못 추정하는 일을 줄일 수 있다.

## 4륜 하중으로 CG를 구하는 실험

평지에서 정지한 차량의 접지면 수직하중을 `F_z`라 두고, 앞축 합 `F_zf`, 뒤축 합 `F_zr`를 구한다. 힘과 피치 모멘트 평형에서 다음 관계가 성립한다.

```text
F_zf = F_zFL + F_zFR      F_zr = F_zRL + F_zRR
W = F_zf + F_zr          m = W / g
l_f = L × F_zr / W       l_r = L × F_zf / W       L = l_f + l_r
```

첨부 화면의 읽기값은 FL 4,046 N, FR 4,061 N, RL 5,273 N, RR 5,316 N이다. 전축 8,107 N, 후축 10,589 N이므로 전후 배분은 43.36%와 56.64%다. **평지·정지이고 `Load`가 수직하중이라는 가정**에서 질량은 약 1,906 kg, `L=3.000 m`이면 `l_f≈1.699 m`, `l_r≈1.301 m`다. 이 숫자는 화면 한 장으로 계산을 보여준 예시다.

| 순서 | 취득 기준과 결과물 |
| --- | --- |
| 위치 선정 | 평탄 후보 3곳 이상에서 도로 표면의 종경사·횡경사를 직접 확인한다. 차량 pitch/roll에는 서스펜션과 차고 편차가 섞이므로 노면 기울기의 보조 지표로 쓴다. 네 바퀴가 같은 표면에 접지한 곳을 택한다. |
| 정지 반복 | 같은 차량과 하중, 중립 조향, 같은 브레이크 조건에서 지점마다 서로 반대 방향으로 3회씩. 정착 3초 이상 뒤 속도·선가속도·yaw rate가 안정된 창에서 하중을 채집한다. 출발·제동·턱 통과 직후는 제외하고 거부 사유를 기록한다. |
| 산출 | 정지 창별 중앙값을 구하고 지점과 방향별로 질량·축하중비·`l_f,l_r`를 비교한다. 초기 재현성 판단은 총하중의 지점별 차이 2% 이내, 전축 비율 차이 1%p 이내를 제안한다. 벗어나면 경사, 접지, 차고, 값 의미를 확인하고 반복한다. |
| 경사 검증 | 차가 위쪽을 향한 순수 종경사 `θ`에서 단순한 강체 정지 조건이면 `F_zf / (F_zf + F_zr) = l_r/L − (h_CG/L)tan θ`. 같은 지점에서 반대 방향을 보면 편향 방향을 판별할 수 있다. 여러 임의 경사 결과를 섞는 대신 수평 구간으로 추정하고 경사 구간은 별도 검증한다. |

평지 4륜 하중은 종방향 CG와 질량을 확인하는 데 충분하다. 횡방향 CG는 실제 네 접점의 좌표와 하중 모멘트로 별도 추정한다. 높이 `h_CG`는 평지 정적 평형에서 식별되지 않으므로 설정값이나 알려진 경사의 독립 실험이 필요하다.

## 조향, 타이어, 관성 식별 주행

| 실험 | 방법 | 결과 해석 |
| --- | --- | --- |
| 저속 직진과 정속 원주행 | 직진 중립과 좌우 작은 조향을 반복한 뒤 넓은 평탄 코스에서 조향각을 계단식으로 올린다. `δ_eq≈atan(Lκ)`를 pose에서 계산해 Ego wheel angle과 대조한다. | 부호, 중립 편향, 좌우별 gain과 포화, 수렴각을 확인한다. 화면에서 좌전륜/우전륜이 서로 다른 값은 Ackermann/toe와 개별 기준을 포함할 수 있으므로 등가각을 곡률로 검증한다. |
| 실제 조향 응답 | 직선 및 저·중속에서 양·음 step을 반복하고 작은 multisine/chirp를 넣는다. 명령, 송신, 실제 wheel angle, yaw rate를 정렬해 정적 gain, pure delay `T_d`, 1차 `τ`, 각속도 제한을 순서대로 추정한다. | 입력부터 각도까지와 각도부터 차체 응답까지를 나눠 본다. 보수적으로 받은 샘플 주기 수준의 시간 분해능을 보고한다. `τ`와 `T_d`를 구분할 신호가 부족하면 관측 범위만 제시한다. |
| 선형 코너링 구간 | 작은 조향의 좌·우 원주행과 완만한 슬라럼으로 여러 정상 하중/속도 구간을 확보한다. 각 바퀴의 `F_y ≈ C_α α`를 zero offset을 점검한 뒤 적합한다. | 측정 slip의 부호는 힘과 좌·우 회전을 맞춰 본다. 기존 bag에는 slip 값이 양수로만 나타나는 경향이 있어 필요하면 각 바퀴 위치·body twist·전륜 실제각으로 signed slip을 재구성한다. 단위 변환은 `N/deg × 180/π → N/rad`. 앞좌+앞우, 뒤좌+뒤우를 한 번만 합한다. |
| 요 관성 검증 | `m,l_f,l_r`를 고정하고 좌우 step 또는 작은 조향 다중주파수의 과도 구간에서 `r(t),v_y(t),a_y(t)`를 적합한다. wheel force 모멘트를 쓸 때는 축·부호·타이어 조향 투영, 트레드 방향의 종력 모멘트를 점검한다. | 원주행의 정상상태만으로는 `I_z`를 분리하기 어렵다. 노이즈가 큰 `dr/dt`의 직접 회귀보다 yaw 모멘트 적분 또는 time-domain rollout을 우선한다. 타이어 강성·조향 지연과 관성 사이 상관 및 held-out 오차를 함께 보고한다. |

큰 슬립, 강한 가감속, 경사·뱅크, 마찰 급변은 선형 `C_f,C_r` 식별 표본에서 제외하고 검증 조건으로 표시한다. 타이어 프레임 힘을 차체로 회전할 때 큰 조향에서는 `cos δ`와 종력 항이 중요하다. 작은 각도에서도 바퀴 힘과 차체 IMU를 비교할 때 CG 레버암과 중력 성분을 확인한다. `I_z≈m_front l_f² + m_rear l_r²`는 필요할 경우 초기 관성 prior로 쓰고 식별 결과는 출처·허용범위와 함께 따로 기록한다. [Autoware 동역학 모델 코드](https://github.com/autowarefoundation/autoware_universe/blob/main/control/autoware_mpc_lateral_controller/src/vehicle_model/vehicle_model_bicycle_dynamics.cpp#L18-L30)
