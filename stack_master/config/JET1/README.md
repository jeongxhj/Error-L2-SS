# JET1 차량 설정 파라미터 안내

`stack_master/config/JET1/` 안의 설정 파일에 들어 있는 파라미터가 무엇을 뜻하고, 어떤 노드가 읽으며, 값을 어떻게 정하는지 정리한 문서다. yaml에는 값만 두고 설명은 이 문서에서 관리한다.

- **기준:** `car1` 브랜치, 커밋 `2b7ca2c` (2026-11-22). 표의 "JET1 값"은 이 시점 값이며, 실제 값은 항상 yaml이 기준이다.
- **차량 폴더 선택:** 환경변수 `RACECAR_VERSION=JET1` 또는 launch 인자 `racecar_version:=JET1`.
- **출발점:** JET1 폴더는 ETH의 `NUC5` 폴더를 복사한 것이다. 지금까지 바꾼 값은 `car_model.yaml`의 질량·치수, `vesc.yaml`의 `port`, `joy_teleop.yaml`의 축·scale뿐이고 나머지는 NUC5 값 그대로다.

표의 **상태** 열은 다음을 뜻한다.

| 상태 | 뜻 |
|---|---|
| 완료 | 이 차량에 맞게 이미 넣은 값 |
| 보정 필요 | NUC5 값 그대로이거나 가정으로 넣은 값. 이 차량에서 다시 정해야 함 |
| 튜닝 | 주행하면서 조정하는 값 |
| 유지 | 그대로 두면 되는 값 |

## 목차

1. [지금 손봐야 할 것](#1-지금-손봐야-할-것)
2. [폴더 구성](#2-폴더-구성)
3. [수정한 값이 반영되는 방식](#3-수정한-값이-반영되는-방식)
4. [car_model.yaml](#4-car_modelyaml)
5. [vesc.yaml](#5-vescyaml)
6. [joy_teleop.yaml](#6-joy_teleopyaml)
7. [imu.yaml](#7-imuyaml)
8. [static_transforms.yaml](#8-static_transformsyaml)
9. [l1_params.yaml](#9-l1_paramsyaml)
10. [pacejka, LUT](#10-pacejka-lut)
11. [파일끼리 맞춰야 하는 값](#11-파일끼리-맞춰야-하는-값)
12. [보정 순서](#12-보정-순서)

## 1. 지금 손봐야 할 것

현재 JET1 값에서 확인된 문제를 영향이 큰 순서로 적었다. 괄호 안은 해결 단계([12장](#12-보정-순서))다.

1. **조향 한계가 서보 한계와 어긋난다 (`vesc.yaml`).** `steering_max` 0.2918 rad는 서보값 1.131 × 0.2918 + 0.57 = 0.90에 해당하는데 `servo_max`가 0.85라 드라이버에서 잘린다. 그래서 +방향(ROS 관례상 좌회전)은 (0.85 - 0.57) / 1.131 = 0.248 rad(14.2°)까지만 꺾이고, -방향은 0.327 rad(18.7°)까지 꺾여 좌우가 다르다. (4, 5단계)
2. **글로벌 플래너가 이 차가 못 도는 코너를 허용한다 (`car_model.yaml`).** `min_radius_curv_m` 0.56 m와 `max_steering_angle` 0.4189 rad는 NUC5 값이다. 현재 조향 한계로 계산한 실제 최소 회전반경은 -방향 0.96 m, +방향 1.29 m다. (5단계)
3. **속도·조향 변환 게인이 NUC5 값이다 (`vesc.yaml`).** `speed_to_erpm_gain` 4800, 조향 gain 1.131, offset 0.57은 모터, 기어비, 바퀴, 서보가 다르면 맞지 않는다. 속도 게인이 틀리면 실제 속도가 명령과 다르고, 오도메트리 속도도 같은 비율로 틀린다. (5, 6단계)
4. **LUT와 타이어 모델이 NUC5 것이다 (`LUT/dubi`, `pacejka/dubi`).** 기본 제어기인 MAP은 이 LUT로 조향각을 정하고, `racecar_version:=JET1` 시뮬도 이 타이어 모델로 돈다. 다시 만들기 전까지는 LUT를 쓰지 않는 PP 모드(`ctrl_algo:=PP`)가 안전하다. (8단계)
5. **센서 위치가 NUC5 값이다 (`static_transforms.yaml`).** 파일 첫 줄 주석도 "NUC5"로 남아 있다. (2단계)
6. **`lf`, `lr`이 가정값이다 (`car_model.yaml`).** 축거의 절반(앞뒤 무게 5:5 가정)으로 넣었다. (1단계)
7. **`car_model.yaml`의 주석 두 줄이 서로 바뀌어 있다.** `wheelbase` 줄에 "가로크기 측정", `width_m` 줄에 "앞바퀴 축부터 뒷바퀴 축까지 측정"이라고 적혀 있다. 값(축거 0.325, 차폭 0.265)이 맞게 들어갔는지 한 번 확인한다.
8. **조이스틱 조향 scale이 조향 한계보다 크다 (`joy_teleop.yaml`).** scale 0.5 rad는 한계(0.29 ~ 0.33 rad)를 넘어서, 스틱을 58 ~ 65%만 밀어도 최대 조향이 된다. (5단계)
9. **자이로 바이어스를 아직 측정하지 않았다 (`imu.yaml`).** (7단계)

## 2. 폴더 구성

| 파일 | 내용 | 읽는 쪽 | 손댈 때 |
|---|---|---|---|
| `car_model.yaml` | 차량 제원 (질량, 치수, 한계) | 글로벌 플래너, PP 제어기, 휠 오도메트리, 시뮬, sysid | 차량 세팅 시 |
| `vesc.yaml` | 모터·서보 단위 변환, 안전 한계, 워치독 | `vesc_driver_node`, `ackermann_to_vesc_node`, `actuation_manager`, `vesc_to_odom_node` | 보정, 속도 제한 변경 |
| `joy_teleop.yaml` | 조이스틱 장치, 버튼·축 매핑 | `joy`, `joy_teleop` | 조이스틱이 바뀔 때 |
| `imu.yaml` | 자이로 바이어스·스케일 | `imu_to_base` | 정지 중에 odom이 돌 때 |
| `static_transforms.yaml` | 센서 장착 위치 | `static_tf_publisher` | 센서 위치를 바꿀 때 |
| `l1_params.yaml` | MAP/PP 제어기, 트레일링 게인 | `controller_manager` | 주행 튜닝 (가장 자주) |
| `pacejka/dubi/default.yaml` | 타이어 모델. `archive/0617_pacejka.yaml`을 가리키는 링크 | 시뮬, sysid | sysid가 생성 |
| `LUT/dubi/default.csv` | 횡가속도·속도 → 조향각 표. `archive/20261016_lut.csv`를 가리키는 링크 | MAP 제어기 | sysid가 생성 |
| `slam/f110_2d.lua` | 매핑용 cartographer 설정. 공용 `config/slam/base.lua`를 include | cartographer | 거의 없음 |
| `slam/f110_2d_loc.lua` | 위치추정용 설정. 공용 `base.lua`, `loc.lua`를 include하고 `MAP_BUILDER.num_background_threads = 3.0`만 덮어씀 | cartographer | 차량별로 덮어쓸 값이 있을 때 `include`와 `return` 사이에 추가 |

## 3. 수정한 값이 반영되는 방식

- **대부분의 파일은 빌드 때 `install/` 쪽으로 복사된 사본을 읽는다.** 수정 후 다시 빌드하고 노드를 재시작한다. `--symlink-install`로 빌드한 워크스페이스는 재시작만 하면 된다.
  ```shell
  colcon build --packages-select stack_master
  ```
- **예외:** `pacejka/`, `LUT/`와, 글로벌 플래너·sysid 도구가 읽는 `car_model.yaml`은 `src` 폴더 원본에서 직접 읽는다. 저장 후 재시작만 하면 된다.
- **폴더 이름:** 위 예외 경로와 맵 경로가 `<ws>/src/race_stack/stack_master`로 고정되어 있다. 저장소 이름이 달라도 `src` 아래 폴더 이름은 `race_stack`이어야 한다.
- **실행 중 조정:** `l1_params.yaml`의 제어기 값은 실행 중에 바꿔볼 수 있다. 파일에는 저장되지 않으므로 확정한 값은 yaml에 직접 적는다.
  ```shell
  ros2 param set /controller_manager m_l1 0.6
  ```
- **글로벌 경로 재생성:** `car_model.yaml`의 `m`, `width_m`, `v_max`, `min_radius_curv_m`을 바꾸면 `planner_launch.xml`로 경로를 다시 만들어야 반영된다.

## 4. car_model.yaml

차량의 물리 제원표. 사람이 직접 관리한다. **22개 키가 모두 있어야 하고, 키를 지우거나 추가하거나 중복하면 로드 단계에서 에러가 난다.**

JET1은 `pacejka/dubi`가 있어서 `sim:=true racecar_version:=JET1`로 실행하면 시뮬레이터가 이 파일의 값으로 차량을 만든다. 아래에서 "시뮬"이라고 적은 값은 그때 쓰인다.

### 기하·질량

| 키 | JET1 값 | 상태 | 의미와 쓰이는 곳 | 정하는 법 |
|---|---|---|---|---|
| `m` | 3.446 | 완료 | 총질량 [kg]. 글로벌 플래너, 시뮬, single-track 모델 | 배터리까지 실은 주행 상태로 저울 측정 |
| `lf` | 0.1625 | 보정 필요 | 무게중심 → 앞축 거리 [m]. `lf + lr`이 PP 제어기 조향식과 휠 오도메트리 각속도의 축거로 쓰임. 시뮬, single-track 모델 | 앞·뒤 축 하중 측정 (아래 예시) |
| `lr` | 0.1625 | 보정 필요 | 무게중심 → 뒷축 거리 [m]. 위와 같음 | 위와 같음 |
| `wheelbase` | 0.325 | 완료 | 축거 [m]. 대부분의 코드는 이 키 대신 `lf + lr`을 더해 씀 | 앞·뒤 바퀴축 중심 간 거리 실측. 반드시 `lf + lr` |
| `width_m` | 0.265 | 완료 | 차폭 [m]. 글로벌 플래너의 안전 폭, 시뮬 | 바퀴 바깥면 기준 전폭 실측 |
| `Iz` | 0.0627 | 유지 | 요 관성모멘트 [kg·m²]. 제자리 회전에 저항하는 정도. 시뮬, single-track 모델 | 직접 측정이 어려워 추정값 사용. m·L² 비율로 환산하면 약 0.060 |
| `h_cg` | 0.074 | 유지 | 무게중심 높이 [m]. 가감속 시 앞뒤 하중 이동 계산. 시뮬, single-track 모델 | 추정값으로 충분 |

- **`lf`/`lr` 예시:** 앞축 하중 1.65 kg, 뒤축 하중 1.796 kg이 나왔다면 `lf = 0.325 × 1.796 / 3.446 = 0.169`, `lr = 0.325 × 1.65 / 3.446 = 0.156`. 뒤가 무거울수록 `lf`가 커진다. 두 값의 합은 항상 0.325여야 한다.
- **`width_m` 예시:** 글로벌 경로가 비워두는 폭은 `width_m + 2 × safety_margin`. JET1은 0.265 + 2 × 0.25 = 0.765 m.

### 한계값

| 키 | JET1 값 | 상태 | 의미와 쓰이는 곳 | 정하는 법 |
|---|---|---|---|---|
| `a_max` | 5 | 유지 | 최대 가속 [m/s²]. 시뮬만 | 실차 한계는 `vesc.yaml`의 `max_acceleration`(현재 2.5). 시뮬과 실차를 비교할 때는 두 값의 차이를 감안 |
| `a_min` | -5 | 유지 | 최대 감속 [m/s²]. 읽는 코드 없음 | 실차 한계는 `vesc.yaml`의 `max_deceleration` |
| `v_max` | 15.0 | 유지 | 최고 속도 [m/s]. 글로벌 플래너 속도 프로파일 상한, 시뮬 | 15보다 올리지 않는다 (플래너 가속 테이블이 15 m/s까지) |
| `v_min` | -5.0 | 유지 | 최저(후진) 속도 [m/s]. 시뮬만 | 그대로 둠 |

### 액추에이터 매핑 (`C_*`)

실차의 변환은 이 값이 아니라 `vesc.yaml`이 담당한다. 키는 지우면 안 되므로 남겨 둔다.

| 키 | JET1 값 | 상태 | 의미와 쓰이는 곳 | 정하는 법 |
|---|---|---|---|---|
| `C_d`, `C_0d` | -0.87, 0.48 | 보정 필요 | 조향각 → 서보값: `servo = C_d × δ + C_0d`. sysid `steady_state_from_bag`에서 서보 토픽을 쓸 때만 읽음 | `vesc.yaml`의 조향 gain, offset과 같게. 지금은 부호부터 다름 |
| `C_v`, `C_0v` | 3550, -5 | 유지 | 속도 → erpm. 읽는 코드 없음 | 실제 값은 `vesc.yaml`의 `speed_to_erpm_gain`, `offset` |
| `C_acc`, `C_dec`, `C_R` | 8.29, 5.77, 2.03 | 유지 | 가속·감속·속도 → 모터 전류 게인. 읽는 코드 없음 | 그대로 둠 |

### 조향

| 키 | JET1 값 | 상태 | 의미와 쓰이는 곳 | 정하는 법 |
|---|---|---|---|---|
| `tau_steer` | 0.15779476 | 유지 | 서보 반응 시정수 [s]. 명령의 63%까지 따라가는 시간. 0보다 커야 로드됨 | 그대로 둠 |
| `max_steering_angle` | 0.4189 | 보정 필요 | 최대 조향각 [rad] (= 24°). 시뮬 조향 한계 | 최대 조향 보정이 출력 ([12장](#12-보정-순서) 5단계) |
| `min_radius_curv_m` | 0.56 | 보정 필요 | 최소 회전반경 [m]. 글로벌 플래너의 곡률 한계 = 1/R | `wheelbase / tan(max_steering_angle)`. 같은 보정이 출력 |
| `max_steering_velocity` | 3.2 | 유지 | 최대 조향 속도 [rad/s]. 시뮬만 | 실차 값은 `vesc.yaml`의 `max_steering_rate`(현재 2.46) |

## 5. vesc.yaml

주행 명령이 모터까지 가는 경로의 설정이 모두 들어 있다.

```
제어기 /drive ───┐
                 ├→ actuation_manager ─→ ackermann_to_vesc_node ─→ vesc_driver_node ─→ VESC
조이스틱 teleop ─┘   (한계, deadman)      (m/s·rad → erpm·서보)     (최종 clip, 워치독)
```

### 공통 (`/**`): 단위 변환

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `speed_to_erpm_gain` | 4800.0 | 보정 필요 | `erpm = gain × 속도[m/s] + offset`. 명령 변환과 오도메트리 속도 계산 양쪽에 쓰임 | `speed_to_erpm_from_bag`으로 식별 ([12장](#12-보정-순서) 6단계) |
| `speed_to_erpm_offset` | 0.0 | 유지 | 위 식의 오프셋 | 고정. gain만 식별한다 |
| `steering_angle_to_servo_gain` | 1.131 | 보정 필요 | `servo(0~1) = gain × 조향각[rad] + offset`. 부호는 서보 장착 방향 | 최대 조향 보정이 출력 |
| `steering_angle_to_servo_offset` | 0.57 | 보정 필요 | 조향각 0(직진)일 때의 서보값. 명령이 끊겼을 때 돌아가는 중앙 위치로도 쓰임 | 직진 명령에서 한쪽으로 쏠리면 조금씩(예: 0.005) 조정 |

- **속도 예시:** 3 m/s 명령 → 4800 × 3 = 14400 erpm.
- **gain 진단:** 실제 속도가 명령보다 빠르면 gain이 큰 것이므로 줄인다. 이때 오도메트리는 실제보다 느리게 읽힌다.
- **1.131의 출처:** NUC5 원본에서 예전 조향 보정 배수 1.3을 gain에 합친 값이다 (0.87 × 1.3).

### 공통 (`/**`): 드라이버 한계

`vesc_driver_node`가 VESC로 보내기 직전에 값을 이 범위로 자른다. 기본 주행은 `speed`와 `servo`만 쓴다.

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `port` | /dev/ttyACM0 | 완료 | VESC 시리얼 포트 | 다른 ACM 장치를 함께 꽂으면 번호가 바뀔 수 있음. `ls /dev/ttyACM*`로 확인 |
| `speed_min`, `speed_max` | -69000, 69000 | 유지 | 모터 속도 명령 한계 [erpm]. 현재 gain으로 ±14.375 m/s | 그대로 둠 |
| `servo_min`, `servo_max` | 0.15, 0.85 | 보정 필요 | 서보 명령 한계 (0~1) | 좌우로 끝까지 꺾이되 서보가 무리하지 않는 위치 |
| `current_min`, `current_max` | 0.0, 100.0 | 유지 | 전류 명령 한계 [A]. 기본 주행에서는 안 씀 | 그대로 둠 |
| `brake_min`, `brake_max` | -20000, 200000 | 유지 | 브레이크 전류 명령 한계. 기본 주행에서는 안 씀 | 그대로 둠 |
| `duty_cycle_min`, `duty_cycle_max` | 0.0, 0.0 | 유지 | 듀티 명령 한계. 0/0이라 사실상 비활성 | 그대로 둠 |
| `position_min`, `position_max` | 0.0, 0.0 | 유지 | 모터 위치 명령 한계. 0/0이라 사실상 비활성 | 그대로 둠 |

### `ackermann_to_vesc_node`

| 키 | JET1 값 | 상태 | 의미 |
|---|---|---|---|
| `ackermann_input_topic` | ackermann_cmd_applied | 유지 | 입력 토픽 (`actuation_manager`의 출력) |
| `motor_output_topic` | commands/motor/speed | 유지 | erpm 출력 토픽 |
| `servo_output_topic` | commands/servo/position | 유지 | 서보값 출력 토픽 |

### `actuation_manager`: 물리 단위의 안전 한계

제어기나 조이스틱이 낸 명령을 실제로 허용할 값으로 깎는 마지막 관문이다.

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `speed_min`, `speed_max` | -14.375, 14.375 | 튜닝 | 속도 명령 한계 [m/s]. 0을 포함해야 함 | 실험 최고속도를 제한하려면 `speed_max`를 낮춘다 (예: 3.0). `speed_to_erpm_gain`을 바꾸면 69000 / gain 이하로 다시 맞춤 |
| `max_acceleration` | 2.5 | 튜닝 | 속도 명령이 올라가는 최대 기울기 [m/s²] | 가속을 부드럽게 하려면 낮춘다 |
| `max_deceleration` | 2.5 | 튜닝 | 속도 명령이 내려가는 최대 기울기 [m/s²] | 감속을 부드럽게 하려면 낮춘다 |
| `steering_min`, `steering_max` | -0.3271, 0.2918 | 보정 필요 | 조향 명령 한계 [rad]. 0을 포함해야 함 | 최대 조향 보정이 출력 |
| `max_steering_rate` | 2.4615 | 유지 | 조향 명령 최대 변화율 [rad/s] | 그대로 둠 |
| `output_rate` | 75.0 | 유지 | 최종 명령 발행 주기 [Hz] | 그대로 둠 |
| `command_timeout` | 0.2 | 유지 | 자율(`/drive`) 또는 수동 명령이 이 시간[s] 넘게 안 오면 무효 | 그대로 둠 |
| `joy_timeout` | 0.2 | 유지 | `/joy`가 이 시간[s] 넘게 안 오면 구동 차단 | 그대로 둠 |
| `human_deadman_button` | 4 | 완료 | 수동 주행 허가 버튼 번호 | `joy_teleop.yaml`의 `deadman_buttons`와 같게 |
| `autonomous_deadman_button` | 5 | 완료 | 자율 주행 허가 버튼 번호 | 수동 버튼과 달라야 함 |

- **가속 예시:** `max_acceleration: 2.5`이면 0 → 3 m/s 명령이 1.2초에 걸쳐 올라간다.
- **deadman 동작:** 자율 주행 명령은 자율 버튼(5번)을 누르고 있는 동안에만 모터로 전달된다. 두 버튼을 다 누르면 수동이 우선이다. 버튼을 놓거나 조이스틱 연결이 끊기면 속도는 즉시 0이 되고 조향은 중앙으로 돌아간다.

### `vesc_driver_node`

| 키 | JET1 값 | 상태 | 의미 |
|---|---|---|---|
| `command_timeout` | 0.2 | 유지 | 드라이버 단 워치독 [s]. 속도·서보 명령이 끊기면 0 erpm, 서보는 중앙(`steering_angle_to_servo_offset`)으로 |
| `imu_poll_period` | 0.005 | 유지 | VESC 내장 IMU를 읽는 주기 [s] (= 200 Hz) |

### `vesc_to_odom_node`

| 키 | JET1 값 | 상태 | 의미 |
|---|---|---|---|
| `odom_frame` | odom | 유지 | 오도메트리 기준 프레임 이름 |
| `base_frame` | base_link | 유지 | 차량 프레임 이름 |
| `publish_tf` | false | 유지 | odom → base_link TF 발행 여부. EKF가 발행하므로 false 유지 |
| `use_servo_cmd_to_calc_angular_velocity` | true | 유지 | 각속도를 `v × tan(δ) / 축거`로 계산. δ는 서보 명령에서 역산하고 축거는 `car_model.yaml`의 `lf + lr` |

## 6. joy_teleop.yaml

### `joy`: 조이스틱 드라이버

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `dev` | /dev/input/js0 | 유지 | 조이스틱 장치 경로 | `ls /dev/input/js*`로 확인 |
| `deadzone` | 0.01 | 유지 | 이 값보다 작은 스틱 입력은 0으로 처리 | 스틱을 놓아도 차가 움직이면 키운다 |
| `autorepeat_rate` | 20.0 | 유지 | 입력 변화가 없어도 `/joy`를 재발행하는 주기 [Hz] | `joy_timeout`(0.2 s)보다 충분히 빨라야 함. 0이면 버튼을 누른 채 가만히 있을 때 구동이 끊길 수 있음 |
| `coalesce_interval` | 0.01 | 유지 | 이 시간[s] 안의 입력 이벤트를 한 메시지로 묶음 | 그대로 둠 |

### `joy_teleop`: 스틱 → 주행 명령

명령 값은 `스틱값(-1~1) × scale + offset`으로 계산된다.

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `default` | scale 0.0 | 유지 | 버튼 없이 항상 나가는 기본 명령. 속도 0, 조향 0 | 그대로 둠 |
| `human_control.deadman_buttons` | [4] | 완료 | 이 버튼을 누른 동안만 수동 명령 발행 | `vesc.yaml`의 `human_deadman_button`과 같게 |
| `human_control.axis_mappings.drive-speed.axis` | 1 | 완료 | 속도에 쓰는 스틱 축 번호 | `ros2 topic echo /joy`로 확인 |
| `human_control.axis_mappings.drive-speed.scale` | 1.0 | 튜닝 | 스틱 끝에서의 속도 [m/s]. 수동 최고속도 | 익숙해지면 올린다 |
| `human_control.axis_mappings.drive-steering_angle.axis` | 2 | 완료 | 조향에 쓰는 스틱 축 번호 | 위와 같음 |
| `human_control.axis_mappings.drive-steering_angle.scale` | 0.5 | 보정 필요 | 스틱 끝에서의 조향각 [rad]. 지금은 조향 한계보다 큼 | 최대 조향 보정이 출력 |
| `type`, `interface_type`, `topic_name` | topic, AckermannDriveStamped, teleop | 유지 | 발행 방식, 메시지 형식, 토픽 이름 | 그대로 둠 |

## 7. imu.yaml

`imu_to_base` 노드가 VESC IMU 값을 base_link 기준으로 돌리기 전에 적용하는 보정값이다. 계산은 `(원시 각속도 - gyro_bias) × gyro_scale`.

| 키 | JET1 값 | 상태 | 의미 | 정하는 법 |
|---|---|---|---|---|
| `gyro_bias` | [0.0, 0.0, 0.0] | 보정 필요 | 정지 상태에서 자이로가 내는 값 [x, y, z] [rad/s]. IMU 자체 좌표계 기준 | 차를 바닥에 두고 모터를 끈 채 30 ~ 60초 녹화 후 `python3 state_estimation/scripts/imu_bias.py <bag>` |
| `gyro_scale` | 1.0 | 유지 | 자이로 눈금 보정 배수 | 한 방향으로 5바퀴 이상 주행한 bag으로 `python3 state_estimation/scripts/imu_scale.py <bag> --car JET1`. 바이어스를 먼저 측정 |

바이어스는 온도에 따라 변하므로, 정지 중에 odom 프레임이 돌기 시작하면 다시 측정한다.

## 8. static_transforms.yaml

센서가 `base_link` 기준으로 어디에 달려 있는지 적는다. `base_link`는 뒷축 중심의 지면 높이이고, x는 앞, y는 왼쪽, z는 위다.

| 항목 | 의미 |
|---|---|
| `parent`, `child` | 부모 프레임과 자식 프레임 이름 |
| `xyz` | 부모 기준 위치 [m] |
| `rpy` | 부모 기준 회전 (roll, pitch, yaw) [rad]. 대신 `quat: [x, y, z, w]`도 가능 |

JET1 값 (모두 NUC5 값 그대로, 보정 필요):

| child | xyz | rpy | 풀이 |
|---|---|---|---|
| `laser` | [0.27, 0.0, 0.11] | [0, 0, 0] | 뒷축에서 앞으로 27 cm, 높이 11 cm |
| `imu` | [0.07, 0.0, 0.05] | [0, 0, 1.5707963] | 앞으로 7 cm, 높이 5 cm, 90° 돌려서 장착 |

줄자로 재서 고친다. LiDAR의 x가 틀리면 차량 위치 추정이 그만큼 앞뒤로 어긋난다. `imu`는 VESC 보드의 위치와 방향이다.

## 9. l1_params.yaml

MAP, PP 제어기와 트레일링(앞차 추종) 제어기의 값이다. MAP은 필요한 횡가속도를 LUT로 조향각으로 바꾸고, PP는 기하학 식으로 조향각을 계산한다. 나머지 구조는 같다. 값은 모두 NUC5에서 튜닝된 것이라 이 차량에서 다시 튜닝해야 한다.

### 횡방향 (조향)

| 키 | JET1 값 | 상태 | 의미 | 튜닝 방향 |
|---|---|---|---|---|
| `m_l1` | 0.55 | 튜닝 | 전방 주시 거리 `L1 = q_l1 + m_l1 × 속도`의 기울기 | 키우면 부드럽지만 코너 안쪽을 자르고, 줄이면 경로에 붙지만 좌우로 흔들림 |
| `q_l1` | -0.03 | 튜닝 | 위 식의 절편 [m] | 위와 같음 |
| `t_clip_min` | 0.9 | 튜닝 | L1 거리 하한 [m] | 저속에서 흔들리면 키운다 |
| `t_clip_max` | 5 | 유지 | L1 거리 상한 [m] | 그대로 둠 |
| `speed_lookahead_for_steer` | 0.0 | 유지 | 조향 계산에 쓸 속도를 몇 초 앞 지점의 목표 속도로 볼지 [s] | 최대 0.2. 키우면 랩타임은 줄지만 코너를 더 자름 |
| `acc_scaler_for_steer` | 1.2 | 튜닝 | 종가속도가 +1 m/s² 이상일 때 조향각에 곱하는 배수 | 가속 중 바깥으로 밀리면 키운다 |
| `dec_scaler_for_steer` | 0.9 | 튜닝 | 종가속도가 -1 m/s² 이하일 때 조향각에 곱하는 배수 | 감속 중 안쪽으로 말리면 줄인다 |
| `start_scale_speed` | 7.0 | 유지 | 고속 조향 축소가 시작되는 속도 [m/s] | 7 m/s 미만 주행에서는 영향 없음 |
| `end_scale_speed` | 8.0 | 유지 | 고속 조향 축소가 최대가 되는 속도 [m/s] | 위와 같음 |
| `downscale_factor` | 0.2 | 유지 | 최대 축소 비율. 0.2면 조향 × 0.8 | 위와 같음 |

**L1 거리 예시 (JET1 값):**

| 속도 [m/s] | 식의 값 [m] | 실제 적용 [m] |
|---|---|---|
| 1 | 0.52 | 0.9 (하한) |
| 2 | 1.07 | 1.07 |
| 3 | 1.62 | 1.62 |
| 5 | 2.72 | 2.72 |
| 10 | 5.47 | 5 (상한) |

약 1.69 m/s 이하에서는 항상 하한 0.9 m가 적용된다.

### 종방향 (속도)

| 키 | JET1 값 | 상태 | 의미 | 튜닝 방향 |
|---|---|---|---|---|
| `speed_lookahead` | 0.25 | 튜닝 | 목표 속도를 현재 위치가 아니라 이 시간[s] 뒤 예상 위치에서 읽음. 구동 지연 보상 | 코너 진입 감속이 늦으면 키운다 |
| `lat_err_coeff` | 1 | 유지 | 경로에서 벗어났을 때 감속하는 정도 (0~1). 0은 감속 없음. 곡률이 큰 구간에서만 작동 | 그대로 둠 |

### 트레일링 (앞차 추종)

속도 명령은 `앞차 속도 - P × (목표 간격 - 실제 간격) - I × 간격오차 적분 - D × (내 속도 - 앞차 속도)`이고, 0과 경로 목표 속도 사이로 제한된다.

| 키 | JET1 값 | 상태 | 의미 |
|---|---|---|---|
| `trailing_gap` | 1.5 | 튜닝 | 목표 간격. `trailing_mode`에 따라 [m] 또는 [s] |
| `trailing_p_gain` | 1 | 튜닝 | 간격 오차에 대한 P 게인 |
| `trailing_i_gain` | 0.000 | 튜닝 | 간격 오차 적분에 대한 I 게인 |
| `trailing_d_gain` | 0.2 | 튜닝 | 속도 차에 대한 D 게인 |
| `blind_trailing_speed` | 1.5 | 튜닝 | 앞차가 안 보이고 간격이 목표보다 클 때 유지하는 최소 속도 [m/s] |
| `prioritize_dyn` | True | 유지 | 동적 장애물이 있으면 정적 장애물보다 우선 |
| `trailing_mode` | True | 유지 | True는 거리 간격, False는 시간 간격. MAP/PP는 읽지 않음 |
| `allow_accel_trailing` | False | 유지 | 간격을 좁히려 경로 속도보다 빠르게 가는 것을 허용. 현재 이 값을 쓰는 제어기 코드는 없음 |

### 현재 읽는 코드가 없는 키

`vel_accel_mode`, `vel_ctr_p_gain`, `vel_ctr_i_gain`, `vel_ctr_d_gain`. 값을 바꿔도 동작은 변하지 않는다.

## 10. pacejka, LUT

둘 다 sysid가 만드는 파일이라 손으로 고치지 않는다. 새 결과는 `archive/`에 날짜 이름으로 저장되고 `default.*` 링크가 새 파일을 가리키도록 바뀐다. 폴더 이름 `dubi`는 바닥 이름이고, launch 인자 `floor`(기본값 `dubi`)로 고른다.

### `pacejka/dubi/default.yaml`

타이어가 미끄러진 각도(슬립각 α)에서 내는 횡력을 나타내는 식의 계수다.

```
횡력 = friction_coeff × 수직하중 × D × sin(C × atan(B×α - E × (B×α - atan(B×α))))
```

| 키 | JET1 값 (앞 / 뒤) | 의미 |
|---|---|---|
| `Bf`, `Br` | 7.1084 / 4.9599 | 강성 계수. 작은 슬립각에서 횡력이 얼마나 빨리 커지는지 |
| `Cf`, `Cr` | 0.683 / 1.5278 | 형상 계수. 곡선의 전체 모양 |
| `Df`, `Dr` | 2.0 / 1.1269 | 최댓값 계수. 낼 수 있는 최대 횡력 |
| `Ef`, `Er` | 0.445 / 1.1 | 곡률 계수. 최댓값 부근의 모양 |
| `friction_coeff` | 1.0 | 마찰 계수 |
| `floor` | dubi | 식별한 바닥 이름 |

지금 값은 NUC5의 타이어다. `archive/`에는 `0617_pacejka.yaml`(현재 default)과 `20260914_pacejka.yaml` 두 개가 있다.

### `LUT/dubi/default.csv`

위 타이어 모델로 미리 계산해 둔 표다. MAP 제어기가 "이 속도에서 이 횡가속도를 내려면 조향각이 얼마인가"를 여기서 찾는다. 타이어 파일을 손으로 고쳤다면 아래로 다시 만든다.

```shell
ros2 run lateral_sysid_ros generate_lut --car JET1 --floor dubi
```

## 11. 파일끼리 맞춰야 하는 값

| 맞춰야 하는 값 | 조건 | JET1 현재 |
|---|---|---|
| `car_model.yaml`의 `wheelbase` | = `lf + lr` | 맞음 (0.325) |
| `actuation_manager`의 `speed_min`, `speed_max` | erpm 한계를 `(erpm - offset) / gain`으로 환산한 범위 안 | 맞음 (±14.375) |
| `car_model.yaml`의 `min_radius_curv_m` | = `wheelbase / tan(max_steering_angle)` | 안 맞음 (0.56, 식대로면 0.73) |
| 조향 한계에 해당하는 서보값 `gain × 조향각 + offset` | `servo_min` ~ `servo_max` 안 | 안 맞음 (`steering_max` → 0.90 > 0.85) |
| `car_model.yaml`의 `max_steering_angle` | 실제 조향 한계와 같은 수준 | 안 맞음 (0.4189, 실제 0.25 ~ 0.33) |
| `joy_teleop.yaml`의 조향 `scale` | 스틱 끝이 최대 조향각에 닿는 값 | 안 맞음 (0.5) |
| `car_model.yaml`의 `C_d`, `C_0d` | = `vesc.yaml`의 조향 gain, offset | 안 맞음 |
| `joy_teleop.yaml`의 `deadman_buttons` | = `vesc.yaml`의 `human_deadman_button` | 맞음 (4) |
| `human_deadman_button`과 `autonomous_deadman_button` | 서로 다른 번호 | 맞음 (4, 5) |

위의 세 가지는 `stack_master/test/test_configs.py`가 검사한다. 나머지는 직접 확인해야 한다.

## 12. Parameter Calibration

반드시 이 순서대로 진행한다.

1. **차량 외관 실측** → `car_model.yaml`. `m`, `wheelbase`, `width_m`은 완료. 앞·뒤 축 하중을 재서 `lf`, `lr`을 채운다.
2. **센서 위치 실측** → `static_transforms.yaml`
3. **조이스틱 확인** → `joy_teleop.yaml`. 축·버튼 번호는 완료.
4. **서보 범위** → `vesc.yaml`. 바퀴를 띄운 상태에서 직진 위치(`steering_angle_to_servo_offset`)와, 좌우로 끝까지 꺾이되 서보가 무리하지 않는 위치(`servo_min`, `servo_max`)를 찾는다. 스틱 끝에서 그 위치까지 닿도록 필요하면 `steering_min`, `steering_max`를 임시로 넓힌다.
5. **최대 조향 보정.** `base_system`을 켜고 아래처럼 녹화하면서, 약 0.5 m/s로 한쪽 끝까지 꺾어 원을 몇 바퀴, 반대쪽으로 몇 바퀴 돈다.
   ```shell
   ros2 bag record /car_state/pose /imu
   ros2 run lateral_sysid_ros max_steering_from_bag <bag> --car JET1
   ```
   출력값을 옮길 곳:
   - `car_model.yaml`: `max_steering_angle`, `min_radius_curv_m`
   - `vesc.yaml`: `steering_angle_to_servo_gain`, `steering_angle_to_servo_offset`, `steering_min`, `steering_max`
   - `joy_teleop.yaml`: 조향 `scale`
6. **속도 보정.** 아래처럼 녹화하면서 0.5 ~ 1.5 m/s로 30초 이상 직진 위주로 일정하게 주행한다. 출력된 `speed_to_erpm_gain`을 `vesc.yaml`에 옮기고 `speed_min`, `speed_max`를 다시 맞춘다.
   ```shell
   ros2 bag record /car_state/pose /sensors/core
   ros2 run lateral_sysid_ros speed_to_erpm_from_bag <bag> --car JET1
   ```
7. **자이로 바이어스** → `imu.yaml` ([7장](#7-imuyaml))
8. **타이어·LUT 식별.** `base_system`과 제어기(PP 권장)를 켠 뒤 아래를 실행하고 1 m/s 이상으로 약 50초 주행한다. 학습이 끝나면 `pacejka/dubi`와 `LUT/dubi`에 새 파일이 생긴다. torch가 필요하다.
   ```shell
   ros2 launch lateral_sysid_ros on_track_sysid_launch.xml
   ```
9. **주행 튜닝** → `l1_params.yaml` ([9장](#9-l1_paramsyaml))

5, 6단계의 `/car_state/pose`는 위치추정 결과(map → base_link)다. 맵을 만든 뒤 `base_system`으로 위치추정이 되는 상태에서 녹화한다.
