# 🤖 Tetra Wheel Driver (`tetra_wheel_driver`)

## 📖 개요
`tetra_wheel_driver` 패키지는 TETRA 로봇의 차륜 모터 구동 및 주행 제어 기능을 제공합니다. 이 패키지는 로봇의 이동 명령 수신, 오도메트리 연산 및 모터 상태/센서 데이터를 처리합니다.

## 의존성
- ament_cmake
- rclcpp
- std_msgs
- geometry_msgs
- nav_msgs
- sensor_msgs
- tf2
- tf2_ros
- interfaces
- tetra_serial (같은 레포의 RS232 공용 패키지)

## 설치 및 빌드 방법
1. 워크스페이스 루트에서 다음 명령어를 실행합니다:
   ```bash
   colcon build --symlink-install --packages-select tetra_wheel_driver
   ```

## 주요 파일 설명
RS232 포트 설정과 패킷 읽기·쓰기는 `tetra_serial` 패키지(`tetra_serial/rs232*.h`)를 씁니다.

### src/
- **`drive_module.c`**: 로봇의 구동 모듈 구현.
- **`dssp_rs232_drive_module.c`**: RS232 기반 구동 모듈 구현.
- **`tetra_wheel_driver.cpp`**: ROS2 노드의 메인 파일로, 로봇의 주행 동작을 제어합니다. 주요 기능:
  - `/cmd_vel_nav2`(Nav2 최종 출력), `/cmd_vel_manual`(웹 조그) 토픽을 구독하여 로봇의 속도를 제어.
  - `/odom` 토픽을 퍼블리시하여 로봇의 위치와 자세 정보를 제공합니다.
  - 다양한 서비스(`ParameterRead`, `ParameterWrite`, `SetMoveMode` 등)를 통해 로봇의 설정 및 동작을 제어.

### launch/
- **`tetra_wheel_driver_launch.xml`**: XML 형식의 Launch 파일.
- **`tetra_wheel_driver.launch.py`**: Python 형식의 Launch 파일로, ROS2 노드를 실행합니다.

## 파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `port` | `/dev/ttyS0` | 구동 보드 시리얼 포트 |
| `robot_model` | `m` | 바퀴 반지름·간격을 고른다 (`m`, `h`, `edu`, `mh`, `s`, `sm`). **bringup 에서 꼭 넘겨야 합니다** |
| `wheel_radius`, `wheel_distance`, `tread_width` | 0 (모델 값 사용) | 0 보다 크면 모델 값 대신 사용. 실제로 효과가 있는 것은 `wheel_distance`(회전 명령을 좌우 바퀴 속도로 나눌 때)뿐입니다. `wheel_radius` 는 계산에서 약분되고 `tread_width` 는 쓰지 않습니다. 오도메트리는 보드가 계산하므로 셋 다 영향이 없습니다 |
| `ekf_option` | `false` | (예전 이름 `m_bEKF_option` 도 읽지만 경고) `true` 면 odom→base_footprint TF 를 내보내지 않음 (EKF 가 담당) |
| `cmd_vel_timeout` | 0.5 | 이 시간(초) 동안 속도 명령이 없으면 정지. 0 이하면 끔 |
| `max_linear_velocity` | 2.0 | 선속도 상한 (m/s) |
| `max_angular_velocity` | 2.0 | 각속도 상한 (rad/s). 조이스틱 배율도 이 값까지만 올라갑니다 |
| `bumper_stop` | true | 진행 방향 범퍼가 눌리면 그쪽 명령을 막습니다 (아래 "안전 동작"). 실행 중에도 바꿀 수 있습니다 |
| `joy_deadman_button` | -1 | 0 이상이면 조이스틱은 이 버튼을 누르고 있을 때만 움직입니다. -1 은 끔 (컨트롤러 버튼 배치가 정해져 있지 않아 기본은 끔)  (Logitech 프로파일만. DualSense 는 늘 L1) |
| `joy_profile` | `logitech` | 조이스틱 종류. `logitech`(joy_node, 예전 배치) \| `dualsense`(PS5, game_controller_node, L1 데드맨). 브링업 인자 `joy_profile` 로 넘깁니다 |
| `joy_linear_speed`, `joy_angular_speed` | 0.4, 0.8 | DualSense 스틱을 끝까지 밀었을 때 속도 (m/s, rad/s). `max_*_velocity` 로 잘립니다 |
| `joy_turbo_scale` | 2.0 | DualSense R1(터보) 배율. 1~3 으로 자르고 결과도 `max_*_velocity` 를 넘지 않습니다 |
| `joy_timeout` | 0.5 | 조이스틱으로 움직이던 중 이 시간(초) 동안 `/joy` 가 없으면 정지. 0 이하면 끔 (권하지 않음) |

## 안전 동작
- **범퍼 정지** (`bumper_stop`, 기본 켬): 구동 보드는 범퍼로 서보를 끄지 않습니다. 드라이버가 `bumper_data` 의 앞(0x01)·뒤(0x08) 범퍼를 보고,
  눌린 쪽으로 가는 명령(선속도가 그쪽인 명령은 회전까지)을 0 으로 두고 감속 램프도 건너뜁니다. 반대 방향과 제자리 회전은 됩니다.
  범퍼가 풀려도 0 이나 반대 방향 명령이 올 때까지 막아 둡니다 (같은 명령으로 다시 들이받지 않게). 걸릴 때·풀릴 때 한 번씩 로그를 남깁니다.
  **도킹**: 충전 접점과 범퍼가 거의 같이 닿는 모델(EDU 등)은 범퍼가 먼저 눌리면 그 자리에서 밀기를 멈춥니다. 접점이 붙지 않으면
  도킹 플러그인이 `bumper_grace`(1.5초) 뒤 905 로 끝냅니다. 그런 현장에서는 `ros2 param set /tetra_wheel_driver bumper_stop false` 로 끌 수 있습니다.
- **비상정지 뒤 출발 막기**: 비상정지(버튼 또는 모터 에러 '1') 동안 보낼 속도를 0 으로 두고, 풀린 뒤에도 0 속도 명령(또는 명령이 끊겨 `cmd_vel_timeout`)을
  받기 전까지 주행 명령을 무시합니다. 예전에는 비상정지 중에도 램프가 명령을 따라 올라가 버튼을 푸는 순간 마지막 명령 속도로 출발했습니다.
- **조이스틱**: 버튼 9 로 켜고 8 로 끕니다. 십자키는 누르는 동안만 움직입니다 (예전에는 메시지마다 누적돼 손을 떼도 최대 2 m/s 로 계속 달렸습니다).
  배율 버튼(3·1 직진, 2·0 회전, 5 처음으로)은 누를 때 한 번만 세고 `max_*_velocity` 를 넘지 않습니다. 입력이 없으면 다른 명령(Nav2, 웹 조그)을 덮지 않고,
  움직이던 중이면 0 을 한 번 보낸 뒤 손을 놓습니다 (예전에는 켜 둔 동안 매 메시지 0 을 써 Nav2 를 막고 `cmd_vel_timeout` 도 막았습니다).
- **DualSense 조이스틱** (`joy_profile:=dualsense`): L1 을 누르고 있는 동안만 왼쪽 스틱(앞뒤 = 직진, 좌우 = 회전)으로 움직이고, R1 을 같이 누르면 `joy_turbo_scale` 배.
  L1 을 놓으면 0 을 한 번 보내고 다른 명령을 덮지 않습니다. 시작할 때와 `/joy` 가 `joy_timeout` 넘게 끊겼다 다시 올 때는 L1 이 떼어진 것을 한 번 본 뒤에야
  움직입니다 (game_controller_node 가 다시 붙은 컨트롤러의 버튼 값을 지우지 않아 L1 이 눌린 채 남기 때문). 번호는 `src/joystick_profiles.hpp`.
- **/joy 끊김**: joy 노드는 컨트롤러가 빠져도 0 을 보내지 않고 발행을 멈춥니다. 조이스틱으로 움직이던 중 `joy_timeout` 동안 `/joy` 가 없으면 바퀴 명령을 0 으로 둡니다
  (두 프로파일 모두. `cmd_vel_timeout` 을 꺼도 동작).
- **서보를 다시 켜는 조건**: 보드 초기화(시작·재연결·보드 재시작), 에러 리셋, 서보 스위치 ON, 파라미터 쓰기·모드 바꾸기 뒤에 드라이버가 서보를 켜는 것은
  모터 에러 정지, 비상정지로 푼 서보(`emg_releases_servo`), 전원 보드 끊김(`/power_status` -10), 서보 OFF 요청(`servo_on` 2, `servo_cmd` 0, 웹 비상정지),
  서보 스위치 OFF 가 모두 아닐 때뿐입니다. 서보 OFF 요청은 `servo_on` 1 / `servo_cmd` 1 로만 풀립니다.
- **서보를 껐다 켜는 서비스**: `param_write_cmd` 는 바퀴에 속도를 주는 중이면 거부합니다(`command_result` false). `mode_change_cmd` 도 속도 모드에서 주행 중이면 거부합니다
  (위치 모드에서 속도 모드로 돌아가는 요청은 웹 API 가 위치 이동을 멈출 때 쓰므로 받습니다). 위치 모드로 바꾸는 요청은 서보를 켤 수 없는 상태면 거부합니다.
- **보드 재시작·오도메트리 리셋**: `/pose_reset` 1 이나 보드 순간 정전(0.5초 안에 다시 켜져 끊김으로 잡히지 않음 — 오도메트리가 한 주기에 원점으로 돌아오면 그렇게 봄) 뒤
  다음 주기는 기준만 잡고 `/odom` 을 내지 않아 twist 가 튀지 않습니다. 보드가 다시 켜졌으면 보드를 다시 초기화합니다(속도 모드, 켜도 될 때 서보 ON).
- **모터 드라이버 에러**: 비상정지('1')·저전압('5')은 1초마다 리셋을 시도합니다. 그 밖의 에러(과부하, 엔코더 등)는 1초 간격으로 3번까지만
  리셋·서보 ON 을 시도하고, 그래도 남으면 서보를 끈 채 멈춥니다. `/servo_on` 1 또는 `servo_cmd` 1 로 다시 켜면 해제됩니다.
- **통신 끊김**: 구동 보드를 연속 15번 읽지 못하면 `/odom` 발행을 멈추고 2초마다 포트를 다시 엽니다 (읽기가 바로 실패하면 약 0.5초, 보드가 꺼져
  읽기마다 0.2초 기다리면 약 3.5초). 보드가 다시 답하면 그때 보드를 초기화합니다. 응답 없이 타임아웃이 난 주기는 나머지 읽기를 건너뛰어
  루프가 약 4Hz 를 유지합니다 (예전에는 읽기마다 0.2초씩 기다려 약 1Hz). STX 없는 바이트가 계속 들어와도 한 프레임을 0.3초 넘게 기다리지 않습니다.
- **전원 보드 끊김**: `tetra_power_driver` 가 `/power_status` 에 -10 을 보내면 서보를 끕니다.
- **종료**: 0 속도를 보낸 뒤 서보를 끕니다 (예외로 끝나도 같음).
- `/odom` 의 twist 는 `base_footprint` 기준입니다 (EKF 가 vx·vy 를 로봇 기준으로 받음).

## 하드웨어 없이 확인
`tools/board_sim/` 의 가상 구동 보드로 노드를 실제로 띄워 볼 수 있습니다 (레포 루트 `tools/board_sim/README.md`).

## 주요 토픽 및 서비스
### 퍼블리시 토픽
- **`/odom`** (타입: `nav_msgs/msg/Odometry`): 로봇의 위치와 자세 정보를 제공합니다.
- **`/bumper_data`** (타입: `std_msgs/msg/Int32`): 범퍼 상태를 퍼블리시합니다.
- **`/emg_state`** (타입: `std_msgs/msg/Int32`): 비상 정지 상태를 퍼블리시합니다.
- **`/left_error_code`** (타입: `std_msgs/msg/Int32`): 왼쪽 모터의 오류 코드를 퍼블리시합니다.
- **`/right_error_code`** (타입: `std_msgs/msg/Int32`): 오른쪽 모터의 오류 코드를 퍼블리시합니다.

### 구독 토픽
- **`/cmd_vel_nav2`** (타입: `geometry_msgs/msg/Twist`): Nav2 최종 명령. `cmd_vel_nav → velocity_smoother → collision_monitor` 를 거친 값이고, 도킹(docking_server)도 이 토픽으로 보냅니다.
- **`/cmd_vel_nav`** (타입: `geometry_msgs/msg/Twist`): 기본은 **구독하지 않습니다** (`use_raw_nav_cmd:=false`).
  평활화·충돌 감시 전의 컨트롤러 원본이라, 받으면 collision_monitor 가 0(정지)을 보낸 직후 원본 명령으로 다시 움직입니다.
  예전 동작(cmd_vel_nav2 가 0 이면 cmd_vel_nav 사용)으로 되돌릴 때만 `use_raw_nav_cmd:=true` 로 켭니다.
- **`/cmd_vel_manual`** (타입: `geometry_msgs/msg/Twist`): 수동 속도 명령을 수신합니다.
- 세 속도 명령 토픽은 **reliable**, 깊이 1 로 받습니다 (예전에는 best effort 라 정지 명령 하나를 잃으면 `cmd_vel_timeout` 동안 계속 갔고,
  깊이 5 라 30Hz 보다 빨리 오는 명령은 큐에 쌓여 정지가 늦었습니다. 루프는 주기마다 토픽당 메시지 하나만 꺼냅니다).
  보내는 쪽(collision_monitor, docking_server, 웹 API, 오도메트리 보정, tetra_docking)이 모두 reliable 입니다. best effort 로 보내는 노드는 연결되지 않습니다.
- **`/accel_vel`** (타입: `std_msgs/msg/Int32`): 가속도 데이터를 수신합니다.
- **`/pose_reset`** (타입: `std_msgs/msg/Int32`): 로봇의 위치를 초기화합니다.
- **`/servo_on`** (타입: `std_msgs/msg/Int32`): 1 = 서보 ON(속도 모드), 2 = 서보 OFF(다시 켜라는 요청이 올 때까지 드라이버가 스스로 켜지 않음), 3 = 서보 ON(위치 모드).
- **`/power_status`** (타입: `std_msgs/msg/Int32`): -10 이면 서보를 끄고, 다시 0 이상이 올 때까지 드라이버가 서보를 켜지 않습니다.
- **`/joy`** (타입: `sensor_msgs/msg/Joy`): 조이스틱 입력 (브링업의 `joy_node`, 위 "안전 동작" 의 조이스틱 참고).

### 서비스
- **`param_read_cmd`** (타입: `interfaces/srv/ParameterRead`): 로봇의 매개변수를 읽습니다.
- **`param_write_cmd`** (타입: `interfaces/srv/ParameterWrite`): 로봇의 매개변수를 설정합니다.
- **`mode_change_cmd`** (타입: `interfaces/srv/SetMoveMode`): 로봇의 이동 모드를 변경합니다.
- **`linear_move_cmd`** (타입: `interfaces/srv/LinearPositionMove`): 선형 위치 이동 명령을 실행합니다.
- **`angular_move_cmd`** (타입: `interfaces/srv/AngularPositionMove`): 각도 위치 이동 명령을 실행합니다.
- **`servo_cmd`** (타입: `interfaces/srv/Servo`): 서보 모터를 On/Off 제어합니다.
- **`/tetra_wheel_driver/raw_command`** (타입: `interfaces/srv/BoardRawCommand`): 구동 보드에 임의 바이트를 보내고 응답을 그대로 받습니다 (관리자 "보드 명령 테스트"). 바퀴에 속도를 주는 중이면 거부합니다. 루트 `README.md` 의 "보드 명령 테스트" 참고.

## 사용 방법 예시
1. Launch 파일 실행:
   ```bash
   ros2 launch tetra_wheel_driver tetra_wheel_driver.launch.py
   ```
2. `/cmd_vel_manual` 토픽을 퍼블리시하여 로봇의 속도를 제어합니다 (0.5초 이상 끊기면 멈춤):
   ```bash
   ros2 topic pub -r 10 /cmd_vel_manual geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.1}}"
   ```
3. `param_read_cmd` 서비스를 호출하여 매개변수를 읽습니다:
   ```bash
   ros2 service call /param_read_cmd interfaces/srv/ParameterRead "{num: 1}"
   ```