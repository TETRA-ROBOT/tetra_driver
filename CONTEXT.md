# tetra_driver - AI Agent Context

## 개요
로봇의 저수준(Low-level) 하드웨어와 ROS2 사이를 연결하는 핵심 드라이버 패키지 그룹입니다. 
시리얼 통신(RS232)을 통해 모터 컨트롤러, 전원 관리 보드, 서보 모터를 직접 제어합니다.

## 패키지 맵

| 서브 패키지 | 주요 소스 | 역할 | 주요 통신 (Topic/Service) |
|---|---|---|---|
| `tetra_wheel_driver` | `tetra_wheel_driver.cpp`, `drive_module.c` | 좌/우 바퀴 모터 제어, Odometry 계산, TF 브로드캐스팅 | Sub: `cmd_vel_nav2`(Nav2 최종), `cmd_vel_manual`(조그) — `cmd_vel_nav` 는 기본 미구독<br>Pub: `/odom`, `/tf` |
| `tetra_power_driver` | `tetra_power_driver.cpp`, `power_module.c` | 배터리, 충전 전류, 전압, Sonar 초음파, LED 제어, 비상정지(EMG), 범퍼 | Pub: `/tetra_battery`, `/battery_voltage`, `/battery_current`, `/docking_status`, `/power_status`, `/gpio_status`<br>Srv: `power_outport_cmd`, `led_cmd`, `conveyor_auto_move_cmd`(CN, 리프트), `~/raw_command` |
| `tetra_serial` | `rs232.c`, `rs232_common.c`, `rs232_raw.c` | 두 드라이버가 같이 쓰는 RS232 포트 설정·패킷 읽기/쓰기 (정적 라이브러리), raw 명령 주고받기 | - |

## 아키텍처 다이어그램

```
  [ cmd_vel_nav2 / cmd_vel_manual ] ──> [ tetra_wheel_driver ] ──> RS232 ──> [ 모터 컨트롤러 (휠) ]
                          │
                          └──> [ /odom ], [ /tf ]
                          
  [ tetra_power_driver ] ──> RS232 ──> [ 전원 보드 (Power Board) ]
         │
         ├──> [ /tetra_battery ], [ /battery_voltage ], [ /docking_status ]
         ├──> [ /gpio_status ]
         └──> [ Sonar PointCloud2 ]
```

## AI 에이전트 주의사항
1. **시리얼 포트**: 코드 기본값은 `/dev/ttyS0` (휠), `/dev/ttyS1` (전원)입니다 (`port` 파라미터). 포트는 열 때 잠가(TIOCEXCL) root 가 아닌 다른 프로세스가 같은 포트를 열지 못하게 합니다.
   닫을 때는 `close_port` 로 잠금을 먼저 풉니다 (같은 장치를 다른 fd 가 열고 있으면 잠금이 남아 재연결이 EBUSY 로 실패했다. 가상 보드 pty 에서 재현).
2. **단위 표준**:
   - 선속도: `m/s`, 각속도: `rad/s`
   - 배터리: 퍼센트(`%`, 0~100)
   - 전압: `V`, 전류: `A`
3. **`tetra_wheel_driver/src/legacy_archive/`, `tetra_power_driver/src/legacy_archive/`는 빌드(CMakeLists)에서 쓰지 않습니다.** 예전 모델별 코드 참고용이니 수정 대상이 아닙니다.
4. **시리얼 코드는 `tetra_serial` 에만 있습니다.** 응답 읽기 함수는 모두 버퍼 크기를 받습니다 (`get_response(fd, buf, sizeof(buf))`). 보내기는 `send_packet` 으로 하세요 (이전 응답을 비우고 끝까지 보냄).
   한 프레임은 300ms 기한 안에서만 기다립니다 (STX 없는 바이트가 계속 들어와도 루프가 멈추지 않게). 응답이 없으면 `RS232_NO_REPLY`(-3)를 돌려주고,
   바퀴 드라이버는 그 주기의 나머지 읽기를 건너뜁니다. STX 를 기다리는 반복을 새로 만들지 말고 `get_response_raw` 등을 쓰세요.
5. **실패를 성공으로 보고하지 않습니다.** 서비스의 `command_result` 는 보드 응답 결과이고, 읽기에 실패하면 값을 해석하지 않습니다. 포트 fd 는 -1 이 "없음"입니다 (0 이 아님).
6. **안전 동작**(모터 에러 재시도 제한, 통신 끊김 시 정지·재연결, 종료 시 0 속도 → 서보 OFF)은 각 패키지 README 의 "안전 동작"/"통신 오류 처리"를 보세요. 바꾸면 아래 가상 보드 테스트로 확인합니다.
7. **하드웨어 없이 확인**: `tools/board_sim/` 의 가상 구동·전원 보드에 실제 노드를 붙여 시나리오를 돌립니다 (`tools/board_sim/README.md`).
8. **HerkuleX 서보(Pan/Tilt)는 이 레포에 없습니다.** `tetra_dependency/herkulex_driver` 를 씁니다 (`herkulex/set_angle` 등). 예전 `herkulex` 패키지는 쓰는 곳이 없어 지웠습니다.
9. **구형 M 구동보드**는 velocity2('BV') 응답이 16바이트(속도 4바이트 없음)다. `drive_module.c` 가 짧은 프레임이 연속으로 오면 스스로 16바이트로 읽는다
   (20바이트를 기다리면 매 주기 0.2초 타임아웃이 걸려 제어 루프가 5Hz 로 떨어지고 조그에서 손을 떼도 한참 더 간다).
   이 보드는 비상정지 동안 주행 명령을 FLAG_FAIL(02 32 03)로 거부하므로, 비상정지 중의 FLAG_FAIL 은 `/drive_board_incompatible` 판정에 세지 않는다.
10. **`emg_releases_servo`** (기본 false, `tetra_bringup_m.launch.py` 는 구형 M 일 때 true): 비상정지 버튼을 누르면 서보를 풀고, 풀리면 에러를 지우고 다시 켠다.
    뒤쪽 서보 버튼이 없는 구형 M 용이다. **`publish_odom_covariance`** (기본 false, M 런치는 true): `/odom` 에 공분산을 싣는다. `ekf_m.yaml` 이 이 값에 맞춰져 있다
    (주행 중 회전 분산 1e-6 으로 바퀴가 방향을 잡고 IMU 는 바퀴가 끊길 때 대신한다. 근거는 `FillOdometryCovariance` 주석).
    구형 보드와 비상정지 동작은 `tools/board_sim/test_wheel_driver_legacy_m.py` 로 확인한다.
11. **`~/raw_command`** (`/tetra_wheel_driver/raw_command`, `/tetra_power_driver/raw_command`, `interfaces/srv/BoardRawCommand`): 관리자 "보드 명령 테스트"가 보드에 임의 바이트를 보낸다.
    폴링 루프와 같은 스레드(spin_some)에서 처리해야 패킷이 섞이지 않는다 — 드라이버를 멀티스레드 실행기로 바꾸면 시리얼 접근에 잠금을 따로 둬야 한다.
    응답을 기다리는 동안 폴링이 멈추므로 한도(256 바이트, 2초)를 늘리지 않는다. 자세한 내용은 `README.md` "보드 명령 테스트".
12. **이름 규칙**: ROS 서비스·토픽·파라미터 이름은 소문자 스네이크 케이스다. 전원 드라이버는 예전 대문자 서비스 이름(`Power_*_cmd`, `Conveyor_*_cmd`)도
    `legacy_services_` 로 같이 열고, 예전 파라미터 이름(`m_bConveyor_option`, `m_bUltrasonic_option`, `m_bEKF_option`)도 경고와 함께 읽는다
    (`tetra_serial/renamed_parameter.hpp`). 새 코드와 런치 파일은 새 이름을 쓴다. `m_bSingle_TF_option` 은 외부 패키지 iahrs_driver 것이라 그대로다.
13. **리프트와 컨베이어 명령**: 보드 CN(`conveyor_auto_move_cmd`)이 리프트, CC(`conveyor_manual_move_cmd`)가 컨베이어, LT(`turn_on_cmd`)는 LED 채널이다.
    서비스 이름의 "conveyor" 는 예전 이름을 따른 것이다.
    쓰기 명령 응답은 `read_command_reply(fd, 이름, strict)` 로 읽는다. CN 만 strict(FLAG·LRC 가 틀리면 실패)이고, 나머지는 다른 응답을 찍기만 한다.
    브링업 로그에 `unexpected reply` 가 없는 것을 실기에서 확인한 명령부터 strict 로 바꾼다. 보드는 CN 에 성공으로 답하고도 움직이지 않을 때가 있어 (실기 M 2026-12-14) 도착은 웹 API 가 위치로 확인한다.
    리프트 위치는 보드 ML 명령(0 = 가장 높음 ~ 764 = 가장 낮음)으로 읽는다. `lift_position_option`(기본 false, MH 브링업·리프트 보드를 단 M(`use_conveyor:=true`) 브링업 true)이면 10 Hz 로 `/lift_status`(Int32)에 낸다.
    읽기에 실패한 주기는 내지 않는다 (0 이 가장 높음이라 잘못 보인다). 웹 관제가 이 값으로 리프트 높이와 단계별 높이를 보인다.
14. **바퀴 오도메트리 보정 배율**: 오도메트리(x, y, θ)는 구동보드가 계산한다. 드라이버는 매 주기 보드 이동량에 `odom_linear_scale`·`odom_angular_scale`
    (0.8~1.2, 기본 1)을 곱해 다시 적분해 `/odom` 으로 낸다 (`tetra_wheel_driver/src/odom_scale.hpp`, 테스트 `test/test_odom_scale.cpp`).
    배율 1 이면 보드 값을 그대로 낸다 (단, 한 번이라도 다른 배율로 적분했으면 1 로 돌아와도 이동량을 이어 더해 위치가 튀지 않는다. 보드 리셋 때 다시 맞춘다). 파라미터를 바꾸면 바로 쓰고 `~/.config/tetra/wheel_odom_scale.txt`(`odom_scale_file`)에 남긴다.
    값은 관리자 화면 "바퀴 오도메트리 보정"(tetra_util/tetra_odom_calibration)이 잰다. 보드 파라미터(바퀴 지름·간격으로 보이는 P4·P5)는 뜻을 적은 문서가 없어 건드리지 않는다.
    `wheel_radius`·`wheel_distance`·`tread_width` 파라미터는 오도메트리에 영향이 없다. 속도 명령 변환에서도 `wheel_radius` 는 계산에서 약분되고
    (`SetMoveCommand`: 속도 → rpm → 다시 mm/s) `tread_width` 는 쓰지 않아, 실제로 효과가 있는 것은 `wheel_distance`(회전 명령을 좌우 바퀴로 나눔)뿐이다.
15. **바퀴 명령 안전 장치** (`tetra_wheel_driver/src/motion_guard.hpp`, 테스트 `test/test_motion_guard.cpp`, `tools/board_sim/test_wheel_driver_safety.py`):
    - `bumper_stop`(기본 true, 실행 중 변경 가능): `bumper_data` 0x01 앞·0x08 뒤 범퍼가 눌리면 그쪽으로 가는 명령을 0 으로(회전까지), 풀린 뒤에도 0·반대 명령까지 유지.
      0x02 는 서보 스위치 OFF 비트라 범퍼로 보지 않는다. 범퍼 판단은 'AA' 를 읽은 주기에만 한다 (velocity2 응답의 같은 자리 바이트는 뜻이 확인되지 않았다).
      도킹은 범퍼와 충전 접점이 거의 같이 닿아(EDU 실측) 범퍼가 먼저 눌리면 밀기를 멈춘다 — 실기에서 도킹을 꼭 확인할 것.
    - 비상정지(버튼·모터 에러 '1') 동안 보낼 값 0, 풀린 뒤 받은 명령이 0 이 될 때까지 유지 (`EmergencyHold`).
    - 조이스틱(`JoystickMapper`): 버튼 배치는 예전 Logitech DirectInput 기준(9 켜기, 8 끄기, 축 1·2 스틱, 축 5·4 십자키). 십자키는 순간 동작, 배율 버튼은 누를 때 한 번,
      배율 상한은 `max_*_velocity`. 중립이면 다른 명령을 덮지 않고 움직이던 중이면 0 을 한 번. `joy_deadman_button`(기본 -1 끔).
    - 조이스틱 종류 `joy_profile`(기본 `logitech` = 위 배치 그대로, 브링업 인자 `joy_profile`). `dualsense`(PS5)는 `src/joystick_profiles.hpp` `DualSenseMapper`,
      테스트 `test/test_joystick_profiles.cpp`·`tools/board_sim/test_wheel_driver_dualsense.py`. 브링업이 이때 joy_node 대신 **game_controller_node** 를 띄운다:
      joy_node(SDL Joystick)는 SDL 이 hidraw(HIDAPI)로 읽는지 evdev(hid-playstation)로 읽는지에 따라 번호가 바뀐다(L1 이 9 또는 4).
      game_controller_node 는 SDL_GameController 순서로 고정이다(`/usr/include/SDL2/SDL_gamecontroller.h`, joy 3.3 `game_controller.cpp`):
      버튼 0 ✕, 1 ○, 2 □, 3 △, 4 Create, 5 PS, 6 Options, 7 L3, 8 R3, **9 L1(데드맨)**, **10 R1(터보)**, 11~14 십자키 위·아래·왼·오, 15 마이크, 20 터치패드.
      축 0 왼쪽 스틱 좌우(왼쪽 +, 회전), 1 앞뒤(앞 +, 직진), 2·3 오른쪽 스틱, 4·5 L2·R2(놓음 0 → 끝까지 -1). 노드가 축 부호를 뒤집어 위·왼쪽이 + 다.
      L1 을 누르는 동안만 움직이고(후진 때 좌우를 뒤집지 않음), R1 은 `joy_turbo_scale`(1~3) 배, 스틱 끝 속도 `joy_linear_speed`·`joy_angular_speed`, 모두 `max_*_velocity` 로 자른다.
      시작 때와 `/joy` 가 끊겼다 돌아온 뒤에는 L1 을 뗀 것을 한 번 봐야 믿는다 (game_controller_node 는 다시 붙은 컨트롤러의 버튼 값을 지우지 않는다).
    - `/joy` 끊김(`joy_timeout`, 기본 0.5초, `JoystickInput::Expired`): joy_node·game_controller_node 는 컨트롤러가 빠지면 0 을 보내지 않고 발행을 멈춘다.
      조이스틱이 움직이던 중 끊기면 명령을 0 으로 둔다 (`cmd_vel_timeout` 을 꺼도). 블루투스가 범위 밖으로 멀어지는 경우는 커널이 장치를 지울 때까지
      (링크 감시 시간, 컨트롤러 기본값은 수 초~20초) joy 노드가 마지막 값을 autorepeat 로 계속 내므로 이 감시로는 못 잡는다 — 실기에서 확인할 것.
      조이스틱 명령도 다른 명령과 같은 `linear`·`angular` 를 거쳐 비상정지 잠금·범퍼 정지를 받는다.
    - 드라이버가 스스로 서보를 켜는 곳(보드 초기화·재연결·보드 재시작, 에러 리셋, 서보 스위치 ON, 파라미터 쓰기·모드 변경 뒤)은 모두 `ServoBlockedReason()` 을 본다:
      모터 에러 정지, 비상정지로 푼 서보, 전원 보드 끊김(-10), 서보 OFF 요청(`servo_on` 2·`servo_cmd` 0·웹 비상정지, `servo_on` 1·`servo_cmd` 1 로만 풀림), 서보 스위치 OFF.
      운영자의 서보 ON 은 이것과 무관하게 따른다. 새로 서보를 켜는 코드를 넣으면 이 함수를 거칠 것.
    - 보드 초기화는 보드가 답할 때 한다 (시작 때 무응답, 끊겼다 복구, 오도메트리가 한 주기에 원점으로 돌아오는 순간 정전). `pose_reset` 과 함께 오도메트리 기준을 새로 잡는다.
    - 속도 명령 토픽(`cmd_vel_nav2`, `cmd_vel_manual`, `cmd_vel_nav`)은 reliable 로 받는다. 보내는 쪽이 모두 reliable 인지 2026-12-02 에 확인했다
      (collision_monitor·docking_server 는 실측, 웹 API 는 rclnodejs 기본 QoS, tetra_docking QoS(1), 보정 노드). best effort 로 보내는 노드를 붙이면 연결되지 않는다.
      깊이는 1 이다: spin_some 은 주기마다 토픽당 메시지 하나만 꺼내, 깊이가 크면 30Hz 보다 빨리 보내는 쪽(도킹 서버 50Hz)의 지난 명령이 쌓여 정지가 늦는다.
