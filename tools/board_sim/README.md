# board_sim — 하드웨어 없이 드라이버 확인

가상 구동 보드·전원 보드를 의사 터미널(pty)에 띄우고, **빌드한 실제 노드**를 그 포트에 붙여 동작을 확인합니다.
보드 패킷 형식은 `drive_module.c`, `power_module.c` 를 그대로 따릅니다.

| 파일 | 내용 |
|---|---|
| `fake_drive_board.py` | 가상 구동 보드. 속도 명령을 받아 위치를 적분하고, 에러 코드·무응답·비상정지·범퍼(`bumper`)·서보 스위치(`servo_switch_on`)·순간 정전(`reboot()`, 속도 모드 풀림)·STX 없는 잡음(`noise`)을 흉내 낼 수 있음 |
| `fake_power_board.py` | 가상 전원 보드. 배터리·데이터 읽기와 ASCII 명령에 응답, 무응답을 흉내 낼 수 있음 |
| `test_wheel_driver.py` | 바퀴 드라이버 시나리오 17개 (아래) |
| `test_wheel_driver_safety.py` | 바퀴 드라이버 안전 시나리오 36개: 범퍼 정지(앞·뒤, 풀린 뒤 유지, 실행 중 끄기), 비상정지 뒤 출발 막기, 조이스틱(십자키 순간 동작·중립이면 다른 명령을 덮지 않음·배율 버튼 한 번), pose_reset·보드 재시작 뒤 twist 튐 없음과 재초기화, 재초기화 때 서보를 켜지 않는 조건 4가지, 주행 중 param_write·mode_change 거부, 응답 없는 보드·잡음에서도 루프 유지 |
| `test_wheel_driver_dualsense.py` | DualSense 조이스틱(`joy_profile:=dualsense`) 시나리오 12개: L1 데드맨, 한 번도 뗀 적 없는 L1 은 믿지 않음, R1 터보가 `max_linear_velocity` 를 넘지 않음, L1 을 놓으면 정지, 주행 중 /joy 가 끊기면 `joy_timeout` 으로 정지(`cmd_vel_timeout` 0), 끊긴 뒤 눌린 채 남은 L1 으로는 움직이지 않음, 비상정지가 조이스틱보다 먼저 |
| `test_wheel_driver_legacy_m.py` | 구형 M 구동보드 시나리오 10개: 16바이트 velocity2 응답에서 30Hz 유지, 명령이 끊기면 1초 안에 정지, 비상정지 버튼으로 서보 풀기·복귀, 비상정지를 구동보드 고장으로 알리지 않음 |
| `test_power_driver.py` | 전원 드라이버 시나리오 16개 (아래) |
| `test_raw_command.py` | 두 드라이버의 `~/raw_command` 시나리오 15개: 프로토콜 틀·응답 프레임, 폴링 중 연속 30·20회 보내도 폴링 응답과 섞이지 않음, 보낸 뒤 폴링 계속, 무응답·한도 초과 거부, 바퀴 주행 중 거부 |

## 실행

```bash
# 워크스페이스에 interfaces, tetra_serial, tetra_wheel_driver, tetra_power_driver 를 빌드해 둔다
colcon build --packages-up-to tetra_wheel_driver tetra_power_driver
source install/setup.bash

export WS=$PWD               # 워크스페이스 루트 (install/ 이 있는 곳)
export ROS_DOMAIN_ID=77      # 다른 로봇·노드와 섞이지 않게
python3 -P <tetra_driver>/tools/board_sim/test_wheel_driver.py
python3 -P <tetra_driver>/tools/board_sim/test_wheel_driver_safety.py
python3 -P <tetra_driver>/tools/board_sim/test_wheel_driver_dualsense.py
python3 -P <tetra_driver>/tools/board_sim/test_wheel_driver_legacy_m.py
python3 -P <tetra_driver>/tools/board_sim/test_power_driver.py
python3 -P <tetra_driver>/tools/board_sim/test_raw_command.py
```

노드 로그는 `$LOG_DIR`(기본 `/tmp`)의 `tetra_*_driver_test.log` 에 남습니다.

## 확인하는 것

바퀴 드라이버: 시작 시 오도메트리 발행, 90° 방향 직진 시 twist 가 로봇 기준(vx≈v, vy≈0), 속도 명령이 끊기면 정지, cmd_vel_nav2 로 주행하고 cmd_vel_nav 원본은 무시,
속도 상한(2 m/s), 359°→0° 회전 시 각속도 튐 없음, 과부하가 계속되면 1초 간격으로 3번만 다시 켜고 서보 OFF 로 멈춤,
`/servo_on` 1 로 해제, 보드 무응답 동안 오도메트리 발행 중단과 재연결, 보정 배율 `odom_linear_scale` 이 이후 이동량을 늘리고 파일에 남으며 범위 밖 값은 거부, 종료 시 0 속도 → 서보 OFF.

바퀴 안전(`test_wheel_driver_safety.py`): 위 표의 시나리오. 고치기 전 바이너리로 돌리면 범퍼·비상정지·조이스틱·오도메트리 튐·재초기화·서비스 거부·무응답/잡음 항목이 실패합니다.

전원 드라이버: 배터리 발행, 데이터 읽기 서비스 결과, ASCII 명령(LED) 성공 응답, VR 의 전원·옵션 보드 버전(옵션 보드 없음 포함), 초음파 감지 없음(최대 거리·0)은 장애물 점이 아님, 보드가 끊기면 `/power_status` -10 한 번과
`/servo_on` 2, 끊긴 동안 읽기 서비스는 실패로 응답, 재연결, 끊김 로그 한 번.

실제 보드와 다른 점: 가상 보드는 모든 명령에 즉시 응답하고 모터 물리(가감속, 미끄러짐)는 흉내 내지 않습니다.
보드 펌웨어의 실제 응답 시간·에러 동작은 로봇에서 확인해야 합니다.
