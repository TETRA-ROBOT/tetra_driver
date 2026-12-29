"""Drive the real tetra_power_driver node against a simulated power board on a pseudo-terminal."""
import os
import signal
import subprocess
import sys
import time

import rclpy
from interfaces.srv import ConveyorAutoMovement, LedControl, PowerDataRead, PowerVersionRead
from sensor_msgs.msg import PointCloud2, Range
from std_msgs.msg import Int32

sys.path.insert(0, os.path.dirname(__file__))
from fake_power_board import FakePowerBoard  # noqa: E402

WS = os.environ['WS']
HERE = os.path.dirname(__file__)
results = []


def check(name, ok, detail=''):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


board = FakePowerBoard()
exe = os.path.join(WS, 'install/tetra_power_driver/lib/tetra_power_driver/tetra_power_driver')
node_log = os.path.join(os.environ.get('LOG_DIR', '/tmp'), 'tetra_power_driver_test.log')
proc = subprocess.Popen([exe, '--ros-args', '-p', f'port:={board.path}', '-p', 'ultrasonic_option:=true'],
                        stdout=open(node_log, 'w'), stderr=subprocess.STDOUT)

rclpy.init()
node = rclpy.create_node('power_driver_test')
battery, power_status, servo = [], [], []
node.create_subscription(Int32, 'tetra_battery', lambda m: battery.append(m.data), 50)
node.create_subscription(Int32, 'power_status', lambda m: power_status.append(m.data), 50)
node.create_subscription(Int32, 'servo_on', lambda m: servo.append(m.data), 50)
sonar_range, sonar_points = {}, {}
for sonar_name in ('DL', 'RL', 'RR', 'DR'):
    node.create_subscription(Range, f'ultrasonic_{sonar_name.lower()}',
                             lambda m, k=sonar_name: sonar_range.__setitem__(k, m.range), 10)
    node.create_subscription(PointCloud2, f'range_points_{sonar_name.lower()}',
                             lambda m, k=sonar_name: sonar_points.__setitem__(k, m.width), 10)
data_cli = node.create_client(PowerDataRead, 'power_data_read_cmd')
led_cli = node.create_client(LedControl, 'led_cmd')
lift_cli = node.create_client(ConveyorAutoMovement, 'conveyor_auto_move_cmd')
version_cli = node.create_client(PowerVersionRead, 'power_version_read_cmd')
option_version_cli = node.create_client(PowerVersionRead, 'option_version_read_cmd')


def version_text(res):
    fields = ('d0_board_type', 'd1_year2', 'd2_year1', 'd3_month2', 'd4_month1', 'd5_day2', 'd6_day1', 'd7_ver')
    return ''.join(str(getattr(res, field)) for field in fields)


def spin_for(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def call(client, request):
    client.wait_for_service(timeout_sec=5.0)
    future = client.call_async(request)
    end = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.result()


spin_for(3.0)
check('battery published from board', battery and battery[-1] == 85, f'(last={battery[-1] if battery else None})')

res = call(data_cli, PowerDataRead.Request())
check('data read reports success with board values', res.command_result and res.d0_battery_voltage == 252,
      f'(result={res.command_result}, d0={res.d0_battery_voltage})')

res = call(led_cli, LedControl.Request(id=1, led_brightness=50))
check('ASCII command (LED) still reports success', res.command_result)

# 리프트(CN)는 보드의 처리 결과(FLAG)까지 본다. 다른 명령은 실기 응답을 확인할 때까지 찍기만 한다
check('lift command accepted by the board reports success', call(lift_cli, ConveyorAutoMovement.Request(start=0)).command_result)
board.reply_flags = {'CN': 0x32, 'PL': 0x32}
check('lift command refused by the board reports failure', not call(lift_cli, ConveyorAutoMovement.Request(start=0)).command_result)
board.reply_flags = {command: 0x32 for _, command in board.log if command not in ('PQ', 'PD', 'VR', 'CN')}
check('other refused command is still reported as before', call(led_cli, LedControl.Request(id=1, led_brightness=50)).command_result)
board.reply_flags = {}

# 옵션 보드가 있으면 VR 응답 뒤에 프레임이 하나 더 온다. 전원 보드 버전은 첫 프레임, 옵션 보드 버전은 두 번째 프레임
res = call(version_cli, PowerVersionRead.Request())
check('power version is the first VR frame', res.command_result and version_text(res) == '42609190', f'({version_text(res)})')
res = call(option_version_cli, PowerVersionRead.Request())
check('option board version is the second VR frame', res.command_result and version_text(res) == '52605280', f'({version_text(res)})')
board.option_version = None
res = call(option_version_cli, PowerVersionRead.Request())
check('no option board reports failure', res is not None and not res.command_result)
res = call(version_cli, PowerVersionRead.Request())
check('power version still reads without an option board', res.command_result and version_text(res) == '42609190', f'({version_text(res)})')
spin_for(0.5)
check('battery polling continues after version reads', battery and battery[-1] == 85)

# 보드는 감지가 없으면 최대 거리(500mm)를 보낸다. 그 값은 장애물 점이 되면 안 된다
board.sonar_mm = [500, 346, 0, 499]
spin_for(1.0)
check('sonar at board max distance or 0 is not an obstacle point', sonar_points.get('DL') == 0 and sonar_points.get('RR') == 0,
      f'(points={sonar_points})')
check('sonar inside its range becomes one obstacle point', sonar_points.get('RL') == 1 and sonar_points.get('DR') == 1,
      f'(points={sonar_points})')
check('sonar range reports the measured distance, max when nothing is detected',
      [round(sonar_range.get(k, -1), 3) for k in ('DL', 'RL', 'RR', 'DR')] == [0.5, 0.346, 0.5, 0.499], f'({sonar_range})')

board.responding = False
mark_status, mark_servo = len(power_status), len(servo)
spin_for(3.0)
errors = [v for v in power_status[mark_status:] if v < 0]
check('power error -10 published once on board loss', errors == [-10], f'({errors})')
check('servo off requested while board is silent', 2 in servo[mark_servo:])
res = call(data_cli, PowerDataRead.Request())
check('data read reports failure while board is silent', res is not None and not res.command_result,
      f'(result={res.command_result if res else None})')

board.responding = True
mark_battery = len(battery)
spin_for(4.0)
check('readings resume after reconnect', len(battery) - mark_battery > 10, f'({len(battery) - mark_battery} msgs)')

proc.send_signal(signal.SIGINT)
proc.wait(timeout=10)
log = open(node_log).read()
check('refused lift reply is logged as received', '[PowerBoard] lift CN unexpected reply: 02 32 03 31' in log)
check('other refused reply is logged too', '[PowerBoard] power_set_light unexpected reply: 02 32 03 31' in log)
check('disconnect logged once, not every cycle', log.count('Power Board Disconnect') == 1 and log.count('data read Error') == 1,
      f"(disconnect x{log.count('Power Board Disconnect')}, read error x{log.count('data read Error')})")

node.destroy_node()
rclpy.shutdown()
failed = [n for n, ok in results if not ok]
print(f'\n{len(results) - len(failed)}/{len(results)} passed', flush=True)
sys.exit(1 if failed else 0)
