"""Safety scenarios of the real tetra_wheel_driver node against FakeDriveBoard.

Bumper stop, emergency stop hold, joystick, pose_reset / board restart odometry, servo-on rules on board re-init,
service guards, and a silent or noisy board.
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from interfaces.srv import ParameterWrite, SetMoveMode
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import Joy
from std_msgs.msg import Int32

sys.path.insert(0, os.path.dirname(__file__))
from fake_drive_board import FakeDriveBoard  # noqa: E402

WS = os.environ['WS']
LOG_DIR = os.environ.get('LOG_DIR', '/tmp')
results = []


def check(name, ok, detail=''):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


board = FakeDriveBoard()
# 이 PC 의 ~/.config/tetra 보정 배율을 읽지 않게 없는 파일을 준다
SCALE_FILE = os.path.join(LOG_DIR, f'wheel_odom_scale_safety_{os.getpid()}.txt')
exe = os.path.join(WS, 'install/tetra_wheel_driver/lib/tetra_wheel_driver/tetra_wheel_driver')
proc = subprocess.Popen([exe, '--ros-args', '-p', f'port:={board.path}', '-p', 'robot_model:=m',
                         '-p', 'ekf_option:=true', '-p', f'odom_scale_file:={SCALE_FILE}'],
                        stdout=open(os.path.join(LOG_DIR, 'tetra_wheel_driver_safety_test.log'), 'w'),
                        stderr=subprocess.STDOUT)

rclpy.init()
node = rclpy.create_node('wheel_driver_safety_test')
odoms = []
node.create_subscription(Odometry, 'odom', lambda m: odoms.append((time.monotonic(), m)), 50)
manual_cmd = node.create_publisher(Twist, 'cmd_vel_manual', 10)
nav_cmd = node.create_publisher(Twist, 'cmd_vel_nav2', 10)
joy_pub = node.create_publisher(Joy, 'joy', 10)
servo_on = node.create_publisher(Int32, 'servo_on', 10)
power_status = node.create_publisher(Int32, 'power_status', 10)
pose_reset = node.create_publisher(Int32, 'pose_reset', 10)
param_write = node.create_client(ParameterWrite, 'param_write_cmd')
mode_change = node.create_client(SetMoveMode, 'mode_change_cmd')
params = AsyncParameterClient(node, 'tetra_wheel_driver')


def spin_for(seconds, publish=None, sample=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if publish:
            publish()
        rclpy.spin_once(node, timeout_sec=0.03)
        if sample:
            sample()


def send(linear, angular=0.0, publisher=None):
    def publish():
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        (publisher or manual_cmd).publish(msg)
    return publish


def joy(forward=0.0, pad_forward=0.0, buttons=()):
    def publish():
        msg = Joy()
        msg.axes = [0.0, forward, 0.0, 0.0, 0.0, pad_forward]
        msg.buttons = [1 if i in buttons else 0 for i in range(12)]
        joy_pub.publish(msg)
    return publish


def wheel_speed():
    with board.lock:
        return (board.left_mm_s + board.right_mm_s) / 2.0


def stopped():
    return wheel_speed() == 0.0


def servo_on_since(since):
    return [t for t, p in board.commands('DB') if t >= since and p == b'11']


def reinit_without_servo_on(since):
    """보드를 다시 초기화했고(속도 모드 명령) 서보는 켜지 않았다"""
    reinit = any(t >= since and p == b'11' for t, p in board.commands('CZ'))
    return reinit and not servo_on_since(since)


def call(client, request, publish=None):
    client.wait_for_service(timeout_sec=5.0)
    future = client.call_async(request)
    end = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < end:
        if publish:
            publish()
        rclpy.spin_once(node, timeout_sec=0.03)
    return future.result()


def set_bumper_stop(value):
    params.wait_for_services(5.0)
    future = params.set_parameters([Parameter('bumper_stop', Parameter.Type.BOOL, value)])
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)


def reboot_far_from_origin():
    """보드가 원점에서 떨어진 곳에서 순간 정전으로 다시 켜진다"""
    with board.lock:
        board.x_mm = 3000.0
    spin_for(0.5)
    mark = time.monotonic()
    board.reboot()
    return mark


spin_for(3.0)
# 보드 기록은 이 실행 것만 있으므로 시각으로 거르지 않는다 (노드가 이 스크립트보다 먼저 보낼 수 있다)
check('startup: velocity mode and servo on with the switch ON',
      any(p == b'11' for t, p in board.commands('CZ')) and len(servo_on_since(0.0)) > 0)

# --- 1. bumper stop ---------------------------------------------------------------
spin_for(1.5, send(0.2))
check('drives forward before the bumper', wheel_speed() > 0)
board.bumper = 0x01
spin_for(0.6, send(0.2))
check('front bumper stops forward motion while forward is still commanded', stopped(), f'({wheel_speed()} mm/s)')
spin_for(0.8, send(-0.1))
check('reverse is allowed while the front bumper is pressed', wheel_speed() < 0, f'({wheel_speed()} mm/s)')
spin_for(0.5, send(0.2))
check('forward is blocked again while pressed', stopped())
board.bumper = 0
moved = []
spin_for(1.0, send(0.2), lambda: moved.append(wheel_speed() > 0))
check('stays blocked after release until a zero command (no lurch)', not any(moved))
spin_for(0.3, send(0.0))
spin_for(1.5, send(0.2))
check('drives forward again after a zero command', wheel_speed() > 0)
spin_for(1.0, send(0.0))

spin_for(1.0, send(-0.2))
board.bumper = 0x08
spin_for(0.6, send(-0.2))
check('rear bumper stops reverse motion', stopped())
spin_for(0.8, send(0.1))
check('forward is allowed while the rear bumper is pressed', wheel_speed() > 0)
board.bumper = 0
spin_for(1.0, send(0.0))

board.bumper = 0x01
spin_for(0.3, send(0.0))
set_bumper_stop(False)
spin_for(1.0, send(0.2))
check('bumper_stop:=false at runtime lets the robot push the bumper', wheel_speed() > 0)
set_bumper_stop(True)
spin_for(0.6, send(0.2))
check('bumper_stop:=true blocks again', stopped())
board.bumper = 0
spin_for(1.0, send(0.0))

# --- 2. emergency stop hold ---------------------------------------------------------
spin_for(1.5, send(0.2))
board.emg = True
spin_for(1.0, send(0.2))
check('EMG stops the wheels', stopped())
board.emg = False
moved = []
spin_for(2.0, send(0.2), lambda: moved.append(wheel_speed() != 0))
check('after EMG release the same forward command does not move the robot', not any(moved))
spin_for(0.3, send(0.0))
spin_for(1.5, send(0.2))
check('drives after a zero command following EMG release', wheel_speed() > 0)
spin_for(1.0, send(0.0))

# --- 3. joystick ---------------------------------------------------------------------
spin_for(0.3, joy(buttons=(9,)))
peak = []
spin_for(1.5, joy(pad_forward=1.0), lambda: peak.append(wheel_speed()))
check('D-pad drives while held', max(peak) > 0 and max(peak) <= 340, f'(peak {max(peak)} mm/s)')
spin_for(1.0, joy())
check('D-pad is momentary: neutral stops the wheels (no cruise)', stopped(), f'({wheel_speed()} mm/s)')
spin_for(1.5, lambda: (joy()(), send(0.2, publisher=nav_cmd)()))
check('neutral joystick does not override cmd_vel_nav2', wheel_speed() > 0)
spin_for(1.5, joy())
check('cmd_vel_timeout still stops the robot while joystick messages stream', stopped())
spin_for(1.0, joy(buttons=(3,)))  # 누르고 있는 1 초 동안 배율은 한 번만 오른다
spin_for(0.2, joy())
peak = []
spin_for(1.5, joy(forward=1.0), lambda: peak.append(wheel_speed()))
check('held scale button counts once (2/3 m/s at full stick)', 600 < max(peak) <= 680, f'(peak {max(peak)} mm/s)')
spin_for(0.3, joy(buttons=(5,)))
spin_for(0.3, joy(buttons=(8,)))
spin_for(1.0, joy())

# --- 4. pose_reset and board restart odometry -------------------------------------
with board.lock:
    board.x_mm = 3000.0
spin_for(1.0)
mark = len(odoms)
pose_reset.publish(Int32(data=1))
spin_for(1.5)
after = [m for t, m in odoms[mark:]]
peak_vx = max(abs(m.twist.twist.linear.x) for m in after) if after else float('inf')
check('pose_reset: no twist spike', peak_vx < 0.5, f'(max |vx| {peak_vx:.2f} m/s)')
check('pose_reset: odometry back at origin', after and abs(after[-1].pose.pose.position.x) < 0.05)

spin_for(2.5)  # 보드 초기화는 2 초에 한 번까지
reboot_mark = reboot_far_from_origin()
odom_mark = len(odoms)
spin_for(2.5)
after = [m for t, m in odoms[odom_mark:]]
peak_vx = max(abs(m.twist.twist.linear.x) for m in after) if after else float('inf')
check('board restart: no twist spike', peak_vx < 0.5, f'(max |vx| {peak_vx:.2f} m/s)')
check('board restart: re-initialised (velocity mode, servo on)',
      any(t >= reboot_mark and p == b'11' for t, p in board.commands('CZ')) and len(servo_on_since(reboot_mark)) > 0)
spin_for(1.5, send(0.2))
check('drives after the board restart', wheel_speed() > 0)
spin_for(1.0, send(0.0))

# --- 5. servo-on rules when the board is re-initialised ------------------------------
board.servo_switch_on = False
spin_for(2.5)
mark = reboot_far_from_origin()
spin_for(2.5)
check('re-init keeps the servo off while the servo switch is OFF', reinit_without_servo_on(mark))
mark = time.monotonic()
board.servo_switch_on = True
spin_for(1.0)
check('servo switch ON energises the servo after re-init', len(servo_on_since(mark)) > 0)

servo_on.publish(Int32(data=2))
spin_for(2.5)
mark = reboot_far_from_origin()
spin_for(2.5)
check('re-init keeps the servo off after an operator servo off (web EMG)', reinit_without_servo_on(mark))
servo_on.publish(Int32(data=1))
spin_for(0.5)

power_status.publish(Int32(data=-10))
spin_for(2.5)
mark = reboot_far_from_origin()
spin_for(2.5)
check('re-init keeps the servo off while the power board is down', reinit_without_servo_on(mark))
power_status.publish(Int32(data=0))
servo_on.publish(Int32(data=1))
spin_for(0.5)

with board.lock:
    board.persistent_fault = True
    board.left_error = ord('6')
spin_for(5.0)
mark = reboot_far_from_origin()
spin_for(2.5)
check('re-init keeps the servo off while a motor fault is latched', reinit_without_servo_on(mark))
with board.lock:
    board.persistent_fault = False
    board.left_error = ord('0')
servo_on.publish(Int32(data=1))
spin_for(1.0)

# --- 6. services that toggle the servo ------------------------------------------------
spin_for(1.0, send(0.2))
mark = time.monotonic()
response = call(param_write, ParameterWrite.Request(num=6, data=50), send(0.2))
check('param_write_cmd is refused while driving', response is not None and not response.command_result
      and not [t for t, p in board.commands('DB') if t >= mark])
response = call(mode_change, SetMoveMode.Request(mode=0), send(0.2))
check('mode_change_cmd is refused while driving', response is not None and not response.command_result)
spin_for(1.0, send(0.0))
spin_for(0.5)
mark = time.monotonic()
response = call(param_write, ParameterWrite.Request(num=6, data=50))
toggles = [p for t, p in board.commands('DB') if t >= mark]
check('param_write_cmd works when idle and restores the servo', response is not None and response.command_result
      and toggles == [b'00', b'11'], f'({toggles})')

# --- 7. silent and noisy board ------------------------------------------------------
with board.lock:
    board.responding = False
spin_for(0.5)
mark = time.monotonic()
spin_for(3.0)
polls = len([t for t, p in board.commands('AC') if t >= mark])
velocity = len([t for t, p in board.commands('BV') if t >= mark])
check('silent board: loop keeps polling (one timeout per cycle)', polls >= 9, f'({polls} polls in 3 s, {velocity} BV)')
spin_for(1.0)  # 연속 실패 15번이면 끊김으로 보고 포트를 다시 연다
mark = time.monotonic()
with board.lock:
    board.responding = True
spin_for(4.0)
check('board answering again is re-initialised (velocity mode, servo on)',
      any(t >= mark and p == b'11' for t, p in board.commands('CZ')) and len(servo_on_since(mark)) > 0)

with board.lock:
    board.responding = False
board.noise = True
spin_for(0.5)
mark = time.monotonic()
spin_for(3.0)
polls = len([t for t, p in board.commands('AC') if t >= mark])
future = params.get_parameters(['bumper_stop'])
rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
check('noise without STX does not freeze the loop', polls >= 6 and future.done(), f'({polls} polls in 3 s)')
board.noise = False
with board.lock:
    board.responding = True
spin_for(5.0)
mark = len(odoms)
spin_for(1.0)
check('odometry resumes after the noise stops', len(odoms) - mark > 20, f'({len(odoms) - mark} msgs)')

proc.send_signal(signal.SIGINT)
proc.wait(timeout=10)
node.destroy_node()
rclpy.shutdown()
if os.path.exists(SCALE_FILE):
    os.remove(SCALE_FILE)
failed = [n for n, ok in results if not ok]
print(f'\n{len(results) - len(failed)}/{len(results)} passed', flush=True)
sys.exit(1 if failed else 0)
