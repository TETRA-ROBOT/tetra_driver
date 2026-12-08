"""DualSense joystick scenarios of the real tetra_wheel_driver node (joy_profile:=dualsense) against FakeDriveBoard.

L1 deadman, R1 turbo bounded by max_linear_velocity, releasing L1 stops, /joy going silent while driving stops
(joy_timeout, with cmd_vel_timeout disabled so only the joystick watchdog can stop it), a stale held L1 after the gap
does not move the robot, and EMG still wins over the joystick.
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy

sys.path.insert(0, os.path.dirname(__file__))
from fake_drive_board import FakeDriveBoard  # noqa: E402

WS = os.environ['WS']
LOG_DIR = os.environ.get('LOG_DIR', '/tmp')
L1, R1 = 9, 10  # SDL GameController 버튼 번호 (game_controller_node)
results = []


def check(name, ok, detail=''):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


board = FakeDriveBoard()
SCALE_FILE = os.path.join(LOG_DIR, f'wheel_odom_scale_dualsense_{os.getpid()}.txt')
exe = os.path.join(WS, 'install/tetra_wheel_driver/lib/tetra_wheel_driver/tetra_wheel_driver')
proc = subprocess.Popen([exe, '--ros-args', '-p', f'port:={board.path}', '-p', 'robot_model:=m',
                         '-p', f'odom_scale_file:={SCALE_FILE}', '-p', 'joy_profile:=dualsense',
                         '-p', 'joy_linear_speed:=0.3', '-p', 'joy_turbo_scale:=3.0',
                         '-p', 'max_linear_velocity:=0.6', '-p', 'cmd_vel_timeout:=0.0'],
                        stdout=open(os.path.join(LOG_DIR, 'tetra_wheel_driver_dualsense_test.log'), 'w'),
                        stderr=subprocess.STDOUT)

rclpy.init()
node = rclpy.create_node('wheel_driver_dualsense_test')
odoms = []
node.create_subscription(Odometry, 'odom', lambda m: odoms.append(m), 50)
joy_pub = node.create_publisher(Joy, 'joy', 10)
manual_cmd = node.create_publisher(Twist, 'cmd_vel_manual', 10)


def spin_for(seconds, publish=None, sample=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if publish:
            publish()
        rclpy.spin_once(node, timeout_sec=0.03)
        if sample:
            sample()


def joy(forward=0.0, buttons=()):
    def publish():
        msg = Joy()
        msg.axes = [0.0, forward, 0.0, 0.0, 0.0, 0.0]
        msg.buttons = [1 if i in buttons else 0 for i in range(21)]
        joy_pub.publish(msg)
    return publish


def wheel_speed():
    with board.lock:
        return (board.left_mm_s + board.right_mm_s) / 2.0


def stopped():
    return wheel_speed() == 0.0


end = time.monotonic() + 10.0
while len(odoms) < 5 and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
check('driver started with joy_profile:=dualsense', len(odoms) >= 5)

spin_for(1.0, joy(forward=1.0, buttons=(L1,)))
check('L1 that was never seen released is not trusted', stopped())
spin_for(1.0, joy(forward=1.0))
check('stick without L1 does not move', stopped())
spin_for(0.3, joy())
peak = []
spin_for(1.5, joy(forward=1.0, buttons=(L1,)), lambda: peak.append(wheel_speed()))
check('L1 + left stick drives at joy_linear_speed', 250 <= max(peak) <= 310, f'(peak {max(peak)} mm/s)')
peak = []
spin_for(1.5, joy(forward=1.0, buttons=(L1, R1)), lambda: peak.append(wheel_speed()))
check('R1 turbo is capped by max_linear_velocity', 500 <= max(peak) <= 610, f'(peak {max(peak)} mm/s)')
spin_for(1.5, joy(forward=1.0))
check('releasing L1 stops the robot', stopped())

spin_for(0.3, joy())
spin_for(1.5, joy(forward=1.0, buttons=(L1,)))
moving = wheel_speed() > 0
mark = time.monotonic()
stop_after = []
spin_for(2.0, None, lambda: stop_after.append(time.monotonic() - mark) if stopped() and not stop_after else None)
check('/joy going silent while driving stops the robot (joy_timeout)', moving and bool(stop_after),
      f'(stopped after {stop_after[0] if stop_after else "never"} s)')
spin_for(1.0, joy(forward=1.0, buttons=(L1,)))
check('L1 still held after the gap does not move the robot', stopped())
spin_for(0.3, joy())
spin_for(1.5, joy(forward=1.0, buttons=(L1,)))
check('releasing and pressing L1 again drives', wheel_speed() > 0)

board.emg = True
spin_for(1.0, joy(forward=1.0, buttons=(L1,)))
check('EMG stops the wheels while the joystick drives', stopped())
board.emg = False
moved = []
spin_for(1.5, joy(forward=1.0, buttons=(L1,)), lambda: moved.append(wheel_speed() != 0))
check('after EMG release the held stick does not move the robot', not any(moved))
spin_for(0.5, joy(buttons=(L1,)))
spin_for(1.5, joy(forward=1.0, buttons=(L1,)))
check('drives after a neutral stick following EMG release', wheel_speed() > 0)
spin_for(1.0, joy())

proc.send_signal(signal.SIGINT)
proc.wait(timeout=10)
node.destroy_node()
rclpy.shutdown()
if os.path.exists(SCALE_FILE):
    os.remove(SCALE_FILE)
failed = [n for n, ok in results if not ok]
print(f'\n{len(results) - len(failed)}/{len(results)} passed', flush=True)
sys.exit(1 if failed else 0)
