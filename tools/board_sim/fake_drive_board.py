"""Simulated TETRA drive board on a pseudo-terminal, speaking the same packet protocol as drive_module.c."""
import math
import os
import threading
import time

STX, ETX = 0x02, 0x03
FLAG_OK = 0x30


def lrc(data):
    value = 0
    for b in data:
        value ^= b
    return value


class FakeDriveBoard:
    def __init__(self, wheel_distance=0.4330):
        self.master, slave = os.openpty()
        self.path = os.ttyname(slave)
        self._slave = slave  # keep open so the device stays alive
        self.wheel_distance = wheel_distance
        self.x_mm = 0.0
        self.y_mm = 0.0
        self.theta_rad = 0.0
        self.left_mm_s = 0
        self.right_mm_s = 0
        self.servo = False
        self.left_error = ord('0')
        self.right_error = ord('0')
        self.responding = True
        # 구형 M 구동보드: velocity2 응답이 16바이트(속도 4바이트 없음)이고, 비상정지 동안 주행 명령을 FLAG_FAIL 로 거부한다
        self.legacy_frame = False
        self.emg = False
        # 뒤쪽 서보 스위치 (bumper_data 0x02 = OFF). 서보가 실제로 켜졌는지(self.servo)와는 따로다
        self.servo_switch_on = True
        # 범퍼 비트: 0x01 앞, 0x08 뒤 ('AA' 응답의 [7] 하위 니블)
        self.bumper = 0
        # 속도 모드('CZ' 11). 펌웨어를 새로 올렸거나 다시 켜진 보드는 속도 모드가 아니라 BV 를 FLAG_FAIL 로 거부한다
        self.velocity_mode = True
        # STX 가 아닌 바이트를 쉬지 않고 보낸다 (배선 잡음, 잘못 붙은 장치)
        self.noise = False
        self.log = []  # (time, command, payload)
        self.lock = threading.Lock()
        self._last = time.monotonic()
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()
        threading.Thread(target=self._noise_loop, daemon=True).start()

    # --- helpers -------------------------------------------------------------
    def commands(self, name):
        with self.lock:
            return [(t, p) for t, c, p in self.log if c == name]

    def reboot(self):
        """순간 정전: 오도메트리가 0 으로, 서보가 꺼지고 속도 모드가 풀린 채 다시 켜진다"""
        with self.lock:
            self.x_mm = self.y_mm = 0.0
            self.theta_rad = 0.0
            self.servo = False
            self.velocity_mode = False
            self.left_mm_s = self.right_mm_s = 0

    def _integrate(self):
        now = time.monotonic()
        dt = now - self._last
        self._last = now
        if not self.servo:
            return
        v = (self.left_mm_s + self.right_mm_s) / 2.0
        w = (self.right_mm_s - self.left_mm_s) / 1000.0 / self.wheel_distance
        self.x_mm += v * math.cos(self.theta_rad) * dt
        self.y_mm += v * math.sin(self.theta_rad) * dt
        self.theta_rad = (self.theta_rad + w * dt) % (2 * math.pi)

    def _send(self, body):
        frame = bytes([STX]) + body + bytes([ETX])
        frame += bytes([lrc(frame[1:])])
        os.write(self.master, frame)

    def _read_exact(self, n):
        data = b''
        while len(data) < n:
            data += os.read(self.master, n - len(data))
        return data

    def _noise_loop(self):
        while not self._stop:
            if not self.noise:
                time.sleep(0.01)
                continue
            try:
                os.write(self.master, b'A' * 64)
            except OSError:
                time.sleep(0.01)

    # --- protocol ------------------------------------------------------------
    def _run(self):
        while not self._stop:
            b = os.read(self.master, 1)
            if b[0] != STX:
                continue
            cmd = self._read_exact(2).decode('latin1')
            if cmd == 'BV':
                payload = self._read_exact(6)[:4]  # 4 data bytes, ETX, LRC
            else:
                payload = b''
                while True:
                    c = self._read_exact(1)
                    if c[0] == ETX:
                        break
                    payload += c
                self._read_exact(1)  # LRC
            with self.lock:
                self.log.append((time.monotonic(), cmd, payload))
                self._integrate()
                if self.responding:
                    self._handle(cmd, payload)

    def _handle(self, cmd, payload):
        if cmd == 'BV':
            def speed(hi, lo):
                mag = ((hi & 0x7F) << 8) | lo
                return -mag if hi & 0x80 else mag
            self.left_mm_s = speed(payload[0], payload[1])
            self.right_mm_s = speed(payload[2], payload[3])

            def signed32(value):
                mag = int(abs(value)) & 0x7FFFFFFF
                raw = mag | (0x80000000 if value < 0 else 0)
                return raw.to_bytes(4, 'big')
            if self.emg or not self.velocity_mode:
                self.left_mm_s = self.right_mm_s = 0
                os.write(self.master, bytes([STX, 0x32, ETX, lrc([0x32, ETX])]))
                return
            theta = int(round(math.degrees(self.theta_rad) * 10)) % 3600
            body = bytes([FLAG_OK]) + signed32(self.x_mm) + signed32(self.y_mm)
            body += theta.to_bytes(2, 'big') + (b'' if self.legacy_frame else b'\x00\x00\x00\x00') + bytes([0x00, 0x00])
            frame = bytes([STX]) + body + bytes([ETX])
            frame += bytes([lrc(frame[1:])])
            assert len(frame) == (16 if self.legacy_frame else 20)
            os.write(self.master, frame)
        elif cmd == 'AA':
            # [3] left error, [5] right error, [6],[7] bumper nibbles (servo switch bit 0x02 = off), [8] emg
            # 구형 M 에는 서보 스위치가 없어 이 비트가 늘 0 이다
            servo_bit = 0x00 if self.servo_switch_on or self.legacy_frame else 0x02
            left = ord('1') if self.emg else self.left_error
            right = ord('1') if self.emg else self.right_error
            body = bytes([FLAG_OK, ord('0'), left, ord('0'), right, 0x00, servo_bit | self.bumper, 0x01 if self.emg else 0x00])
            self._send(body)
        elif cmd == 'AC' and payload == b'1':
            theta = int(round(math.degrees(self.theta_rad) * 10)) % 3600
            body = bytes([FLAG_OK]) + b'%10d%10d%10d' % (int(self.x_mm), int(self.y_mm), theta)
            self._send(body)
        elif cmd == 'XL':
            self._send(bytes([FLAG_OK]) + b'50')
        elif cmd == 'VR':
            frame = bytes([STX]) + b'12605130' + bytes([ETX])
            frame += bytes([lrc(frame[1:])])
            os.write(self.master, frame)
        else:
            if cmd == 'DB':
                self.servo = payload == b'11'
            elif cmd == 'CZ':
                self.velocity_mode = payload == b'11'
            elif cmd == 'CG':
                self.left_error = ord('0') if self.left_error == ord('6') and not self.persistent_fault else self.left_error
            elif cmd == 'CX':
                self.x_mm = self.y_mm = 0.0
                self.theta_rad = 0.0
            self._send(bytes([FLAG_OK]))

    persistent_fault = False
