"""Simulated TETRA power board on a pseudo-terminal, speaking the same packet protocol as power_module.c."""
import os
import threading
import time

STX, ETX = 0x02, 0x03


def lrc(data):
    v = 0
    for b in data:
        v ^= b
    return v


class FakePowerBoard:
    def __init__(self):
        self.master, slave = os.openpty()
        self.path = os.ttyname(slave)
        self._slave = slave
        self.responding = True
        # Sonar 0..3 in mm (D_L, R_L, R_R, D_R). The real board reports its max distance (500) when nothing is detected
        self.sonar_mm = [500, 500, 500, 500]
        # VR: 전원 보드 버전 8글자, 옵션 보드(리프트·컨베이어)가 있으면 그 뒤에 프레임 하나 더 (실기 H: "42609190" 다음 "52605280")
        self.power_version = b'42609190'
        self.option_version = b'52605280'
        # 명령별 처리 결과 FLAG (없으면 0x30 성공). 예: {'CN': 0x32} 는 리프트 명령을 거절하는 보드
        self.reply_flags = {}
        self.log = []
        threading.Thread(target=self._run, daemon=True).start()

    def _binary(self, data):
        body = bytes([STX]) + len(data).to_bytes(2, 'big') + data + bytes([ETX])
        os.write(self.master, body + bytes([lrc(data)]))

    def _run(self):
        while True:
            b = os.read(self.master, 1)
            if b[0] != STX:
                continue
            payload = b''
            while True:
                c = os.read(self.master, 1)
                if c[0] == ETX:
                    break
                payload += c
            os.read(self.master, 1)  # LRC
            cmd = payload[:2].decode('latin1')
            self.log.append((time.monotonic(), cmd))
            if not self.responding:
                continue
            if cmd == 'PQ':
                # The status packet carries sonar 1, 2, 3 and then 0 (see power_read_tetra)
                words = [85, 252, 15, 1, 0, 0] + self.sonar_mm[1:] + self.sonar_mm[:1]
                self._binary(b''.join(w.to_bytes(2, 'big') for w in words))
            elif cmd == 'VR':
                frames = [self.power_version] + ([self.option_version] if self.option_version else [])
                for version in frames:
                    body = version + bytes([ETX])
                    os.write(self.master, bytes([STX]) + body + bytes([lrc(body)]))
            elif cmd == 'PD':
                self._binary(b''.join(w.to_bytes(2, 'big') for w in [252] + [0] * 11))
            else:
                frame = bytes([STX, self.reply_flags.get(cmd, 0x30), ETX])
                os.write(self.master, frame + bytes([lrc(frame[1:])]))
