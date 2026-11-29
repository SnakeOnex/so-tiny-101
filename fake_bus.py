#!/usr/bin/env python3
"""Zero-dependency PTY emulator for 6x Feetech STS3215 servos (SO-101 fake bus)."""
import argparse, json, os, pty, select, sys, termios, time

INST_PING, INST_READ, INST_WRITE, INST_REG_WRITE, INST_ACTION = 0x01, 0x02, 0x03, 0x04, 0x05
INST_SYNC_WRITE, BROADCAST_ID = 0x83, 0xFE
DEFAULT_CALIB = next(
    (p for p in (
        os.environ.get("SO101_CALIB"),
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json"),
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.example.json"),
        os.path.expanduser("~/fun/lerobot/calibration/robots/so101_follower/my_awesome_follower_arm.json"),
    ) if p and os.path.isfile(p)),
    None,
)

def decode_sm(raw: int, bit: int) -> int:
    mag = raw & ((1 << bit) - 1)
    return -mag if (raw >> bit) & 1 else mag

def encode_sm(val: int, bit: int) -> int:
    return ((1 if val < 0 else 0) << bit) | (abs(val) & ((1 << bit) - 1))

def pack_status(mid: int, err: int = 0, params: bytes = b"") -> bytes:
    body = bytes([mid, len(params) + 2, err]) + params
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

class FakeServo:
    def __init__(self, mid: int, calib: dict | None = None):
        self.id = mid
        self.mem = bytearray(90)
        self.staged: tuple[int, bytes] | None = None
        self.mem[0], self.mem[1] = 3, 10               # firmware 3.10
        self.mem[3:5] = (777).to_bytes(2, "little")    # STS3215 model 777
        self.mem[5] = mid
        self.mem[62] = 74                              # 7.4V
        self.mem[63] = 32                              # 32C
        homing = calib["homing_offset"] if calib else 0
        rmin = calib["range_min"] if calib else 0
        rmax = calib["range_max"] if calib else 4095
        self._set16(9, rmin)
        self._set16(11, rmax)
        self._set16(31, encode_sm(homing, 11))
        self.actual_pos = (2047 + homing) % 4096
        self._sync_present()

    def _get16(self, addr: int) -> int:
        return int.from_bytes(self.mem[addr : addr + 2], "little")

    def _set16(self, addr: int, val: int) -> None:
        self.mem[addr : addr + 2] = (val & 0xFFFF).to_bytes(2, "little")

    def _homing(self) -> int:
        return decode_sm(self._get16(31), 11)

    def _sync_present(self) -> None:
        pos = (self.actual_pos - self._homing()) % 4096
        self._set16(56, pos)

    def write(self, addr: int, data: bytes) -> None:
        self.mem[addr : addr + len(data)] = data
        if addr <= 32 < addr + len(data) or addr == 31:
            self._sync_present()
        if addr <= 42 < addr + len(data) and self.mem[40]:
            self.mem[66] = 1  # moving

    def step(self) -> None:
        if not self.mem[40]:  # torque disabled
            self.mem[66] = 0
            self._set16(58, 0)
            return
        goal = decode_sm(self._get16(42), 15)
        cur = (self.actual_pos - self._homing()) % 4096
        diff = goal - cur
        if abs(diff) <= 2:
            self.actual_pos = (goal + self._homing()) % 4096
            self.mem[66] = 0
            self._set16(58, 0)
        else:
            step = max(-120, min(120, diff))
            self.actual_pos = (self.actual_pos + step) % 4096
            self.mem[66] = 1
            self._set16(58, encode_sm(step * 10, 15))
        self._sync_present()

class FakeBus:
    def __init__(self, calib_path: str | None = DEFAULT_CALIB, echo: bool = True, dup: bool = True):
        cal_by_id = {}
        if calib_path and os.path.isfile(calib_path):
            with open(calib_path) as f:
                for entry in json.load(f).values():
                    cal_by_id[entry["id"]] = entry
        self.servos = {mid: FakeServo(mid, cal_by_id.get(mid)) for mid in range(1, 7)}
        self.echo, self.dup = echo, dup
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        attrs = termios.tcgetattr(self.slave)
        attrs[0] = attrs[1] = attrs[3] = 0
        termios.tcsetattr(self.slave, termios.TCSANOW, attrs)
        self.buf = bytearray()

    def _handle_packet(self, mid: int, instr: int, params: bytes) -> bytes | None:
        if instr == INST_SYNC_WRITE and mid == BROADCAST_ID and len(params) >= 2:
            addr, item_len = params[0], params[1]
            i = 2
            while i + 1 + item_len <= len(params):
                sid = params[i]
                data = bytes(params[i + 1 : i + 1 + item_len])
                if sid in self.servos:
                    self.servos[sid].write(addr, data)
                i += 1 + item_len
            return None
        if instr == INST_ACTION:
            targets = self.servos.values() if mid == BROADCAST_ID else ([self.servos[mid]] if mid in self.servos else [])
            for s in targets:
                if s.staged:
                    s.write(*s.staged)
                    s.staged = None
            return None if mid == BROADCAST_ID else pack_status(mid)
        s = self.servos.get(mid)
        if not s:
            return None
        if instr == INST_PING:
            return pack_status(mid)
        if instr == INST_READ and len(params) == 2:
            addr, n = params[0], params[1]
            s._sync_present()
            return pack_status(mid, 0, bytes(s.mem[addr : addr + n]))
        if instr == INST_WRITE and len(params) >= 1:
            s.write(params[0], bytes(params[1:]))
            return pack_status(mid)
        if instr == INST_REG_WRITE and len(params) >= 1:
            s.staged = (params[0], bytes(params[1:]))
            return pack_status(mid)
        return None

    def serve_once(self, timeout: float = 0.01) -> None:
        for s in self.servos.values():
            s.step()
        if not select.select([self.master], [], [], timeout)[0]:
            return
        chunk = os.read(self.master, 512)
        if not chunk:
            return
        if self.echo:
            os.write(self.master, chunk)
        self.buf.extend(chunk)
        i = 0
        while i + 5 < len(self.buf):
            if self.buf[i] != 0xFF or self.buf[i + 1] != 0xFF or self.buf[i + 2] == 0xFF:
                i += 1
                continue
            length = self.buf[i + 3]
            if length < 2:
                i += 1
                continue
            end = i + 4 + length
            if end > len(self.buf):
                break
            if ((~sum(self.buf[i + 2 : end - 1])) & 0xFF) == self.buf[end - 1]:
                mid, instr = self.buf[i + 2], self.buf[i + 4]
                params = bytes(self.buf[i + 5 : end - 1])
                reply = self._handle_packet(mid, instr, params)
                if reply:
                    os.write(self.master, reply)
                    if self.dup:  # simulate Feetech duplicate latency status packet
                        os.write(self.master, reply)
                i = end
            else:
                i += 1
        del self.buf[:i]

    def close(self) -> None:
        os.close(self.master)
        os.close(self.slave)

def main() -> None:
    ap = argparse.ArgumentParser(description="Fake SO-101 Feetech bus over PTY")
    ap.add_argument("--calib", default=DEFAULT_CALIB)
    ap.add_argument("--no-echo", action="store_true", help="Disable half-duplex TX echo")
    ap.add_argument("--no-dup", action="store_true", help="Disable duplicate status packets")
    args = ap.parse_args()
    bus = FakeBus(args.calib, echo=not args.no_echo, dup=not args.no_dup)
    print(f"Fake SO-101 bus listening on {bus.port} (echo={bus.echo}, dup={bus.dup})", flush=True)
    try:
        while True:
            bus.serve_once()
    except KeyboardInterrupt:
        pass
    finally:
        bus.close()

if __name__ == "__main__":
    main()
