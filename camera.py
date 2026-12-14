#!/usr/bin/env python3
"""Minimal zero-dependency Linux V4L2 camera driver (MJPG/YUYV mmap + drain thread).

Two read primitives:
  latest() -> O(1) non-blocking (bytes, ts_monotonic, seq) for real-time loops / VLAs
  snap()   -> blocks for a brand-new post-call frame (bytes) with zero stale USB buffer lag
"""
import ctypes, fcntl, glob, mmap, os, select, sys, threading, time
from ctypes import Structure, Union, c_byte, c_char, c_int, c_int32, c_long, c_uint8, c_uint32, c_ulong

CAPTURE, MMAP = 1, 1
CAP_CAPTURE, CAP_STREAMING, CAP_DEV = 0x1, 0x04000000, 0x80000000
CID_GAIN, CID_SHARPNESS = 0x00980913, 0x0098091B
CID_EXPOSURE_AUTO, CID_EXPOSURE_ABS, CID_EXPOSURE_AUTO_PRIORITY = 0x009A0901, 0x009A0902, 0x009A0903


def _ioc(d, nr, c): return (d << 30) | (ord("V") << 8) | nr | (ctypes.sizeof(c) << 16)
def _fourcc(s: str) -> int: return int.from_bytes(s.encode("ascii")[:4], "little")


# Linux 64-bit V4L2 kernel ABI structs (_p = 8-byte alignment padding)
class _Cap(Structure):
    _fields_ = [("driver", c_char * 16), ("card", c_char * 32), ("bus", c_char * 32),
                ("version", c_uint32), ("caps", c_uint32), ("device_caps", c_uint32), ("_r", c_uint32 * 3)]
class _Pix(Structure):
    _fields_ = [(k, c_uint32) for k in ("w", "h", "fmt", "field", "bpl", "sz", "cs", "priv", "flags", "enc", "q", "xf")]
class _Fmt(Structure):
    _fields_ = [("type", c_uint32), ("_p", c_uint32), ("pix", _Pix), ("_r", c_byte * (200 - ctypes.sizeof(_Pix)))]
class _Parm(Structure):
    _fields_ = [("type", c_uint32), ("cap", c_uint32), ("mode", c_uint32), ("num", c_uint32), ("den", c_uint32),
                ("_r", c_byte * (200 - 16))]
class _Ctrl(Structure):
    _fields_ = [("id", c_uint32), ("value", c_int32)]
class _ReqBufs(Structure):
    _fields_ = [("count", c_uint32), ("type", c_uint32), ("mem", c_uint32), ("caps", c_uint32), ("_r", c_uint32)]
class _BufM(Union):
    _fields_ = [("offset", c_uint32), ("userptr", c_ulong), ("fd", c_int32)]
class _Buf(Structure):
    _fields_ = [("index", c_uint32), ("type", c_uint32), ("bytesused", c_uint32), ("flags", c_uint32),
                ("field", c_uint32), ("_p", c_uint32), ("tv_s", c_long), ("tv_us", c_long), ("_tc", c_uint8 * 16),
                ("seq", c_uint32), ("mem", c_uint32), ("m", _BufM), ("length", c_uint32), ("_r", c_uint32 * 2)]

VIDIOC_QUERYCAP, VIDIOC_S_FMT, VIDIOC_REQBUFS, VIDIOC_QUERYBUF = _ioc(2, 0, _Cap), _ioc(3, 5, _Fmt), _ioc(3, 8, _ReqBufs), _ioc(3, 9, _Buf)
VIDIOC_QBUF, VIDIOC_DQBUF, VIDIOC_STREAMON, VIDIOC_STREAMOFF = _ioc(3, 15, _Buf), _ioc(3, 17, _Buf), _ioc(1, 18, c_int), _ioc(1, 19, c_int)
VIDIOC_S_PARM, VIDIOC_G_CTRL, VIDIOC_S_CTRL = _ioc(3, 22, _Parm), _ioc(3, 27, _Ctrl), _ioc(3, 28, _Ctrl)


def list_cameras() -> list[dict[str, str]]:
    """Discover V4L2 video-capture cameras (excludes metadata nodes), with stable by-id symlinks."""
    by_id = {os.path.realpath(p): p for p in sorted(glob.glob("/dev/v4l/by-id/*"))}
    cams = []
    for dev in sorted(glob.glob("/dev/video*"), key=lambda p: (len(p), p)):
        try:
            fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        except OSError:
            continue
        try:
            cap = _Cap()
            fcntl.ioctl(fd, VIDIOC_QUERYCAP, cap)
            flags = cap.device_caps if (cap.caps & CAP_DEV) else cap.caps
            if (flags & (CAP_CAPTURE | CAP_STREAMING)) == (CAP_CAPTURE | CAP_STREAMING):
                cams.append({"dev": dev, "by_id": by_id.get(os.path.realpath(dev), ""),
                             "card": cap.card.decode("utf-8", "replace").strip(),
                             "bus": cap.bus.decode("utf-8", "replace").strip()})
        except OSError:
            pass
        finally:
            os.close(fd)
    return cams


def resolve(device: str | int | None = None) -> str:
    """Resolve None, index (0), path (/dev/video0), or substring ('Innomaker', 'HHWei') -> path."""
    if isinstance(device, int): return f"/dev/video{device}"
    if device and os.path.exists(device): return device
    cams = list_cameras()
    if not cams: raise FileNotFoundError("No V4L2 capture cameras found.")
    if not device: return cams[0]["by_id"] or cams[0]["dev"]
    for c in cams:
        if device.lower() in f"{c['by_id']} {c['card']} {c['dev']}".lower():
            return c["by_id"] or c["dev"]
    raise FileNotFoundError(f"Camera {device!r} not found. Available: {[c['card'] for c in cams]}")


class Camera:
    """Streaming V4L2 camera with background drain thread: O(1) `latest()` and fresh `snap()`."""

    def __init__(self, device: str | int | None = None, width: int = 640, height: int = 480,
                 fps: int = 30, fmt: str = "MJPG", buffers: int = 3, fixed_fps: bool = True):
        self.path, self.fmt = resolve(device), fmt.upper()
        self._fd, self._mms, self._streaming = -1, [], False
        self._cond, self._stop = threading.Condition(), threading.Event()
        self._frame: tuple[bytes, float, int] | None = None
        self._seq, self._err, self._thread = 0, None, None
        try:
            self._fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK)
            f = _Fmt(type=CAPTURE)
            f.pix.w, f.pix.h, f.pix.fmt = width, height, _fourcc(self.fmt)
            fcntl.ioctl(self._fd, VIDIOC_S_FMT, f)
            self.width, self.height = int(f.pix.w), int(f.pix.h)
            self.fmt = f.pix.fmt.to_bytes(4, "little").decode("ascii", "replace")
            try: fcntl.ioctl(self._fd, VIDIOC_S_PARM, _Parm(type=CAPTURE, num=1, den=max(1, int(fps))))
            except OSError: pass
            if fixed_fps:
                try: self.set_ctrl(CID_EXPOSURE_AUTO_PRIORITY, 0)
                except OSError: pass
            req = _ReqBufs(count=buffers, type=CAPTURE, mem=MMAP)
            fcntl.ioctl(self._fd, VIDIOC_REQBUFS, req)
            for i in range(req.count):
                b = _Buf(index=i, type=CAPTURE, mem=MMAP)
                fcntl.ioctl(self._fd, VIDIOC_QUERYBUF, b)
                self._mms.append(mmap.mmap(self._fd, b.length, mmap.MAP_SHARED,
                                           mmap.PROT_READ | mmap.PROT_WRITE, offset=b.m.offset))
                fcntl.ioctl(self._fd, VIDIOC_QBUF, b)
            fcntl.ioctl(self._fd, VIDIOC_STREAMON, c_int(CAPTURE))
            self._streaming = True
            self._thread = threading.Thread(target=self._drain, daemon=True)
            self._thread.start()
        except Exception:
            self.close()
            raise

    def set_ctrl(self, ctrl_id: int, value: int) -> None:
        """Set a V4L2 control (e.g. exposure, brightness, white balance)."""
        fcntl.ioctl(self._fd, VIDIOC_S_CTRL, _Ctrl(id=ctrl_id, value=int(value)))

    def _drain(self) -> None:
        is_mjpg = self.fmt == "MJPG"
        try:
            while not self._stop.is_set():
                r, _, _ = select.select([self._fd], [], [], 0.05)
                if not r: continue
                b = _Buf(type=CAPTURE, mem=MMAP)
                fcntl.ioctl(self._fd, VIDIOC_DQBUF, b)
                ts, raw = time.monotonic(), self._mms[b.index][:b.bytesused]
                fcntl.ioctl(self._fd, VIDIOC_QBUF, b)
                if not raw or (b.flags & 0x40): continue
                if is_mjpg:
                    if raw[:2] != b"\xff\xd8" or (eoi := raw.rfind(b"\xff\xd9")) == -1:
                        continue
                    raw = raw[:eoi + 2]
                with self._cond:
                    self._seq += 1
                    self._frame = (raw, ts, self._seq)
                    self._cond.notify_all()
        except Exception as e:
            if not self._stop.is_set():
                with self._cond:
                    self._err = e
                    self._cond.notify_all()

    def _wait(self, min_seq: int | None, timeout: float) -> tuple[bytes, float, int]:
        end = time.monotonic() + timeout
        with self._cond:
            target = (self._seq + 1) if min_seq is None else min_seq
            while self._seq < target and self._err is None and not self._stop.is_set():
                if (rem := end - time.monotonic()) <= 0:
                    raise TimeoutError(f"Camera {self.path} timed out waiting for frame")
                self._cond.wait(rem)
            if self._err is not None: raise RuntimeError(f"Camera {self.path} stream error: {self._err}") from self._err
            if self._stop.is_set() or self._frame is None: raise RuntimeError(f"Camera {self.path} closed")
            return self._frame

    def latest(self, timeout: float = 2.0) -> tuple[bytes, float, int]:
        """Non-blocking O(1) latest (bytes, ts_monotonic, seq); waits once until first frame."""
        return self._frame if self._frame is not None else self._wait(1, timeout)

    def snap(self, timeout: float = 2.0) -> bytes:
        """Block for a brand-new frame captured strictly after this call (zero stale buffer lag)."""
        return self._wait(None, timeout)[0]

    def get_ctrl(self, cid: int) -> int | None:
        """Read a V4L2 control value, or None if unsupported."""
        c = _Ctrl(id=cid)
        try: fcntl.ioctl(self._fd, VIDIOC_G_CTRL, c); return c.value
        except OSError: return None

    def set_ctrl(self, cid: int, val: int) -> bool:
        """Write a V4L2 control value; returns True on success."""
        try: fcntl.ioctl(self._fd, VIDIOC_S_CTRL, _Ctrl(id=cid, value=int(val))); return True
        except OSError: return False

    def close(self) -> None:
        self._stop.set()
        with self._cond: self._cond.notify_all()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._streaming and self._fd >= 0:
            try: fcntl.ioctl(self._fd, VIDIOC_STREAMOFF, c_int(CAPTURE))
            except OSError: pass
            self._streaming = False
        for m in self._mms: m.close()
        self._mms.clear()
        if self._fd >= 0:
            try: os.close(self._fd)
            except OSError: pass
            self._fd = -1

    def __enter__(self) -> "Camera": return self
    def __exit__(self, *_) -> None: self.close()


def _pop_wh(args: list[str]) -> tuple[int, int]:
    if args and len(p := args[-1].lower().split("x")) == 2 and all(s.isdigit() for s in p):
        args.pop()
        return int(p[0]), int(p[1])
    return 640, 480


def _cli() -> None:
    cmd, *args = sys.argv[1:] or ["list"]
    if cmd == "list":
        for c in list_cameras():
            print(f"{c['dev']:<12}  {c['bus']:<22}  {c['card']}\n  by-id: {c['by_id'] or '(none)'}")
    elif cmd == "snap":
        wh = _pop_wh(args)
        dev, out = (args[0] if args else None), (args[1] if len(args) >= 2 else "snap.jpg")
        with Camera(dev, *wh) as cam:
            cam.latest()
            time.sleep(0.8)  # let cold auto-exposure settle
            data = cam.snap()
        with open(out, "wb") as f: f.write(data)
        print(f"Saved {out} ({cam.width}x{cam.height} {cam.fmt}, {len(data)/1024:.1f} KB) from {cam.path}")
    elif cmd == "bench":
        wh = _pop_wh(args)
        cams = [Camera(t, *wh) for t in (args or [c["by_id"] or c["dev"] for c in list_cameras()])]
        try:
            for c in cams: c.latest()
            t0, seq0 = time.monotonic(), [c.latest()[2] for c in cams]
            time.sleep(2.0)
            dt = time.monotonic() - t0
            for c, s0 in zip(cams, seq0):
                data, _, s1 = c.latest()
                ok = (c.fmt != "MJPG") or (data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9")
                print(f"{os.path.basename(c.path):<55} {c.width}x{c.height} {c.fmt} | "
                      f"{(s1 - s0)/dt:5.1f} fps | {len(data)/1024:5.1f} KB | valid={ok}")
        finally:
            for c in cams: c.close()
    else:
        sys.exit("Usage: camera.py [list | snap [DEV] [OUT.jpg] [WxH] | bench [DEV ...] [WxH]]")


if __name__ == "__main__":
    _cli()
