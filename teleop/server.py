#!/usr/bin/env python3
"""Local browser to OpenOCD bridge. Never flash or reset the target."""
import json
import math
import secrets
import struct
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import socket
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build/Teleop"
HOST = "127.0.0.1:8765"
PAGE = Path(__file__).with_name("index.html").read_bytes()


def symbols():
    output = subprocess.check_output(
        ["arm-none-eabi-nm", BUILD / "nailong_control.elf"], text=True)
    return {row[2]: "0x" + row[0] for line in output.splitlines()
            if len(row := line.split()) == 3 and row[1] == "B"}


def encode_command(mode, a, b, c):
    if any(type(n) is not int for n in (a, b, c)):
        raise ValueError("Expected integer parameters")
    if mode == "drive" and max(abs(a), abs(b)) <= 300 and abs(c) <= 60:
        return (a & 0x3ff) | ((b & 0x3ff) << 10) | ((c & 0xff) << 20)
    if c == 0:
        if mode == "auto" and 0 <= a < 3600 and 10 <= b <= 3000:
            return 0x80000000 | (a << 12) | b
        if mode == "arc" and 10 <= abs(a) <= 3600 and 50 <= b <= 1000:
            return 0x84000000 | ((a & 0x1fff) << 12) | b
        if mode == "goto" and max(abs(a), abs(b)) <= 4000:
            return 0x88000000 | ((a & 0x1fff) << 13) | (b & 0x1fff)
        if mode == "turn" and 10 <= abs(a) <= 3600 and b == 0:
            return 0x8c000000 | (a & 0x1fff)
    raise ValueError("Invalid motion parameters")


class Bridge:
    def __init__(self, connection, addresses):
        self.connection = connection
        self.status = addresses["teleop_trace"]
        self.command = addresses["teleop_command"]
        self.lock = threading.Lock()
        self.sequence = 0
        self.last = 0
        self.heartbeat = None
        self.changed = 0

    def rpc(self, command):
        self.connection.sendall(command.encode() + b"\x1a")
        data = bytearray()
        while not data.endswith(b"\x1a"):
            chunk = self.connection.recv(1024)
            if not chunk or len(data) > 4096:
                raise ConnectionError("OpenOCD disconnected")
            data.extend(chunk)
        return data[:-1].strip()

    def read(self):
        reply = self.rpc(f"read_memory {self.status} 32 13")
        words = [int(value, 0) for value in reply.split()]
        if len(words) != 13:
            raise ValueError("Incomplete speed trace")
        status, count, *ring = words[:10]
        if status >> 16 in (0x4e4f, 0x4e50, 0x4e51):
            raise ValueError("板上为旧版遥控协议，请重新烧录 Flash-Teleop 后启动服务")
        if status >> 16 != 0x4e52:
            raise ValueError(f"遥控状态字异常 ({self.status} = 0x{status:08x})")
        if self.heartbeat != (status & 255):
            self.heartbeat = status & 255
            self.changed = time.monotonic()
        elif time.monotonic() - self.changed > .12:
            raise ValueError("Teleop timer stopped")
        samples = [ring[i % 8] for i in range(max(0, count - 8), count)]
        pose = struct.unpack("<3f", struct.pack("<3I", *words[10:]))
        if not all(map(math.isfinite, pose)):
            raise ValueError("Invalid pose")
        return status, count, samples, [round(n, 1) for n in pose]

    def check_startup(self):
        deadline = time.monotonic() + 5
        previous = None
        consecutive = 0
        error = "未检测到控制心跳"
        while time.monotonic() < deadline:
            try:
                status, _, _, _ = self.read()
            except ValueError as exc:
                error = str(exc)
                consecutive = 0
            else:
                if not status & 256:
                    error = "反馈不可用，请检查 IMU、CAN 和编码器"
                    consecutive = 0
                    time.sleep(.07)
                    continue
                heartbeat = status & 255
                consecutive = consecutive + 1 if heartbeat != previous else 1
                previous = heartbeat
                if consecutive >= 5:
                    return
            time.sleep(.07)
        raise RuntimeError(f"{error}。请检查板子初始化及 Teleop 固件与本地 ELF 是否匹配。"
                         "旧版 WFI 休眠固件可能导致 SWD 读回全零，请更新 Teleop 固件。")

    def send(self, stamp, payload, *, stopping=False):
        with self.lock:
            try:
                status, count, samples, pose = self.read()
            except OSError:
                self.connection.close()
                raise
            if not status & 256 and not stopping:
                raise ValueError("Wheel feedback unavailable")
            if not 0 <= time.time() * 1000 - stamp < 150 or (stamp <= self.last and payload):
                raise ValueError("Expired command")
            self.last = max(self.last, stamp)
            self.sequence = (self.sequence + 1) % 8
            word = payload | (self.sequence << 28)
            try:
                response = self.rpc(f"write_memory {self.command} 32 {{0x{word:08x}}}")
            except OSError:
                self.connection.close()
                raise
            if response:
                raise ConnectionError("SWD write failed")
            return (status >> 9) & 15, [(status >> 13) & 7, count, samples], pose


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != "/" or self.headers.get("Host") != HOST:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(PAGE)

    def do_POST(self):
        if (self.path not in ("/drive", "/connect", "/disconnect") or self.headers.get("Host") != HOST
                or self.headers.get("Origin") != "http://" + HOST):
            return self.send_error(403)
        try:
            if self.path == "/connect":
                token = self.server.connect()
                self.send_response(200)
                self.end_headers()
                self.wfile.write(token.encode())
                return
            token = self.headers.get("X-Session")
            if self.path == "/disconnect":
                with self.server.lock:
                    if token and token == self.server.owner:
                        self.server.release()
                self.send_response(204)
                self.end_headers()
                return
            length = int(self.headers["Content-Length"])
            if not 0 < length <= 128:
                raise ValueError()
            stamp, mode, a, b, c = json.loads(self.rfile.read(length))
            if type(stamp) is not int:
                raise ValueError()
            payload = encode_command(mode, a, b, c)
            with self.server.lock:
                if not token or token != self.server.owner:
                    return self.send_error(409)
                state, trace, pose = self.server.bridge.send(stamp, payload)
                self.server.last_seen = time.monotonic()
        except (ValueError, TypeError, OSError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
            self.send_response(503)
            self.end_headers()
            self.wfile.write(str(exc).encode())
            return
        self.send_response(204)
        self.send_header("X-Motion", str(state))
        self.send_header("X-Pose", json.dumps(pose))
        self.send_header("X-Trace", json.dumps(trace))
        self.end_headers()


def openocd_args():
    cache = dict(line.strip().split("=", 1) for line in
                 (BUILD / "CMakeCache.txt").read_text(encoding="utf8").splitlines()
                 if line.startswith("OPENOCD_") and "=" in line)
    args = [cache["OPENOCD_EXE:FILEPATH"]]
    scripts = cache.get("OPENOCD_SCRIPTS:PATH")
    if scripts and not scripts.endswith("-NOTFOUND"):
        args.extend(["-s", scripts])
    args.extend(["-f", "interface/cmsis-dap.cfg", "-c", "transport select swd",
                 "-f", "target/stm32f4x.cfg", "-c",
                 "adapter speed 1000; bindto 127.0.0.1; gdb_port disabled; telnet_port disabled; tcl_port 16666"])
    return args


class ControlServer(ThreadingHTTPServer):
    def __init__(self):
        super().__init__(("127.0.0.1", 8765), Handler)
        self.lock = threading.Lock()
        self.owner = None
        self.process = None
        self.bridge = None
        self.last_seen = 0

    def connect(self):
        with self.lock:
            if self.owner:
                raise ValueError("已有页面连接，请先断开原页面")
            addresses = symbols()
            self.process = subprocess.Popen(openocd_args())
            try:
                for _ in range(50):
                    if self.process.poll() is not None:
                        raise RuntimeError("OpenOCD 启动失败，请检查探针连接和占用情况")
                    try:
                        connection = socket.create_connection(("127.0.0.1", 16666), timeout=.3)
                        break
                    except OSError:
                        time.sleep(.1)
                else:
                    raise RuntimeError("OpenOCD 连接超时")
                with ExitStack() as cleanup:
                    cleanup.callback(connection.close)
                    bridge = Bridge(connection, addresses)
                    bridge.check_startup()
                    bridge.send(int(time.time()*1000), 0)
                    self.owner = secrets.token_hex(16)
                    self.bridge = bridge
                    self.last_seen = time.monotonic()
                    cleanup.pop_all()
                    return self.owner
            finally:
                if not self.owner:
                    self.release()

    def release(self):
        # Caller holds the session lock so no queued drive can follow the stop.
        if self.bridge:
            try:
                self.bridge.send(int(time.time()*1000), 0, stopping=True)
            except (ValueError, OSError):
                pass
            self.bridge.connection.close()
        self.bridge = self.owner = None
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None

    def service_actions(self):
        if self.lock.acquire(blocking=False):
            try:
                if self.owner and time.monotonic() - self.last_seen > 2:
                    self.release()
            finally:
                self.lock.release()


def main():
    with ControlServer() as server:
        print("http://" + HOST, flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            with server.lock:
                server.release()


if __name__ == "__main__":
    main()
