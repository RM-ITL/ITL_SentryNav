#!/usr/bin/env python3
"""Direct wire-v3 test tool for one USB CDC serial owner.

This tool talks directly to the C board. It does not start sentry_bridge and it
bypasses the ROS safety gate. Use it only with the vehicle mechanically safe.

A single a1/a2/a3 command sends one frame. Use ``stream all 50`` to keep all
three watchdog channels alive from this one process, or pause one channel to
exercise watchdog independence.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import fcntl
import math
import os
import re
import select
import struct
import sys
import termios
import time
from datetime import datetime

CRC8_POLY = 0x31
CRC8_INIT = 0xFF
PROTO_VERSION = 3
FLOAT32_MAX = 3.4028234663852886e38

FRAME_NAMES = {
    0xA1: "ChassisCmd",
    0xA2: "GimbalCmd",
    0xA3: "DecisionCmd",
    0xB1: "GimbalState",
    0xB2: "ShootState",
    0xB3: "LinkStatus",
    0xB4: "ChassisState",
}

FRAME_LENGTHS = {
    0xA1: 15,
    0xA2: 13,
    0xA3: 5,
    0xB1: 27,
    0xB2: 9,
    0xB3: 11,
    0xB4: 20,
}

DOWNLINK_HEADERS = (0xA1, 0xA2, 0xA3)
UPLINK_HEADERS = (0xB1, 0xB2, 0xB3, 0xB4)


class Colors:
    CYAN = "\033[96m"
    GREEN = "\033[92m"
    YELLOW = "\033[93m"
    RED = "\033[91m"
    BOLD = "\033[1m"
    ENDC = "\033[0m"


def crc8(data: bytes) -> int:
    crc = CRC8_INIT
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (
                ((crc << 1) ^ CRC8_POLY) & 0xFF
                if crc & 0x80
                else (crc << 1) & 0xFF
            )
    return crc


def seal(header: int, payload: bytes) -> bytes:
    frame_length = len(payload) + 3
    if frame_length > 0xFF:
        raise ValueError("payload is too large for the uint8 LEN field")
    frame = bytes((header, frame_length)) + payload
    return frame + bytes((crc8(frame),))


def finite_float32(value: float) -> bool:
    return math.isfinite(value) and abs(value) <= FLOAT32_MAX


def parse_float32(token: str) -> float:
    value = float(token)
    if not finite_float32(value):
        raise ValueError(f"{token!r} is not a finite float32 value")
    return value


def parse_bool(token: str) -> int:
    value = int(token, 10)
    if value not in (0, 1):
        raise ValueError("boolean fields must be 0 or 1")
    return value


def encode_a1(vx: float, vy: float, w: float) -> bytes:
    return seal(0xA1, struct.pack("<fff", vx, vy, w))


def encode_a2(yaw: float, pitch: float, enable: int, fire: int) -> bytes:
    return seal(0xA2, struct.pack("<ffBB", yaw, pitch, enable, fire))


def encode_a3(gimbal_permit: int, fire_permit: int) -> bytes:
    return seal(0xA3, struct.pack("<BB", gimbal_permit, fire_permit))


def decode_b1(payload: bytes) -> dict[str, object]:
    q = struct.unpack("<ffff", payload[:16])
    yaw, pitch = struct.unpack("<ff", payload[16:24])
    return {"q": q, "yaw": yaw, "pitch": pitch}


def decode_b2(payload: bytes) -> dict[str, object]:
    bullet_speed, bullet_count = struct.unpack("<fH", payload[:6])
    return {"bullet_speed": bullet_speed, "bullet_count": bullet_count}


def decode_b3(payload: bytes) -> dict[str, int]:
    version, flags, rx_a1, rx_a2, rx_a3 = struct.unpack("<BBHHH", payload[:8])
    return {
        "proto_version": version,
        "timeout_flags": flags,
        "rx_count_a1": rx_a1,
        "rx_count_a2": rx_a2,
        "rx_count_a3": rx_a3,
    }


def decode_b4(payload: bytes) -> dict[str, object]:
    vx, vy, w, yaw_odom = struct.unpack("<ffff", payload[:16])
    return {"vx": vx, "vy": vy, "w": w, "yaw_odom": yaw_odom, "flags": payload[16]}


def payload_error(header: int, payload: bytes) -> str | None:
    """Return a semantic error after LEN and CRC have already passed."""
    try:
        if header == 0xB1:
            values = struct.unpack("<ffffff", payload)
            if not all(math.isfinite(value) for value in values):
                return "B1 contains NaN or Inf"
            norm_squared = sum(value * value for value in values[:4])
            if norm_squared <= 1.0e-12:
                return "B1 quaternion has zero norm"
            return None
        if header == 0xB2:
            speed, _count = struct.unpack("<fH", payload)
            return None if math.isfinite(speed) else "B2 bullet_speed is NaN or Inf"
        if header == 0xB3:
            return None
        if header == 0xB4:
            values = struct.unpack("<ffff", payload[:16])
            if not all(math.isfinite(value) for value in values):
                return "B4 contains NaN or Inf"
            return None if payload[16] in (0, 1) else "B4 flags contains reserved bits"
        if header == 0xA1:
            values = struct.unpack("<fff", payload)
            return None if all(math.isfinite(value) for value in values) else "A1 contains NaN or Inf"
        if header == 0xA2:
            yaw, pitch = struct.unpack("<ff", payload[:8])
            if not math.isfinite(yaw) or not math.isfinite(pitch):
                return "A2 contains NaN or Inf"
            return None if payload[8:] in (b"\x00\x00", b"\x00\x01", b"\x01\x00", b"\x01\x01") else "A2 boolean is not 0 or 1"
        if header == 0xA3:
            return None if payload in (b"\x00\x00", b"\x00\x01", b"\x01\x00", b"\x01\x01") else "A3 boolean is not 0 or 1"
    except (struct.error, ValueError):
        return "payload decode failed"
    return "unknown frame header"


def format_hex(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def decode_line(header: int, payload: bytes) -> tuple[str, str | None]:
    name = FRAME_NAMES.get(header, f"0x{header:02X}")
    if header == 0xB1:
        data = decode_b1(payload)
        q = data["q"]
        return (
            f"{name:12} q=[{q[0]:.3f},{q[1]:.3f},{q[2]:.3f},{q[3]:.3f}] "
            f"yaw={data['yaw']:.3f} pitch={data['pitch']:.3f}",
            None,
        )
    if header == 0xB2:
        data = decode_b2(payload)
        return f"{name:12} bullet_speed={data['bullet_speed']:.2f} m/s bullet_count={data['bullet_count']}", None
    if header == 0xB3:
        data = decode_b3(payload)
        warning = " reserved_timeout_bits" if data["timeout_flags"] & ~0x07 else ""
        return (
            f"{name:12} version=v{data['proto_version']} "
            f"timeout_flags=0x{data['timeout_flags']:02X} "
            f"rx=[A1:{data['rx_count_a1']} A2:{data['rx_count_a2']} A3:{data['rx_count_a3']}]"
            f"{warning}",
            warning or None,
        )
    if header == 0xB4:
        data = decode_b4(payload)
        return (
            f"{name:12} vx={data['vx']:.3f} vy={data['vy']:.3f} w={data['w']:.3f} "
            f"yaw_odom={data['yaw_odom']:.3f} flags=0x{data['flags']:02X}",
            None,
        )
    return f"{name:12} payload={format_hex(payload)}", None


@dataclass
class ParsedFrame:
    header: int
    payload: bytes
    raw: bytes
    semantic_valid: bool
    semantic_error: str | None = None


class FrameParser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.total_bytes = 0
        self.transport_frames = 0
        self.valid_frames = 0
        self.invalid_payloads = 0
        self.crc_errors = 0
        self.length_errors = 0
        self.unknown_headers = 0
        self.slides = 0
        self.frame_counts = {header: 0 for header in FRAME_NAMES}
        self.invalid_counts = {header: 0 for header in FRAME_NAMES}

    def feed(self, data: bytes) -> None:
        self.buffer.extend(data)
        self.total_bytes += len(data)

    def parse(self) -> list[ParsedFrame]:
        frames: list[ParsedFrame] = []
        while self.buffer:
            expected = FRAME_LENGTHS.get(self.buffer[0])
            if expected is None:
                self.unknown_headers += 1
                self.slides += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < 2:
                break
            if self.buffer[1] != expected:
                self.length_errors += 1
                self.slides += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < expected:
                break
            raw = bytes(self.buffer[:expected])
            if crc8(raw[:-1]) != raw[-1]:
                self.crc_errors += 1
                self.slides += 1
                del self.buffer[0]
                continue

            payload = raw[2:-1]
            reason = payload_error(raw[0], payload)
            self.transport_frames += 1
            self.frame_counts[raw[0]] += 1
            if reason is None:
                self.valid_frames += 1
            else:
                self.invalid_payloads += 1
                self.invalid_counts[raw[0]] += 1
            frames.append(ParsedFrame(raw[0], payload, raw, reason is None, reason))
            del self.buffer[:expected]
        return frames


class RxMetrics:
    def __init__(self) -> None:
        self.counts = {header: 0 for header in FRAME_NAMES}
        self.first: dict[int, float | None] = {header: None for header in FRAME_NAMES}
        self.last: dict[int, float | None] = {header: None for header in FRAME_NAMES}
        self.max_gap = {header: 0.0 for header in FRAME_NAMES}

    def note(self, header: int, timestamp: float) -> None:
        previous = self.last[header]
        self.counts[header] += 1
        if self.first[header] is None:
            self.first[header] = timestamp
        if previous is not None:
            self.max_gap[header] = max(self.max_gap[header], timestamp - previous)
        self.last[header] = timestamp

    def rate(self, header: int) -> float:
        first = self.first[header]
        last = self.last[header]
        if first is None or last is None or last <= first:
            return 0.0
        return (self.counts[header] - 1) / (last - first)


ANSI_ESCAPE_RE = re.compile(r"\033\[[0-?]*[ -/]*[@-~]")


class SerialTool:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        flags = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
        self.fd = os.open(args.device, flags)
        self.log_file = open(args.log, "w", encoding="utf-8") if args.log else None
        self.parser = FrameParser()
        self.metrics = RxMetrics()
        self.tx_counts = {header: 0 for header in DOWNLINK_HEADERS}
        self.tx_bytes = 0
        self.current = {
            0xA1: (0.0, 0.0, 0.0),
            0xA2: (0.0, 0.0, 0, 0),
            0xA3: (0, 0),
        }
        self.stream_headers: set[int] = set()
        self.stream_period = 1.0 / 50.0
        self.next_stream: dict[int, float] = {}
        self.running = True
        self.stdin_fd: int | None = None
        self.old_stdin: list[object] | None = None
        self.input_buffer = ""
        self.last_display: dict[int, float] = {header: 0.0 for header in FRAME_NAMES}
        self.colors_enabled = not args.no_color and sys.stdout.isatty()

    def color(self, code: str, text: str) -> str:
        return f"{code}{text}{Colors.ENDC}" if self.colors_enabled else text

    def configure(self) -> None:
        attrs = termios.tcgetattr(self.fd)
        attrs[4] = attrs[5] = getattr(termios, f"B{self.args.baudrate}")
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[0] = attrs[1] = attrs[3] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        if not self.args.no_exclusive:
            try:
                fcntl.ioctl(self.fd, termios.TIOCEXCL)
            except OSError as exc:
                raise OSError(f"could not claim exclusive serial owner: {exc}") from exc

    def open_terminal_input(self) -> None:
        if self.args.listen_only:
            return
        self.stdin_fd = sys.stdin.fileno()
        if not sys.stdin.isatty():
            return
        self.old_stdin = termios.tcgetattr(self.stdin_fd)
        attrs = termios.tcgetattr(self.stdin_fd)
        attrs[3] &= ~(termios.ICANON | termios.ECHO)
        attrs[6][termios.VMIN] = 1
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.stdin_fd, termios.TCSANOW, attrs)

    def close(self) -> None:
        if self.old_stdin is not None and self.stdin_fd is not None:
            termios.tcsetattr(self.stdin_fd, termios.TCSADRAIN, self.old_stdin)
            self.old_stdin = None
        if self.log_file is not None:
            self.log_file.close()
            self.log_file = None
        os.close(self.fd)

    def write_log(self, line: str) -> None:
        if self.log_file is not None:
            self.log_file.write(ANSI_ESCAPE_RE.sub("", line) + "\n")
            self.log_file.flush()

    def console_line(self, line: str, *, force: bool = False) -> None:
        if not force and not self.should_display_line(line):
            return
        if self.stdin_fd is not None and self.old_stdin is not None:
            sys.stdout.write("\r\033[2K")
        sys.stdout.write(line + "\n")
        sys.stdout.flush()
        self.redraw_prompt()

    def redraw_prompt(self) -> None:
        if self.stdin_fd is not None and self.old_stdin is not None and self.running:
            sys.stdout.write(f"\r\033[2K> {self.input_buffer}")
            sys.stdout.flush()

    def should_display_line(self, line: str) -> bool:
        if self.args.show == "none":
            return False
        if self.args.show == "errors":
            return "INVALID_PAYLOAD" in line or "reserved_timeout_bits" in line
        if self.args.show == "b3":
            return "LinkStatus" in line or "INVALID_PAYLOAD" in line
        if self.args.max_display_hz <= 0.0:
            return True
        header = next((h for h, name in FRAME_NAMES.items() if name in line), None)
        if header is None:
            return True
        now = time.monotonic()
        if now - self.last_display[header] < 1.0 / self.args.max_display_hz:
            return False
        self.last_display[header] = now
        return True

    def write_all(self, frame: bytes) -> None:
        offset = 0
        deadline = time.monotonic() + 0.5
        while offset < len(frame):
            if time.monotonic() >= deadline:
                raise TimeoutError("serial write timed out")
            try:
                written = os.write(self.fd, frame[offset:])
                if written <= 0:
                    raise OSError("serial write returned zero")
                offset += written
            except BlockingIOError:
                select.select([], [self.fd], [], 0.01)

    def send(self, header: int, frame: bytes, description: str, *, announce: bool = True) -> None:
        self.write_all(frame)
        self.tx_counts[header] += 1
        self.tx_bytes += len(frame)
        if announce:
            line = f"[{timestamp_text()}] TX {self.color(Colors.GREEN, description)} {format_hex(frame)}"
            self.write_log(line)
            self.console_line(line, force=True)
        else:
            self.write_log(f"[{timestamp_text()}] TX {description} {format_hex(frame)}")

    def send_current(self, header: int, *, announce: bool = False) -> None:
        if header == 0xA1:
            frame = encode_a1(*self.current[header])
        elif header == 0xA2:
            frame = encode_a2(*self.current[header])
        else:
            frame = encode_a3(*self.current[header])
        self.send(header, frame, FRAME_NAMES[header], announce=announce)

    def start_stream(self, headers: set[int], hz: float) -> None:
        if hz <= 0.0 or not math.isfinite(hz):
            raise ValueError("stream rate must be finite and > 0")
        self.stream_headers = headers
        self.stream_period = 1.0 / hz
        now = time.monotonic()
        self.next_stream = {header: now for header in headers}
        self.console_line(
            f"[{timestamp_text()}] stream={format_headers(headers)} rate={hz:g} Hz "
            "(one serial owner)",
            force=True,
        )

    def stop_stream(self) -> None:
        self.stream_headers.clear()
        self.next_stream.clear()
        self.console_line(f"[{timestamp_text()}] stream stopped", force=True)

    def pump_stream(self) -> None:
        if not self.stream_headers:
            return
        now = time.monotonic()
        for header in sorted(self.stream_headers):
            if now >= self.next_stream.get(header, now):
                self.send_current(header)
                self.next_stream[header] = now + self.stream_period

    def read_serial(self) -> None:
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return
        if not data:
            raise OSError("serial device returned EOF")
        self.parser.feed(data)
        received_at = time.monotonic()
        for frame in self.parser.parse():
            self.metrics.note(frame.header, received_at)
            body, warning = decode_line(frame.header, frame.payload)
            if frame.semantic_valid:
                line = f"[{timestamp_text()}] RX {self.color(Colors.CYAN, body)}"
                if warning:
                    line += self.color(Colors.YELLOW, f" [{warning.strip()}]")
            else:
                line = (
                    f"[{timestamp_text()}] RX {self.color(Colors.RED, 'INVALID_PAYLOAD')} "
                    f"{FRAME_NAMES.get(frame.header, f'0x{frame.header:02X}')}: {frame.semantic_error}"
                )
                body = body
            if self.args.raw or not frame.semantic_valid:
                line += f" raw={format_hex(frame.raw)}"
            self.write_log(line)
            self.console_line(line)

    def read_input(self) -> None:
        if self.stdin_fd is None:
            return
        try:
            data = os.read(self.stdin_fd, 4096)
        except BlockingIOError:
            return
        if not data:
            self.running = False
            return
        if self.old_stdin is None:
            self.input_buffer += data.decode(errors="replace")
            while "\n" in self.input_buffer:
                line, self.input_buffer = self.input_buffer.split("\n", 1)
                self.handle_command(line.rstrip("\r"))
            return
        for byte in data:
            if byte in (3,):
                self.running = False
                return
            if byte in (10, 13):
                line = self.input_buffer
                self.input_buffer = ""
                sys.stdout.write("\r\033[2K")
                sys.stdout.flush()
                if line:
                    self.handle_command(line)
                self.redraw_prompt()
            elif byte in (8, 127):
                if self.input_buffer:
                    self.input_buffer = self.input_buffer[:-1]
                    sys.stdout.write("\b \b")
                    sys.stdout.flush()
            elif 32 <= byte < 127:
                self.input_buffer += chr(byte)
                sys.stdout.write(chr(byte))
                sys.stdout.flush()

    def handle_command(self, raw_command: str) -> None:
        command = raw_command.strip()
        if not command:
            return
        parts = command.split()
        name = parts[0].lower()
        try:
            if name in ("quit", "exit", "q"):
                self.running = False
                return
            if name == "help":
                self.print_help()
                return
            if name == "stats":
                self.print_stats()
                return
            if name == "stop":
                self.current[0xA1] = (0.0, 0.0, 0.0)
                self.send_current(0xA1, announce=True)
                return
            if name == "disable":
                self.current[0xA2] = (0.0, 0.0, 0, 0)
                self.current[0xA3] = (0, 0)
                self.send_current(0xA2, announce=True)
                self.send_current(0xA3, announce=True)
                return
            if name == "a1" and len(parts) == 4:
                self.current[0xA1] = tuple(parse_float32(token) for token in parts[1:4])
                self.send_current(0xA1, announce=True)
                return
            if name == "a2" and len(parts) == 5:
                self.current[0xA2] = (
                    parse_float32(parts[1]),
                    parse_float32(parts[2]),
                    parse_bool(parts[3]),
                    parse_bool(parts[4]),
                )
                self.send_current(0xA2, announce=True)
                return
            if name == "a3" and len(parts) == 3:
                self.current[0xA3] = (parse_bool(parts[1]), parse_bool(parts[2]))
                self.send_current(0xA3, announce=True)
                return
            if name == "stream":
                if len(parts) == 2 and parts[1].lower() == "status":
                    self.console_line(
                        f"stream={format_headers(self.stream_headers)} rate={1.0 / self.stream_period:g} Hz",
                        force=True,
                    )
                    return
                if len(parts) == 2 and parts[1].lower() in ("stop", "off"):
                    self.stop_stream()
                    return
                mode = parts[1].lower() if len(parts) >= 2 else "all"
                hz = float(parts[2]) if len(parts) >= 3 else 50.0
                headers = parse_stream_headers(mode)
                self.start_stream(headers, hz)
                return
            if name == "stopstream":
                self.stop_stream()
                return
            if name == "pause" and len(parts) == 2:
                header = parse_channel(parts[1])
                self.stream_headers.discard(header)
                self.next_stream.pop(header, None)
                self.console_line(f"[{timestamp_text()}] paused {FRAME_NAMES[header]}", force=True)
                return
            if name == "resume" and len(parts) in (2, 3):
                header = parse_channel(parts[1])
                if not self.stream_headers:
                    raise ValueError("start a stream first")
                if len(parts) == 3:
                    hz = float(parts[2])
                    if hz <= 0.0 or not math.isfinite(hz):
                        raise ValueError("resume rate must be finite and > 0")
                    self.stream_period = 1.0 / hz
                self.stream_headers.add(header)
                self.next_stream[header] = time.monotonic()
                self.console_line(f"[{timestamp_text()}] resumed {FRAME_NAMES[header]}", force=True)
                return
            raise ValueError("unknown command or wrong number of arguments; type help")
        except (ValueError, OverflowError, struct.error) as exc:
            self.console_line(self.color(Colors.RED, f"command error: {exc}"), force=True)

    def print_help(self) -> None:
        lines = [
            "Commands (press Enter after each line):",
            "  a1 <vx> <vy> <w>             send one A1 frame; m/s, m/s, rad/s",
            "  a2 <yaw> <pitch> <en> <fire> send one A2 frame; angles rad, flags 0/1",
            "  a3 <gimbal> <fire>           send one A3 frame; flags 0/1",
            "  stop                         send one zero A1 frame",
            "  disable                      send disabled A2 and A3 frames",
            "  stream [all|a1,a2,a3] [Hz]  periodically send selected current frames",
            "  pause <a1|a2|a3>             stop one selected stream channel",
            "  resume <a1|a2|a3> [Hz]       resume one selected stream channel",
            "  stopstream                   stop all periodic transmission",
            "  stats                        show RX/TX counts, rates and max gaps",
            "  quit                         exit",
            "",
            "Examples:",
            "  stream all 50                keep A1/A2/A3 watchdogs alive",
            "  pause a1                     test A1 timeout while A2/A3 continue",
            "  resume a1                    send A1 zero/current value again",
            "  a1 1.0 0 0                   one nonzero command; use only in a safe test area",
        ]
        for line in lines:
            self.console_line(line, force=True)

    def print_stats(self) -> None:
        p = self.parser
        self.console_line("=== statistics ===", force=True)
        self.console_line(
            f"RX bytes={p.total_bytes} transport_frames={p.transport_frames} "
            f"semantic_valid={p.valid_frames} invalid_payloads={p.invalid_payloads}",
            force=True,
        )
        self.console_line(
            f"CRC_errors={p.crc_errors} length_errors={p.length_errors} "
            f"unknown_headers={p.unknown_headers} slides={p.slides}",
            force=True,
        )
        for header in UPLINK_HEADERS:
            count = self.metrics.counts[header]
            if count == 0:
                self.console_line(f"{FRAME_NAMES[header]:12} count=0", force=True)
                continue
            self.console_line(
                f"{FRAME_NAMES[header]:12} count={count} rate={self.metrics.rate(header):.2f} Hz "
                f"max_gap={self.metrics.max_gap[header] * 1000.0:.2f} ms "
                f"invalid={p.invalid_counts[header]}",
                force=True,
            )
        self.console_line(
            f"TX bytes={self.tx_bytes} "
            f"A1={self.tx_counts[0xA1]} A2={self.tx_counts[0xA2]} A3={self.tx_counts[0xA3]}",
            force=True,
        )
        if self.metrics.counts[0xB3] == 0:
            self.console_line(
                self.color(Colors.YELLOW, "No B3 LinkStatus received: do not claim wire-v3 link health yet."),
                force=True,
            )
        if p.invalid_counts[0xB1]:
            self.console_line(
                self.color(Colors.RED, "B1 payload is transport-valid but semantically invalid; q must have nonzero norm."),
                force=True,
            )

    def run(self) -> None:
        self.configure()
        self.open_terminal_input()
        self.console_line(f"sentry wire-v3 direct test: {self.args.device}", force=True)
        self.console_line("USB CDC: baud setting is tty line-coding compatibility only; it does not set USB throughput.", force=True)
        self.console_line("This process is the only serial owner. It bypasses sentry_bridge and the ROS safety gate.", force=True)
        if self.args.listen_only:
            self.console_line("listen-only mode", force=True)
        else:
            self.console_line("Type help, then press Enter. No frame is sent automatically.", force=True)
            self.redraw_prompt()

        try:
            while self.running:
                self.pump_stream()
                wait = 0.05
                if self.next_stream:
                    until_next = min(self.next_stream.values()) - time.monotonic()
                    wait = max(0.0, min(wait, until_next))
                read_fds = [self.fd]
                if self.stdin_fd is not None:
                    read_fds.append(self.stdin_fd)
                readable, _, _ = select.select(read_fds, [], [], wait)
                if self.fd in readable:
                    self.read_serial()
                if self.stdin_fd is not None and self.stdin_fd in readable:
                    self.read_input()
        finally:
            self.close()
            self.print_stats()


def parse_channel(token: str) -> int:
    value = token.lower()
    mapping = {"a1": 0xA1, "a2": 0xA2, "a3": 0xA3}
    if value not in mapping:
        raise ValueError("channel must be a1, a2 or a3")
    return mapping[value]


def parse_stream_headers(token: str) -> set[int]:
    if token.lower() == "all":
        return set(DOWNLINK_HEADERS)
    headers = {parse_channel(part) for part in token.split(",") if part}
    if not headers:
        raise ValueError("stream selection is empty")
    return headers


def format_headers(headers: set[int]) -> str:
    if not headers:
        return "none"
    return ",".join(FRAME_NAMES[header].replace("Cmd", "").lower() for header in sorted(headers))


def timestamp_text() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", help="CDC device, for example /dev/ttyACM0")
    parser.add_argument("--baudrate", type=int, default=115200, help="tty line-coding value; USB CDC throughput is unaffected")
    parser.add_argument("--no-exclusive", action="store_true", help="do not request TIOCEXCL; only for debugging")
    parser.add_argument("--listen-only", action="store_true", help="do not read commands or send frames")
    parser.add_argument("--log", help="write decoded frames and raw invalid frames to this file")
    parser.add_argument("--raw", action="store_true", help="include raw bytes on displayed valid RX frames")
    parser.add_argument(
        "--show",
        choices=("all", "b3", "errors", "none"),
        default="all",
        help="display filter; statistics always count every parsed frame",
    )
    parser.add_argument(
        "--max-display-hz",
        type=float,
        default=10.0,
        help="per-frame-header display limit; 0 disables the limit",
    )
    parser.add_argument("--no-color", action="store_true", help="disable ANSI colors")
    args = parser.parse_args()
    if not math.isfinite(args.max_display_hz) or args.max_display_hz < 0.0:
        parser.error("--max-display-hz must be finite and >= 0")
    try:
        tool = SerialTool(args)
    except OSError as exc:
        print(f"cannot open {args.device}: {exc}", file=sys.stderr)
        return 1
    try:
        tool.run()
    except (KeyboardInterrupt, OSError, TimeoutError) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print(f"serial error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
