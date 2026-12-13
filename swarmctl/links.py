"""Link drivers. A link delivers decoded MAVLink messages to the core and sends
packets to a given remote. The core neither knows nor cares whether a drone is
on a SiK radio, a WiFi bridge or a simulator: it just sees links."""
from __future__ import annotations

import asyncio
import os
import socket
import threading
import time
from typing import Callable

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

GCS_SYSID, GCS_COMPID = 255, 190

OnMessage = Callable[["Link", object, object], None]   # (link, remote, msg)


class Link:
    kind = "link"

    def __init__(self, name: str, on_message: OnMessage):
        self.name = name
        self.on_message = on_message
        self.encoder = mavlink.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
        self.rx_packets = 0
        self.tx_packets = 0
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.last_rx = 0.0
        self.error = ""
        self.radio: dict | None = None       # last RADIO_STATUS on this link (any drone)
        from collections import deque
        self.rate_hist = deque([(time.monotonic(), 0)], maxlen=8)

    def pack(self, msg) -> bytes:
        buf = msg.pack(self.encoder)
        self.encoder.seq = (self.encoder.seq + 1) % 256     # pack() alone does not advance it
        return buf

    async def open(self):  # pragma: no cover - interface
        raise NotImplementedError

    def send(self, remote, msg) -> None:
        self.send_raw(remote, self.pack(msg))

    def send_raw(self, remote, buf: bytes) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def remotes(self) -> list:
        return []

    def describe(self) -> str:
        return self.kind

    def info(self) -> dict:
        return {"name": self.name, "kind": self.kind, "detail": self.describe(), "rx": self.rx_packets, "tx": self.tx_packets,
                "rx_bytes": self.rx_bytes, "tx_bytes": self.tx_bytes,
                "age": round(time.monotonic() - self.last_rx, 1) if self.last_rx else None, "error": self.error}

    def close(self):
        pass


class _UdpProto(asyncio.DatagramProtocol):
    def __init__(self, link: "UdpLink"):
        self.link = link

    def datagram_received(self, data, addr):
        self.link._rx(data, addr)

    def error_received(self, exc):
        # e.g. "port unreachable" after a simulated drone stopped: never fatal for the link
        self.link.last_error = str(exc)


class UdpLink(Link):
    """Listens on a UDP port. Every sender (a WiFi bridge, SITL, a fake drone)
    becomes a remote; replies go back to the address it was heard from."""
    kind = "udp"

    def __init__(self, name, on_message, port: int, host: str = "0.0.0.0", targets: list[tuple[str, int]] | None = None):
        super().__init__(name, on_message)
        self.host, self.port = host, port
        self.targets = targets or []        # optional fixed peers to send to (e.g. bridge in AP mode)
        self.parsers: dict[tuple, object] = {}
        self.heard: dict[tuple, float] = {}  # peer -> last time a packet came from it
        self.ignore_self: set[tuple] = set()
        self.forgotten: dict[tuple, float] = {}   # peer -> when it was forgotten  # our own address: a broadcast we send comes back to us
        self.last_error = ""
        self.transport = None

    async def open(self):
        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(lambda: _UdpProto(self), local_addr=(self.host, self.port))
        # many drones on one port send in bursts: a big receive buffer stops the OS dropping packets
        sock = self.transport.get_extra_info("socket")
        for opt in (getattr(socket, "SO_RCVBUFFORCE", None), socket.SO_RCVBUF):
            if opt is None:
                continue
            try:
                sock.setsockopt(socket.SOL_SOCKET, opt, 8 * 1024 * 1024)
                break
            except OSError:
                continue
        # Windows: a datagram sent to a closed port (e.g. a stopped simulated drone) makes the next
        # receive fail with WSAECONNRESET (10054), which can stop the receive loop. Turn that off.
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            try:
                sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            except (OSError, ValueError):
                pass

    def forget_peers(self, addrs) -> None:
        """Stop talking to these peers (e.g. the sockets of a simulation that was stopped)."""
        now = time.monotonic()
        for a in addrs:
            self.parsers.pop(a, None)
            self.heard.pop(a, None)
            self.forgotten[a] = now     # packets still in flight from it must not bring it back

    def _rx(self, data, addr):
        if addr in self.ignore_self:
            return
        t = self.forgotten.get(addr)
        if t is not None:
            if time.monotonic() - t < 5.0:
                return
            del self.forgotten[addr]
        p = self.parsers.get(addr)
        if p is None:
            p = self.parsers[addr] = mavlink.MAVLink(None)
            p.robust_parsing = True
        self.rx_bytes += len(data)
        self.last_rx = self.heard[addr] = time.monotonic()
        for msg in p.parse_buffer(data) or []:
            if msg.get_type() == "BAD_DATA":
                continue
            self.rx_packets += 1
            self.on_message(self, addr, msg)

    def send_raw(self, remote, buf):
        if not self.transport:
            return
        self.transport.sendto(buf, remote)
        self.tx_packets += 1
        self.tx_bytes += len(buf)

    def remotes(self):
        # peers heard in the last minute, plus fixed targets: a peer that went silent (a stopped
        # simulation, a bridge that was switched off) stops getting heartbeats
        now = time.monotonic()
        return list({a for a, t in self.heard.items() if now - t < 60.0} | set(self.targets))

    def describe(self):
        return f"UDP port {self.port}" + (f" → {', '.join(f'{h}:{p}' for h, p in self.targets)}" if self.targets else "")

    def close(self):
        if self.transport:
            self.transport.close()


class SerialLink(Link):
    """A serial port, e.g. one SiK radio per drone. Reading runs in a thread."""
    kind = "serial"

    def __init__(self, name, on_message, device: str, baud: int = 57600):
        super().__init__(name, on_message)
        self.device, self.baud = device, baud
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.port = None
        self._stop = False
        self._lock = threading.Lock()

    async def open(self):
        import serial  # pyserial
        loop = asyncio.get_running_loop()
        self.loop = loop
        threading.Thread(target=self._reader, args=(serial,), daemon=True, name=f"serial-{self.device}").start()

    def _reader(self, serial):
        while not self._stop:
            try:
                if self.port is None:
                    self.port = serial.Serial(self.device, self.baud, timeout=0.1)
                    self.error = ""
                data = self.port.read(4096)
            except Exception as e:  # unplugged radio etc: keep retrying
                self.error = str(e)
                self.port = None
                time.sleep(1.0)
                continue
            if not data:
                continue
            msgs = [m for m in (self.parser.parse_buffer(data) or []) if m.get_type() != "BAD_DATA"]
            if msgs:
                self.loop.call_soon_threadsafe(self._deliver, msgs, len(data))

    def _deliver(self, msgs, n):
        self.rx_bytes += n
        self.last_rx = time.monotonic()
        for m in msgs:
            self.rx_packets += 1
            self.on_message(self, self.device, m)

    def send_raw(self, remote, buf):
        if self.port is None:
            return
        try:
            with self._lock:
                self.port.write(buf)
            self.tx_packets += 1
            self.tx_bytes += len(buf)
        except Exception as e:
            self.error = str(e)

    def remotes(self):
        return [self.device]

    def describe(self):
        return f"{self.device} @ {self.baud}"

    def close(self):
        self._stop = True
        if self.port:
            self.port.close()


class TcpLink(Link):
    """Connects to a TCP server, e.g. an ESP32 DroneBridge (port 5760).
    Reconnects on its own if the connection drops."""
    kind = "tcp"

    def __init__(self, name, on_message, host: str, port: int = 5760):
        super().__init__(name, on_message)
        self.host, self.port = host, port
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.writer = None
        self._task = None

    async def open(self):
        self._task = asyncio.create_task(self._run())

    async def _run(self):
        while True:
            try:
                reader, self.writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), 5)
                self.error = ""
                while True:
                    data = await reader.read(4096)
                    if not data:
                        raise ConnectionError("closed by the other side")
                    self.rx_bytes += len(data)
                    self.last_rx = time.monotonic()
                    for m in self.parser.parse_buffer(data) or []:
                        if m.get_type() == "BAD_DATA":
                            continue
                        self.rx_packets += 1
                        self.on_message(self, "tcp", m)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                self.error = str(e) or type(e).__name__
                self.writer = None
                await asyncio.sleep(2.0)

    def send_raw(self, remote, buf):
        if self.writer is None:
            return
        try:
            self.writer.write(buf)
            self.tx_packets += 1
            self.tx_bytes += len(buf)
        except Exception as e:
            self.error = str(e)

    def remotes(self):
        return ["tcp"] if self.writer is not None else []

    def describe(self):
        return f"TCP {self.host}:{self.port}"

    def close(self):
        if self._task:
            self._task.cancel()
        if self.writer:
            self.writer.close()
