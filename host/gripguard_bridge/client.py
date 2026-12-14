"""UDP link from the host bridge to the Guardian (QNX target or host runtime)."""
from __future__ import annotations

import socket
import time
from typing import List, Optional

from . import protocol as P


class GuardianLink:
    def __init__(self, host: str = "127.0.0.1", port: int = 45700, bind_host: str = "0.0.0.0"):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_host, 0))
        self.bad_packets = 0

    def close(self):
        self.sock.close()

    def send(self, pkt: P.InputPacket):
        self.sock.sendto(P.encode_input(pkt), self.addr)

    def _recv(self, timeout: float) -> Optional[P.OutputPacket]:
        self.sock.settimeout(max(timeout, 0.0005))
        try:
            data, _ = self.sock.recvfrom(1024)
        except socket.timeout:
            return None
        except ConnectionResetError:  # Windows: ICMP port unreachable from an earlier send
            return None
        try:
            return P.decode_output(data)
        except P.ProtocolError:
            self.bad_packets += 1
            return None

    def exchange(self, pkt: P.InputPacket, timeout: float = 0.5) -> List[P.OutputPacket]:
        """Send one input and wait for the reply to it (lockstep). Returns every output
        received meanwhile, the matching reply last; an empty list on timeout."""
        self.send(pkt)
        got: List[P.OutputPacket] = []
        deadline = time.perf_counter() + timeout
        while True:
            left = deadline - time.perf_counter()
            if left <= 0:
                return got
            out = self._recv(left)
            if out is None:
                continue
            got.append(out)
            if out.source_seq == pkt.seq:
                return got

    def poll(self, until: float) -> List[P.OutputPacket]:
        """Collect outputs until the perf_counter time `until` (real-time mode)."""
        got: List[P.OutputPacket] = []
        while True:
            left = until - time.perf_counter()
            if left <= 0:
                return got
            out = self._recv(left)
            if out is not None:
                got.append(out)
