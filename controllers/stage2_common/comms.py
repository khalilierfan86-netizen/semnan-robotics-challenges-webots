"""JSON-over-Webots Emitter/Receiver radio communication helper."""
from __future__ import annotations

import json
from typing import Any, Dict, List, Optional


class RadioLink:
    """Reliable JSON message transport over Webots Emitter + Receiver."""

    def __init__(
        self,
        robot: Any,
        emitter_name: str = "emitter",
        receiver_name: str = "receiver",
        timestep: int = 32,
        channel: Optional[int] = None,
    ):
        self.robot = robot
        self.emitter = robot.getDevice(emitter_name)
        self.receiver = robot.getDevice(receiver_name)
        self.has_emitter = self.emitter is not None
        self.has_receiver = self.receiver is not None
        if self.has_receiver:
            self.receiver.enable(timestep)
            if channel is not None:
                self.receiver.setChannel(channel)
        if self.has_emitter and channel is not None:
            self.emitter.setChannel(channel)
        self.seq = 0
        self.tx_count = 0
        self.rx_count = 0
        self.rx_errors = 0

    def send(self, payload: Dict[str, Any]) -> bool:
        if not self.has_emitter:
            return False
        self.seq += 1
        msg = dict(payload)
        msg.setdefault("src", self.robot.getName())
        msg["seq"] = self.seq
        msg["t"] = round(float(self.robot.getTime()), 4)
        try:
            data = json.dumps(msg, separators=(",", ":"), allow_nan=False).encode("utf-8")
        except (TypeError, ValueError):
            return False
        self.emitter.send(data)
        self.tx_count += 1
        return True

    def receive_all(self) -> List[Dict[str, Any]]:
        if not self.has_receiver:
            return []
        out: List[Dict[str, Any]] = []
        while self.receiver.getQueueLength() > 0:
            try:
                raw = self.receiver.getString()
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    out.append(parsed)
                    self.rx_count += 1
                else:
                    self.rx_errors += 1
            except (TypeError, ValueError, UnicodeDecodeError):
                self.rx_errors += 1
            finally:
                self.receiver.nextPacket()
        return out
