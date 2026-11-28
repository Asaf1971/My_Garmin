from collections import deque
from dataclasses import dataclass, field
import time


@dataclass
class SimMessage:
    msg_type: str
    payload: dict = field(default_factory=dict)
    sim_time_s: float = 0.0


class DeterministicCommandQueue:
    """תור הודעות/אירועים דטרמיניסטי לעיבוד בטיק הסימולציה."""

    def __init__(self, max_queue_len: int = 256):
        self.max_queue_len = max_queue_len
        self._queue: deque[SimMessage] = deque()
        self.dropped_count = 0

    def push(self, msg: SimMessage) -> bool:
        if len(self._queue) >= self.max_queue_len:
            self.dropped_count += 1
            return False
        self._queue.append(msg)
        return True

    def pop_all(self) -> list[SimMessage]:
        items = list(self._queue)
        self._queue.clear()
        return items

    def __len__(self) -> int:
        return len(self._queue)


class UdpGpsBridge:
    """גשר קליטת GPS מ-LiveGpsUdpReceiver אל תור הפקודות הדטרמיניסטי."""

    def __init__(self, udp_receiver, command_queue: DeterministicCommandQueue | None = None):
        self.udp_receiver = udp_receiver
        self.command_queue = command_queue
        self._last_seq = 0
        self.packets_forwarded = 0

    def start(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "start"):
            self.udp_receiver.start()

    def stop(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "stop"):
            self.udp_receiver.stop()

    def poll(self, sim_time_s: float = 0.0) -> dict | None:
        if self.udp_receiver is None:
            return None
        snap = self.udp_receiver.get_snapshot()
        pt = snap.get("point")
        seq = snap.get("seq", 0)
        if pt is not None and seq != self._last_seq:
            self._last_seq = seq
            self.packets_forwarded += 1
            if self.command_queue is not None:
                self.command_queue.push(
                    SimMessage(
                        msg_type="GPS_FIX",
                        payload={"point": pt, "seq": seq, "age_sec": snap.get("age_sec", 0.0)},
                        sim_time_s=sim_time_s,
                    )
                )
        return snap


class TileStoreAdapter:
    """מתאם טעינת אריחים עם תמיכה בהזרקת תקלות/עיכובי SD ללא תלות ב-pygame."""

    def __init__(
        self,
        tile_loader_fn=None,
        inject_missing_tiles: set[tuple[int, int, int]] | None = None,
        sd_delay_ms: float = 0.0,
    ):
        self._tile_loader_fn = tile_loader_fn
        self.missing_tiles = set(inject_missing_tiles or set())
        self.sd_delay_ms = max(0.0, sd_delay_ms)

    def load_tile(self, key: tuple[int, int, int]):
        if self.sd_delay_ms > 0.0:
            time.sleep(self.sd_delay_ms / 1000.0)
        if key in self.missing_tiles:
            return None
        if self._tile_loader_fn is not None:
            return self._tile_loader_fn(key)
        return {"tile_key": key, "status": "placeholder"}
