"""PiPER CAN feedback health for /diagnostics (pure Python, unit tested).

Before this, a stale CAN feedback was only visible as one log line
("Feedback stale or driver not ready", "can0 is loss") after the fact. The node
records every published feedback frame here; ``statuses()`` turns the last
seconds into three checks: can_feedback (rate, age), arm_status (firmware error
bits) and command_guard (latched hold, hardware ready).
"""
from __future__ import annotations

import collections
import time
from typing import Any

WINDOW_S = 2.0
STALE_S = 0.25        # PiperSystem feedback_timeout default
MIN_RATE_HZ = 100.0   # the publish loop runs at 200 Hz


class FeedbackMonitor:
    def __init__(self, can_port: str, err_fields: tuple[str, ...]) -> None:
        self.can_port = can_port
        self.err_fields = err_fields
        self.frames: collections.deque = collections.deque()
        self.last_stamp: float | None = None
        self.abnormal: collections.deque = collections.deque()
        self.status: Any = None
        self.lost = False
        self.firmware: str | None = None   # set by the node's firmware check

    def frame(self, stamp: float, now: float | None = None) -> None:
        now = time.time() if now is None else now
        self.frames.append(now)
        self.last_stamp = stamp

    def abnormal_value(self, now: float | None = None) -> None:
        self.abnormal.append(time.time() if now is None else now)

    def _trim(self, now: float) -> None:
        for queue in (self.frames, self.abnormal):
            while queue and now - queue[0] > WINDOW_S:
                queue.popleft()

    def statuses(self, guard: Any = None, guarded: bool = False, enabled: bool = False,
                 now: float | None = None) -> list[dict[str, Any]]:
        now = time.time() if now is None else now
        self._trim(now)
        out = []
        rate = len(self.frames) / WINDOW_S
        age = None if self.last_stamp is None else now - self.last_stamp
        if self.lost:
            level, message = 2, f"{self.can_port} lost"
        elif self.last_stamp is None:
            level, message = 1, "No CAN feedback yet"
        elif age > STALE_S:
            level, message = 2, f"Feedback stale: newest CAN frame {age:.2f} s old"
        elif rate < MIN_RATE_HZ:
            level, message = 1, f"Feedback rate {rate:.0f} Hz (< {MIN_RATE_HZ:.0f})"
        else:
            level, message = 0, f"{rate:.0f} Hz, newest frame {age * 1000:.0f} ms old"
        if level == 0 and self.abnormal:
            level, message = 1, f"{len(self.abnormal)} frames with |joint| > 3.5 rad dropped in {WINDOW_S:.0f} s"
        out.append({"name": "can_feedback", "level": level, "message": message,
                    "values": {"rate_hz": f"{rate:.1f}", "age_s": "" if age is None else f"{age:.3f}",
                               "abnormal_frames": str(len(self.abnormal)), "can_port": self.can_port,
                               "enabled": str(enabled)}})

        status = self.status
        if status is None:
            out.append({"name": "arm_status", "level": 1, "message": "No arm status frame yet", "values": {}})
        else:
            errors = [f for f in self.err_fields if getattr(status, f, False)]
            err_code = getattr(status, "err_code", 0)
            values = {"ctrl_mode": str(getattr(status, "ctrl_mode", "")),
                      "arm_status": str(getattr(status, "arm_status", "")),
                      "motion_status": str(getattr(status, "motion_status", "")),
                      "teach_status": str(getattr(status, "teach_status", "")),
                      "err_code": str(err_code),
                      "firmware": self.firmware or "not checked yet"}
            if self.firmware == 'PROFILE MISMATCH':
                out.append({"name": "arm_status", "level": 2, "values": values,
                            "message": "Firmware does not match the configured SDK profile (agx_firmware)"})
            elif errors or err_code:
                message = "Firmware errors: " + (", ".join(errors) if errors else f"err_code {err_code}")
                out.append({"name": "arm_status", "level": 2, "message": message, "values": values})
            else:
                out.append({"name": "arm_status", "level": 0, "message": "No firmware errors", "values": values})

        if guarded and guard is not None:
            mono = time.monotonic()
            values = {"ready": str(guard.ready), "active": str(guard.active), "stopped": str(guard.stopped),
                      "teaching": str(guard.teaching)}
            if guard.stopped:
                out.append({"name": "command_guard", "level": 2, "values": values,
                            "message": "Commands blocked (latched hold) until enable_flag/enable_srv"})
            elif not guard.ready:
                out.append({"name": "command_guard", "level": 1, "values": values,
                            "message": "Hardware interface not ready"})
            else:
                healthy = guard.healthy(mono)
                out.append({"name": "command_guard", "level": 0 if healthy else 1, "values": values,
                            "message": ("forwarding commands" if guard.active else "idle") if healthy
                            else "Measured feedback stale"})
        return out
