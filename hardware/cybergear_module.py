# pyright: reportMissingImports=false
# hardware/cybergear_module.py

import asyncio
import struct
import math
import time
from typing import List, Optional
from concurrent.futures import ThreadPoolExecutor

from .ports import find_cybergear_port

# Try to import python-can once at module level.
# Pylance will still complain normally, so we add type: ignore and pyright directive above.
try:
    import can  # type: ignore
except ImportError:
    can = None  # type: ignore[assignment]


class CyberGearModule:
    def __init__(self, interface: str = "slcan", channel: Optional[str] = None, bitrate: int = 1_000_000):
        self.interface = interface
        self.channel = channel or find_cybergear_port()
        self.bitrate = bitrate

        self.bus = None
        self.executor = ThreadPoolExecutor(max_workers=3)
        self.master_id = 0x00FD
        self.last_positions = {}
        self._can_available: Optional[bool] = None
        self.can = None  # will hold the imported module if available

    def _ensure_can(self) -> bool:
        """Check if python-can is available and cache the result."""
        if self._can_available is not None:
            return self._can_available

        if can is None:
            # Import failed at module load time
            self._can_available = False
        else:
            self.can = can
            self._can_available = True

        return self._can_available

    def connect(self):
        """Open the CAN bus for CyberGear."""
        if not self._ensure_can():
            raise RuntimeError("python-can not installed (pip install python-can)")

        try:
            self.bus = self.can.interface.Bus(
                channel=self.channel,
                interface=self.interface,
                bitrate=self.bitrate,
            )
            print("CyberGear CAN connected:", self.channel)
        except Exception as e:
            raise RuntimeError(f"Failed to open CAN bus: {e}")

    async def send_frame(self, cmd_id: int, motor_id: int, data: bytes, retry: int = 2) -> bool:
        """Send a CAN frame with simple retry logic."""
        can_id = (cmd_id << 24) | (self.master_id << 8) | motor_id
        msg = self.can.Message(arbitration_id=can_id, data=data, is_extended_id=True)

        loop = asyncio.get_event_loop()
        for _ in range(retry):
            try:
                await loop.run_in_executor(self.executor, self.bus.send, msg)
                await asyncio.sleep(0.03)
                return True
            except Exception:
                await asyncio.sleep(0.05)
        return False

    async def enable_motor(self, motor_id: int) -> bool:
        data = bytes([0] * 8)
        return await self.send_frame(0x03, motor_id, data)

    async def disable_motor(self, motor_id: int) -> bool:
        data = bytes([0] * 8)
        return await self.send_frame(0x04, motor_id, data)

    async def move_to_degrees(self, motor_id: int, deg: float, speed: float = 5.0, torque: float = 12.0) -> bool:
        rad = math.radians(deg)
        pos_bytes = struct.pack("<f", rad)
        data = bytes([0x16, 0x70, 0x00, 0x00]) + pos_bytes
        ok = await self.send_frame(0x12, motor_id, data)
        if ok:
            self.last_positions[motor_id] = rad
        return ok

    def close(self):
        """Cleanly shut down CAN and thread pool."""
        try:
            if self.bus:
                self.bus.shutdown()
        except Exception:
            pass

        try:
            self.executor.shutdown(wait=False)
        except Exception:
            pass
