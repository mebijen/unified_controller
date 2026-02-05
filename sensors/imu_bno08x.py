# pyright: reportMissingImports=false
# sensors/imu_bno08x.py
import time, math
from typing import TYPE_CHECKING

try:
    import board  # type: ignore
    import busio  # type: ignore
    from adafruit_bno08x.i2c import BNO08X_I2C  # type: ignore
except Exception:
    BNO08X_I2C = None

if TYPE_CHECKING:
    # For Pylance only – so it knows these symbols exist
    import board
    import busio
    from adafruit_bno08x.i2c import BNO08X_I2C  # noqa: F401

def quaternion_to_euler(qi, qj, qk, qr):
    sinr = 2 * (qr * qi + qj * qk)
    cosr = 1 - 2 * (qi * qi + qj * qj)
    roll = math.atan2(sinr, cosr)

    sinp = 2 * (qr * qj - qk * qi)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny = 2 * (qr * qk + qi * qj)
    cosy = 1 - 2 * (qj * qj + qk * qk)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw

class BNO08x:
    def __init__(self, i2c=None, address=0x4B):
        if BNO08X_I2C is None:
            raise RuntimeError("Adafruit BNO08x library not installed")
        self.i2c = i2c or (board.SCL, board.SDA)
        self.address = address
        self.dev = None

    def connect(self):
        try:
            if hasattr(board, "I2C"):
                i2c = board.I2C()  # type: ignore[attr-defined]
            else:
                i2c = busio.I2C(board.SCL, board.SDA)  # type: ignore[attr-defined]
            self.dev = BNO08X_I2C(i2c, address=self.address)
            self.dev.enable_feature(self.dev.BNO_REPORT_ROTATION_VECTOR)
            return True
        except Exception as e:
            print("BNO connect failed:", e)
            return False

    def read_pose(self):
        if not self.dev:
            return None
        qi, qj, qk, qr = self.dev.quaternion
        roll, pitch, yaw = quaternion_to_euler(qi, qj, qk, qr)
        return {"roll": roll, "pitch": pitch, "yaw": yaw}
