# hardware/dm_module.py
import time, asyncio, serial
from typing import List
from .DM_CAN_Library import *
class DMModule:
    def __init__(self, port: str, baud: int = 921600):
        self.port = port; self.baud = baud; self.ser=None; self.ctrl=None; self.motors=[]
        self.initialized=False
    def connect(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
        self.ctrl = MotorControl(self.ser)
        m1 = Motor(DM_Motor_Type.DM6006, SlaveID=0x01, MasterID=0x11)
        m2 = Motor(DM_Motor_Type.DM6006, SlaveID=0x02, MasterID=0x12)
        m3 = Motor(DM_Motor_Type.DM6006, SlaveID=0x03, MasterID=0x13)
        m4 = Motor(DM_Motor_Type.DM6006, SlaveID=0x04, MasterID=0x14)
        self.motors=[m1,m2,m3,m4]
        for m in self.motors: self.ctrl.addMotor(m)
        self.initialized=True
    async def set_velocity_all(self, v_list):
        if not self.initialized: raise RuntimeError("DMModule not initialized")
        loop = asyncio.get_event_loop()
        def _set():
            for motor, v in zip(self.motors, v_list):
                try: self.ctrl.control_Vel(motor, v)
                except Exception as e: print("DM set vel error:", e)
        await loop.run_in_executor(None, _set)
    async def enable_all(self):
        loop = asyncio.get_event_loop()
        def _enable():
            for m in self.motors:
                try: self.ctrl.enable(m)
                except Exception as e: print("DM enable error:", e)
                time.sleep(0.05)
        await loop.run_in_executor(None, _enable)
    async def disable_all(self):
        loop = asyncio.get_event_loop()
        def _disable():
            for m in self.motors:
                try: self.ctrl.disable(m)
                except Exception as e: print("DM disable error:", e)
                time.sleep(0.05)
        await loop.run_in_executor(None, _disable)
    def close(self):
        try:
            if self.ser and self.ser.is_open: self.ser.close()
        except: pass
