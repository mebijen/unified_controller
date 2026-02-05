# control/cybergear_control.py
import time, asyncio
from config.constants import *
from utils.math_utils import clamp
class CyberGearControlLogic:
    def __init__(self, cg_module):
        self.cg=cg_module; self.position=0; self.pair1=0; self.pair2=0
        self.last_hat=(0,0); self.last_cmd_time=0.0; self.cmd_delay=0.5
    async def enable_all(self):
        if not hasattr(self.cg,'enable_motor'): return False
        tasks=[self.cg.enable_motor(mid) for mid in CYBERGEAR_IDS]; await asyncio.gather(*tasks); return True
    async def disable_all(self):
        if not hasattr(self.cg,'disable_motor'): return False
        tasks=[self.cg.disable_motor(mid) for mid in CYBERGEAR_IDS]; await asyncio.gather(*tasks); return True
    async def update(self, joystick, controller_context):
        now=time.time()
        if now-self.last_cmd_time<self.cmd_delay: return
        if not hasattr(joystick,'get_hat'): return
        hat=joystick.get_hat(0) if joystick.get_hat else (0,0)
        btn_north=joystick.get_button(BTN_NORTH); btn_east=joystick.get_button(BTN_EAST)
        if hat==self.last_hat: return
        hx,hy=hat; command_sent=False
        if btn_north and hy!=0:
            delta=-CYBERGEAR_INCREMENT_DEG if hy<0 else CYBERGEAR_INCREMENT_DEG
            new=clamp(self.pair1+delta, CYBERGEAR_MIN_DEG, CYBERGEAR_MAX_DEG); self.pair1=new
            await self.cg.move_to_degrees(1, self.pair1, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
            await self.cg.move_to_degrees(3, -self.pair1, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
            command_sent=True
        elif btn_east and hy!=0:
            delta=-CYBERGEAR_INCREMENT_DEG if hy<0 else CYBERGEAR_INCREMENT_DEG
            new=clamp(self.pair2+delta, CYBERGEAR_MIN_DEG, CYBERGEAR_MAX_DEG); self.pair2=new
            await self.cg.move_to_degrees(2, self.pair2, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
            await self.cg.move_to_degrees(4, -self.pair2, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
            command_sent=True
        elif not btn_north and not btn_east:
            if hy>0:
                new=clamp(self.position+CYBERGEAR_INCREMENT_DEG, CYBERGEAR_MIN_DEG, CYBERGEAR_MAX_DEG); self.position=new
                for mid in CYBERGEAR_FORWARD: await self.cg.move_to_degrees(mid, self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                for mid in CYBERGEAR_REVERSE: await self.cg.move_to_degrees(mid, -self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                command_sent=True
            elif hy<0:
                new=clamp(self.position-CYBERGEAR_INCREMENT_DEG, CYBERGEAR_MIN_DEG, CYBERGEAR_MAX_DEG); self.position=new
                for mid in CYBERGEAR_FORWARD: await self.cg.move_to_degrees(mid, self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                for mid in CYBERGEAR_REVERSE: await self.cg.move_to_degrees(mid, -self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                command_sent=True
            elif hx<0:
                self.position=CYBERGEAR_MAX_DEG
                for mid in CYBERGEAR_FORWARD: await self.cg.move_to_degrees(mid, self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                for mid in CYBERGEAR_REVERSE: await self.cg.move_to_degrees(mid, -self.position, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                command_sent=True
            elif hx>0:
                self.position=CYBERGEAR_MIN_DEG
                for mid in CYBERGEAR_IDS: await self.cg.move_to_degrees(mid, 0, CYBERGEAR_SPEED, CYBERGEAR_TORQUE)
                command_sent=True
        if command_sent: self.last_cmd_time=now
        self.last_hat=hat
