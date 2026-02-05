# control/dm_control.py
import asyncio, time, math
from typing import List
from config.constants import *
from utils.math_utils import normalize_angle_deg, closest_target, clamp
class DMControlLogic:
    def __init__(self, dm_module):
        self.dm=dm_module; self.dm_moving_to_target=False
        self.motor_position_sets=[[340,100,220],[300,60,180],[260,20,140],[300,60,180]]
        self.initial_targets=[100,60,20,60]; self.first_press=True
        self.dm_target_degrees=[0,0,0,0]; self.position_tolerance=2.0; self.kp=0.02; self.last_button_pressed=False
    async def enable_all(self):
        if not hasattr(self.dm,'enable_all'): return False
        await self.dm.enable_all(); return True
    async def disable_all(self):
        if not hasattr(self.dm,'disable_all'): return False
        await self.dm.disable_all(); return True
    def _read_current_degrees(self)->List[float]:
        try:
            degs=[]
            for m in self.dm.motors:
                if hasattr(m,"getPosition"):
                    pos=m.getPosition()
                    try: deg=normalize_angle_deg(math.degrees(pos))
                    except: deg=normalize_angle_deg(float(pos))
                else: deg=0.0
                degs.append(deg)
            return degs
        except: return [0.0 for _ in self.dm.motors]
    async def update(self, joystick, controller_context):
        btn_south=joystick.get_button(BTN_SOUTH)
        if btn_south and not self.last_button_pressed:
            if self.first_press:
                self.dm_target_degrees=self.initial_targets.copy(); self.first_press=False
            else:
                current_degs=self._read_current_degrees()
                self.dm_target_degrees=[closest_target(current_degs[i], self.motor_position_sets[i]) for i in range(len(self.dm.motors))]
            self.dm_moving_to_target=True
        self.last_button_pressed=btn_south
        ry=joystick.get_axis(AXIS_RY); lx=joystick.get_axis(AXIS_LX)
        speed_fb=0.0; speed_lr=0.0
        if abs(ry)>JOYSTICK_DEADZONE: speed_fb=-ry*MAX_DM_SPEED
        if abs(lx)>JOYSTICK_DEADZONE: speed_lr=lx*MAX_DM_SPEED
        if self.dm_moving_to_target:
            curr=self._read_current_degrees(); vel_cmds=[]; all_at_target=True
            for i in range(len(self.dm.motors)):
                error=(self.dm_target_degrees[i]-curr[i])
                if error>180: error-=360
                if error<-180: error+=360
                vel=clamp(self.kp*error, -MAX_DM_VELOCITY, MAX_DM_VELOCITY)
                if abs(error)<=self.position_tolerance: vel=0.0
                else: all_at_target=False
                vel_cmds.append(vel)
            await self.dm.set_velocity_all(vel_cmds)
            if all_at_target: self.dm_moving_to_target=False
        else:
            if abs(speed_fb)<1e-3 and abs(speed_lr)<1e-3:
                await self.dm.set_velocity_all([0]*len(self.dm.motors))
            else:
                v=[0]*len(self.dm.motors); v_fb=speed_fb; v_lr=speed_lr
                v[0]=v_fb+v_lr; v[1]=v_fb+v_lr; v[2]=-v_fb+v_lr; v[3]=-v_fb+v_lr
                await self.dm.set_velocity_all(v)
