# input/f710.py
import pygame, asyncio
class F710:
    def __init__(self):
        pygame.init(); pygame.joystick.init(); self.j=None
        if pygame.joystick.get_count()>0: self.j=pygame.joystick.Joystick(0); self.j.init(); print("Joystick:", self.j.get_name())
        else: raise RuntimeError("No joystick found")
    async def update(self): pygame.event.pump(); await asyncio.sleep(0)
    def get_axis(self, axis:int):
        if not self.j: return 0.0
        return self.j.get_axis(axis)
    def get_button(self, b:int):
        if not self.j: return False
        return self.j.get_button(b)
    def get_hat(self, idx=0):
        if not self.j: return (0,0)
        return self.j.get_hat(idx)
    def close(self):
        try: pygame.quit()
        except: pass
