# main.py
import asyncio
import os
from hardware.ports import find_dm_port, find_cybergear_port
from hardware.dm_module import DMModule
from input.f710 import F710
from sensors.ms200_lidar import MS200Wrapper
from sensors.imu_bno08x import BNO08x

try:
    from hardware.cybergear_module import CyberGearModule
    cybergear_available = True
except Exception:
    CyberGearModule = None
    cybergear_available = False

async def check_and_test():
    print("=== CHECKLIST & TESTS ===\n")
    # 1) joystick
    try:
        joy = F710()
        print("[OK] Joystick connected")
    except Exception as e:
        print("[FAIL] Joystick:", e)
        joy = None

    # 2) DM module
    try:
        dm_port = os.getenv("DM_PORT") or find_dm_port()
        dm = DMModule(dm_port)
        dm.connect()
        print("[OK] DM module connected on", dm_port)
    except Exception as e:
        print("[FAIL] DM module:", e)
        dm = None

    # 3) CyberGear
    if CyberGearModule:
        try:
            cg_port = os.getenv("CYBERGEAR_PORT") or find_cybergear_port()
            cg = CyberGearModule(channel=cg_port)
            cg.connect()
            print("[OK] CyberGear CAN connected on", cg_port)
        except Exception as e:
            print("[WARN] CyberGear:", e)
            cg = None
    else:
        print("[SKIP] CyberGear module not available (python-can?)")
        cg = None

    # 4) IMU
    # try:
    #     imu = BNO08x()
    #     imu_ok = imu.connect()
    #     print("[OK]" if imu_ok else "[WARN] IMU connection failed")
    # except Exception as e:
    #     print("[WARN] IMU:", e)
    #     imu = None

    # 5) Lidar
    # try:
    #     lidar = MS200Wrapper(port=os.getenv("LIDAR_PORT", "/dev/ttyUSB0"))
    #     lidar_ok = lidar.connect()
    #     print("[OK]" if lidar_ok else "[WARN] Lidar connect failed")
    # except Exception as e:
    #     print("[WARN] Lidar:", e)
    #     lidar = None

    print("\\n=== QUICK DM MOTORS MOVE (3s) ===")
    if dm and joy:
        await dm.enable_all()
        await dm.set_velocity_all([1.0,1.0,-1.0,-1.0])
        await asyncio.sleep(3)
        await dm.set_velocity_all([0,0,0,0])
        await dm.disable_all()
        print("[OK] DM basic move test done")
    else:
        print("[SKIP] DM move test (missing)")

    # cleanup
    if joy:
        joy.close()
    if dm:
        dm.close()
    if cg:
        try:
            cg.close()
        except: pass
    # if lidar:
    #     try:
    #         lidar.disconnect()
    #     except: pass

if __name__ == "__main__":
    asyncio.run(check_and_test())
