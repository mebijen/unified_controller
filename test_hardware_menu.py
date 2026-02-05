# test_hardware_menu.py
import sys
import time
import asyncio
import pygame

from hardware.ports import find_dm_port, find_cybergear_port
from input.f710 import F710


AXIS_LX = 0   # left stick X
AXIS_LY = 1   # left stick Y
AXIS_RY = 4   # right stick Y
BTN_B    = 1  # F710 B button
MAX_DM_SPEED = 4.0
DEADZONE = 0.08


def safe_run(name, fn):
    print(f"\n--- {name} ---")
    try:
        fn()
        print(f"[OK] {name}")
    except KeyboardInterrupt:
        print(f"[INTERRUPTED] {name}")
    except Exception as e:
        print(f"[FAIL] {name}: {e}")


# ---------------- DM MOTORS + F710 ---------------- #
def test_dm():
    """Use F710 to control DM motors (right stick Y forward/back, left stick X turn)."""
    from hardware.dm_module import DMModule

    print("[DM] Detecting port...")
    port = find_dm_port()
    print(f"[DM] Using port: {port}")

    # Joystick
    joy = F710()

    # DM init
    dm = DMModule(port)
    dm.connect()
    print("[DM] Connected. Enabling all motors...")

    # Enable motors and set velocity mode if available
    for m in dm.motors:
        try:
            dm.ctrl.enable(m)
            print(f"  - Enabled DM motor SlaveID={m.SlaveID}")
        except Exception as e:
            print(f"  ! Failed to enable motor {m.SlaveID}: {e}")
        # Optional: set control mode to velocity
        try:
            if hasattr(dm.ctrl, "control_Mode"):
                from DM_CAN_Library import DM_Control_Mode
                dm.ctrl.control_Mode(m, DM_Control_Mode.DM_Velocity)
        except Exception as e:
            print(f"  ! Failed to set velocity mode for {m.SlaveID}: {e}")

    print(
        "\n[DM] F710 control:\n"
        "  Right stick Y : forward/backward\n"
        "  Left  stick X : turn left/right\n"
        "  B button      : exit DM test\n"
    )

    try:
        running = True
        while running:
            pygame.event.pump()

            # Read axes
            ry = joy.get_axis(AXIS_RY)
            lx = joy.get_axis(AXIS_LX)

            # Deadzone
            if abs(ry) < DEADZONE:
                ry = 0.0
            if abs(lx) < DEADZONE:
                lx = 0.0

            # F710: forward is usually negative on Y, so invert
            forward = -ry * MAX_DM_SPEED
            turn = lx * MAX_DM_SPEED

            # Simple differential mapping:
            # front motors same dir, rear motors opposite (as you used before)
            v0 = forward + turn
            v1 = forward + turn
            v2 = -forward + turn
            v3 = -forward + turn

            # Send velocities
            try:
                dm.ctrl.control_Vel(dm.motors[0], v0)
                dm.ctrl.control_Vel(dm.motors[1], v1)
                dm.ctrl.control_Vel(dm.motors[2], v2)
                dm.ctrl.control_Vel(dm.motors[3], v3)
            except Exception as e:
                print("  ! control_Vel error:", e)

            # Exit on B
            if joy.get_button(BTN_B):
                running = False

            time.sleep(0.02)

    finally:
        print("\n[DM] Stopping and disabling motors...")
        try:
            for m in dm.motors:
                dm.ctrl.control_Vel(m, 0.0)
            for m in dm.motors:
                dm.ctrl.disable(m)
                print(f"  - Disabled DM motor SlaveID={m.SlaveID}")
        except Exception as e:
            print("  ! Error while disabling DM motors:", e)

        dm.close()
        pygame.quit()
        print("[DM] Test complete.")


# ---------------- IMU + F710 (just for exit) ---------------- #
def test_imu():
    """IMU test: print pose, exit with B button on F710."""
    from sensors.imu_bno08x import BNO08x

    joy = F710()
    imu = BNO08x()

    print("[IMU] Connecting...")
    if not imu.connect():
        print("[IMU] Failed to connect (or not present).")
        pygame.quit()
        return

    print(
        "[IMU] Connected.\n"
        "Streaming orientation (roll/pitch/yaw).\n"
        "Press B button to exit.\n"
    )

    try:
        while True:
            pygame.event.pump()
            pose = imu.read_pose()
            print(f"  Pose: {pose}")
            if joy.get_button(BTN_B):
                break
            time.sleep(0.1)
    finally:
        pygame.quit()
        print("[IMU] Test complete.")


# ---------------- CYBERGEAR + F710 (async) ---------------- #
def test_cybergear():
    """CyberGear test with F710 D-pad to step angles, B to exit (uses asyncio)."""
    from hardware.cybergear_module import CyberGearModule

    async def cg_loop():
        joy = F710()

        print("[CG] Detecting CAN channel...")
        try:
            channel = find_cybergear_port()
        except Exception as e:
            print(f"[CG] Could not auto-detect CyberGear port: {e}")
            pygame.quit()
            return

        print(f"[CG] Using channel: {channel}")
        cg = CyberGearModule(channel=channel)

        print("[CG] Connecting CAN...")
        cg.connect()
        print(
            "[CG] Connected.\n"
            "F710 controls:\n"
            "  D-pad UP/DOWN : increase/decrease angle (0–45°)\n"
            "  B button      : exit CyberGear test\n"
        )

        angle = 0.0  # degrees
        try:
            while True:
                pygame.event.pump()
                hat_x, hat_y = joy.get_hat(0)

                # Step angle by 5° for each D-pad press
                if hat_y > 0:
                    angle = min(angle + 5.0, 45.0)
                elif hat_y < 0:
                    angle = max(angle - 5.0, 0.0)

                # Send same angle to all 4 motors:
                # motors 1,2: +angle, motors 3,4: -angle (typical symmetric)
                for mid in (1, 2):
                    await cg.move_to_degrees(mid, angle)
                for mid in (3, 4):
                    await cg.move_to_degrees(mid, -angle)

                print(f"\r[CG] Target angle: {angle:.1f}°   ", end="", flush=True)

                if joy.get_button(BTN_B):
                    break

                await asyncio.sleep(0.1)
        finally:
            print("\n[CG] Closing CAN...")
            cg.close()
            pygame.quit()
            print("[CG] Test complete.")

    asyncio.run(cg_loop())


# ---------------- LIDAR + F710 (exit with B) ---------------- #
def test_lidar():
    """LIDAR test using MS200Wrapper: read scans until B is pressed."""
    from sensors.ms200_lidar import MS200Wrapper

    joy = F710()

    # Adjust port for your platform (e.g. COMx on Windows, /dev/ttyUSB0 on Linux)
    port = "/dev/ttyUSB0"
    print(f"[LIDAR] Using port: {port}")

    lidar = MS200Wrapper(port=port)
    print("[LIDAR] Connecting...")
    if not lidar.connect():
        print("[LIDAR] Failed to connect.")
        pygame.quit()
        return

    print(
        "[LIDAR] Connected.\n"
        "Streaming scans.\n"
        "Press B button to exit.\n"
    )

    try:
        while True:
            pygame.event.pump()
            scan = lidar.read_scan()
            print("  Scan:", scan)
            if joy.get_button(BTN_B):
                break
            time.sleep(0.1)
    finally:
        lidar.disconnect()
        pygame.quit()
        print("[LIDAR] Test complete.")


MENU = {
    "1": ("DM motors (F710)", test_dm),
    "2": ("IMU (F710 exit)", test_imu),
    "3": ("CyberGear (F710)", test_cybergear),
    "4": ("LIDAR (F710 exit)", test_lidar),
    "5": ("ALL", None),
    "0": ("Exit", None),
}


def print_menu():
    print("\n===== Hardware Test Menu =====")
    for k, (name, _) in MENU.items():
        print(f"{k}. {name}")


if __name__ == "__main__":
    while True:
        print_menu()
        choice = input("Select option(s) (e.g. 1 or 1,3 or 5): ").strip()

        if choice == "0":
            sys.exit(0)

        selections = [c.strip() for c in choice.split(",")]

        if "5" in selections:
            for key in ["1", "2", "3", "4"]:
                name, fn = MENU[key]
                safe_run(name, fn)
        else:
            for key in selections:
                if key in MENU and MENU[key][1]:
                    name, fn = MENU[key]
                    safe_run(name, fn)
                else:
                    print(f"Invalid option: {key}")
