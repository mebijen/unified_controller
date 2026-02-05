# # hardware/ports.py
# import os, glob, platform
# def get_env_or_none(name: str):
#     v = os.getenv(name)
#     return v if v else None
# def find_dm_port() -> str:
#     env = get_env_or_none("DM_PORT")
#     if env:
#         full = rf"\\.\{env}" if platform.system()=="Windows" else env
#         if os.path.exists(full):
#             print(f"Using DM port from DM_PORT: {env}")
#             return env
#         else:
#             raise RuntimeError(f"DM_PORT={env} set but device not found: {full}")
#     system = platform.system()
#     if system == "Linux":
#         if os.path.exists("/dev/DMmotorUSB"):
#             return "/dev/DMmotorUSB"
#         usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
#         if usb_ports:
#             return usb_ports[0]
#     elif system == "Windows":
#         for i in range(1, 21):
#             port = f"COM{i}"
#             if os.path.exists(f"\\\\.\\{port}"):
#                 return port
#     raise RuntimeError("DM port not found. Set DM_PORT environment variable if needed.")
# def find_cybergear_port() -> str:
#     env = get_env_or_none("CYBERGEAR_PORT")
#     if env:
#         full = rf"\\.\{env}" if platform.system()=="Windows" else env
#         if os.path.exists(full):
#             print(f"Using CyberGear port from CYBERGEAR_PORT: {env}")
#             return env
#         else:
#             raise RuntimeError(f"CYBERGEAR_PORT={env} set but device not found: {full}")
#     system = platform.system()
#     if system == "Linux":
#         if os.path.exists("/dev/CyberGearUSB"):
#             return "/dev/CyberGearUSB"
#         acm = sorted(glob.glob("/dev/ttyACM*"))
#         if acm:
#             return acm[-1]
#     raise RuntimeError("CyberGear port not configured. Set CYBERGEAR_PORT on Windows.")
# hardware/ports.py
"""
Improved port detection for DM motors and CyberGear USB-CAN adapter.

Behavior:
 - If DM_PORT or CYBERGEAR_PORT environment variables are set, those are used (and validated).
 - On Linux: prefer explicit device names, otherwise look for /dev/ttyACM* and /dev/ttyUSB*.
 - On Windows: if pyserial is installed, inspect connected ports and pick a likely USB device.
   Otherwise fall back to scanning COM1..COM20 for existence.
"""

import os
import glob
import platform
from typing import Optional

def _env_or_none(name: str) -> Optional[str]:
    v = os.getenv(name)
    return v if v else None

def _exists_windows_path(port: str) -> bool:
    # On Windows, os.path.exists('\\.\COMx') returns True for existing COM ports
    try:
        return os.path.exists(rf"\\.\{port}")
    except Exception:
        return False

def find_dm_port() -> str:
    """Find DM motor serial port."""
    env = _env_or_none("DM_PORT")
    if env:
        # Validate on Windows using \\.\COMx
        if platform.system() == "Windows":
            if _exists_windows_path(env):
                print(f"Using DM port from DM_PORT: {env}")
                return env
            raise RuntimeError(f"DM_PORT={env} set but device not found: \\\\.\\{env}")
        else:
            if os.path.exists(env):
                print(f"Using DM port from DM_PORT: {env}")
                return env
            raise RuntimeError(f"DM_PORT={env} set but device not found: {env}")

    system = platform.system()
    if system == "Linux":
        # Common candidate path used by some setups
        if os.path.exists("/dev/DMmotorUSB"):
            return "/dev/DMmotorUSB"
        usb_ports = sorted(glob.glob("/dev/ttyUSB*"))
        acm_ports = sorted(glob.glob("/dev/ttyACM*"))
        # Prefer ttyUSB then ttyACM
        if usb_ports:
            return usb_ports[0]
        if acm_ports:
            return acm_ports[0]
    elif system == "Windows":
        # Try to use pyserial to inspect COM ports first (more reliable)
        try:
            import serial.tools.list_ports as list_ports  # type: ignore
            ports = list(list_ports.comports())
            if ports:
                # simple heuristic: prefer ports whose description or hwid mention USB/FTDI/CP210
                candidates = []
                for p in ports:
                    desc = (p.description or "").lower()
                    hwid = (p.hwid or "").lower()
                    if any(k in desc for k in ("usb", "ftdi", "cp210", "cp21", "usb-serial", "uart")) \
                       or any(k in hwid for k in ("vid", "pid", "usb")):
                        candidates.append(p.device)
                if candidates:
                    return candidates[0]
                # fallback: return first port device name
                return ports[0].device
        except Exception:
            # pyserial not available; fallback to probing COM1..COM20
            for i in range(1, 21):
                port = f"COM{i}"
                if _exists_windows_path(port):
                    return port

    raise RuntimeError("DM port not found. Set DM_PORT environment variable if needed.")

def find_cybergear_port() -> str:
    """Find CyberGear USB-CAN adapter port."""
    env = _env_or_none("CYBERGEAR_PORT")
    if env:
        if platform.system() == "Windows":
            if _exists_windows_path(env):
                print(f"Using CyberGear port from CYBERGEAR_PORT: {env}")
                return env
            raise RuntimeError(f"CYBERGEAR_PORT={env} set but device not found: \\\\.\\{env}")
        else:
            if os.path.exists(env):
                print(f"Using CyberGear port from CYBERGEAR_PORT: {env}")
                return env
            raise RuntimeError(f"CYBERGEAR_PORT={env} set but device not found: {env}")

    system = platform.system()
    if system == "Linux":
        if os.path.exists("/dev/CyberGearUSB"):
            return "/dev/CyberGearUSB"
        acm = sorted(glob.glob("/dev/ttyACM*"))
        if acm:
            return acm[-1]
        usb = sorted(glob.glob("/dev/ttyUSB*"))
        if usb:
            return usb[-1]
    elif system == "Windows":
        try:
            import serial.tools.list_ports as list_ports  # type: ignore
            ports = list(list_ports.comports())
            # Heuristic: look for keywords that suggest USB-CAN / serial adapters
            candidates = []
            for p in ports:
                desc = (p.description or "").lower()
                hwid = (p.hwid or "").lower()
                if any(k in desc for k in ("can", "slcan", "usb-to-can", "usb can", "can-")) \
                   or any(k in desc for k in ("ftdi", "cp210", "cp21", "usb-serial")) \
                   or any(k in hwid for k in ("vid", "pid", "usb")):
                    candidates.append(p.device)
            if candidates:
                # return the last attached candidate (or choose first if you prefer)
                return candidates[-1]
            if ports:
                return ports[0].device
        except Exception:
            # fallback to probing COM1..COM20
            for i in range(1, 21):
                port = f"COM{i}"
                if _exists_windows_path(port):
                    return port

    raise RuntimeError("CyberGear port not configured. Set CYBERGEAR_PORT on Windows or plug the adapter in.")
