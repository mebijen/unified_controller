# sensors/ms200_lidar.py
try:
    from ms200_lidar_visualizer import MS200Lidar
except Exception:
    MS200Lidar = None
class MS200Wrapper:
    def __init__(self, port="/dev/ttyUSB0", baud=230400):
        if MS200Lidar is None: raise RuntimeError("MS200 visualizer module not available")
        self.lidar = MS200Lidar(port=port, baudrate=baud)
    def connect(self): return self.lidar.connect()
    def disconnect(self): return self.lidar.disconnect()
    def read_scan(self): return self.lidar.read_scan()
