#!/usr/bin/env python3
import serial
import struct
import time
import math
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Circle
import numpy as np
from collections import deque
import csv
from datetime import datetime

class MS200Lidar:
    def __init__(self, port='/dev/ttyUSB0', baudrate=230400):
        """
        Initialize MS200 Lidar
        port: Serial port (USB: /dev/ttyUSB0, GPIO: /dev/ttyAMA0 or /dev/serial0)
        baudrate: 230400 (default for MS200)
        """
        self.port = port
        self.baudrate = baudrate
        self.serial = None
        self.is_connected = False

        # CRC-8 lookup table from manual
        self.CRC_TABLE = [
            0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae,
            0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
            0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07,
            0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
            0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1,
            0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
            0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18,
            0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
            0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90,
            0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
            0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39,
            0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
            0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f,
            0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
            0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26,
            0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
            0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2,
            0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
            0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b,
            0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
            0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd,
            0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
            0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64,
            0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
            0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec,
            0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
            0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45,
            0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
            0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3,
            0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
            0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a,
            0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8
        ]

    def calculate_crc8(self, data):
        """Calculate CRC-8 checksum"""
        crc = 0
        for byte in data:
            crc = self.CRC_TABLE[(crc ^ byte) & 0xFF]
        return crc

    def connect(self):
        """Connect to the lidar"""
        try:
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1
            )
            self.is_connected = True
            print(f"Connected to MS200 on {self.port}")
            time.sleep(0.1)
            return True
        except Exception as e:
            print(f"Connection error: {e}")
            return False

    def disconnect(self):
        """Disconnect from the lidar"""
        if self.serial and self.serial.is_open:
            self.serial.close()
            self.is_connected = False
            print("Disconnected from MS200")

    def parse_point_cloud(self, data):
        """Parse point cloud data packet"""
        points = []

        # Data format from manual
        frame_header = data[0]
        num_points = data[1] & 0x1F  # Lower 5 bits
        speed = struct.unpack('<H', data[2:4])[0]  # Rotation speed (°/s)
        start_angle = struct.unpack('<H', data[4:6])[0] * 0.01  # Start angle

        # Parse each point (3 bytes per point)
        for i in range(num_points):
            offset = 6 + (i * 3)
            distance = struct.unpack('<H', data[offset:offset+2])[0]  # mm
            intensity = data[offset+2]

            # Calculate angle for this point
            end_angle_offset = 6 + (num_points * 3)
            end_angle = struct.unpack('<H', data[end_angle_offset:end_angle_offset+2])[0] * 0.01

            # Linear interpolation for angle
            if num_points > 1:
                step = (end_angle - start_angle) / (num_points - 1)
                angle = start_angle + (i * step)
            else:
                angle = start_angle

            # Convert to Cartesian coordinates
            angle_rad = math.radians(angle)
            x = distance * math.cos(angle_rad)
            y = distance * math.sin(angle_rad)

            points.append({
                'distance': distance,
                'angle': angle,
                'intensity': intensity,
                'x': x,
                'y': y
            })

        timestamp_offset = 6 + (num_points * 3) + 2
        timestamp = struct.unpack('<H', data[timestamp_offset:timestamp_offset+2])[0]

        return {
            'points': points,
            'speed': speed,
            'start_angle': start_angle,
            'timestamp': timestamp,
            'num_points': num_points
        }

    def read_scan(self):
        """Read one complete scan from lidar"""
        while self.serial.in_waiting > 0:
            # Look for frame header 0x54
            if ord(self.serial.read(1)) == 0x54:
                num_points_byte = ord(self.serial.read(1))
                num_points = num_points_byte & 0x1F

                # Calculate packet size
                packet_size = 10 + (num_points * 3) + 1

                # Read rest of packet
                data = bytearray([0x54, num_points_byte])
                data.extend(self.serial.read(packet_size - 2))

                # Verify checksum
                calculated_crc = self.calculate_crc8(data[:-1])
                received_crc = data[-1]

                if calculated_crc == received_crc:
                    return self.parse_point_cloud(data)

        return None


class LidarVisualizer:
    def __init__(self, lidar, max_range=2000, save_data=True):
        """
        Initialize the visualizer
        lidar: MS200Lidar instance
        max_range: Maximum range to display in mm
        save_data: Whether to save data to CSV
        """
        self.lidar = lidar
        self.max_range = max_range
        self.save_data = save_data

        # Data storage
        self.scan_buffer = deque(maxlen=100)  # Keep last 100 scans
        self.all_points_x = []
        self.all_points_y = []
        self.all_intensities = []

        # Statistics
        self.scan_count = 0
        self.start_time = time.time()

        # CSV file setup
        if self.save_data:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.csv_filename = f"lidar_data_{timestamp}.csv"
            self.csv_file = open(self.csv_filename, 'w', newline='')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(['scan_id', 'point_id', 'timestamp', 'distance_mm',
                                     'angle_deg', 'intensity', 'x_mm', 'y_mm',
                                     'rotation_speed_deg_s'])
            print(f"Saving data to: {self.csv_filename}")

        # Setup matplotlib
        self.setup_plot()

    def setup_plot(self):
        """Setup the matplotlib figure and subplots"""
        plt.style.use('dark_background')
        self.fig = plt.figure(figsize=(16, 8))

        # Create subplots
        gs = self.fig.add_gridspec(2, 3, hspace=0.3, wspace=0.3)

        # Main polar/cartesian view
        self.ax_main = self.fig.add_subplot(gs[:, 0:2])
        self.ax_main.set_xlim(-self.max_range, self.max_range)
        self.ax_main.set_ylim(-self.max_range, self.max_range)
        self.ax_main.set_aspect('equal')
        self.ax_main.grid(True, alpha=0.3)
        self.ax_main.set_xlabel('X (mm)')
        self.ax_main.set_ylabel('Y (mm)')
        self.ax_main.set_title('MS200 Lidar - Real-time Scan')

        # Add range circles
        for r in [500, 1000, 1500, 2000]:
            circle = Circle((0, 0), r, fill=False, color='gray', alpha=0.3, linestyle='--')
            self.ax_main.add_patch(circle)

        # Distance histogram
        self.ax_dist = self.fig.add_subplot(gs[0, 2])
        self.ax_dist.set_xlabel('Distance (mm)')
        self.ax_dist.set_ylabel('Count')
        self.ax_dist.set_title('Distance Distribution')

        # Intensity plot
        self.ax_intensity = self.fig.add_subplot(gs[1, 2])
        self.ax_intensity.set_xlabel('Angle (°)')
        self.ax_intensity.set_ylabel('Intensity')
        self.ax_intensity.set_title('Intensity vs Angle')

        # Initialize scatter plot
        self.scatter = self.ax_main.scatter([], [], c=[], s=20, cmap='hot',
                                           vmin=0, vmax=255, alpha=0.8)

        # Add colorbar for intensity
        self.cbar = plt.colorbar(self.scatter, ax=self.ax_main, label='Intensity')

        # Text for statistics
        self.stats_text = self.ax_main.text(0.02, 0.98, '', transform=self.ax_main.transAxes,
                                           verticalalignment='top', fontsize=10,
                                           bbox=dict(boxstyle='round', facecolor='black', alpha=0.7))

    def update_plot(self, frame):
        """Update the plot with new data"""
        # Read new scan
        scan = self.lidar.read_scan()

        if scan and scan['points']:
            self.scan_count += 1

            # Print progress every 10 scans
            if self.scan_count % 10 == 0:
                print(f"Scans received: {self.scan_count}", end='\r')

            # Extract data
            x_data = []
            y_data = []
            intensities = []
            distances = []
            angles = []

            for point in scan['points']:
                if point['distance'] > 0:  # Filter out zero readings
                    x_data.append(point['x'])
                    y_data.append(point['y'])
                    intensities.append(point['intensity'])
                    distances.append(point['distance'])
                    angles.append(point['angle'])

            # Save to CSV
            if self.save_data and scan['points']:
                for i, point in enumerate(scan['points']):
                    self.csv_writer.writerow([
                        self.scan_count, i+1, scan['timestamp'],
                        point['distance'], point['angle'], point['intensity'],
                        point['x'], point['y'], scan['speed']
                    ])

            # Update main scatter plot
            if x_data and y_data:
                self.scatter.set_offsets(np.c_[x_data, y_data])
                self.scatter.set_array(np.array(intensities))

                # Update distance histogram
                self.ax_dist.clear()
                self.ax_dist.hist(distances, bins=30, color='cyan', alpha=0.7, edgecolor='black')
                self.ax_dist.set_xlabel('Distance (mm)')
                self.ax_dist.set_ylabel('Count')
                self.ax_dist.set_title('Distance Distribution')
                self.ax_dist.grid(True, alpha=0.3)

                # Update intensity vs angle plot
                self.ax_intensity.clear()
                self.ax_intensity.scatter(angles, intensities, c=intensities,
                                         cmap='hot', s=30, alpha=0.6)
                self.ax_intensity.set_xlabel('Angle (°)')
                self.ax_intensity.set_ylabel('Intensity')
                self.ax_intensity.set_title('Intensity vs Angle')
                self.ax_intensity.grid(True, alpha=0.3)
                self.ax_intensity.set_ylim(0, 255)

                # Update statistics
                elapsed_time = time.time() - self.start_time
                scan_rate = self.scan_count / elapsed_time if elapsed_time > 0 else 0

                stats_str = f"Scans: {self.scan_count}\n"
                stats_str += f"Rate: {scan_rate:.1f} Hz\n"
                stats_str += f"Points: {scan['num_points']}\n"
                stats_str += f"Speed: {scan['speed']}°/s\n"
                stats_str += f"Valid: {len(x_data)}/{scan['num_points']}"

                self.stats_text.set_text(stats_str)

        return self.scatter, self.stats_text

    def run(self):
        """Run the visualization"""
        print("\nStarting visualization...")
        print("Press Ctrl+C to stop")
        print("Close the plot window to exit")

        try:
            # Create animation and store as instance variable to prevent garbage collection
            self.ani = animation.FuncAnimation(self.fig, self.update_plot,
                                        interval=50, blit=False, cache_frame_data=False)
            plt.show()

        except KeyboardInterrupt:
            print("\n\nStopping visualization...")

        finally:
            # Cleanup
            if self.save_data:
                self.csv_file.close()
                print(f"\nData saved to: {self.csv_filename}")

            print(f"Total scans: {self.scan_count}")
            elapsed = time.time() - self.start_time
            if elapsed > 0:
                print(f"Elapsed time: {elapsed:.1f}s")
                print(f"Average scan rate: {self.scan_count/elapsed:.1f} Hz")
            else:
                print("No data collected")


def main():
    # Initialize lidar
    lidar = MS200Lidar(port='/dev/ttyUSB0', baudrate=230400)

    try:
        # Connect to lidar
        if not lidar.connect():
            print("Failed to connect to lidar")
            return

        # Wait for initialization
        print("Initializing...")
        time.sleep(2)

        # Test if we can read data
        print("Testing connection...")
        test_count = 0
        max_tests = 10
        while test_count < max_tests:
            scan = lidar.read_scan()
            if scan:
                print(f"✓ Connection verified! Received scan with {scan['num_points']} points")
                break
            test_count += 1
            time.sleep(0.1)

        if test_count >= max_tests:
            print("⚠ Warning: No data received from lidar after 10 attempts")
            print("  Lidar may not be transmitting. Check:")
            print("  - Power supply to lidar")
            print("  - Correct serial port (/dev/ttyUSB0)")
            print("  - Baud rate (230400)")
            response = input("\nContinue anyway? (y/n): ")
            if response.lower() != 'y':
                return

        # Create and run visualizer
        visualizer = LidarVisualizer(lidar, max_range=2500, save_data=True)
        visualizer.run()

    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()

    finally:
        lidar.disconnect()


if __name__ == "__main__":
    main()
