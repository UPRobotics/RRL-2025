#!/usr/bin/env python3
import serial
import rospy
from std_msgs.msg import Float32MultiArray
import struct

SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 115200
HEADER = b'\x5a\x5a\x02\x06'
DATA_SIZE = 768 * 2

def initialize_serial(port, baud_rate):
    try:
        ser = serial.Serial(port, baud_rate, timeout=1.0)
        rospy.loginfo(f"Connected to {port} at {baud_rate} baud")
        return ser
    except serial.SerialException as e:
        rospy.logerr(f"Serial connection failed: {e}")
        return None

def read_thermal_data(ser):
    try:
        ser.flushInput()
        while True:
            if ser.read(1) == HEADER[0:1]:
                if ser.read(3) == HEADER[1:4]:
                    break
        data = ser.read(DATA_SIZE)
        if len(data) != DATA_SIZE:
            rospy.logwarn(f"Incomplete data: received {len(data)} bytes, expected {DATA_SIZE}")
            return None
        rospy.loginfo(f"Received {len(data)} data bytes: {data[:20].hex()}...")
        values = struct.unpack('<768h', data)
        values = [v / 100.0 for v in values]
        if len(values) != 768:
            rospy.logwarn(f"Invalid data length: {len(values)}")
            return None
        rospy.loginfo(f"Sample temperatures (°C): {values[:5]}")
        return values
    except struct.error as e:
        rospy.logerr(f"Error unpacking binary data: {e}")
        return None
    except Exception as e:
        rospy.logerr(f"Error reading serial data: {e}")
        return None

class ThermalSensorNode:
    def __init__(self):
        rospy.init_node('thermal_sensor_node', anonymous=True)
        # Get parameter or use default
        port = rospy.get_param('~serial_port', SERIAL_PORT)
        self.publisher = rospy.Publisher('/thermal_data', Float32MultiArray, queue_size=10)
        self.ser = initialize_serial(port, BAUD_RATE)
        self.timer = rospy.Timer(rospy.Duration(0.25), self.timer_callback)  # 4 Hz

    def timer_callback(self, event):
        if self.ser is None:
            return
        data = read_thermal_data(self.ser)
        if data is not None:
            msg = Float32MultiArray()
            msg.data = data
            self.publisher.publish(msg)

    def shutdown(self):
        if self.ser:
            self.ser.close()

def main():
    node = ThermalSensorNode()
    try:
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down thermal sensor node")
    node.shutdown()
    rospy.signal_shutdown("Node shutdown")

if __name__ == '__main__':
    main()