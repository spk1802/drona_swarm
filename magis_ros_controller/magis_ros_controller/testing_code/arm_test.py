#!/usr/bin/env python3
import time
import rclpy
from std_msgs.msg import Int16MultiArray

rclpy.init()
node = rclpy.create_node('arm_test')
pub = node.create_publisher(Int16MultiArray, '/pluto_1/rc_command', 10)

def send(aux4, secs, throttle=1000):
    end = time.time() + secs
    while time.time() < end:
        pub.publish(Int16MultiArray(data=[1500, 1500, 1500, throttle, aux4]))
        time.sleep(0.04)

send(1000, 1.0)
send(1500, 2.0)
send(1000, 1.0)
node.destroy_node()
rclpy.shutdown()
