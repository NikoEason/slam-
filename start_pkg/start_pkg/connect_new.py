import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import time 
import threading
import struct
import math
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from ultralytics import YOLO
import cv2
import numpy as np
import asyncio
import serial_asyncio

linear_x=0.0
linear_y=0.0
linear_z=0.0
qx = 0.0
qy = 0.0
qz = 0.0
qw = 1.0
data_0x02 = None
send_0x02 = None
reader = None
writer = None

class Data:
    def __init__(self,addr,id,len):
        self.addr=addr
        self.id=id
        self.len=len

class Send:
    def __init__(self,writer,data):
        self.writer=writer
        self.data=data
    @staticmethod
    def calc_checksum(data):
        c1 = c2 = 0
        for b in data:
            c1 += b
            c2 += c1
        return c1 & 0xFF, c2 & 0xFF    
    def pack_data(self):

        global linear_x
        global linear_y
        global linear_z

        payload = None
        check_sum1 = 0
        check_sum2 = 0
        header = [0xAA, self.data.addr, self.data.id, self.data.len]

        if self.data.id == 0x02:
            data=[int(linear_x*100),int(linear_y*100),int(linear_z*100)]
            fmt = '<4B 3h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        return payload, struct.pack('<2B', checksum1, checksum2)
    async def send(self):
        payload, checksum = self.pack_data()
        if payload and checksum:
            self.writer.write(payload + checksum)
            await self.writer.drain()
def odom_callback(msg):

    global linear_x
    global linear_y
    global linear_z
    global qx
    global qy
    global qz
    global qw
    global reader
    global writer


    if msg is None:
        return

    orientation = msg.pose.pose.orientation
    twist = msg.twist.twist

    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w

    norm = math.sqrt(x**2 + y**2 + z**2 + w**2)

    x = x / norm
    y = y / norm
    z = z / norm
    w = w / norm

    qx = x
    qy = y
    qz = z
    qw = w


    linear_x = twist.linear.x
    linear_y = twist.linear.y
    linear_z = twist.linear.z
    
    x *= -1
    y *= -1
    z *= -1

    R=[
      [1 - 2*y**2 - 2*z**2, 2*x*y - 2*w*z, 2*x*z + 2*w*y],
      [2*x*y + 2*w*z, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*w*x],
      [2*x*z - 2*w*y, 2*y*z + 2*w*x, 1 - 2*x**2 - 2*y**2]
      ]
    v=[linear_x,linear_y,linear_z]
    
    linear_x = R[0][0]*v[0] + R[0][1]*v[1] + R[0][2]*v[2]
    linear_y = R[1][0]*v[0] + R[1][1]*v[1] + R[1][2]*v[2]
    linear_z = R[2][0]*v[0] + R[2][1]*v[1] + R[2][2]*v[2]
    
    if linear_x >= 200 and linear_x <= -200:
        linear_x = 0
    if linear_y >= 200 and linear_y <= -200:
        linear_y = 0
    if linear_z >= 200 and linear_z <= -200:
        linear_z = 0
    
    send_0x02.send()

async def init():

    global reader
    global writer

    port = "/dev/ttyACM0"
    baudrate = 500000

    reader, writer = await serial_asyncio.open_serial_connection(url=port, baudrate=baudrate)

class Connect(Node):
    def __init__(self):
        super().__init__('connect')
        self.subscription_odom = self.create_subscription(
            Odometry,
            '/odom',
            odom_callback,
            10000
        )
        global data_0x02
        global send_0x02
        init()
        data_0x02=Data(0xFF,0x02,6)
        send_0x02=Send(writer,data_0x02)



def main(args=None):
    rclpy.init(args=args)
    node = Connect()
    executor = MultiThreadedExecutor()  # 创建多线程执行器
    executor.add_node(node)             # 将节点添加到执行器

    try:
        # 在独立线程中运行执行器
        executor_thread = threading.Thread(target=executor.spin, daemon=True)
        executor_thread.start()
        
        while True:
            pass
    except KeyboardInterrupt:
        node.get_logger().info("节点被手动关闭")
    finally:
        executor.shutdown()            # 停止执行器
        node.destroy_node()
        rclpy.shutdown()