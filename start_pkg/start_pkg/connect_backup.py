#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import time
import serial 
import threading
import struct
import math
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from ultralytics import YOLO
import cv2
import numpy as np

serial_lock = threading.Lock()
ser=None
position_x=0.0
position_y=0.0
position_z=0.0
yaw=0.0
linear_x=0.0
linear_y=0.0
linear_z=0.0
cmd_linear_x = 0.0
cmd_linear_y = 0.0
cmd_height = 1.2
cmd_angular_z = 0.0
qx = 0.0
qy = 0.0
qz = 0.0
qw = 1.0
bias_x = 0.0
bias_y = 0.0
state = 0
data_0x04 = None
send_0x04 = None
data_0x01 = None
send_0x01 = None
data_0x02 = None
send_0x02 = None
data_0x05 = None
send_0x05 = None
data_0x06 = None
send_0x06 = None
data_0x03 = None
send_0x03 = None


def init_serial():
    global ser
    port = "/dev/ttyACM0"
    baudrate = 500000
    timeout = 0.0
    write_timeout = 0.1
    try:
        ser = serial.Serial(port, baudrate, timeout=timeout)
        print(f"Serial port {port} initialized.")
    except serial.SerialException as e:
        print(f"Failed to initialize serial port {port}: {e}")

class Data:
    def __init__(self,addr,id,len):
        self.addr=addr
        self.id=id
        self.len=len

class Read:
    def __init__(self,ser):
        self.cmd_finished_flag=False
        self.ser=ser
        self.feed_back=[0]*9
        self.feed_back[0]=0xAA
        self.feed_back[1]=0xFF
        self.feed_back[2]=0x00
        self.feed_back[3]=3
        self.send_buffer=[0]*17
        self.send_buffer[0]=0xAA
        self.send_buffer[1]=0xFF
        self.send_buffer[2]=0xE0
        self.send_buffer[3]=11
        self.send_buffer[4]=0x01
    def send_feed_back(self,check_sum1,check_sum2):
        self.feed_back[4]=0x10 
        self.feed_back[5]=check_sum1&0xFF
        self.feed_back[6]=check_sum2&0xFF
        sc=0
        ac=0
        for i in range(7):
            sc+=self.feed_back[i]
            ac+=sc
        self.feed_back[7]=sc&0xFF
        self.feed_back[8]=ac&0xFF
        fmt="<9B"
        binary_data = struct.pack(fmt, *self.feed_back[0:9])
        with serial_lock:
            self.ser.write(binary_data)
    def read_cmd(self):
        with serial_lock:
            self.read_buffer=ser.read(17)
        check_sum1=0
        check_sum2=0
        if len(self.read_buffer)!=17:
            return
        if self.read_buffer[0]==0xAA and self.read_buffer[1]==0xFF and self.read_buffer[2]==0xE0:
            for i in range(15):
                check_sum1+=self.read_buffer[i]
                check_sum2+=check_sum1
            if self.read_buffer[15]==check_sum1&0xFF and self.read_buffer[16]==check_sum2&0xFF:
                self.judge_flag=True
                if self.read_buffer[4]==0x10:
                    if self.read_buffer[5]==0x00 and self.read_buffer[6]==0x01:
                        print("飞机解锁")
                        self.send_feed_back(check_sum1, check_sum2)
                    if self.read_buffer[5]==0x00 and self.read_buffer[6]==0x02:
                        print("飞机上锁")
                        self.send_feed_back(check_sum1, check_sum2)
                    if self.read_buffer[5]==0x01 and self.read_buffer[6]==0x01:
                        print("返航回家")
                        self.send_feed_back(check_sum1, check_sum2)
                    if self.read_buffer[5]==0x03:
                        print(f"第{self.read_buffer[6]}号点位")
                        x=struct.unpack('<h',self.read_buffer[7:9])
                        y=struct.unpack('<h',self.read_buffer[9:11])
                        print(f"({x} cm,{y} cm)")
                        self.send_feed_back(check_sum1, check_sum2)
            else:
                return
        else:
            return
    def send_cmd(self,cmd0,cmd1):
        self.send_buffer[5]=cmd0
        self.send_buffer[6]=cmd1
        sc=0
        ac=0
        for i in range(15):
            sc+=self.send_buffer[i]
            ac+=sc
        self.send_buffer[15]=sc&0xFF
        self.send_buffer[16]=ac&0xFF
        fmt='<17B'
        binary_data = struct.pack(fmt, *self.send_buffer[0:17])
        for _ in range(10):
            with serial_lock:
                self.ser.write(binary_data)
            with serial_lock:
                check_buffer=self.ser.read(9)
            if len(check_buffer)!=9:
                continue
            if check_buffer[4]==0x01 and check_buffer[5]==sc&0xFF and check_buffer[6]==ac&0xFF:
                break
            
            
class Send:
    def __init__(self,ser,data):
        self.ser=ser
        self.data=data
        self.send_buffer=[0]*25
    def send(self):
        self.send_buffer[0]=0xAA
        self.send_buffer[1]=self.data.addr
        self.send_buffer[2]=self.data.id
        self.send_buffer[3]=self.data.len
        check_sum1=0
        check_sum2=0
        if self.data.id==0x01:
            data=[int(position_x*100),int(position_y*100),int(position_z*100)]
            for i in range(3):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B 3h'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],*self.send_buffer[4:7])
            else:
                return
            for i in range(10):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
        if self.data.id==0x02:
            data=[int(linear_x*100),int(linear_y*100),int(linear_z*100)]
            for i in range(3):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B 3h'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],*self.send_buffer[4:7])
            else:
                return
            for i in range(10):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
        if self.data.id==0x03:
            data=[int(1),int(1),int(1)]
            for i in range(3):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B 2h B'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],*self.send_buffer[4:6],self.send_buffer[6])
            else:
                return
            for i in range(9):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
        if self.data.id==0x04:
            data=[int(yaw*100)]
            for i in range(1):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B h'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],self.send_buffer[4])
            else:
                return
            for i in range(6):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
        if self.data.id==0x05:
            data=[int(cmd_linear_x*100),int(cmd_linear_y*100),int(cmd_height*100),int(cmd_angular_z)]
            for i in range(4):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B 4h'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],*self.send_buffer[4:8])
            else:
                return
            for i in range(12):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
        if self.data.id==0x06:
            data=[int(qx*10000),int(qy*10000),int(qz*10000),int(qw*10000)]
            for i in range(4):
                self.send_buffer[i+4]=data[i]
            fmt = '<4B 4h'
            if all(-32768 <= num <= 32767 for num in data):
                binary_data = struct.pack(fmt, *self.send_buffer[0:4],*self.send_buffer[4:8])
            else:
                return
            for i in range(12):
                check_sum1+=binary_data[i]
                check_sum2+=check_sum1
            binary_data+=struct.pack('<2B',check_sum1&0xFF,check_sum2&0xFF)
            with serial_lock:
                self.ser.write(binary_data)
def odom_callback(msg):
    global position_x
    global position_y
    global position_z
    global yaw
    global linear_x
    global linear_y
    global linear_z
    global qx
    global qy
    global qz
    global qw

    if msg is None:
        return

    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    twist = msg.twist.twist

    position_x = position.x
    position_y = position.y
    position_z = position.z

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

    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y**2 + z**2))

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
    
    if ser is None or not ser.is_open:
        print("Serial port is not open.")
        init_serial()
        return
    send_0x01.send()
    send_0x02.send()
    send_0x04.send()
    send_0x06.send() 
def odom_imu_callback(msg):
    global position_x
    global position_y
    global position_z
    global yaw
    global qx
    global qy
    global qz
    global qw

    if msg is None:
        return

    # position = msg.pose.pose.position
    # orientation = msg.pose.pose.orientation

    # position_x = position.x
    # position_y = position.y
    # position_z = position.z

    # x = orientation.x
    # y = orientation.y
    # z = orientation.z
    # w = orientation.w

    # norm = math.sqrt(x**2 + y**2 + z**2 + w**2)

    # x = x / norm
    # y = y / norm
    # z = z / norm
    # w = w / norm

    # qx = x
    # qy = y
    # qz = z
    # qw = w

    # yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y**2 + z**2))

    # x *= -1
    # y *= -1
    # z *= -1
    # R=[
    #   [1 - 2*y**2 - 2*z**2, 2*x*y - 2*w*z, 2*x*z + 2*w*y],
    #   [2*x*y + 2*w*z, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*w*x],
    #   [2*x*z - 2*w*y, 2*y*z + 2*w*x, 1 - 2*x**2 - 2*y**2]
    #   ]
    # v=[linear_x,linear_y,linear_z]
    
    # linear_x = R[0][0]*v[0] + R[0][1]*v[1] + R[0][2]*v[2]
    # linear_y = R[1][0]*v[0] + R[1][1]*v[1] + R[1][2]*v[2]
    # linear_z = R[2][0]*v[0] + R[2][1]*v[1] + R[2][2]*v[2]
    
    # if linear_x >= 200 and linear_x <= -200:
    #     linear_x = 0
    # if linear_y >= 200 and linear_y <= -200:
    #     linear_y = 0
    # if linear_z >= 200 and linear_z <= -200:
    #     linear_z = 0
    
    # if ser is None or not ser.is_open:
    #     print("Serial port is not open.")
    #     init_serial()
    #     return
    # send_0x01.send()

def start_cv():
    global bias_x
    global bias_y
    global state

    model = YOLO('/home/jetson/best.engine',task='segment')
    cap = cv2.VideoCapture(0)

    if not cap.isOpened():
        print('Camera not opened')

    data_0x03 = Data(0xFF, 0x03, 5)
    send_0x03 = Send(ser, data_0x03)

    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break
        
        results = model(frame)

        for result in results:
            boxes = result.boxes
            if boxes is not None:
                state = 1
                for box in boxes:
                    x1, y1, x2, y2 = map(int,box.xyxy[0])
                    center_x = (x1 + x2) / 2
                    center_y = (y1 + y2) / 2
                    bias_x = center_x - 640
                    bias_y = center_y - 360
                    conf = box.conf[0]
                    cls = box.cls[0]
                    if conf < 0.7:
                        continue
                    label = f'{model.names[int(cls)]}: {conf:.2f}'
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 166), 2)
                    cv2.putText(frame, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 166), 2)
                    # send_0x03.send()
            else:
                state = 1
            if result.masks != None:
                masks = result.masks.xy
                for mask in masks:
                    segmentation_mask = np.zeros_like(frame, dtype=np.uint8)
                    mask = np.array(mask,dtype=np.int32)
                    cv2.fillPoly(segmentation_mask, [mask], (255, 255, 0))
                frame = cv2.addWeighted(frame, 1, segmentation_mask, 0.7, 0)
        cv2.imshow('frame', frame)
        if cv2.waitKey(1) == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()  


class Connect(Node):
    def __init__(self):
        super().__init__('connect')
        self.subscription_odom = self.create_subscription(
            Odometry,
            '/odom',
            odom_callback,
            10000
        )
        self.subscription_cmd = self.create_subscription(
            Twist,
            '/cmd_vel_nav', 
            self.cmd_vel_callback,
            10000
        )
        self.subscription_cmd
        global data_0x04
        global send_0x04
        global data_0x01
        global send_0x01
        global data_0x02
        global send_0x02
        global data_0x05
        global send_0x05
        global data_0x06
        global send_0x06
        init_serial()
        data_0x04=Data(0xFF,0x04,2)
        send_0x04=Send(ser,data_0x04)
        data_0x01=Data(0xFF,0x01,6)
        send_0x01=Send(ser,data_0x01)
        data_0x02=Data(0xFF,0x02,6)
        send_0x02=Send(ser,data_0x02)
        data_0x05=Data(0xFF,0x05,8)
        send_0x05=Send(ser,data_0x05)
        data_0x06=Data(0xFF,0x06,8)
        send_0x06=Send(ser,data_0x06)
    def cmd_vel_callback(self,msg):
        global cmd_linear_x
        global cmd_linear_y
        global cmd_angular_z

        cmd_linear_x = self.msg.linear.x
        cmd_linear_y = self.msg.linear.y
        cmd_angular_z = self.msg.angular.z
        cmd_angular_z = cmd_angular_z * 57.29577951
        self.get_logger().info(f"{cmd_angular_z}")
    
        if cmd_angular_z <= -200:
            cmd_angular_z = -19
        if cmd_angular_z >= 200:
            cmd_angular_z = 19
        if ser is None or not ser.is_open:
            print("Serial port is not open.")
            init_serial()
            return
        send_0x05.send()    

def main(args=None):
    rclpy.init(args=args)
    node = Connect()
    executor = MultiThreadedExecutor()  # 创建多线程执行器
    executor.add_node(node)             # 将节点添加到执行器

    try:
        # 在独立线程中运行执行器
        executor_thread = threading.Thread(target=executor.spin, daemon=True)
        executor_thread.start()
        
        cv_thread = threading.Thread(target=start_cv, daemon=True)
        cv_thread.start()

        while True:
            pass
            # node.get_logger().info(f"{position_x} {position_y} {position_z}")
    except KeyboardInterrupt:
        node.get_logger().info("节点被手动关闭")
    finally:
        executor.shutdown()            # 停止执行器
        node.destroy_node()
        rclpy.shutdown()