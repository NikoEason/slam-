#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import time
import serial 
import threading
import multiprocessing
import struct
import math
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
# from ultralytics import YOLO
# import cv2
import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

class Data_linear:
    def __init__(self, linear_x, linear_y, linear_z):
        self.linear_x = linear_x
        self.linear_y = linear_y
        self.linear_z = linear_z
        self.wait_to_send = False
class Data_position:
    def __init__(self, position_x, position_y, position_z):
        self.position_x = position_x
        self.position_y = position_y
        self.position_z = position_z
        self.wait_to_send = False
class Data_quaternion:
    def __init__(self, qx, qy, qz, qw):
        self.qx = qx
        self.qy = qy
        self.qz = qz
        self.qw = qw
        self.wait_to_send = False
class Data_cv:
    def __init__(self, bias_x, bias_y,state):
        self.bias_x = bias_x
        self.bias_y = bias_y
        self.state = state
class Data_cmd:
    def __init__(self, cmd_linear_x, cmd_linear_y, cmd_height, cmd_angular_z):
        self.cmd_linear_x = cmd_linear_x
        self.cmd_linear_y = cmd_linear_y
        self.cmd_height = cmd_height
        self.cmd_angular_z = cmd_angular_z
        self.wait_to_send = False

class Odom:
    def __init__(self,position_x,position_y,position_z,linear_x,linear_y,linear_z,qx,qy,qz,qw):
        self.position_x = position_x
        self.position_y = position_y
        self.position_z = position_z
        self.linear_x = linear_x
        self.linear_y = linear_y
        self.linear_z = linear_z
        self.qx = qx
        self.qy = qy
        self.qz = qz
        self.qw = qw
        self.wait_to_send = False
class Data_angular:
    def __init__(self, angular_x, angular_y, angular_z):
        self.angular_x = angular_x
        self.angular_y = angular_y
        self.angular_z = angular_z
        self.wait_to_send = False
# serial_lock = threading.Lock()
ser=None
yaw=0.0
data_cmd = Data_cmd(0.0, 0.0, 0.0, 0.0)
data_linear = Data_linear(0.0, 0.0, 0.0)
data_position = Data_position(0.0, 0.0, 0.0)
data_quaternion = Data_quaternion(0.0, 0.0, 0.0, 1.0)
data_cv = Data_cv(0, 0, 0)
data_odom = Odom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
data_angular = Data_angular(0.0, 0.0, 0.0)
send_0x01 = None
send_0x02 = None
send_0x03 = None
send_0x04 = None
send_0x05 = None
send_0x06 = None
send_0x07 = None

def init_serial():
    global ser
    port = "/dev/ttyACM0"
    baudrate = 500000
    timeout = None
    try:
        ser = serial.Serial(port, baudrate, timeout=timeout)
        # ser.open()
        # ser.set_buffer_size(rx_size=4096*2, tx_size=4096*2)
        print(f"Serial port {port} initialized.")
    except serial.SerialException as e:
        print(f"Failed to initialize serial port {port}: {e}")
class Data:
    def __init__(self,addr,id,len):
        self.addr=addr
        self.id=id
        self.len=len            
            
class Send:
    def __init__(self,ser,data):
        self.ser=ser
        self.data=data
    @staticmethod
    def calc_checksum(data):
        c1 = c2 = 0
        for b in data:
            c1 += b
            c2 += c1
        return c1 & 0xFF, c2 & 0xFF
    def pack_data(self):

        global data_linear
        global data_position
        global yaw
        global data_quaternion
        global data_cmd
        global data_cv
        global data_odom

        payload = None
        check_sum1 = 0
        check_sum2 = 0
        header = [0xAA, self.data.addr, self.data.id, self.data.len]
    
        if self.data.id == 0x01:
            data=[int(data_position.position_x*100),int(data_position.position_y*100),int(data_position.position_z*100)]
            fmt = '<4B 3h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id == 0x02:
            data=[int(data_linear.linear_x*100),int(data_linear.linear_y*100),int(data_linear.linear_z*100)]
            fmt = '<4B 3h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id == 0x03:
            data=[int(data_cv.bias_x),int(data_cv.bias_y),int(data_cv.state)]
            fmt = '<4B 2h B'
            if not all(-32768 <= x <= 32767 for x in data):
                data = [0.0,0.0,0]
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id==0x04:
            data=[int(yaw*100)]
            fmt = '<4B h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id==0x05:
            data=[int(data_cmd.cmd_linear_x*100),int(data_cmd.cmd_linear_y*100),int(data_cmd.cmd_height*100),int(data_cmd.cmd_angular_z)]
            fmt = '<4B 4h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id==0x06:
            data=[int(data_quaternion.qx*10000),int(data_quaternion.qy*10000),int(data_quaternion.qz*10000),int(data_quaternion.qw*10000)]
            fmt = '<4B 4h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        if self.data.id==0x07:
            data=[int(data_odom.position_x*100),int(data_odom.position_y*100),int(data_odom.position_z*100),int(data_odom.linear_x*100),int(data_odom.linear_y*100),int(data_odom.linear_z*100),int(data_odom.qx*10000),int(data_odom.qy*10000),int(data_odom.qz*10000),int(data_odom.qw*10000)]
            fmt = '<4B 10h'
            if not all(-32768 <= x <= 32767 for x in data):
                return None, None
            payload = struct.pack(fmt, *header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
        return payload, struct.pack('<2B', checksum1, checksum2)

    def send(self):
        payload, checksum = self.pack_data()
        if (payload != None) and (checksum != None):
            # with serial_lock:
            flag = self.ser.write(payload + checksum)
            return flag
    
def odom_callback(msg):
    
    global data_linear
    global data_position
    # global yaw
    global data_quaternion
    # global data_odom
    global data_angular
    global send_0x02

    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    twist = msg.twist.twist

    # data_odom.position_x = position.x
    # data_odom.position_y = position.y
    # data_odom.position_z = position.z
    # data_odom.linear_x = twist.linear.x
    # data_odom.linear_y = twist.linear.y
    # data_odom.linear_z = twist.linear.z
    # data_odom.qx = orientation.x
    # data_odom.qy = orientation.y
    # data_odom.qz = orientation.z
    # data_odom.qw = orientation.w
    # data_odom.wait_to_send = True

    data_quaternion.qx = orientation.x
    data_quaternion.qy = orientation.y
    data_quaternion.qz = orientation.z
    data_quaternion.qw = orientation.w
    data_quaternion.wait_to_send = True

    data_linear.linear_x = twist.linear.x
    data_linear.linear_y = twist.linear.y
    data_linear.linear_z = twist.linear.z
    # data_linear.wait_to_send = True

    data_angular.angular_x = twist.angular.x
    data_angular.angular_y = twist.angular.y
    data_angular.angular_z = twist.angular.z
    # data_angular.wait_to_send = True

    norm = math.sqrt(data_quaternion.qx**2 + data_quaternion.qy**2 + data_quaternion.qz**2 + data_quaternion.qw**2)

    data_quaternion.qx = data_quaternion.qx / norm
    data_quaternion.qy = data_quaternion.qy / norm
    data_quaternion.qz = data_quaternion.qz / norm
    data_quaternion.qw = data_quaternion.qw / norm

    x = data_quaternion.qx * -1
    y = data_quaternion.qy * -1
    z = data_quaternion.qz * -1
    w = data_quaternion.qw

    R = np.array([
      [1 - 2*y**2 - 2*z**2, 2*x*y - 2*w*z, 2*x*z + 2*w*y],
      [2*x*y + 2*w*z, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*w*x],
      [2*x*z - 2*w*y, 2*y*z + 2*w*x, 1 - 2*x**2 - 2*y**2]
      ])
    v = np.array([data_linear.linear_x,data_linear.linear_y,data_linear.linear_z])
    w = np.array([data_angular.angular_x,data_angular.angular_y,data_angular.angular_z])
    r = np.array([0.0, 0.0, 0.135])
    v = R @ v
    w = R @ w
    v = v - np.cross(w, r)

    data_linear.linear_x = v[0]
    data_linear.linear_y = v[1]
    data_linear.linear_z = v[2]
    send_0x02.send()
    
    data_position.position_x = position.x
    data_position.position_y = position.y
    data_position.position_z = position.z
    data_position.wait_to_send = True



def start_cv():

    global data_cv
    global send_0x03

    model = YOLO('/home/jetson/best.engine',task='segment')
    
    cap = cv2.VideoCapture(0)
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break
        
        results = model.predict(frame)
        for result in results:
            boxes = result.boxes.xyxy.cpu().numpy()
            if len(boxes) > 0:  
                for i, box in enumerate(boxes):
                    x1, y1, x2, y2 = map(int, box[:4])
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 166), 2)
                    center_x = (x1 + x2) / 2
                    center_y = (y1 + y2) / 2
                    data_cv.bias_x = center_x - 640
                    data_cv.bias_y = center_y - 360
                    data_cv.state = 1
                    while True:
                        if send_0x03.send():
                            break
            else:
                data_cv.bias_x = 0
                data_cv.bias_y = 0
                data_cv.state = 0
                while True:
                    if send_0x03.send():
                        break
        # for result in results:
        #     boxes = result.boxes
        #     if boxes is not None and boxes != []:
                
                # conf_list = np.array([box.conf[0].cpu().numpy() for box in boxes])
                # if conf_list != []:
                #     idx = np.argmax(conf_list)
                #     data_cv.state = 1
                #     box = boxes[idx]
                #     x1, y1, x2, y2 = map(int,box.xyxy[0])
                #     center_x = (x1 + x2) / 2
                #     center_y = (y1 + y2) / 2
                #     data_cv.bias_x = center_x - 640
                #     data_cv.bias_y = center_y - 360
                #     conf = box.conf[0]
                #     cls = box.cls[0]
                #     cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 166), 2)
                #     cv2.putText(frame, f'{model.names[int(cls)]}: {conf:.2f}', (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 166), 2)
            #     for box in boxes:
            #         x1, y1, x2, y2 = map(int,box.xyxy[0])
            #         center_x = (x1 + x2) / 2
            #         center_y = (y1 + y2) / 2
            #         data_cv.bias_x = center_x - 640
            #         data_cv.bias_y = center_y - 360
            #         conf = box.conf[0]
            #         cls = box.cls[0]
            #         if conf < 0.7:
            #             continue
            #         label = f'{model.names[int(cls)]}: {conf:.2f}'
            #         cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 166), 2)
            #         cv2.putText(frame, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 166), 2)
            #     else:
            #         data_cv.state = 0
            #         data_cv.bias_x = 0
            #         data_cv.bias_y = 0
            # if result.masks != None and result.masks != []:
            #     masks = result.masks.xy
            #     for mask in masks:
            #         segmentation_mask = np.zeros_like(frame, dtype=np.uint8)
            #         mask = np.array(mask,dtype=np.int32)
            #         cv2.fillPoly(segmentation_mask, [mask], (255, 255, 0))
            #     frame = cv2.addWeighted(frame, 1, segmentation_mask, 0.7, 0)
            
        cv2.imshow('frame', frame)
        if cv2.waitKey(1) == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()  


class Connect(Node):
    def __init__(self):
        super().__init__('connect')
        qos_profile = QoSProfile(
            depth=10000,
            reliability=QoSReliabilityPolicy.BEST_EFFORT  # 关键修改
        )
        self.subscription_odom = self.create_subscription(
            Odometry,
            'odom',
            odom_callback,
            10000
        )
        self.subscription_odom
        # self.subscription_cmd = self.create_subscription(
        #     Twist,
        #     '/cmd_vel_nav', 
        #     self.cmd_vel_callback,
        #     10000
        # )
        # self.subscription_cmd
        global send_0x04
        global send_0x01
        global send_0x03
        global send_0x02
        global send_0x05
        global send_0x06
        global send_0x07
        init_serial()
        send_0x01=Send(ser,Data(0xFF,0x01,6))
        send_0x02=Send(ser,Data(0xFF,0x02,6))
        send_0x03=Send(ser, Data(0xFF, 0x03, 5))
        send_0x04=Send(ser,Data(0xFF,0x04,2))
        send_0x05=Send(ser,Data(0xFF,0x05,8))
        send_0x06=Send(ser,Data(0xFF,0x06,8))
        send_0x07=Send(ser,Data(0xFF,0x07,20))

    # def cmd_vel_callback(self,msg):

    #     global data_cmd

    #     data_cmd.linear_x = self.msg.linear.x
    #     data_cmd.cmd_linear_y = self.msg.linear.y
    #     data_cmd.cmd_angular_z = self.msg.angular.z* 57.29577951

def compute():

    global data_linear
    global data_position
    global data_quaternion
    global data_angular

    # global data_odom

    # data_linear.linear_x = data_odom.linear_x
    # data_linear.linear_y = data_odom.linear_y
    # data_linear.linear_z = data_odom.linear_z
    # data_quaternion.qx = data_odom.qx
    # data_quaternion.qy = data_odom.qy
    # data_quaternion.qz = data_odom.qz
    # data_quaternion.qw = data_odom.qw

    norm = math.sqrt(data_quaternion.qx**2 + data_quaternion.qy**2 + data_quaternion.qz**2 + data_quaternion.qw**2)

    data_quaternion.qx = data_quaternion.qx / norm
    data_quaternion.qy = data_quaternion.qy / norm
    data_quaternion.qz = data_quaternion.qz / norm
    data_quaternion.qw = data_quaternion.qw / norm

    x = data_quaternion.qx * -1
    y = data_quaternion.qy * -1
    z = data_quaternion.qz * -1
    w = data_quaternion.qw

    R = np.array([
      [1 - 2*y**2 - 2*z**2, 2*x*y - 2*w*z, 2*x*z + 2*w*y],
      [2*x*y + 2*w*z, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*w*x],
      [2*x*z - 2*w*y, 2*y*z + 2*w*x, 1 - 2*x**2 - 2*y**2]
      ])
    v = np.array([data_linear.linear_x,data_linear.linear_y,data_linear.linear_z])
    w = np.array([data_angular.angular_x,data_angular.angular_y,data_angular.angular_z])
    r = np.array([0.0, 0.0, 0.15])
    v = R @ v
    w = R @ w
    v = v - np.cross(w, r)

    data_linear.linear_x = v[0]
    data_linear.linear_y = v[1]
    data_linear.linear_z = v[2]

    # if data_linear.linear_x >= 200 and data_linear.linear_x <= -200:
    #     data_linear.linear_x = 0
    # if data_linear.linear_y >= 200 and data_linear.linear_y <= -200:
    #     data_linear.linear_y = 0
    # if data_linear.linear_z >= 200 and data_linear.linear_z <= -200:
    #     data_linear.linear_z = 0

    # data_odom.linear_x = data_linear.linear_x
    # data_odom.linear_y = data_linear.linear_y
    # data_odom.linear_z = data_linear.linear_z
    

def main(args=None):
    rclpy.init(args=args)
    node = Connect()
    executor = MultiThreadedExecutor()  # 创建多线程执行器
    executor.add_node(node)             # 将节点添加到执行器

    try:
        # 在独立线程中运行执行器
        executor_thread = threading.Thread(target=executor.spin, daemon=True)
        executor_thread.start()
        
        # cv_process = threading.Thread(target=start_cv, daemon=True)
        # cv_process.start()

        while rclpy.ok():
            # compute()
            # if data_linear.wait_to_send:
            #     send_0x02.send()
            #     data_linear.wait_to_send = False
            if data_position.wait_to_send:
                send_0x01.send()
                data_position.wait_to_send = False
            if data_quaternion.wait_to_send:
                send_0x06.send()
                data_quaternion.wait_to_send = False
            # if data_odom.wait_to_send:
            #     send_0x07.send()
            #     data_odom.wait_to_send = False
            pass
    except KeyboardInterrupt:
        node.get_logger().info("节点被手动关闭")
    finally:
        executor.shutdown()            # 停止执行器
        node.destroy_node()
        rclpy.shutdown()
