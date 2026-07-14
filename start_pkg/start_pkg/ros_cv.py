#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from ultralytics import YOLO
import cv2
import numpy as np
import serial 
import struct
import threading
from nav_msgs.msg import Odometry
import math
from collections import defaultdict


mtx = np.array([[2026.19, 0, 550.75], 
                [0, 2045.43, 377.10],
                [0, 0, 1]])

dist = np.array([-0.8503, -1.2469, -0.0074, 0.0414, 11.8123])

mtx_inv = np.linalg.inv(mtx)

class Data_position:
    def __init__(self, position_x, position_y, position_z):
        self.position_x = position_x
        self.position_y = position_y
        self.position_z = position_z

class Data_cv:
    def __init__(self, bias_x, bias_y,state,_type,id):
        self.bias_x = bias_x
        self.bias_y = bias_y
        self.state = state
        self.type = _type
        self.id = id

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
            data=[int(data_cv.bias_x),int(data_cv.bias_y),int(data_cv.state),int(data_cv.type),int(data_cv.id)]
            fmt = '<4B 2h 2Bh'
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
        return payload, struct.pack('<2B', checksum1, checksum2)
    def send(self):
        payload, checksum = self.pack_data()
        if (payload != None) and (checksum != None):
            flag = self.ser.write(payload + checksum)
            return flag

# center_x = 4.404819
# center_y = 0.83601
port = "/dev/ttyACM0"
baudrate = 500000
timeout = None
ser = serial.Serial(port, baudrate, timeout=timeout)
data_cv = Data_cv(0, 0, 0, 0 ,0)
send_0x03=Send(ser, Data(0xFF, 0x03, 8))
model = YOLO('/home/jetson/animal.engine',task='detect')
data_position = Data_position(0.0, 0.0, 0.0)

# track_history = defaultdict(lambda: [])

def cv():
    cap = cv2.VideoCapture(0)
    cv2.namedWindow('frame',cv2.WINDOW_NORMAL)
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break
            
        frame = cv2.undistort(frame, mtx, dist)
        # frame = frame[20:610,400:1000]
        # result = model.track(frame, persist=True, verbose=False)[0]
        
        # if result.boxes and result.boxes.is_track:
            
        #     boxes = result.boxes.xywh.cpu().numpy()
        #     track_ids = result.boxes.id.int().cpu().tolist()

        #     conf = result.boxes.conf[0]
        #     cls = result.boxes.cls[0]


        #     # Visualize the result on the frame
        #     frame = result.plot()

        #     # Plot the tracks
        #     for box, track_id in zip(boxes, track_ids):
                
        #         x, y, w, h = box
        #         # track = track_history[track_id]
        #         # track.append((float(x), float(y)))  # x, y center point

        #         center_x = x + w / 2
        #         center_y = y + h / 2

        #         # list_temp = mtx_inv @ np.array([center_x, center_y, 1])
        #         # x = list_temp[0]
        #         # y = list_temp[1]
        #         # X = x * 110 / 1.5         
        #         # Y = y * 110 / 1.5

        #         if center_x > 400 and center_x < 1000 and center_y > 20 and center_y <610:
        #             data_cv.bias_x = (720 - center_x) // 9.3 + 6
        #             data_cv.bias_y = (center_y - 360 -80) // 9.3
        #             if  abs(data_cv.bias_x) < 25 and abs(data_cv.bias_y) < 25: 
        #                 data_cv.state = 1
        #                 data_cv.type = int(cls) + 1
        #                 data_cv.id = track_id
        #                 if conf > 0.6:
        #                     send_0x03.send()

        results = model.track(frame, persist=True, verbose=False)
        for result in results:
            if result.boxes and result.boxes.is_track:
                boxes = result.boxes.xywh.cpu().numpy()
                track_ids = result.boxes.id.int().cpu().tolist()
                frame = result.plot()
                i = 0
                for box, track_id in zip(boxes, track_ids):
                    x, y, w, h = box
                    center_x = x + w / 2
                    center_y = y + h / 2

                    conf = result.boxes.conf[i]
                    cls = result.boxes.cls[i]
                    
                    i += 1

                    if center_x > 400 and center_x < 1000 and center_y > 20 and center_y <610:
                        data_cv.bias_x = (720 - center_x) // 9.3 + 6
                        data_cv.bias_y = (center_y - 360 -80) // 9.3
                        if  abs(data_cv.bias_x) < 25 and abs(data_cv.bias_y) < 25: 
                            data_cv.state = 1
                            data_cv.type = int(cls) + 1
                            data_cv.id = track_id
                            if conf > 0.6:
                                print(data_cv.type)
                                send_0x03.send()
                

        # results = model.predict(frame, verbose=False)
        # for result in results:
        #     # boxes = result.boxes.xyxy.cpu().numpy()
        #     boxes = result.boxes.cpu().numpy()
        #     if len(boxes) > 0:  
        #         # for i, box in enumerate(boxes):
        #         for box in boxes:
        #             x1, y1, x2, y2 = map(int, box.xyxy[0])
        #             cls = box.cls[0]
        #             conf = box.conf[0]
        #             cv2.putText(frame, f'{model.names[int(cls)]}: {conf:.2f}', (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 166), 2)
        #             cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 255, 166), 2) 
        #             center_x = (x1 + x2) / 2
        #             center_y = (y1 + y2) / 2

        #             list_temp = mtx_inv @ np.array([center_x, center_y, 1])
        #             x = list_temp[0]
        #             y = list_temp[1]
        #             X = x * data_position.position_z             
        #             Y = y * data_position.position_z
        #             data_cv.bias_x = -X
        #             data_cv.bias_y = Y
        #             data_cv.state = int(cls) + 1

                    # while True:
                    #     if send_0x03.send():
                    #         break
            # else:
                # data_cv.bias_x = 0
                # data_cv.bias_y = 0
                # data_cv.state = 0
                # while True:
                #     if send_0x03.send():
                #         break

        cv2.imshow("frame",frame)
        if cv2.waitKey(1) == ord('q'):
            break
    cap.release()


class ROS_CV(Node):
    def __init__(self):
        super().__init__('ROS_CV')

def main(args=None):
    rclpy.init(args=args)
    node = ROS_CV()
    executor = MultiThreadedExecutor()  # 创建多线程执行器
    executor.add_node(node)             # 将节点添加到执行器

    try:
        # 在独立线程中运行执行器
        executor_thread = threading.Thread(target=executor.spin, daemon=True)
        executor_thread.start()
        cv()
    except KeyboardInterrupt:
        node.get_logger().info("节点被手动关闭")
    finally:
        executor.shutdown()            # 停止执行器
        node.destroy_node()
        rclpy.shutdown()
