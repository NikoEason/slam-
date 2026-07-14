import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
import threading
import time
import serial
import struct

ser = None

class Position:
    def __init__(self, id, x, y):
        self.id = id
        self.x = x
        self.y = y

p1 = Position(1, 30, 40)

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

class Cmd:
    def __init__(self, ser, CID, CMD):
        self.header = [0xAA, 0xFF, 0xE0, 0x0B]
        self.ser = ser
        self.CID = CID
        self.CMD = CMD
    @staticmethod
    def calc_checksum(data):
        c1 = c2 = 0
        for b in data:
            c1 += b
            c2 += c1
        return c1 & 0xFF, c2 & 0xFF
    def check(self, check_sum1, check_sum2):
        check_frame = self.ser.read(9)
        print(check_frame)
        if check_frame[0] == 0xAA and check_frame[1] == 0xFF and check_frame[2] == 0x00 and check_frame[3] == 0x03 and check_frame[4] == self.CID:
            if check_frame[5] == check_sum1 and check_frame[6] == check_sum2:
                return True
        return False
    def send(self):

        check_sum1 = 0
        check_sum2 = 0

        if self.CID == 0x10 and self.CMD == 0x03:
            data = [int(self.CID), int(self.CMD), int(p1.id), int(p1.x), int(p1.y), int(0), int(0), int(0), int(0)]
            fmt = '<4B 3B2h4B'
            payload = struct.pack(fmt, *self.header, *data)
            checksum1, checksum2 = self.calc_checksum(payload)
            checksum = struct.pack('<2B', checksum1, checksum2)
            self.ser.write(payload + checksum)
            while True:
                if self.check(checksum1, checksum2):
                    print("end")
                    break
                else:
                    self.ser.write(payload + checksum)




class Cmd_Node(Node):
    def __init__(self):
        super().__init__('cmd_node')
        init_serial()

def main(args=None):
    rclpy.init(args=args)
    node = Cmd_Node()
    executor = MultiThreadedExecutor()  # 创建多线程执行器
    executor.add_node(node)             # 将节点添加到执行器
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    cmd1 = Cmd(ser, 0x10, 0x03)
    cmd1.send()
