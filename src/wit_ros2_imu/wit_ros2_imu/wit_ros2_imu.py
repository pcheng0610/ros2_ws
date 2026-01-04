import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import serial
import struct
import math
import threading
import numpy as np

# --- 新增依赖 ---
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class IMUDriverNode(Node):
    def __init__(self):
        super().__init__('imu_driver_node')

        # --- 1. 参数配置 ---
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('frame_id', 'imu_link')
        # 新增 parent_frame 参数，默认 map，方便在 RViz 中作为 Fixed Frame
        self.declare_parameter('parent_frame_id', 'map') 

        self.port_name = self.get_parameter('port').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud').get_parameter_value().integer_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.parent_frame_id = self.get_parameter('parent_frame_id').get_parameter_value().string_value

        self.get_logger().info(f"正在尝试打开串口: {self.port_name} 波特率: {self.baud_rate}...")

        # --- 2. 发布器 ---
        # Point-LIO 需要高频数据，队列设为 200 以防丢包
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 200)

        # --- 3. TF 广播器 (新增) ---
        # 用于在 RViz 中发布坐标变换，让 imu_link 动起来
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- 4. 数据缓存区 ---
        # data_buffer 用于暂存从串口读出来的原始字节
        self.data_buffer = [] 
        
        # 暂存解析出的传感器数值
        self.accel = [0.0, 0.0, 0.0]
        self.gyro = [0.0, 0.0, 0.0]
        self.angle = [0.0, 0.0, 0.0]

        # --- 5. 开启线程 ---
        self.driver_thread = threading.Thread(target=self.driver_loop)
        self.driver_thread.daemon = True
        self.driver_thread.start()

    def driver_loop(self):
        try:
            # 打开串口
            self.serial = serial.Serial(self.port_name, self.baud_rate, timeout=0.05)
            if self.serial.is_open:
                self.get_logger().info("串口打开成功！开始接收数据...")
        except Exception as e:
            self.get_logger().error(f"无法打开串口: {e}")
            return

        while rclpy.ok():
            try:
                # 1. 读取串口缓冲区所有的等待数据
                waiting_count = self.serial.in_waiting
                if waiting_count > 0:
                    # 读取 bytes 并转为 list[int] 方便处理
                    data = self.serial.read(waiting_count)
                    self.data_buffer += list(data)

                # 2. 处理缓冲区的数据
                self.process_buffer()
                
            except Exception as e:
                self.get_logger().error(f"读取循环出错: {e}")
                break

    def process_buffer(self):
        # 幻尔协议包长固定 11 字节
        packet_len = 11
        
        # 当缓冲区剩余数据 >= 11 时，循环处理
        while len(self.data_buffer) >= packet_len:
            
            # 1. 寻找包头 0x55
            if self.data_buffer[0] != 0x55:
                # 如果第一个字节不是 0x55，说明错位了，弹出第一个字节，继续找
                self.data_buffer.pop(0)
                continue
            
            # 2. 检查校验和
            # sum(前10字节) & 0xff == 第11字节
            checksum = sum(self.data_buffer[0:10]) & 0xff
            if checksum != self.data_buffer[10]:
                # 校验失败
                self.data_buffer.pop(0)
                continue
            
            # 3. 提取有效负载数据 (数据位在 buffer[2] 到 buffer[9])
            payload = self.data_buffer[2:10]
            packet_type = self.data_buffer[1]
            
            # 4. 根据包类型解析
            if packet_type == 0x51: # 加速度包
                raw_acc = struct.unpack("<hhhh", bytes(payload))
                self.accel = [x / 32768.0 * 16.0 * 9.8 for x in raw_acc]
            
            elif packet_type == 0x52: # 角速度包
                raw_gyro = struct.unpack("<hhhh", bytes(payload))
                self.gyro = [x / 32768.0 * 2000.0 * math.pi / 180.0 for x in raw_gyro]
            
            elif packet_type == 0x53: # 角度包
                raw_angle = struct.unpack("<hhhh", bytes(payload))
                self.angle = [x / 32768.0 * 180.0 for x in raw_angle]
                
                # 【关键】收到角度包通常意味着一帧数据（加计+陀螺仪+角度）传输完毕
                # 此时触发 ROS 消息发布
                self.publish_imu_message()

            # 5. 处理完一个包，从缓冲区移除这 11 个字节
            self.data_buffer = self.data_buffer[packet_len:]

    def publish_imu_message(self):
        current_time = self.get_clock().now().to_msg()
        
        # --- 构建 Imu 消息 ---
        msg = Imu()
        msg.header.stamp = current_time
        msg.header.frame_id = self.frame_id

        # 填充角速度 (Rad/s)
        msg.angular_velocity.x = self.gyro[0]
        msg.angular_velocity.y = self.gyro[1]
        msg.angular_velocity.z = self.gyro[2]

        # 填充线性加速度 (m/s^2)
        msg.linear_acceleration.x = self.accel[0]
        msg.linear_acceleration.y = self.accel[1]
        msg.linear_acceleration.z = self.accel[2]

        # 填充四元数 (由欧拉角转换)
        q = self.euler_to_quaternion(
            math.radians(self.angle[0]), 
            math.radians(self.angle[1]), 
            math.radians(self.angle[2])
        )
        msg.orientation.x = q[0]
        msg.orientation.y = q[1]
        msg.orientation.z = q[2]
        msg.orientation.w = q[3]

        # 发布 IMU 消息
        self.imu_pub.publish(msg)

        # --- 新增: 发布 TF (坐标变换) ---
        # 这允许 RViz 可视化旋转
        t = TransformStamped()
        
        # 必须给一个时间戳
        t.header.stamp = current_time
        # 父坐标系 (通常是 map 或 odom，用于固定视角)
        t.header.frame_id = self.parent_frame_id 
        # 子坐标系 (IMU 自身的坐标系)
        t.child_frame_id = self.frame_id 

        # IMU 只有旋转，没有位移，所以平移设为 0
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0

        # 直接使用 IMU 算出来的四元数
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        # 广播出去
        self.tf_broadcaster.sendTransform(t)

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
        qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
        qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        return [qx, qy, qz, qw]

def main(args=None):
    rclpy.init(args=args)
    node = IMUDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()