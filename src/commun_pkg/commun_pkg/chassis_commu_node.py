#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from sensor_msgs.msg import Imu

# 注意：这里使用了相对导入，因为它们是同一个包的一部分
# 如果你直接运行 python3 chassis_commu_node.py 会报错
# 必须使用 ros2 run commun_pkg chassis_node 运行
from . import serial_port
from . import converts

# 串口名称，如果是虚拟串口请确保已创建，如果是真实串口请改为 /dev/ttyUSB0 等
SP_NAME = '/dev/ttyACM0'

class ChassisComm(Node):
    def __init__(self):
        super().__init__('chassis_comm_node')

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.last_time = self.get_clock().now().nanoseconds / 1e9

        # Publishers
        self.chassis_vel_pub = self.create_publisher(Twist, 'chassis/vel', 1)
        self.chassis_online_pub = self.create_publisher(Bool, 'chassis/online', 1)
        self.chassis_imu_pub = self.create_publisher(Imu, 'chassis/imu', 1)

        # Subscriber
        self.create_subscription(Twist, 'cmd_vel', self.comm_sub_callback, 1)

        # Initialize Serial Port
        try:
            # 实例化串口类
            self.sp = serial_port.serial_port(SP_NAME, receive_callback_func=self.receive_callback)
            self.get_logger().info(f'Serial port {SP_NAME} opened successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to open serial port: {e}')
            self.get_logger().error('请检查串口名称是否正确，或是否有权限 (sudo usermod -aG dialout $USER)')

    def comm_sub_callback(self, data: Twist):
        try:
            buff = b''
            # 发送到底盘的数据封装
            buff += bytes(converts.float24bytes(-1 * data.linear.y))
            # buff += bytes(converts.float24bytes(0.50))
            buff += bytes(converts.float24bytes(data.linear.x))
            buff += bytes(converts.float24bytes(data.angular.z))
            print(f'Sending command: linear_x={-1 * data.linear.y}, linear_y={data.linear.x}, angular_z={data.angular.z}')
            if hasattr(self, 'sp'):
                self.sp.write_tx(buff)
        except Exception as e:
            self.get_logger().warn(f'Error sending command: {e}')

    def receive_callback(self, buff):
        current_time = self.get_clock().now().nanoseconds / 1e9
        dt = current_time - self.last_time
        self.last_time = current_time

        try:
            # 解码底盘发来的数据
            wheel_x_fdb = converts.hex2float(buff[0:4])
            self.odom_x += wheel_x_fdb * dt
            wheel_y_fdb = converts.hex2float(buff[4:8])
            self.odom_y += wheel_y_fdb * dt
            # print(f'wheel_fdb X: {wheel_x_fdb}, Y: {wheel_y_fdb}')
            # 这里的切片操作是为了适配你原来的协议格式
            acc = [converts.hex2float(buff[8 + i*4:12 + i*4]) for i in range(3)]
            gyro = [converts.hex2float(buff[20 + i*4:24 + i*4]) for i in range(3)]
            quat = [converts.hex2float(buff[32 + i*4:36 + i*4]) for i in range(4)]
            
            Yaw_w = converts.hex2float(buff[48:52]) * 4
            
            # 发布速度
            vel = Twist()
            vel.linear.x = wheel_x_fdb
            vel.linear.y = wheel_y_fdb
            vel.angular.z = Yaw_w
            self.chassis_vel_pub.publish(vel)

            # 发布IMU
            imu = Imu()
            imu.header.frame_id = 'base_link'
            imu.header.stamp = self.get_clock().now().to_msg()
            imu.angular_velocity.x = gyro[0]
            imu.angular_velocity.y = gyro[1]
            imu.angular_velocity.z = gyro[2]
            imu.linear_acceleration.x = acc[0]
            imu.linear_acceleration.y = acc[1]
            imu.linear_acceleration.z = acc[2]
            imu.orientation.x = quat[0]
            imu.orientation.y = quat[1]
            imu.orientation.z = quat[2]
            imu.orientation.w = quat[3]
            self.chassis_imu_pub.publish(imu)
            
        except Exception as e:
            self.get_logger().warn(f'Error decoding packet: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = ChassisComm()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down')
    finally:
        # 安全关闭线程
        if hasattr(node, 'sp') and hasattr(node.sp, 'stop_event'):
            node.sp.stop_event.set()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()