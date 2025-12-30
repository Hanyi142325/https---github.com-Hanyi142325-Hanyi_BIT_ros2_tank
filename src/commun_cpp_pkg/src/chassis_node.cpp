#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <thread>
#include <mutex>

#include "commun_cpp_pkg/protocol.hpp"

class ChassisNode : public rclcpp::Node {
public:
    ChassisNode() : Node("chassis_comm_node") {
        // 参数声明
        this->declare_parameter<std::string>("port", "/dev/ttyACM0");
        std::string port_name = this->get_parameter("port").as_string();

        // 初始化串口
        if (!init_serial(port_name)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", port_name.c_str());
            return; // 构造函数无法返回值，实际工程中可能抛出异常
        }
        RCLCPP_INFO(this->get_logger(), "Serial port opened: %s", port_name.c_str());

        // 初始化发布者
        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("chassis/vel", 10);
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("chassis/imu", 10);

        // 初始化订阅者
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, std::bind(&ChassisNode::cmd_vel_callback, this, std::placeholders::_1));

        // 启动接收线程
        running_ = true;
        rx_thread_ = std::thread(&ChassisNode::rx_loop, this);
    }

    ~ChassisNode() {
        running_ = false;
        if (rx_thread_.joinable()) {
            rx_thread_.join();
        }
        if (serial_fd_ >= 0) {
            close(serial_fd_);
        }
    }

private:
    // 串口相关变量
    int serial_fd_ = -1;
    std::thread rx_thread_;
    std::atomic<bool> running_;
    
    // 里程计累积
    double odom_x_ = 0.0;
    double odom_y_ = 0.0;
    rclcpp::Time last_time_;

    // ROS 接口
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;

    // 配置串口 (Termios)
    bool init_serial(const std::string& port) {
        serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_fd_ == -1) return false;

        struct termios options;
        tcgetattr(serial_fd_, &options);
        
        // 波特率 115200
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);

        // 8N1 (8位数据位，无校验，1位停止位)
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        
        // 原始模式 (Raw mode)，这对于二进制传输至关重要
        options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        options.c_oflag &= ~OPOST;

        tcsetattr(serial_fd_, TCSANOW, &options);
        return true;
    }

    // cmd_vel 回调函数
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        TxFrame frame;
        frame.sof = 0xA5;
        frame.linear_x = static_cast<float>(-1 * msg->linear.y);
        frame.linear_y = static_cast<float>(msg->linear.x);
        frame.angular_z = static_cast<float>(msg->angular.z);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "chassis cmd_vel x=%.3f y=%.3f yaw=%.3f", frame.linear_x, frame.linear_y, frame.angular_z);
        
        // 计算数据包前 13 字节数据的校验，共14字节 (参照 Python serial_port.py: Add_TOF_CX)
        // 这里的 buff 是 y, x, z 三个float
        uint8_t* payload = reinterpret_cast<uint8_t*>(&frame);
        frame.crc8 = GetCRC8CheckSum(payload, 13); // head + 3个float = 13 bytes

        write(serial_fd_, &frame, sizeof(TxFrame));
    }

    // 接收循环
    void rx_loop() {
        uint8_t byte;
        uint8_t buffer[128]; // 临时缓冲区
        int count = 0;
        
        // 对应 Python read(61) + 1 byte TOF
        // Python 逻辑: read(1) check SOF -> read(61) -> read(1) TOF check
        const int DATA_LEN = 61;

        while (running_ && rclcpp::ok()) {
            // 1. 寻找帧头 0xA5
            int ret = read(serial_fd_, &byte, 1);
            if (ret > 0 && byte == 0xA5) {
                // 2. 读取剩余的 61 字节数据 + 1 字节校验
                int target_len = DATA_LEN + 1; 
                int received_len = 0;
                
                while (received_len < target_len) {
                    int n = read(serial_fd_, buffer + received_len, target_len - received_len);
                    if (n > 0) received_len += n;
                    else usleep(100); // 稍微休眠等待数据
                }

                // 3. 校验 (最后一位是校验位)
                // Python: converts.hex2int8(tof) == crc.GetCRC8CheckSum(SOF+buff)
                // 注意：Python代码里校验是 SOF(0xA5) + 数据(61字节) 的 CRC
                
                std::vector<uint8_t> check_vec;
                check_vec.push_back(0xA5);
                check_vec.insert(check_vec.end(), buffer, buffer + DATA_LEN);
                
                uint8_t calc_crc = GetCRC8CheckSum(check_vec.data(), check_vec.size());
                uint8_t recv_crc = buffer[DATA_LEN]; // 最后一字节是 TOF

                if (calc_crc == recv_crc) {
                    process_packet(reinterpret_cast<RxFrame*>(buffer));
                } else {
                    RCLCPP_WARN(this->get_logger(), "CRC Check failed");
                }
            }
        }
    }

    void process_packet(RxFrame* frame) {
        rclcpp::Time now = this->get_clock()->now();
        
        // 处理时间积分 (简单的欧拉积分)
        if (last_time_.nanoseconds() == 0) {
            last_time_ = now;
            return;
        }
        double dt = (now - last_time_).seconds();
        last_time_ = now;

        odom_x_ += frame->wheel_x * dt;
        odom_y_ += frame->wheel_y * dt;

        // 发布速度
        auto vel_msg = geometry_msgs::msg::Twist();
        vel_msg.linear.x = frame->wheel_x;
        vel_msg.linear.y = frame->wheel_y;
        vel_msg.angular.z = frame->yaw_w * 4.0; // Python: *4
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "chassis vel x=%.3f y=%.3f yaw=%.3f", vel_msg.linear.x, vel_msg.linear.y, vel_msg.angular.z);
        vel_pub_->publish(vel_msg);

        // 发布 IMU
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = now;
        imu_msg.header.frame_id = "base_link";
        
        imu_msg.angular_velocity.x = frame->gyro[0];
        imu_msg.angular_velocity.y = frame->gyro[1];
        imu_msg.angular_velocity.z = frame->gyro[2];

        imu_msg.linear_acceleration.x = frame->acc[0];
        imu_msg.linear_acceleration.y = frame->acc[1];
        imu_msg.linear_acceleration.z = frame->acc[2];

        imu_msg.orientation.x = frame->quat[0];
        imu_msg.orientation.y = frame->quat[1];
        imu_msg.orientation.z = frame->quat[2];
        imu_msg.orientation.w = frame->quat[3];
        
        imu_pub_->publish(imu_msg);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ChassisNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}