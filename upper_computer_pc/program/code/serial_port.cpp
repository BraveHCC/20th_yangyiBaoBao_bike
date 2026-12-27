#include "serial_port.h"
#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include "debug_visualization.h"
#include "my_log.h"

using namespace std;

SerialPort::SerialPort(const std::string& path) : port_path(path), serial_fd(-1) {
    DEBUG_BIND_VARIABLE_STRING("serial_port_info",&info);
}

SerialPort::~SerialPort() {
    close_port();
}

void SerialPort::close_port() {
    if (serial_fd != -1) {
        close(serial_fd);
        serial_fd = -1;
    }
}

// 修改后的 init 函数片段
bool SerialPort::init() {
    serial_fd = open(port_path.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd == -1) {
        LOG_ERROR("SerialPort::init","open_port: Unable to open serial port");
       
        std::string backup_port;
        if (port_path == "/dev/ttyUSB0") {
            backup_port = "/dev/ttyACM0";
        } else if (port_path == "/dev/ttyACM0") {
            backup_port = "/dev/ttyUSB0"; // 增加反向尝试
        } else {
            return false;
        }

        // 尝试打开备用端口
        serial_fd = open(backup_port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_fd == -1) {
            LOG_ERROR("SerialPort::init","open_port: Unable to open backup serial port");
            return false;
        }
        port_path = backup_port; // 更新当前使用的端口
        LOG_ERROR("SerialPort::init", "Switched to backup port: %s",port_path);
    }
    // ... 后续代码不变

    struct termios options;
    tcgetattr(serial_fd, &options);
    configure_termios(options);
    
    // 应用设置
    if (tcsetattr(serial_fd, TCSANOW, &options) != 0) {
        LOG_ERROR("SerialPort::init","tcsetattr failed");
        return false;
    }
    
    // 保持非阻塞模式，防止 write 卡死
    fcntl(serial_fd, F_SETFL, FNDELAY);
    
    return true;
}

void SerialPort::configure_termios(struct termios& options) {
    // 设置波特率 115200
    cfsetispeed(&options, B115200);
    cfsetospeed(&options, B115200);

    // 控制模式
    options.c_cflag |= (CLOCAL | CREAD); // 忽略调制解调器状态行，启用接收器
    options.c_cflag &= ~PARENB;          // 无奇偶校验
    options.c_cflag &= ~CSTOPB;          // 1个停止位
    options.c_cflag &= ~CSIZE;           // 清除字符大小掩码
    options.c_cflag |= CS8;              // 8位数据位

    // 输入模式 (原始模式，无回显，无信号)
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);

    // 输出模式 (原始输出)
    options.c_oflag &= ~OPOST;
}

void SerialPort::send_command(int angle, double speed) {
    // 帧头: 1023A:
    // 数据1 (舵机角度): %.3d
    // 分隔符: L:
    // 数据2 (线速度): %1.1f
    // 帧尾: 1204\n
    
    char buffer[64];
    // 格式化字符串
    int len = snprintf(buffer, sizeof(buffer), "1023A:%03d L:%1.1f1204\n", angle, speed);
    info = buffer;
    // 打印到终端用于调试
    // printf("Sending: %s", buffer);
    // fflush(stdout); // 强制刷新缓冲区，确保立即打印
    
    
    // 发送到串口
    if (serial_fd != -1) {
        int bytes_written = write(serial_fd, buffer, len);
        if (bytes_written < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // 串口缓冲区满，丢弃该帧或稍后重试
                // printf("Serial buffer full, dropping frame\n");
            } else {
                perror("Serial write failed");
            }
        }
    } else {
        // cerr << "Serial port not open, cannot send." << endl;
    }
}
