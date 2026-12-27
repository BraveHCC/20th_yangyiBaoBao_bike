#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <string>
#include <termios.h>

class SerialPort {
public:
    // 构造函数，默认端口 /dev/ttyUSB0
    SerialPort(const std::string& port_path = "/dev/ttyACM0");
    ~SerialPort();

    // 初始化串口
    bool init();

    // 发送控制指令：角度和速度
    void send_command(int angle, double speed);

    // 关闭串口
    void close_port();

private:
    std::string port_path;
    int serial_fd;
    std::string info;
    
    
    // 内部配置函数
    void configure_termios(struct termios& options);
};

#endif // SERIAL_PORT_H
