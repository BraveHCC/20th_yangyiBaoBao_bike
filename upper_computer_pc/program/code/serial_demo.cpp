#include <iostream>
#include <unistd.h> // for sleep
#include "serial_port.h"

using namespace std;

int main() {
    // 1. 创建串口对象
    // 默认连接 /dev/ttyUSB0，如果需要其他端口可以传参，例如 SerialPort serial("/dev/ttyACM0");
    SerialPort serial;

    // 2. 初始化串口
    if (!serial.init()) {
        cerr << "串口初始化失败！" << endl;
        return -1;
    }
    cout << "串口初始化成功，开始发送指令..." << endl;

    // 3. 发送指令示例
    // 模拟发送一些控制指令
    for (int i = 0; i < 5; i++) {
        int angle = 10 * i;   // 角度示例
        double speed = 1.5;   // 速度示例

        cout << "发送 -> 角度: " << angle << ", 速度: " << speed << endl;
        
        // 调用发送函数
        serial.send_command(angle, speed);

        // 延时 1 秒
        sleep(1);
    }

    // 4. 程序结束时，SerialPort 析构函数会自动关闭串口
    // 也可以手动调用 serial.close_port();
    cout << "发送完成。" << endl;

    return 0;
}
