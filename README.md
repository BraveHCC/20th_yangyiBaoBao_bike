# 20th_yangyiBaoBao_bike

第二十届全国大学生智能汽车竞赛 · 室外挑战赛 · **无人自行车组别** 参赛代码。

车辆为一辆「双轮纵向自平衡 + 动量轮姿态控制 + 舵机转向」的无人自行车：下位机（AURIX TC377TP）负责平衡与执行，上位机（Ubuntu x86_64）负责看路和决策，两者用一路 UART 相连。

## 一、仓库结构：上下位机分离

| 目录 | 端 | 运行平台 | 职责 |
| --- | --- | --- | --- |
| [`lower_computer_tc377/`](lower_computer_tc377/) | **下位机**（车载） | Infineon AURIX TC377TP，ADS v1.10.2 + Tasking | IMU 姿态解算、串级 PID 平衡、转向舵机、FOC 驱动、屏幕 UI 与在线调参 |
| [`upper_computer_pc/`](upper_computer_pc/) | **上位机**（PC） | Ubuntu + OpenCV + OpenNI2 | 摄像头取帧与预处理、车道线拟合、巡线/避障/状态机决策，输出舵机角与速度指令 |

```
20th_yangyiBaoBao_bike/
├── lower_computer_tc377/          # 下位机：AURIX Eclipse 工程（工程名 20th_bike）
│   ├── code/                      # 应用层：control / filter / FOC / packet / UI / imu_data_decode …
│   ├── user/                      # 三核主函数、中断服务与优先级配置
│   ├── libraries/                 # 逐飞 TC377 开源库（GPL3.0）+ Infineon iLLD
│   ├── .cproject / .project       # ADS 工程描述
│   ├── Lcf_Tasking_Tricore_Tc.lsl # 链接脚本
│   └── legacy_snapshots/          # 三个历史版本 zip（仅留档，不参与编译）
└── upper_computer_pc/             # 上位机：Ubuntu 端程序
    ├── program/                   # 正式上位机程序（CMake 工程）
    └── img_deal_test/             # 本地电脑上的图像处理测试代码
```

## 二、两端如何对接

```
上位机 PC                                         下位机 TC377
UVC 相机 640×480
   │
   ├─ 预处理（拉伸/滤波/透视/阈值/Canny）──► 鸟瞰边缘图
   ├─ 巡线拟合 + 锥桶/斑马线/转向牌识别 ──► 决策状态机
   └─ CmdVel(舵机角, 速度) ──UART 115200──► Communication::Telecontrol()
                                              Servo_angle = 角度 × 0.2（限幅 ±20）
                                              Liner_X     = 速度 × (-0.04) ──► 平衡 / 速度环
```

- 帧格式（上位机 `code/serial_port.cpp` 发出）：`1023A:%03d L:%1.1f1204\n`
- 下位机 `code/Communication/communication.c::Telecontrol()` 用 `strstr` 定位帧头 `1023A:`，再顺序取两个数字并按上面系数换算
- **默认两边都没真正联通**：下位机 UART2 遥控通道当前未启用；上位机默认不开 `PUBLISH_REAL_CMD` 宏、也不开 `RECIEVE_REAL_CAMERA`（默认读视频文件）。联调时需要两边都显式打开

## 三、各部分详细说明

| 文档 | 内容 |
| --- | --- |
| [`lower_computer_tc377/README.md`](lower_computer_tc377/README.md) | 系统总体结构、5 ms / 10 ms 实时控制链路、逐模块说明、引脚与中断分配、编译烧录、上车调参流程 |
| [`upper_computer_pc/README.md`](upper_computer_pc/README.md) | 上位机数据流、依赖环境、构建与运行方式 |
| [`upper_computer_pc/program/README.md`](upper_computer_pc/program/README.md) | 上位机正式工程逐文件功能说明、CMake 目标、配置项、已知注意事项 |
| [`upper_computer_pc/img_deal_test/README.md`](upper_computer_pc/img_deal_test/README.md) | 本地图像处理测试代码（原型）说明 |

## 四、快速开始

**下位机**：用 AURIX Development Studio 打开 `lower_computer_tc377/`（工程名 `20th_bike`）→ Build → DAP miniWiggler 烧录。注意工程源码默认 GBK 编码，部分文件在 `.settings` 中单独标为 UTF-8，不要整目录转码。

**上位机**：
```bash
cd upper_computer_pc/program
./build.sh                     # cmake -B mybuild/debug -DDEBUG=ON && cmake --build mybuild/debug
cd bin && ../mybuild/debug/program_debug    # 必须从 bin/ 启动，配置与资源都在这里
# DEBUG 版会起 8080 端口的网页调试面板：http://<ip>:8080
```

## 五、第三方组件与许可

- `lower_computer_tc377/libraries/zf_*`：成都逐飞科技 TC377 开源库，**GPL 3.0**
- `lower_computer_tc377/libraries/infineon_libraries`：Infineon iLLD，版权归 Infineon
- `upper_computer_pc/program/code/jsoncpp.cpp` + `include/json/`：jsoncpp（MIT）
- `upper_computer_pc/program/include/stb_image_write.h`：stb（Public Domain / MIT）
- `upper_computer_pc/program/OpenNI2/`：OpenNI2 头文件与运行时库，版权归 Occipital / PrimeSense

自行编写的部分未单独声明 LICENSE；如需对外复用，请同时遵守上述第三方许可。
