# 下位机 · AURIX TC377TP 无人自行车控制程序

> 本目录是仓库 20th_yangyiBaoBao_bike 的**下位机（车载端）**代码，即原仓库根目录的 AURIX Development Studio 工程（工程名 20th_bike）。上位机代码见 [../upper_computer_pc/](../upper_computer_pc/)。

第二十届全国大学生智能汽车竞赛 · 室外挑战赛 · **无人自行车组别** 参赛车辆控制代码。

车辆为一辆「双轮纵向自平衡 + 动量轮姿态控制 + 舵机转向」的无人自行车：主控为 Infineon AURIX **TC377TP**，通过 IMU 解算车身侧倾姿态，用串级 PID 驱动后轮上的**动量轮（FOC 无刷电机）**维持平衡，用舵机完成转向，靠后轮 FOC 电机提供前进速度。

- 开发环境：AURIX Development Studio（ADS）**v1.10.2**，Tasking 编译器
- 主控平台：Infineon AURIX TC377TP（三核 TriCore）
- 工程名称：`20th_bike`
- 代码语言：C（C99）

---

## 一、系统总体结构

```
                    ┌──────────────┐   UART3 115200   ┌─────────────┐
                    │   CH100 IMU  │ ───────────────► │             │
                    └──────────────┘   0x91 帧/CRC    │             │
                                                     │   AURIX     │  UART1 115200  ┌──────────────┐
   ┌──────────────┐   UART2（遥控，当前未启用）        │   TC377TP   │ ─────────────► │ FOC 驱动器×2 │
   │ 无线串口/上位机│ ◄──────────────────────────────► │  (3×CPU)    │ ◄───────────── │ 0:后轮 1:动量轮│
   └──────────────┘   VOFA+ 波形输出                  │             │   "c…!" 回传   └──────────────┘
                                                     │             │
   ┌──────────────┐   五向按键 + 拨码开关             │             │  PWM 50Hz      ┌──────────────┐
   │ IPS200Pro 屏 │ ◄──────────────────────────────► │             │ ─────────────► │  转向舵机     │
   └──────────────┘   参数在线整定                     └─────────────┘                └──────────────┘
```

三个 CPU 核的分工：

| 核 | 职责 | 主要入口 |
| --- | --- | --- |
| CPU0 | 系统初始化、UI 刷屏与按键交互、无线串口波形输出；主循环只跑 `UI()` | `user/cpu0_main.c` → `init_cpu0()` |
| CPU1 | 遥控指令解析（`Telecontrol()`），从串口帧中取出转向角与前进速度 | `user/cpu1_main.c` |
| CPU2 | 实时控制初始化：FOC 串口、舵机 PWM、5 ms / 10 ms 定时中断启动 | `user/cpu2_main.c` → `init_cpu2()` |

> 注意：中断实际由哪个核响应由 `user/isr_config.h` 指定，与初始化代码所在核无关。例如舵机 10 ms 中断在 CPU2 中初始化，但服务核配置为 CPU0。

---

## 二、实时控制链路

两个 PIT 定时中断构成全部闭环控制（中断服务函数在 `user/isr.c`）：

```
CCU60_CH0  5 ms（服务核 CPU2, 优先级 51）
├── Dynamic_angle()   压弯补偿环（40 ms 分频）：由舵机输出量估算侧向加速度 → 前馈到平衡目标
├── balance_control() 平衡控制
│     ├── 一阶低通 + 卡尔曼滤波：Gyro_roll / Roll / speed_dll
│     ├── 速度外环 40 ms（frequency_Y_speed=8）→ 动量轮期望输出 PID_Y_SpeedLoop
│     ├── 角度中环 20 ms（frequency_Y_out=4）→ 平衡主环 PID_Y_OutLoop
│     └── 角速度内环 PID_Y_InnerLoop（预留，当前 KP=0）
└── FOC_control()     把主环输出作为力矩指令下发给 1 号电机（动量轮），
                      同时把 Liner_X 作为速度指令下发给 0 号电机（后轮），并读回转速

CCU60_CH1  10 ms（服务核 CPU0, 优先级 50）
├── Smooth_Angle_Control()  对目标转向角做斜率限制 + 卡尔曼平滑，抑制突变冲击
└── Servo_control()         舵机位置式 PID → 占空比 → PWM（限幅 600~1000，中值 760）
```

平衡主环的误差构成为：`期望倾角（Balance_roll + 压弯补偿） − 实际倾角（Roll + 速度环输出）`。
微分项使用陀螺仪角速度而非误差差分，并对符号做了理论推导后的修正，因此调参时 D 项可保持正数。

---

## 三、目录结构

```
lower_computer_tc377/          # 下位机工程根目录（ADS 导入此目录）
├── code/                      # 自研应用层代码（本工程核心）
│   ├── control/               # 控制算法：PID、平衡环、转向环、参数整定表
│   ├── filter/                # 数字滤波：卡尔曼、一阶低通
│   ├── imu_data_decode/       # CH100 IMU 串口收帧与姿态数据解算
│   ├── packet/                # 通用数据帧解析状态机 + CRC 校验
│   ├── FOC/                   # FOC 驱动器串口协议（力矩/速度/回读转速）
│   ├── Communication/         # 遥控（上位机/IPC）串口与指令解析
│   ├── Wireless_Uart/         # 无线串口 VOFA+ 波形输出
│   ├── GTM_TIM_Capture/       # GTM TIM 多路 PWM 输入捕获测频（当前未启用）
│   ├── Flash_use/             # Flash 参数掉电保存（框架）
│   ├── UI/                    # IPS200Pro 多级菜单 + 五向按键扫描
│   ├── My_init/               # 三个核的初始化总入口
│   ├── Pin_define.h           # 引脚宏定义（按键、拨码、舵机）
│   ├── flag.c/.h              # 全局界面/调试标志位
│   └── test.c/.h              # 调试用滑动平均滤波与测试变量
├── user/                      # 三个核的主函数、中断向量与优先级配置
│   ├── cpu0_main.c / cpu1_main.c / cpu2_main.c
│   ├── isr.c / isr.h          # 所有中断服务函数
│   └── isr_config.h           # 中断服务核与优先级（不可重号）
├── libraries/                 # 第三方库：逐飞 TC377 开源库 + Infineon iLLD
├── Lcf_Tasking_Tricore_Tc.lsl # 链接脚本（内存布局）
├── .cproject / .project       # ADS/Eclipse 工程描述
├── 20th_bike Debug.launch     # 调试配置
├── 推荐IO分配.txt              # 逐飞参考：外设推荐引脚分配
├── 尽量不要使用的引脚.txt       # 逐飞参考：boot 引脚避坑清单
├── AURIX修改工程名称.bat/.txt   # 一键重命名工程脚本与说明
└── 删除临时文件.bat             # 清理 Debug/、.ads/、*.launch
```

---

## 四、各模块说明

### 1. `code/control/` —— 控制算法

| 文件 | 说明 |
| --- | --- |
| `PID.c/.h` | 通用 PID 实现：`pid_Loc_controler`（位置式，带积分限幅与输出限幅）、`pid_Inc_controler`（增量式）；`integral_clear()` 在停车/切页时统一清零积分、速度、舵机角，避免积分饱和导致上电抖动。 |
| `parameter.c/.h` | 所有 PID 参数的**唯一集中定义处**：`PID_Y_InnerLoop`（角速度内环）、`PID_Y_OutLoop`（平衡中环，KP=2.75 / KD=1.15）、`PID_Y_SpeedLoop`（速度外环，KP=0.03925 / KI=0.00015）、`PID_Z_Servoloop`（转向，KP=12 / KD=2）、`dynamic_angle`（压弯补偿）、`velocity_angle`（转弯速度补偿，当前未接入）。 |
| `balance.c/.h` | 平衡核心。`balance_control()` 每 5 ms 调用一次，内部用 `count_Y_out`/`count_Y_speed` 做 20 ms / 40 ms 降频，形成「速度外环 → 角度中环」串级结构；对陀螺仪与倾角先一阶低通（0.90/0.90/0.95）再卡尔曼滤波。`protect()` 为倾倒保护（倾角偏差 >10° 或动量轮转速 >50 时封锁输出），当前调用被注释。 |
| `turn.c/.h` | 转向与压弯。`Servo_init()` 配置 50 Hz PWM；`Servo_control()` 位置式 PID 输出叠加中值 760 并限幅到 600~1000；`Smooth_Angle_Control()` 做斜率限制（每周期最大变化量）+ 卡尔曼平滑；`Dynamic_angle()` 由舵机输出量经低通后 PD 生成压弯补偿；`Velocity_angle()` 用 `gyro_z × 车速` 估算离心量做补偿（已实现，主环中未启用）。 |

### 2. `code/filter/` —— 数字滤波

| 文件 | 说明 |
| --- | --- |
| `Kalman/Kalman.c/.h` | 一维卡尔曼滤波器 `MY_KalmanFilter()`，以 `P/G/Q/R` 五个字段的结构体保存状态，工程内为角度、角速度、偏航、转速、平滑后角度分别维护独立实例（`Kangle`/`Kgyro`/`Kyaw`/`Kspeed`/`KSooth`），可分别调 Q/R 权衡响应速度与平稳性。 |
| `LowPassFilter/LowPassFilter.c/.h` | 一阶低通 `MY_LowPassFilter(filter, x, Tf)`，用于陀螺仪/车速预处理与压弯补偿的取信。 |

### 3. `code/imu_data_decode/` —— 姿态数据解算

| 文件 | 说明 |
| --- | --- |
| `imu_data_decode_ch100.c/.h` | CH100 姿态模块驱动（UART3，115200，兼容 HI226/HI229/CH100/CH110/HI221 的 `0x91` 帧协议）。`CH100_uart_callback()` 在 UART3 接收中断中被逐字节调用，交由 `packet_decode()` 组帧；解析成功后重映射坐标轴（X→Roll、Y→Pitch、Z→Yaw），并对角速度与欧拉角各做**4 点环形滑动平均**输出到 `Average` 结构体，供控制层使用。`RAW_IMU_DUMP` 宏可切换为只打印原始帧、不解算。 |

### 4. `code/packet/` —— 帧解析

| 文件 | 说明 |
| --- | --- |
| `packet.c/.h` | 通用收帧状态机：按 `0x7E` 帧头切分、长度校验、CRC 校验，支持 `0x91`（单模块姿态）与 `0x62`（多模块聚合）两种负载，校验通过后通过回调把整帧抛给上层，并用 `frame_count` 计数，确保同一帧不会被重复处理。 |

### 5. `code/FOC/` —— 动量轮/后轮电机驱动

| 文件 | 说明 |
| --- | --- |
| `FOC_uart.c/.h` | UART1（115200）上的 ASCII 文本协议：`c <motor> <torque>\n` 设力矩、`v <motor> <vel> <acc>\n` 设速度、`r axisN.encoder.vel_estimate\n` 读回转速（ODrive 风格）。`FOC_control()` 每 5 ms 下发一次：1 号电机（动量轮）力矩 = 平衡主环输出 + `Dead_Torque`，0 号电机（后轮）速度 = `Liner_X`（仅在 DIP_SWITCH_1 拉低时给速度，否则置 0，便于纯平衡调试）。`FOC_uart_callback()` 解析回传的 `c … !` 帧得到 `speed_dll`，并对 >250 的异常值直接丢弃置零。 |

### 6. `code/Communication/` —— 遥控通道

| 文件 | 说明 |
| --- | --- |
| `communication.c/.h` | UART2（P33_9/P33_8，115200）接收上位机/遥控器帧，`Uart_Read()` 在接收中断中逐字节匹配 `1023…1204` 帧格式；`Telecontrol()` 以 `1023A:` 为帧头提取两个整数，换算成转向角（×0.2，限幅 ±20）与前进速度 `Liner_X`（×−0.04）。**该通道当前未启用**：`IPC_UART_init()` 与 `init_cpu1()` 在初始化里被注释。 |

### 7. `code/Wireless_Uart/` —— 波形调试

| 文件 | 说明 |
| --- | --- |
| `wireless_uart.c/.h` | 基于逐飞无线串口，按 VOFA+ 的 FireWater 协议输出：`VOFA_write_float()` 小端 4 字节 + `Just_end()` 帧尾 `00 00 80 7F`，`VOFA_Show()` 里可自由增删要观察的量（当前输出 `PID_roll` 与 `Balance_roll + dynamic_angle.output`）。 |

### 8. `code/UI/` —— 人机界面与按键

| 文件 | 说明 |
| --- | --- |
| `my_UI.c/.h` | 基于 IPS200Pro 的两级菜单：主菜单（Balance UI / Turn UI）→ 参数页（每页 8 行）。`PAUI[页][行]` 表把「参数名字符串 + 变量指针 + 步进值」绑定在一起，因此**新增可调参数只需在表里加一行**，界面与按键逻辑无需改动。同时刷新实时量（倾角、陀螺仪、FOC 指令、各环输出、车速等）。 |
| `key_use.c/.h` | 五向按键扫描（20 ms 级软件消抖）：上/下选行、左/右按下调/上调参数、中键确认或翻页、长按中键回主菜单并清积分。未启动时 `UI()` 显示 `STOP`，按中键后 `Dll_enable=1` 才允许输出，形成上电安全互锁。 |

### 9. `code/My_init/` —— 初始化

| 文件 | 说明 |
| --- | --- |
| `My_init.c/.h` | `init_cpu0()`：屏 + 无线串口自检（失败则死循环报警）+ IMU + 按键；`init_cpu1()`：预留（遥控、GTM 捕获，均注释）；`init_cpu2()`：FOC 串口、舵机 PWM、5 ms 与 10 ms PIT 启动。 |

### 10. `code/Flash_use/`、`code/flag.*`、`code/test.*`、`code/Pin_define.h` —— 辅助

| 文件 | 说明 |
| --- | --- |
| `flash_use.c/.h` | 用逐飞 Flash 接口把参数存在扇区 0 第 8 页（`Parameter_Count = 4` 个 float），提供擦除/写/读/取参四个函数；目前仅搭好框架，尚未与 UI 的保存动作打通。 |
| `flag.c/.h` | 全局界面状态：`flag_UI_state`、`key_flag`、`page_flag`、`menu_flag` 及调试量 `test_flag`/`test_data`。 |
| `test.c/.h` | 调试用滑动平均 `SmoothFilter()`（窗口可配 1~5）与测试计数器，供实验性代码调用。 |
| `Pin_define.h` | 引脚宏集中定义：五向按键 `P20_0/P20_3/P21_5/P21_7/P20_2`、拨码 `P00_8/P00_6`、舵机 `ATOM0_CH2_P21_4`。 |

### 11. `user/` —— 启动、中断与调度

| 文件 | 说明 |
| --- | --- |
| `cpu0_main.c` | CPU0 主流程：`clock_init()` → `debug_init()` → `init_cpu0()` → 等待各核初始化完成 → 循环执行 `UI()`。 |
| `cpu1_main.c` | CPU1：等待同步后循环检查遥控帧完成标志并调用 `Telecontrol()`。 |
| `cpu2_main.c` | CPU2：`init_cpu2()` 完成实时外设与定时器启动后进入空循环（控制全部在中断里跑）。 |
| `isr.c` | 全部中断服务函数：PIT（平衡/舵机）、ERU 外部中断（ToF、摄像头 VSYNC）、DMA（摄像头）、各 UART 收发与错误中断（UART1=FOC 回传、UART2=遥控、UART3=IMU）。 |
| `isr_config.h` | 中断「服务核 + 优先级」集中配置。**所有优先级必须互不相同**，且 DMA 服务时优先级只能 0~127。 |

---

## 五、引脚与中断分配（本工程实际使用）

| 功能 | 外设/引脚 | 备注 |
| --- | --- | --- |
| 转向舵机 PWM | `ATOM0_CH2` / `P21_4` | 50 Hz，中值 760，限幅 600~1000 |
| FOC 驱动器串口 | `UART1`，TX `P02_2`，RX `P02_3` | 115200，ASCII 协议 |
| CH100 IMU 串口 | `UART3`，TX `P00_0`，RX `P00_1` | 115200，`0x91` 帧 |
| 遥控/IPC 串口 | `UART2`，TX `P33_9`，RX `P33_8` | 115200，当前未启用 |
| 五向按键 | `P20_0` 上 / `P20_3` 下 / `P21_5` 左 / `P21_7` 右 / `P20_2` 中 | 内部上拉，低有效 |
| 拨码开关 | `DIP_SWITCH_1`=`P00_8`，`DIP_SWITCH_2`=`P00_6` | DIP1 决定是否给后轮速度 |
| 显示屏 | IPS200Pro（逐飞库默认 SPI 配置） | 16 号字体，16 个 label |
| 无线串口 | 逐飞库默认配置 | VOFA+ FireWater 协议 |

| 中断 | 周期/触发 | 服务核 | 优先级 | 处理内容 |
| --- | --- | --- | --- | --- |
| `CCU60_CH0` | 5 ms | CPU2 | 51 | 压弯补偿、平衡控制、FOC 输出 |
| `CCU60_CH1` | 10 ms | CPU0 | 50 | 转向角平滑、舵机 PID |
| `ERU CH1/CH5` | 外部 | CPU0 | 61 | ToF 模块 INT |
| `ERU CH3/CH7` | 外部 | CPU0 | 62 | 摄像头 VSYNC（当前未启用摄像头） |
| `DMA CH5` | DMA | CPU0 | 70 | 摄像头采集完成（当前未启用） |
| `UART1 RX` | 字节 | CPU0 | 14 | FOC 转速回传解析 |
| `UART2 RX` | 字节 | CPU0 | 17 | 遥控帧接收 |
| `UART3 RX` | 字节 | CPU0 | 20 | IMU 数据接收 |

---

## 六、编译与烧录

1. 安装 **AURIX Development Studio v1.10.2**（含 Tasking 编译器）。
2. `File → Import → General → Existing Projects into Workspace`，选择本仓库根目录，导入工程 `20th_bike`。
3. 选中工程点击 `Build`，首次编译会生成 `Debug/` 目录（该目录与本仓库无关，已在 `.gitignore` 中排除）。
4. 连接 DAP miniWiggler，`Run → Debug` 下载并在线调试；也可直接用 `20th_bike Debug.launch` 配置。

> 克隆仓库后 `Debug/` 不存在属于正常现象，重新 Build 即可。
> 若需修改工程名，可运行 `AURIX修改工程名称.bat`（会同步改 `.project` / `.cproject` 并清理临时文件）。

## 七、上车调试流程

1. 上电后屏幕显示 `STOP`，此时所有输出被封锁（`Dll_enable = 0`），可安全摆放车身。
2. 按中键启动，程序自动清积分并进入主菜单。
3. 进入 `Balance UI` 调 Y_Out / Y_Speed / B_roll（平衡目标角），进入 `Turn UI` 调舵机与压弯参数；左/右按键按表内步进值增减，改动立即生效。
4. 长按中键随时回到主菜单并清零积分（防止切换时残留输出导致抽动）。
5. 需要看波形时，打开 VOFA+ 连无线串口，在 `wireless_uart.c` 的 `VOFA_Show()` 中增减要观察的通道。

## 八、说明与注意事项

- **源码编码**：工程默认编码为 GBK，其中 `code/FOC/FOC_uart.c`、`code/control/balance.c`、`code/imu_data_decode/imu_data_decode_ch100.c`、`code/packet/packet.c` 在 `.settings` 中单独标记为 UTF-8。**请勿用编辑器批量转码整目录**，否则中文注释会变乱码。
- **第三方库**：`libraries/zf_*` 为成都逐飞科技 TC377 开源库（GPL3.0），`libraries/infineon_libraries` 为 Infineon iLLD，版权与许可归各自作者所有，修改时请保留原始版权声明。
- **当前未启用的模块**（代码保留，便于后续接回）：`GTM_TIM_Capture`（7 路 PWM 输入捕获测频）、`Communication` 遥控通道、`Flash_use` 参数掉电保存、`velocity_angle` 转弯速度补偿、`protect()` 倾倒保护、摄像头相关中断回调。
- **历史归档**：`legacy_snapshots/` 下的 `20th_12_18.zip`、`25_12_15.zip`、`25_12_20.zip` 为本工程早期版本的完整快照，仅作对照留档，不参与编译。原来放在本目录的单文件版图像处理测试代码（`main*.cpp` + `pre_deal/`）已整理到上位机目录：[`../upper_computer_pc/img_deal_test/`](../upper_computer_pc/img_deal_test/)。
