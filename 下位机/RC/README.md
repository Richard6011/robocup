# 侦查机器人下位机

当前版本：`v1.2.22`

本项目用于2026年中国机器人大赛 RoboCup 机器人世界杯中国赛“公共安全赛项·侦查机器人”，仓库负责基于 STM32H743VIT6 的运动控制、底层安全、姿态采集和上位机通信。

上位机使用RK3588并运行Ubuntu 22.04与ROS 2 Humble，负责视觉感知、任务决策、导航和道路/嫌疑人/物体/涵洞/障碍物识别。下位机不运行ROS或micro-ROS，而是通过稳定的二进制UART协议接收车体速度并回传里程计、IMU和诊断状态。

完整串口协议见 [UART_PROTOCOL.md](UART_PROTOCOL.md)，各消息的逐字段说明见 [UART_MESSAGES.md](UART_MESSAGES.md)。当前引脚和外设连接审计见 [PINOUT_AUDIT.md](PINOUT_AUDIT.md)。
当前待实测、待填写和整车验收项目见 [DEBUG_VALIDATION_CHECKLIST.md](DEBUG_VALIDATION_CHECKLIST.md)。

## 当前状态

| 功能 | 状态 | 说明 |
|---|---|---|
| 系统高速时钟 | 已实现 | PH0/PH1连接25MHz HSE，经PLL产生480MHz SYSCLK |
| FreeRTOS任务与heartbeat | 已实现 | PA1低电平点亮，每500ms翻转 |
| USART3二进制通信 | 已实现 | PD8 TX、PD9 RX、921600 8N1、DMA循环RX |
| USART2辅助串口 | 已初始化、业务待绑定 | PD5 TX、PD6 RX、115200 8N1、轮询接口 |
| UART4语音模块 | 已实现 | PC10 TX、9600 8N1、单向发送，`Speaker_Speak()` |
| UART5辅助串口 | 已初始化、业务待绑定 | PC12 TX、PD2 RX、115200 8N1、轮询接口 |
| 帧头/CRC8二进制协议 | 已实现 | `55 AA + 类型 + 长度 + Payload + CRC8` |
| 远程安全状态机 | 已实现 | K2物理使能、READY/ARMED状态和250ms命令超时停车 |
| 双轮PID与AT8236驱动 | 已绑定 | 两片单通道AT8236；TIM1四路20kHz PWM，PA8～PA11 |
| 编码器与融合里程计 | 已绑定 | TIM2：PA15/PB3；TIM3：PC6/PC7；机械参数仍待标定 |
| ICM42688及姿态估算 | 已绑定 | SPI1：PA5/PA6/PA7，CS=PA4，INT1=PE10 |
| SSD1306状态显示 | 已绑定 | I2C1：PB8/PB9，7位地址0x3C，目标400kHz |
| 8路ADC循迹 | 运行时停用 | 源码保留，不创建LineTask、不启动ADC DMA |
| 喇叭/语音模块 | 已实现 | UART4：PC10 TX，9600 8N1；播放接口为`Speaker_Speak()` |
| UID读卡器 | 后续扩展 | 当前没有型号、接口、引脚或驱动 |

电机、编码器和底盘机械参数是否满足运行要求不再通过`HELLO_INFO`单独报告；上位机必须以`ARM_REQUEST`返回的ACK结果判断是否允许ARM。配置无效时，MCU返回`ACK_DENIED_CONFIG`并保持电机关闭，这是预期的安全行为。

远程控制状态为`DISABLED`、`READY`、`ARMED`和`FAULT`四态。上电默认`DISABLED`；K2短按一次进入`READY`；上位机在`READY`状态发送`ARM_REQUEST`后直接进入`ARMED`；ARMED状态下K2短按或串口`DISARM`回到`READY`。

## UART协议速览

当前UART帧为：

```text
55 AA | TYPE(1B) | LENGTH(1B) | PAYLOAD(NB) | CRC8(1B)
```

- `LENGTH`只计算Payload，当前最大为128字节。
- CRC采用CRC-8/ATM，计算范围为`TYPE + LENGTH + PAYLOAD`。
- 多字节整数和IEEE-754 `float32`均使用小端序。
- 帧中不包含消息序号。
- 没有序号时，ACK按请求消息类型匹配，上位机应串行执行管理请求。
- `HELLO_INFO` Payload为7字节，仅包含协议标识、8位能力位图、`boot_id`和远程状态。
- `ODOM_STATE` Payload为21字节，`status_flags`为8位位图。
- `IMU_STATE` Payload为29字节，`status_flags`为8位位图；加速度、角速度和相对yaw仍为`float32`。
- `IMU_DEBUG` Payload为21字节，`status_flags`为8位位图。
- `SYSTEM_STATUS` Payload为7字节，`fault_code`为8位，通信错误使用汇总计数。
- 是否允许ARM只看`ARM_REQUEST`返回的ACK；`ACK_OK`表示成功，`ACK_DENIED_CONFIG`表示配置无效。
- K2物理使能、READY/ARMED状态和250ms命令看门狗提供运行安全保护。

HELLO请求固定为：

```text
55 AA 01 01 01 79
```

## 系统边界

```text
ROS 2/Nav2/遥控节点
        │  /cmd_vel: linear.x, angular.z
        ▼
RK3588串口桥接节点（本仓库不实现）
        │  55 AA帧头 + CRC8，921600 8N1
        ▼
STM32H743
  ├─ 通信会话、ARM和超时停车
  ├─ v/ω到左右轮目标速度的差速解算
  ├─ 编码器采样、双轮PID和AT8236输出
  ├─ 编码器+陀螺仪融合里程计
  └─ IMU、OLED、按键、故障与heartbeat
```

ROS约定：X向前、Y向左、Z向上；正`angular.z`表示左转；长度、速度和角速度分别使用m、m/s和rad/s。

## 软件结构

```text
Core/        CubeMX/HAL初始化、中断和FreeRTOS入口
BSP/         板级GPIO、USART3 DMA、时间和外设后端
Drivers/     AT8236、Motor、Encoder、ICM42688、SSD1306、Speaker
Components/  PID、协议、按键、IMU估算、里程计和循迹算法
App/         远程状态机、协议消息、任务和故障管理
Config/      周期、限值、底盘参数和硬件绑定开关
Tests/       便携算法测试和协议黄金向量生成器
```

CubeMX生成文件只负责外设初始化；协议、状态机和控制逻辑位于独立模块。USART DMA缓冲位于链接脚本的`.dma_buffer`段，即`0x30000000`起始的D2 SRAM non-cacheable区域。

## FreeRTOS任务

| 任务 | 优先级 | 周期/触发 | 职责 |
|---|---:|---:|---|
| `FaultTask` | High | 事件 | 锁存故障并立即关闭电机 |
| `ControlTask` | AboveNormal | 10ms | 编码器、里程计、PID和PWM |
| `CommRxTask` | Normal | UART DMA通知 | 解帧、CRC和命令分发 |
| `SupervisorTask` | Normal | 10ms | 状态管理、按键和命令看门狗 |
| `ImuTask` | Normal | 5ms | ICM42688读取、校准和姿态估算 |
| `KeyTask` | BelowNormal | 10ms | K1/K2消抖及物理停止 |
| `DisplayTask` | BelowNormal | 100ms | OLED状态刷新 |
| `CommTxTask` | Low | 5ms | ACK、状态和传感器数据上报 |
| `HeartbeatTask` | Idle | 500ms | 翻转LED0 |

## 引脚

| 引脚 | 功能 | 备注 |
|---|---|---|
| PA1 | LED0 | 低电平有效，上电先输出高 |
| PE3 | K1 | 上拉输入，按下为低，本版不触发运动 |
| PC5 | K2 | 上拉输入，物理使能/立即停止/故障恢复 |
| PD8 | USART3_TX | 临时上位机控制串口 |
| PD9 | USART3_RX | 临时上位机控制串口 |
| PD5 | USART2_TX | 辅助串口1发送，115200 8N1，业务待绑定 |
| PD6 | USART2_RX | 辅助串口1接收，115200 8N1，业务待绑定 |
| PC10 | UART4_TX | 语音模块发送，9600 8N1，只发不收 |
| PC12 | UART5_TX | 辅助串口2发送，115200 8N1，业务待绑定 |
| PD2 | UART5_RX | 辅助串口2接收，115200 8N1，业务待绑定 |
| PA13/PA14 | SWD | 保留 |
| PH0/PH1 | 25MHz HSE 外部晶振 | 外部高速时钟，参与 PLL，保留 |
| PB6/PD12/PD13/PE2/PB2/PD11 | W25QXX | 保留且不复用 |
| PB8 | I2C1_SCL | SSD1306时钟，外接上拉到3.3V |
| PB9 | I2C1_SDA | SSD1306数据，外接上拉到3.3V |
| PE10 | ICM42688_INT1 | 推挽、高电平脉冲，EXTI上升沿 |
| PA4 | ICM42688_CS | 软件片选，低电平有效，上电默认高 |
| PA5 | SPI1_SCK | Mode 0时钟输出 |
| PA6 | SPI1_MISO | 连接ICM42688 SDO |
| PA7 | SPI1_MOSI | 连接ICM42688 SDI |
| PA8 | TIM1_CH1 | 左侧AT8236 IN1，20kHz PWM |
| PA9 | TIM1_CH2 | 左侧AT8236 IN2，20kHz PWM |
| PA10 | TIM1_CH3 | 右侧AT8236 IN1，20kHz PWM |
| PA11 | TIM1_CH4 | 右侧AT8236 IN2，20kHz PWM |
| PA15 | TIM2_CH1 | 左编码器A相，硬件x4计数 |
| PB3 | TIM2_CH2 | 左编码器B相，硬件x4计数 |
| PC6 | TIM3_CH1 | 右编码器A相，硬件x4计数 |
| PC7 | TIM3_CH2 | 右编码器B相，硬件x4计数 |

四路串口均为3.3V TTL电平，不得直接连接RS-232，也不得让5V TX直接驱动MCU的RX。USART3专用于ROS二进制协议；USART2和UART5仍为115200 8N1双向轮询辅助串口；UART4专用于语音模块，仅PC10发送，9600 8N1，不使用PC11接收。语音模块的播放帧和调用方式如下。

### UART4语音模块

调用`Speaker_Speak(ARRIVE_8)`即可请求播放第8首提示音。驱动发送6字节帧：

```text
AA 07 02 ID_H ID_L SUM8
```

其中`SUM8`为前5个字节求和的低8位。当前注册的音频枚举为`ARRIVE_1`～`ARRIVE_12`；越界编号、UART忙或HAL发送失败时函数返回`false`。语音模块连接为`PC10 -> 模块RX`，模块不向MCU回传数据。

SSD1306 的 SCL/SDA 必须各自通过约 2.2～4.7kΩ 电阻上拉到 3.3V；MCU 内部上拉只用于改善空闲状态，不能替代外部上拉。ICM42688 使用 3.3V 逻辑，SPI1 在初始化阶段约 1.875MHz，通过 WHO_AM_I 和配置回读后切换到约 7.5MHz。

两台电机各使用一片单通道AT8236。正输出对应`IN1=PWM、IN2=0`，负输出对应`IN1=0、IN2=PWM`；安全停止固定把四个输入清零，使H桥滑行并在芯片规定的延时后进入低功耗状态。AT8236没有独立EN脚，`VREF`和`ISEN`必须在功率板上按照目标峰值电流配置，不能悬空，也不由当前固件调节。电机电源、逻辑地和MCU地必须正确共地，功率回流不得经过MCU小信号地线。

编码器输入按3.3V逻辑设计，并启用了MCU内部上拉。如果编码器是开漏输出，应增加合适的外部上拉；如果模块输出5V，必须先确认输出结构并使用电平转换，不能默认直接连接。PA15/PB3与完整JTAG复用，但当前两线SWD只使用PA13/PA14，因此下载调试不受影响。

## 安全状态机

```text
BOOT -> DISABLED --K2短按--> READY --ARM_REQUEST--> ARMED
   ^                              ^                  |
   |                              |                  | K2短按/DISARM
   |                              +------------------+
   |                                                   |
   +----------------------FAULT <---超时/故障----------+
```

1. 上电后状态为`DISABLED`，电机关闭。
2. 操作者短按K2进入`READY`。
3. 上位机发送`HELLO_REQ`并取得`boot_id`。
4. 上位机在`READY`状态发送包含该`boot_id`的`ARM_REQUEST`，成功后进入`ARMED`。
5. 上位机以50Hz发送仅包含速度的`CMD_VEL`，即使目标速度为零也必须重发。
6. 250ms没有有效命令时立即关闭电机并锁存`FAULT_COMM_TIMEOUT`。
7. ARMED时按下K2会立即停止并回到`READY`；故障源消失后长按K2 1.2秒清故障，之后必须重新K2使能和ARM。

## 编译

工程使用CMake、Ninja和GNU Arm Embedded Toolchain：

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

若工作区由旧路径复制而来，旧`build/Debug`缓存会引用原路径。此时请使用新的构建目录，例如：

```powershell
cmake -S . -B build/Debug-ros -G Ninja `
  -DCMAKE_BUILD_TYPE=Debug `
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Debug-ros
```

构建成功后生成`h743_car.elf`、`.hex`和`.bin`。

## 便携测试

`Tests/test_algorithms.c`覆盖AT8236、PID、按键、循迹计算、UART帧解析、CRC8、远程状态机、差速里程计和IMU估算。示例：

```powershell
gcc -std=c11 -Wall -Wextra -Werror `
  -IApp/Inc -IComponents/Inc -IConfig -IDrivers/Inc `
  Tests/test_algorithms.c `
  Drivers/Src/at8236.c Drivers/Src/motor.c Drivers/Src/encoder.c `
  Components/Src/pid.c Components/Src/key_debounce.c `
  Components/Src/line_sensor.c Components/Src/uart_protocol.c `
  App/Src/remote_control.c Components/Src/odometry_estimator.c `
  Components/Src/imu_estimator.c -lm -o Tests/test_algorithms_ros.exe
./Tests/test_algorithms_ros.exe
```

验证 ICM42688/SSD1306 的初始化、寄存器转换、错误统计和刷新恢复：

```powershell
gcc -std=c11 -Wall -Wextra -Werror `
  -IDrivers/Inc `
  Tests/test_peripheral_drivers.c `
  Drivers/Src/icm42688.c Drivers/Src/ssd1306.c `
  -lm -o Tests/test_peripheral_drivers.exe
./Tests/test_peripheral_drivers.exe
```

生成并核对协议黄金帧：

```powershell
gcc -std=c11 -Wall -Wextra -Werror `
  -IComponents/Inc `
  Tests/protocol_vectors.c Components/Src/uart_protocol.c `
  -o Tests/protocol_vectors.exe
./Tests/protocol_vectors.exe
```

## 首次上电与调试

- 烧录前断开电机电源，确认PA8～PA11均为低电平；首次通电必须架空车轮。
- ICM42688和SSD1306后端已经启用；上电前必须按引脚表检查3.3V供电、共地、I2C上拉和SPI方向。
- 电机和编码器硬件后端已经启用，但机械参数仍为零，因此当前固件会拒绝ARM。
- 补齐编码器有效x4计数、减速比、轮径、轮距及方向，之后才能通过ARM配置检查。
- 先验证左右电机和编码器符号，再测试正`linear.x`前进及正`angular.z`左转。
- ICM42688上电后必须静止至少2秒；六轴IMU没有绝对航向，yaw会漂移。
- `IMU_DEBUG`中的加速度二次积分只用于观察算法，不能用作ROS导航位置。

## 已知限制

- RK3588侧ROS 2串口桥接节点不在本仓库中，需要按照`UART_PROTOCOL.md`实现。
- 电机、编码器、IMU和OLED均已按本文档分配；若PCB网络不同，必须同步修改`.ioc`、HAL MSP和BSP绑定。
- 机械参数为零时不会验收距离、速度和转角精度。
- AT8236当前按不带`nFAULT`的型号实现；如果实物为AT8236N，应另行分配故障输入并增加外部上拉。
- 第一版不使用IWDG。
- 8路循迹和UID读卡器当前不参与运行；UART4语音模块可由`Speaker_Speak()`调用。
