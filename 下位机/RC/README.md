# 侦查机器人下位机

> 当前工作区恢复正常闭环模式：配置有效时上电直接进入 ARMED，目标速度仍为零；收到速度命令后才允许输出。A组为左轮（PA10/PA11），B组为右轮（PA8/PA9）。

当前版本：`v1.2.22`

最新工作区更新：2026-09-20，UART2 ROS链路、实车控制及电脑键盘/语音测试工具，详见 [更新记录](CHANGELOG.md)。版本字符串沿用v1.2.22，本次更新由Git提交标识。

本项目用于2026年中国机器人大赛 RoboCup 机器人世界杯中国赛“公共安全赛项·侦查机器人”，仓库负责基于 STM32H743VIT6 的运动控制、底层安全、姿态采集和上位机通信。

上位机使用RK3588并运行Ubuntu 22.04与ROS 2 Humble，负责视觉感知、任务决策、导航和道路/嫌疑人/物体/涵洞/障碍物识别。下位机不运行ROS或micro-ROS，而是通过稳定的二进制UART协议接收车体速度并回传里程计、IMU和诊断状态。

完整串口协议见 [UART_PROTOCOL.md](UART_PROTOCOL.md)，各消息的逐字段说明见 [UART_MESSAGES.md](UART_MESSAGES.md)。当前引脚和外设连接审计见 [PINOUT_AUDIT.md](PINOUT_AUDIT.md)。
当前待实测、待填写和整车验收项目见 [DEBUG_VALIDATION_CHECKLIST.md](DEBUG_VALIDATION_CHECKLIST.md)。

## 当前状态

| 功能 | 状态 | 说明 |
|---|---|---|
| 系统高速时钟 | 已实现 | PH0/PH1连接25MHz HSE，经PLL产生480MHz SYSCLK |
| FreeRTOS任务与heartbeat | 已实现 | PA1低电平点亮，每500ms翻转 |
| USART3辅助串口 | 当前未使用 | PD8 TX、PD9 RX，保留初始化 |
| USART2 ROS二进制通信 | 已实现 | Link/COM9，PD5 TX、PD6 RX、921600 8N1、中断收发 |
| UART4语音模块 | 已实现 | PC10 TX、9600 8N1、单向发送，`Speaker_Speak()` |
| UART5调试串口 | RFID调试输出已启用 | PC12 TX、PD2 RX、921600 8N1；每500ms输出卡片状态 |
| UART8读卡器串口 | RFID状态机已绑定 | PE1 TX、PE0 RX、115200 8N1；中断接收、寻卡、认证和Block 1读取 |
| 帧头/CRC8二进制协议 | 已实现 | `55 AA + 类型 + 长度 + Payload + CRC8` |
| 远程动作状态机 | 已实现 | 上电校准后接受WASD动作、STOP和K2急停 |
| 双轮PID与AT8236驱动 | 已绑定 | 两片单通道AT8236；TIM1四路20kHz PWM，PA8～PA11 |
| 编码器与融合里程计 | 已绑定 | TIM2：PA15/PB3；TIM3：PC6/PC7；机械参数仍待标定 |
| ICM42688及姿态估算 | 已绑定 | SPI1：PA5/PA6/PA7，CS=PA4，INT1=PE10 |
| SSD1306状态显示 | 已绑定 | I2C1：PB8/PB9，7位地址0x3C，目标400kHz |
| 8路ADC循迹 | 运行时停用 | 源码保留，不创建LineTask、不启动ADC DMA |
| 喇叭/语音模块 | 已实现 | UART4：PC10 TX，9600 8N1；播放接口为`Speaker_Speak()` |
| UID读卡器 | 已实现 | UART8接入TypeA读卡器，自动寻卡、认证、读取Sector 0 / Block 1，并通过UART5输出状态 |

电机、编码器和底盘机械参数是否满足运行要求不再通过`HELLO_INFO`单独报告；上位机必须以`ARM_REQUEST`返回的ACK结果判断是否允许ARM。配置无效时，MCU返回`ACK_DENIED_CONFIG`并保持电机关闭，这是预期的安全行为。

远程控制状态为`DISABLED`、`READY`、`ARMED`和`FAULT`四态。配置有效时正常上电默认`ARMED`，目标速度为零；`ARM_REQUEST`在此状态幂等成功。ARMED状态下K2短按或串口`DISARM`回到`READY`。K2不再承担上电解锁。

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
- READY/ARMED状态、K2运行中急停和显式故障处理提供运行保护。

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
BSP/         板级GPIO、USART2 ROS中断收发、时间和外设后端
Drivers/     AT8236、Motor、Encoder、ICM42688、SSD1306、Speaker
Components/  PID、协议、按键、IMU估算、里程计和循迹算法
App/         远程状态机、协议消息、任务和故障管理
Config/      周期、限值、底盘参数和硬件绑定开关
Tests/       便携算法测试和协议黄金向量生成器
```

CubeMX生成文件只负责外设初始化；协议、状态机和控制逻辑位于独立模块。ROS链路使用USART2中断收发及静态环形缓冲；RFID任务只通过UART8完成读卡器通信，不依赖调试串口。

## FreeRTOS任务

| 任务 | 优先级 | 周期/触发 | 职责 |
|---|---:|---:|---|
| `FaultTask` | High | 事件 | 锁存故障并立即关闭电机 |
| `ControlTask` | AboveNormal | 10ms | 编码器、里程计、PID和PWM |
| `CommRxTask` | Normal | UART DMA通知 | 解帧、CRC和命令分发 |
| `SupervisorTask` | Normal | 10ms | 状态管理和按键 |
| `ImuTask` | Normal | 5ms | ICM42688读取、校准和姿态估算 |
| `KeyTask` | BelowNormal | 10ms | K1/K2消抖及物理停止 |
| `DisplayTask` | BelowNormal | 100ms | OLED状态刷新 |
| `CommTxTask` | Low | 5ms | ACK、状态和传感器数据上报 |
| `RfidTask` | BelowNormal | 5ms | UART8读卡器收发、寻卡、认证、Block 1读取、数据解码和状态缓存 |
| `HeartbeatTask` | Idle | 500ms | 翻转LED0 |

## 引脚

| 引脚 | 功能 | 备注 |
|---|---|---|
| PA1 | LED0 | 低电平有效，上电先输出高 |
| PE3 | K1 | 上拉输入，按下为低，本版不触发运动 |
| PC5 | K2 | 上拉输入，运行中立即停止/故障恢复 |
| PD8 | USART3_TX | 保留初始化，当前未使用 |
| PD9 | USART3_RX | 保留初始化，当前未使用 |
| PD5 | USART2_TX | ROS遥测发送，经现有Link，921600 8N1 |
| PD6 | USART2_RX | ROS命令接收，经现有Link，921600 8N1 |
| PC10 | UART4_TX | 语音模块发送，9600 8N1，只发不收 |
| PC12 | UART5_TX | RFID调试文本输出，921600 8N1 |
| PD2 | UART5_RX | 调试串口RX保留，当前不接收命令 |
| PE1 | UART8_TX | RFID读卡器发送，115200 8N1 |
| PE0 | UART8_RX | RFID读卡器接收，115200 8N1 |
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
| PA8 | TIM1_CH1 | 右侧(B组)AT8236 IN1，20kHz PWM |
| PA9 | TIM1_CH2 | 右侧(B组)AT8236 IN2，20kHz PWM |
| PA10 | TIM1_CH3 | 左侧(A组)AT8236 IN1，20kHz PWM |
| PA11 | TIM1_CH4 | 左侧(A组)AT8236 IN2，20kHz PWM |
| PA15 | TIM2_CH1 | 左编码器A相，硬件x4计数 |
| PB3 | TIM2_CH2 | 左编码器B相，硬件x4计数 |
| PC6 | TIM3_CH1 | 右编码器A相，硬件x4计数 |
| PC7 | TIM3_CH2 | 右编码器B相，硬件x4计数 |

串口均为3.3V TTL电平，不得直接连接RS-232，也不得让5V TX直接驱动MCU的RX。USART2专用于ROS二进制协议，921600 8N1；USART3只保留初始化；UART5输出RFID调试文本，921600 8N1；UART8为115200 8N1读卡器串口；UART4专用于语音模块，仅PC10发送，9600 8N1，不使用PC11接收。语音模块的播放帧和调用方式如下。

### UART4语音模块

调用`Speaker_Speak(ARRIVE_8)`即可请求播放第8首提示音。驱动发送6字节帧：

```text
AA 07 02 ID_H ID_L SUM8
```

其中`SUM8`为前5个字节求和的低8位。当前注册的音频枚举为`ARRIVE_1`～`ARRIVE_12`；越界编号、UART忙或HAL发送失败时函数返回`false`。语音模块连接为`PC10 -> 模块RX`，模块不向MCU回传数据。

### RFID读卡器

RFID读卡器通过UART8连接，参数为115200、8N1、无硬件流控：`PE1`为MCU TX，连接读卡器RX；`PE0`为MCU RX，连接读卡器TX。读卡任务上电自动启动，按“寻卡 → 认证 → 读取Sector 0 / Block 1”的顺序轮询TypeA卡片。为避免当前模块执行`HALT`后无法被下一轮`0x26`寻卡稳定发现，自动流程不发送HALT。

`rfid_retest`分支通过UART5输出调试文本，格式参考`e7fc755`。电脑USB-TTL的RX连接`PC12`并共地，串口设为`921600 8N1`；仅查看输出不需要连接`PD2`。启动打印`RFID READY`，之后每500ms打印一行：

```text
NO CARD
CARD UID=00:01:02:03 DATA=12
CARD UID=00:01:02:03 DATA=WAIT
```

`NO CARD`表示当前缓存无卡，不等同于确认读卡器链路正常；`DATA`为Block 1首字节解码的卡号，`WAIT`表示已寻到UID但尚无有效块数据。UART8接收启动失败会打印`NO DATA`。调试仅发送ASCII文本，不接受电脑控制命令，不改变UART8的读卡流程。

其他任务如需读取卡号，包含`rfid_task.h`后调用：

```c
uint8_t card_number;
if (RfidTask_GetLastCard(&card_number)) {
    /* 当前有卡，card_number为Block 1第一个字节解析出的卡号。 */
}
```

接口返回值表示当前是否有卡，输出参数返回卡号；UID、ATQA和SAK等底层字段不对上层开放。

SSD1306 的 SCL/SDA 必须各自通过约 2.2～4.7kΩ 电阻上拉到 3.3V；MCU 内部上拉只用于改善空闲状态，不能替代外部上拉。ICM42688 使用 3.3V 逻辑，SPI1 在初始化阶段约 1.875MHz，通过 WHO_AM_I 和配置回读后切换到约 7.5MHz。

两台电机各使用一片单通道AT8236。正输出对应`IN1=PWM、IN2=0`，负输出对应`IN1=0、IN2=PWM`；安全停止固定把四个输入清零，使H桥滑行并在芯片规定的延时后进入低功耗状态。AT8236没有独立EN脚，`VREF`和`ISEN`必须在功率板上按照目标峰值电流配置，不能悬空，也不由当前固件调节。电机电源、逻辑地和MCU地必须正确共地，功率回流不得经过MCU小信号地线。

编码器输入按3.3V逻辑设计，并启用了MCU内部上拉。如果编码器是开漏输出，应增加合适的外部上拉；如果模块输出5V，必须先确认输出结构并使用电平转换，不能默认直接连接。PA15/PB3与完整JTAG复用，但当前两线SWD只使用PA13/PA14，因此下载调试不受影响。

## 安全状态机

```text
BOOT -> ARMED --DISARM/K2--> READY
   ^                              ^                  |
   |                              |                  | K2短按/DISARM
   |                              +------------------+
   |                                                   |
   +----------------------FAULT <---超时/故障----------+
```

1. 配置有效时上电后状态为`ARMED`，目标速度为零，电机不会自动转动。
2. 上位机发送`HELLO_REQ`并取得`boot_id`。
3. 上位机发送包含该`boot_id`的`ARM_REQUEST`；上电已`ARMED`时该请求幂等成功，`READY`时重新进入`ARMED`。
5. 上位机以50Hz发送仅包含速度的`CMD_VEL`，即使目标速度为零也必须重发。
6. 接收到合法`CMD_VEL`后持续使用最新目标速度；不会因命令间隔自动触发通信超时故障。
7. ARMED时按下K2会立即停止并回到`READY`；故障源消失后长按K2 1.2秒清故障，恢复到`READY`后只需重新ARM。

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

## 电脑键盘控制（复用蓝牙链路）

仓库内的 `Tools/ros_keyboard_control.py` 是一个轻量键盘上位机，使用与 ROS 上位机相同的二进制协议，经现有 COM9 → Link → USART2（PD5/PD6）连接小车。必须烧录 UART2 ROS 版本固件；原 ASCII 调参任务已停用，源码保留。它会自动完成 `HELLO_REQ`、`ARM_REQUEST`，并显示 ACK、里程计、IMU 和系统状态。

```powershell
python Tools/ros_keyboard_control.py
```

窗口中的“Link串口 / UART2”默认选择 `COM9`，复用原先实车调参链路。`COM3` 对应其他蓝牙设备，`COM4` 是本机蓝牙监听口，均不是这条小车链路。若 Link 的端口号变化，在窗口选择或运行：

```powershell
python Tools/ros_keyboard_control.py --port COMx
```

按键为：`W/S` 前进/后退、`A/D` 持续左/右转，按一下发送一次，松键不停，模拟香橙派状态设定；`J/L` 单次左/右转90°，结果区显示完成或中断。空格停车；`R` 重连并ARM；`Esc/Q` 停车、DISARM并退出。退出或失焦会主动发送停车命令。固件动作本身发一次即可保持，不依赖按键或周期刷新。注意：蓝牙断线或进程崩溃时不能保证停车，下位机没有通信超时停车，现场须能断开电机电源。

香橙派使用同一协议，参见 [ORANGEPI_CONTROL.md](ORANGEPI_CONTROL.md)；无窗口协议模块为 `Tools/ros_protocol.py`。新增持续转向action=5/6，有限动作完成/中断回报为0x94，命令格式保持兼容。

协议封包自检：

```powershell
python Tools/ros_keyboard_control.py --self-test
```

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

验证RFID任务的调试输出、4/7/10字节UID、卡号、认证失败、卡片移除和计时回绕（模拟串口，不需要硬件）：

```powershell
New-Item -ItemType Directory -Force build | Out-Null
gcc -std=c11 -Wall -Wextra -Werror `
  -IApp/Inc -IBSP/Inc -IComponents/Inc -IDrivers/CMSIS/RTOS2/Include `
  Tests/test_rfid_debug.c App/Src/rfid_task.c Components/Src/rfid_protocol.c `
  -o build/test_rfid_debug.exe
./build/test_rfid_debug.exe
```

## 首次上电与调试

- 烧录前断开电机电源，确认PA8～PA11均为低电平；首次通电必须架空车轮。
- ICM42688和SSD1306后端已经启用；上电前必须按引脚表检查3.3V供电、共地、I2C上拉和SPI方向。
- 电机和编码器硬件后端已经启用，但机械参数仍为零，因此当前固件会拒绝ARM。
- 补齐编码器有效x4计数、减速比、轮径、轮距及方向，之后才能通过ARM配置检查。
- 先验证左右电机和编码器符号，再测试正`linear.x`前进及正`angular.z`左转。
- ICM42688上电后必须静止至少2秒；六轴IMU没有绝对航向，yaw会漂移。
- 上电静止校准方向记为 `0°`；完成的左/右转按 `±90°` 更新当前方向档位。15/20 cm 等有限前进锁该方向档位，实时 yaw 只用于反馈纠偏，不在动作开始时重新设定目标。
- `IMU_DEBUG`中的加速度二次积分只用于观察算法，不能用作ROS导航位置。

## 已知限制

- RK3588侧ROS 2串口桥接节点不在本仓库中，需要按照`UART_PROTOCOL.md`实现。
- RFID已完成UART8底层驱动、读卡器协议解析、TypeA UID解码、Sector 0 / Block 1认证读取及任务状态机；状态机包含超时重试、错误退避、卡在场和卡移除处理。
- RFID任务通过UART5每500ms输出调试文本；其他任务仍通过`RfidTask_GetLastCard()`读取当前卡片状态和卡号。
- 电机、编码器、IMU和OLED均已按本文档分配；若PCB网络不同，必须同步修改`.ioc`、HAL MSP和BSP绑定。
- 机械参数为零时不会验收距离、速度和转角精度。
- AT8236当前按不带`nFAULT`的型号实现；如果实物为AT8236N，应另行分配故障输入并增加外部上拉。
- 第一版不使用IWDG。
- 8路循迹当前不参与运行；RFID读卡器任务已自动启动，UART4语音模块可由`Speaker_Speak()`调用，但读卡状态到语音播报的业务联动尚未接入。
