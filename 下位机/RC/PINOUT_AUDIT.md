# STM32H743VIT6 当前引脚与连接审计

本文档记录当前工程中已经出现在 `.ioc`、CubeMX 生成代码或板级代码中的引脚，以及尚未绑定的外设接口。文档版本为 **v1.2.22**。

审计依据：`h743_car.ioc`、`Core/Inc/main.h`、`Core/Src/gpio.c`、`Core/Src/stm32h7xx_hal_msp.c`、`Core/Src/main.c`、`BSP/Src/peripherals_bsp.c` 和 `Config/car_config.h`。

当前没有完整原理图和连接器定义，因此本文档只能确认软件配置和预期连接方向，不能替代原理图、PCB 走线和实物测量。

2026-09-24 更新：ROS主链路已迁到 USART2 PD5/PD6，经现有 Link / COM9；ASCII调参停用，USART3不参与当前RFID业务。下文旧DMA分配仍保留初始化。

2026-10-08 更新：`rfid_retest`分支按实际接线将读卡链路迁到UART8（PE1 TX、PE0 RX、115200 8N1），UART5保留为调试串口（PC12 TX、PD2 RX、921600 8N1）；实机验证后已移除RFID调试文本和专用调试BSP，UART5、USART3只保留初始化。

## 1. 当前已分配引脚

| MCU 引脚 | 软件功能 | 当前模式 | 上下拉/速度 | 有效电平或方向 | 连接方向/说明 | 状态 |
|---|---|---|---|---|---|---|
| `PA1` | `LED0` | 推挽输出 | 无上下拉，低速 | 低电平点亮；初始化先输出高 | 板载 LED 节点；若为灌电流接法，通常为 `3.3V -> 电阻 -> LED -> PA1` | 已实现 |
| `PE3` | `K1` | GPIO 输入 | 内部上拉 | 按下为低 | 推荐按键一端接 PE3，另一端接 GND | 已实现 |
| `PC5` | `K2` | GPIO 输入 | 内部上拉 | 按下为低 | 推荐按键一端接 PC5，另一端接 GND；用于远程使能、停止和故障恢复 | 已实现 |
| `PD8` | `USART3_TX` | 复用推挽，`AF7` | 无上下拉，极高速度 | MCU 输出 | 保留初始化，当前未使用 | 保留 |
| `PD9` | `USART3_RX` | 复用推挽，`AF7` | 上拉，极高速度 | MCU 输入 | 保留初始化，不接收调试命令 | 保留 |
| `PD5` | `USART2_TX` | 复用推挽，`AF7` | 无上下拉，极高速度 | MCU 输出 | ROS二进制遥测 TX，经Link，921600 8N1 | 已实现 |
| `PD6` | `USART2_RX` | 复用推挽，`AF7` | 无上下拉，极高速度 | MCU 输入 | ROS二进制命令 RX，经Link，921600 8N1 | 已实现 |
| `PC10` | `UART4_TX` | 复用推挽，`AF8` | 无上下拉，极高速度 | MCU 输出 | 语音模块 RX；9600 8N1，单向发送 | 已实现 |
| `PC12` | `UART5_TX` | 复用推挽，`AF8` | 无上下拉，极高速度 | MCU 输出 | 调试串口保留，921600 8N1，当前不发送文本 | 保留 |
| `PD2` | `UART5_RX` | 复用推挽，`AF8` | 上拉，极高速度 | MCU 输入 | 保留初始化，不接收调试命令 | 保留 |
| `PE1` | `UART8_TX` | 复用推挽，`AF8` | 无上下拉，极高速度 | MCU 输出 | 连接RFID读卡器RX，115200 8N1 | 已实现 |
| `PE0` | `UART8_RX` | 复用推挽，`AF8` | 无上下拉，极高速度 | MCU 输入 | 连接RFID读卡器TX，115200 8N1 | 已实现 |
| `PA13` | `SWDIO` | SWD 专用复用 | 由调试器管理 | 双向调试数据 | 连接 ST-LINK/J-LINK SWDIO | 保留 |
| `PA14` | `SWCLK` | SWD 专用复用 | 由调试器管理 | 调试时钟输入 | 连接 ST-LINK/J-LINK SWCLK | 保留 |
| `PH0` | `RCC_OSC_IN` | HSE 外部晶振输入 | 由 RCC 管理 | 晶振输入 | 25 MHz 外部晶振 OSC_IN 端 | 已统一为 HSE |
| `PH1` | `RCC_OSC_OUT` | HSE 外部晶振输出 | 由 RCC 管理 | 晶振输出 | 25 MHz 外部晶振 OSC_OUT 端 | 已统一为 HSE |
| `PB8` | `I2C1_SCL` | 复用开漏，`AF4` | 内部上拉、极高速度 | MCU时钟输出 | SSD1306 SCL；必须外接上拉到3.3V | 已实现 |
| `PB9` | `I2C1_SDA` | 复用开漏，`AF4` | 内部上拉、极高速度 | 双向数据 | SSD1306 SDA；必须外接上拉到3.3V | 已实现 |
| `PE10` | `IMU_INT1` | EXTI上升沿输入 | 无上下拉 | 高电平脉冲有效 | ICM42688 INT1数据就绪 | 已实现 |
| `PA4` | `IMU_CS` | 推挽输出 | 无上下拉、高速 | 低电平有效；初始化先输出高 | ICM42688 nCS；使用软件片选 | 已实现 |
| `PA5` | `SPI1_SCK` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU时钟输出 | ICM42688 SCLK | 已实现 |
| `PA6` | `SPI1_MISO` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU数据输入 | ICM42688 SDO | 已实现 |
| `PA7` | `SPI1_MOSI` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU数据输出 | ICM42688 SDI | 已实现 |
| `PA8` | `MOTOR_RIGHT_IN1` | `TIM1_CH1`，`AF1` PWM | 下拉、高速 | MCU输出，20kHz | 右侧(B组)AT8236 IN1 | 已实现 |
| `PA9` | `MOTOR_RIGHT_IN2` | `TIM1_CH2`，`AF1` PWM | 下拉、高速 | MCU输出，20kHz | 右侧(B组)AT8236 IN2 | 已实现 |
| `PA10` | `MOTOR_LEFT_IN1` | `TIM1_CH3`，`AF1` PWM | 下拉、高速 | MCU输出，20kHz | 左侧(A组)AT8236 IN1 | 已实现 |
| `PA11` | `MOTOR_LEFT_IN2` | `TIM1_CH4`，`AF1` PWM | 下拉、高速 | MCU输出，20kHz | 左侧(A组)AT8236 IN2 | 已实现 |
| `PA15` | `ENC_LEFT_A` | `TIM2_CH1`，`AF1` | 内部上拉、高速 | MCU输入 | 左编码器A相 | 已实现 |
| `PB3` | `ENC_LEFT_B` | `TIM2_CH2`，`AF1` | 内部上拉、高速 | MCU输入 | 左编码器B相 | 已实现 |
| `PC6` | `ENC_RIGHT_A` | `TIM3_CH1`，`AF2` | 内部上拉、高速 | MCU输入 | 右编码器A相 | 已实现 |
| `PC7` | `ENC_RIGHT_B` | `TIM3_CH2`，`AF2` | 内部上拉、高速 | MCU输入 | 右编码器B相 | 已实现 |
| `PB2` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |
| `PB6` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |
| `PD11` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |
| `PD12` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |
| `PD13` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |
| `PE2` | `RESERVED_W25QXX` | GPIO 输入 | 无上下拉 | 高阻输入 | W25QXX 六根保留信号之一，具体信号待原理图确认 | 保留，不使用 |

## 2. 已实现 GPIO 的连接要求

### 2.1 PA1 / LED0

- CubeMX 标签为 `LED0`，初始化时先写入高电平，再配置为推挽输出。
- `Board_LedSet(true)` 输出低电平，`Board_LedToggle()` 翻转电平。
- 低电平有效意味着 LED 的实际阳极、阴极和限流电阻方向必须以原理图为准；软件只保证有效逻辑，不保证 PCB 接法。
- 上电后 PA1 应保持高电平，避免复位阶段误亮。

### 2.2 PE3 / K1

- 内部上拉输入，读到 `GPIO_PIN_RESET` 时判定按下。
- `KeyTask` 对 K1 进行消抖并产生事件；当前远程状态机主要使用 K2，K1 不应被接入电机急停链路。
- 推荐使用常开按键，按下时将 PE3 拉到 GND。

### 2.3 PC5 / K2

- 内部上拉输入，读到 `GPIO_PIN_RESET` 时判定按下。
- K2 是远程控制的物理安全入口：参与 READY/ARMED 状态切换、运行中停止和故障恢复。
- 推荐使用常开按键，按下时将 PC5 拉到 GND。
- 释放状态必须稳定为高电平；若长线导致抖动，应增加合适的外部上拉或滤波，但不能改变低电平有效约定。

### 2.4 PD8/PD9 / USART3

| 信号 | MCU 引脚 | 连接到上位机 | 说明 |
|---|---|---|---|
| TX | `PD8` | Host RX | MCU 发送 |
| RX | `PD9` | Host TX | MCU 接收 |
| GND | — | Host GND | 必须共地 |

当前串口配置：`921600 baud`、`8N1`、无硬件流控、3.3 V TTL。USART3及其DMA只保留初始化，未启动业务传输；RFID不再输出串口调试文本。

连接注意事项：

1. TX/RX 必须交叉连接：`PD8 -> Host RX`、`PD9 <- Host TX`。
2. USB-UART 转换器必须支持 3.3 V 逻辑电平。
3. 不得将 RS-232 电平直接接入 PD8/PD9。
4. 不得让 5 V TTL TX 直接驱动 PD9。
5. 该 UART 当前不输出RFID状态文本；如后续重新分配用途，应单独定义接口和数据格式。

### 2.4.1 PD5/PD6、PC10、PC12/PD2、PE1/PE0 / 业务串口

| 端口 | TX | RX | 参数 | 当前使用方式 |
|---|---|---|---|---|
| USART2 | `PD5` | `PD6` | 921600、8N1、无流控 | `huart2`，PID调参与轮速遥测 |
| UART4 | `PC10` | — | 9600、8N1、无流控 | `huart4`，只发送语音播放帧，`Speaker_Speak()`调用 |
| UART5 | `PC12` | `PD2` | 921600、8N1、无流控 | `huart5`，预留调试串口，当前无业务收发 |
| UART8 | `PE1` | `PE0` | 115200、8N1、无流控 | `huart8`，RFID读卡器中断接收和阻塞发送 |

USART2、UART5和UART8使用独立外设；USART2由ROS任务收发二进制协议并上报`RFID_CARD`，UART8由RFID任务完成中断接收、寻卡、认证和Block 1读取，UART5仅保留初始化。RFID任务上电自动启动，读卡成功后不发送HALT，以保持当前模块的连续寻卡稳定性。UART4只初始化PC10 TX，PC11不再复用；语音帧由`Drivers/Src/speaker.c`通过HAL阻塞发送。USART2/UART8连接要求为3.3V TTL、TX/RX交叉、GND共地；UART4连接为`PC10 -> 语音模块RX`并共地，禁止RS-232电平和5V输入。

语音帧固定为`AA 07 02 ID_H ID_L SUM8`，总长6字节；`SUM8`为前5字节求和的低8位。当前`Audioname_t`允许1～32号音频：`ARRIVE_1`～`ARRIVE_12`为巡逻点到达提示，`SUSPECT_1`～`SUSPECT_10`对应13～22号，`ITEM_1`～`ITEM_10`对应23～32号，非法编号不会发送。

### 2.5 PB8/PB9 / SSD1306 I²C1

| SSD1306信号 | MCU引脚 | 连接要求 |
|---|---|---|
| `SCL` | `PB8` | 通过约2.2～4.7kΩ上拉到3.3V |
| `SDA` | `PB9` | 通过约2.2～4.7kΩ上拉到3.3V |
| `VCC` | — | 按模块规格接3.3V；不得让MCU引脚承受5V |
| `GND` | — | 与MCU共地 |

软件使用I2C1、7位地址`0x3C`和Fast-mode目标速率400kHz。HAL发送时会把7位地址左移一位，文档和驱动接口始终使用`0x3C`，不能把`0x78`写入配置。当前`TIMINGR=0x30B2192A`基于120MHz I2C1内核时钟；首次上板应使用示波器确认SCL周期、高低电平时间和上升沿。

MCU内部上拉阻值较大，只能改善复位或空闲状态，不能替代外部I²C上拉。如果模块已经自带上拉，应测量等效阻值，避免并联后阻值过小。

### 2.6 PA4～PA7、PE10 / ICM42688 SPI1

| ICM42688信号 | MCU引脚 | 方向/要求 |
|---|---|---|
| `INT1` | `PE10` | IMU→MCU，推挽、高电平、100µs数据就绪脉冲 |
| `nCS` | `PA4` | MCU→IMU，软件GPIO片选，低电平有效，上电和空闲保持高 |
| `SCLK` | `PA5` | MCU→IMU，SPI1，SPI Mode 0 |
| `SDO/MISO` | `PA6` | IMU→MCU，SPI1 MISO |
| `SDI/MOSI` | `PA7` | MCU→IMU，SPI1 MOSI |
| `VDD/VDDIO` | — | 按模块规格接3.3V并就近去耦 |
| `GND` | — | 与MCU共地 |

SPI1内核时钟为480MHz。初始化、软复位和`WHO_AM_I`阶段使用`/256`，约1.875MHz；身份和配置回读成功后切换为`/64`，约7.5MHz，低于ICM42688允许的24MHz SPI上限。驱动验证`WHO_AM_I=0x47`，配置加速度计±4g、陀螺仪±2000°/s和200Hz ODR。

INT1使用EXTI15_10中断，优先级为6，只在线程标志中通知`ImuTask`。任务执行SPI读取、单位换算和姿态估算；中断中不执行浮点计算。若INT1暂时丢失，任务以10ms有限等待进行兜底读取；持续通信失败后自动重新初始化，并让里程计退化为纯编码器模式。

### 2.7 PA8～PA11 / 两片AT8236

AT8236是单通道H桥，一台电机使用一片芯片。本车左右后轮需要两片，连接如下：

| MCU引脚 | TIM通道 | 驱动连接 | 逻辑作用 |
|---|---|---|---|
| `PA8` | `TIM1_CH1` | 右(B组)AT8236 `IN1` | 右轮正向PWM |
| `PA9` | `TIM1_CH2` | 右(B组)AT8236 `IN2` | 右轮反向PWM |
| `PA10` | `TIM1_CH3` | 左(A组)AT8236 `IN1` | 左轮正向PWM |
| `PA11` | `TIM1_CH4` | 左(A组)AT8236 `IN2` | 左轮反向PWM |

TIM1由240MHz定时器时钟驱动，`PSC=0`、`ARR=11999`，四路输出频率均为20kHz。四个通道共用一个计数器并启用比较值预装载，左右驱动的新占空比会在定时器更新边界生效。软件千分比`0～1000`映射到`CCR=0～12000`。

驱动真值约定：

| 目标 | IN1 | IN2 | 含义 |
|---|---:|---:|---|
| 正转 | PWM | 0 | 电流方向OUT1→OUT2 |
| 反转 | 0 | PWM | 电流方向OUT2→OUT1 |
| 安全停止 | 0 | 0 | 滑行，随后进入低功耗状态 |
| 可选制动 | 1 | 1 | 短刹车；当前安全停止路径不使用 |

AT8236本体没有独立使能输入。`VREF`用于设置峰值电流，`ISEN`连接检流电阻；二者属于功率板设计，不能悬空，也不能直接照搬软件引脚。VM、OUT1/OUT2、功率地、去耦、电流采样和散热裸焊盘必须按所用AT8236数据手册及电机额定电流设计。当前软件按普通AT8236实现；AT8236N的4脚是开漏`nFAULT`而不是`VREF`，若实物使用N版本，需要新增故障GPIO和外部上拉。

### 2.8 PA15/PB3、PC6/PC7 / 正交编码器

| 车轮 | A相 | B相 | 定时器 | 计数宽度 |
|---|---|---|---|---:|
| 左轮 | `PA15/TIM2_CH1` | `PB3/TIM2_CH2` | TIM2 Encoder TI12 | 32位 |
| 右轮 | `PC6/TIM3_CH1` | `PC7/TIM3_CH2` | TIM3 Encoder TI12 | 16位，软件扩展到32位 |

两个定时器都使用TI12正交模式，对A/B两相的双边沿进行x4计数。输入滤波设置为`0xF`，用于抑制电机PWM产生的窄毛刺。右侧TIM3每10ms读取一次，以16位模减法扩展计数；因此每个控制周期的真实变化量必须小于32768个x4计数，这对应约3.28M count/s的上限。

编码器接口按3.3V数字电平处理，A/B相不得悬空。内部上拉只适合短线和低速验证：开漏编码器应配置外部上拉，5V推挽输出应进行电平转换。编码器地与MCU地必须共地，长线建议使用双绞、屏蔽或差分接收，并让编码器线远离电机输出和大电流回路。

`ChassisConfig.encoder_ppr`表示电机轴旋转一圈时TIM实际得到的x4总计数，而不是未经乘4的单路脉冲数；`gear_ratio`再将其换算到车轮轴。左右相序或机械安装导致的方向差异通过`left_direction/right_direction`设为`+1`或`-1`修正。参数仍为零时，固件会拒绝ARM。

PA15和PB3也属于完整JTAG信号，但当前调试模式是两线SWD，只占PA13/PA14，因此仍可正常下载和调试；不要把工程切换成完整JTAG。

## 3. W25QXX 保留引脚

永久保留的六个引脚为：

```text
PB2、PB6、PD11、PD12、PD13、PE2
```

`.ioc` 中六个引脚均标记为 `RESERVED_W25QXX` 并锁定；当前 `MX_GPIO_Init()` 将它们设置为 `GPIO_MODE_INPUT + GPIO_NOPULL`。本版本不实现 W25QXX 驱动，也没有确认它们分别对应 CS、CLK、IO0、IO1、IO2、IO3 中的哪一根。

拿到原理图后必须逐根确认：

1. 六根 MCU 引脚与 Flash 的 CS、CLK、IO0～IO3 对应关系；
2. CS 的无效电平，通常为高电平；
3. 上电期间 CS 是否有外部上拉，避免 Flash 误响应；
4. 后续不得把这些引脚重新分配给 OLED、IMU、电机、编码器或 ADC。

当前软件不会主动驱动 CS。如果 W25QXX 已经焊接且 CS 没有硬件上拉，存在上电误响应风险。

## 4. 时钟、调试和 DMA 资源

### 4.1 PH0/PH1 与 25 MHz HSE

原理图确认 PH0/PH1 外接 25 MHz 晶振，当前 `.ioc` 和 `Core/Src/main.c` 已统一使用 HSE：

```text
PH0 -> RCC_OSC_IN
PH1 -> RCC_OSC_OUT
```

当前 `SystemClock_Config()` 的关键配置为：

```text
RCC_OSCILLATORTYPE_HSE
RCC_HSE_ON
RCC_PLLSOURCE_HSE
PLLM = 5
PLLN = 192
PLLP = 2
```

PLL 输入范围设置为 `RCC_PLL1VCIRANGE_2`（4～8 MHz），因为分频后的 PLL 输入为 `25 MHz / 5 = 5 MHz`。计算关系为 `25 MHz / 5 × 192 / 2 = 480 MHz`。因此系统时钟由 25 MHz 外部晶振经 PLL 产生 480 MHz，`HSE_VALUE` 也已在 HAL 和 CMSIS 系统文件中定义为 25 MHz。

该配置适用于两引脚无源晶体接法（HSE crystal）。如果实际器件是带时钟输出的有源振荡器模块，应改用 `RCC_HSE_BYPASS`，并重新核对 PH1 的连接方式；目前按原理图中的外部晶振处理。

### 4.2 PA13/PA14

PA13 和 PA14 保留给 SWD，不得分配给 PWM、编码器、SPI、I²C、ADC、按键或 LED。

### 4.3 不占用外部 GPIO 的资源

- TIM6 用作 HAL 时间基准和单调时间来源，没有外部输出脚。
- TIM1提供四路20kHz电机PWM；TIM2/TIM3工作在硬件正交编码器模式，均不使用中断或DMA。
- `DMA1_Stream0/1` 只服务 USART3，不对应额外 GPIO；USART2、UART4、UART5和UART8当前不占用DMA。
- FreeRTOS、MPU 和 D-Cache 配置不占用外部 GPIO。

## 5. 仍未绑定的外设

| 外设 | 预计信号 | 当前引脚 | 当前代码状态 |
|---|---|---|---|
| 8 路循迹 ADC | `S0～S7` | 未分配 | `CAR_HW_LINE_ADC_BOUND=0`，ADC HAL 未启用，运行时不启动 ADC DMA |
| USART3 | `PD8/PD9` | 已初始化 | 当前无业务传输，后续可重新分配 |

当前已确认的业务GPIO还包括SSD1306的`PB8/PB9`、ICM42688的`PA4～PA7/PE10`、电机PWM的`PA8～PA11`以及编码器的`PA15/PB3/PC6/PC7`；其他已列资源属于SWD、时钟或W25QXX保留。

## 6. 冲突检查结论

当前 `.ioc` 没有发现以下分配冲突：

- PD8/PD9 未与 W25QXX 保留脚重叠；
- PD5/PD6、PC10、PC12/PD2未与现有电机、编码器、IMU、OLED或W25QXX保留脚重叠；
- PC12/PD2未与现有电机、编码器、IMU、OLED或W25QXX保留脚重叠；
- PA1 未与 SWD 重叠；
- PE3/PC5 未与 USART3 重叠；
- PA13/PA14 仍保持 SWD；
- 六个 W25QXX 引脚处于锁定状态，没有被其他外设复用。
- PB8/PB9未使用被保留的PB6，I²C1与W25QXX无重叠；
- PA4～PA7和PE10未占用K1所在PE3或W25QXX所在PE2；
- SPI1、I²C1、USART2、USART3、UART4、UART5和UART8分别使用独立外设实例；UART8的PE0/PE1未与现有引脚重叠。
- PA8～PA11、PA15/PB3和PC6/PC7没有占用W25QXX、OLED、IMU、USART3或按键引脚；
- PA15/PB3只与完整JTAG复用，当前Serial Wire模式仍保留PA13/PA14的SWD调试能力；
- TIM1、TIM2、TIM3与作为HAL时基的TIM6相互独立。

必须在实物阶段继续确认：

1. 25 MHz 晶振的负载电容、走线和起振情况；
2. W25QXX CS 的确切引脚和硬件无效电平；
3. AT8236具体版本、功率板VREF/ISEN参数、电机电压和峰值/持续电流；
4. 编码器供电与输出电平、A/B相序、每圈有效计数和减速比；
5. 所有尚未绑定外设的实际网络名、电平和外部上下拉。

## 7. 上电前核对清单

- [ ] 对照原理图逐根确认 PA1、PE0、PE1、PE3、PC5、PD2、PD5、PD6、PD8、PD9、PC10、PC12 网络；PC11不再连接UART4 RX。
- [ ] 测量 PA1 复位和初始化后的电平，确认 LED 低电平点亮。
- [ ] 测量 K1/K2 释放为高、按下为低。
- [ ] 确认 USB-UART 为 3.3 V TTL、TX/RX 交叉、GND 共地。
- [ ] 短接PD5/PD6进行921600回环测试；连接读卡器到PE1/PE0并确认115200返回帧及USART2上报的`RFID_CARD`；UART5当前不发送调试文本；UART4连接语音模块RX并检查9600波形和6字节播放帧。
- [ ] 确认 PB2、PB6、PD11、PD12、PD13、PE2 未被新功能占用。
- [ ] 找到 W25QXX CS 并确认上电默认无效。
- [ ] 确认 25 MHz HSE 晶振起振，测量或通过 `HSERDY` 确认就绪。
- [ ] 确认PB8/PB9各有合适的3.3V外部上拉，并测量I²C波形。
- [ ] 确认PA4上电为高，SPI1的PA5/PA6/PA7方向与模块丝印一致。
- [ ] 确认PE10能看到约200Hz的INT1上升沿脉冲。
- [ ] IMU/OLED的`CAR_HW_*_BOUND`已启用；只在接线与本文一致时烧录运行。
- [ ] 断开VM时确认PA8～PA11复位和安全停止状态均为低，并测量PWM频率为20kHz。
- [ ] 核对两片AT8236的IN1/IN2、OUT1/OUT2、VREF/ISEN、VM和散热焊盘，禁止用逻辑电源代替电机电源设计。
- [ ] 手转左轮验证TIM2计数，手转右轮验证TIM3计数；确认正向行驶时软件左右计数均增加。
- [ ] 确认编码器A/B输出不超过MCU允许电平，开漏输出已经外接上拉。
- [ ] 电机和编码器的`CAR_HW_*_BOUND`已启用，但机械参数为零时ARM仍应返回配置拒绝。
- [ ] 补齐8路ADC引脚后，才打开`CAR_HW_LINE_ADC_BOUND`宏。
- [ ] 电机首次测试必须架空车轮，并先验证K2停止、DISARM和通信超时停车。
