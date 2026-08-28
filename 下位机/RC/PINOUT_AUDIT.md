# STM32H743VIT6 当前引脚与连接审计

本文档记录当前工程中已经出现在 `.ioc`、CubeMX 生成代码或板级代码中的引脚，以及尚未绑定的外设接口。文档版本为 **v1.2.16**。

审计依据：`h743_car.ioc`、`Core/Inc/main.h`、`Core/Src/gpio.c`、`Core/Src/stm32h7xx_hal_msp.c`、`Core/Src/main.c`、`BSP/Src/peripherals_bsp.c` 和 `Config/car_config.h`。

当前没有完整原理图和连接器定义，因此本文档只能确认软件配置和预期连接方向，不能替代原理图、PCB 走线和实物测量。

## 1. 当前已分配引脚

| MCU 引脚 | 软件功能 | 当前模式 | 上下拉/速度 | 有效电平或方向 | 连接方向/说明 | 状态 |
|---|---|---|---|---|---|---|
| `PA1` | `LED0` | 推挽输出 | 无上下拉，低速 | 低电平点亮；初始化先输出高 | 板载 LED 节点；若为灌电流接法，通常为 `3.3V -> 电阻 -> LED -> PA1` | 已实现 |
| `PE3` | `K1` | GPIO 输入 | 内部上拉 | 按下为低 | 推荐按键一端接 PE3，另一端接 GND | 已实现 |
| `PC5` | `K2` | GPIO 输入 | 内部上拉 | 按下为低 | 推荐按键一端接 PC5，另一端接 GND；用于远程使能、停止和故障恢复 | 已实现 |
| `PD8` | `USART3_TX` | 复用推挽，`AF7` | 无上下拉，极高速度 | MCU 输出 | 连接上位机或 USB-TTL 的 RX | 已实现 |
| `PD9` | `USART3_RX` | 复用推挽，`AF7` | 无上下拉，极高速度 | MCU 输入 | 连接上位机或 USB-TTL 的 TX | 已实现 |
| `PA13` | `SWDIO` | SWD 专用复用 | 由调试器管理 | 双向调试数据 | 连接 ST-LINK/J-LINK SWDIO | 保留 |
| `PA14` | `SWCLK` | SWD 专用复用 | 由调试器管理 | 调试时钟输入 | 连接 ST-LINK/J-LINK SWCLK | 保留 |
| `PH0` | `RCC_OSC_IN` | HSE 外部晶振输入 | 由 RCC 管理 | 晶振输入 | 25 MHz 外部晶振 OSC_IN 端 | 已统一为 HSE |
| `PH1` | `RCC_OSC_OUT` | HSE 外部晶振输出 | 由 RCC 管理 | 晶振输出 | 25 MHz 外部晶振 OSC_OUT 端 | 已统一为 HSE |
| `PB8` | `I2C1_SCL` | 复用开漏，`AF4` | 内部上拉、极高速度 | MCU时钟输出 | SSD1306 SCL；必须外接上拉到3.3V | 已实现 |
| `PB9` | `I2C1_SDA` | 复用开漏，`AF4` | 内部上拉、极高速度 | 双向数据 | SSD1306 SDA；必须外接上拉到3.3V | 已实现 |
| `PE10` | `IMU_INT1` | EXTI上升沿输入 | 无上下拉 | 高电平脉冲有效 | ICM42688 INT1数据就绪 | 已实现 |
| `PE11` | `IMU_CS` | 推挽输出 | 无上下拉、高速 | 低电平有效；初始化先输出高 | ICM42688 nCS | 已实现 |
| `PE12` | `SPI4_SCK` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU时钟输出 | ICM42688 SCLK | 已实现 |
| `PE13` | `SPI4_MISO` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU数据输入 | ICM42688 SDO | 已实现 |
| `PE14` | `SPI4_MOSI` | 复用推挽，`AF5` | 无上下拉、极高速度 | MCU数据输出 | ICM42688 SDI | 已实现 |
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

当前串口配置：`921600 baud`、`8N1`、无硬件流控、3.3 V TTL。RX 使用 `DMA1_Stream0` 循环 DMA，TX 使用 `DMA1_Stream1` 普通 DMA，USART3 和两路 DMA 中断优先级均为 6。

连接注意事项：

1. TX/RX 必须交叉连接：`PD8 -> Host RX`、`PD9 <- Host TX`。
2. USB-UART 转换器必须支持 3.3 V 逻辑电平。
3. 不得将 RS-232 电平直接接入 PD8/PD9。
4. 不得让 5 V TTL TX 直接驱动 PD9。
5. 该 UART 是二进制协议通道，不应混入 `printf` 文本。

### 2.5 PB8/PB9 / SSD1306 I²C1

| SSD1306信号 | MCU引脚 | 连接要求 |
|---|---|---|
| `SCL` | `PB8` | 通过约2.2～4.7kΩ上拉到3.3V |
| `SDA` | `PB9` | 通过约2.2～4.7kΩ上拉到3.3V |
| `VCC` | — | 按模块规格接3.3V；不得让MCU引脚承受5V |
| `GND` | — | 与MCU共地 |

软件使用I2C1、7位地址`0x3C`和Fast-mode目标速率400kHz。HAL发送时会把7位地址左移一位，文档和驱动接口始终使用`0x3C`，不能把`0x78`写入配置。当前`TIMINGR=0x30B2192A`基于120MHz I2C1内核时钟；首次上板应使用示波器确认SCL周期、高低电平时间和上升沿。

MCU内部上拉阻值较大，只能改善复位或空闲状态，不能替代外部I²C上拉。如果模块已经自带上拉，应测量等效阻值，避免并联后阻值过小。

### 2.6 PE10～PE14 / ICM42688 SPI4

| ICM42688信号 | MCU引脚 | 方向/要求 |
|---|---|---|
| `INT1` | `PE10` | IMU→MCU，推挽、高电平、100µs数据就绪脉冲 |
| `nCS` | `PE11` | MCU→IMU，低电平有效，上电和空闲保持高 |
| `SCLK` | `PE12` | MCU→IMU，SPI Mode 0 |
| `SDO/MISO` | `PE13` | IMU→MCU |
| `SDI/MOSI` | `PE14` | MCU→IMU |
| `VDD/VDDIO` | — | 按模块规格接3.3V并就近去耦 |
| `GND` | — | 与MCU共地 |

SPI4内核时钟为120MHz。初始化、软复位和`WHO_AM_I`阶段使用`/128`，约937.5kHz；身份和配置回读成功后切换为`/16`，约7.5MHz，低于ICM42688允许的24MHz SPI上限。驱动验证`WHO_AM_I=0x47`，配置加速度计±4g、陀螺仪±2000°/s和200Hz ODR。

INT1使用EXTI15_10中断，优先级为6，只在线程标志中通知`ImuTask`。任务执行SPI读取、单位换算和姿态估算；中断中不执行浮点计算。若INT1暂时丢失，任务以10ms有限等待进行兜底读取；持续通信失败后自动重新初始化，并让里程计退化为纯编码器模式。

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
- `DMA1_Stream0/1` 服务 USART3，不对应额外 GPIO。
- FreeRTOS、MPU 和 D-Cache 配置不占用外部 GPIO。

## 5. 仍未绑定的外设

| 外设 | 预计信号 | 当前引脚 | 当前代码状态 |
|---|---|---|---|
| AT8236 | 左右通道输入、PWM/方向、使能、故障 | 未分配 | `PeripheralsBsp_MotorBackend()` 返回空指针 |
| 左右编码器 | 左/右 A/B 相或计数接口 | 未分配 | `PeripheralsBsp_EncoderBackend()` 返回空指针 |
| 8 路循迹 ADC | `S0～S7` | 未分配 | `CAR_HW_LINE_ADC_BOUND=0`，ADC HAL 未启用，运行时不启动 ADC DMA |
| 喇叭 | GPIO/PWM | 未分配 | 后续扩展 |
| UID 读卡器 | 取决于模块接口 | 未分配 | 后续扩展 |

当前已确认的业务GPIO还包括SSD1306的`PB8/PB9`和ICM42688的`PE10～PE14`；其他已列资源属于SWD、时钟或W25QXX保留。

## 6. 冲突检查结论

当前 `.ioc` 没有发现以下分配冲突：

- PD8/PD9 未与 W25QXX 保留脚重叠；
- PA1 未与 SWD 重叠；
- PE3/PC5 未与 USART3 重叠；
- PA13/PA14 仍保持 SWD；
- 六个 W25QXX 引脚处于锁定状态，没有被其他外设复用。
- PB8/PB9未使用被保留的PB6，I²C1与W25QXX无重叠；
- PE10～PE14未占用K1所在PE3或W25QXX所在PE2；
- SPI4、I²C1和USART3分别使用独立外设实例。

必须在实物阶段继续确认：

1. 25 MHz 晶振的负载电容、走线和起振情况；
2. W25QXX CS 的确切引脚和硬件无效电平；
3. 所有尚未绑定外设的实际网络名、电平和外部上下拉。

## 7. 上电前核对清单

- [ ] 对照原理图逐根确认 PA1、PE3、PC5、PD8、PD9 网络。
- [ ] 测量 PA1 复位和初始化后的电平，确认 LED 低电平点亮。
- [ ] 测量 K1/K2 释放为高、按下为低。
- [ ] 确认 USB-UART 为 3.3 V TTL、TX/RX 交叉、GND 共地。
- [ ] 确认 PB2、PB6、PD11、PD12、PD13、PE2 未被新功能占用。
- [ ] 找到 W25QXX CS 并确认上电默认无效。
- [ ] 确认 25 MHz HSE 晶振起振，测量或通过 `HSERDY` 确认就绪。
- [ ] 确认PB8/PB9各有合适的3.3V外部上拉，并测量I²C波形。
- [ ] 确认PE11上电为高，SPI4的SCK/MISO/MOSI方向与模块丝印一致。
- [ ] 确认PE10能看到约200Hz的INT1上升沿脉冲。
- [ ] IMU/OLED的`CAR_HW_*_BOUND`已启用；只在接线与本文一致时烧录运行。
- [ ] 补齐电机、编码器和ADC引脚后，才打开对应`CAR_HW_*_BOUND`宏。
- [ ] 电机首次测试必须架空车轮，并先验证急停和默认禁能状态。
