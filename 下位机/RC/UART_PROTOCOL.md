# STM32H743 与 ROS 2 上位机 UART 协议

本文档定义 RK3588/ROS 2 上位机与 STM32H743 下位机之间的二进制串口协议。当前固件版本为 **v1.2.5**，HELLO中的协议标识为 **1**。

## 1. 串口连接

| 项目 | 配置 |
|---|---|
| STM32外设 | USART3 |
| STM32 TX | PD8，接对方RX |
| STM32 RX | PD9，接对方TX |
| 波特率 | 921600 baud |
| 格式 | 8N1，无硬件流控 |
| 电平 | 3.3 V TTL |

两端必须共地。不得直接连接RS-232电平，也不得让5 V TTL发送端直接驱动STM32 RX。

## 2. 帧格式

线上每一帧严格采用以下格式，帧中不包含序号：

```text
55 AA | TYPE | LENGTH | PAYLOAD | CRC8
```

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | 帧头1 | 固定 `0x55` |
| 1 | 1 | 帧头2 | 固定 `0xAA` |
| 2 | 1 | `TYPE` | 消息类型 |
| 3 | 1 | `LENGTH` | Payload字节数 |
| 4 | N | `PAYLOAD` | 消息数据，允许包含任意字节 |
| 4+N | 1 | `CRC8` | CRC-8/ATM校验值 |

总帧长为：

```text
N + 5 字节
```

规则：

- `LENGTH`只表示Payload长度，不包括帧头、TYPE、LENGTH或CRC8。
- 当前固件限制 `LENGTH <= 128`。
- 多字节整数使用小端序。
- 浮点数使用IEEE-754 `float32`，小端传输。
- Payload中出现 `55 AA` 不表示新帧；接收端在读取一帧时严格按照LENGTH取数据。
- 协议不包含通用时间戳。只有确实需要时间的消息在自己的Payload中定义时间字段。

## 3. CRC8

使用CRC-8/ATM，也称CRC-8/SMBUS：

| 参数 | 值 |
|---|---|
| 多项式 | `0x07`，即 x⁸+x²+x+1 |
| 初值 | `0x00` |
| 输入反射 | 否 |
| 输出反射 | 否 |
| 最终异或 | `0x00` |
| 检查值 | `CRC8("123456789") = 0xF4` |

校验范围为：

```text
TYPE + LENGTH + PAYLOAD
```

帧头 `55 AA` 不参与CRC计算。

参考C实现：

```c
uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;

    while (length--) {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 0x80)
                crc = (uint8_t)((crc << 1) ^ 0x07);
            else
                crc <<= 1;
        }
    }
    return crc;
}
```

## 4. 接收状态机

推荐使用六个状态：

```text
WAIT_55
WAIT_AA
READ_TYPE
READ_LENGTH
READ_PAYLOAD
READ_CRC
```

伪代码：

```text
WAIT_55:
    收到55 -> WAIT_AA

WAIT_AA:
    收到AA -> READ_TYPE
    收到55 -> 保持WAIT_AA
    其他   -> WAIT_55

READ_TYPE:
    保存TYPE -> READ_LENGTH

READ_LENGTH:
    LENGTH > 128 -> 丢弃并回到WAIT_55
    LENGTH = 0   -> READ_CRC
    否则         -> READ_PAYLOAD

READ_PAYLOAD:
    严格读取LENGTH个字节 -> READ_CRC

READ_CRC:
    CRC正确 -> 分发完整消息
    CRC错误 -> 丢弃
    最后回到WAIT_55
```

UART DMA可以一次交付半帧、多帧或任意字节段，因此解析器必须保持跨DMA通知的状态。当前固件的帧内字节超时为20ms；CRC错误、非法长度、UART溢出或超时后，重新搜索下一组 `55 AA`。

由于本协议没有序号：

- 不检测重复包和丢包编号。
- `CMD_VEL`采用“最后收到的有效值覆盖旧值”。
- 上位机不要重发非幂等管理命令。
- 同一时刻只发送一个需要ACK的管理请求，收到响应或超时后再发下一个。
- 串口保持有序传输；安全由K2物理使能、READY/ARMED状态和250 ms命令看门狗保证。

## 5. 消息ID

| ID | 名称 | 方向 | Payload长度 | 触发/频率 |
|---:|---|---|---:|---|
| `0x01` | `HELLO_REQ` | 主机→MCU | 1 | 建链 |
| `0x02` | `TIME_SYNC_REQ` | 主机→MCU | 8 | 按需 |
| `0x10` | `ARM_REQUEST` | 主机→MCU | 4 | 请求使能 |
| `0x11` | `DISARM` | 主机→MCU | 0 | 停车 |
| `0x12` | `CMD_VEL` | 主机→MCU | 8 | 50 Hz |
| `0x13` | `RESET_ODOM` | 主机→MCU | 0 | 按需 |
| `0x14` | `CLEAR_FAULT_REQUEST` | 主机→MCU | 0 | 按需 |
| `0x80` | `ACK` | MCU→主机 | 2 | 命令响应 |
| `0x81` | `HELLO_INFO` | MCU→主机 | 16 | HELLO响应 |
| `0x82` | `TIME_SYNC_RESP` | MCU→主机 | 24 | 时间同步响应 |
| `0x90` | `ODOM_STATE` | MCU→主机 | 52 | 50 Hz |
| `0x91` | `IMU_STATE` | MCU→主机 | 44 | 200 Hz |
| `0x92` | `IMU_DEBUG` | MCU→主机 | 24 | 20 Hz，可丢弃 |
| `0x93` | `SYSTEM_STATUS` | MCU→主机 | 32 | 10 Hz |
| `0x94` | `FAULT_EVENT` | MCU→主机 | 12 | 故障时 |

## 6. 主机到MCU消息

### `HELLO_REQ` (`0x01`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint8` | 协议标识，当前必须为1 |

完整HELLO请求黄金帧：

```text
55 AA 01 01 01 79
```

其中CRC8计算范围为：

```text
01 01 01
```

### `TIME_SYNC_REQ` (`0x02`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0 | `uint64` | `t1_host_ns` | ns |

### `ARM_REQUEST` (`0x10`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint32` | 本次HELLO返回的`boot_id` |

配置有效且当前状态为`READY`时，MCU直接进入`ARMED`并返回 `ACK_OK`。物理使能必须先由K2短按完成，进入`READY`。

### `DISARM` (`0x11`)

Payload为空。收到后立即清零目标速度、关闭电机并回到`READY`。如果当前为`DISABLED`，状态保持`DISABLED`。

### `CMD_VEL` (`0x12`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0 | `float32` | `linear_x_mps` | m/s |
| 4 | `float32` | `angular_z_radps` | rad/s |

完整零速度示例：

```text
55 AA 12 08 00 00 00 00 00 00 00 00 83
```

要求：

- 正常发送频率50 Hz。
- 250 ms没有有效命令立即停车并锁存通信超时故障。
- 长度错误、NaN或Inf不进入控制环。
- 超范围但有限的速度按相同比例缩放左右轮，保持曲率。
- 正常CMD不逐帧ACK，只有错误时返回ACK。

### `RESET_ODOM` (`0x13`)

Payload为空。仅在`DISABLED`或`READY`状态接受。

### `CLEAR_FAULT_REQUEST` (`0x14`)

Payload为空。它只表达上位机清故障意图；故障源消失后仍需长按K2确认，之后回到`DISABLED`，必须再次短按K2进入`READY`并重新ARM。

K2短按的含义由当前状态决定：`DISABLED`→`READY`，`ARMED`→安全停车并`READY`；`FAULT`状态使用K2长按执行故障恢复。

## 7. MCU到主机消息

### `ACK` (`0x80`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint8` | 被响应的消息类型 |
| 1 | `uint8` | 结果码 |

结果码：

| 值 | 名称 |
|---:|---|
| 0 | `ACK_OK` |
| 1 | `ACK_DENIED_STATE` |
| 2 | `ACK_DENIED_CONFIG` |
| 3 | `ACK_BAD_PAYLOAD` |
| 4 | `ACK_UNSUPPORTED` |
| 5 | `ACK_BUSY` |
| 6 | `ACK_VERSION_MISMATCH` |

由于没有序号，上位机按“被响应的消息类型”匹配ACK，不能并行发送两个相同类型的管理请求。

### `HELLO_INFO` (`0x81`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint8` | MCU协议版本 |
| 1/2/3 | `uint8` | 固件major/minor/patch |
| 4 | `uint32` | capabilities |
| 8 | `uint32` | 本次启动的`boot_id` |
| 12 | `uint8` | `config_valid` |
| 13 | `uint8` | 远程状态 |
| 14 | `uint8` | 主机请求中的协议版本回显 |
| 15 | `uint8` | 保留，固定0 |

Capabilities bit0～3依次表示电机、编码器、IMU、OLED后端已绑定。

### `TIME_SYNC_RESP` (`0x82`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0 | `uint64` | `t1_host_ns` | ns |
| 8 | `uint64` | `t2_mcu_rx_us` | µs |
| 16 | `uint64` | `t3_mcu_tx_us` | µs |

### `ODOM_STATE` (`0x90`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0 | `int64` | left_ticks | tick |
| 8 | `int64` | right_ticks | tick |
| 16 | `float32` | left_speed | m/s |
| 20 | `float32` | right_speed | m/s |
| 24 | `float32` | x | m |
| 28 | `float32` | y | m |
| 32 | `float32` | yaw | rad |
| 36 | `float32` | linear_speed | m/s |
| 40 | `float32` | angular_speed | rad/s |
| 44 | `float32` | path_length | m |
| 48 | `uint32` | status_flags | 位标志 |

### `IMU_STATE` (`0x91`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0/4/8 | `float32` | accel x/y/z | m/s² |
| 12/16/20 | `float32` | gyro x/y/z | rad/s |
| 24 | `float32` | temperature | °C |
| 28/32/36 | `float32` | roll/pitch/yaw | rad |
| 40 | `uint32` | status_flags | 位标志 |

### `IMU_DEBUG` (`0x92`)

| 偏移 | 类型 | 字段 | 单位 |
|---:|---|---|---|
| 0/4 | `float32` | velocity x/y | m/s |
| 8/12 | `float32` | position x/y | m |
| 16 | `float32` | yaw | rad |
| 20 | `uint32` | status_flags | 位标志 |

该消息只用于观察纯惯性积分漂移，带 `NOT_FOR_NAVIGATION` 标志，禁止用于ROS导航、`/tf`或电机控制。

### `SYSTEM_STATUS` (`0x93`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint8` | remote_state |
| 1 | `uint8` | config_valid |
| 2 | `uint8` | command_saturated |
| 3 | `uint8` | 保留 |
| 4 | `uint32` | fault_code |
| 8 | `uint32` | uptime_ms |
| 12 | `uint32` | command_age_ms |
| 16 | `uint32` | crc_errors |
| 20 | `uint32` | format_errors |
| 24 | `uint32` | rx_overflows |
| 28 | `uint32` | tx_drops |

远程状态：0 `DISABLED`、1 `READY`、2 `ARMED`、3 `FAULT`。

### `FAULT_EVENT` (`0x94`)

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | `uint32` | fault_code |
| 4 | `uint32` | timestamp_ms |
| 8 | `uint32` | detail |

## 8. ROS 2映射

| ROS 2接口 | 协议消息 |
|---|---|
| `/cmd_vel` | `CMD_VEL` |
| `/wheel/odometry` | `ODOM_STATE` |
| `/tf`中的`odom -> base_link` | `ODOM_STATE` |
| `/imu/data_raw` | `IMU_STATE`原始六轴 |
| `/imu/data` | `IMU_STATE`姿态 |
| `/joint_states` | 编码器累计tick和轮速 |
| `/diagnostics` | `SYSTEM_STATUS`、`FAULT_EVENT` |

坐标采用ROS REP-103：X向前、Y向左、Z向上，绕+Z逆时针为正。所有控制和传感器量使用SI单位。

## 9. 错误处理

- CRC错误：整帧丢弃，不执行命令，不发送基于坏帧内容的ACK。
- 非法长度：丢弃并重新搜索 `55 AA`。
- 未知TYPE：返回 `ACK_UNSUPPORTED`。
- 错误Payload长度：返回 `ACK_BAD_PAYLOAD`。
- UART DMA溢出：电机安全停止并锁存UART接收溢出故障。
- 版本不兼容：允许返回HELLO信息，但禁止ARM。
- 链路重连或MCU复位：重新执行HELLO，并在READY状态重新发送ARM_REQUEST。

CRC错误黄金帧：以下零速度帧将首个Payload字节改为`01`，但故意保留原CRC `83`，接收端必须丢弃：

```text
55 AA 12 08 01 00 00 00 00 00 00 00 83
```

## 10. 固件实现位置

| 内容 | 文件 |
|---|---|
| 帧结构、消息ID、CRC8接口 | `Components/Inc/uart_protocol.h` |
| CRC8、编码器和接收状态机 | `Components/Src/uart_protocol.c` |
| HELLO、ARM、CMD和遥测消息组包 | `App/Src/ros_link.c` |
| USART3 DMA环形接收和DMA发送 | `BSP/Src/ros_uart_bsp.c` |
| 协议单元测试 | `Tests/test_algorithms.c` |
| 黄金帧生成器 | `Tests/protocol_vectors.c` |

协议字段发生变化时，应同时修改上述代码、本文档和黄金帧测试，不能只修改上位机或下位机的一端。
