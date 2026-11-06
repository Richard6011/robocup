# STM32H743 与 ROS 2 上位机 UART 协议

本文档定义 RK3588/ROS 2 上位机与 STM32H743 下位机之间的当前 UART 协议。当前固件版本为 **v1.2.22**，协议标识为 **1**。固件版本号只用于构建和现场记录，不放入 `HELLO_INFO` Payload。

各消息的业务解释、状态约束和上位机处理建议见 [UART_MESSAGES.md](UART_MESSAGES.md)。

## 1. 串口连接

| 项目 | 配置 |
|---|---|
| STM32 外设 | USART2（复用Link / COM9） |
| STM32 TX | PD5，连接Link RX |
| STM32 RX | PD6，连接Link TX |
| 波特率 | 921600 baud |
| 格式 | 8 数据位、无校验、1 停止位（8N1） |
| 流控 | 无硬件流控 |
| 电平 | 3.3 V TTL |

两端必须共地。不得把 RS-232 电平直接接入 MCU，也不得让 5 V TTL TX 直接驱动 PD6。使用 USB-UART 转换器时，应选择 3.3 V 逻辑电平并确认转换器 TX/RX 交叉连接。

本协议现绑定 USART2（PD5/PD6），复用原调参使用的 Link / COM9，波特率仍为921600。原UART2 ASCII调参任务已停用，避免混合数据流；USART3（PD8/PD9）当前不参与RFID业务。UART8（PE1/PE0、115200 8N1）由RFID任务连接读卡器，UART5（PC12/PD2、921600 8N1）保留调试串口初始化，不输出RFID调试文本，UART4仍为语音模块专用。协议帧格式、命令ID和Payload未变。

## 2. 帧格式

每帧严格采用以下格式，不含序号和通用时间戳：

```text
55 AA | TYPE | LENGTH | PAYLOAD | CRC8
```

| 偏移 | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | `SYNC1` | 固定 `0x55` |
| 1 | 1 | `SYNC2` | 固定 `0xAA` |
| 2 | 1 | `TYPE` | 消息类型 ID |
| 3 | 1 | `LENGTH` | Payload 字节数 |
| 4 | N | `PAYLOAD` | 业务数据，可包含任意字节 |
| 4+N | 1 | `CRC8` | CRC-8/ATM 校验值 |

总帧长为 `N + 5` 字节。`LENGTH` 只计算 Payload，当前最大值为 128。整数和浮点字段均逐字节序列化：多字节整数使用小端序，`float32` 使用 IEEE-754 单精度小端格式；禁止直接发送 C 结构体。

帧中出现 `55 AA` 不会打断当前帧，接收端必须根据 `LENGTH` 读取固定数量的 Payload 字节。协议无消息序号，因此不提供丢包编号或重复检测；`CMD_VEL` 始终采用最新有效值覆盖旧值。

## 3. CRC-8

使用 CRC-8/ATM（CRC-8/SMBUS）：

| 参数 | 值 |
|---|---|
| 多项式 | `0x07`（x⁸+x²+x+1） |
| 初值 | `0x00` |
| 输入/输出反射 | 均否 |
| 最终异或 | `0x00` |
| 检查值 | `CRC8("123456789") = 0xF4` |

CRC 计算范围是 `TYPE + LENGTH + PAYLOAD`，帧头 `55 AA` 不参与计算。

```c
uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    while (length--) {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07)
                                : (uint8_t)(crc << 1);
    }
    return crc;
}
```

## 4. 接收状态机

推荐状态：`WAIT_55`、`WAIT_AA`、`READ_TYPE`、`READ_LENGTH`、`READ_PAYLOAD`、`READ_CRC`。

```text
WAIT_55:      收到55 -> WAIT_AA
WAIT_AA:      收到AA -> READ_TYPE；收到55保持；其他回WAIT_55
READ_TYPE:    保存TYPE -> READ_LENGTH
READ_LENGTH:  LENGTH>128丢弃并回WAIT_55；LENGTH=0 -> READ_CRC；否则 -> READ_PAYLOAD
READ_PAYLOAD: 读取LENGTH字节 -> READ_CRC
READ_CRC:     CRC正确则分发；错误则丢弃；最后回WAIT_55
```

DMA 可以一次交付半帧、多帧或任意字节段，解析器必须跨 DMA 通知保存状态。当前固件半帧字节间超时为20ms；CRC错误、非法长度、UART接收流中断或超时后重新搜索`55 AA`。单次接收流中断只丢弃半帧并重启接收，1秒内连续3次恢复异常才升级为故障。管理命令应串行发送：同一时刻只保留一个等待ACK的请求。

## 5. 消息 ID 与 Payload 长度

| ID | 名称 | 方向 | Payload 长度 | 触发/频率 |
|---:|---|---|---:|---|
| `0x01` | `HELLO_REQ` | 主机→MCU | 1 | 建链 |
| `0x10` | `ARM_REQUEST` | 主机→MCU | 4 | 请求进入 ARMED |
| `0x11` | `DISARM` | 主机→MCU | 0 | 主动停车 |
| `0x12` | `CMD_VEL` | 主机→MCU | 8 | 旧版兼容 |
| `0x13` | `MOTION_ACTION` | 主机→MCU | 8 | WASD动作、停止 |
| `0x14` | `SPEAK_AUDIO` | 主机→MCU | 1 | 请求UART4播放音频 |
| `0x80` | `ACK` | MCU→主机 | 2 | 管理命令响应；错误 CMD |
| `0x81` | `HELLO_INFO` | MCU→主机 | 7 | HELLO 响应 |
| `0x90` | `ODOM_STATE` | MCU→主机 | 21 | 50 Hz |
| `0x91` | `IMU_STATE` | MCU→主机 | 29 | 200 Hz |
| `0x92` | `IMU_DEBUG` | MCU→主机 | 21 | 20 Hz，可丢弃 |
| `0x93` | `SYSTEM_STATUS` | MCU→主机 | 7 | 10 Hz |
| `0x95` | `RFID_CARD` | MCU→主机 | 3 | 10 Hz |

当前消息集合以本表为准。离散动作是 ROS 主控制接口；`CMD_VEL` 仅保留给旧版调试。故障码和故障状态通过 `SYSTEM_STATUS` 周期上报。

## 6. 主机发送消息

### 6.1 `HELLO_REQ`（`0x01`）

Payload：

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 1 | `uint8` | `protocol_id`，当前必须为 1 |

完整黄金帧：`55 AA 01 01 01 79`。协议匹配时 MCU 记录链路活动并排队 `HELLO_INFO`；不匹配时仍返回 `HELLO_INFO`，另返回 `ACK_VERSION_MISMATCH`，但禁止 ARM。

### 6.2 `ARM_REQUEST`（`0x10`）

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 4 | `uint32` | 最近 `HELLO_INFO` 中的 `boot_id` |

完成兼容 HELLO、没有故障且硬件及机械配置有效时允许 `ARMED`。正常上电直接进入 `ARMED`，不再需要 K2 解锁；上电已 `ARMED` 时 `ARM_REQUEST` 幂等返回 `ACK_OK`，`READY` 时则重新进入 `ARMED`。上位机必须以 `ARM_REQUEST` 返回的 ACK 结果判断配置和会话是否有效。ARM 不会让电机自动转动，但随后必须立即以 50 Hz 发送 `CMD_VEL`（包括零速度）。

### 6.3 `DISARM`（`0x11`）

Payload 必须为空。MCU 清零目标速度、清 PID 积分、调用 `Motor_StopSafe()` 并返回 `ACK_OK`；`ARMED` 回到 `READY`，其他安全状态保持不变。故障状态仍保持故障，DISARM 不清故障。

### 6.4 `CMD_VEL`（`0x12`）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `float32` | `linear_x_mps` | m/s |
| 4 | 4 | `float32` | `angular_z_radps` | rad/s |

`linear.x` 正值向前，`angular.z` 正值左转。完整零速度黄金帧：`55 AA 12 08 00 00 00 00 00 00 00 00 83`。

Payload长度错误、NaN、Inf或当前不在`ARMED`时不进入控制环；有效但超范围的速度按相同比例缩放以保持曲率。合法高速命令不逐帧ACK，仅错误时返回`ACK`。成功接受的命令会更新最新目标速度；短暂丢帧时最多沿用300ms，超过保持时间后自动清零运动但不进入`FAULT`，下一条合法帧可直接恢复。

### 6.5 `MOTION_ACTION`（`0x13`）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `action` | `0 STOP`、`1 FORWARD`、`2 BACKWARD`、`3 TURN_LEFT`、`4 TURN_RIGHT`、`5 ROTATE_LEFT`、`6 ROTATE_RIGHT` |
| 1 | 1 | `uint8` | `quarter_turns` | 转弯次数 N；目标角度为 N×90° |
| 2 | 2 | `uint16` | `speed_mmps` | 速度绝对值；0 使用默认 150 mm/s |
| 4 | 4 | `uint32` | `distance_mm` | 前进/后退距离；0 表示持续到 STOP |

动作命令成功接受后立即返回 ACK。有限距离 `FORWARD` 使用 IMU 上电静止校准后的相对航向零点和已完成90°转弯维护的当前方向档位；实时 yaw 只用于反馈误差，不在15/20 cm动作开始时重设目标。持续 `FORWARD` 和 `BACKWARD` 仍以启动瞬间的陀螺仪航向为目标。左/右转完成后把方向档位增加/减少 N×90°，而不是以转弯命令到达瞬间的 yaw 再加减90°。因此视觉循迹结束时残留的偏角会在后续有限前进或转弯中被修正。动作被中断或 IMU 失效时不推进方向档位。速度内环和差速环在10 ms控制周期运行，角度外环使用陀螺仪航向修正。

### 6.6 `SPEAK_AUDIO`（`0x14`）

请求下位机调用 UART4 语音模块播放一个预录音频。该命令不依赖电机是否处于 `ARMED`，但要求已经完成兼容的 `HELLO_REQ` 建链。

Payload 固定 1 字节：

| 偏移 | 长度 | 类型 | 字段 | 取值 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `audio_id` | `1`～`32` |

音频映射：1～12为原巡逻点到达提示，13～22为嫌疑人1～10，23～32为物品1～10。嫌疑人编号`n`使用`12 + n`，物品编号`n`使用`22 + n`（`n`为1～10）。该扩展不改变消息类型、Payload长度、CRC或RFID卡号范围。

下位机校验长度和编号后调用 `Speaker_Speak(audio_id)`。调用成功返回 `ACK(request_type=0x14, result=ACK_OK)`；长度或编号非法返回 `ACK_BAD_PAYLOAD`；UART4 发送失败返回 `ACK_BUSY`。

注意：`SPEAK_AUDIO` 是 USART2 主链路消息；下位机转发到 UART4 语音模块时使用另一层固定 6 字节帧：

```text
AA 07 02 ID_H ID_L SUM8
```

其中 `SUM8` 是前 5 个字节求和的低 8 位。UART4 帧不使用 USART2 的 `55 AA + CRC8` 封装。

## 7. MCU 发送消息

### 动作保持与终态扩展（2026-09-20）

5/6为持续原地左/右转，发一次保持到STOP或新动作。1/2的distance=0同样保持。
重复同方向、同速度的无限动作不重置PID/航向。可选20 Hz刷新，不续发也不会因通信超时停车。
3/4仍为指定方向的N×90°单次任务，不能当作持续命令循环重发。

新增 `0x94 MOTION_RESULT`（11字节，小端 `<BBBff`）：
action、quarter_turns、result、final_yaw_rad、target_yaw_rad；
result=0完成、1被新命令/STOP/DISARM/故障打断、2运行中IMU不可用。
仅有限转角/距离动作上报终态；ACK表示接受，0x94才表示结束。
详见 [香橙派接口与收发时序](ORANGEPI_CONTROL.md)。本帧无任务ID、无结果重放，主机必须串行管理有限任务，丢失结果不能当成成功。

### 7.1 `ACK`（`0x80`）

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 1 | `uint8` | `request_type`，被响应的消息 ID |
| 1 | 1 | `uint8` | `result`，结果码 |

结果码：`0 ACK_OK`、`1 ACK_DENIED_STATE`、`2 ACK_DENIED_CONFIG`、`3 ACK_BAD_PAYLOAD`、`4 ACK_UNSUPPORTED`、`5 ACK_BUSY`、`6 ACK_VERSION_MISMATCH`。无序号时主机按 `request_type` 匹配 ACK，并避免并发发送相同类型管理命令。

### 7.2 `HELLO_INFO`（`0x81`，7 字节）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `protocol_id` | MCU 当前协议标识，当前为 1 |
| 1 | 1 | `uint8` | `capabilities` | 已绑定硬件能力位图 |
| 2 | 4 | `uint32` | `boot_id` | 本次 MCU 启动标识 |
| 6 | 1 | `uint8` | `remote_state` | 0 DISABLED、1 READY、2 ARMED、3 FAULT |

`capabilities` 为 8 位位图，bit0～3 依次表示 MOTOR、ENCODER、IMU、OLED 后端已绑定，bit4～7 当前未定义并应忽略。表中 7 字节即为完整 Payload。

### 7.3 `ODOM_STATE`（`0x90`，21 字节）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `float32` | `x_m` | m |
| 4 | 4 | `float32` | `y_m` | m |
| 8 | 4 | `float32` | `yaw_rad` | rad |
| 12 | 4 | `float32` | `linear_mps` | m/s |
| 16 | 4 | `float32` | `angular_radps` | rad/s |
| 20 | 1 | `uint8` | `status_flags` | 位图 |

编码器累计计数不通过本消息发送；上位机如需轮速或轮关节状态，需要另行增加专用数据接口。`status_flags` 为 8 位位图，bit0 为有效，bit1 为 IMU 融合，bit2 为 IMU 降级，其余位当前保留并应忽略。

### 7.4 `IMU_STATE`（`0x91`，29 字节）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0/4/8 | 12 | `float32×3` | `accel_x/y/z_mps2` | m/s² |
| 12/16/20 | 12 | `float32×3` | `gyro_x/y/z_radps` | rad/s |
| 24 | 4 | `float32` | `relative_yaw_rad` | rad |
| 28 | 1 | `uint8` | `status_flags` | 位图 |

`status_flags` 为 8 位位图。状态位 bit0 表示数据有效，bit1 表示正在校准，bit2 表示已完成校准，其余位当前保留并应忽略；无磁力计时 yaw 仅为相对航向，允许漂移。

### 7.5 `IMU_DEBUG`（`0x92`，21 字节）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0/4 | 8 | `float32×2` | `velocity_x/y_mps` | m/s |
| 8/12 | 8 | `float32×2` | `position_x/y_m` | m |
| 16 | 4 | `float32` | `relative_yaw_rad` | rad |
| 20 | 1 | `uint8` | `status_flags` | 位图 |

这是纯加速度积分调试数据，`status_flags` 为 8 位位图，必须带 `NOT_FOR_NAVIGATION` 标志；不得用于 `odom -> base_link`、Nav2 或电机控制。拥堵时可延迟或丢弃。

### 7.6 `SYSTEM_STATUS`（`0x93`，7 字节）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `remote_state` | 枚举 |
| 1 | 1 | `uint8` | `command_saturated` | bool |
| 2 | 1 | `uint8` | `fault_code` | 枚举 |
| 3 | 4 | `uint32` | `communication_errors` | 次 |

该消息采用紧凑的 7 字节布局。`fault_code` 使用 8 位枚举值；当前定义的故障码均不超过 255。`command_saturated` 表示最近一次成功接受的 `CMD_VEL` 是否因速度上限被整体缩放；它不是故障。`communication_errors` 是 MCU 启动以来 `crc_errors`、`format_errors`、接收溢出和发送丢弃次数的汇总值，超过 `uint32` 可表示范围时饱和为 `0xFFFFFFFF`。故障码由该消息周期携带；`remote_state=FAULT` 或 `fault_code!=0` 时上位机应发布 ROS diagnostics ERROR。

### 7.7 `RFID_CARD`（`0x95`，3 字节）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `present` | `1` 有卡，`0` 无卡 |
| 1 | 1 | `uint8` | `card_number` | 扇区 0 Block 1 第 0 字节；无卡时为 0 |
| 2 | 1 | `uint8` | `generation` | 新的有效卡号才加 1 |

10 Hz 发送，无 ACK。有效卡号为 `0x01`–`0x0C`。同一张有效卡持续在场时 `generation` 不变。发送优先级在 `SYSTEM_STATUS` 之后、`ODOM_STATE` 之前。

## 8. ROS 2 映射

| ROS 2 接口 | UART 消息 | 说明 |
|---|---|---|
| `/cmd_vel` | `CMD_VEL` | 发送 `linear.x` 和 `angular.z`，50 Hz |
| `/wheel/odometry` | `ODOM_STATE` | 发布 `nav_msgs/Odometry` |
| `/tf`（`odom -> base_link`） | `ODOM_STATE` | 由 x、y、yaw 生成平面 TF |
| `/imu/data_raw` | `IMU_STATE` | 发布加速度和角速度 |
| `/imu/data` | `IMU_STATE` | 由相对 yaw 生成姿态；无绝对航向 |
| `/joint_states` | — | 本版本 ODOM 不含轮计数，暂不直接提供轮关节状态 |
| `/diagnostics` | `SYSTEM_STATUS` | 周期状态和故障码 |

遵循 ROS REP-103：X 向前、Y 向左、Z 向上，绕 +Z 逆时针为正；所有长度、速度、角速度使用 SI 单位。

## 9. 时序与安全

```text
主机                         MCU
 |--- HELLO_REQ(1) ----------->|
 |<-- HELLO_INFO(7) ------------|
 |     上电进入 ARMED
 |--- ARM_REQUEST(boot_id) ---->|
 |<-- ACK(ARM_REQUEST, OK) ------|
 |--- CMD_VEL(v,w) ------------>| 20 ms 一帧
 |<-- ODOM_STATE ---------------| 20 ms 一帧
 |<-- IMU_STATE ----------------| 5 ms 一帧
 |<-- SYSTEM_STATUS ------------| 100 ms 一帧
```

ARMED状态下K2按下或收到`DISARM`立即执行安全停止；故障源消失后仍由实体K2长按确认，但恢复后直接回到READY，只需重新ARM。`CMD_VEL`有效命令空窗达到300ms时只清零运动，不锁存故障；单个非法命令只拒绝并回ACK。编码器或控制周期连续5次失败、1秒内连续3次UART接收恢复异常，以及堵转等严重故障才进入安全故障路径。故障持续情况通过`SYSTEM_STATUS`观察。

## 10. 错误处理与测试向量

- CRC 错误：整帧丢弃，不执行命令，也不基于坏 Payload 生成 ACK。
- 非法长度：丢弃并重新搜索帧头；合法 TYPE 但长度错误返回 `ACK_BAD_PAYLOAD`。
- 未知 TYPE：返回 `ACK_UNSUPPORTED`（若能可靠解析该帧）。
- 版本不匹配：允许返回 HELLO_INFO，但禁止 ARM。
- UART接收流中断：丢弃当前半帧并重启接收；1秒内连续3次恢复异常才进入安全故障路径。
- 半帧超时、CRC错误或非法长度：丢弃当前帧并重新搜索帧头，不因单帧错误锁存故障。
- 无序号：主机不要依赖重复检测或 ACK 重放；管理命令必须等待结果。

黄金测试向量：

```text
# HELLO_REQ(protocol_id=1)
55 AA 01 01 01 79

# CMD_VEL(linear=0.0, angular=0.0)
55 AA 12 08 00 00 00 00 00 00 00 00 83

# CRC 错误：Payload 首字节改为 01，但保留原 CRC 83，必须丢弃
55 AA 12 08 01 00 00 00 00 00 00 00 83
```

## 11. 固件实现位置

| 内容 | 文件 |
|---|---|
| 帧结构、消息 ID、CRC8 接口 | `Components/Inc/uart_protocol.h` |
| CRC8、编码器和接收状态机 | `Components/Src/uart_protocol.c` |
| HELLO、ARM、CMD 和遥测组包 | `App/Src/ros_link.c` |
| USART2 中断环形接收和异步中断发送 | `BSP/Src/ros_uart_bsp.c` |
| 任务发送调度和故障状态 | `App/Src/app_tasks.c`、`App/Src/car_app.c` |
| 协议单元测试 | `Tests/test_algorithms.c`、`Tests/protocol_vectors.c` |
