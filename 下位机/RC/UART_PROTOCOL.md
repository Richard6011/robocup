# STM32H743 ROS 2 下位机 UART 通信协议

本文档定义 RK3588/ROS 2 上位机与 STM32H743 下位机之间的二进制串口协议。当前协议主版本为 **1**。它面向实时运动控制和状态回传，不在控制串口中混入文本日志。

> `ARM token` 只用于阻止旧会话或串口缓存中的历史速度命令生效，不提供密码学认证。需要对抗非可信设备时，应在物理层或上位机侧增加独立安全机制。

## 1. 电气与串口参数

| 项目 | 当前定义 |
|---|---|
| STM32 外设 | USART3 |
| STM32 TX | PD8（连接 USB-TTL/RK3588 的 RX） |
| STM32 RX | PD9（连接 USB-TTL/RK3588 的 TX） |
| 电平 | 3.3 V TTL |
| 波特率 | 921600 baud |
| 数据格式 | 8N1，无硬件流控 |
| 接收方式 | DMA1 Stream0 循环接收，2048 字节缓冲 |
| 发送方式 | DMA1 Stream1 |

STM32、USB-TTL 模块和 RK3588 必须共地。不得连接原生 RS-232 电平；RS-232 的正负电压可能损坏 MCU。使用 5 V TTL 模块前必须确认其 TX 输出兼容 STM32 的 3.3 V 输入。PD8/PD9 是当前临时连接，硬件定版后若改脚，协议本身不变。

## 2. 字节序、数据类型、单位与坐标系

- 所有多字节整数均为小端序。
- 浮点数采用 IEEE-754 binary32（文中记为 `float32`）。
- 时间戳使用发送方启动后的单调时间，不是 UTC。
- MCU 时间戳单位为微秒；ROS 时间同步请求中的主机时间单位为纳秒。
- 距离使用 m，速度使用 m/s，角度使用 rad，角速度使用 rad/s，加速度使用 m/s²，温度使用 °C。
- ROS 车体坐标遵循 REP-103：`base_link` 的 +X 向前、+Y 向左、+Z 向上；偏航角绕 +Z，逆时针为正。
- 左右编码器累计计数的正方向均应配置为车辆前进方向。

权威平面里程计来自编码器平移量与陀螺仪 Z 轴转角融合。`IMU_DEBUG` 中的纯加速度积分仅用于调试，带 `NOT_FOR_NAVIGATION` 标志，**不得发布为导航所用里程计，也不得反馈到电机控制**。

## 3. 帧封装

线上的一帧为：

```text
COBS(原始帧头 || payload || CRC32C) || 0x00
```

解码后的最大帧长为 256 字节；最大 payload 为 234 字节。COBS 编码后连同结束符的缓冲上限为 259 字节。接收端必须以 `0x00` 为帧边界，不能依赖 UART IDLE 恰好对应一帧。

### 3.1 固定帧头

| 偏移 | 长度 | 类型 | 字段 | 定义 |
|---:|---:|---|---|---|
| 0 | 2 | `uint16` | `magic` | 固定 `0xA55A`，线上字节为 `5A A5` |
| 2 | 1 | `uint8` | `version` | 协议主版本，当前为 1 |
| 3 | 1 | `uint8` | `message_type` | 消息 ID |
| 4 | 1 | `uint8` | `flags` | 当前发送端置 0，接收端忽略未知位 |
| 5 | 1 | `uint8` | `reserved` | 必须为 0 |
| 6 | 2 | `uint16` | `sequence` | 发送方递增序号，允许回绕 |
| 8 | 2 | `uint16` | `payload_length` | payload 字节数 |
| 10 | 8 | `uint64` | `timestamp_us` | 发送方单调微秒时间；主机没有可用值时可置 0 |
| 18 | N | bytes | `payload` | 由消息类型定义 |
| 18+N | 4 | `uint32` | `crc32c` | 对偏移 0 至 payload 末尾计算 |

接收端要求解码长度严格等于 `18 + payload_length + 4`。不得把编译器 C 结构体直接放在线上；所有字段都必须逐字节序列化，以避免对齐、填充和 ABI 差异。

### 3.2 CRC32C

使用 CRC-32C/Castagnoli：

| 参数 | 值 |
|---|---|
| 正向多项式 | `0x1EDC6F41` |
| 反射实现多项式 | `0x82F63B78` |
| 初值 | `0xFFFFFFFF` |
| 输入/输出反射 | 是 |
| 最终异或 | `0xFFFFFFFF` |
| 字节序 | CRC 数值以小端写入帧尾 |
| 校验字符串 `123456789` | `0xE3069283` |

CRC 覆盖未经 COBS 编码的固定帧头和 payload，不包括 CRC 字段本身，也不包括结尾 `0x00`。

### 3.3 COBS

COBS 将原始帧中的零字节编码掉，因此 `0x00` 可作为可靠边界。编码块的首字节是到下一零字节（或块尾）的距离；码值 `0xFF` 表示后面有 254 个连续非零字节且不隐含补零。

推荐接收状态机：

```text
for each received byte:
    if byte != 0x00:
        if encoded_length == encoded_capacity:
            discard_current_frame = true
        else if not discard_current_frame:
            append(byte)
        continue

    if discard_current_frame or encoded_length == 0:
        clear_current_frame()
        continue

    decoded = cobs_decode(encoded)
    clear_current_frame()
    if decoded is invalid or decoded.length > 256:
        count_format_error()
        continue
    if header/length/magic is invalid:
        count_format_error()
        continue
    if crc32c(decoded_without_crc) != received_crc:
        count_crc_error()
        continue
    dispatch_complete_frame(decoded)
```

DMA IDLE、半满或全满事件只负责通知线程读取新增字节；COBS 解帧、CRC 和消息分发均在线程中完成。

## 4. 消息总表

| ID | 名称 | 方向 | payload | 建议频率/触发 | 响应 |
|---:|---|---|---:|---|---|
| `0x01` | `HELLO_REQ` | 主机→MCU | 0 | 建链/重连 | `HELLO_INFO` |
| `0x02` | `TIME_SYNC_REQ` | 主机→MCU | 8 | 1–10 Hz，按上位机需要 | `TIME_SYNC_RESP` |
| `0x10` | `ARM_REQUEST` | 主机→MCU | 4 | 人工使能前一次 | `ACK` |
| `0x11` | `DISARM` | 主机→MCU | 0 | 停车/退出 | `ACK` |
| `0x12` | `CMD_VEL` | 主机→MCU | 12 | 正常 50 Hz | 仅错误时 `ACK` |
| `0x13` | `RESET_ODOM` | 主机→MCU | 0 | 停车且需要重置时 | `ACK` |
| `0x14` | `CLEAR_FAULT_REQUEST` | 主机→MCU | 0 | 故障条件消失后 | `ACK` |
| `0x80` | `ACK` | MCU→主机 | 8 | 命令响应 | — |
| `0x81` | `HELLO_INFO` | MCU→主机 | 16 | `HELLO_REQ` 后 | — |
| `0x82` | `TIME_SYNC_RESP` | MCU→主机 | 24 | `TIME_SYNC_REQ` 后 | — |
| `0x90` | `ODOM_STATE` | MCU→主机 | 52 | 50 Hz | — |
| `0x91` | `IMU_STATE` | MCU→主机 | 44 | 200 Hz | — |
| `0x92` | `IMU_DEBUG` | MCU→主机 | 24 | 20 Hz，可丢弃 | — |
| `0x93` | `SYSTEM_STATUS` | MCU→主机 | 36 | 10 Hz | — |
| `0x94` | `FAULT_EVENT` | MCU→主机 | 12 | 新故障/故障变化 | — |

## 5. 主机到 MCU 消息

### 5.1 `HELLO_REQ` (`0x01`)

payload 长度为 0。MCU 校验成功后进入 `REMOTE_DISARMED` 并返回 `HELLO_INFO`。若请求帧的主版本不是 1，MCU可返回版本错误信息，但禁止 ARM。

### 5.2 `TIME_SYNC_REQ` (`0x02`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 8 | `uint64` | `t1_host_ns` | 主机单调/ROS 时间，ns |

`TIME_SYNC_RESP` 原样回显 `t1_host_ns`，并加入 MCU 接收和发送时间。主机可用 NTP 风格的四时间戳方法估计偏移和往返时延；MCU 不主动修改其单调时钟。

### 5.3 `ARM_REQUEST` (`0x10`)

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 4 | `uint32` | `boot_id`，必须等于本次 `HELLO_INFO` 返回值 |

配置有效且处于 `REMOTE_DISARMED` 时，MCU进入 `REMOTE_ARM_PENDING`，打开 10 s 确认窗口并返回 `ACK_PENDING`。操作者必须在窗口内短按 K2；确认成功后 MCU产生本次 ARM 唯一 token，并通过随后 `SYSTEM_STATUS` 的 `arm_token` 字段上报。窗口超时后返回 `REMOTE_DISARMED`，需要重新申请。

当前工程因电机/编码器后端未绑定且底盘参数为零会返回 `ACK_DENIED_CONFIG`，这是安全行为。

### 5.4 `DISARM` (`0x11`)

payload 长度为 0。无论当前是否已使能，MCU都将目标轮速置零、执行安全停车并使本次 token 失效。

### 5.5 `CMD_VEL` (`0x12`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `uint32` | `arm_token` | — |
| 4 | 4 | `float32` | `linear_x_mps` | m/s |
| 8 | 4 | `float32` | `angular_z_radps` | rad/s |

有效条件：状态为 `REMOTE_ARMED`、token 匹配、长度严格为 12、两个浮点值均为有限数、序号比上一个速度命令更新。速度命令采用覆盖式最新值邮箱，不排队执行历史轨迹。

差速轮目标为：

```text
left  = linear_x - angular_z * wheel_base / 2
right = linear_x + angular_z * wheel_base / 2
```

若有限命令超出整车或轮速上限，固件会按同一比例缩小左右轮目标，保持曲率，并在状态中置 `command_saturated`。NaN、Inf、错误 token、错误长度或过期/重复序号不会进入控制环。正常高频命令不逐帧 ACK；错误命令返回 `ACK`，避免 ACK 流量挤占遥测。

上位机正常发送频率为 50 Hz。最后一个有效 `CMD_VEL` 超过 250 ms 后，MCU立即安全停车并锁存 `FAULT_COMM_TIMEOUT`。因此上位机不能把低频“最后速度保持”当作控制方式。

### 5.6 `RESET_ODOM` (`0x13`)

payload 长度为 0。仅在非 `REMOTE_ARMED` 状态接受；清零编码器累计基准、权威平面里程计和独立 IMU 调试积分。

### 5.7 `CLEAR_FAULT_REQUEST` (`0x14`)

payload 长度为 0。该消息表达上位机的清故障意图，但不会绕过现场确认。故障源消失后，操作者仍需长按 K2；清除后回到 `REMOTE_DISARMED`，旧 ARM token 失效，必须重新 ARM。

## 6. MCU 到主机消息

### 6.1 `ACK` (`0x80`)

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 2 | `uint16` | `request_sequence` |
| 2 | 1 | `uint8` | `request_type` |
| 3 | 1 | `uint8` | `result` |
| 4 | 4 | `uint32` | `arm_token`，无有效 token 时为 0 |

结果码：

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | `ACK_OK` | 已完成 |
| 1 | `ACK_PENDING` | 已接受，等待 K2 或后续条件 |
| 2 | `ACK_DENIED_STATE` | 当前状态不允许 |
| 3 | `ACK_DENIED_CONFIG` | 硬件/底盘配置无效 |
| 4 | `ACK_BAD_PAYLOAD` | 长度或字段非法 |
| 5 | `ACK_BAD_TOKEN` | boot_id 或 ARM token 错误 |
| 6 | `ACK_UNSUPPORTED` | 未知或未实现消息 |
| 7 | `ACK_BUSY` | 资源正忙 |
| 8 | `ACK_VERSION_MISMATCH` | 协议主版本不兼容 |

### 6.2 `HELLO_INFO` (`0x81`)

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 1 | `uint8` | `protocol_version` |
| 1 | 1 | `uint8` | `fw_major` |
| 2 | 1 | `uint8` | `fw_minor` |
| 3 | 1 | `uint8` | `fw_patch` |
| 4 | 4 | `uint32` | `capabilities` |
| 8 | 4 | `uint32` | `boot_id` |
| 12 | 1 | `uint8` | `config_valid` |
| 13 | 1 | `uint8` | `remote_state` |
| 14 | 1 | `uint8` | `peer_version_echo` |
| 15 | 1 | `uint8` | reserved |

`capabilities` 位 0～3 依次表示电机、编码器、IMU、OLED 后端已绑定。能力位表示固件构建/板级绑定情况，不等于传感器当前健康状态。

### 6.3 `TIME_SYNC_RESP` (`0x82`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 8 | `uint64` | `t1_host_ns` | ns |
| 8 | 8 | `uint64` | `t2_mcu_rx_us` | µs |
| 16 | 8 | `uint64` | `t3_mcu_tx_us` | µs |

### 6.4 `ODOM_STATE` (`0x90`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 8 | `int64` | `left_ticks` | tick |
| 8 | 8 | `int64` | `right_ticks` | tick |
| 16 | 4 | `float32` | `left_speed_mps` | m/s |
| 20 | 4 | `float32` | `right_speed_mps` | m/s |
| 24 | 4 | `float32` | `x_m` | m |
| 28 | 4 | `float32` | `y_m` | m |
| 32 | 4 | `float32` | `yaw_rad` | rad |
| 36 | 4 | `float32` | `linear_mps` | m/s |
| 40 | 4 | `float32` | `angular_radps` | rad/s |
| 44 | 4 | `float32` | `path_length_m` | m |
| 48 | 4 | `uint32` | `status_flags` | 位标志 |

里程计状态位：bit0 `VALID`、bit1 `IMU_FUSED`、bit2 `DEGRADED_IMU`、bit3 `COMMAND_SATURATED`。轮径、编码器 PPR、减速比或轮距为零时不得把里程计标为有效。

### 6.5 `IMU_STATE` (`0x91`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0/4/8 | 各4 | `float32` | `accel_x/y/z` | m/s² |
| 12/16/20 | 各4 | `float32` | `gyro_x/y/z` | rad/s |
| 24 | 4 | `float32` | `temperature` | °C |
| 28/32/36 | 各4 | `float32` | `roll/pitch/yaw` | rad |
| 40 | 4 | `uint32` | `status_flags` | 位标志 |

IMU 状态位：bit0 `VALID`、bit1 `CALIBRATING`、bit2 `CALIBRATED`、bit3 `NOT_FOR_NAVIGATION`。上电后固件要求约 2 s 静止样本并检查均值/方差；校准完成前上位机应将姿态数据视为未就绪。

### 6.6 `IMU_DEBUG` (`0x92`)

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `float32` | `velocity_x_mps` | m/s |
| 4 | 4 | `float32` | `velocity_y_mps` | m/s |
| 8 | 4 | `float32` | `position_x_m` | m |
| 12 | 4 | `float32` | `position_y_m` | m |
| 16 | 4 | `float32` | `yaw_rad` | rad |
| 20 | 4 | `uint32` | `status_flags` | 位标志 |

该字段复用 IMU 状态位：通常含 bit0 `VALID` 和 bit3 `NOT_FOR_NAVIGATION`。零速更新由固件内部执行，当前协议不单独上报 ZUPT 位。这是漂移观察和算法实验接口，不能用于 `/wheel/odometry`、`/tf` 或路径规划。

### 6.7 `SYSTEM_STATUS` (`0x93`)

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 1 | `uint8` | `remote_state` |
| 1 | 1 | `uint8` | `config_valid` |
| 2 | 1 | `uint8` | `command_saturated` |
| 3 | 1 | `uint8` | reserved |
| 4 | 4 | `uint32` | `fault_code` |
| 8 | 4 | `uint32` | `uptime_ms` |
| 12 | 4 | `uint32` | `command_age_ms`；无有效命令时为 `0xFFFFFFFF` |
| 16 | 4 | `uint32` | `crc_errors` |
| 20 | 4 | `uint32` | `format_errors` |
| 24 | 4 | `uint32` | `rx_overflows`（协议解码与 UART 溢出累计） |
| 28 | 4 | `uint32` | `tx_drops` |
| 32 | 4 | `uint32` | `arm_token`；非 ARMED 时为 0 |

远程状态数值：0 `REMOTE_DISCONNECTED`、1 `REMOTE_DISARMED`、2 `REMOTE_ARM_PENDING`、3 `REMOTE_ARMED`、4 `REMOTE_FAULT`。

### 6.8 `FAULT_EVENT` (`0x94`)

| 偏移 | 长度 | 类型 | 字段 |
|---:|---:|---|---|
| 0 | 4 | `uint32` | `fault_code` |
| 4 | 4 | `uint32` | `timestamp_ms` |
| 8 | 4 | `uint32` | `detail`，故障相关补充值 |

故障包优先级高于 ACK 和周期遥测。串口拥堵时固件优先保留故障、ACK、状态、里程计和 IMU；低优先级 `IMU_DEBUG` 可以丢弃。

## 7. 会话、安全状态与典型时序

### 7.1 建链与 ARM

```text
ROS/RK3588                         STM32H743                    操作者
    | HELLO_REQ                        |
    |--------------------------------->| DISCONNECTED→DISARMED
    | HELLO_INFO(boot_id, config)      |
    |<---------------------------------|
    | ARM_REQUEST(boot_id)             |
    |--------------------------------->| DISARMED→ARM_PENDING
    | ACK_PENDING                      |
    |<---------------------------------|                         短按 K2
    |                                  |<---------------------------|
    | SYSTEM_STATUS(ARMED, token)      |
    |<---------------------------------|
    | CMD_VEL(token, v, w), 50 Hz      |
    |--------------------------------->|
```

启动上位机时必须先检查 `config_valid`。不能通过重发 ARM 或伪造 token 绕过后端未绑定、底盘参数为零等安全检查。

### 7.2 正常停车与现场急停

- 正常停车：上位机先连续发送若干零速度 `CMD_VEL`，再发 `DISARM`。
- 通信超时：250 ms 无有效速度命令，MCU安全停车并进入故障。
- 现场急停：`REMOTE_ARMED` 时 K2 按下边沿立即调用安全停车，不等待消抖任务或上位机确认。
- MCU 复位或重新上电：`boot_id`、token 均变化；上位机必须丢弃旧会话并重新 HELLO/ARM。

### 7.3 清故障和重连

```text
host:  stop publishing nonzero cmd_vel
host:  CLEAR_FAULT_REQUEST
MCU:   ACK_PENDING or state-dependent ACK
user:  after physical fault disappears, long-press K2
MCU:   REMOTE_FAULT -> REMOTE_DISARMED, token=0
host:  HELLO_REQ (recommended), then ARM_REQUEST and K2 confirmation again
```

超过约 1 s 没有任何有效协议帧时，固件可将链路状态退回 `REMOTE_DISCONNECTED`。重连不能恢复旧 token。

### 7.4 时间同步

主机记录发送时刻 `t1`，收到响应时记录 `t4`。响应提供 MCU 的 `t2` 和 `t3`。主机应过滤高往返时延样本，并维护 MCU 微秒时钟到 ROS 时间的偏移；不要把 MCU 启动时间直接当作 Unix 时间。32 位 HAL tick 回绕已由固件的 64 位单调时间层处理。

## 8. 序号、重复包和错误处理

- 每个发送方向维护独立的 16 位递增 `sequence`；自然从 `65535` 回绕到 0。
- `CMD_VEL` 使用带回绕的“新于”比较；重复或过旧命令不得刷新控制看门狗。
- 对可重试管理命令，上位机应使用 ACK 中的 `request_sequence` 和 `request_type` 配对响应；超时重试应受次数限制。
- 未知消息：返回 `ACK_UNSUPPORTED`，不改变控制状态。
- 错误 payload 长度：返回 `ACK_BAD_PAYLOAD`；NaN/Inf 也按非法 payload 处理。
- CRC 错误：静默丢弃并计数，不能根据不可信头部发送 ACK。
- COBS、魔数、保留字段或总长度错误：丢弃并计入格式错误。
- 编码帧超长或 DMA 环形缓冲追赶：丢弃到下一个 `0x00` 重新同步，并上报溢出计数；严重 UART 溢出可锁存通信故障。
- 主版本不兼容：仅允许返回用于诊断的 HELLO/错误结果，禁止 ARM 和运动命令。
- 收到坏帧后不得沿用其中的 token、速度或时间戳。

## 9. ROS 2 Humble 映射建议

STM32 只负责硬实时采样、轮速闭环、安全停车和底层状态；RK3588 负责 ROS 2 节点、坐标变换、导航、规划、视觉和任务策略。建议在 RK3588 编写一个串口桥接节点：

| ROS 2 接口 | 方向 | 协议来源/目标 | 建议类型与说明 |
|---|---|---|---|
| `/cmd_vel` | ROS→MCU | `CMD_VEL` | `geometry_msgs/msg/Twist`；只用 `linear.x`、`angular.z` |
| `/wheel/odometry` | MCU→ROS | `ODOM_STATE` | `nav_msgs/msg/Odometry` |
| `/tf` | MCU数据→ROS | `ODOM_STATE` | 广播 `odom -> base_link`；只能有一个权威发布者 |
| `/imu/data_raw` | MCU→ROS | `IMU_STATE` 原始量 | `sensor_msgs/msg/Imu`，姿态协方差首项可置 -1 |
| `/imu/data` | MCU→ROS | `IMU_STATE` 姿态 | `sensor_msgs/msg/Imu` |
| `/joint_states` | MCU→ROS | tick/轮速换算 | `sensor_msgs/msg/JointState` |
| `/diagnostics` | MCU→ROS | STATUS/FAULT | `diagnostic_msgs/msg/DiagnosticArray` |

推荐 QoS：

- `/cmd_vel`：Keep Last 1、Best Effort、Volatile；桥接节点内部仍必须以 50 Hz 刷新 MCU 命令。
- 里程计、IMU、joint states：Sensor Data QoS（Best Effort、较小队列）；若链路后另有可靠传输层，可按系统实测调整。
- `/diagnostics`：Reliable、Keep Last 10。
- 静态 TF 使用 `/tf_static` 的 Transient Local；动态 `odom -> base_link` 使用普通 `/tf`。

ROS 桥接节点必须限制输入速度、拒绝非有限值、监测串口断开，并在退出前发送零速度和 `DISARM`。但这些上位机检查不能替代 MCU 的 token 和 250 ms 看门狗。

## 10. 黄金测试向量

以下均为线上完整字节流，已包含 COBS 和结尾 `00`。序号和时间戳按说明固定。

### 10.1 HELLO_REQ

协议 v1，消息 `0x01`，序号 1，时间戳 0，空 payload：

```text
05 5A A5 01 01 01 02 01 01 01 01 01 01 01 01 01 01 01 05 D0 B5 F9 AB 00
```

### 10.2 零速度 CMD_VEL

协议 v1，消息 `0x12`，序号 2，时间戳 0，token `0x12345678`，线速度和角速度均为 `0.0f`：

```text
05 5A A5 01 12 01 02 02 02 0C 01 01 01 01 01 01 01 01 05 78 56 34 12 01 01 01 01 01 01 01 05 17 78 7C 17 00
```

### 10.3 CRC 错误帧

在上一条已编码帧中把消息类型从 `0x12` 改为 `0x13`，但故意保留旧 CRC。接收端必须报 CRC 错误且不得执行 `RESET_ODOM`：

```text
05 5A A5 01 13 01 02 02 02 0C 01 01 01 01 01 01 01 01 05 78 56 34 12 01 01 01 01 01 01 01 05 17 78 7C 17 00
```

这些向量也由 `Tests/protocol_vectors.c` 生成，便于主机端实现与固件实现交叉校验。

## 11. 上位机实现最小检查清单

1. 串口以 raw 方式打开，禁止 CR/LF 转换和软件流控。
2. 按 `0x00` 分帧，做 COBS 解码、严格长度检查和 CRC32C 校验。
3. HELLO 后保存本次 `boot_id`；发现变化立即清除 token 和控制状态。
4. 仅在 `config_valid=1` 时允许操作者发起 ARM。
5. 从 ARMED 状态包读取 token，以 50 Hz 发送最新 `/cmd_vel`。
6. 超过本地命令有效期时主动发送零速度；节点退出或串口异常时尽力 `DISARM`。
7. 对 MCU 时间戳做时间同步，不把接收时刻简单替代采样时刻。
8. 只用 `ODOM_STATE` 发布权威里程计；明确隔离 `IMU_DEBUG`。
9. 将 CRC、格式、溢出、通信超时和硬件降级状态发布到 `/diagnostics`。
