# UART 消息类型详细说明

本文档说明当前版本 **v1.2.22** 中 RK3588/ROS 2 上位机与 STM32H743 下位机使用的消息。协议标识为 `1`。当前协议采用 `55 AA + TYPE + LENGTH + PAYLOAD + CRC8` 帧，帧无序号、无通用时间戳；帧封装和 CRC 算法见 [UART_PROTOCOL.md](UART_PROTOCOL.md)。UART4语音模块帧不属于ROS协议，定义见[README.md](README.md)。

本版本的完整消息集合见下表，覆盖建链、使能、速度控制、应答、状态和传感器遥测。

## 1. 通用约定

- Payload 偏移从 Payload 第一个字节开始计算，不含 `55 AA`、TYPE、LENGTH 和 CRC8。
- `uint16/uint32/uint64` 和有符号整数均为小端序、二进制补码。
- `float32` 为 IEEE-754 单精度小端序；上位机必须拒绝 NaN/Inf 控制量。
- Payload 最大 128 字节；各消息必须严格检查本文规定的长度。
- 不直接映射 C/C++ 结构体，避免对齐和填充差异。
- 管理命令同一时刻只发送一个等待 ACK；合法 `CMD_VEL` 不逐帧 ACK。
- ROS 坐标遵循 REP-103：X 向前、Y 向左、Z 向上，绕 +Z 逆时针为正。

## 2. 消息总览

| ID | 名称 | 方向 | Payload 长度 | 触发/频率 |
|---:|---|---|---:|---|
| `0x01` | `HELLO_REQ` | 主机→MCU | 1 | 建链、重连 |
| `0x10` | `ARM_REQUEST` | 主机→MCU | 4 | 请求进入 ARMED |
| `0x11` | `DISARM` | 主机→MCU | 0 | 主动停车 |
| `0x12` | `CMD_VEL` | 主机→MCU | 8 | 50 Hz |
| `0x80` | `ACK` | MCU→主机 | 2 | 管理命令响应、错误 CMD |
| `0x81` | `HELLO_INFO` | MCU→主机 | 7 | HELLO 响应 |
| `0x90` | `ODOM_STATE` | MCU→主机 | 21 | 50 Hz |
| `0x91` | `IMU_STATE` | MCU→主机 | 29 | 200 Hz |
| `0x92` | `IMU_DEBUG` | MCU→主机 | 21 | 20 Hz，可丢弃 |
| `0x93` | `SYSTEM_STATUS` | MCU→主机 | 7 | 10 Hz |

## 3. 主机发送给 MCU

### 3.1 `HELLO_REQ`（`0x01`）

#### 作用

串口打开、MCU 复位或重连后由上位机发送。它只协商协议标识，不会使能电机，也不会绕过实体 K2。

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 取值 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `protocol_id` | 当前必须为 `1` |

#### MCU 行为

1. 长度不是 1 时返回 `ACK(HELLO_REQ, ACK_BAD_PAYLOAD)`。
2. 长度正确时返回 `HELLO_INFO`。
3. `protocol_id==1` 时记录链路已兼容；不匹配时仍返回 `HELLO_INFO`，并额外返回 `ACK_VERSION_MISMATCH`。
4. 版本不匹配不会允许后续 ARM。

#### 黄金帧

```text
55 AA 01 01 01 79
```

CRC 计算范围是 `01 01 01`。

### 3.2 `ARM_REQUEST`（`0x10`）

#### 作用

请求 MCU 从 `REMOTE_READY` 进入 `REMOTE_ARMED`。4 字节参数是最近一次 `HELLO_INFO` 返回的 `boot_id`，用来避免 MCU 重启后误用旧会话；它不是密码学认证。

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 4 | `uint32` | `boot_id` | 必须与当前会话的 HELLO_INFO 一致 |

#### 接受条件

- 已经成功完成协议兼容的 HELLO。
- 操作者已短按 K2，使状态为 `REMOTE_READY`。
- 当前没有锁存故障。
- 电机、编码器后端已绑定，轮径、轮距、PPR、减速比等配置有效。
- Payload 长度严格为 4，boot_id 完全匹配。

#### 响应

| 条件 | ACK 结果 |
|---|---|
| 成功进入 ARMED | `ACK_OK` |
| 未完成兼容 HELLO | `ACK_VERSION_MISMATCH` |
| 长度错误 | `ACK_BAD_PAYLOAD` |
| 状态错误、boot_id 错误或已有故障 | `ACK_DENIED_STATE` |
| 硬件绑定或机械参数无效 | `ACK_DENIED_CONFIG` |

ARM 成功只打开速度命令通道，不会自动输出非零 PWM。上位机应立即开始 50 Hz 发送 `CMD_VEL`，包括零速度帧。

### 3.3 `DISARM`（`0x11`）

#### 作用与 Payload

Payload 必须为空（`LENGTH=0`）。收到后 MCU 立即清零左右轮目标、清 PID 积分、执行 `Motor_StopSafe()` 并回复 `ACK_OK`。

#### 状态行为

| 收到前状态 | 处理后状态 |
|---|---|
| `REMOTE_DISABLED` | 保持 `REMOTE_DISABLED` |
| `REMOTE_READY` | 保持 `REMOTE_READY` |
| `REMOTE_ARMED` | 回到 `REMOTE_READY` |
| `REMOTE_FAULT` | 保持 `REMOTE_FAULT`，但仍然停车 |

Payload 非空返回 `ACK_BAD_PAYLOAD`。DISARM 是幂等停车命令，不负责清除故障；故障恢复仍由实体 K2 长按完成。

### 3.4 `CMD_VEL`（`0x12`）

#### 作用

对应 ROS 2 `geometry_msgs/Twist` 的 `linear.x` 和 `angular.z`。MCU 根据差速模型计算左右轮目标速度，并由速度闭环产生 PWM。

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 单位 | 正方向 |
|---:|---:|---|---|---|---|
| 0 | 4 | `float32` | `linear_x_mps` | m/s | 正值向前 |
| 4 | 4 | `float32` | `angular_z_radps` | rad/s | 正值左转 |

差速计算为：

```text
left_target  = linear_x - angular_z * wheel_base / 2
right_target = linear_x + angular_z * wheel_base / 2
```

#### 接受和限幅

- 长度必须为 8，两个数必须有限。
- 只有 `REMOTE_ARMED` 接受控制；其他状态不更新命令邮箱，并返回 `ACK_DENIED_STATE`。
- 有限但超出最大线速度、角速度或轮速的命令按同一比例缩放，保持曲率；`SYSTEM_STATUS.command_saturated` 置位。
- NaN/Inf 或非法格式返回 `ACK_BAD_PAYLOAD`，并锁存 `FAULT_INVALID_COMMAND`。
- 合法高速 CMD 不返回 ACK，只有错误帧才返回 ACK，避免 50 Hz 双向流量膨胀。

#### 看门狗和黄金帧

推荐每 20 ms（50 Hz）发送一次。只有成功接受的帧刷新看门狗；连续 250 ms 没有成功帧会立即执行安全停止并锁存 `FAULT_COMM_TIMEOUT`。零速度黄金帧为：

```text
55 AA 12 08 00 00 00 00 00 00 00 00 83
```

## 4. MCU 发送给主机

### 4.1 `ACK`（`0x80`）

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `request_type` | 被响应的主机消息 ID |
| 1 | 1 | `uint8` | `result` | 结果码 |

#### 结果码

| 值 | 名称 | 含义 |
|---:|---|---|
| 0 | `ACK_OK` | 命令已接受 |
| 1 | `ACK_DENIED_STATE` | 当前状态或会话条件不允许 |
| 2 | `ACK_DENIED_CONFIG` | 硬件绑定或底盘参数无效 |
| 3 | `ACK_BAD_PAYLOAD` | 长度、格式或数值错误 |
| 4 | `ACK_UNSUPPORTED` | MCU 不支持该消息 ID |
| 5 | `ACK_BUSY` | 资源暂时忙（当前路径很少使用） |
| 6 | `ACK_VERSION_MISMATCH` | HELLO 协议标识不兼容 |

协议没有序号，主机按 `request_type` 匹配 ACK，并在收到 ACK 或超时后再发送下一条管理命令。合法 `CMD_VEL` 没有 ACK 是正常行为。

### 4.2 `HELLO_INFO`（`0x81`，7 字节）

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `protocol_id` | MCU 当前协议标识，当前为 1 |
| 1 | 1 | `uint8` | `capabilities` | 已绑定硬件位图 |
| 2 | 4 | `uint32` | `boot_id` | 本次启动标识 |
| 6 | 1 | `uint8` | `remote_state` | 当前远程状态 |

Capabilities 为 8 位位图：bit0=MOTOR，bit1=ENCODER，bit2=IMU，bit3=OLED；bit4～7 当前未定义并忽略。remote_state 为 0 `REMOTE_DISABLED`、1 `REMOTE_READY`、2 `REMOTE_ARMED`、3 `REMOTE_FAULT`。

表中 7 字节即为 HELLO_INFO 的完整 Payload。配置是否允许 ARM 不在本帧单独报告，必须以 `ARM_REQUEST` 的 ACK 结果为准。固件版本只作为构建和现场记录信息，不通过此帧发送。

### 4.3 `ODOM_STATE`（`0x90`，21 字节）

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `float32` | `x_m` | m |
| 4 | 4 | `float32` | `y_m` | m |
| 8 | 4 | `float32` | `yaw_rad` | rad |
| 12 | 4 | `float32` | `linear_mps` | m/s |
| 16 | 4 | `float32` | `angular_radps` | rad/s |
| 20 | 1 | `uint8` | `status_flags` | 位图 |

本消息不携带编码器累计计数，不能直接恢复左右轮关节位置或轮速；`x/y/yaw/linear/angular` 可用于 `nav_msgs/Odometry`。`status_flags` 为 8 位位图，bit0 表示里程计有效，bit1 表示融合陀螺仪，bit2 表示 IMU 降级为纯编码器，其余位当前保留并应忽略。

### 4.4 `IMU_STATE`（`0x91`，29 字节）

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0/4/8 | 12 | `float32×3` | `accel_x/y/z_mps2` | m/s² |
| 12/16/20 | 12 | `float32×3` | `gyro_x/y/z_radps` | rad/s |
| 24 | 4 | `float32` | `relative_yaw_rad` | rad |
| 28 | 1 | `uint8` | `status_flags` | 位图 |

`status_flags` 为 8 位位图。status bit0 表示数据有效，bit1 表示校准中，bit2 表示校准完成，其余位当前保留并应忽略。无磁力计时 yaw 是上电后的相对航向，会随时间漂移。

### 4.5 `IMU_DEBUG`（`0x92`，21 字节）

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0/4 | 8 | `float32×2` | `velocity_x/y_mps` | m/s |
| 8/12 | 8 | `float32×2` | `position_x/y_m` | m |
| 16 | 4 | `float32` | `relative_yaw_rad` | rad |
| 20 | 1 | `uint8` | `status_flags` | 位图 |

该消息只观察纯惯性积分漂移，`status_flags` 为 8 位位图，必须带 `NOT_FOR_NAVIGATION` 标志，不能发布 `odom -> base_link`、不能作为 Nav2 输入、不能参与电机控制。它是最低优先级遥测，串口拥堵时允许丢弃。

### 4.6 `SYSTEM_STATUS`（`0x93`，7 字节）

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 单位 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `remote_state` | 枚举 |
| 1 | 1 | `uint8` | `command_saturated` | bool |
| 2 | 1 | `uint8` | `fault_code` | 枚举 |
| 3 | 4 | `uint32` | `communication_errors` | 次 |

本帧使用紧凑的 7 字节布局，`fault_code` 为 8 位枚举值，当前定义的故障码均不超过 255。32 位 `communication_errors` 字段从偏移 3 开始，必须按字节读取。它是四类通信统计的汇总值：CRC 错误、格式错误、接收溢出和发送丢弃；MCU 启动后累计，超过 `uint32` 范围时饱和。故障码和故障状态由该帧周期携带。

#### 常用 fault_code

`0` 为 `FAULT_NONE`；`13` 为 `FAULT_COMM_TIMEOUT`；`14` 为 `FAULT_PROTOCOL`；`15` 为 `FAULT_INVALID_COMMAND`；`16` 为 `FAULT_UART_RX_OVERFLOW`。其余枚举见 `Components/Inc/car_types.h`，上位机遇到未知值应保留原数值并显示为未知故障。

## 5. 典型时序

### 5.1 建链和控制

```text
主机                                MCU
 |--- HELLO_REQ(protocol_id=1) ------->|
 |<-- HELLO_INFO(7 bytes) -------------|
 |                                     | 操作者短按 K2
 |<-- SYSTEM_STATUS(READY) ------------|
 |--- ARM_REQUEST(boot_id) ------------>|
 |<-- ACK(ARM_REQUEST, ACK_OK) ---------|
 |--- CMD_VEL(v,w) -------------------->| 每20 ms
 |<-- ODOM_STATE -----------------------| 目标50 Hz
 |<-- IMU_STATE ------------------------| 目标200 Hz
```

### 5.2 正常停车

主机可以先发送零速度 `CMD_VEL(0,0)`，再发送空 Payload 的 `DISARM`。收到 `ACK_OK` 后 MCU 位于 `READY`，电机目标和 PID 积分均已清零。

### 5.3 命令超时

```text
最后一帧有效 CMD_VEL
        -> 250 ms 无新有效帧
        -> Motor_StopSafe()
        -> 远程状态 REMOTE_FAULT
        -> SYSTEM_STATUS 携带 FAULT_COMM_TIMEOUT
```

故障源消失后，操作者长按 K2 至少 1.2 s，状态回到 `DISABLED`；再短按 K2 进入 `READY`，上位机重新 ARM。UART 中没有清故障请求帧。

## 6. MCU 发送调度

`CommTxTask` 当前优先级为：

```text
已排队 ACK / HELLO_INFO
    > SYSTEM_STATUS
    > ODOM_STATE
    > IMU_STATE
    > IMU_DEBUG
```

故障不再单独抢占发送队列，而是由 10 Hz `SYSTEM_STATUS` 携带；因此上位机应持续接收该消息，不能只等待一次性故障通知。拥堵时允许降低 IMU_DEBUG 实际频率，但不得停止控制接收和安全状态处理。

## 7. 上位机解析清单

1. 检查帧头、长度和 CRC8。
2. 按 TYPE 检查精确 Payload 长度：HELLO 7、ODOM 21、IMU 29、IMU_DEBUG 21、STATUS 7。
3. 采用小端序读取整数和 float32，并拒绝控制 Payload 中的 NaN/Inf。
4. 未知 TYPE 的合法帧返回/记录 `ACK_UNSUPPORTED`；未知状态枚举和能力位保留原值。
5. 只接受消息总览中定义的当前消息 ID；其他 ID 按未知类型处理。
6. `/diagnostics` 以 `SYSTEM_STATUS.remote_state` 和 `fault_code` 为准；`fault_code!=0` 或状态为 FAULT 时报告 ERROR。
7. `IMU_DEBUG` 仅记录调试，禁止用于导航和 TF。

## 8. ROS 2 接口映射

| ROS 2 接口 | UART 消息 | 处理建议 |
|---|---|---|
| `/cmd_vel` | `CMD_VEL` | 50 Hz 发送最新值，ROS 超时则发零或 DISARM |
| `/wheel/odometry` | `ODOM_STATE` | 发布 `nav_msgs/Odometry` |
| `/tf`（`odom -> base_link`） | `ODOM_STATE` | 由 x、y、yaw 生成平面 TF |
| `/imu/data_raw` | `IMU_STATE` | 发布加速度和角速度 |
| `/imu/data` | `IMU_STATE` | 使用相对 yaw；无绝对航向 |
| `/joint_states` | — | 本版本 ODOM 不含轮计数，暂不直接提供轮关节状态 |
| `/diagnostics` | `SYSTEM_STATUS` | 周期状态、统计和故障码 |
