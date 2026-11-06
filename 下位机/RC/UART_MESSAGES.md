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
| `0x13` | `MOTION_ACTION` | 主机→MCU | 8 | 离散动作 |
| `0x14` | `SPEAK_AUDIO` | 主机→MCU | 1 | 请求UART4播放音频 |
| `0x80` | `ACK` | MCU→主机 | 2 | 管理命令响应、错误 CMD |
| `0x81` | `HELLO_INFO` | MCU→主机 | 7 | HELLO 响应 |
| `0x90` | `ODOM_STATE` | MCU→主机 | 21 | 50 Hz |
| `0x91` | `IMU_STATE` | MCU→主机 | 29 | 200 Hz |
| `0x92` | `IMU_DEBUG` | MCU→主机 | 21 | 20 Hz，可丢弃 |
| `0x93` | `SYSTEM_STATUS` | MCU→主机 | 7 | 10 Hz |
| `0x95` | `RFID_CARD` | MCU→主机 | 3 | 10 Hz |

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

请求 MCU 进入 `REMOTE_ARMED`。4 字节参数是最近一次 `HELLO_INFO` 返回的 `boot_id`，用来避免 MCU 重启后误用旧会话；配置有效且已上电 ARMED 时该请求幂等成功。

#### Payload

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 4 | `uint32` | `boot_id` | 必须与当前会话的 HELLO_INFO 一致 |

#### 接受条件

- 已经成功完成协议兼容的 HELLO。
- MCU 已完成兼容 HELLO；配置有效时正常上电即为 `REMOTE_ARMED`，不需要 K2 解锁。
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
- NaN/Inf或非法格式返回`ACK_BAD_PAYLOAD`，单个坏命令不锁存故障。
- 合法高速 CMD 不返回 ACK，只有错误帧才返回 ACK，避免 50 Hz 双向流量膨胀。

#### 命令和黄金帧

推荐每20ms（50Hz）发送一次以保持控制更新。成功接受的帧会更新最新目标速度；短暂丢帧时下位机最多沿用300ms，超过保持时间后自动零速但不进入`FAULT`。零速度黄金帧为：

```text
55 AA 12 08 00 00 00 00 00 00 00 00 83
```

### 3.5 `MOTION_ACTION`（`0x13`）

ROS 主接口使用离散动作，Payload 固定 8 字节：

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 1 | `action`：`0 STOP`、`1 FORWARD`、`2 BACKWARD`、`3 TURN_LEFT`、`4 TURN_RIGHT`、`5 ROTATE_LEFT`、`6 ROTATE_RIGHT` |
| 1 | 1 | `quarter_turns`：转弯次数 N |
| 2 | 2 | `speed_mmps`：速度绝对值，0 使用 150 mm/s |
| 4 | 4 | `distance_mm`：前进/后退距离，0 表示直到 STOP |

每条动作返回 `ACK`。有限距离前进锁定上电静止校准建立、并由已完成转弯维护的当前方向档位；实时 yaw 只用于反馈，不能在15/20 cm开始时成为新目标。持续前进和后退保持启动时的陀螺仪航向。已完成的左/右转分别把方向档位推进 `+N×90°` / `-N×90°`，到达目标后自动停车；中断或 IMU 故障不推进方向档位。动作执行前必须完成上电静止校准。

### 3.6 `SPEAK_AUDIO`（`0x14`）

请求下位机通过 UART4 语音模块播放一个预录音频。该命令不要求电机处于 `ARMED`，但必须先完成兼容的 `HELLO_REQ` 建链。Payload 固定为 1 字节：

| 偏移 | 长度 | 类型 | 字段 | 取值 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `audio_id` | `1`～`32` |

音频映射：1～12为原巡逻点到达提示，13～22为嫌疑人1～10，23～32为物品1～10。嫌疑人编号`n`使用`12 + n`，物品编号`n`使用`22 + n`（`n`为1～10）。RFID卡号范围仍为1～12。

下位机收到后调用 `Speaker_Speak(audio_id)`，再通过 `ACK` 返回处理结果：

```text
ACK Payload[0] = 0x14
ACK Payload[1] = result
```

`ACK_OK` 表示下位机已经接受并完成 UART4 发送；`ACK_BAD_PAYLOAD` 表示长度或编号非法；`ACK_BUSY` 表示 UART4 发送失败或资源暂忙。该 ACK 不表示语音模块已经播放完成，因为 UART4 当前没有回传线和播放完成反馈。

USART2 的 `SPEAK_AUDIO` 帧仍使用本文档规定的 `55 AA + TYPE + LENGTH + CRC8` 封装；下位机转发到 UART4 时使用语音模块自己的 6 字节帧：

```text
AA 07 02 ID_H ID_L SUM8
```

其中 `SUM8` 是前 5 个字节求和的低 8 位。

## 4. MCU 发送给主机

### `MOTION_RESULT`（`0x94`，11字节）

小端 `<BBBff`：action、quarter_turns、result、final_yaw_rad、target_yaw_rad。
result：0正常完成、1被STOP/新动作/DISARM/故障打断、2运行中IMU不可用。
有限转角和距离动作每次产生一个终态；持续动作没有自动完成通知。
ACK_OK只表示接受，不能替代完成通知。

action=5/6为持续原地左/右转，收到一次就保持到STOP或新动作；同方向、同速度重复发送不重置控制器。
action=1/2且distance=0也采用同样的幂等保持语义。可选50 ms刷新，不要求续发。
3/4保持单次N×90°语义，勿周期重发。详情及香橙派集成限制见 [ORANGEPI_CONTROL.md](ORANGEPI_CONTROL.md)。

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

### 4.7 `RFID_CARD`（`0x95`，3 字节）

UART8 读卡任务已经解析出的结果。本帧无 ACK。未 ARM 也发送。卡号是扇区 0、Block 1 的第 0 字节，有效巡逻点为 `0x01`–`0x0C`。

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | `uint8` | `present` | `1` 当前有卡，`0` 无卡 |
| 1 | 1 | `uint8` | `card_number` | 无卡时为 0 |
| 2 | 1 | `uint8` | `generation` | 新的一次有效识别才加 1，`uint8` 回绕 |

`present==1` 且 `card_number` 在 1–12，并且当前没有握着有效卡，或卡号与上次不同时，`generation` 加 1。同一张有效卡一直在场上时不变。`present==1` 且卡号为 0（认证未完成或字节无效）时不加，也不清除正在握着的卡。`present==0` 只表示离开，不加世代号。上位机用世代号变化识别一次新的到达，本帧不播报、不计分。

## 5. 典型时序

### 5.1 建链和控制

```text
主机                                MCU
 |--- HELLO_REQ(protocol_id=1) ------->|
 |<-- HELLO_INFO(7 bytes) -------------|
 |                                     | 上电进入 ARMED
 |<-- SYSTEM_STATUS(READY) ------------|
 |--- ARM_REQUEST(boot_id) ------------>|
 |<-- ACK(ARM_REQUEST, ACK_OK) ---------|
 |--- CMD_VEL(v,w) -------------------->| 每20 ms
 |<-- ODOM_STATE -----------------------| 目标50 Hz
 |<-- IMU_STATE ------------------------| 目标200 Hz
```

### 5.2 正常停车

主机可以先发送零速度 `CMD_VEL(0,0)`，再发送空 Payload 的 `DISARM`。收到 `ACK_OK` 后 MCU 位于 `READY`，电机目标和 PID 积分均已清零。

### 5.3 命令保持

成功接受的`CMD_VEL`最多保留300ms。期间缺少少量帧会继续沿用旧目标；超过300ms后目标和PID状态清零，但远程状态保持`ARMED`，收到下一条合法速度帧即可继续。`DISARM`、K2短按或显式故障仍会立即停车。

## 6. MCU 发送调度

`CommTxTask` 当前优先级为：

```text
已排队 ACK / HELLO_INFO
    > SYSTEM_STATUS
    > RFID_CARD
    > ODOM_STATE
    > IMU_STATE
    > IMU_DEBUG
```

故障不再单独抢占发送队列，而是由 10 Hz `SYSTEM_STATUS` 携带；因此上位机应持续接收该消息，不能只等待一次性故障通知。拥堵时允许降低 IMU_DEBUG 实际频率，但不得停止控制接收和安全状态处理。

## 7. 上位机解析清单

1. 检查帧头、长度和 CRC8。
2. 按 TYPE 检查精确 Payload 长度：HELLO 7、ODOM 21、IMU 29、IMU_DEBUG 21、STATUS 7、RFID_CARD 3。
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

## 9. 原 UART2 内环调试（历史参考，当前固件已停用）

当前 UART2（PD5/PD6，Link / COM9）已改为承载上述 ROS 二进制协议。以下 ASCII 调参源码保留但不参与当前构建，不能再向 UART2 发送这些 ASCII 命令。

PD5 TX / PD6 RX，921600 baud、8N1，ASCII 命令以换行结束。
UART2 使用中断接收和 256 字节环形缓冲，避免发送遥测时漏收控制命令。
接收硬件错误或缓冲溢出会停止运动、丢弃不完整命令并报告 `ERR,RX`；
这属于显式通信错误处理，不是通信超时看门狗。
`C v w` 直接给速度内环目标并停止角度外环；v 为 mm/s，w 为 mrad/s。
例如 `C 120 0` 两轮同向 120 mm/s，`C -120 0` 后退。
左右差速定义为 `左速度 - 右速度 = -w × 轮距`；轮距为 0.110 m。
`M` 动作会重新启用角度外环；内环调参期间不要同时发送 ROS 动作。
对外的离散方向动作默认速度固定为 150 mm/s；距离参数仍可指定，角度动作每个单位为90°。

| 命令 | 用途 |
|---|---|
| `P kp ki kd` | 总速度（左右平均）PID，非负整数增益 |
| `D kp ki kd` | 左右速度差 PID，非负整数增益 |
| `O kp ki kd` | 角度 PID，输入值除以 1000 |
| `F base slope` | 静摩擦前馈和速度前馈，PWM 千分比及千分比/(m/s) |
| `M 0 0 0 0` | 立即清零目标、PWM 和 PID 积分，不解除使能 |
| `Q` | 立即查询遥测 |

参数只修改 RAM，重新上电恢复固件默认值。合法速度命令持续保持，不会因断开蓝牙自动停车。
实车必须有人在旁能切断电机电源；测试脚本结束时发送 STOP 并检查回读。

遥测 `PID2` 约每 20 ms 尝试发送一次，蓝牙、任务调度可能造成间隔变长；以 MCU tick 为准：

```text
PID2,tick,left_target,right_target,left_measured,right_measured,left_pwm,right_pwm,
speed_target,speed_measured,speed_pid_output,diff_target,diff_measured,diff_pid_output,
angle_active,heading_target,yaw,heading_error,angular_output,gyro_z,imu_flags,state,fault
```

实际为一行。速度单位 mm/s，角度 mrad，角速度 mrad/s，PWM 为有符号千分比。
`tick` 为 1 ms RTOS tick。`speed_target` / `diff_target` 是斜坡处理后实际送入 PID 的目标，
左右目标字段则为请求目标。两组 PID 输出尚未叠加前馈，最终输出见左右 PWM。
旁路时 `angle_active=0`，角度目标/误差/输出清零，但 yaw 和 gyro_z 仍报告实时 IMU 数据。
IMU 标志 5 表示数据有效且零偏校准完成；误差可由目标减反馈计算。

已确认的极性：A 组为左轮（PA10/PA11），B 组为右轮（PA8/PA9）；
右轮在 BSP 层交换 IN1/IN2，编码器左方向 +1、右方向 -1，不可重复反向。

`Tests/pid_tune_run.py` 可执行有界正反向采样，保存 stdout 可保留原始遥测。
它不改变板端通信超时逻辑；脚本异常会尝试发 STOP，链路断开时仍需人工断电。
