# 06. UART、C++ 与 STM32：把控制意图安全送出进程

## 1. 这个技术要解决什么实际问题？

Python 擅长图像和状态机，实时串口收发、二进制帧和 POSIX termios 更适合用 C++ 做成小而可测的桥。上下位机分工后，Python 不直接拼字节，也不直接操作电机；它只发送文本意图，C++ 会话层负责建链、ARM、周期发送、动作互斥、超时和停车。

## 2. 物理与协议边界

**[已验证（上位机配置/注释）]** 文档和代码使用 921600、8N1、3.3 V TTL；当前配置设备是 `/dev/ttyS6`。**[未知]** STM32 固件源、真实针脚和板上 overlay 不在本仓库；物理接线必须以双方现场资料确认。

仓库上位机的协议帧：

```text
55 AA | TYPE (1B) | LENGTH (1B) | PAYLOAD (0..128B) | CRC8 (1B)
```

- 总长 `LENGTH+5`；
- CRC-8/ATM 覆盖 `TYPE+LENGTH+PAYLOAD`，同步字不参与；
- 多字节字段小端，浮点为 IEEE-754 binary32；
- 没有序号，ACK 只能按 `request_type` 配对。

字段/消息定义位于 [`uart/proto/msg.h`](../../uart/proto/msg.h)（行 20）。上位机注释把外部固件的 `UART_PROTOCOL.md/UART_MESSAGES.md` 作为线协议权威，本章不假设外部工程未提供的细节。

## 3. C++ 分层

### 3.1 `uart/proto`

- `crc8.*`：一次性/逐字节 CRC；
- `frame.*`：装帧与六状态逐字节收帧；
- `codec.*`：结构体和 payload 的字段级读写；
- `msg.h`：消息 ID、结果码和进程内结构体。

`frame.cpp:7-26` 拒绝超长 payload/缓冲不足，逐字节写入；`Reassembler::Feed`（`:40-116`）处理同步、长度、payload、CRC、20 ms 字节间超时和统计。它不拥有 IO，也不理解电机语义。

### 3.2 `uart/link`

`port.*` 负责 POSIX termios，`clock.*` 提供可注入单调时钟，`sess.*` 负责状态：

- `Start()` 清理接收状态并进入连接；
- `Poll()` 读取/解帧/更新遥测/推进超时；
- `SetVelocity` 写入覆盖式目标；
- `RequestArm/Disarm` 管理使能；
- `RequestMotionAction` 发送有限动作；
- `Shutdown` 做停车收尾。

[`Session::PumpCommand`](../../uart/link/sess.cpp)（行 301） 每 `cmd_period_ms=20` ms 尝试发速度；目标超过 `cmd_validity_ms=200` ms 就替换为零速。`Session` 认为 `CMD_VEL` 的速度环和 `MOTION_ACTION` 的动作环互斥，STOP 例外。

## 4. 实际消息表

| 方向 | 类型 | payload/语义 | 在本仓库的角色 |
| --- | --- | --- | --- |
| 上→下 | `HELLO_REQ 0x01` | 协议版本 | `Session::Start/Poll` 建链 |
| 下→上 | `HELLO_INFO 0x81` | version、capabilities、boot_id、state | `OnHelloInfo` 建立会话 |
| 上→下 | `ARM_REQUEST 0x10` | boot_id | ACK_OK 才允许运动 |
| 上→下 | `CMD_VEL 0x12` | `linear_x_mps`、`angular_z_radps` | 连续循迹/微调/倒车 |
| 上→下 | `MOTION_ACTION 0x13` | action、turns、speed、distance | STOP/定距/90°动作 |
| 下→上 | `MOTION_RESULT 0x94` | action、result、final/target yaw | 有限动作终态 |
| 下→上 | `ODOM_STATE 0x90` | x/y/yaw/速度/flags | 到点和倒车进度 |
| 下→上 | `IMU_STATE 0x91` | IMU、相对 yaw、flags | 短窗口航向 |
| 下→上 | `SYSTEM_STATUS 0x93` | remote state、故障/通信统计 | 使能与诊断 |
| 下→上 | `RFID_CARD 0x95` | present/card/generation | 独立 RFID 旁路事件 |
| 上→下 | `SPEAK_AUDIO 0x14` | audio id | 预录语音请求 |

`msg.h` 中的结构体只用于进程内表示；注释明确禁止 `memcpy` 直接上线，必须由 codec 逐字段序列化。

## 5. Python ↔ C++ 的真实边界

`road_follow.__main__` 通过 `subprocess.Popen` 启动 `uart_vel`，把 `stdin/stdout` 连接到 Python（`:683-704`）。`uart/app/vel_main.cpp` 的文本输入包括：

```text
0.080 -0.120       # v (m/s), omega (rad/s)
forward 200 50     # 距离 mm, 速度 mm/s
backward 420 100
turn left
turn right
stop
speech event-id 3
anchor_heading
```

输出包括 `HELLO_RX`/状态、`ODOM`、`IMU`、`FORWARD_DONE/FAIL`、`TURN_DONE/FAIL`、`RFID_EVENT` 等事件。**这些文本行是桥接口，不是 STM32 线协议。** Python 线程负责消费 stdout，避免高频遥测堵塞控制进程。

`uart_turn` 是独立一次性动作工具：只发 `MOTION_ACTION`，等待 `MOTION_RESULT`，不启动视觉循迹（[`turn_main.cpp:1-5`](../../uart/app/turn_main.cpp)）。

## 6. 通信时序

图源：[uart-sequence.mmd](diagrams/uart-sequence.mmd)。

```text
HELLO_REQ → HELLO_INFO → ARM_REQUEST → ACK_OK
  → 循迹：每 20 ms CMD_VEL（目标失效则零速）
  → 路口：STOP / MOTION_ACTION → ACK → MOTION_RESULT
  → 退出：零速/STOP → DISARM
```

`boot_id` 变化表示下位机重启；会话必须丢弃 ARM 和运动状态。链路断开、ACK 超时、版本不匹配和动作失败都应让上层停车，而不是把旧命令当成功。

## 7. 错误处理与安全

- 半帧超过 `kInterByteTimeoutUs=20000` µs：丢弃残帧。
- `LENGTH>128`：计 overflow，回到找同步。
- CRC 错：计 `crc_errors`，不触发业务回调。
- `Session` 未 ARM 或非速度模式：不发送 `CMD_VEL`。
- 速度目标 200 ms 未更新：本地替换零速；下位机没有可由本仓库证明的通信看门狗。
- `MOTION_ACTION` 未完成：拒绝新的有限动作和速度环，STOP 仍可发。

## 8. 调试与验证

离线优先使用 `uart/tests` 的 fake transport、fake clock 和 CTest；不要连接真实 `/dev/ttyS6`。重点观察：

1. `Reassembler::Stats` 的 frames/CRC/timeouts/overflows；
2. `Session::link_state/remote_state/motion_mode`；
3. `pending_request_type_`、ACK 的 request_type 和 boot_id；
4. `last_cmd_ms`、目标有效期和零速替换计数；
5. `MOTION_RESULT` 是否在对应动作之后产生。

**[未知]** STM32 是否额外实现电机看门狗、动作内部 PID、编码器融合和语音播放完成回执，当前仓库无法确认；不要把上位机注释当成固件实现证明。

## 9. 验证理解

- `uart/tests/proto/*`：CRC、帧、codec。
- `uart/tests/link/*`：端口、会话、请求完成。
- CTest：`cmake -S . -B build-learning -DBUILD_TESTS=ON` 后 `cmake --build build-learning -j`、`ctest --test-dir build-learning --output-on-failure`；仅使用 fake/编译，不打开真实串口。

## 10. 练习题

1. 为什么同步字不参加 CRC？为什么 payload 仍允许出现 `55 AA`？
2. `CMD_VEL` 和 `MOTION_ACTION` 的生命周期有什么差异？
3. 画出 ACK 无序号时的配对风险，并说明 `Session` 如何减少歧义。
4. 给定旧 `boot_id` 的 ACK，为什么不能把它当作当前 ARM 成功？
5. 设计一个 fake transport 测试：让速度目标过期，验证下一帧变成零速。

## 代码阅读路线

`proto/frame.h/cpp` → `proto/codec.*` → `link/sess.h/cpp` → `app/vel_main.cpp` → Python `write_velocity`/`_watch_uart_notes`。最后再阅读 `docs/api/uart.md` 的物理和协议边界；若需要修改线协议，必须和外部 STM32 工程同步，不能只改本仓库。
