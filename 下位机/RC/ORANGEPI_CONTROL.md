# 香橙派动作接口（2026-09-20）

STM32 UART2：PD5 TX → 香橙派 RX，PD6 RX ← 香橙派 TX，共地，3.3 V TTL。
921600、8N1，无流控。电脑测试仍为 COM9 → Link → UART2。
香橙派设备名由板卡型号、系统及设备树决定，不预设为某个 /dev/tty*。

## 动作命令

帧保持兼容：`55 AA TYPE LENGTH PAYLOAD CRC8`，CRC8/ATM覆盖TYPE到Payload，
整数/float32都是小端。控制类型 `0x13`，Payload固定8字节：
`<BBHI = action, quarter_turns, speed_mmps, distance_mm`。

| action | 含义 | 结束方式 |
|---|---|---|
| 0 | STOP | 立即清零目标，始终可发 |
| 1 | 前进 | distance=0保持；非零为指定毫米数 |
| 2 | 后退 | distance=0保持；非零为指定毫米数 |
| 3 | 左转 N×90° | 自动结束并上报0x94 |
| 4 | 右转 N×90° | 自动结束并上报0x94 |
| 5 | 持续原地左转 | STOP或新动作 |
| 6 | 持续原地右转 | STOP或新动作 |

- 持续动作发一次即生效，不依赖周期续发。可选20 Hz（每50 ms）刷新，切换/STOP立即发送，不等待下一周期；不要补发历史积压命令。
- 1/2（distance=0）及5/6同方向、同速度重复命令幂等：不重置PID、航向参考或速度环。改变方向/速度视为新动作。
- 切到前进/后退时，以接受该新动作时的实测IMU航向为目标；重复同一持续前进/后退不会反复改目标。
- 1/2/5/6的speed=0采用默认150 mm/s。5/6的速度是轮缘名义速度，角速度约为±2v/轮距，陀螺仪参考航向持续推进并纠偏，受现有角速度/轮速上限约束。
- 3/4的quarter_turns=1为90°，2为180°，最大255；0兼容旧协议，按1处理。按指定方向累计转角，不选择最短路径；speed字段仍保留原定角度控制逻辑（由角度PID及上限决定）。
- 0/5/6的quarter_turns和distance发送0。除1/2外distance不使用。
- STOP、DISARM、故障、IMU无效仍可以停止；“持续保持”不绕过这些条件。

## 命令接受与任务结束是两条消息

`ACK 0x80`，Payload `[0x13, result]`：0表示已接受，不表示动作完成。
非零结果按 UART_MESSAGES.md 处理；例如IMU未校准/结果队列繁忙返回BUSY，解除使能状态返回DENIED_STATE。

新增 `MOTION_RESULT 0x94`，Payload固定11字节：

| 偏移 | 类型 | 内容 |
|---|---|---|
| 0 | uint8 | 原动作action |
| 1 | uint8 | quarter_turns，直行/后退为0，90°为1 |
| 2 | uint8 | 0完成；1被STOP/新动作/DISARM/故障打断；2运行中IMU不可用 |
| 3 | float32 | 结束时最近一次有效IMU航向，rad |
| 7 | float32 | 该动作目标航向，rad |

有限距离的前进/后退也上报终态；持续动作不自动发“完成”。
定角度完成条件仍为误差≤0.035 rad（约2°）、角速度≤0.12 rad/s，
连续10个10 ms控制周期满足后，清零目标并发完成；不代表轮子机械上绝对静止。
每个有限动作只产生一个终态，结束后不重复上报。发生中断不伪装成完成。
ACK优先发出；软件发送启动失败时会保留帧重试。

当前协议无任务ID和结果确认/重放，不能承诺无线断线时必达。香橙派应仅保留一个未结束的有限任务；
主动替换时先收齐旧任务的中断结果，再发下一个有限任务。0x94超时不可当作成功，也不要自动重发90°命令，
否则会从当前角度重新开始。超时先STOP并核查状态。MCU重启会清掉动作及未发送结果。
结果队列预留终态位置，繁忙时新动作返回BUSY；STOP仍优先执行。

## 香橙派调用

使用 `Tools/ros_protocol.py`：不依赖Tkinter，不绑定电脑键盘。
依赖pyserial；由一个发送端独占串口，接收线程始终解包ACK、结果和遥测。

```python
from ros_protocol import (
    RosSerial, MSG_HELLO_REQ, MSG_HELLO_INFO, MSG_ARM_REQUEST, MSG_ACK,
    MSG_MOTION_ACTION, MSG_MOTION_RESULT, MSG_DISARM,
    motion_payload, decode_motion_result,
)

# port_name由香橙派实际串口枚举确定。
# on_frame回调在接收线程运行：将消息入队给ROS节点，不在这里阻塞。
link = RosSerial(port_name, on_frame, on_error)
link.open()
link.send(MSG_HELLO_REQ, b"\x01")
# 等0x81 HELLO_INFO，核对payload[0]==1；boot_id为payload[2:6]：
link.send(MSG_ARM_REQUEST, hello_payload[2:6])
# 等ACK([0x10,0])后才发动作：
link.send(MSG_MOTION_ACTION, motion_payload(5))       # 持续左转
link.send(MSG_MOTION_ACTION, motion_payload(0))       # 明确停车
link.send(MSG_MOTION_ACTION, motion_payload(3, 1))    # 左转90°，只发一次
# 收到0x94：
result = decode_motion_result(result_payload)
# result["result"]==0才是完成；1/2不能继续成功路径。
# 正常退出：
link.send(MSG_MOTION_ACTION, motion_payload(0))
link.send(MSG_DISARM)
link.close()
```

以上为消息调用示意，不是顺序直接运行的运动脚本；实际ROS节点需等待对应ACK/终态。
建议将持续动作作为状态设定接口，有限距离/角度作为ROS action任务处理。

## 发送频率依据与边界

Nav2 velocity_smoother默认20 Hz，适合作为可选刷新频率参考：
https://api.nav2.org/nav2-humble/html/velocity__smoother_8cpp_source.html
不是把Nav2消息原样接入本协议；这里是离散动作适配层。

ros2_control diff_drive_controller默认包含0.5秒命令过期检查：
https://control.ros.org/master/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html
本项目对`CMD_VEL`采用300ms保持窗口：短暂丢帧沿用旧值，持续断流后自动零速且不锁存故障。
**离散持续动作仍保持到STOP、DISARM、K2或显式故障。链路断开、香橙派死机、进程被强杀时，
这类动作的STOP无法保证送达；必须保留现场断开电机电源的手段。正常退出应STOP/DISARM并等待应答。**

## 电脑测试软件

A/D现显式发送speed_mmps=75，为原名义150 mm/s的一半；按110 mm轮距，名义角速度约±1.36 rad/s（78°/s），实际由陀螺仪纠偏。
W/S及J/L参数未变。固件默认speed=0仍为原150 mm/s；香橙派要同样半速转向，发送action=5/6、speed_mmps=75。

W/S前进后退，A/D持续转向：按一下发送一次，松键不发送STOP，模拟香橙派状态设定。
重复按相同方向可验证幂等行为；不依赖键盘长按连发和周期刷新。
J/L：一次左/右90°，松开不停车；结果区显示完成/中断。
空格STOP，失焦STOP，退出STOP/DISARM。保持COM9、921600。
