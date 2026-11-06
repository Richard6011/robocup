---
title: pi_upper 机器人技术学习
author: 基于仓库源码的学习材料
marp: true
theme: default
paginate: true
---

# pi_upper
## 从真实代码学会机器人系统

- Python 视觉导航
- C++ UART/舵机接口
- RK3588/RKNN 部署
- 拓扑规划与状态机

> 证据标签：已验证 / 合理推断 / 未知

---

# 任务与分层

最新规则要求：

- 12 个巡逻点、隧道、涵洞目标
- 遇障碍自行重规划
- 返回出发区
- 上下位机分层、纯视觉加分

当前代码将问题拆成：

**感知 → 几何 → 局部控制 → 拓扑任务 → UART → STM32**

---

# 一帧到速度

```text
BGR
 → YOLO11n-seg mask
 → IPM/BEV
 → 路宽先验中心线
 → EMA
 → 预瞄点
 → Pure Pursuit (v, ω)
 → 状态机仲裁
 → uart_vel
```

代码起点：`navigation/road_follow/__main__.py:900`

---

# 分割与部署

- 输入：640×640 RGB uint8（RKNN）
- 输出：`pred + proto`
- 后处理：置信度、NMS、`coeff @ proto`、sigmoid、裁剪还原
- `.rknn` 走 RKNN Runtime；ONNX 走 CPU
- 多 context 每个 worker 独占 session/缓冲

训练/ONNX/RKNN 转换脚本不在本仓库。

---

# BEV/IPM 坐标

地面坐标：`X` 向右，`Y` 向前，单位 m。

\[
u=(X-x_{min})/m_{px},\quad v=(y_{max}-Y)/m_{px}
\]

地面平面上的四点建立单应矩阵：

\[
\lambda p_{bev}=H p_{img}
\]

mask 用最近邻 warp，避免边界变成灰度。

---

# 路宽先验与中心线

- 逐行取道路像素 X 中位数
- 近端估计车道宽度和斜率
- 远端扩宽时只取主路窗口
- 原始 mask 仍用于路口检测
- EMA：`x_s=αx+(1-α)x_prev`

配置车道净宽先验：0.14–0.32 m。

---

# Pure Pursuit

\[
\kappa=2x/(x^2+y^2)
\]

\[
\omega=-v\kappa g
\]

- 右侧预瞄点 `x>0` → `omega<0`（右修正）
- 低速转弯、角速度限幅
- 道路/中心线/预瞄证据不足 → 零速

---

# 拓扑和状态机

`Node` + `Edge` + `blocked`：

```text
FollowEdge
 → 到点交接
 → node_reached
 → 新出边
```

遇障：

```text
HardBlockageJudge
 → obstacle_confirmed
 → 回退 from_node
 → blocked edge
 → replanning
```

Dijkstra 是最短路；覆盖规划使用奇点匹配 + Hierholzer。

---

# UART 两个运动通道

```text
CMD_VEL(v, ω)       连续速度，20 ms 刷新
MOTION_ACTION       STOP/定距/90°，等待 MOTION_RESULT
```

帧：

```text
55 AA | TYPE | LENGTH | PAYLOAD | CRC8
```

`Session` 负责 HELLO、ARM、boot_id、超时和互斥。

---

# Python 与 C++ 边界

```text
Python road_follow
  └─ stdin 文本 → uart_vel
      └─ Session / codec / frame
          └─ UART 二进制 → STM32（外部）
```

stdout 的 `TURN_DONE` 证明上位机收到动作结果，不等于仓库能证明实车已完成物理转向。

---

# 如何调试

1. 先检查最早错误：输入、mask、BEV、中心线、reason。
2. 记录 `sequence/source/captured_s`，排除旧帧和乱序。
3. 记录 `phase/from_node/to_node/progress`，排除状态机误推进。
4. 记录 `boot_id/request_type/ACK/MOTION_RESULT`，排除 UART 边界问题。
5. 同一录像只改一个参数，并保存配置和 commit。

---

# 证据边界

**已验证**：源码、YAML、测试、Git 记录、冻结回放报告。

**合理推断**：根据调用链推导的行为，仍需实测确认。

**未知**：STM32 固件、训练流水线、相机标定、最新全任务验收。

代码通过、离线回放通过、板端测试和实车验收是四种不同结论。

---

# 学习路线

1. 系统总览与调用链
2. Python/C++/GUI 工程组织
3. 分割、RKNN 与性能
4. 相机几何、BEV、控制
5. 拓扑、状态机、UART
6. 离线实验与故障定位
7. 用证据提出改进

入口：`docs/learning/README.md`
