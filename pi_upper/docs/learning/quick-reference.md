# 关键概念速查

## 坐标与单位

| 名称 | 约定 |
| --- | --- |
| 地面/车体 | `X` 向右、`Y` 向前、`Z` 向上；米 |
| BEV 像素 | `u` 向右，`v=0` 远端；`v` 向下 |
| 速度 | `v` m/s，`omega` rad/s |
| 角速度正号 | 左转为正；Pure Pursuit 对右侧预瞄点产生负 `omega` |
| ODOM | `x/y/yaw` 以协议为准；必须检查 valid flag |
| 时间 | 单调时间；`captured_s` 是采集时刻，不是曝光真值 |

## 视觉链

```text
BGR H×W×3
→ letterbox 640×640 RGB uint8
→ RKNN pred + proto
→ conf/NMS/coeff@proto/sigmoid
→ 原图 0/255 mask
→ H_img_to_bev + INTER_NEAREST
→ 路宽先验中心线
→ Y 匹配 EMA
→ lookahead 点
```

## 速度链

\[
\kappa=2x/(x^2+y^2),\quad
\omega=-v\kappa\,steering\_gain
\]

道路/中心线/预瞄证据不足就零速；有限动作期间不发普通速度。

## 拓扑链

`TopologyGraph` → `RouteAgent` → `FollowEdge` → 当前边交接 → `node_reached` → 新出边；障碍：`HardBlockageJudge` → `obstacle_confirmed` → `StartBackup` → `backup_done` → 封边重规划。

## UART 链

```text
HELLO_REQ → HELLO_INFO → ARM_REQUEST → ACK_OK
CMD_VEL（持续，20 ms）或 MOTION_ACTION（有限，等 MOTION_RESULT）
```

帧：`55 AA | TYPE | LENGTH | PAYLOAD | CRC8`；`LENGTH≤128`；CRC 不含同步字；无序号。

## 代码入口

- 入口：`navigation/road_follow/__main__.py:448`
- 分割：`navigation/road_follow/segment.py:67,217`
- BEV：`vision/ipm_proto/ipm.py:141`
- 中心线：`vision/ipm_proto/prior.py:110`
- 控制：`navigation/road_follow/control.py:299`
- 路由：`agent/route_agent.py:41`
- 帧：`uart/proto/frame.cpp:7`
- 会话：`uart/link/sess.cpp:45`
- 桥：`uart/app/vel_main.cpp:69`

## 证据句式

- “源码在 X 函数返回 Y，因此**已验证**……”
- “根据 X 和 Y 推出……，但缺少 Z，属于**合理推断**。”
- “仓库没有 X，故**未知**，需要补充……”
