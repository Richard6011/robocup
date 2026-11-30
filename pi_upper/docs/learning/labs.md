# 离线动手实验清单

每次实验都记录：commit、配置文件、模型文件名/sha256、输入、命令、输出、结论、未知项。实验只使用合成数据、fake transport 或冻结录像。

| 编号 | 实验 | 操作 | 通过标准 |
| --- | --- | --- | --- |
| L1 | BEV 坐标闭环 | 用 `BevConfig.ground_to_bev_px` 与 `bev_px_to_ground` 互换 4 个角点 | 误差小于设定浮点容差，且远近方向正确 |
| L2 | 中心线 | 用 `vision/ipm_proto/synth.py` 生成直路/斜路 mask | 中心线点数、X 方向、Y 顺序符合预期 |
| L3 | 路宽先验 | 合成一条主路加侧向扩宽，比较普通中心线和 prior 中心线 | prior 不把侧支路中点当主路中心 |
| L4 | EMA | 让相邻帧中心线横向抖动，比较 alpha=0.3/0.7/1.0 | 输出变化与公式一致，空帧会清空历史 |
| L5 | Pure Pursuit | 直接调用 `command_from_centerline`，改变 x/y/gain | 速度选择、正负号、角速度限幅可解释 |
| L6 | 路口分类 | 生成 straight/T/cross/blocked mask，调用 `classify_junction` | left/right/forward/kind 和稳定帧行为正确 |
| L7 | 状态机失败 | 用测试 fixture 触发 `TURN_FAIL`、ODOM stale、reacquire timeout | 状态进入 fault/零速，不能继续行驶 |
| L8 | 拓扑封边 | 加载 YAML，封一条边，调用 `RouteAgent.obstacle_confirmed` | 先返回 StartBackup，backup_done 后新路线不含 blocked edge |
| L9 | UART fake | 编译 C++ tests，模拟 CRC 错、ACK 超时、速度过期 | 统计量增加，错误不产生运动副作用 |
| L10 | 性能回放 | 选 `experiments/seg_fps` 的冻结录像，固定模型/配置做一因素 A/B | 同时报告 FPS、P95、时效门、乱序/异常，不只报单一数字 |

## 推荐记录模板

```text
实验：L__
目的：
输入：合成 mask / fixture / 冻结录像 / fake bytes
代码版本：
配置：
命令：
预期：
实际：
证据文件：
结论：已验证 / 合理推断 / 未知
下一步：
```

## 不执行的实验

本轮不运行 `--drive`、真实 `/dev/ttyS6`、`uart_vel` 对外设、ARM、PWM、实车电机和真实摄像头。需要这些证据时，先补充硬件安全流程、同步日志和回滚方案。
