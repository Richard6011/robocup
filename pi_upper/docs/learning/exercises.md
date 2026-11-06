# 自测题与参考答案

## 题目

1. `RoadSegmenter.mask` 为什么要做 letterbox，而不是直接 resize 到 640×640？
2. 给定 `x=0.08 m,y=0.20 m,v=0.05 m/s,g=1.5`，Pure Pursuit 未限幅角速度是多少？
3. BEV 的 `v=0` 为什么表示远端？
4. 为什么路宽先验不能直接替换原始 mask？
5. `RouteAgent.obstacle_confirmed` 为什么只返回回退命令，不直接给新路线？
6. `CMD_VEL` 和 `MOTION_ACTION` 的互斥由哪一层保证？
7. 没有 STM32 源码时，哪些 UART 结论不能写成已验证事实？
8. 设计一个只打开离线资源的最小验证链。

## 参考答案与解析

1. 保持横纵比，灰边位置由 `left/top` 记录；直接 resize 会改变道路几何比例。代码证据：`segment.py:15-27`。
2. \(\omega=-0.05·2·0.08/(0.08^2+0.20^2)·1.5≈-0.276\,rad/s\)。如果 `|x|` 超过转弯阈值，速度选择会先变为 `turn_mps`；此题已直接给定速度。
3. 地面 `Y` 越大越远，而图像行号 `v` 向下，所以 `v=(y_max-Y)/m_per_px`。
4. 原始 mask 还要给路口分类；先验只抑制过宽主路中心线，直接改 mask 会丢失侧向开口证据。
5. Agent 需要先确认车辆沿当前边安全回到 `from_node`；在边中间直接重规划会丢失拓扑位置和方向约束。
6. Python 状态机避免同时写两类文本，`uart::Session` 的 `MotionMode` 再做底层拒绝；两层都是安全门。
7. 电机 PID、看门狗、动作完成条件、真实电平/接线、语音播放完成和实际物理角度都未知；只能证明上位机编码/会话和 fake 测试。
8. 合成 mask → `ipm_proto` 单测 → `road_follow` 状态机单测 → `agent` 单测 → CTest；不使用相机、UART、ARM、PWM。

## 进阶挑战

- 找出一个默认值和 YAML 值不同的参数，解释哪个生效。
- 读一次 `RouteAgent` 事件测试，写出状态不变量。
- 为 `Reassembler` 增加一个“半帧超时后重新同步”的测试思路，不修改代码。
