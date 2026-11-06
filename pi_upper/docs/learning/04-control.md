# 04. 视觉循迹与运动控制：从中心线到 `(v, ω)`

## 1. 实际问题

道路中心线是离散的、带噪的几何观测；底盘需要连续的线速度和角速度。控制器要在“看得见路、看得够远、方向可信”时前进，在证据不足时停车，在路口/动作状态机接管时暂停普通速度环。

## 2. 直观例子

把车前方的中心线想成一条纸带：固定预瞄距离处的点在右边，车要向右拐；点越近、横向偏差越大，曲率越大，角速度越大。代码把这种几何关系压缩为一个带限幅的角速度，而不是直接把像素列号当转向量。

## 3. 前置知识

弧长/曲率、车辆坐标、离散采样、比例增益、饱和与安全状态机。这里的 Pure Pursuit 是“从预瞄点拟合圆弧”的简化实现，不包含完整车辆轴距模型或侧滑补偿。

## 4. 实际公式与符号

[`control.py:299-337`](../../navigation/road_follow/control.py) 先检查道路像素和中心线点数，再找 `lookahead_m` 处的 `(x_right,y_forward)`。横向向右为正、前向为正。代码注释给出曲率：

\[
\kappa=\frac{2x}{x^2+y^2}
\]

线速度为 `v` 时，代码使用“正角速度向左”的约定，所以：

\[
\omega=-v\,\frac{2(x+b)}{(x+b)^2+y^2}\,g
\]

- `x`：预瞄点相对车体的横向位置，m；
- `y`：预瞄距离，m；
- `b=x_bias_m`：横向标定偏置，m；
- `g=steering_gain`：无量纲增益，代码用 `max(0,g)`；
- `v`：`cruise_mps` 或 `turn_mps`，m/s；
- `omega`：rad/s，最后限制到 `[-max_abs_omega,+max_abs_omega]`。

这和常见教材中“左正/右正”的符号可能相反；学习时以 `control.py` 的坐标注释和下位机 `CmdVel.angular_z_radps`（左转正）为准。

如果 `|x+b| >= turn_abs_x_m`，使用较低 `turn_mps`；如果固定预瞄超出当前可见范围且 `min_lookahead_m` 有效，使用近端预瞄和 `near_mps`，命令原因变为 `follow_near`。道路像素不足、点数不足、预瞄不在中心线跨度内，分别返回 `stop_road`、`stop_centerline`、`stop_lookahead`。

## 5. 代码中的实际实现

- [`pipeline.command_from_mask_with_diagnostics`](../../navigation/road_follow/pipeline.py)（行 90-152）：生成 BEV、先验中心线、EMA 后调用控制器，同时保存诊断。
- [`control.FollowConfig`](../../navigation/road_follow/control.py)（行 12-30）：把阈值和限幅从 YAML 转为不可变配置。
- `command_from_forward_strip`（`:237-247`）：直角弯锁存时只取车头窄带，避免追着侧向开口。
- `alignment_command`（`:250-258`）：原地摆正，`v=0`，近处中心线在右侧时 `omega<0`。
- `heading_hold_command`（`:53-79`）：短段/交接期间用锁存的目标 yaw 做限幅比例修正。

当前配置 `cruise_mps=0.08`、`turn_mps=0.05`、`lookahead_m=0.20`、`steering_gain=1.5`、`max_abs_omega=1.0`，见 [`config/nav_camera.yaml:55-71`](../../config/nav_camera.yaml)。这些是运行参数，不能写成“经过实车最优验证”；基线和测试只证明软件行为。

## 6. 速度环如何被状态机接管

每帧先得到视觉命令，再由主循环按优先级覆盖：

1. 相机失败或道路证据不足 → 零速。
2. 出发区/路口/巡检点/有限动作 → STOP、定距或转弯，不能同时发普通 `CMD_VEL`。
3. 障碍回退 → 允许负速度 `CMD_VEL`，但使用专门的 IMU/里程安全逻辑。
4. 视觉循迹 → 当前 `(v,ω)` 写入 `uart_vel`。

`__main__.py:420-429` 的 `_finite_action_active` 明确有限动作与连续速度互斥；`__main__.py:936-959` 说明普通中心线命令何时被前方窄带替换。

## 7. 路口与安全停车

`JunctionTracker` 只提供稳定的 `JunctionRead`，不直接决定转向。`JunctionTurn` 将流程拆成 `follow → approach → align → heading_hold → arrived → stopping/stopped → turning/reacquire`；路口交接距离、固定 20 cm、重捕获帧数由 `JunctionTurnConfig` 控制（[`junction_turn.py:24-61`](../../navigation/road_follow/junction_turn.py)）。

关键安全门：

- `ODOM` 不新鲜时，`heading_hold` 返回 `stop_odom_stale`；
- 转弯完成后的旧帧会被 `stream.invalidate()` 丢弃，EMA 清空；
- 角速度有上限，预瞄点在车后/分母异常时停车；
- `FORWARD_FAIL`、`TURN_FAIL`、重捕获超时都进入故障停车，不自动猜测下一步。

## 8. 调参与故障定位

1. 先用合成/录像确认 `centerline_points` 的单位和方向。
2. 比较 `near_x_m`、预瞄点、`v`、未限幅/限幅后的 `omega`。
3. 如果是“方向对但响应慢”，再调 `steering_gain`；如果“预瞄位置不对”，先查 IPM 或 `x_bias_m`。
4. 如果只有墙角/路口出问题，看窄带锁存和 `min_lookahead_m`，不要全局提高增益。
5. 把状态切换日志与 UART 的 `ODOM/IMU` 对齐；纯 Python 命令正确不代表底盘已执行。

## 9. 验证理解

- `test_control.py`、`test_heading_anchor.py`、`test_post_turn.py`：公式、摆正、航向锚定。
- `test_pipeline.py`、`test_segment.py`：从 mask 到命令的离线链。
- `test_junction_turn.py`、`test_arrival_policy.py`：动作交接、保护停车和失败路径。

## 10. 练习题

1. 当 `x=0.08 m,y=0.20 m,v=0.05 m/s,g=1.5` 时，计算未限幅 `omega`，并核对正负号。
2. 为什么 `turn_mps` 只由横向误差阈值触发，而不是直接按曲率连续降速？
3. `min_lookahead_m` 解决哪一种“看不到预瞄点”的情况？它为何必须配合低速？
4. 设计一个测试，证明 `MOTION_ACTION` 进行时不会被新的视觉速度覆盖。
5. 选择 `smooth_alpha`、`lookahead_m`、`steering_gain` 三个参数，说明各自改变的是噪声、反应距离还是闭环增益。

## 代码阅读路线

`FollowConfig` → `_point_at_lookahead` → `command_from_centerline` → `command_from_mask_with_diagnostics` → `__main__` 的有限动作覆盖 → `write_velocity`。断点观察 `reason`；它比单独看 `(v,ω)` 更能解释为什么停车或被状态机接管。
