# 05. 拓扑导航与状态机：全局路线和局部视觉如何协作

## 1. 这个技术要解决什么实际问题？

视觉只知道“眼前像不像路口”，无法仅靠对称画面判断自己在全场的哪个节点。拓扑层把赛道抽象为节点和边，记住已覆盖/已封闭道路，再决定下一条边和到点动作；视觉层负责把这一条边走稳、在正确的几何交接位置停车。

## 2. 直观例子

把 `config/nav_topology.yaml` 想成地铁图：`0_0`、`0_J`、`2_2` 是站点，`2_2__2_3` 是双向边，`tunnel: true` 是隧道属性。`RouteAgent` 不直接读相机，它等 `NODE_REACHED` 或 `OBSTACLE_CONFIRMED` 事件，然后给出 `FollowEdge`、`StartBackup` 或 `MissionComplete`。

## 3. 前置知识

无向图、Dijkstra、奇度节点、欧拉行程、中国邮递员问题、有限状态机、事件驱动和“状态所有权”。

## 4. 图结构与规划算法

### 4.1 图加载

[`navigation/topo_proto/graph.py:52-168`](../../navigation/topo_proto/graph.py) 定义 `Node`、`Edge`、`TopologyGraph`：

- `Node(id,x,y,role,arrival)`：坐标只用于方向/画图，`role` 区分 `start/junction/patrol_slot`。
- `Edge(id,u,v,length_m,bidirectional,tunnel)`：长度为米，`blocked` 是运行时集合，不写回 YAML。
- `neighbors` 跳过 blocked edge；`arrival_overrides` 为特定驶入方向覆盖到点策略。

`shortest_path`（`:184-225`）是标准 Dijkstra，代价是 `length_m`；不可达返回 `None`。

### 4.2 全边覆盖

[`agent/coverage/planner.py:32-205`](../../agent/coverage/planner.py) 处理剩余道路：

1. 收集未覆盖且未封闭的边；
2. 用最短路连接不连通的剩余块（这里是近似连接）；
3. 对奇度节点做位掩码动态规划的最小权完美匹配；
4. 用 Hierholzer 从 `current` 生成连续欧拉行程并回到 `home`。

因此这是“中国邮递员”风格的道路覆盖，不是单纯“每个巡逻点最近邻”。代码 docstring 已明确：重规划后的连接块步骤保证可行性，但不保证全局最短。

`agent/coverage/forward.py` 是另一种约束：把“车头朝向”加入状态，只允许直行/左右转，不用规划性 180° 掉头；无法仅前进返航的边会进入 `skipped`。命令行 `-d/--no-planned-reverse` 在 `__main__.py:476-477` 开启它，但遇障恢复倒车仍保留。

## 5. RouteAgent 的事件边界

[`agent/route_agent.py`](../../agent/route_agent.py)（行 41） 只持有图和边级状态，不持有相机、UART、电机对象：

- `start()`：从 `idle` 规划并返回第一条 `FollowEdge`；
- `node_reached(node_id)`：校验目标节点，加入 `covered_edges`，推进 route；
- `obstacle_confirmed(edge_id, progress_m)`：封边、清空当前计划，返回 `StartBackup`；
- `backup_done(edge_id, node_id)`：确认已回到入口后重规划；
- 失败事件统一返回 `Stop` 并把 phase 设为 `fault`。

这条边界很重要：障碍检测可以报告“确认堵塞”，但只有 Agent 允许的倒车完成事件才能释放重规划；不在中途猜一条新边。

## 6. 当前状态机

图源：[state-machine.mmd](diagrams/state-machine.mmd)。

### 6.1 路口/巡检点局部状态

`JunctionTurn` 和 `RfidArrival` 保留两套相近但不相同的到点流程。典型路口流程：

```text
follow
  → approach（远处支路锁存）
  → align（近处方向检查）
  → heading_hold（锁航向、沿边里程前进）
  → arrived
  → stopping / stopped
  → turning 或 follow/reacquire
```

`JunctionTurnConfig` 中 `turn_forward_m=0.20`、`reacquire_frames=3` 等只描述上位机逻辑；是否执行成功仍以 `MOTION_RESULT` 和新道路证据为准。

### 6.2 障碍回退状态

`ObstacleDetector` 给出候选框，`HardBlockageJudge` 做跨帧稳定判定；`obstacle_edge.py` 再按当前边、沿边进度和 IPM 过滤，避免把旁边边的框算到当前路。确认后：

```text
following → backing → (视觉摆正/IMU 航向倒回 from_node)
          → replanning → following
```

**[已验证]** `RouteAgent` 的封边与重规划已经实现并有 `agent/tests/`；**[未知]** 真实障碍分布、倒车距离误差和完整比赛闭环没有足够实车证据。

## 7. 全局与局部的决策顺序

在 Python 主循环中，顺序可以概括为：

1. 当前边由 Agent 提供，视觉循迹输出基础命令；
2. 障碍检测若确认，优先进入回退/故障；
3. 涵洞检查可在允许窗口接管；
4. 到点策略根据目标角色和有向覆盖决定 `visual_end` 或 `visual_odom`；
5. `step_route_arrival` 达到交接条件后，`handoff_arrival` 调 `RouteAgent.node_reached`；
6. Agent 根据入边/出边调用 `departure_maneuver` 决定直行、左转、右转或倒车；
7. 转弯完成并重捕获后，才清沿边进度并开始下一条边。

这说明“路口看见右侧开口”并不等于“下一步右转”：开口是局部观测，最终动作来自地图方向和当前 Agent 状态。

## 8. 当前实现、原型和未知

| 功能 | 证据 | 当前状态 |
| --- | --- | --- |
| YAML 图、Dijkstra | `navigation/topo_proto/graph.py` + tests | 已实现的原型/基础库 |
| 全边覆盖/奇点匹配 | `agent/coverage/planner.py` + tests | 已实现，需由调用链事件驱动 |
| 仅前进覆盖 | `agent/coverage/forward.py` + `-d` | 已实现为可选模式 |
| Python 路口/巡检点到点 | `road_follow/junction_turn.py`、`arrival_policy.py` | 主链可调用，角色策略不同 |
| 障碍封边与倒车恢复 | `obstacle_route.py`、`backup.py`、Agent | 软件链路存在；实车安全未知 |
| `mission/` C++ coordinator | `mission/mission_coordinator.*` | 独立接口/实现，当前 Python 主链未调用 |
| D*、SLAM、稠密地图 | 未找到 | 未实现/未知，不应写成已具备 |

## 9. 调试方法

- 节点推进错误：看 `AgentState.current_edge/from_node/to_node/route_index`，确认事件 node_id 与预期一致。
- 过早交接：看 `arrival_policy`、`progress_m`、`forward_band_ratio` 和 `road_end_y_m`。
- 转向后旧路污染：看 `stream.invalidate()`、`smoother.reset()`、`source`。
- 障碍反复触发：看当前 edge key 是否改变、judge 是否 reset、`blocked_edges` 是否锁存。
- 规划不可达：打印 `graph.blocked`、`unreachable_edges`、`skipped_edges`，区分算法失败和物理道路被封。

## 10. 验证理解

- `agent/tests/test_planner.py`、`test_forward.py`、`test_route_agent.py`：规划与事件契约。
- `navigation/topo_proto/tests/test_graph.py`：图加载、封边和 Dijkstra。
- `navigation/road_follow/tests/test_arrival_policy.py`、`test_junction_turn.py`、`test_obstacle_route.py`：到点、动作失败和恢复。
- 用合成图手工封一条边，确认 Agent 不会把已封边标成 covered。

## 11. 练习题

1. `Edge.length_m` 与 Node 的 `x/y` 各自承担什么职责？为什么不能用坐标距离替代配置长度？
2. 当一个边被封闭时，为什么必须先倒回 `from_node` 再重规划？
3. 解释奇度节点匹配如何把图补成欧拉行程；指出代码中哪一步只是近似。
4. 设计一个 `NODE_REACHED` 错误事件，说明 Agent 应停车还是继续。
5. 对比 `plan_remaining` 和 `plan_forward_remaining`，写出“覆盖更多”与“避免规划倒车”的取舍。

## 代码阅读路线

`nav_topology.yaml` → `TopologyGraph.load_topology` → `shortest_path` → `plan_remaining` → `RouteAgent.start/node_reached/obstacle_confirmed` → `arrival_policy.resolve_arrival_policy` → `road_follow.__main__` 的交接调用。先在纯 Python 测试中跟事件，再阅读状态机的 UART 接管。
