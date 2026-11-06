# 拓扑定位、纯视觉到点与可选 RFID 测试

本文档曾是当前导航状态的独立说明，现作为兼容入口保留。详细、带证据的学习说明已迁移到 [`docs/learning/05-topology-state-machine.md`](../../learning/05-topology-state-machine.md)。

## 当前边界

- `--turn-at-junction` 的节点推进由拓扑 Agent 和视觉/ODOM 到点策略共同决定，当前主链不等待 UID 来定位节点。
- `--turn-at-rfid` 是独立 RFID 硬件转向测试，不等于拓扑任务的节点定位。
- 具体实现入口：`navigation/road_follow/arrival_policy.py`、`junction_turn.py`、`rfid_arrival.py`、`departure.py`、`agent/route_agent.py`。

这是文档兼容页，不新增运行时逻辑；历史 UID 设计仍保留在 `docs/superpowers/specs/` 并明确标为早期方案。
