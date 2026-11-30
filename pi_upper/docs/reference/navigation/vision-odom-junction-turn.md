# 视觉路口与里程计补盲转弯

本文档曾是路口交接专题的独立入口，现作为兼容入口保留。教学版见 [`docs/learning/04-control.md`](../../learning/04-control.md) 与 [`docs/learning/05-topology-state-machine.md`](../../learning/05-topology-state-machine.md)。

当前实现应以 `navigation/road_follow/junction_turn.py`、`arrival_policy.py`、`config/nav_camera.yaml` 和对应测试为准：视觉先锁存支路，随后使用前方检测带/里程策略确认交接，定距动作完成后由 Agent 决定下一动作。
