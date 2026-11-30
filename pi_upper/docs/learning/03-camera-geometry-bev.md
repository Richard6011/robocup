# 03. 相机几何、BEV 与 IPM：把像素变成米

## 1. 这个技术要解决什么实际问题？

前视图中同样宽的道路越远越窄，像素横向误差不能直接当作车体横向误差。IPM（Inverse Perspective Mapping，逆透视映射）把一块假设为平面的地面变成固定米制网格，控制层才能比较“道路中心在车右 8 cm”这类量。

当前仓库使用平面地面模型；**[未知]** 镜头畸变是否已校正、四点标定文件和车体旋转中心的实测值未提供。

## 2. 坐标系和符号

代码 [`vision/ipm_proto/ipm.py:1-5`](../../vision/ipm_proto/ipm.py) 约定：

- 车辆/地面坐标：`X` 向右，`Y` 向前，`Z` 向上，单位米。
- BEV 像素：`u` 向右，`v=0` 是远端，`v=height-1` 是近端。
- `BevConfig`：`x_min..x_max` 是横向窗口，`y_min..y_max` 是车前距离窗口。
- 控制层角速度正号是左转，因此 `x>0`（目标在右侧）通常需要负 `omega` 把车头向右修正。

坐标示意：

```text
                 +Y 前方
                  ↑
       X<0 左  车体原点  X>0 右
                  ⊙
                  +Z 向上
```

BEV 的像素和地面互换公式在 `BevConfig:54-64`：

\[
u = \frac{X-x_{min}}{m_{px}},\quad
v = \frac{y_{max}-Y}{m_{px}}
\]

\[
X=x_{min}+u m_{px},\quad Y=y_{max}-v m_{px}
\]

其中 `m_px=m_per_px`（米/像素）。`v` 的方向反过来是因为图像行号向下，而远处 `Y` 更大。

## 3. 针孔投影与外参

[`CameraExtrinsics.project_ground`](../../vision/ipm_proto/ipm.py)（行 107-138） 假设相机光心在车辆原点正上方 `height_m`，水平面内光轴指向 `+Y`，再绕相机 X 轴低头 `pitch_rad`。地面点 `(X,Y,0)` 平移到相机中心后，代码先构造：

\[
x_1=X,\quad y_1=height_m,\quad z_1=Y
\]

低头旋转后的 OpenCV 相机坐标：

\[
y_2=\cos p\,y_1-\sin p\,z_1,\qquad
z_2=\sin p\,y_1+\cos p\,z_1
\]

再用针孔模型：

\[
u=f_x\frac{x_1}{z_2}+c_x,\qquad
v=f_y\frac{y_2}{z_2}+c_y
\]

成立条件是 `z_2>0`，否则点在相机后方/光学平面上，代码抛 `ValueError`。`fx/fy` 单位是像素，`cx/cy` 是像素，`height_m` 是米，`pitch_rad` 是弧度。

配置当前写成 `height_m=0.13`、`pitch_deg=28`、`fx=fy=698.37`、主点 `(640,360)`；这些是运行初值，不等于已完成标定。角度配置用度，进入 `CameraExtrinsics` 前转换为弧度（`pipeline.py:64-76`）。

## 4. 单应矩阵从哪里来？

地面是平面时，四个不共线地面点和它们的图像像素之间存在 3×3 单应矩阵 `H`：

\[
\lambda\begin{bmatrix}u_{bev}\\v_{bev}\\1\end{bmatrix}
=H_{img\to bev}
\begin{bmatrix}u_{img}\\v_{img}\\1\end{bmatrix}
\]

`Ipm.from_image_ground_points`（`ipm.py:150-165`）先把地面点转成 BEV 像素，再调用 `cv2.getPerspectiveTransform`。`Ipm.from_extrinsics`（`:167-172`）用外参把 BEV 四角投到图像，然后求同一个 H。运行时：

- `warp_to_bev` 调 `cv2.warpPerspective`；mask 必须用 `INTER_NEAREST`，否则边界会产生灰度混合。
- `H_bev_to_img` 是 H 的逆，用于合成数据/可视化。
- `image_points_to_ground` 先投到 BEV，再按米/像素反解 `(X,Y)`。

`pipeline.make_ipm` 还会优先使用手动标定的 runtime activation；参数或分辨率变更时 `BevProjector` 重建 H（`pipeline.py:155-170`）。

## 5. mask 如何变成中心线

### 5.1 简单中心线

[`extract_centerline`](../../vision/ipm_proto/centerline.py)（行 14-59） 从 BEV 近端到远端逐行处理：

1. 布尔化 mask；
2. 找出该行道路列 `xs`；
3. 若像素数不少于 `min_pixels`，取 `median(xs)`；
4. 用 `bev_px_to_ground` 得到 `(x_m,y_m)`。

中位数比最左/最右更抗毛边，但遇到侧向支路会把整段扩宽的中点拉偏。

### 5.2 路宽先验

当前控制链调用 `extract_centerline_with_width_prior`（`pipeline.py:110-130`）。[`prior.py:15-176`](../../vision/ipm_proto/prior.py) 的策略是：

- 从近端连续主路估计宽度和局部斜率；
- 每行在连续段中优先选择靠近预测中心的 band；
- 超过 `max_width_m` 或突然扩宽时，只取期望宽度窗口，避免把支路并进中心；
- 保留原始 mask 给路口分类，先验只改变控制中心线。

配置 `road_prior` 是 `expected_width_m=0.20`、`min_width_m=0.14`、`max_width_m=0.32`（`config/nav_camera.yaml:103-110`）。代码默认值是 0.8/0.35/1.15，但运行配置会覆盖它；“代码默认”和“比赛车道 200 mm”不能混写。

## 6. 时间平滑和路口几何

`CenterlineSmoother`（[`temporal.py:12-55`](../../vision/ipm_proto/temporal.py)）按 Y 找上一帧近邻 X，再做：

\[
x_t^{smooth}=\alpha x_t+(1-\alpha)x_{t-1}
\]

`alpha=0.70`、`y_match_tol_m=0.04` 在配置 `:184-189`。它不改变 Y，也不跨帧保留空 mask；空输入会清空历史，这是安全停车和转弯重捕获所需的退化策略。

`classify_junction`（[`junction.py:61-150`](../../vision/ipm_proto/junction.py)）用近端道路估计 lane 中心/宽度，再检查主车道外的左右连续开口、走廊末端和 0.34–0.48 m 的前方带；`JunctionTracker` 要求同类连续多帧才更新显示结果。路口检测不能直接等于转弯命令，命令还需地图和状态机确认。

## 7. 参数变化的实际影响

| 改动 | 可能现象 | 先检查 |
| --- | --- | --- |
| `height_m/pitch_deg` | BEV 纵向尺度错，预瞄点偏远/偏近 | 用四个已知地面点投影回图像 |
| `fx/fy/cx/cy` | 横向比例或主点偏移 | 直线道路的 `near_x_m` 是否随画面位置漂移 |
| `y_min/y_max` | 近端死区/远端不可见 | `lookahead_covered`、`y_min_m/y_max_m` |
| `m_per_px` | 路宽、连续帧阈值和像素数量一起改变 | `bev.shape` 与 `road_prior` 单位一致性 |
| `expected_width_m` | 支路被合并或主路被截窄 | 原始 mask 与先验中心线对比 |
| `smooth_alpha` | 低值更稳但滞后，高值更灵敏但抖动 | 录像中的中心线和角速度时间序列 |

## 8. 出错时的排查顺序

1. 确认输入 mask 和 BEV shape 与 `BevConfig.height_px/width_px` 相等。
2. 画出 `corner_grounds`、`corner_bev_px` 和 H 变换后的四边。
3. 对同一地面点执行“地面→图像→BEV→地面”闭环，误差按米记录。
4. 再观察中心线、路宽、预瞄点，最后才调控制增益。
5. 转弯后检查 `smoother.reset()` 和 stream source 是否清掉旧方向帧。

## 9. 验证理解

- `vision/ipm_proto/tests/test_pipeline.py`：IPM/中心线端到端合成数据。
- `test_prior_temporal.py`：路宽先验和 EMA。
- `test_junction.py`：支路、直路和路端分类。
- 用 `synth.py` 生成已知几何 mask，改变一个参数后比较中心线误差。

## 10. 练习题

1. 给定 `x_min=-0.5`、`m_per_px=0.01`，BEV 第 50 列对应哪个 X？
2. 为什么 `warp_to_bev(mask)` 不能使用线性插值？
3. 解释路宽先验为什么只影响控制中心线，不直接修改原始 mask。
4. 在 `pitch_deg` 增大时，远端地面点的图像位置会怎样变化？先用代码验证，再给几何解释。
5. 为“直路被误判 corner”设计一组 mask 单测，至少覆盖空洞、侧向孤立噪声和连续支路。

## 代码阅读路线

`BevConfig` → `CameraExtrinsics.project_ground` → `Ipm.from_extrinsics` → `Ipm.warp_to_bev` → `extract_centerline_with_width_prior` → `CenterlineSmoother.update` → `classify_junction`。断点优先放在 `pipeline.py:100-150`，观察同一帧的 `bev_mask.shape`、`prior_points`、`output_points`、`y_min_m/y_max_m`。
