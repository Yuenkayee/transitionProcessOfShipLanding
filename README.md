# transitionProcessOfShipLanding
这是直升机着舰从进场到下降的过渡阶段，主要目的是从进场到实现对舰尾随，并最终进入下降阶段的判定窗口

## 仓库布局

| 路径 | 职责 |
| --- | --- |
| `src/ship_landing/algorithms/` | 按路径构造 → 路径预处理 → 制导划分模块。 |
| `src/ship_landing/adapters/` | 隔离 Python 与 MATLAB 之间的会话和数据转换。 |
| `matlab/model/`、`matlab/interface/` | 分别存放动力学、内环、海况模型及其对外调用接口。当前未导入模型。 |
| `configs/plans/`、`src/ship_landing/simulation/` | 批量计划、并发调度、单算例闭环和记录。 |
| `runs/`、`src/ship_landing/analysis/` | 运行产物与分析代码分开。约定每批使用独立目录，每个算例独立写日志和轨迹，批次汇总另存。 |
| `external/code/`、`external/docs/` | 分别存放可调用的第三方代码和参考文档，导入时记录来源、版本和许可。 |
| `paper/` | 论文工作目录；留空待导入。 |

## 服务器入口

先配置 Bash、uv 和满足 `pyproject.toml` 要求的 Python。当前只用标准库；MATLAB 及其许可证由服务器单独配置，待确定模型版本后再选择 Python 桥接依赖。

```bash
./scripts/project.sh install  # 按 uv.lock 同步 .venv，安装缺失的 Python 依赖
./scripts/project.sh check    # 检查锁文件和环境是否同步，不安装
./scripts/project.sh plan configs/plans/example.json  # 检查 JSON 语法并预览，不启动仿真
```

依赖变更时，编辑 `pyproject.toml`，运行 `./scripts/project.sh lock`，并将 `uv.lock` 一起纳入版本管理。`simulate` 和 `analyze` 是后续开发入口，当前调用会明确报未实现，不产生仿真结果。

运行 `./scripts/project.sh routes` 生成 `runs/route_demo/waypoints.csv` 和同图叠加的 `routes.svg`。示例固定随机种子 20261201，从正北起均匀抽取水平方位角，再转换为三维 `angle_ship`：绝对值为舰到机矢量与正北的夹角，符号区分东（正）、西（负）。R 为三维斜距；舰船初始中心为海面原点，示例初始机高等于目标高度 50 m。两段分别按三维长度等分，各自选择使实际间距最接近 `delta_wayPoint`（默认 50 m）的正整数等分数。A₁ 只输出一次，第二段中间点依次命名为 `A_11`、`A_12` 等。输出时间均相对初始时刻，位置采用 NED 米制坐标。
### 锐角预处理

`./scripts/project.sh preprocess` 以默认舰后距离 500/150 m 生成三组锐角对照，输出 `runs/preprocessing_demo/routes.svg` 及包含两种轨迹的 `waypoints.csv`。`processed, count = preArrangeTrace(planned, R=300, intenseAngle=0.5, sizeData=len(planned))` 直接使用 `construct_route` 的 `Waypoint` 列表；`L1_distance` 保留但不参与计算。原 MATLAB 的 10/20/10 三段弧采样保留；左边界截断在首点，若末采样点与保留边界重合则去重。恰好共线的折返没有唯一平面，会显式报错。处理后按原航路平均速度重新计时，不保证到达固定终点时仍与移动舰船保持原定间距。

### 理想内环 L1 跟踪

```python
from ship_landing.algorithms.guidance import L1TrajectoryTracker
from ship_landing.algorithms.path_preprocessing import preArrangeTrace

reference, count = preArrangeTrace(planned)
tracker = L1TrajectoryTracker(reference, L1_distance=60.)  # 每架次单独初始化
load_ned = tracker.step(current_position, current_velocity)  # 每周期调用，m 与 m/s
```

无需 MAT 文件。跟踪器缓存不可变的三维路径坐标、各航段方向和长度平方，按 `TrackingLaw/TrackingSys` 的反馈顺序维护 `rp_idx`（1 基）、`rp_prop`（初值 0）。参考点是在有限前向搜索窗内沿路径遇到的第一个 L1 球面交点；用解析线段求交代替原 MATLAB 的分段二分。未找到交点时按投影保持或渐进推进；终点进入前视球后允许沿末段射线外推，参考点越过终点并不代表飞行器已经到达。

返回的三个分量是 NED **比力除以 g**，不是航迹系过载，也不是净加速度。水平直飞时为 `(0, 0, -1)`。理想内环用 `a_NED = 9.81 * (n_N, n_E, n_D + 1)` 积分，重力只加回一次。保持原制导律的正弦死区 0.01；零速或重合的相邻航路点显式报错。

运行 `./scripts/project.sh guidance` 生成三个独立架次。示例沿用 −20°、8°、24° 水平方位，规划初高分别为 50、75、100 m；初始速度沿首段，实际起点相对规划起点偏东 12 m、偏高 3 m。使用无风、无饱和、无响应延迟的质点模型，0.02 s 显式中点积分（含半步反馈），不回放规划位置或速度。进入末段且实机位置距固定终点不超过 2 m 记为到达，180 s 超时记为未到达；不据此判定着舰或舰后间距达标。

`runs/guidance_demo/case_01/` 至 `case_03/` 各有一张 `tracking.svg`（等比例平面与高度剖面，叠加原始规划、预处理参考、闭环轨迹），以及路径和逐步状态/过载 CSV。`runs/guidance_demo/summary.csv` 汇总到达状态、时间、终点误差和三维路径误差；路径误差取到预处理后折线最近点的距离，不是同时间戳的位置差。
