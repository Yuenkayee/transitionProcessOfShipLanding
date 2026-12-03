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

### 在 Simulink 界面运行整个闭环

在 MATLAB R2024b 中打开 `matlab/model/inner_loop/simu/Close_Loop_transition.slx`，双击顶层 **Flight plan**，选择架次，然后点击 **Run**。架次 1、2、3 的初始水平方位与规划高度依次为 −20° / 50 m、8° / 75 m、24° / 100 m。模型从自身位置查找仓库内的配平数据、MATLAB 类和初始化函数。首次编译和内环控制器综合可能需要一些时间。

在 **Normal** 模式下，仿真开始时自动打开“过渡阶段航迹”窗口。左图俯视东、北坐标，右图显示三维航迹，高度取 NED 地向坐标的相反数。两图叠加原始离散航路点、原始规划折线、预处理参考路径和实际航迹；橙色实点标记当前机位。仿真结束或点击 **Stop** 后，窗口保留截至停止时刻的完整航迹。切换架次再运行，窗口会重新绘制。

运行时在模型工作区生成原始与预处理航路 `plannedNED`、`referenceNED`（3×点数，米）。定步长 `ode4` 每 0.02 s 推进动力学，L1 以同一周期更新过载和终点判断。模型工作区的 `commandPeriod` 为 0.5 s（2 Hz）。恒速转向模块按此周期采样 L1 过载，用 0.5 s 积分得到下一拍的速度指令。内环从首段初速开始，在相邻指令时刻之间保持同一组 NED 速度分量。内环端口输入、输出均为节。点击 **Simulation Data Inspector**，可对比 `velocity_command_kn`、`velocity_feedback_kn`，查看 `position_NED_m`、`load_NED_g` 和参考点进度 `rp_index_fraction`。同一组信号也保存在仿真输出 `out.logsout` 中。模型在进入末段的 2 m 终点球或达到 180 s 时停止。

### Simulink 正式内环对比

运行 `./scripts/project.sh compare-heli`。需 MATLAB/Simulink R2024b、Control System Toolbox、Robust Control Toolbox 及模型所需编译环境；可用 `MATLAB_BIN` 指定 MATLAB 可执行文件。命令先重算相同三架次的理想基线，再用 `matlab/model/inner_loop/simu/HELI_CONT_V_NED.slx` 的完整内环运行。不会用理想轨迹替代正式模型结果。

正式闭环每 0.02 s 将模型输出速度（节）换算为 m/s，连同其连续积分得到的 NED 位置送回 Python L1。每架次以首段初速模长为指令速率 `V`。设当前指令单位方向为 `u`，将 L1 的 NED 净加速度 `a` 投影为 `a_perp = a − (a·u)u`，向该分量的方向转动 `|a_perp| dt / V` 弧度，得到下一拍的单位方向。Simulink 从初速开始逐拍施加 `V u`，在端口前换算为节。理想基线继续使用原质点中点积分，便于跨版本比较。

每架次取首段理想速度的水平方位 `atan2(v_E,v_N)` 为配平偏航，沿用原滚转、俯仰和机体系配平速度 `V_0`。按该绝对姿态把首帧三维速度指令（正常分支在模型内部乘以 0.3）转换到机体系，用与 `V_0` 的差初始化被控对象。NED 指令转机体系使用配平姿态加上滤波后的姿态扰动。新版模型直接反馈 NED 输出，初始实测速率等于设定速率乘以端口增益乘积 `0.3 × 3.333 = 0.9999`，三维方向与首段一致。

每次运行写入独立的 `runs/heli_comparison/run_*/`：`summary.csv` 给出是否到达、时间、三维路径 RMS、最大误差、终点距离和首次低于海平面的采样时刻；另列首次越界前的三维路径 RMS。每个架次的 `comparison.svg` 叠加原始规划、预处理参考、理想闭环和正式闭环，并放大起始 5 s 高度响应。正式轨迹绘至首次越界或仿真结束。`formal.csv` 记录模型反馈、速度指令、过载与参考点进度。到达条件仍为末段进入 2 m 终点球，180 s 未到达即超时。模型没有触海碰撞处理，低于海平面后的轨迹仅为数值延拓。方向对齐不等于求解了新的稳态配平；该 LPV 模型偏离配平范围时的输出不能解释为真实飞行性能。

### 理想过载积分回放

`./scripts/project.sh replay-heli` 单独测试正式内环对既定速度指令的响应。与 `compare-heli` 不同，正式模型不向制导器反馈。三个架次各自从相同初速出发，用理想积分器实际采用的半步 NED 过载离线重建速度：`v[k+1] = v[k] + Δt × 9.81 × (n_N, n_E, n_D+1)[k+½]`。只用理想初速和过载生成指令；后续理想速度仅用于核验。Simulink 以 0.02 s 零阶保持回放指令，入模前从 m/s 换成节，模型的实际反馈速度换回 m/s 后积分位置。每架次在对应理想日志结束时停止，不沿用闭环试验的 180 s 超时。

每次生成独立的 `runs/heli_replay/run_*/`。每架次的 `midpoint_load.csv`、`command.csv`、`response.csv` 分别保存原始半步过载、积分指令和实测模型端口指令/输出。`tracking.csv` 为同期理想基线；`replay.svg` 叠加两条轨迹，含等比例北东平面、全程和前 5 s 高度图。`replay_summary.csv` 的三维位置差在**相同时刻**计算，不是到规划折线的最近距离；首次低于海平面后的数据仅作数值比较。

`initialization.csv` 用模型零时刻的状态和内环指令核验三维初速方向、机体系速度误差及偏航误差；另列出 0 到 0.02 s 的正常指令增量。`startup.svg` 将起始 5 s 的指令和反馈按北、东、地三个方向分别绘制。消除首帧的不匹配不意味着后续指令恒定或内环无跟踪误差。

### 内环响应诊断

运行 `./scripts/project.sh diagnose-heli runs/heli_comparison/<已有完整闭环运行目录>`。试验不改 `.slx` 原件、滤波器、控制器或制导律。以前述三架次中的第一架次初态启动五次独立仿真：保持初速 30 s；在 2 s 时分别给北、东、地轴增加 1 m/s 并保持；最后回灌原闭环前 5 s 的实际指令。四个小信号算例使用同一噪声种子，按相同时刻扣除恒指令响应。检查实际入模指令、反馈变换输出、制导端实测速度及机体系内部状态。直接输出的模型中，两处 NED 反馈采样应重合。`t50`、`t90` 是从施加阶跃到**首次**达到目标增量 50%、90% 的时间，不是稳定时间。

诊断使用被测架次保存的 SLX 副本。`runs/inner_response/run_*/step_metrics.csv` 与 `steps.svg` 给出单轴响应，`failure.svg` 显示第一架次前 5 s 内截至首次越界的指令和反馈。`command_growth.csv` 检验指令速率平方的漂移。对归档的分量欧拉积分架次，另列出指令与实速不一致项和欧拉离散项。`kinematic_controls.csv` 使用相同的指令生成方法，比较速度时间常数为 0 和 1 s 的质点。
