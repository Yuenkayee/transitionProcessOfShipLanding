# transitionProcessOfShipLanding
这是直升机着舰从进场到下降的过渡阶段，主要目的是从进场到实现对舰尾随，并最终进入下降阶段的判定窗口

## 仓库布局

| 路径 | 职责 |
| --- | --- |
| `src/ship_landing/algorithms/` | 按路径构造 → 路径预处理 → 制导划分模块。 |
| `src/ship_landing/adapters/` | 隔离 Python 与 MATLAB 之间的会话和数据转换。 |
| `matlab/model/`、`matlab/interface/` | 分别存放动力学、内环、海况模型及其对外调用接口。 |
| `configs/plans/`、`src/ship_landing/simulation/` | 批量计划、并发调度、单算例闭环和记录。 |
| `runs/`、`src/ship_landing/analysis/` | 运行产物与分析代码分开。约定每批使用独立目录，每个算例独立写日志和轨迹，批次汇总另存。 |
| `external/code/`、`external/docs/` | 分别存放可调用的第三方代码和参考文档，导入时记录来源、版本和许可。 |
| `paper/` | 论文工作目录；留空待导入。 |

## 服务器入口

先配置 Bash、uv 和满足 `pyproject.toml` 要求的 Python。基础示例使用 Python 标准库。第 5.1 节的正式模型试验另有 MATLAB 和绘图依赖，安装方式见下文。

```bash
./scripts/project.sh install  # 按 uv.lock 同步 .venv，安装缺失的 Python 依赖
./scripts/project.sh check    # 检查锁文件和环境是否同步，不安装
./scripts/project.sh plan configs/plans/example.json  # 检查 JSON 语法并预览，不启动仿真
```

依赖变更时，编辑 `pyproject.toml`，运行 `./scripts/project.sh lock`，并将 `uv.lock` 一起纳入版本管理。`simulate` 和 `analyze` 分别转入以下正式测试和报告入口。

### 第 5.1 节过渡阶段批量试验（Ubuntu 22.04 x86-64）

在仓库根目录执行以下命令。依赖安装使用 Ubuntu 软件包和 MathWorks 官方产品安装器（MPM）。服务器需具备能同时运行所选进程数的 MATLAB、Simulink、Navigation、Optimization、Control System 和 Robust Control Toolbox 许可证。可通过 `MATLAB_BIN` 指定现有可执行文件，通过 `MLM_LICENSE_FILE` 指定网络许可证服务器。首次安装默认写入 `~/.local/MATLAB/R2024b`，可用 `MATLAB_INSTALL_DIR` 指定其他位置。

```bash
./scripts/transition_batch.sh deps
./scripts/transition_batch.sh check
./scripts/transition_batch.sh trial --jobs 2 --out runs/transition/trial
./scripts/transition_batch.sh run --jobs 8 --out runs/transition/formal
./scripts/transition_batch.sh report --out runs/transition/formal
```

`--jobs` 指独立 MATLAB 进程数，默认取系统 CPU 数和 4 的较小值。每个进程从正式 SLX 建立私有副本，复用已加载的模型，并使用单计算线程和独立编译缓存。进程结束后清理临时副本和缓存。中断后用原命令和原目录继续，程序核对架次文件的大小及 SHA-256 摘要并补算缺失或无效的记录。数值模型或试验清单改变时使用新的目录。

主试验在距初始舰位 1852 米处取 24 个方位。按正北顺时针将全周分成 12 个 30° 扇区，每个扇区取起始方位，再从扇区内部均匀抽取一个角度（分辨率 0.000001°，抽样种子 20261207）。清单在两档来流、三种航迹偏角、12 个扰动编号及方法 A、B、C、D 间复用这些方位。主试验有 6912 架次，参数专项有 864 架次，其中 32 架次与主试验共用。

近距几何专项将入场水平距离设为 600 米、半径设为 300 米。12 个等距方位、三个偏角、两个来流水平和三个中位入场扰动编号（5102、5105、5108）组成 216 个配对场景、864 架次。三个批次去重后共 8608 架次。方法 A 使用六类 Dubins 候选和解析路径制导，要求末段圆弧的计划飞行时间严格大于 4 s。方法 B 为原六类候选规划与解析制导。方法 C 沿 B 的路径以约 50 米间隔采样，使用 60 米前视距离的三维 L1 制导。方法 D 使用原四类含直线段的规划与解析制导。原三方法正式批次的 A、B、C 分别对应本批次的 B、C、D。四种方法共用 H∞ 内环及阶段切换逻辑。

常规预测试从正式清单取 32 架次，覆盖触发末弧约束的舰艉方位、两种转弯半径和 600 米近距入场。正式测试另行指定新目录，例如 `runs/transition/formal16_abcd`。图 5.1-9 在同一张图中对照两档来流，选取扰动编号 5102、零航迹偏角和 12 个等距方位的 96 架次。常规预测试只含部分方位，生成图 5.1-4～5.1-8。主试验按 A−B、A−C、A−D 输出主要对比，另列 B−C、B−D。近距专项与航迹叠图分别核对 A 与 B、B 与 D。

五级、六级海况对应 CETI 的 `Uinf` 为 12、15 米/秒，`sigma_w` 为 3 米/秒。带限白噪声块的功率 `Cov=1.0`，采样周期为 0.02 秒，种子为 5101 至 5112。Simulink 对该块按功率谱密度取样，离散输出的理论方差为 `1/0.02=50`。试验将原始输出直接送给 CETI。每架次保存噪声样本、四通道等效扰动及实际输入，汇总时核对配对场景的共同时间窗。

| 运行目录内的内容 | 用途 |
| --- | --- |
| `试验清单.csv`、`运行计划.json` | 中文工况表、主试验与专项归属、模型与代码摘要 |
| `架次/编号.mat`、`架次/编号.json` | 压缩 MAT v7 全精度记录和校验摘要。每个物理算例只保存一次 |
| `日志/进度.log`、`日志/*.log.gz` | 批次进度、各进程历次运行的完整原始输出和异常信息 |
| `图表/` | 图 5.1-4 至图 5.1-9、表 5.1-1 和表 5.1-2 的 CSV 及可打印的 HTML 三线表，另附逐架次指标、近距专项配对、分层统计与复位记录 |

MAT 文件中的 `plan` 是三段解析路径，`points` 是含末端延长段的 L1 参考点。`trace` 按模型原始信号名保留采样值，`time` 是公共时间轴，例外时间轴保存在 `clocks`。`channels` 对应信号来源模块和端口。内容完全相同的数组通过 `aliases` 引用已保存数组，例如 `trace.(aliases.(信号名))`。方法C的实际下发速度读 `issued_mps`，原 Dubins 模块的输出仍作为独立记录保留。输入参数、初始配平、CETI 配置和求解器诊断均随架次归档。

到达任务时限属于可统计的飞行结局。启动、端口或日志校验异常单列为无效，脚本输出已有数据的图表并返回非零状态，同目录再运行时补算。图表汇总按入场条件和种子配对，正式测试按扰动编号进行 5000 次成簇重抽样；试运行只有一个扰动编号，区间列显示为缺测。

#### 用 tmux 手动登录并共享 MATLAB 会话

适用于 MATLAB 需要交互式账号登录的服务器。登录、依赖检查和调度在同一台服务器、同一 Linux 用户下执行。在仓库根目录指定已安装的 MATLAB，并安装 Ubuntu 软件包和匹配发行版的 Python Engine。R2024b 可使用 Ubuntu 22.04 自带的 Python 3.10。Engine 安装在用户缓存目录下的虚拟环境。第一次检查验证 tmux、Engine、绘图依赖和中文字体，逐会话的工具箱许可在登录后检查。

```bash
export MATLAB_BIN="$HOME/.local/MATLAB/R2024b/bin/matlab"
./scripts/transition_batch.sh shared deps
./scripts/transition_batch.sh shared check
./scripts/transition_batch.sh shared start --jobs 2
```

如果旧版脚本在 `Getting requirements to build wheel` 阶段报告 `canonicalize_version() got an unexpected keyword argument 'strip_trailing_zero'`，请同步修订后的脚本并重新执行 `shared deps`。它会在已有的 Engine 虚拟环境中安装相互兼容的构建工具，并使用这些版本构建 Engine。随后运行 `shared check`，即使此时还未登录任何 MATLAB 会话，也应显示“本机 tmux 和 MATLAB Engine 可用”。

启动命令创建两个独立的 tmux 登录终端，以 `-licmode online -nodisplay` 启动 MATLAB。依次执行下面两条命令。在每个终端按 MathWorks 提示完成认证，等到显示“共享会话 … 已就绪”，先按 `Ctrl-b`，松开后再按 `d`，即可分离并保留 MATLAB 进程。再次执行 `shared start` 会复用同名终端。采用其他许可配置时，可在首次创建时指定 `--licmode onlinelicensing` 或 `--licmode default`。

```bash
tmux attach -t ship_transition_001
tmux attach -t ship_transition_002
```

登录后先检查指定会话，再提交预测试。调度器通过 MATLAB Engine 按名称连接各个进程，每个进程处理一个分片。调度器遇到尚未共享或已被另一批次占用的会话时会报告名称。账号及口令只在 MathWorks 登录流程中输入。并发数受实际许可与内存限制。

```bash
./scripts/transition_batch.sh shared check --jobs 2
./scripts/transition_batch.sh shared trial --jobs 2 --detach --out runs/transition/tmux_trial
tail -f runs/transition/tmux_trial/日志/调度终端.log
```

如果检查列出的引擎名形如 `MATLAB_1339`，这些 MATLAB 已经共享。要复用现有进程，在提交检查和运行命令的同一个 shell 中设置 `TRANSITION_ENGINE_NAMES`，用空格分隔本次分配给仿真的实际名称。以下用两个会话举例。

```bash
export TRANSITION_ENGINE_NAMES='MATLAB_1339 MATLAB_1352'
./scripts/transition_batch.sh shared check --jobs 2
```

普通提交和 `--detach` 提交均按所列顺序分配会话、按实际名称加锁。直接使用已有 MATLAB 时可跳过 `shared start`。默认引擎名包含进程号，重启 MATLAB 后按 `shared check` 的输出更新名单。执行 `unset TRANSITION_ENGINE_NAMES` 可恢复使用 `ship_transition_001` 等固定名称。

预测试日志显示“调度结束，退出码 0”后，可用同一组会话提交正式测试。`--detach` 为调度器单独创建 tmux 终端（预测试为 `ship_batch_trial`，正式测试为 `ship_batch_run`），SSH 断开后仍会接收进度、保存校验摘要并生成图表。省略该选项可在当前终端前台调度。两种方式均沿用上表的归档和断点续跑机制。

```bash
./scripts/transition_batch.sh shared run --jobs 2 --detach --out runs/transition/tmux_formal
tail -f runs/transition/tmux_formal/日志/调度终端.log
```

四方法试验使用 16 个已登录会话时，在仓库根目录依次执行以下命令。已有默认名称的会话可直接复用；使用实际引擎名称时，按上文设置 `TRANSITION_ENGINE_NAMES`。待预测试的调度日志返回退出码 0 后，再提交正式批次。

```bash
./scripts/transition_batch.sh shared check --jobs 16
./scripts/transition_batch.sh shared trial --jobs 16 --detach --out runs/transition/trial16_abcd
# 预测试结束后
./scripts/transition_batch.sh shared run --jobs 16 --detach --out runs/transition/formal16_abcd
```

增大并发数时，再次执行 `shared start --jobs N`，登录新增的终端，并在检查和测试命令中使用相同的 `--jobs N`。批次结束后可直接复用这些专用会话。全部任务结束后，进入各会话，在 MATLAB 提示符输入 `exit` 以退出并释放许可证。

**24 并发、48 架次的内存预测试（Ubuntu）**。已有 24 个共享会话时，使用新目录提交即可。工况取自正式清单，覆盖两档风速、四种方法、250 和 300 米两种半径，以及三个扰动编号（5102、5105、5108）。首次运行给每个会话分配两个不同算例，依次执行。

```bash
out="runs/transition/memory24_$(date +%Y%m%d_%H%M%S)"
./scripts/transition_batch.sh shared check --jobs 24 &&
  ./scripts/transition_batch.sh shared trial48 --jobs 24 --detach --out "$out"
tail -F "$out/日志/调度终端.log"
```

在同一终端执行 `tail -F "$out/日志/内存采样.csv"` 可查看每两秒的采样值。基线取自会话已登录、仿真分片尚未启动时。主机已用按 Linux 的 `MemTotal - MemAvailable` 计算，包括其他进程；主进程 RSS 合计只在本次全部参测 MATLAB 的数据都可读取时填写，可能重复计算共享页。日志同时记录执行算例的会话数和交换区用量。仿真结束后，调度日志汇总采样峰值和最低可用内存。复现完整负载请用新目录，同目录续跑会复用已归档的算例。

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

### 在 Simulink 界面运行 Dubins 闭环

在 MATLAB R2024b 打开 `matlab/model/inner_loop/simu/Close_Loop_transition.slx`，双击 **Flight plan** 选择架次并设置下列参数。模型使用 Navigation Toolbox 的 `dubinsConnection`、Optimization Toolbox 的 `fsolve`、Control System Toolbox 及 Robust Control Toolbox 的 H∞ 综合，以及 Simulink。

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `r_dubins` | 300 m | 左、右圆弧的半径，100 节时相当于约 42.0° 的协调转弯坡度 |
| `d_dubins` | 150 m | 到达时刻舰船正南的水平距离 |
| `d_afterTransition` | 95 m | 稳定跟舰点到舰船正南的距离，取值在 0 和 `d_dubins` 之间 |
| `h_afterTransition` | 50 m | 稳定跟舰点的海面高度，NED 的 D 坐标为其负值 |
| `v_heli` | 100 kt | 改平及 Dubins 段的速度指令模长 |
| `EntryAttitude` | Course aligned | 进场实际偏航角等于水平航迹角 `atan2(v_E,v_N)`。滚转、俯仰与机体速度由前飞配平确定。Historical 和 Forward trim 保留为旧算例对照 |
| `v_ship` | 30 kt | 舰船沿正北的恒速，要求小于直升机速率 |

三个旧测例的实际起点相对原规划起点偏东 12 m、偏高 3 m，初始高度依次为 53、78、103 m。默认速度下完整入场 NED 速度沿用原测例。架次 2、3 带下降速度，先用 2 s 匀速改平，固定水平航迹方向，航迹倾角线性减至零。Dubins 机动从改平完成的位置开始，在该高度内完成。架次 1 直接进入等高段。

交互模型默认采用方法 A。末弧时长下限在 `transition_init.m` 中设置（4 s），由 `dubins_plan.m` 的第七个参数传入。时长按末段圆弧长度除以机速计算。先检验原六类 Dubins 曲线的最早相遇解；满足时长下限时沿用该路径。否则分别搜索各曲线族在移动舰后目标处的相遇时刻，必要时允许在末段同一圆上增加整圈。每个候选都按其自身的到达时间更新舰位，用弧长、终点位置与终端北向航迹角复核，再从通过复核的候选中选取最早到达者。原本直飞或仅需小角度转向的工况可能因此绕行较长圆弧。数值搜索覆盖规定的三段动作序列；未能验证相遇解时返回规划失败。

未指定时长下限或将其设为 0 时，规划器按原规则求解。正式批次中的方法 B、C、D 使用此设置。

**Dubins tracking** 每 0.02 s 生成 NED 速度指令，正式内环的输入、输出端口使用节。**Stern capture** 根据所选速度反馈、积分位置和九状态模型的实际姿态切换阶段。仿真持续到稳定跟舰判定成立，或达到超时上限。

1. **捕获舰后点。** 自计划到达时刻起，三维舰后点误差须 ≤2 m，实测水平航迹偏北须 ≤2°，地向速率绝对值须 <0.70 m/s。超出计划 30 s 仍未捕获会以失败结束。
2. **等高减速。** 锁定捕获时的高度和水平航迹方向，修正横向偏移和高度偏差。指令速率从捕获前的指令值 `v_heli` 平滑过渡到舰速，滤波时间常数按捕获时的实测速率计算。两级低通的初始时间常数取 `0.70 × 剩余纵向距离 / (2 × 初始相对速率)`，范围为 0.1 至 3 s。滤波尾段在 8 至 10 倍时间常数之间平滑收束。NED 内环按滤波后的指令模长计算缩放增益，指令进入原生内环时除以该增益，速度反馈用同一增益还原。默认 100 节巡航对应原生约 30 节，跟舰时恢复 1∶1。
3. **追近移动目标。** 滤波结束且实测速度矢量与沿捕获航向的舰速之差 ≤0.25 m/s 后，追近参考切换到 `[v_ship*t − d_afterTransition, 0, −h_afterTransition]`（此式舰速使用 m/s）。以正北舰速为基准，逐轴叠加 `(2/π) × 限幅 × atan(位置误差 / 距离尺度)`。北、东、地三轴限幅分别为 3、2、1.5 m/s，距离尺度分别为 4、3、2 m，修正量在追近入口经两级 1 s 低通响应平滑接入。
4. **稳定跟舰。** 三维位置误差 ≤1 m、相对舰船的三维速度误差 ≤0.20 m/s、航迹偏北 ≤1°（舰速为零时略去航迹角）、绝对偏航角偏北 ≤2°、滚转和俯仰相对原配平的偏差均 ≤2°，且机体系角速率 `p`、`q`、`r` 的绝对值各 ≤5°/s。所有条件连续满足 3 s 才判定完成，中途越界会重计时。捕获后的超时预算为 90 s 加上初始高度差除以 1.5 m/s、两目标纵距差除以 3 m/s。超时会以失败结束。

阶段切换与停止门限位于 `matlab/interface/after_transition_phase.m`，低通响应与追近制导律位于 `matlab/interface/after_transition_command.m`。理想分支直接积分指令速度，并使用并行运行的九状态模型判定姿态；正式分支使用同一模型的实际速度与姿态。

顶层 **Manual Switch** 的第 1 路为理想速度反馈，第 2 路（默认）为正式直升机反馈。正式分支内嵌从 `external/code/inner_loop/simu/HELI_CONT_V_NED.slx` 导入的 `HELI_CONT` 子系统。初始化从 `external/code/inner_loop/datas/landingParam.mat` 加载参数，使用同目录树下的模型和算法。转弯配平前馈与原固定 H∞ 的闭环修正相加，送入原九状态动力学。额外的状态输出供任务监督器读取。理想分支的姿态门限同样使用实际并行内环。

运行 `./scripts/project.sh dubins` 按模型保存的入场设定运行三组理想与正式闭环，记录首帧实际偏航角、航迹角及环绕到 ±180° 的差值，并在 Course aligned 初态下验证左转一周、右转一周和直飞。运行 `./scripts/project.sh dubins Historical` 可复现原入场姿态。批处理先写入各架次的结果和状态，任何架次未达标时会返回非零退出码。目录 `runs/dubins/run_*/` 包含 `summary.csv`、`actions.csv`、各架次的 `ideal.csv`、`formal.csv` 和 `comparison.png`。汇总记录捕获、追近和完成时刻，逐步日志记录相对舰船的位置与速度误差、端口增益、姿态及角速率。对比图显示全程水平航迹、捕获后的舰后距离、高度和地速。Normal 模式下的实时与结束轨迹窗口同时标出 AfterTransition 移动目标。

### L1 正式内环对比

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
