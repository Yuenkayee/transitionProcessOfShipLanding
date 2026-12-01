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

运行 `./scripts/project.sh routes` 生成 `runs/route_demo/waypoints.csv` 和同图叠加的 `routes.svg`。示例固定随机种子 20261201，从正北起均匀抽取水平方位角，再转换为三维 `angle_ship`：绝对值为舰到机矢量与正北的夹角，符号区分东（正）、西（负）。R 为三维斜距；舰船初始中心为海面原点，示例初始机高等于目标高度 50 m。第一段以三维恒速到达移动的舰后参考点，等分数使间距最接近 `d1-d2`。第二段不拆分，持续时间为 `(d1-d2)/(v_heli-v_ship)`（速度换算为 m/s）。输出时间均相对初始时刻，位置采用 NED 米制坐标。
