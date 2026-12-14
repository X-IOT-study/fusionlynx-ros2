# FusionLynx 实验采集与离线分析脚本

`scripts/` 存放 FusionLynx 的 rosbag2 采集编排、融合 profile 自动化实验、bag 离线质量统计、RTAB-Map 数据库轨迹/点云只读导出以及 `evo` 多轨迹对比绘图脚本。

## 总览

| 脚本 | 职责 | 运行依赖 |
|---|---|---|
| `collect_fusion_test_bag.py` | 录制 rosbag2、按墙钟受控停止、生成实验元数据与三张 CSV 统计表 | ROS 2 Humble (`ros2 bag`)、`motioncore_analyze_bag.py` |
| `run_fusion_profile_experiment.py` | 自动拉起 `fusionlynx_bringup pc.launch.py`、等待话题就绪、录包并导出轨迹 | ROS 2 Humble、`fusionlynx_bringup` |
| `motioncore_analyze_bag.py` | 离线读取 rosbag2，统计频率、间隔、Header 覆盖率与 `bag_minus_header_*` 偏移 | Python `rosbags`、`src/motioncore/motioncore_msgs/msg/EncoderRaw.msg` |
| `export_rtabmap_trajectory.py` | SQLite 只读读取 RTAB-Map `Node.pose`，导出 TUM/CSV 与报告 | Python 3 标准库 (`sqlite3`) |
| `export_rtabmap_db_to_pcd.py` | SQLite 只读解码 `Data.scan` + `Node.pose`，导出全局与传感器局部 PCD | Python 3 标准库 + `numpy` |
| `compare_trajectories_evo.py` | 调用 `evo_traj` 生成多轨迹 XY/XYZ/RPY/速度对比图 | `evo` 虚拟环境 (`--evo-bin`)、`matplotlib` |
| `motioncore_record_bag.sh` / `motioncore_pi_diag.sh` | 树莓派端按 profile 录包与系统资源/USB/内核诊断采样 | Bash、ROS 2 Humble |

子目录说明：
- [archive/README.md](./archive/README.md)：历史根目录诊断与 CLion 构建脚本归档。
- `templates/`：三张标准 CSV 表头模板（`experiment_runs.csv`、`bag_topic_stats.csv`、`bag_quality.csv`）。

## 先决条件

### 目标环境

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Ubuntu | 22.04 LTS | 本仓库验证环境 |
| ROS 2 | Humble | 仅录包与自动实验脚本需要 source ROS 2 与工作区 overlay |
| Python | 3.10+ | 离线分析与导出脚本 |

### 需要拉取的代码与依赖安装

离线分析脚本依赖 `src/motioncore/motioncore_msgs/msg/EncoderRaw.msg` 注册自定义消息类型，因此需初始化 `src/motioncore` 子模块：

```bash
cd ~/ros2_ws
git submodule update --init --recursive src/motioncore
```

安装 Python 与可选 `evo` 依赖：

```bash
# rosbag2 离线解析依赖
python3 -m pip install --user rosbags numpy matplotlib

# 若使用 compare_trajectories_evo.py，建议在独立 venv 中安装 evo，并通过 --evo-bin 指定路径
python3 -m venv ~/.venvs/evo
~/.venvs/evo/bin/pip install evo matplotlib PyQt5
```

> 这些脚本无需单独编译，但运行 `run_fusion_profile_experiment.py` 前需确保工作区已完成 `colcon build --symlink-install --packages-up-to fusionlynx_bringup`。

## 运行与使用

### 1. 采集测试 bag

在已经启动 MotionCore、UniLidar、FAST-LIO 和融合链路的终端中运行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

python3 scripts/collect_fusion_test_bag.py \
  --experiment-id exp010 \
  --fusion-profile E \
  --scene lineturn \
  --repeat-index 1 \
  --duration 60 \
  --output-root ~/rosbags/fusionlynx \
  --config-file src/fusionlynx/state_fusion_backend/config/state_fusion_backend.yaml \
  --launch-command "ros2 launch fusionlynx_bringup pc.launch.py fusion_profile:=E" \
  --time-sync-method host_receive_time
```

`A` 选择 wheel-only，`B` 选择 LIO-only，`C-G` 选择 wheel + FAST-LIO + 融合输出。可用 `--chain raw|wheel|lio|full|compare` 覆盖录制集合。`--dry-run` 只打印 run ID、bag 路径、topic 集合、命令和表路径，不访问 ROS 图也不创建文件；`--strict-topic-check` 在缺少必需话题时中止录制。

输出结构：

```text
<output-root>/
├── bags/
│   └── <chain>-<scene>-<parameter-version>-<YYYYMMDD>-<seq>.bag/
│       ├── collection_manifest.json
│       ├── bag_info.txt
│       └── topic_stats.json
├── manifests/
│   └── <run-id>.json
└── tables/
    ├── experiment_runs.csv
    ├── bag_topic_stats.csv
    └── bag_quality.csv
```

| 表 | 粒度 | 用途 |
| --- | --- | --- |
| `experiment_runs.csv` | 每次采集一行 | 实验条件、版本、时间同步和 bag 路径 |
| `bag_topic_stats.csv` | 每个 bag 的每个 topic 一行 | 消息数、频率、间隔、frame 语义和 bag/Header 时间偏移 |
| `bag_quality.csv` | 每次采集一行 | 必需 topic、时间戳、时长、回放和硬件验收 |

### 2. 自动运行 profile 实验

启动 `fusionlynx_bringup pc.launch.py`、等待话题就绪、录包并在停止后导出 RTAB-Map 轨迹（不启动硬件驱动）：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# 单 profile 运行
python3 scripts/run_fusion_profile_experiment.py \
  --profile E --duration 60 --use-rviz --run-mapping

# 批量运行 A 到 G
python3 scripts/run_fusion_profile_experiment.py \
  --all-profiles --duration 60 --no-use-rviz --run-mapping --stop-on-error

# 演练检查命令（不启动 ROS）
python3 scripts/run_fusion_profile_experiment.py \
  --profile E --duration 60 --dry-run
```

### 3. 离线分析 rosbag2

```bash
python3 scripts/motioncore_analyze_bag.py <bag-directory> \
  --json-out <bag-directory>/topic_stats.json
```

### 4. 从 RTAB-Map 数据库导出轨迹与 PCD

```bash
# 导出 TUM / CSV / 报告（默认输出到 data/path/）
python3 scripts/export_rtabmap_trajectory.py \
  /tmp/fusionlynx_20260826_1020.db \
  --output-dir data/path \
  --force

# 导出全局与传感器局部 PCD（默认输出到 data/PointClouds/）
python3 scripts/export_rtabmap_db_to_pcd.py \
  ~/.ros/fusionlynx_fast_lio_base_test.db
```

### 5. 多轨迹 evo 可视化

```bash
# 桌面交互模式（通过 --evo-bin 指向本机 evo_traj）
python3 scripts/compare_trajectories_evo.py \
  --evo-bin ~/.venvs/evo/bin/evo_traj \
  "profile-E=data/path/fusionlynx_20260826_1020_estimate.tum" \
  "fast-lio=/tmp/fusionlynx_20260826_1020_estimate.tum" \
  --output-dir data/path/plots \
  --prefix fusionlynx_20260826_compare \
  --plot-mode xy

# 无桌面 / SSH 模式
python3 scripts/compare_trajectories_evo.py \
  --evo-bin ~/.venvs/evo/bin/evo_traj \
  "profile-E=data/path/fusionlynx_20260826_1020_estimate.tum" \
  "fast-lio=/tmp/fusionlynx_20260826_1020_estimate.tum" \
  --no-show --backend Agg
```

## Interface

- `[collect_fusion_test_bag.py:RAW_TOPICS, WHEEL_TOPICS, LIO_TOPICS, FULL_TOPICS, PROFILE_CHAINS]`：录包链路定义与 CLI 入口。
- `[run_fusion_profile_experiment.py:_launch_command, _collector_command, _wait_for_topic]`：自动实验编排与超时门控。
- `[motioncore_analyze_bag.py:TopicStats, analyze_topic]`：rosbag2 统计数据结构与分析函数。
- `[export_rtabmap_trajectory.py:_read_records, _quaternion_from_rotation, main]` & `[export_rtabmap_db_to_pcd.py:_decode_scan, export_database]`：RTAB-Map SQLite 只读导出入口。
- `[compare_trajectories_evo.py:_parse_trajectory, _build_parser, main]`：多轨迹 `evo_traj` 包装入口（支持 `--evo-bin`、`--no-show`、`--backend`）。

## Invariants

- 所有采集与分析脚本绝不改写原始 ROS `header.stamp`；`bag_minus_header_*` 仅作传输与排队诊断，不可在后处理中置零。
- `hardware_runtime_verified` 与 `replay_verified` 默认必须为 `false`，仅在实际完成对应验收并显式传入 `--hardware-runtime-verified` / `--replay-verified` 时置真。
- `[run_fusion_profile_experiment.py]` 对 Profile C–G 必须等到 `/odom` 与两个观测话题就绪才录包，超时即判 `start_failed` 不录空 bag。
- `[export_rtabmap_trajectory.py]` 与 `[export_rtabmap_db_to_pcd.py]` 严格以 SQLite 只读模式打开数据库；导出轨迹/PCD 仅用于离线分析，绝不能替代 RTAB-Map 定位数据库。
- 仅当 `Node.ground_truth_pose` 非全零时才写出 `*_ground_truth.tum`。
- `[compare_trajectories_evo.py:DEFAULT_EVO_BIN]` 在源码中默认指向原开发机 venv 路径；跨机复现时必须显式传入 `--evo-bin <path/to/evo_traj>`，否则将因可执行文件不存在失败。

## Side Effects

- 采集与自动实验脚本在 `/tmp/fusionlynx_experiments/`、`~/rosbags/fusionlynx/`、`data/path/`、`data/PointClouds/` 下写入 bag、数据库、日志、CSV 和图表（均受 `.gitignore` 隔离，不得提交 Git）。
- `compare_trajectories_evo.py` 将 `evo` 配置与 Matplotlib 缓存写入 `/tmp/fusionlynx_evo_*`，不污染系统 Python 环境。
- `collect_fusion_test_bag.py` 到时先向录包进程组发送 `SIGINT`，等待 10 s 仍未退出才发送 `SIGKILL` 以保留 rosbag 元数据。

## Verification

```bash
# 校验全部脚本 Python 语法与 CLI --help / --dry-run
python3 -m py_compile \
  scripts/collect_fusion_test_bag.py \
  scripts/compare_trajectories_evo.py \
  scripts/export_rtabmap_db_to_pcd.py \
  scripts/export_rtabmap_trajectory.py \
  scripts/motioncore_analyze_bag.py \
  scripts/run_fusion_profile_experiment.py

python3 scripts/run_fusion_profile_experiment.py --profile E --duration 60 --dry-run
```
