# FusionLynx Git 管理规范

更新时间：2026-12-08

## 1. 根仓库职责

根仓库是 FusionLynx ROS 2 集成仓库，负责保存能够复现系统集成状态的
项目内容：

```text
src/fusionlynx/              项目自有 ROS 2 包
src/motioncore/              一方 MotionCore ROS 2 开发仓库
src/motioncore-sdk-v1.0.0/   当前使用的 SDK 快照及其许可证
src/unitree_lidar_ros2/      当前工作区使用的驱动快照
docs/                        设计、验证记录和论文源文件
scripts/                     可复用分析与实验脚本
AGENTS.md                    工作区稳定约束
```

构建输出、缓存、原始数据和工具运行目录不属于根仓库。

## 2. 外部仓库边界

以下目录是外部 Git 仓库，根仓库只记录子模块提交号：

```text
src/FAST_LIO
src/livox_ros_driver2
src/orbslam3_ros
src/ros2_astra_camera
```

其远程地址和路径记录在根目录 `.gitmodules`。更新外部仓库时必须固定到
经过验证的提交，而不是让根仓库依赖外部仓库的浮动分支。

`src/motioncore` 是一方开发仓库，不是可忽略的本地缓存。它包含
`imu_preprocess`、`motioncore_driver`、`motioncore_msgs`、
`wheel_kinematics` 和 `motioncore_bringup`，这些代码必须在 MotionCore
仓库中独立提交和维护，根仓库通过子模块指针记录集成版本。

MotionCore 的正式远程仓库为：

```text
https://github.com/X-IOT-study/motioncore-ros2.git
```

根仓库通过 `.gitmodules` 引用该地址，MotionCore 的源码提交、分支和版本
发布仍在 `motioncore-ros2` 内完成。

## 3. 数据和论文材料

原始 rosbag、点云、RTAB-Map 数据库和 MinerU 中间产物不进入根仓库：

```text
build/ install/ log/
.mineru_output/
data/*.bag data/*.mcap data/*.db*
data/*.pcd data/*.ply
```

实验必须把以下内容分开保存：

```text
代码和参数       → 根仓库
实验配置与结果   → Research Vault/03_Experiment
原始数据         → Research Vault/05_Data 或外部数据盘
论文阅读笔记     → Research Vault/07_Reference
```

根仓库中的 `data/README.md` 和 `data/manifests/` 只用于说明数据来源、
文件哈希、采集时间和复现实验命令。

## 4. 分支和提交

`main` 只接受已经通过目标包构建、测试和必要运行验证的集成状态。

分支命名：

```text
feature/<area>-<short-name>
fix/<area>-<short-name>
refactor/<area>-<short-name>
docs/<area>-<short-name>
chore/<area>-<short-name>
experiment/<yyyymmdd>-<short-name>
```

提交与 PR 标题均采用简短的 Conventional Commits 风格（确保 Squash Merge 后 `main` 历史可机读且语义清晰）：

```text
feat(state_fusion_backend): add factor provider
fix(state_fusion_backend): align recovered lio frame
refactor(state_fusion_backend): split factor construction
test(state_fusion_backend): cover recovery alignment
docs(vault): record fusion experiment decision
chore(repo): update submodule pin
```

一个提交只表达一个可审查的意图。算法、配置、实验结果和文档不要使用
一个无边界的“全部修改”提交混在一起。

## 5. 日常暂存规则

禁止在本工作区直接使用：

```bash
git add .
git add -A
```

推荐先查看变更，再按目录或文件白名单暂存：

```bash
git status --short --branch
git diff --stat
git diff --check
git add src/fusionlynx/state_fusion_backend
git add docs/development/git_workflow.md
git diff --cached --check
```

外部子模块和一方 MotionCore 子模块必须在子模块内提交后，根仓库只更新
其指针：

```bash
git -C src/motioncore status
git -C src/motioncore diff
git -C src/motioncore add imu_preprocess motioncore_driver motioncore_msgs \
  wheel_kinematics motioncore_bringup
git -C src/motioncore commit

git -C src/FAST_LIO status
git -C src/FAST_LIO log -1 --oneline
git add src/FAST_LIO
git add src/motioncore
```

不要把子模块内部未提交的修改误当成根仓库源码提交。根仓库只能记录
MotionCore 已提交的版本；当前工作副本中的未提交修改必须先在
`src/motioncore` 内审查和提交。

## 6. 研究实验提交

实验代码提交应至少包含：

```text
实验配置
运行命令
输入数据标识或哈希
软件提交号
结果文件位置
验收指标和解释
```

完整结果记录写入 Research Vault。根仓库只保存必要的配置模板、分析脚本、
小型示例和经过筛选的论文图表。

## 7. 历史大文件清理记录

总仓库初始提交曾误加入：

```text
src/unitree_lidar_ros2/.vscode/browse.vc.db
```

该 IDE 数据库约为 1.4 GB。仅修改 `.gitignore` 无法从 Git 历史中移除它，
因此在总仓库尚未成功推送到 GitHub 的前提下，已完成本地 `main` 历史清理。

清理后的约束如下：

1. `.vscode/`、`.marscode/`、构建目录和运行日志继续由 `.gitignore` 排除；
2. rosbag、数据库、点云和其他实验原始数据不提交到总仓库；
3. 清理后的 `main` 历史中不再包含 `browse.vc.db`；
4. 历史重写后产生的旧提交号不得继续用于总仓库协作。

推送清理后的 `main` 前，应先确认远程仓库没有已接受的旧历史。如果远程
已经存在旧的 `main`，必须先评估是否需要显式的强制更新，不能直接覆盖。

总项目根仓库的正式远程地址为：

```text
https://github.com/X-IOT-study/fusionlynx-ros2.git
```

仓库治理后的提交顺序为：

1. 在 `motioncore-ros2` 内提交 MotionCore 代码；
2. 在 `fusionlynx-ros2` 内提交项目代码、规则和子模块指针；
3. 在干净克隆中验证 `.gitmodules`、构建和测试；
4. 将两个本地提交分别推送到对应远程；
5. 通过受保护的 `main` 和审查分支继续开发。

当前四个外部子模块以及一方 `src/motioncore` 工作副本均有本地修改。
不得在未保存这些修改前执行 `git submodule update --init --recursive`
或切换其提交。

## 8. Agent 仓库提交与 PR 管理准则

为避免 AI 编码 Agent 在迭代过程中向仓库写入临时垃圾文件、无序试错提交或失控的超大 Diff，本仓库统一执行以下规范（结合社区 `AGENTS.md` 规范、Conventional Commits 与开源项目 Anti-Slop PR 实践）：

### 8.1 零垃圾入库原则（Repository Hygiene）

1. **禁止入库的内容**：
   - 构建产物与缓存：`build/`、`install/`、`log/`、`__pycache__/`、`*.o`、`*.so`、`*.pyc`。
   - 临时与调试文件：`tmp/`、`tmp_*`、`debug_*`、`*.log`、`*.swp`、`*.backup.*`、本地截图或录屏原始视频。
   - IDE 与 Agent 运行状态：`.vscode/`、`.idea/`、`.marscode/`、`.claude/`、`.codex/`、`.agents/`、`.deja/`、`.devflow/`、`.codebuddy/`、`review_out/`。
   - 原始实验与大体积数据：rosbag（`*.bag`/`*.mcap`）、数据库（`*.db`/`*.db3`/`*.sqlite*`）、点云（`*.pcd`/`*.ply`）、超过 `10 MB` 的二进制资产（应放外部存储或 Research Vault，仅在仓库保存清单或轻量配置）。
   - 隐私与安全边界：论文正文目录（`paper_rewriting*`，本仓库为 public，论文归属私有仓库 `X-IOT-study/fusionlynx-thesis`）、密钥/Token/本地凭据、硬编码本机绝对路径（如 `/home/<user>/...`）。
2. **工作区收尾清理**：Agent 在执行测试、仿真或脚本时若在仓库内生成了未跟踪临时文件，任务结束或提交前必须自行清理，确保 `git status --short` 仅包含预期变更。
3. **先查后写**：新增脚本、配置或工具前先检索现有实现，避免复制粘贴或引入重复脚手架。

### 8.2 分支隔离与强制 PR 流程

1. **禁止直推 `main`**：所有变更（含文档与规则更新）必须在独立分支开发，经 Pull Request 合入 `main`：
   ```bash
   git switch -c <type>/<area>-<short-name>
   # 审查、白名单暂存并提交
   git push -u origin <type>/<area>-<short-name>
   gh pr create --base main
   ```
2. **禁止绕过本地护栏**：仓库通过 `core.hooksPath=.githooks` 启用了 `pre-commit`、`commit-msg` 和 `pre-push` 钩子。除非用户明确指示，严禁使用 `--no-verify` 或 `ALLOW_MAIN_PUSH=1` 绕过检查。
3. **单一目标 PR（One PR = One Goal）**：每个 PR 只解决一个聚焦的功能、修复或整理任务；禁止在功能/修复 PR 中夹带无关重构、全局格式化或顺手修改的无关文件。
4. **PR 标题与描述标准**：
   - PR 标题必须符合 Conventional Commits（`<type>(<scope>): <summary>`），与 Squash Merge 后的主干提交标题保持一致。
   - PR 描述按 `.github/pull_request_template.md` 填写：**改动内容与动机**、**影响范围**、**本地验证命令与结果**；不粘贴中间报错、试错过程或 AI 腔套话，不附加 `Co-authored-by: Claude/Codex` 等 AI 署名尾注。
5. **人工确认门禁（Human-in-the-Loop）**：未经用户确认或明确要求，不得自动推送远程分支或合并 PR；如需提前展示可先创建 Draft PR（`gh pr create --draft`）。

### 8.3 原子化提交与安全操作边界

1. **原子提交**：一次提交只表达一个可独立审查的逻辑意图；提交正文解释“为什么改”而非复述 Diff。严禁将 `"wip"`、`"try again"`、`"fix typo"` 等试错链直接推入 PR，提交前应在本地分支整理或合入干净提交。
2. **显式白名单暂存**：严禁 `git add .` / `git add -A`，必须先执行 `git status --short --branch` 与 `git diff --stat`，再按文件或目录白名单 `git add`。
3. **禁止破坏性 Git 操作**：严禁未经用户明确授权执行 `git push --force`、`git reset --hard`、`git checkout -- .` 或清理用户未跟踪文件，防止丢失已有工作。

### 8.4 提交前自检清单（Pre-Commit Gate）

提交与开 PR 前，Agent 必须完成以下检查：

1. 目标受影响包完成最小范围构建与聚焦测试（如 `colcon build --packages-up-to <pkg>` / `colcon test --packages-select <pkg>`，文档改动检查链接与格式）。
2. 执行 `git diff --cached --stat` 与 `git diff --cached --check`，确认无尾随空白、冲突标记、残留调试输出、死代码注释或硬编码 `/home/...` 路径。
3. 核对暂存文件清单，确认全部在本次任务范围内且无垃圾文件或未提交子模块脏指针。
4. 本地 `.githooks` 全部通过后方可推送并创建 PR。
