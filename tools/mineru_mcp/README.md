# MinerU MCP

`tools/mineru_mcp` 是面向 FusionLynx 文献与 Research Vault 研究流程的轻量级 FastMCP stdio 服务，封装本地 `mineru` CLI 将 PDF 论文解析为 Markdown 产物。

## 总览

| 项目 | 说明 |
|---|---|
| 角色定位 | 本地 MinerU CLI 的 MCP stdio 包装服务（只解析，不改写 Vault） |
| 入口脚本 | `server.py` |
| 暴露工具 | `parse_pdf(input_path, output_path, backend="pipeline", start_page=None, end_page=None)` |
| 环境变量 | `MINERU_BIN`（指向本地 `mineru` 可执行文件） |

## 先决条件

### 目标环境与依赖

| 组件 | 版本 / 要求 | 说明 |
|---|---|---|
| Python | 3.10+ | 使用 `from __future__ import annotations` 与类型联合语法 |
| `mcp` (`FastMCP`) | Python 包 | 提供 `mcp.server.fastmcp.FastMCP` |
| MinerU CLI | 本地独立虚拟环境安装 | 通过 `MINERU_BIN` 环境变量指定可执行文件路径 |

安装步骤（无需 `colcon build`）：

```bash
# 1. 安装 FastMCP Python 依赖
python3 -m pip install --user mcp

# 2. 在独立虚拟环境中安装 MinerU（官方仓库：https://github.com/opendatalab/MinerU）
python3 -m venv ~/Applications/MinerU/.venv
~/Applications/MinerU/.venv/bin/pip install -U "mineru[core]"
```

## 运行与使用

```bash
# 指定本地 mineru 可执行文件路径启动 stdio MCP 服务
MINERU_BIN=~/Applications/MinerU/.venv/bin/mineru \
  python3 tools/mineru_mcp/server.py
```

在 MCP 宿主配置中注册为 stdio 服务时，传入 `command: "python3"`、`args: ["<workspace_root>/tools/mineru_mcp/server.py"]` 并设置 `env.MINERU_BIN`。

## Interface

- `[server.py:mcp]`：FastMCP 实例 `fusionlynx-mineru`，在 `__main__` 中调用 `mcp.run("stdio")`。
- `[server.py:parse_pdf]`：MCP 工具函数，参数：
  - `input_path`：本地 `.pdf` 文件路径；
  - `output_path`：Markdown 解析产物输出目录；
  - `backend`：解析后端，允许值为 `pipeline`（默认）、`hybrid-engine`、`vlm-engine`；
  - `start_page` / `end_page`：可选 0-based 页码范围。

## Invariants

- `[server.py:parse_pdf]` 严格校验输入文件存在且后缀为 `.pdf`、`MINERU_BIN` 可执行文件存在、`backend` 属于 `{pipeline, hybrid-engine, vlm-engine}`，否则抛出 `ValueError` / `RuntimeError` 立即失败。
- 子进程执行超时为 `1800 s`，`mineru` 非零退出时抛出包含最后 4000 字符日志的 `RuntimeError`。
- 本服务仅执行 PDF 解析并返回生成的 `.md` 路径列表，绝不自动修改 Research Vault 或仓库源码。
- `[server.py:DEFAULT_MINERU]` 在源码中默认指向原开发机路径；跨机运行时必须通过环境变量 `MINERU_BIN` 指定本机 `mineru` 可执行文件，否则直接抛出 `RuntimeError`。

## Side Effects

- 在 `output_path` 递归创建目录并由 `mineru` 写入解析产物（Markdown、图片及中间文件；请勿指向 Git 跟踪目录，项目根目录的 `.mineru_output/` 已由 `.gitignore` 忽略）。

## Verification

```bash
# 语法与模块导入检查
python3 -m py_compile tools/mineru_mcp/server.py
python3 -c "import importlib.util; spec = importlib.util.spec_from_file_location('mineru_mcp', 'tools/mineru_mcp/server.py'); assert spec is not None"
```
