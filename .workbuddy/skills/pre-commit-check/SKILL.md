---
name: pre-commit-check
description: flylab 项目的 git 提交流程：先审查工作区改动（重点查死代码与啰嗦注释并清理），colcon 编译验证，再按项目约定写中文提交描述并提交。用户说"检查并写 git 描述"、"写一下这次 git 的描述"、"继续检查并写 git 描述"等时使用。
---

# Pre Commit Check

## Overview

对 flylab 项目（~/flylab，WSL2 + ROS2 Humble）的待提交改动执行固定三步流程：检查（查死代码、删啰嗦注释、补必要注释）→ 写描述 → 提交。发现的问题直接修复后再提交；描述风格必须符合项目约定。

## Workflow

### 1. 查看改动

用 `git status --short && git diff` 获取全部改动。diff 较大时逐文件完整读完，不要只看 stat。

### 2. 检查并清理

对每一处改动做两类检查，发现问题直接用编辑工具修复（修复随本次提交一起进）：

- **死代码**：
  - 新增的成员变量/函数/参数是否有读写闭环（只写不读的状态、无调用点的函数、无订阅者的发布话题/无发布者的订阅回调都算）。删成员时同步删所有赋值点。
  - 被替换的旧实现是否残留（如节点改名、话题改名后，旧函数、旧 launch/config 引用、旧注释是否清干净；用 Grep 在 `ros2_ws/src` 全局搜旧名确认）。
  - 验证声明侧引用是否有效（调用的方法/服务/话题名是否真实存在于对应头文件或 launch/config，用 Grep 确认，不要臆断）。
  - 界定为"有意保留的接口"（注释明确标注接口阶段/预留）的不删，但在汇报中说明。
- **啰嗦注释**：
  - 复述代码字面行为的注释（"设置 x 为 3"这类）删除；承载决策理由的（为什么这么做、坐标系约定、优先级、失效条件）保留。
  - 与实现已脱节的过时注释同步改写。
  - 临时诊断日志/打印（RCLCPP_DEBUG 调试遗留、std::cout）若仍在排障期则保留并在汇报中提示，标注"功能稳定后建议清理"。
- **必要注释补写**（与删啰嗦注释互补，中文）：
  - 审查时发现新逻辑缺乏解释会难读的（运动/状态机机制、阈值或权重的取舍依据、坐标系/单位约定、失效条件），直接就地补一条简短中文注释，随本次提交进。
  - 注释写"为什么"而非"是什么"，一两行说清决策理由即可，不逐行复述代码。
- **配置一致性**：改动若涉及 `configs/` 下的 yaml 或 launch.py，检查参数名与代码读取侧是否一致；涉及 scene/settings.json 的改动确认与 README 中的说明未脱节。
- **格式**：检查是否有 `) const{`、`}else` 之类大括号粘行的笔误。

### 3. 编译验证

- 编译命令（必须真实执行并报告结果；WSL 需限并行度）：

```bash
source /opt/ros/humble/setup.bash && export MAKEFLAGS=-j2 && cd ~/flylab/ros2_ws && colcon build --parallel-workers 2
```

- 改动只涉及单个包时，可用 `colcon build --packages-select <包名>` 缩小范围加速；涉及 flylab_flight 传感器/桥接层（src/sensors、src/bridges）时必须完整编 flylab_flight。
- 编译必须看到相关包 "Finished" 且无 error/warning 新增才算通过；秒级完成（"X packages skipped"或无重新编译输出）时，须核对 `ros2_ws/build/<包名>` 与 `install/` 产物时间戳晚于全部源文件改动，才能判定"编译已覆盖本次改动"；否则视为未验证。
- 编译通过后建议运行该包自带测试（如有）：`colcon test --packages-select <包名>`（视耗时取舍，不做强制）。
- 若改动了 Cosys-AirSim/、ORB_SLAM3_FIXED/、px4.1.15.2/ 内的第三方源码：这些是独立构建体系（ Unreal/ cmake/ make），colcon 不会覆盖，须用各自构建方式验证，否则是假成功。
- 改动了 `scripts/env.sh` 或环境变量相关内容：仅编译无法验证，须标注"未运行时验证"。

### 4. 写提交描述并提交

格式约定（务必遵守，与现有 git log 风格一致）：

- 中文，conventional commits 前缀 + 冒号 + 一句话标题：`feat(scope): ...` / `fix(...)` / `refactor(...)` / `chore(...)`。
- 正文空一行后用 `- ` 列要点；**每个要点独立一行，行内不得用回车折行**（即使很长）。
- **精简优先**：通常 4~6 条要点，每条一句话 = 关键机制 + 效果/根因；写完自读一遍，删掉不影响理解的细节（实现细枝末节、防御性解释、参数枚举）。描述是给人扫一眼的，不是设计文档。
- 要点按重要性排序：新功能/行为变化在前，修复与杂项在后；末条可注明遗留事项或警告。
- scope 常用值：`flylab_flight`（飞行链路）、`flylab_gcs`（地面站）、`flylab_vision`（视觉算法）、`sensors`（传感器层）、`airsim`（Cosys-AirSim/仿真侧）、`px4`、`configs`、`scripts`、`skills`、`README`；跨包改动用 `&` 连接（如 `feat(flylab_gcs & flylab_flight): ...`）。

提交：

```bash
git add -A <相关路径> && git commit -m "<标题>\n\n- 要点1\n- 要点2"
```

提交后汇报：提交哈希、完整描述、检查结论（发现/修复/保留了什么及理由）、编译验证结果、分支领先 origin/master 的提交数。

## Special Cases

- 用户要求"并到上次的提交"：用 `git commit --amend --no-edit`（或 amend 改描述）。仅当目标提交未推送到远程时安全；若目标不是 HEAD（HEAD~1 及更早），需 `git rebase -i` 并如实告知用户。
- 用户对描述措辞提出修改（如删掉某几个字）：直接 `git commit --amend -m "<新描述>"`。
- 工作区无改动时：告知没有待提交内容，不执行流程。
- `ros2_ws/build|install|log`、Docker/镜像产物等编译与运行产物：确认 .gitignore 覆盖，不纳入提交。
