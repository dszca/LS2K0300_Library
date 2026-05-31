# CLAUDE.md — LS2K0300 智能车竞赛开发策略

## 项目上下文

这是一个**龙芯 LS2K0300（LoongArch64）智能车竞赛开源库**，由成都逐飞科技开发。核心是一个完整的智能车方案：图像处理 → 串级 PID 控制 → NCNN 深度学习分类 → 电机输出。

**关键路径**：`LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/`

## 构建命令

```bash
# 在 project/out/ 目录下
cd LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/out/
cmake .. -DCMAKE_TOOLCHAIN_FILE=../user/cross.cmake
make -j$(nproc)

# 本地调试（不走交叉编译）
cmake .. -DCROSS_COMPILE=0
make -j$(nproc)
```

## AI 辅助开发策略

### 改动前必须做的事
1. **读** [[architecture-patterns]] 了解数据流和控制链
2. **读** [[common-pitfalls]] 避免踩坑
3. 确认改动影响的回调链路（图像→8ms→2ms 不能断）

### 改动后必须检查的事
1. PIT 回调里没有重操作（printf/文件IO/OpenCV）
2. 新增的全局变量遵循 `g_` 前缀 + `volatile` 修饰
3. 三个控制周期（图像帧/8ms/2ms）的变量读写不会竞争
4. 代码风格符合 [[coding-conventions]]

### 代码拆分策略
image.cpp（5550 行）是上帝文件，修改策略：
- **小改动**：直接在 image.cpp 中改，加好注释
- **新功能**：先写到独立的 `.cpp/.h` 文件，然后 `#include` 进 image.cpp
- **状态机重构**：每次只拆分一个状态机（如圆环/坡道/路障），拆一个测一个
- **禁止一次性大规模重写**——实车调参成本太高

### 调参策略
- PID 参数优先用上位机（逐飞助手）热更新，不要硬编码
- 修改阈值参数后一定要在终端加调试打印验证
- 模型相关参数（置信度阈值、ROI 尺寸）改动后先在单图模式测试（`./project --infer-image test.jpg`）

## AI 团队配置

本项目推荐以下 AI 团队角色：

### 角色定义

| 角色 | 触发条件 | 职责 |
|------|---------|------|
| **code-reviewer** | 每次改完代码后 | 检查 PIT 回调安全、命名规范、volatile 遗漏 |
| **pid-tuner** | 调 PID 参数时 | 分析控制链路、检查死区和限幅、建议参数方向 |
| **image-debugger** | 图像/状态机出问题时 | 分析边线提取/状态机转换/预瞄点逻辑 |
| **refactor-planner** | 要拆分大文件时 | 规划拆分方案，确保不破坏数据流 |

### 使用方式
- 单人任务：直接对话，不需要开团队
- 复杂审查/重构：开 Agent Teams，派 code-reviewer + refactor-planner 并行分析
- 疑难 Bug：开 Adversarial 模式，两个队友各走一条排查路径，对比结果

### Agent Teams 命令参考
```
/team create ls2k0300-dev
/team spawn code-reviewer "审查 image.cpp 的 PIT 回调安全性"
/team spawn refactor-planner "规划 pid.cpp 的拆分方案"
```

## 记忆索引

项目知识已写入长期记忆，详见 `memory/MEMORY.md`：
- [[project-overview]] — 项目总览
- [[coding-conventions]] — 代码规范
- [[architecture-patterns]] — 架构模式
- [[common-pitfalls]] — 常见陷阱
