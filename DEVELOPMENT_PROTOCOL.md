# 项目开发协议

> 适用范围：`gcs/code` 下全部代码与文档
> 版本：v1.0（2026-12-11）

## 0. 仓库现状

当前目录**尚未初始化 git**。首次落地按第 11 节执行；在此之前，本文档的分支与推送
规则作为团队约定生效。

## 1. 分支策略

| 分支 | 用途 | 规则 |
| --- | --- | --- |
| `main` | 可运行版本 | **受保护，禁止直接推送**，只接受合并请求 |
| `feature/<模块>-<简述>` | 新功能 | 从 `main` 切出，例：`feature/chassis-mecanum` |
| `fix/<问题>-<简述>` | 缺陷修复 | 例：`fix/bridge-timeout` |
| `docs/<主题>` | 文档 | 例：`docs/can-protocol` |
| `chore/<事项>` | 工程配置 | 例：`chore/git-hooks` |

规则：

1. 任何改动都从最新 `main` 切出功能分支
2. 分支生命周期尽量短，合并后立即删除
3. 禁止 `git push --force` 到共享分支
4. `main` 上的每个提交都必须可运行

本仓库内置 `.githooks/pre-push` 拦截对 `main`/`master`/`develop` 的直接推送
（远端分支首次创建时放行）。启用：

```bash
git config core.hooksPath .githooks
```

远端平台仍需配置分支保护：要求 PR、至少 1 人审核、禁止直推、禁止强推。

## 2. 提交规范

采用 Conventional Commits，描述用中文：

```
<type>(<scope>): <一句话说明>
```

| type | 含义 |
| --- | --- |
| `feat` | 新功能 |
| `fix` | 修复 |
| `docs` | 文档 |
| `refactor` | 重构（不改变行为） |
| `test` | 测试相关 |
| `chore` | 构建、依赖、脚本 |
| `perf` | 性能优化 |

示例：

```
feat(motor): 增加位置模式分包发送
fix(bridge): 修正回写帧长度导致的 EINVAL
docs(protocol): 补充 0xFD 分包说明
```

要求：

- 一次提交只做一件事，不混入无关格式化
- 不提交调试残留、`__pycache__`、日志、临时脚本
- 提交信息说明“为什么”，细节交给代码注释

## 3. 合并流程

1. `git switch main && git pull` 同步最新代码
2. 切功能分支开发，本地完成第 8 节检查
3. 推送功能分支并发起合并请求
4. 合并请求描述必须包含：**改动内容 / 验证方式 / 风险点**
5. 至少 1 人 Review 通过后合并（建议 squash merge）
6. 删除源分支

硬件相关改动必须写清“是否实机验证、用什么条件验证”。

## 4. 统一参数入口

**`config.py` 是唯一的参数来源。**

- 端口、CAN 速率、电机地址与轮位映射、底盘几何、协议常量、安全限幅、日志路径，
  全部在 `config.py` 定义
- 业务代码禁止硬编码上述数值，必须 `import config` 引用
- 未标定的参数保持 `None`，由 `config.require_chassis()` 等在运行前报错，
  **不允许用猜测值跑运动控制**
- 部署差异（如串口名）允许用环境变量覆盖，当前仅 `DM_CAN_PORT`
- 密钥、账号、个人路径不得写入 `config.py` 或仓库

新增参数流程：

1. 在 `config.py` 增加字段并注释单位与含义
2. 代码中引用，删除原硬编码
3. 同步更新本文档与相关说明

## 5. 代码规范

- Python 3.10+，遵循 PEP 8，4 空格缩进
- 公共函数写类型标注，内部小函数可省略
- 注释与文档字符串用中文，解释“为什么”，不复述代码
- 单个函数只做一件事；超过约 80 行考虑拆分
- 只在系统边界（用户输入、外部设备）做校验，内部信任调用方
- 库代码不直接 `print` 调试，调试信息走日志或临时脚本（临时脚本不入库）
- 固件（单片机 C）约定：C11、禁止动态内存、协议层与 HAL 分离、参数集中在
  `motor_can_config.h`，详见 `README.md` 第 11.3 节

## 6. 硬件安全规范

1. **首次动作测试必须架空**，轮子离地
2. 首次转速 ≤ 30 RPM，线速度 ≤ 0.2 m/s，逐级提升
3. 运动脚本必须有限幅与看门狗（指令中断 0.5 s 内自动停止）
4. 未经实测验证的功能码不得发送到电机
5. 上电顺序：电机电源 → USB2CAN 插入 → 设置 CAN 速率
6. `tools/dm_can_bridge.py` 与 `tools/motor_test.py` **不能同时运行**，串口互斥
7. 测试现场保持可随时断电

## 7. 目录与文件职责

| 文件 | 职责 |
| --- | --- |
| `config.py` | 统一参数入口 |
| `tools/dm_can_bridge.py` | USB2CAN ↔ SocketCAN 桥接 |
| `tools/motor_test.py` | 单电机/多电机测试工具 |
| `tools/setup_can.sh` / `start_can.sh` / `stop_can.sh` | 接口与桥接启停 |
| `tools/test_can.py` | vcan 回环与设备自检 |
| `EMM42_CAN_protocol.md` | 电机 CAN 协议（权威文档） |
| `README.md` | 使用入口 |
| `DEVELOPMENT_PROTOCOL.md` | 本文档 |

新增文件前先确认职责不与现有文件重叠；能改现有文件就不新建。

## 8. 测试与提交前检查

提交前必须完成：

```bash
python3 -m py_compile config.py tools/dm_can_bridge.py tools/motor_test.py tools/test_can.py
```

- [ ] 语法检查通过
- [ ] 未提交 `__pycache__`、`*.log`、临时脚本
- [ ] 所有参数来自 `config.py`，无新增魔法数字
- [ ] 硬件改动已实机验证并记录条件
- [ ] 相关文档已同步
- [ ] 当前分支不是 `main`
- [ ] 无密钥、账号、个人绝对路径

分层测试建议：vcan 回环 → 单电机架空 → 四轮架空 → 落地低速。

## 9. 文档规范

- `EMM42_CAN_protocol.md` 是协议唯一权威来源：修改必须附实测依据，
  **不得根据猜测补充功能码或字段含义**；未验证内容保留“未验证”标注
- 新的实测结论、踩坑记录直接补充到 `README.md` 对应章节，不再单独维护进度文档
- 功能变更同步更新 `README.md` 的用法部分
- 不提交与项目无关的截图、聊天记录、第三方资料

## 10. 版本与发布

- 可运行节点打标签：`v0.1.0`（功能） / `v0.1.1`（修复）
- 标签只打在 `main` 上
- 发布说明写清：新增功能、参数变更、已知限制

## 11. 首次初始化步骤

```bash
cd /home/z/Documents/Competitions/gcs/code
git init -b main
git config core.hooksPath .githooks
git add .
git commit -m "chore: 初始化电机 CAN 通信项目"
git remote add origin <仓库地址>
git push -u origin main        # 首次创建远端分支，钩子放行
```

之后所有开发走功能分支：

```bash
git switch -c feature/chassis-mecanum
# 开发、提交
git push origin HEAD:refs/heads/feature/chassis-mecanum
# 在平台上发起合并请求
```

## 12. 当前待办

详细任务、优先级与里程碑见 [TODO.md](TODO.md)。
