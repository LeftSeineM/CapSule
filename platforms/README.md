# 平台与运行边界

中文版本。English: [README.en.md](README.en.md)。

Skill 的执行依赖平台。仓库把调用层实现、平台依赖和对真机现场的假设分开记录，避免把一份源码快照误读为任何机器都能直接执行。

## 平台适配对象

| 平台 | 当前内容 | 状态 |
| --- | --- | --- |
| `x2robot-ex001` | EX001 + G 型夹爪；65 号 SDK 会话、回读、动作保护及 85 号真机脚本来源 | 实验性；SDK 安装包不随仓库分发，未在本次连接真机 |
| `isaac-sim-lab` | EX001 模型、场景、轨迹、Isaac Sim 重放来源 | 外部宿主；当前审计环境未安装，未重跑 |
| `robodojo-worker` | 叠衣、倒液体、搭塔、麻将、叠碗、瓶子、鸡蛋、吐司来源 | 外部宿主；需要原 Runtime 与数据 |
| 离线 CPU | MuJoCo 归档回放、纯几何/状态计算 | `offline-replay` 已验证；其他计算按各 Skill 记录 |

完整矩阵见 [runtime-matrix.yaml](runtime-matrix.yaml)。依赖安装与版本信息在 [environments](../environments/README.md)。

## 安全边界

厂商 SDK 的原始保护、急停和会话限制不因迁移而放宽。代码存在、导入成功、离线计算通过、硬件只读检查通过和实际运动验收是不同状态。本仓库的真机相关实验性版本不代表可以直接下发运动命令。
