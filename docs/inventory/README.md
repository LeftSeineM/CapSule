# 本机脚本与能力盘点 / Local capability inventory

本页是候选盘点，不是 Skill 数量。机器可读明细见 [local-script-inventory.json](local-script-inventory.json)。

The counts below describe raw Python files in eight canonical local roots. They are not Skill counts. See the JSON for file-level hashes, sensitivity flags and exact registration matches.

| 原始范围 / Root | Python 文件 | 按内容去重 | 命中敏感模式 | 与已迁入源码相等的文件 |
| --- | ---: | ---: | ---: | ---: |
| 65 号真机与仿真资料 | 212 | 190 | 27 | 14 |
| 85 号真机桌面扫描 | 90 | 90 | 13 | 76 |
| 85 号真机笔入笔筒 | 1 | 1 | 0 | 1 |
| 85 号真机颗粒倾倒 | 66 | 66 | 64 | 2 |
| 85 号仿真颗粒倾倒 | 20 | 18 | 0 | 9 |
| 独立标定资料 | 68 | 68 | 2 | 0 |
| Table-1000 主代码树 | 215 | 211 | 2 | 59 |
| 旧 tower 真机与控制源码 | 56 | 56 | 11 | 3 |
| **合计** | **728** | **684** | **119** | **164** |

`728` 个 Python 文件中，按 SHA-256 去重得到 `684` 个不同实现，其余 `44` 个是重复副本。当前已迁入源码中按字节摘要匹配到 `148` 个不同实现，另有 `536` 个尚未纳入。

文件名统计不能当作能力数。一个任务通常包含客户端、几何、校验、实验快照和测试；例如 85 号颗粒倾倒的 66 个 Python 文件中多数是带时间戳的运行快照，并非 66 个独立技能。敏感模式检测包括内网地址、登录加载、密码或凭据相关模式，仅用于筛选，不能代替人工安全审核。

当前 `library/catalog.json` 登记了实际版本和迁移目标；只有 `pixel-error@1.0.0` 完成声明的离线验证，`ex001-tower-real2sim-replay@0.1.0` 完成归档端点验证。其他版本均保留实验性边界。

达到“其他人拿到仓库后具备与本机相同的可执行能力”需要补齐运行环境、依赖版本、私有/厂商 SDK 的合法安装来源和真机配置。仅有源码快照不等于具备相同运行能力。
