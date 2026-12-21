# Skill 目录

中文版本。English version: [skills.en.md](skills.en.md)。

| Skill ID | 环境 | 层级 | 版本 | 状态 | 简要说明 | 入口 |
| --- | --- | --- | --- | --- | --- | --- |
| `ex00165-align-worker` | real | L1 | 0.1.0 | experimental | 在给定目标与观测上运行残差计算和局部对齐工作单元。 | [清单](../skills/real/ex00165-align-worker/0.1.0/SKILL.md) |
| `ex00185-desktop-scan-toolkit` | real | L2 | 0.1.0 | experimental | 85 号真机桌面扫描与操作来源，覆盖几何、腕部拟合、接近、净空、夹爪循环与观测；已过滤网络和凭据辅助脚本。 | [清单](../skills/real/ex00185-desktop-scan-toolkit/0.1.0/SKILL.md) |
| `ex00185-offline-visual-servo-assessment` | real | L1 | 0.1.0 | experimental | 读取已保存的标签、事件与标定，计算腕部图像误差和动作能力边界。 | [清单](../skills/real/ex00185-offline-visual-servo-assessment/0.1.0/SKILL.md) |
| `ex00185-particle-pour-baseline` | real | L3 | 0.1.0 | experimental | 85 号颗粒倾倒真机来源，保留倾斜与逆解检查、下降规划及时间线渲染；已过滤网络和凭据辅助脚本。 | [清单](../skills/real/ex00185-particle-pour-baseline/0.1.0/SKILL.md) |
| `liquid-state-audit` | shared | L1 | 0.1.0 | experimental | 核查记录与回读的刚体、关节和液体粒子字段并返回最大绝对偏差。 | [清单](../skills/shared/liquid-state-audit/0.1.0/SKILL.md) |
| `pixel-error` | shared | L0 | 1.0.0 | verified | Compute image-space error between a target and gripper center. | [清单](../skills/shared/pixel-error/1.0.0/SKILL.md) |
| `pour-target-geometry` | shared | L1 | 0.1.0 | experimental | 在调用者坐标系中根据观测瓶姿、腕部估计和目标碗位姿计算倾倒瓶身与 TCP 目标。 | [清单](../skills/shared/pour-target-geometry/0.1.0/SKILL.md) |
| `ray-pose-estimation` | shared | L0 | 0.1.0 | experimental | 从像素射线、三角化和平面拟合估计局部几何位姿。 | [清单](../skills/shared/ray-pose-estimation/0.1.0/SKILL.md) |
| `slow-pour-pacing` | shared | L0 | 0.1.0 | experimental | 把粗粒度倾倒目标关节序列细分为受控的小步命令并保留收尾段。 | [清单](../skills/shared/slow-pour-pacing/0.1.0/SKILL.md) |
| `ex001-tower-real2sim-replay` | sim | L2 | 0.1.0 | partial | Replay the archived EX001 65 MuJoCo trajectories from the separately versioned Scene. | [清单](../skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.md) |
| `ex00165-kinematics-planning` | sim | L1 | 0.1.0 | experimental | 基于标定提供正运动学、逆解、抓取坐标系和手臂路径规划。 | [清单](../skills/sim/ex00165-kinematics-planning/0.1.0/SKILL.md) |
| `ex00185-desktop-pour-round5` | sim | L3 | 0.5.0 | experimental | 第五轮颗粒倾倒的操作与控制脚本来源，包含侧抓、右臂让位、向右倾倒、回正和释放流程。 | [清单](../skills/sim/ex00185-desktop-pour-round5/0.5.0/SKILL.md) |
| `ex00185-particle-pour-audit` | sim | L1 | 0.1.0 | experimental | 对 PhysX 粒子样本分类瓶内、碗内与碗外颗粒，核对方向估计和入碗持续留存。 | [清单](../skills/sim/ex00185-particle-pour-audit/0.1.0/SKILL.md) |
| `robodojo-bottles` | sim | L2 | 0.1.0 | experimental | 旧仿真瓶子取瓶、交接、搬运与落位来源。 | [清单](../skills/sim/robodojo-bottles/0.1.0/SKILL.md) |
| `robodojo-bowls` | sim | L3 | 0.1.0 | experimental | 旧仿真叠碗路线，保留接近、碗沿框架、顺序选择、释放与原生适配来源。 | [清单](../skills/sim/robodojo-bowls/0.1.0/SKILL.md) |
| `robodojo-egg` | sim | L2 | 0.1.0 | experimental | 原鸡蛋场景的原生放置运动与规划来源。 | [清单](../skills/sim/robodojo-egg/0.1.0/SKILL.md) |
| `robodojo-fold` | sim | L3 | 0.1.0 | experimental | 旧仿真叠衣服策略的局部接触、折边与收尾来源。 | [清单](../skills/sim/robodojo-fold/0.1.0/SKILL.md) |
| `robodojo-liquid` | sim | L2 | 0.1.0 | experimental | 旧仿真倒液体技能的语义决策与分段倾倒来源。 | [清单](../skills/sim/robodojo-liquid/0.1.0/SKILL.md) |
| `robodojo-mahjong` | sim | L3 | 0.1.0 | experimental | 旧仿真麻将路线，保留推牌、抓取、交接、落位、连续性及冻结先验数据。 | [清单](../skills/sim/robodojo-mahjong/0.1.0/SKILL.md) |
| `robodojo-toast` | sim | L2 | 0.1.0 | experimental | 原烤吐司任务的筛选轨迹校验与执行来源。 | [清单](../skills/sim/robodojo-toast/0.1.0/SKILL.md) |
| `robodojo-tower` | sim | L3 | 0.1.0 | experimental | 旧仿真搭塔路线，保留抓取、搬运、支撑释放、撤离、双臂协同与规划模块。 | [清单](../skills/sim/robodojo-tower/0.1.0/SKILL.md) |
| `observe-wrist` | real | L0 | 待定 | migration-target | 待迁移 | 无 |
| `align-visual-servo` | real | L1 | 待定 | migration-target | 待迁移 | 无 |
| `test-lift` | real | L1 | 待定 | migration-target | 待迁移 | 无 |
| `grasp-geometric` | sim | L2 | 待定 | migration-target | 待迁移 | 无 |
| `grasp-visual-servo` | real | L2 | 待定 | migration-target | 待迁移 | 无 |
| `place-pen-in-holder` | real | L3 | 待定 | migration-target | 待迁移 | 无 |
| `pour-particles` | sim | L3 | 待定 | migration-target | 待迁移 | 无 |

当前完整离线验收通过的是 `pixel-error@1.0.0`；`ex001-tower-real2sim-replay@0.1.0` 已通过归档端点验证。其余为实验性版本，按各自证据和运行边界使用。
