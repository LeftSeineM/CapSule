# CapSule 公开资产与底层脚本审查 · Asset and Code Audit

审查对象是 CapSule 独立仓库及其已定位的内部材料。本记录只包含公开可描述的类别、数量和状态，不包含个人姓名、凭据、内网地址、设备序列号或内部作业标识。

This is an audit of the independent CapSule repository and located internal material. It records public categories, counts and release status without personal details, credentials, private addresses, device serials or internal job identifiers.

## 已进入公开仓库 · Published in CapSule

| 类别 / Type | 内容 / Contents | 状态 / Status |
| --- | --- | --- |
| 文档 / Documentation | 中英文入口、架构、SOP、Library、开发规范、模板 | 已校对并推送标记 / reviewed for publication |
| SOP 图稿 / SOP artwork | 中英文 PNG 与 SVG | 已进入 `/docs/figures` 和 `/docs/site/assets` |
| 官网 / Static site | 单文件 HTML、内容数据、风格与交互 | 位于 `docs/site/` |
| 演示录像 / Showcase videos | 5 段仿真展示、4 段笔入笔筒、3 段搭塔展示与过程、仿真及真机颗粒倾倒 | 13 个文件，Git LFS；演示与逐例评测分开 |
| 已验证范围 / Verified scopes | `pixel-error@1.0.0` 离线计算；`ex001-tower-real2sim-replay@0.1.0` 归档端点验证 | 已运行验证 |
| 实验性 Skills / Experimental Skills | 65/85 的真机、仿真与跨环境计算源码；当前共 92 个 Skill | 入口和来源已登记；实验性版本只完成语法、导入或最小试算，不能视为完整运行验收 |
| 厂商 SDK 源码 / Vendor SDK source | 65 号单连接会话、取图、状态、轨迹反馈与录制；控制、运动、保护条件与执行后检查 | 已按两个实验性真机 Skill 保存；未连接设备，不包含厂商 SDK 二进制 |
| 目录接口 / Catalog | 机器可读 Skill、Scene、Experience 状态 | 待迁移条目与已迁入条目分开 |
| EX001 65 号仿真 Scene | 分拆后的 USD/URDF 模型配置、场景 XML、轨迹、标定、重放数据与证据；不包含可执行脚本 | 1.0.0 技术快照已公开，独立运行复验待完成 |

## 已定位但未直接公开的内部材料 · Located, withheld from raw publication

| 材料 / Material | 已核验范围 / Audited scope | 决策 / Decision |
| --- | --- | --- |
| EX001 65 号控制与算法源码 | 机器人运动学、局部对齐、视觉定位、场景构建、回放、轨迹与实验记录 | 运行相关算法经筛选后封装为实验性 Skill；含内部地址或登录流程的文件不作为公开 Skill |
| EX001 早期 MuJoCo 与 Real2Sim 回放 | 数据部分已归入 Scene；执行分析脚本根据职责保留在来源或相应 Skill | 运动学回放不能标成完整物理验证或通用 Runtime |
| Table-1000 资产源码 | 内部树中定位到 90 个 object 资产目录、2 个机器人配置、7 个编号场景及一个桌面颗粒场景 | 属上游来源，按原许可与来源引用；不整体复制到 CapSule 核心 |
| 动作与恢复库 | 82 个符号、24 个源码文件、23 项校验 | 上游总库保持参考；其中搭塔、麻将、叠衣、倒液、叠碗、瓶子、鸡蛋、吐司源码已按独立路线保存为实验性 Skill |
| 多版历史底层脚本 | 历史变体索引覆盖 1,003 个不同文件摘要，本地对照只找到少量原件 | 不从索引反推或伪造源码；找到原件、清理依赖并验证后再迁入 |
| 真机搭塔与标定 | 大量事件、图像、轨迹、标定、设备接入、规划与控制脚本 | 仅公开脱敏展示和摘要；设备接口、现场参数及特权控制不直接公开 |
| 真实实验原始录像与轨迹 | 笔入笔筒、颗粒倾倒、搭塔、扫描和标定等 | 只发布已审核片段与 LFS 资源；大型原始证据保留在受控归档 |

## 当前迁移统计

目录现有 92 个 Skill，sim 54、real 22、shared 16。L4 为空，两个编排候选尚未注册。源码归档含 724 份 Python 文件和 4 份说明页。684 个原始摘要中有 149 项映射到 89 个 Skill ID。4 个含现场登录逻辑的原件改为可检索的说明占位页。

## 底层脚本检查结论 · Code findings

1. 当前公开仓库中已完成离线验收示例的是 `pixel-error@1.0.0`。第一批实验性 Skill 已保存真实代码和接口，但 `runtime_verified: false`，须按各自完成范围解读。
2. 内部仿真和真机脚本种类完整，但很多依赖特定运行时、配置文件、标定、设备控制会话或现场历史数据，不能原样复制成独立包。
3. 原始 65 号资产包中的文档和部分资源包含内部计算信息、历史路径或作者元数据；需要生成公开版而非直接发布原件。
4. 第三方机器人 USD、URDF、网格、上游 Table-1000 场景与目录继续保留各自许可。公开站点和仓库的许可声明不改变这些条款。
5. 对尚未验证的控制器、真机命令和接触操作，不发布为默认可执行 Skill；可以先保存说明、来源和受限版本标识。

## 后续准入条件 · Admission rules

一个底层脚本进入公开可调用 Skill 之前，应核对依赖、接口、输入输出、状态与错误处理，删除内部路径和设备私有信息，记录来源与许可，提供最小离线示例或明确的运行前置条件，并完成相应验证。脱离原运行时后未验证的实现可以保留为来源说明，但不标成已验证。

一个 Scene 发布之前，应分别记录机器人模型、夹爪、物体、材质、物理、相机、标定、初态、入口和许可以及对应验证。模型能打开与 Task 能完成是不同结论。
