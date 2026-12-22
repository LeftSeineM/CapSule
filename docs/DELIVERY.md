# CapSule 阶段交付汇报

Code-as-Policy Sim–Real Units with Loop-verified Evidence

[English report](DELIVERY.en.md)

[仓库](https://github.com/efc-robot/CapSule) · [网站](https://leftseinem.github.io/CapSule/) · [完整文件及版本清单](inventory/delivery-files.json)

## 交付总量

主交付提交为 6d6604b，基线为 ba91af7。涉及 1,255 个文件，新增 1,185 个、修改 70 个。新增 69 个 Skill ID 和 72 个版本包。当前累计 92 个 Skill ID、95 个版本包。此次汇报附带索引完整性修正。

| 环境 | L0 | L1 | L2 | L3 | L4 | 合计 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| sim | 4 | 22 | 20 | 8 | 0 | 54 |
| real | 10 | 7 | 4 | 1 | 0 | 22 |
| shared | 9 | 7 | 0 | 0 | 0 | 16 |
| 合计 | 23 | 36 | 24 | 9 | 0 | 92 |

以上按推荐版本对应的独立 Skill ID 统计。推荐版本状态为 verified 1 项、partial 1 项、experimental 90 项。

## 仓库内容

源码 Library 有 728 条来源记录、684 个不同原始摘要、44 个重复副本。公开归档实际包含 724 份 Python 源码和 4 份说明占位页。167 条来源记录经过现场配置脱敏。修正公开摘要后，149 个原始源码摘要可关联至 89 个 Skill ID。每份源码保留来源、原始和公开哈希、导入依赖、摘要、版本和关联技能。

Skill 分布包括 EX001 会话与观测、动作审核和结果读取、腕部感知、几何和运动规划、证据校验、仿真抓放与交接、搭塔、麻将、倾倒、叠碗、吐司、叠衣及鸡蛋任务来源。完整名称及版本见下表。

Scene 已有 EX001 搭塔仿真 1.0.0 技术快照，含机器人与 G 型夹爪、桌面与积木、相机、标定、XML、轨迹和 Isaac 对照数据。两个真机工作台目录记录搭塔和桌面任务的现场要求。结构化 Experience 正式收录一份双语归档回放说明，其他经验方向仍待整理。官网有 13 段通过 Git LFS 管理的展示视频。

## 别人怎么用

先读取 AGENTS.md、library/README.md 和 library/catalog.json。选定环境、Skill ID 与精确版本，读取对应 SKILL.md、skill.yaml 和 evidence/validation.json。核对输入、坐标系、现场条件和依赖后调用真实入口。

离线入门可以依次执行以下命令。

    git lfs install
    git clone https://github.com/efc-robot/CapSule.git
    cd CapSule
    git lfs pull
    python -m pip install -r requirements-replay.txt
    python skills/shared/pixel-error/1.0.0/example.py
    python scripts/verify.py --scope offline
    python -m pip install PyYAML==6.0.1
    python scripts/verify_capsule.py

capsule search、capsule inspect 和 library.load 仍属拟议接口。现有可用检索入口为 Markdown 和 JSON Library。

贡献采用 Fork 和 PR，由维护者审核。同一路线升级用新版本，不同技术路线用新 Skill ID。高层按任务需要复用低层并声明精确依赖。层级可混合组合。

## 已验证范围

pixel-error@1.0.0 通过数值示例。ex001-tower-real2sim-replay@0.1.0 的三条轨迹分别验证 31、8、11 个保存端点，共 50 个，保持 partial 状态。

四项补充合成样例已通过，分别为接触调整标记、证据包有效输入及旧帧拒绝、深度预览转换、笔任务标注像素误差。对应能力保持实验状态。详见 [补充验证记录](inventory/delivery-validation.json)。

完整性检查覆盖 728 个公开文件摘要和 95 个 Skill 版本入口、来源与证据文件。结构检查通过仅证明对应检查范围。

网站历史检查使用 1440、768、390 像素视口，覆盖中英文与亮暗主题，每张能力卡片有五个仓库入口。该记录来自浏览器视口模拟，尚无实体手机验收证据。截图脚本为 scripts/check_site.py。

## 尚待完成与复现边界

仓库尚未达到与本机全部能力等价。原 Isaac Sim/Lab、RoboDojo 宿主、厂商 SDK 二进制、现场标定与整任务尚未重建并运行验收。大量包处于源码适配阶段。SDK 服务与桌面扫描 0.2.0 的 call 入口需要本地平台适配器，部分会直接抛出 RuntimeError。部分 85 脚本依赖原模块上下文和研究目录相对路径。高层源码沿用原内部导入，统一的版本强制加载尚未完整落地。

双语入口文件已建立，部分中文清单和说明仍有英文内容，部分英文目录仍有中文来源描述。Scene 与 Experience 的 Markdown 目录保留早期待整理方向。逐页双语校对和更深的能力提炼尚未全部完成。

上次交付为了清理设备身份，直接修改了已发布 0.1.0 包的内容，构成对既定不可变规则的一次例外。历史 Git 提交仍可回查，当前目录脱敏没有清除历史提交中的旧标识。四个登录相关原件只保留公开说明页。Table-1000 上游许可仍待确认，CapSule 自有许可无法替代上游授权。

## 本轮复核修正

6d6604b 最后的空白规范化改变了 724 份 Python 归档文件，公开哈希未同步刷新。本次修正了这 724 条公开哈希和 69 个 Skill 来源引用，保留原始摘要和旧公开摘要，重新生成 Library 与网站索引并加强来源哈希核查。可关联 Skill 的原始源码摘要由 39 增至 149。校验脚本区分 92 个 ID 和 95 个版本包，按推荐版本输出层级统计。目录也承接 pixel-error 的既有 verified 状态，L4 候选清单不再依赖本机 .git 下的文件。

## 主交付新增版本包

| 环境 | Skill ID | 版本 | 层级 | 清单 |
| --- | --- | --- | --- | --- |
| real | ex001-post-home-controller-check | 0.1.0 | L1 | [manifest](../skills/real/ex001-post-home-controller-check/0.1.0/skill.yaml) |
| real | ex00165-gripper-feedback | 0.1.0 | L0 | [manifest](../skills/real/ex00165-gripper-feedback/0.1.0/skill.yaml) |
| real | ex00165-motion-guard | 0.1.0 | L0 | [manifest](../skills/real/ex00165-motion-guard/0.1.0/skill.yaml) |
| real | ex00165-observation-clock-check | 0.1.0 | L1 | [manifest](../skills/real/ex00165-observation-clock-check/0.1.0/skill.yaml) |
| real | ex00165-readback-observe | 0.1.0 | L0 | [manifest](../skills/real/ex00165-readback-observe/0.1.0/skill.yaml) |
| real | ex00165-sdk-read | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-read/0.1.0/skill.yaml) |
| real | ex00165-sdk-release | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-release/0.1.0/skill.yaml) |
| real | ex00165-sdk-result | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-result/0.1.0/skill.yaml) |
| real | ex00165-sdk-rgbd | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-rgbd/0.1.0/skill.yaml) |
| real | ex00165-sdk-run-reviewed | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-run-reviewed/0.1.0/skill.yaml) |
| real | ex00165-sdk-session | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-session/0.1.0/skill.yaml) |
| real | ex00165-sdk-status | 0.1.0 | L0 | [manifest](../skills/real/ex00165-sdk-status/0.1.0/skill.yaml) |
| real | ex00165-vendor-control-motion | 0.2.0 | L2 | [manifest](../skills/real/ex00165-vendor-control-motion/0.2.0/skill.yaml) |
| real | ex00165-vendor-sdk-service | 0.2.0 | L2 | [manifest](../skills/real/ex00165-vendor-sdk-service/0.2.0/skill.yaml) |
| real | ex00185-desktop-scan-toolkit | 0.2.0 | L2 | [manifest](../skills/real/ex00185-desktop-scan-toolkit/0.2.0/skill.yaml) |
| real | ex00185-home-check | 0.1.0 | L1 | [manifest](../skills/real/ex00185-home-check/0.1.0/skill.yaml) |
| real | ex00185-pen-label-error | 0.1.0 | L1 | [manifest](../skills/real/ex00185-pen-label-error/0.1.0/skill.yaml) |
| real | ex00185-reviewed-approach | 0.1.0 | L2 | [manifest](../skills/real/ex00185-reviewed-approach/0.1.0/skill.yaml) |
| real | ex00185-wrist-observation | 0.1.0 | L1 | [manifest](../skills/real/ex00185-wrist-observation/0.1.0/skill.yaml) |
| shared | ex001-board-relative-height | 0.1.0 | L1 | [manifest](../skills/shared/ex001-board-relative-height/0.1.0/skill.yaml) |
| shared | ex001-paired-feedback-phase | 0.1.0 | L0 | [manifest](../skills/shared/ex001-paired-feedback-phase/0.1.0/skill.yaml) |
| shared | joint-angle-legal-representative | 0.1.0 | L0 | [manifest](../skills/shared/joint-angle-legal-representative/0.1.0/skill.yaml) |
| shared | liquid-boundary-readback | 0.1.0 | L0 | [manifest](../skills/shared/liquid-boundary-readback/0.1.0/skill.yaml) |
| shared | parallel-grasp-edge-measure | 0.1.0 | L0 | [manifest](../skills/shared/parallel-grasp-edge-measure/0.1.0/skill.yaml) |
| shared | tower-contact-veto | 0.1.0 | L1 | [manifest](../skills/shared/tower-contact-veto/0.1.0/skill.yaml) |
| shared | tower-evidence-packet-check | 0.1.0 | L1 | [manifest](../skills/shared/tower-evidence-packet-check/0.1.0/skill.yaml) |
| shared | tower-grip-aperture-check | 0.1.0 | L1 | [manifest](../skills/shared/tower-grip-aperture-check/0.1.0/skill.yaml) |
| shared | trajectory-rrt-parameterize | 0.1.0 | L0 | [manifest](../skills/shared/trajectory-rrt-parameterize/0.1.0/skill.yaml) |
| shared | wrist-servo-decision | 0.1.0 | L1 | [manifest](../skills/shared/wrist-servo-decision/0.1.0/skill.yaml) |
| shared | wrist-servo-reading-fusion | 0.1.0 | L0 | [manifest](../skills/shared/wrist-servo-reading-fusion/0.1.0/skill.yaml) |
| sim | bowls-pregrasp-geometry | 0.1.0 | L1 | [manifest](../skills/sim/bowls-pregrasp-geometry/0.1.0/skill.yaml) |
| sim | bowls-table-clearance | 0.1.0 | L1 | [manifest](../skills/sim/bowls-table-clearance/0.1.0/skill.yaml) |
| sim | bowls-transfer-order | 0.1.0 | L1 | [manifest](../skills/sim/bowls-transfer-order/0.1.0/skill.yaml) |
| sim | bowls-wall-aligned-frame | 0.1.0 | L1 | [manifest](../skills/sim/bowls-wall-aligned-frame/0.1.0/skill.yaml) |
| sim | isaac-contact-observer | 0.1.0 | L0 | [manifest](../skills/sim/isaac-contact-observer/0.1.0/skill.yaml) |
| sim | isaac-depth-image | 0.1.0 | L0 | [manifest](../skills/sim/isaac-depth-image/0.1.0/skill.yaml) |
| sim | isaac-episode-state-replay | 0.1.0 | L2 | [manifest](../skills/sim/isaac-episode-state-replay/0.1.0/skill.yaml) |
| sim | liquid-observed-pour-sequence | 0.1.0 | L3 | [manifest](../skills/sim/liquid-observed-pour-sequence/0.1.0/skill.yaml) |
| sim | mahjong-bonus-handover | 0.1.0 | L2 | [manifest](../skills/sim/mahjong-bonus-handover/0.1.0/skill.yaml) |
| sim | mahjong-bonus-pickup | 0.1.0 | L2 | [manifest](../skills/sim/mahjong-bonus-pickup/0.1.0/skill.yaml) |
| sim | mahjong-bonus-suffix | 0.1.0 | L3 | [manifest](../skills/sim/mahjong-bonus-suffix/0.1.0/skill.yaml) |
| sim | mahjong-place-tile | 0.1.0 | L2 | [manifest](../skills/sim/mahjong-place-tile/0.1.0/skill.yaml) |
| sim | mahjong-reveal-targets | 0.1.0 | L2 | [manifest](../skills/sim/mahjong-reveal-targets/0.1.0/skill.yaml) |
| sim | mahjong-target-placement-geometry | 0.1.0 | L1 | [manifest](../skills/sim/mahjong-target-placement-geometry/0.1.0/skill.yaml) |
| sim | mahjong-topple-tile | 0.1.0 | L1 | [manifest](../skills/sim/mahjong-topple-tile/0.1.0/skill.yaml) |
| sim | particle-pour-region-classification | 0.1.0 | L1 | [manifest](../skills/sim/particle-pour-region-classification/0.1.0/skill.yaml) |
| sim | sim-arm-ready | 0.1.0 | L1 | [manifest](../skills/sim/sim-arm-ready/0.1.0/skill.yaml) |
| sim | sim-bimanual-handover | 0.1.0 | L2 | [manifest](../skills/sim/sim-bimanual-handover/0.1.0/skill.yaml) |
| sim | sim-braced-drawer | 0.1.0 | L2 | [manifest](../skills/sim/sim-braced-drawer/0.1.0/skill.yaml) |
| sim | sim-close-gripper | 0.1.0 | L0 | [manifest](../skills/sim/sim-close-gripper/0.1.0/skill.yaml) |
| sim | sim-grasp-geometric | 0.1.0 | L1 | [manifest](../skills/sim/sim-grasp-geometric/0.1.0/skill.yaml) |
| sim | sim-make-room | 0.1.0 | L1 | [manifest](../skills/sim/sim-make-room/0.1.0/skill.yaml) |
| sim | sim-open-gripper | 0.1.0 | L0 | [manifest](../skills/sim/sim-open-gripper/0.1.0/skill.yaml) |
| sim | sim-pick-with-lift | 0.1.0 | L2 | [manifest](../skills/sim/sim-pick-with-lift/0.1.0/skill.yaml) |
| sim | sim-place-held-in-region | 0.1.0 | L2 | [manifest](../skills/sim/sim-place-held-in-region/0.1.0/skill.yaml) |
| sim | sim-push-object | 0.1.0 | L1 | [manifest](../skills/sim/sim-push-object/0.1.0/skill.yaml) |
| sim | sim-release-retreat | 0.1.0 | L1 | [manifest](../skills/sim/sim-release-retreat/0.1.0/skill.yaml) |
| sim | sim-slide-to-table-edge | 0.1.0 | L1 | [manifest](../skills/sim/sim-slide-to-table-edge/0.1.0/skill.yaml) |
| sim | sim-tcp-world-displacement | 0.1.0 | L1 | [manifest](../skills/sim/sim-tcp-world-displacement/0.1.0/skill.yaml) |
| sim | toast-screened-start-check | 0.1.0 | L1 | [manifest](../skills/sim/toast-screened-start-check/0.1.0/skill.yaml) |
| sim | toast-screened-trajectory-replay | 0.1.0 | L2 | [manifest](../skills/sim/toast-screened-trajectory-replay/0.1.0/skill.yaml) |
| sim | tower-carry-held-object | 0.1.0 | L2 | [manifest](../skills/sim/tower-carry-held-object/0.1.0/skill.yaml) |
| sim | tower-continuous-ik-choice | 0.1.0 | L1 | [manifest](../skills/sim/tower-continuous-ik-choice/0.1.0/skill.yaml) |
| sim | tower-entry-classification | 0.1.0 | L1 | [manifest](../skills/sim/tower-entry-classification/0.1.0/skill.yaml) |
| sim | tower-feedback-target | 0.1.0 | L1 | [manifest](../skills/sim/tower-feedback-target/0.1.0/skill.yaml) |
| sim | tower-pick-place-block | 0.1.0 | L2 | [manifest](../skills/sim/tower-pick-place-block/0.1.0/skill.yaml) |
| sim | tower-place-board-bimanual | 0.1.0 | L2 | [manifest](../skills/sim/tower-place-board-bimanual/0.1.0/skill.yaml) |
| sim | tower-release-stability | 0.1.0 | L1 | [manifest](../skills/sim/tower-release-stability/0.1.0/skill.yaml) |
| sim | tower-runtime-support-release | 0.1.0 | L2 | [manifest](../skills/sim/tower-runtime-support-release/0.1.0/skill.yaml) |
| sim | tower-structure-strategy | 0.1.0 | L3 | [manifest](../skills/sim/tower-structure-strategy/0.1.0/skill.yaml) |
| sim | tower-support-contact | 0.1.0 | L1 | [manifest](../skills/sim/tower-support-contact/0.1.0/skill.yaml) |
| sim | tower-withdraw-after-release | 0.1.0 | L2 | [manifest](../skills/sim/tower-withdraw-after-release/0.1.0/skill.yaml) |
