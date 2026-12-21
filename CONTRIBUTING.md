# 参与 CapSule 开发

中文版本。English version: [CONTRIBUTING.en.md](CONTRIBUTING.en.md)。

CapSule 通过 Fork 与 Pull Request 接收贡献。仓库公开，合并由指定的维护者审核。

## 所有可执行工作都按 Skill 管理

Skill 可以是底层原语、局部技能、组合流程或完整任务。一个任务可以在不同阶段使用不同粒度，细粒度 Skill 也可以独立调用。

## Skill 命名与版本

同一技术路线的改进使用新版本。不同技术路线使用不同 Skill ID，例如 `grasp-geometric`、`grasp-visual-servo`、`grasp-learned-policy`。同一路线的不同实现不要混在同一个版本号序列中。

已发布版本禁止覆盖或删除。修改时复制源版本目录，记录来源版本，形成新的版本号。

```text
grasp-visual-servo/
├── 1.0.0/
├── 1.1.0/
└── README.md
```

## 版本目录

```text
<skill-id>/
├── README.md
└── <version>/
    ├── skill.py
    ├── skill.yaml
    ├── SKILL.md
    ├── example.py
    └── evidence/
        └── validation.json
```

有离线行为或回归问题的 Skill 应附测试。真机证据可以链接本地或外部证据索引，大型录像与轨迹通过资源管理，不要求塞入 Git。

## 最小清单示例

```yaml
id: grasp-visual-servo
version: 1.0.0
level: L2
environment: real
status: experimental
entrypoint: skill.py:run
description: 带局部反馈的视觉引导抓取。
platforms:
  - ex001
inputs:
  - target
  - arm
preconditions:
  - gripper_empty
  - target_visible
postconditions:
  - object_held
dependencies:
  - id: align-visual-servo
    version: 1.0.0
coverage:
  verified:
    - pen
  untested:
    - toothbrush
strengths:
  - 局部视觉纠偏
limitations:
  - 需要有效的腕部图像
evidence:
  - evidence/validation.json
source:
  origin: 实验室实验
  source_commit: null
  source_sha256: null
```

## PR 检查清单

- [ ] 已在 Library 中检索并优先复用。
- [ ] 使用新的 Skill ID 或新的不可变版本。
- [ ] 说明了环境、层次、条件、输出、依赖、覆盖范围、限制与证据。
- [ ] 提供了声明环境下的运行示例或命令。
- [ ] 仿真证据与真机证据分别标注。
- [ ] 没有写入密钥、内部地址和私有设备信息。
- [ ] 更新了 Library，并关联相关 Scene 或 Experience。
- [ ] 旧版本仍然可见且可加载。

## Fork 流程

1. Fork `https://github.com/efc-robot/CapSule`。
2. 在 Fork 中创建研究分支。
3. 添加或更新带版本的 Skill、Scene 或 Experience。
4. 运行离线检查并更新目录。
5. 向主仓库提交 Pull Request。
6. 由指定维护者审核并合入。

个人研究、不同机器人路线或长期实验均可使用 Fork。发布到能力目录的正式版本需要满足上述约定。
