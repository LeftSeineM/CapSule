# EX001 双臂 65 号搭塔仿真 · 1.0.0

中文版本。English: [SCENE.en.md](SCENE.en.md)。

## 内容

本 Scene 保存与可执行代码分离的模型、配置、归档轨迹和观测数据：

- `models/ex001-g-gripper-usd.tgz`：EX001 双臂与 G 型夹爪 USD/URDF 模型包。
- `usd_model/`：65 号复现包的入口 USD、URDF 与几何、物理、传感器、机器人配置。
- `replay/`：MuJoCo 场景 XML、三组轨迹、标定、输入输出数据和重放录像。

## 边界

本目录不包含可执行脚本。回放、场景构建、运动规划和观测分析代码属于 `skills/` 中相应版本。MuJoCo 部分是归档轨迹驱动的运动学回放；Isaac Sim 数据用于独立物理对照。两者不能互相替代证据。

## 状态

模型与数据为公开技术快照。独立运行验证待完成。详见 [EX001 仿真资产清单](../../../../docs/assets/ex001-65-simulation.md)。
