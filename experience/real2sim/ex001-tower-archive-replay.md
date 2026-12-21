# EX001 65 号搭塔归档回放经验

中文版本。English: [ex001-tower-archive-replay.en.md](ex001-tower-archive-replay.en.md)。

## 观察

65 号归档回放在当前离线环境加载 Scene 并核对了三条轨迹保存端点。验证输出为：

```text
OK 1 31 741.0231440067291
OK 2 8 210.75101780891418
OK 3 11 300.0918924808502
```

准确数值以 `skills/sim/ex001-tower-real2sim-replay/0.1.0/evidence/validation.json` 为准。三组轨迹共 50 个保存端点通过。

## 解释

回放读取独立版本的 Scene。它适合检查轨迹、关节端点、观察模型和对照证据。MuJoCo 部分是运动学回放；接触、夹持和试抬的物理判断来自原 Isaac Sim 对照，两者应分别计数。图形窗口和原 Isaac 宿主未在本次审计重跑。

## 适用与更新

该经验只关联 `ex001-tower-real2sim-replay@0.1.0` 与 `ex001-tower-65-sim@1.0.0`。Scene 数据更新应发布新版本，不能覆盖现有轨迹；若回放执行入口或解释改变，则创建新的 Skill 版本或追加新的经验条目。
