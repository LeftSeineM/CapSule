# EX001 65 厂商 SDK 会话与观测 0.2.0

## 用途

包含单所有者会话、取图与状态回读、夹爪与轨迹反馈、录制和故障分类来源。

## 入口与依赖

入口：`skill.py:LeanRobot`。

Requires original vendor SDK, calibration.json, paired feedback dependencies and EX001 65 runtime.

## 验证与安全边界

Experimental hardware-facing source. Importing may depend on vendor modules and original host paths. This audit did not connect a robot or execute motion. Existing manufacturer protections and one-owner session rules must remain in force.

## 来源

EX001 65 vendor session and observation sources

本版本从 CAPSULE_EX001_HOST 与 CAPSULE_EX001_SERIAL 读取主机名和设备序列号。未配置时会失败关闭。


当前 skill.py:call 是失败关闭的适配入口。须先提供本地平台适配器和厂商运行时，单纯复制仓库不能连接现场设备。

设备身份使用本地配置标记；需要按获批平台设置后才能执行。
