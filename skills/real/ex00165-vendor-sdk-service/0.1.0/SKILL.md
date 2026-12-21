# EX001 65 厂商 SDK 会话与观测 0.1.0

## 用途

包含单所有者会话、取图与状态回读、夹爪与轨迹反馈、录制和故障分类来源。

## 入口与依赖

入口：`skill.py:LeanRobot`。

Requires original vendor SDK, calibration.json, paired feedback dependencies and EX001 65 runtime.

## 验证与安全边界

Experimental hardware-facing source. Importing may depend on vendor modules and original host paths. This audit did not connect a robot or execute motion. Existing manufacturer protections and one-owner session rules must remain in force.

## 来源

EX001 65 vendor session and observation sources


设备身份已改为本地配置项，需按批准的平台现场设置。

设备身份使用本地配置标记；需要按获批平台设置后才能执行。
