# EX001 65 厂商动作控制与保护 0.1.0

## 用途

保留 SDK 模式、关节/末端位姿请求、升降、头部、夹爪、归位、停止与执行后检查的管理来源。

## 入口与依赖

入口：`skill.py:Control`。

Requires original vendor SDK, guarded executor, calibration and control manifest. No standalone simulator fallback.

## 验证与安全边界

Experimental hardware-facing source. It contains reviewed-operation policy and preconditions and is not an unconditional command API. No live motion, mode switch or home command was sent during this audit.

## 来源

EX001 65 vendor control and motion sources


设备身份已改为本地配置项，需按批准的平台现场设置。

设备身份使用本地配置标记；需要按获批平台设置后才能执行。
