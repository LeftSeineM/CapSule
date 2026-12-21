# EX001 65 厂商动作控制与保护 0.2.0

## 用途

保留 SDK 模式、关节/末端位姿请求、升降、头部、夹爪、归位、停止与执行后检查的管理来源。

## 入口与依赖

入口：`skill.py:Control`。

Requires original vendor SDK, guarded executor, calibration and control manifest. Requires local device identity and the configured vendor SDK.

## 验证与安全边界

Experimental hardware-facing source. It contains reviewed-operation policy and preconditions and is not an unconditional command API. No live motion, mode switch or home command was sent during this audit.

## 来源

EX001 65 vendor control and motion sources

本版本从 CAPSULE_EX001_HOST 与 CAPSULE_EX001_SERIAL 读取主机名和设备序列号。未配置时会失败关闭。


当前 skill.py:call 是失败关闭的适配入口。须先提供本地平台适配器和厂商运行时，单纯复制仓库不能连接现场设备。

设备身份使用本地配置标记；需要按获批平台设置后才能执行。
