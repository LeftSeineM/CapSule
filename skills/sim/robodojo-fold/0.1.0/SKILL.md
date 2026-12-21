# robodojo-fold 0.1.0

## 用途

旧仿真叠衣服策略的局部接触、折边与收尾来源。

## 入口与依赖

入口：`skill.py:run_takeover_suffix`。

运行要求：原 RoboDojo worker SharedSkills、场景几何、运行时与历史数据。

## 验证范围

experimental。数值导入或离线检查不等于原真机/仿真完整运行验收。

## 边界

来源快照不包含未满足的宿主依赖，不能按独立包直接执行。

## 来源

旧仿真 worker_skills/fold
