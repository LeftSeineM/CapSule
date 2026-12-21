# CapSule SOP

中文版本。English version is [SOP.en.md](SOP.en.md).

## Main line

```text
01 Task analysis
  -> 02 Simulation development
  -> 03 Real-world fitting
  -> 04 Generalization verification
  -> 05 Skill accumulation
  -> 01 next task
```

The one-page diagrams are [English](figures/sop-en.png) and [中文](figures/sop-zh.png).

## 01 Task analysis

Define the target, scene, objects, success conditions, and required observations. Search the Library for Skills, Scenes, and Experience. Build a skill tree and mark each node reusable, adaptable, or missing.

## 02 Simulation development

Select or build the simulation Scene. Compose available Skills into an executable task Skill. Add demonstrations or controlled disturbances where they expose a missing local ability. Record the script version, scene version, selected dependencies, and result.

Simulation work may reuse assets and methods originating from Table-1000. CapSule records the source and license. Simulation evidence remains simulation evidence.

## 03 Real-world fitting

Select a real-world Scene and identify observation and device interfaces. Reuse the task structure where it remains valid. Split a stage when real observation changes the next decision. Add sensing, calibration, control, or effect checks as separate Skills when they have reusable boundaries.

Execute through the approved platform interface. Read back actual state after relevant actions. Record the selected Skill version, Scene version, equipment profile, observations, actions, result, and evidence.

## 04 Generalization verification

Change the object, layout, task, or initial state within the declared scope. First run the frozen recommended versions. Record success, failure, intervention, and the stage that diverged.

If a missing ability appears, add a new Skill or a new version of the applicable route. Link Experience to the failed attempt and resulting change.

## 05 Skill accumulation

A Skill enters the recommended library when its manifest, usage guide, version source, coverage, limitations, and evidence are present. The maintainer reviews the PR and marks the recommended version.

## Feedback paths

- Simulation failure returns to simulation development.
- Real-world deviation returns to real-world fitting.
- Generalization failure returns to the missing subskill and its development environment.
- A complete task does not erase intermediate Skills or evidence.

## Skill tree decision rule

The tree is a call plan, not a required shape for every task. Use a finer boundary when a new observation changes the next decision. Use a coarser Skill when a continuous operation has one stable goal and one shared acceptance check.

## Evidence levels

experimental means the implementation exists and is being explored. partial means selected stages or cases were verified. verified means the declared coverage passed its stated criterion. deprecated means a newer route is recommended while the old version remains available.
