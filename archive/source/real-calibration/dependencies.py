"""Create the frozen input index from the inherited local files."""

from datasets import *
import platform, scipy


def manifest():
    src = [
        T / k
        for k in [
            "65_1219交叉测高_证据.zip",
            "65_1219交叉测高_回执.json",
            "65_1219Sol重抓_回执.json",
            "65_1219Sol重抓_证据.zip",
            "65_标高_复算.zip",
            "65_标高_核验.json",
            "65_棋盘共视角点.json",
            "65_纠偏_高位参数.json",
            "65_高度容差_验证.json",
            "65_1219交叉视角_验证.json",
            "vision_bias65.py",
            "cross_height65.py",
            "height_scale65.py",
            "tower_cycle.py",
            "tower_support.py",
            "tower_perception.py",
            "localize65.py",
            "robot.py",
            "replay_grasp.py",
            "align_multiview.py",
            "calibration.json",
            "registration_review.py",
        ]
    ]
    for k in ["单指令", "单指令续跑24", "架板25", "架板26"]:
        src.append(T / ("65_1216" + k + "_station.jsonl"))
    for x in load(T / "65_棋盘共视角点.json"):
        src.append(T / (x["source"] + "_depth.bin"))
        if len(x["views"]) == 3:
            src.extend(T / (x["source"] + "_" + v + ".jpg") for v in x["views"])
    src.extend(
        [
            S85 / "calibration.json",
            S85 / "live85.urdf",
            S85 / "run85-20261219-045357-delta.json",
            S85 / "hover85.py",
            S85 / "fit85.py",
            S65 / "model_summary.json",
            S65 / "head_scan_verify.json",
            *sorted(S85.glob("run85*events.jsonl")),
        ]
    )
    src.extend(S85 / f"run85-20261219-045357-{i}head.jpg" for i in (0, 1, 2, 4))
    kb = W / "具身智能论文中心/知识库"
    for k in [
        "dual-arm-self-calibration-stepanova-2021",
        "eye-in-hand-next-best-view-2023",
        "continuous-kinematic-rls-qiao-2025",
        "variable-payload-compliance-li-2024",
    ]:
        src.extend(
            [
                kb / "entries" / k / "note.md",
                kb / "entries" / k / "sources/2026-12-19/manifest.json",
            ]
        )
    for k in load(T / "65_1219交叉测高_回执.json")["source_sha256"]:
        sha, file = k.split()
        p = T / ("65_1219交叉测高_原件_" + Path(file).name)
        assert digest(p) == sha
        src.append(p)
    files = {p.relative_to(W).as_posix(): digest(p) for p in src}
    out = {
        p.name: digest(p)
        for p in sorted(ROOT.iterdir())
        if p.is_file() and p.name not in ("manifest.json", "SHA256.txt", "README.md")
    }
    save(
        ROOT / "manifest.json",
        dict(
            inputs=files,
            artifacts=out,
            runtime=dict(
                python=platform.python_version(),
                cv2=cv2.__version__,
                scipy=scipy.__version__,
                numpy=np.__version__,
            ),
            physical_authorization=False,
            excluded_mutable="README.md",
        ),
    )
    (ROOT / "SHA256.txt").write_text(
        "".join(
            digest(p) + "  " + p.name + "\n"
            for p in sorted(ROOT.iterdir())
            if p.is_file() and p.name not in ("SHA256.txt", "README.md")
        ),
        encoding="utf8",
    )
    print("inputs", len(files), "outputs", len(out))


if __name__ == "__main__":
    manifest()
