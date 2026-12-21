"""Build the self-contained offline report. Real photos stay byte-for-byte intact."""

import json, base64, csv
import numpy as np
import cv2
from tower_study import ROOT, ARCHIVE, load
from robot import CAL
from board_access import outline


def photo(path):
    return "data:image/jpeg;base64," + base64.b64encode(path.read_bytes()).decode(
        "ascii"
    )


def boundary(part):
    points = np.c_[
        outline(part) / 1000, np.full(4, part["support_z"] + part["dims"][2])
    ]
    local = (points - np.asarray(CAL["head"])) @ np.asarray(CAL["rotation"])
    pixels, _ = cv2.projectPoints(
        local,
        np.zeros(3),
        np.zeros(3),
        np.array(CAL["head_K"]).reshape(3, 3),
        np.array(CAL["head_D"]),
    )
    return pixels.reshape(-1, 2).round(1).tolist()


def photos():
    rows = {}
    for k, final in [("up", "return"), ("redo", "release"), ("mid", "return")]:
        rows[k] = [
            photo(ROOT / f"65_搭塔准备同步续跑_mainright{k}{tag}.jpg")
            for tag in (
                "touch_right",
                "lift_right",
                "carry_right",
                "carry_head",
                final + "_right",
            )
        ]
    left = ARCHIVE / "tower-sdk-65-03_left_middle_upper_left01"
    right = ARCHIVE / "legacy-restart-live"
    rows["left"] = [None] + [
        photo(left / (p + ".jpg"))
        for p in ("test_lift_wrist", "at_drop_wrist", "at_drop_head", "retreated_head")
    ]
    rows["right"] = [
        photo(right / ("board3_" + p + ".jpg"))
        for p in (
            "zarightcenter_right",
            "zcrightlift_right",
            "zeseatcenter_right",
            "zeseatcenter_head",
            "zgreturn_head",
        )
    ]
    rows["boards"] = [
        photo(ROOT / ("65_" + p + "_head.jpg"))
        for p in (
            "搭塔重跑_frontrightexit",
            "搭塔准备同步续跑_syncwithdraw",
            "搭塔准备同步续跑_mainnewsurvey",
        )
    ]
    return rows


def report():
    data = load(ROOT / "65_搭塔离线验证.json")
    data["outcomes"] = load(ROOT / "65_离线验收.json")
    data["geometry"] = load(ROOT / "65_长板离线几何.json")
    data["registration"] = load(ROOT / "65_配准分组复核.json")
    data["images"] = photos()
    data["graph"] = load(ROOT / "65_搭塔任务图.json")
    data["projection"] = {
        k: boundary(v[0])
        for k, v in data["structure"]["depth_candidates"].items()
        if k != "post"
    }
    data["projection"]["planned"] = boundary(data["structure"]["depth_proposal"])
    with (ROOT / "65_右上柱三次尝试计时.csv").open(encoding="utf-8-sig") as file:
        data["clock"]["timeline"] = [
            [row[0], row[1], *map(float, row[4:8])]
            for row in list(csv.reader(file))[1:]
        ]
    template = (ROOT / "tower_review.template").read_text(encoding="utf8")
    html = template.replace(
        "__STUDY__",
        json.dumps(data, ensure_ascii=False, allow_nan=False).replace("</", "<\\/"),
    )
    output = ROOT / "65号搭塔·离线复盘.html"
    replay = ROOT / "65_整塔分段复核.json"
    if replay.exists():
        html = with_replay(html, load(replay))
        output = ROOT / "65号搭塔·整塔复核.html"
    output.write_text(html, encoding="utf8")


def with_replay(page, data):
    with (ROOT / "65_整塔八道工序计时.csv").open(encoding="utf-8-sig") as stream:
        header, *rows = csv.reader(stream)
    effective = sum(float(row[-1]) for row in rows)
    board = sum(float(rows[i][-1]) for i in (2, 5))
    columns = "".join(f"<th>{v}</th>" for v in header)
    body = ""
    for i, row in enumerate(rows):
        attr = ' class="sel"' if i in (2, 5) else ""
        body += f"<tr{attr}><td>{row[0]}</td>" + "".join(
            f"<td>{float(v):.1f}</td>" for v in row[1:]
        ) + "</tr>"
    pairs = data["paired"]
    leads = [r["lead_s"] for r in pairs if r["signal"] == "stalled"]
    normal = sum(r["receipt"] == "ok" and r["signal"] == "tracking" for r in pairs)
    shots = [
        ("board3_mwithdraw", "长板撤手后"),
        ("bs2_tgwithdraw", "短板撤手后"),
        ("bs2_ulfinalexit", "屋顶放置并撤手后"),
    ]
    images = "".join(
        f'<figure><div><img alt="{label}" src="{photo(ARCHIVE / "legacy-restart-live" / (name + "_head.jpg"))}"></div>'
        f"<figcaption>{label}</figcaption></figure>" for name, label in shots
    )
    section = f"""<section id="history"><h2>12 月 13 日 · 分段搭完一座塔，时间花在哪儿？</h2>
    <div class="box"><div class="photo">{images}</div>
    <div class="call">扣除三次等待回复后共 {effective/60:.1f} 分钟，长板和短板共 {board/60:.1f} 分钟，占 {board/effective:.1%}。</div>
    <div class="scroll"><table><thead><tr>{columns}</tr></thead><tbody>{body}</tbody></table></div>
    <p class="note">按原视频时间轴还原墙钟。观察规划与回读合计包含多种等待。录像空档保留在总时间内。</p>
    <h3>双臂反馈 · 12 月 13–14 日</h3>
    <p>有逐步反馈的 {len(pairs)} 段中，{normal} 段正常回执均未触发。两次停滞比超时回执早 {leads[0]:.2f} 秒和 {leads[1]:.2f} 秒被识别，另两段触发夹持风险提示。</p>
    <p>短板另有三次闭爪读数正常、试抬失握。只有观察到物体随两手移动并持续稳定，才具备继续评估搬运的依据。</p>
    <p class="note">本页使用历史开发记录，提示提前量仅表示与原回执的时差。下面的三趟上柱来自 12 月 14 日另一轮，进度为 3/8。</p></div></section>"""
    return (page.replace("<h1>上柱为什么没放稳？</h1>", "<h1>整塔耗时与上柱偏差</h1>")
            .replace("现场进度 3 / 8", "12 月 14 日进度 3 / 8")
            .replace("<nav>", '<nav><a href="#history">整塔计时</a>')
            .replace("<main>", "<main>" + section))


if __name__ == "__main__":
    report()
