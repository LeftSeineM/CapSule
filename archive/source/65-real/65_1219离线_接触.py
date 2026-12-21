"""Offline MuJoCo sensitivity experiment. No transport or motor interface."""

from pathlib import Path
import math, json, csv, itertools
import numpy as np
import mujoco as mj

D = Path(__file__).resolve().parent
prefix = "65_1219离线_"


def out(s):
    return D / (prefix + s)


data = json.loads(out("新布局.json").read_bytes())
scene = data["scene"]
board = scene["long"]
# Coordinates: normal to the board, along the board, up. Table height zero.
axis = np.array(board["axis"])
B = np.array([[axis[1], -axis[0]], axis])


def fmt(x):
    return " ".join(f"{v:.9f}" for v in x)


def model(mu=0.55, mass=0.24):
    xml = [
        '<mujoco model="bench"><compiler angle="radian"/><option timestep=".001" integrator="implicitfast" cone="elliptic" iterations="60"/><visual><global offwidth="960" offheight="540"/></visual><default><geom solref=".005 1" solimp=".95 .99 .001" condim="3"/></default><worldbody>',
        '<light pos="0 -.12 .75" dir="0 0 -1"/><geom type="box" size=".45 .58 .02" pos=".08 0 -.02" rgba=".84 .86 .88 1"/>',
    ]
    for k, o in scene.items():
        center = B @ (np.array(o["center"]) - board["center"])
        direction = B @ o["axis"]
        angle = math.atan2(direction[1], direction[0])
        dims = np.array(o["dims"])
        if k == "roof":
            dims = np.array([0.061, 0.046, 0.0375])
        if k == "long":
            color = ".87 .57 .26"
        elif k == "roof":
            color = ".12 .49 .32"
        else:
            color = ".74 .57 .4"
        xml.append(
            f'<body name="{k}" pos="{fmt([*center,dims[2]/2])}" euler="0 0 {angle}"><freejoint/><geom name="{k}" type="box" size="{fmt(dims/2)}" mass="{mass if k=="long" else .08}" friction=".35 .002 .0001" rgba="{color} 1"/></body>'
        )
    actuators = []
    for i in range(4):
        color = ".08 .36 .63" if i < 2 else ".8 .22 .1"
        xml.append(f'<body name="pad{i}">')
        for j, vec in enumerate(["1 0 0", "0 1 0", "0 0 1"]):
            key = f"j{i}_{j}"
            xml.append(f'<joint name="{key}" type="slide" axis="{vec}"/>')
            actuators.append(
                f'<position joint="{key}" kp="4000" kv="24" forcerange="-16 16"/>'
            )
        xml.append(
            f'<geom name="pad{i}" type="box" size=".005 .009 .01" mass=".04" friction="{mu} .002 .0001" rgba="{color} 1"/></body>'
        )
    xml.append("</worldbody><actuator>" + "".join(actuators) + "</actuator></mujoco>")
    text = "".join(xml)
    if mu == 0.55 and mass == 0.24:
        out("桌面.xml").write_text(text)
    return mj.MjModel.from_xml_string(text)


def smooth(x):
    u = np.clip(x, 0, 1)
    return u * u * (3 - 2 * u)


ts = np.arange(2200) * 0.001
desc = smooth(ts / 0.5)
close = smooth((ts - 0.55) / 0.45)
raise_z = 0.046 * smooth((ts - 1.1) / 0.65)


def run(m, heights, offsets, span=0.192, record=False):
    # height is the open pad's lower edge above the table, not TCP height.
    d = mj.MjData(m)
    trajectories = np.empty((len(ts), 4, 3))
    for i in range(4):
        hand = i // 2
        trajectories[:, i, 0] = 0.001 * offsets[hand] + (-1 if i % 2 == 0 else 1) * (
            0.005 + 0.047 - 0.016 * close
        )
        trajectories[:, i, 1] = (0.5 - hand) * span
        trajectories[:, i, 2] = (
            0.010 + 0.001 * heights[hand] + 0.04 * (1 - desc) + raise_z
        )
    for i in range(4):
        for j in range(3):
            d.joint(f"j{i}_{j}").qpos[:] = trajectories[0, i, j]
    bid = m.body("long").id
    base = m.geom("long").id
    pads = {m.geom(f"pad{i}").id: i for i in range(4)}
    hist = []
    states = []
    precontact = False
    for k, target in enumerate(trajectories):
        d.ctrl[:] = target.ravel()
        mj.mj_step(m, d)
        if record and k % 10 == 0:
            states.append(d.qpos.copy())
        if k % 10:
            continue
        contacts = set()
        for c in d.contact:
            if base in c.geom:
                for v in c.geom:
                    if v in pads:
                        contacts.add(pads[v])
        if k < 550 and contacts:
            precontact = True
        if k >= 1800:
            hist.append(
                [
                    1000 * (d.xpos[bid, 2] - 0.01),
                    math.degrees(math.acos(np.clip(d.xmat[bid, 8], -1, 1))),
                    len(contacts),
                ]
            )
    h, ang, n = np.array(hist).T
    return (
        dict(
            left_z=heights[0],
            right_z=heights[1],
            left_x=offsets[0],
            right_x=offsets[1],
            span_mm=span * 1000,
            early_contact=precontact,
            min_lift_mm=round(min(h), 3),
            max_tilt_deg=round(max(ang), 3),
            min_contacts=int(min(n)),
            held=bool(min(h) > 35 and max(ang) < 5 and min(n) == 4 and not precontact),
        ),
        states,
    )


cases = {
    "centered": ([13, 13], [0, 0]),
    "high": ([21, 21], [0, 0]),
    "head": ([13, 13], [2.54, 26.11]),
    "wrist": ([13, 13], [-4.32, -2.94]),
    "observed_z": ([36.18, 31.71], [-4.32, -2.94]),
    "uneven": ([13, 21], [0, 0]),
}


def sweep():
    rows = []
    for mu, mass in itertools.product([0.35, 0.55, 0.8], [0.18, 0.24, 0.32]):
        m = model(mu, mass)
        for name, (h, x) in cases.items():
            r, _ = run(m, h, x)
            rows.append(dict(case=name, mu=mu, mass=mass, **r))
    m = model()
    for z, dx in itertools.product(
        [9, 13, 17, 19, 21, 23], [0, 4, 8, 12, 14, 16, 20, 26]
    ):
        r, _ = run(m, [z, z], [0, dx])
        rows.append(dict(case="grid", mu=0.55, mass=0.24, **r))
    for span in [0.138, 0.18, 0.24]:
        r, _ = run(m, [13, 13], [0, 0], span)
        rows.append(dict(case="span", mu=0.55, mass=0.24, **r))
    with out("参数扫描.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for k in cases:
        print(k, sum(x["held"] for x in rows if x["case"] == k))
    print(
        "grid",
        [
            (x["left_z"], x["right_x"])
            for x in rows
            if x["case"] == "grid" and x["held"]
        ],
    )


def movie():
    import subprocess
    from PIL import Image, ImageDraw, ImageFont

    m = model()
    d = mj.MjData(m)

    def font(sz, b=False):
        return ImageFont.truetype(
            "C:/Windows/Fonts/msyh" + ("bd" if b else "") + ".ttc", sz
        )

    title, caption, small = font(33, True), font(24, True), font(20)
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.0, 0, 0.035]
    cam.distance = 0.57
    cam.elevation = -22
    cam.azimuth = 14
    proc = subprocess.Popen(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1280x780",
            "-r",
            "25",
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            "19",
            "-pix_fmt",
            "yuv420p",
            str(out("试抬对照.mp4")),
        ],
        stdin=subprocess.PIPE,
    )
    sets = [
        ("observed_z", "本轮停姿高度估算"),
        ("head", "右侧横偏 26 mm"),
        ("uneven", "右侧高 8 mm"),
        ("wrist", "双侧都降低，保留腕图偏差"),
    ]
    with mj.Renderer(m, height=360, width=640) as renderer:
        for idx, (name, label) in enumerate(sets):
            heights, offsets = cases[name]
            result, states = run(m, heights, offsets, record=True)
            for k in range(0, 220, 2):
                d.qpos[:] = states[k]
                mj.mj_forward(m, d)
                dz = (d.xpos[m.body("long").id, 2] - 0.01) * 1000
                bg = Image.new("RGB", (1280, 780), "#0e1c2b")
                draw = ImageDraw.Draw(bg)
                draw.text((42, 24), "长板试抬   /   " + label, font=title, fill="white")
                draw.text(
                    (1010, 34),
                    f"MuJoCo     0.5×     0{idx+1}/04",
                    font=small,
                    fill="#a7d5e9",
                )
                for side in range(2):
                    cam.elevation = [-18, -81][side]
                    cam.azimuth = [14, 0][side]
                    renderer.update_scene(d, camera=cam)
                    bg.paste(Image.fromarray(renderer.render()), (640 * side, 93))
                draw.text((44, 477), "斜侧视图", font=small, fill="#a7d5e9")
                draw.text((684, 477), "俯视图", font=small, fill="#a7d5e9")
                draw.text(
                    (44, 529),
                    "开爪最低点离桌  左 / 右    %.1f / %.1f mm" % tuple(heights),
                    font=caption,
                    fill="white",
                )
                draw.text(
                    (684, 529), "板中心上升    %.1f mm" % dz, font=caption, fill="white"
                )
                draw.text(
                    (44, 578),
                    "板宽方向偏差  左 / 右    %+.1f / %+.1f mm" % tuple(offsets),
                    font=small,
                    fill="#add3e5",
                )
                phase = (
                    "接近"
                    if k < 55
                    else (
                        "闭合"
                        if k < 110
                        else (
                            "试抬"
                            if k < 180
                            else ("保持通过" if result["held"] else "保持失败")
                        )
                    )
                )
                draw.text(
                    (684, 578),
                    f"{k/100:.2f} s     {phase}",
                    font=caption,
                    fill="#63e3c3" if k < 180 or result["held"] else "#ffaf78",
                )
                draw.rectangle((44, 646, 1236, 651), fill="#35495e")
                draw.rectangle((44, 646, 44 + 1192 * k / 218, 651), fill="#61dfc5")
                draw.text(
                    (44, 683),
                    "蓝色为左手，橙色为右手。仅模拟四块指腹、桌面和木块，不含机械臂本体、线缆与相机。",
                    font=small,
                    fill="white",
                )
                draw.text(
                    (44, 721),
                    "简化接触实验   ·   板重 240 g   ·   指腹摩擦系数 0.55   ·   试抬 46 mm   ·   非真机录像",
                    font=small,
                    fill="#add3e5",
                )
                proc.stdin.write(bg.tobytes())
                if k == 218:
                    for _ in range(25):
                        proc.stdin.write(bg.tobytes())
                    if idx == 3:
                        bg.save(out("试抬预览.png"))
    proc.stdin.close()
    assert proc.wait() == 0


if __name__ == "__main__":
    sweep()
    movie()
