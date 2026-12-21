"""Request one Qwen skill choice from a measured scene and the controller's legal options."""
import base64
import io
import json
import re

from PIL import Image

REOBSERVE = "REOBSERVE"
LABEL = re.compile(r"[A-Z][A-Z0-9_]{1,47}\Z")
VIEWS = ("head", "left", "right")


def make_request(views, snapshot_id, state, candidates, size=(640, 480)):
    options = list(candidates)
    if len(options)!=len(set(options)) or not options or not all(LABEL.fullmatch(key) for key in options):
        raise ValueError("versioned skill labels required")
    if REOBSERVE in candidates:
        raise ValueError("reobserve is added automatically")
    options.append(REOBSERVE)
    allowed = {**candidates, REOBSERVE:"画面或状态有冲突，重新取图"}
    prompt = (
        f"你是65号从臂的驾驶员。依据当前现场，选择一个下一步技能。"
        f"本次观测 {snapshot_id}，已确认状态如下。"
        f"\n{state}\n三张图依次是头部、左腕、右腕。"
        "候选已由本地技能层依照当前状态筛选。待机时以头图选物块，腕图只会看到夹爪或局部桌面，这很正常。"
        "已有明确合法的下一步就选它。仅在头图与已确认状态冲突、目标不可见且没有重定位技能时选择重新取图。"
        "\n只选择下面一个标签，不能输出位置或关节数值。"
        + "".join(f"\n{key} {desc}" for key,desc in allowed.items())
    )
    content=[dict(type="text",text=prompt)]
    for view in VIEWS:
        image=views[view].copy()
        image.thumbnail(size)
        output=io.BytesIO()
        image.save(output,format="JPEG",quality=84)
        source="data:image/jpeg;base64,"+base64.b64encode(output.getvalue()).decode("ascii")
        content.append(dict(type="image_url",image_url=dict(url=source)))
    return dict(
        model="qwen65-q4",messages=[dict(role="user",content=content)],
        temperature=0,max_tokens=16,cache_prompt=False,stream=True,
        grammar="root ::= "+" | ".join(json.dumps(key) for key in options),
        chat_template_kwargs={"enable_thinking":False},
    )


def accept_reply(reply, candidates, *, requested_snapshot, current_snapshot):
    if current_snapshot!=requested_snapshot:
        raise ValueError("the scene changed after this choice was requested")
    picked=reply.strip()
    if picked!=REOBSERVE and picked not in candidates:
        raise ValueError(f"inapplicable skill: {picked}")
    return picked
