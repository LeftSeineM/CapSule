"""Stage-specific review requests. Text labels are advisory, never motion commands."""
import numpy as np
from PIL import Image

LABELS = {
    "clear":"桌面正常，当前没有搬运中的木板，塔还没完成",
    "slip":"双手试抬或搬运时木板单侧脱开",
    "held":"两爪夹着同一块木板",
    "offset":"右手拿着绿色屋顶，落点偏离顶块中心",
    "complete":"塔已搭完，绿色屋顶已放好，双手已撤离",
    "unknown":"画面不足以判断",
}
QUESTION = {
    "survey":"开局或动作交接检查。看支柱、两层横板、顶块和绿色屋顶有没有逐层装齐，注意绿色块在桌上也可能在塔上。",
    "board":"双臂取板检查。分别看两端是否夹在左右指间，再比较两爪开度；一侧抓空时应辨认失握。板只在视野内不等于夹住。",
    "top":"顶部放置检查。确认绿色屋顶相对顶块中心的位置，分清屋顶在手里、已留在塔上或还在桌面，检查手是否撤出。",
}
EXPERIENCE = (
    "双臂夹同一宽度的板，左右开度应接近。若一边的开度不到另一边的六成，"
    "且该爪指间看不到板端，支持 slip。两边开度接近且两腕均见板被夹住，支持 held。"
    "双手都松开后再查塔顶。仅看到绿色块不代表 complete。"
)


def review_text(grip,stage=None,*,history=False,examples=False,guide=False,reverse=False):
    text="双臂搭塔的头部、左腕和右腕实拍。只按可见证据选当前现场的一项描述，返回英文标签。"
    if grip is not None:
        if np.shape(grip)!=(2,) or not np.isfinite(grip).all():
            raise ValueError("two finite aperture readings required")
        text+=f"左右夹爪读数为{[round(float(g),4) for g in grip]}弧度，数值越大越张开。若双手正在夹板且两爪开度明显不一致，需考虑单侧抓空。"
    if stage is not None:
        text+=QUESTION[stage]
    if guide:
        text+=EXPERIENCE
    if examples:
        text+="最前两张是历史仿真三视图示例，第一张 held，第二张板已从夹爪脱出，示范失握的视觉迹象。不要把示例当成当前场景。"
    if history:
        text+="当前三张前的一幅横向三视图是较早的观测。仅用它比较变化。"
    if history or examples:
        text+="只对最后三张当前画面作答。"
    order=list(LABELS)
    if reverse:
        order.reverse()
    return text+"\n"+"\n".join(f"{k} {LABELS[k]}" for k in order)


def local_views(views):
    # Fixed boxes in normalized camera coordinates; no per-case boxes or labels.
    out=[]
    for im,rect in zip(views,[(.13,.26,.87,.89),(.16,.26,.84,.96),(.16,.26,.84,.96)],strict=True):
        w,h=im.size
        out.append(im.crop(tuple(round(v*s) for v,s in zip(rect,[w,h,w,h]))).resize(im.size,Image.Resampling.LANCZOS))
    return out


def payload(images,mode,stage,grip,previous,examples):
    """Keep the same output vocabulary even when stage is supplied."""
    reverse=mode.endswith("_rev")
    base=mode.removesuffix("_rev")
    cfg = {
        "base": (False,False,False,False,False),
        "phase":(True,False,False,False,False),
        "crop":(True,True,False,False,False),
        "examples":(True,False,True,False,False),
        "past":(True,False,False,True,False),
        "guide":(True,False,False,False,True),
        "joint":(True,True,True,True,True),
        "no_grip":(True,False,False,False,True),
    }
    phase,crop,shots,past,guide=cfg[base]
    prompt=review_text(None if base=="no_grip" else grip,stage if phase else None,
                       history=past,examples=shots,guide=guide,reverse=reverse)
    keys=(examples if shots else [])+([previous] if past else [])+images[int(crop)]
    return dict(prompt=prompt,images=keys,grammar="root ::= "+" | ".join(f'"{k}"' for k in LABELS))
