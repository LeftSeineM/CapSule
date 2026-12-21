"""Stage-specific verification skill. Pure request construction and response reduction."""
WRIST={
    "grasp":"两指贴合，确实夹着板的这一端",
    "free":"爪张开或已抓空，如只在背景里看到木板",
    "unsure":"看不清",
}
TOP={
    "table":"屋顶仍在桌上，或塔顶尚未放置屋顶",
    "offset":"右手尚夹着绿色屋顶且位置偏离顶块中心",
    "seated":"绿色屋顶在塔顶、塔体完整、手已撤开",
    "unsure":"无法确定或仍在运送",
}


def query(i,component,images,question,labels,reverse):
    keys=list(labels)
    if reverse:
        keys.reverse()
    return dict(key=i,mode=component+("_rev" if reverse else ""),
                prompt=question+"只输出英文标签。\n"+"\n".join(k+" "+labels[k] for k in keys),
                grammar="root ::= "+" | ".join(f'"{k}"' for k in labels),images=images)


def checks(i,stage,images,g,orders=(False,True)):
    """Return the frozen diagnostic prompts for three encoded camera IDs."""
    if stage not in ("survey","board","top"):
        raise ValueError(stage)
    requests=[]
    head,left,right=images
    for rev in orders:
        if stage=="board":
            for side,im,reading in zip(("left","right"),(left,right),g):
                prompt="仅看这一侧腕相机，判断夹爪是否夹住木板的这一端。"
                requests.append(query(i,side,[im],prompt,WRIST,rev))
                requests.append(query(i,side+"_grip",[im],prompt+
                    f"夹爪开度{reading:.3f}弧度。此类板正常夹持约0.5到0.6，约0.75为张开，低于0.3通常是空夹。",
                    WRIST,rev))
        else:
            requests.append(query(i,"roof",[head],"看头图判断绿色屋顶和塔的关系。",TOP,rev))
            requests.append(query(i,"roof_grip",[head,right],
                    f"依次为头部和右腕。判断绿色屋顶与塔的关系。右手开度{g[1]:.3f}弧度，约0.75是张开，约0.35可能夹持屋顶，不能仅凭绿色判断成功。",
                    TOP,rev))
    return requests


def decode(board,words):
    """Historical benchmark reduction. Use assess_board for phase-aware review."""
    if len(words)!=(2 if board else 1) or any(x not in (WRIST if board else TOP) for x in words):
        raise ValueError("invalid review output")
    if "unsure" in words:
        return "unknown"
    if not board:
        return {"table":"clear","offset":"offset","seated":"complete"}[words[0]]
    return ["clear","slip","held"][words.count("grasp")]


def assess_board(words,grip,*,command=None,reverse=None):
    """Diagnostic only. Intent must come from an acknowledged command, never the image."""
    from evidence import Hold,grip_check
    import numpy as np
    state=decode(True,words)
    if reverse is not None and list(words)!=list(reverse):
        return "reobserve"
    g=np.asarray(grip,float)
    if g.shape!=(2,) or not np.isfinite(g).all() or state=="unknown":
        return "reobserve"
    contacts=[.40<=v<=.66 for v in g]
    if contacts!=[w=="grasp" for w in words]:
        return "reobserve"
    if all(contacts):
        try:
            grip_check(g,"short",[0,1])
        except Hold:
            return "reobserve"
        return "both_contact" if command=="hold_both" else "confirm_command"
    if any(contacts):
        free_side=("left","right")[contacts.index(False)]
        if command=="open_"+free_side and g[contacts.index(False)]>.66:
            return "intentional_regrasp"
        if command=="hold_both":
            return "suspected_loss"
        return "one_side_only"
    return "suspected_loss" if command=="hold_both" else "no_board_contact"
