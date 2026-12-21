"""Offline checks for the 65 SDK interface and historical hold decisions."""
from pathlib import Path
import json
import numpy as np
from sdk_observation import archive,check_source,ObservationFault,Readback,STREAMS,SERIAL
from sdk_checks import inspect_stage
from evidence import camera_above,choices_match,Hold,roof_check,grip_check
from real_q4_replay import CAPTURES, HERE, SCENES
from collections import Counter
from unittest.mock import patch
from sdk_checks import SDKReview
from vision import scan
from robot import CAL


def expect_block(fn):
    try:
        fn()
    except (Hold,ObservationFault) as exc:
        return str(exc)
    raise AssertionError("unexpected acceptance")


def replay():
    records={}
    for name,_ in SCENES:
        try:
            records[name]=archive(CAPTURES/name)
        except ObservationFault as exc:
            records[name]=str(exc)
    start=records["r03_working"]
    plane,found=inspect_stage(start,"opening")
    result={"opening":{"baseline_found":[r["kind"] for r in scan(start)[1]],
                       "new_found":[r["kind"] for r in found],"plane":plane}}
    result["unverified_pose"]=records["first_board_done"]
    assert isinstance(result["unverified_pose"],str)
    result["slip"]=expect_block(lambda:inspect_stage(records["dual_board_slip_state"],"board_closed"))
    result["normal_holds"]={k:inspect_stage(records[k],"board_closed") for k in
                            ("dual_camera_up_inboard_held","r06_short_dual_held")}
    low=archive(CAPTURES/"dual_board_right_flip_start")
    high=archive(CAPTURES/"dual_board_camera_up_actual")
    result["inverted"]=expect_block(lambda:camera_above(low["q"],[1]))
    result["upright_m"]=camera_above(high["q"],[1])[0]
    cap=inspect_stage(archive(CAPTURES/"r07_roof_exit_actual"),"cap_exposed")
    result["roof_reference_from_previous_frame"]=cap.tolist()
    result["roof_edge"]=expect_block(lambda:inspect_stage(records["r07_roof_at_rightedge"],"roof_held",support=cap))
    result["after_home"]=inspect_stage(records["r07_homed_after_tower"],"after_home")
    session=SDKReview(None,lambda:True)
    with patch("sdk_checks.read_stationary",side_effect=[
              (records["dual_camera_up_inboard_held"],{}),
              (records["dual_board_slip_state"],{})]):
        session.inspect("board_closed",{})
        result["injected_slip_after_grasp"]=expect_block(lambda:session.inspect("board_lifted",{}))
    assert session.reference is None and session.gate.fault
    expect_block(lambda:session.inspect("board_arrived",{}))
    # An archived pose from a different point in the trial cannot grant clearance.
    # Report disagreement even for a human-approved end-state.
    try:
        roof_check(records["r07_homed_after_tower"],cap)
        result["roof_homed"]="consistent"
    except Hold as exc:
        result["roof_homed"]=str(exc)
    guesses=Counter()
    for f in CAPTURES.glob("*/meta.json"):
        if not (f.parent/"0.raw").exists():
            continue
        try:
            check_source(json.loads(f.read_bytes()))
            guesses["calibration_consistent"]+=1
        except ObservationFault as err:
            guesses[str(err)]+=1
    result["tf_records"]=dict(guesses)
    return result


def fault_tests():
    stamps=dict.fromkeys(STREAMS,1000.)
    valid=dict(serial=SERIAL,mode_ok=True,stamps=stamps,now=1000.05,recording=True)
    tests={}
    for key,change in {
        "wrong_device":dict(serial="other"),
        "mode_denied":dict(mode_ok=False),
        "recorder_fault":dict(recording=False),
        "right_stale":dict(stamps=dict(stamps,right=988.83)),
        "camera_skew":dict(stamps=dict(stamps,left=999.82)),
        "missing_depth":dict(stamps={k:v for k,v in stamps.items() if k!="depth"}),
        "missing_joint_feedback":dict(stamps=dict(stamps,right_arm=float("nan"))),
    }.items():
        gate=Readback()
        tests[key]=expect_block(lambda:gate.check(**(valid|change)))
        assert gate.fault
        expect_block(lambda:gate.check(**valid))
    gate=Readback()
    gate.check(**valid)
    tests["repeated_frame"]=expect_block(lambda:gate.check(**valid))
    tests["aperture_drift"]=expect_block(lambda:grip_check([.501,.502],"short",[0,1],[.57,.57]))
    item=dict(kind="post",axis=np.array([1.,0]),xy=np.array([.5,.1]),top=.8)
    assert choices_match([item],[item.copy()])
    for name,change in (("translation",dict(xy=item["xy"]+[.02,0.])),
                        ("rotation",dict(axis=np.array([0.,1.]))),
                        ("height",dict(top=.83))):
        assert not choices_match([item],[item|change])
        tests[name]="discard stale intent"
    return tests


if __name__=="__main__":
    results={"real":replay(),"synthetic":fault_tests()}
    (HERE/"SDK读回复核.json").write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf8")
    print(results)
