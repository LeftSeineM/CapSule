"""Single-owner tower task loop. Planning and path validation are supplied by the station."""
from collections import deque
from dataclasses import asdict
from hashlib import sha256
import base64
import json
from pathlib import Path
from time import perf_counter
from threading import Lock

import cv2
import numpy as np

from robot import CAL, DIMS
from real_scene import detect
from sdk_observation import align, SERIAL
from tower_offline import COMMON, Execution, Lookahead, Timing, chain_check, plan_window, task
from tower_support import PlaceOnSupport, board_surface, decode_depth, servo_candidate
from tower_signals import depth_patches
import tower_handoff
from align import AlignWorker
from align_contact import contact_veto
from align_multiview import recover
from align_vision import (grasp_candidate, grasp_review, image_measure, place_review,
                          profile, seat_offset)

ROOT = Path(__file__).resolve().parent


def diagnostic_kind(reason):
    """Route an observed error without treating a planner reject as a motor fault."""
    text = str(reason).casefold()
    if any(word in text for word in ("overheat", "over heat", "overtemp", "over temp", "过热", "过温")):
        return "thermal"
    if any(word in text for word in ("joint limit", "joint margin", "限位", "关节边界")):
        return "joint_limit"
    if any(word in text for word in ("ik outside", "no reachable path", "inverse kinematics",
                                     "joint branch changed", "逆解", "motion planner error")):
        return "planning"
    return "unclassified"


def revision():
    files = ("calibration.json", "robot.py", "tower_support.py", "tower_cycle.py", "tower_handoff.py",
             "align.py", "align_vision.py", "align_multiview.py", "align_contact.py",
             "parallel_grasp.py", "replay_grasp.py", "post_review.py",
             "tower_offline.py", "tower_perception.py", "tower_clearance.py",
             "paired_feedback_lean.py", "sdk65_lean.py", "sdk_observation.py",
             "real_scene.py", "tower_signals.py", "vision.py", "board_access.py",
             "vision_bias65.py", "board65.py", "wrist65.py", "track65.py", "localize65.py")
    return sha256(b"".join((ROOT / f).read_bytes() for f in files)).hexdigest()


def inventory(head, depth):
    rgb = cv2.imdecode(np.frombuffer(head, np.uint8), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError("invalid head frame")
    intr = dict(di=[CAL["depth_K"], []], ci=[CAL["head_K"], CAL["head_D"]])
    color, plane = align(rgb[:, :, ::-1].copy(), depth, dict(depth=CAL["depth"], intr=intr))
    floor, objects = detect(dict(head=color, depth=plane))
    pieces = [dict(kind=obj["kind"], center=obj["xy"].tolist(),
                   axis=obj["axis"].tolist(), dims=DIMS[obj["kind"]],
                   support_z=floor, method="rgbd") for obj in objects]
    # Pale boards can disappear in the colour mask or be split into false posts.
    for patch in depth_patches(depth, (floor + DIMS["long"][2])*1000):
        for kind in ("long", "short"):
            dims = DIMS[kind]
            ratio = patch["extent"] / (1000 * np.array(dims[:2]))
            if np.any(ratio < .80) or np.any(ratio > 1.23):
                continue
            xy = np.array(patch["center"]) / 1000
            if not (.335 < xy[0] < 1.09 and abs(xy[1]) < .54):
                continue
            axis = np.array(patch["axis"])
            def on_board(item):
                diff = np.subtract(item["center"], xy)
                return (abs(diff @ axis) < dims[0]/2 and
                        abs(diff @ [axis[1], -axis[0]]) < dims[1]/2)
            pieces = [item for item in pieces if not on_board(item)]
            pieces.append(dict(kind=kind, center=xy.tolist(), axis=axis.tolist(),
                               dims=dims, support_z=floor, method="depth"))
    # The depth camera often misses the post's rear edge near the RGB boundary.
    for patch in depth_patches(depth, floor * 1000 + 33):
        length, width = patch["extent"]
        xy = np.array(patch["center"]) / 1000
        if not (42 < length < 72 and 24 < width < 46 and .5 < xy[0] < 1.02 and abs(xy[1]) < .49):
            continue
        if any(np.linalg.norm(xy - item["center"]) < .04 for item in pieces):
            continue
        pieces.append(dict(kind="post", center=xy.tolist(), axis=patch["axis"],
                           dims=DIMS["post"], support_z=floor, method="depth_candidate"))
    return floor, pieces


def resume(observed, order=None):
    """Reconstruct the queue from confirmed, currently observed relations only."""
    jobs = task() if order is None else task(**order)
    done = set()
    remaining = deque()
    for skill in jobs:
        entry = observed.get(skill.part, {})
        if (entry.get("placed") is True and entry.get("stable") is True
                and sorted(entry.get("supports", ())) == sorted(skill.supports)
                and set(skill.supports) <= done | {"table"}):
            done.add(skill.part)
        else:
            remaining.append(skill)
    return Execution(queue=remaining, accepted=done,
                     phase="locate" if remaining else "final_review")


def startup(status, observation, frames, *, archive=False):
    """Compact read-only handoff. Never use a previous take as the new scene."""
    if status.get("serial") != SERIAL or not status.get("session"):
        raise ValueError("unexpected SDK owner")
    if status.get("busy") or status.get("closed") or status.get("fault"):
        raise ValueError("resolve current SDK request or fault")
    if observation.get("session") != status["session"] or observation.get("errors"):
        raise ValueError("observation incomplete or session changed")
    state = observation["state"]
    arm = np.asarray(state["q"], float)
    grip = np.asarray(state["grips"], float)
    if arm.shape != (12,) or grip.shape != (2,) or not np.isfinite([*arm, *grip]).all():
        raise ValueError("invalid feedback")
    if not (abs(state["lift_m"] - .50) < .004 and abs(state["head_pitch_rad"] - .179474)
            < .003 and abs(state["head_yaw_rad"]) < .003):
        raise ValueError("working calibration mismatch")
    hashes = {}
    source = "archive" if archive else "sdk"
    for key in ("head", "depth", "left", "right"):
        meta = observation["frames"][key]
        hashes[key] = sha256(frames[key]).hexdigest()
        if meta["sha256"] != hashes[key] or meta["source"] != source:
            raise ValueError("refresh " + key)
        if key in ("left", "right"):
            image = cv2.imdecode(np.frombuffer(frames[key], np.uint8), 1)
            if image is None or image.shape != (480, 640, 3):
                raise ValueError("invalid wrist frame")
    floor, objects = inventory(frames["head"], decode_depth(frames["depth"]))
    stamp = dict(session=status["session"], state=state, frames=hashes, skill_version=revision(),
                 source=source, captures={k:observation["frames"][k].get("stamp_s") for k in hashes})
    fingerprint = sha256(json.dumps(stamp, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return dict(**stamp, scene_id=fingerprint, serial=SERIAL, table_m=floor,
                candidates=objects, task=[asdict(s) for s in task()],
                handoff="confirm_current_relations" if not archive else "replay_only",
                recording=status.get("recording"))


class TowerCycle:
    """Apply task evidence to a single SDK session, with speculative pure work only."""

    def __init__(self, context, observed, order=None):
        self.context = context.copy()
        self.plan = resume(observed, order)
        self.observed = observed
        self.timing = Timing()
        self.cache = Lookahead(self.timing)
        self.support = None
        self.pending = None
        self.last_move = None
        self.events = []
        self.last_depth_stamp = -1
        self.unloaded = False
        self.last_receipt = None
        self.review_only = None
        self.submission = Lock()
        self.aligner = AlignWorker()
        self.registration65 = None
        self.last_visual = {}
        self.phase_package = None
        self.diagnostic = None
        self.correction = None

    def handoff(self, reason, origin, *, receipt=None, diagnostics=None):
        """Produce a single diagnostic request. It carries no authority to resume."""
        self.plan.paused = True
        if self.diagnostic is None:
            self.diagnostic = dict(
                event="diagnostic_handoff", target=tower_handoff.MODEL, effort=tower_handoff.EFFORT,
                source=self.context["source"], binding=self.binding(),
                category=diagnostic_kind(reason), origin=origin, reason=str(reason),
                accepted=sorted(self.plan.accepted), pending=self.pending,
                request_id=(receipt or {}).get("id"),
                state=(receipt or {}).get("state_after_error"),
                diagnostics=diagnostics,
            )
            self.events.append(self.diagnostic)
            if self.context["source"] == "sdk":
                self.diagnostic["incident_id"] = tower_handoff.emit(self.diagnostic)
        return "hold"

    def close(self):
        self.aligner.close()
        self.cache.close()

    def prefetch(self):
        plan_window(self.plan.queue, self.observed, self.cache)

    def changed(self, observed):
        self.aligner.invalidate()
        self.registration65 = None
        released = self.plan.phase in ("release", "withdraw", "verify")
        self.observed.update(observed)
        self.plan.changed(observed.keys(), self.cache)
        self.support = None
        self.correction = None
        # Require a fresh placement review after a revision.
        self.phase_package = None
        if released or any(k in self.plan.accepted for k in observed):
            self.plan.paused = True

    def binding(self):
        return dict(scene_id=self.context["scene_id"], session=self.context["session"],
                    skill_version=self.context["skill_version"], generation=self.plan.generation,
                    scene_version=self.plan.scene_version,
                    part=self.plan.queue[0].part, phase=self.plan.phase)

    def hover_review(self, facts, depth, uncertainty_mm):
        """Before descent, use the projected top height of the held board in metres."""
        skill = self.plan.queue[0]
        check = PlaceOnSupport(skill, self.observed, uncertainty_mm)
        top = facts.get("held_top_m")
        if top is None or not np.isfinite(top) or top <= check.goal["support_z"] + check.dims[2]:
            return dict(action="observe", reason="missing_hover_height")
        goal = dict(check.goal, support_z=top - check.dims[2])
        surface = board_surface(depth, goal, check.dims)
        report = dict(check.assess(surface), surface=surface)
        if report["action"] == "align":
            if facts.get("unloaded_clear") is not True:
                return dict(report, action="replan")
            try:
                report["proposal"] = servo_candidate(facts["q"], surface, check.goal)
            except ValueError as error:
                return dict(report, action="replan", reason=str(error))
        return report

    def local_review(self, skill, phase, facts, depth):
        if phase in ("approach", "align"):
            sides = ("left","right") if skill.paired else (facts.get("side"),)
            measured = facts.get("wrist_measurements", {})
            if any(s not in measured for s in sides):
                self.registration65 = None
                return dict(action="observe", reason="wrist_missing")
            selected = {s:measured[s] for s in sides}
            dims = DIMS[profile(skill.part)]
            # Only the final pre-close view can establish projected engagement.
            # Keep the raw evidence even when multiview recovery replaces an edge fit.
            capture = None
            if phase == "align" and profile(skill.part) != "roof":
                capture = contact_veto(selected)
                if capture["adjust"]:
                    self.registration65 = None
                    return dict(action="replan", reason="insufficient_capture", contact=capture)
            result = grasp_review(selected, dims, facts.get("station_confirmed") is True)
            # Registration can recover an XY candidate only. It cannot confirm engagement.
            packet = facts.get("registration_packet")
            eligible = (skill.part == "base_board" and skill.paired and packet is not None
                        and self.context.get("serial") == SERIAL and self.pending is None
                        and not self.plan.paused and not facts.get("fault")
                        and facts.get("unloaded_clear") is True and not facts.get("hold")
                        and all(facts.get(k) is True for k in COMMON)
                        and bool(facts.get("align_frames")))
            if not eligible:
                self.registration65 = None
            rescue = result["action"] == "observe"
            if (rescue or eligible) and facts.get("align_frames"):
                part = self.observed[skill.part]
                top = part["support_z"] + part["dims"][2]
                fusion = recover(selected, facts["align_frames"], depth, facts["align_joints"],
                                 sides, top, profile(skill.part), self.aligner, retain_edges=eligible)
                review = fusion.get("review", {})
                if eligible:
                    from vision_bias65 import WristRegistration
                    if self.registration65 is None:
                        self.registration65 = WristRegistration()
                    bias = self.registration65.review(
                        self.context, self.binding(), packet, facts["align_frames"], selected,
                        fusion, top, archive=self.context["source"] == "archive")
                    fusion.pop("registration_edges", None)
                    fusion["registration"] = bias
                    if (rescue and fusion.get("reason") == "wrist_conflict"
                            and bias["status"] == "lateral_candidate"):
                        review = bias["review"]
                # Keep all sources/targets in native wrist coordinates for IK.
                if rescue and review.get("action") == "align":
                    selected = fusion["measurements"]
                    result = dict(review)
                result["fusion"] = fusion
            if capture is not None:
                result["contact"] = capture
                if result["action"]=="aligned" and any(
                        arm["status"]!="no_veto" for arm in capture["arms"].values()):
                    return dict(result,action="observe",reason="capture_unseen")
            if result["action"] == "align":
                if facts.get("unloaded_clear") is not True:
                    return dict(result, action="replan", reason="clearance_unknown")
                try:
                    result["proposal"] = grasp_candidate(selected,result,dims,facts["q"])
                except ValueError as exc:
                    return dict(result,action="replan",reason=str(exc))
                result["error"] = max(a["error"] for a in result["arms"].values())
            return result
        if phase == "seat" and skill.part.endswith("_middle") and "seat_review" in facts:
            return seat_offset(facts["seat_review"])
        return place_review(skill,self.observed,facts,depth,phase)

    def local_feedback(self, skill, phase, facts, depth, stamp, event):
        if not all(facts.get(k) is True for k in COMMON) or (
                phase in ("transfer","seat") and facts.get("hold") is not True):
            self.plan.paused = True
            return "hold"
        with self.timing.measure("cv"):
            review = self.local_review(skill,phase,facts,depth)
        event["alignment"] = review
        decision = review["action"]
        if decision == "aligned":
            self.correction = None
            return None
        if decision == "observe":
            return "observe"
        if decision == "align" and "proposal" in review:
            error = review["error"]
            if self.correction and error >= self.correction["error"] - .05:
                self.plan.paused = True
                return "interrupt"
            self.cache.invalidate("plan")
            self.plan.generation += 1
            self.plan.last_stamp = stamp
            self.correction = dict(error=error, proposal=review["proposal"],
                                   side="both" if skill.paired else facts["side"])
            return "align"
        # Never slide an object already on a support.
        self.plan.paused = True
        return "interrupt" if phase in ("release","verify") else "replan"

    def board_review(self, depth, uncertainty_mm, capture_stamp):
        skill = self.plan.queue[0]
        if not skill.paired or self.plan.phase not in ("seat", "release", "verify"):
            raise ValueError("not a board checkpoint")
        if not np.isfinite(capture_stamp) or capture_stamp <= self.last_depth_stamp:
            raise ValueError("repeated board observation")
        self.last_depth_stamp = capture_stamp
        if self.support is None or self.plan.phase == "seat":
            self.support = PlaceOnSupport(skill, self.observed, uncertainty_mm)
        elif self.support.uncertainty_mm != uncertainty_mm:
            raise ValueError("uncertainty changed during release")
        with self.timing.measure("cv"):
            surface = board_surface(depth, self.support.goal, self.support.dims)
            result = self.support.check(self.plan.phase, surface)
        return dict(result, surface=surface)

    def advance(self, packet, stamp, facts, *, depth=None, uncertainty_mm=None, capture_stamp=None):
        """Consume sensor facts from the guardian. Agent output cannot grant contact."""
        binding = self.binding()
        if packet != binding or self.plan.paused or self.pending is not None:
            return "hold"
        if not np.isfinite(stamp) or stamp <= self.plan.last_stamp:
            return "stale"
        skill, phase = self.plan.queue[0], self.plan.phase
        if self.context["source"] == "sdk" and phase not in ("locate", "verify"):
            if (self.last_move != binding and self.review_only != binding) or self.last_receipt is None:
                return "await_receipt"
        facts = dict(facts)
        if phase not in ("approach", "align") or skill.part != "base_board":
            self.registration65 = None
        event = dict(binding, stamp=stamp)
        self.events.append(event)
        if facts.get("local_align") and (phase in ("approach","align") or
                (not skill.paired and phase in ("transfer","seat","release","verify"))):
            result = self.local_feedback(skill,phase,facts,depth,stamp,event)
            if result:
                event["result"] = result
                return result
            if phase == "align":
                # Keep an explicit veto from an independent sensor.
                facts.setdefault("centered", True)
                facts.setdefault("parallel", True)
            if phase == "seat":
                facts.setdefault("alignment", True)
        if skill.paired and skill.relation == "stable_on" and phase == "transfer":
            if not all(facts.get(key) is True for key in (*COMMON, "hold", "both_held", "synchronized")):
                self.plan.paused = True
                return "hold"
            if (depth is None or uncertainty_mm is None or capture_stamp is None
                    or not np.isfinite(capture_stamp) or capture_stamp <= self.last_depth_stamp):
                return "observe"
            self.last_depth_stamp = capture_stamp
            with self.timing.measure("cv"):
                review = self.hover_review(facts, depth, uncertainty_mm)
            event["geometry"] = review
            if review["action"] != "check_contact":
                event["result"] = review["action"]
                if review["action"] == "align":
                    # Use the displacement at a board end for angular error, in mm.
                    radius = self.observed[skill.part]["dims"][0] * 500
                    error = np.linalg.norm(review["delta_mm"]) + radius * abs(np.radians(review["yaw_deg"]))
                    if self.correction is not None and error >= self.correction["error"] - 1:
                        self.plan.paused = True
                        return "interrupt"
                    self.plan.generation += 1
                    self.plan.last_stamp = stamp
                    self.cache.invalidate("plan")
                    self.correction = dict(error=error, proposal=review["proposal"])
                return review["action"]
            self.correction = None
        if phase == "verify" and self.context["source"] == "sdk" and not facts.get("measured_part"):
            return "observe"
        if skill.paired and skill.relation == "stable_on" and phase in ("seat", "release", "verify"):
            if depth is None or uncertainty_mm is None or capture_stamp is None:
                event["result"] = "observe"
                return "observe"
            review = self.board_review(depth, uncertainty_mm, capture_stamp)
            event["geometry"] = review
            if phase == "seat":
                facts["alignment"] = review["action"] == "check_contact"
                facts["both_supported"] = all(facts.get(k) is True for k in
                                              ("left_contact", "right_contact"))
                facts["support"] = facts["both_supported"]
                # Once the plate is down, require a new verified clearance path before XY motion.
            elif review["action"] != "check_contact":
                self.plan.paused = True
                event["result"] = "interrupt"
                return "interrupt"
            elif phase == "release" and not self.unloaded:
                if not all(facts.get(k) is True for k in (*COMMON, "partial_open", "stable",
                                                          "left_contact", "right_contact")):
                    self.plan.paused = True
                    event["result"] = "interrupt"
                    return "interrupt"
                self.unloaded = True
                self.plan.last_stamp = stamp
                self.plan.generation += 1
                event["result"] = "release"
                return "release"
        result = self.plan.observe(skill.part, phase, packet["generation"], stamp, facts,
                                   before_first_motion=self.last_move is None)
        if result == "align" and "geometry" in event:
            if event["geometry"]["action"] == "observe":
                result = "observe"
            else:
                result = "replan"
        event["result"] = result
        if result == "observe" and self.plan.phase == phase:
            self.review_only = self.binding()
        elif result == "replan" and phase in ("seat", "release"):
            self.plan.paused = True
        if phase == "verify" and result in ("locate", "final_review"):
            self.cache.invalidate(skill.part)
            self.support = None
            self.unloaded = False
            self.plan.scene_version += 1
        return result

    def run(self, robot, next_package, validate, sense):
        """Advance until an actual exception or final review. No retry of unknown writes.

        next_package receives binding, state, prefetch cache and optional correction.
        sense receives the binding and last receipt, returns advance() keyword arguments.
        Both the validator and feedback provider are local, independent of Astra.
        """
        try:
            return self._run(robot, next_package, validate, sense)
        except Exception as error:
            if self.plan.queue and self.diagnostic is None:
                self.handoff(error, "unknown_sdk_result" if self.pending else "local")
            raise

    def correction_package(self, key):
        """Assemble the next local segment. It still goes through the station validator."""
        proposal = self.correction["proposal"]
        start, end = proposal["start"], proposal["end"]
        previous = self.phase_package
        if previous is None or previous["binding"]["phase"] != key["phase"]:
            raise ValueError("missing alignment phase")
        if key["phase"] == "transfer" and self.plan.queue[0].paired:
            original = previous["command"]
            command = dict(kind="paired",chains=original["chains"],grip=original["grip"],
                           speed_mps=min(.020,original["speed_mps"]),path=[start,end])
        else:
            command = dict(kind="segment",side=self.correction["side"],path=[start,end],speed=.10)
            if key["phase"] == "transfer":
                old = previous["command"]
                if "grip" in old:
                    command["grip"] = old["grip"]
                elif "grip_ranges" in old:
                    command["grip"] = old["grip_ranges"][int(command["side"]=="right")]
                else:
                    raise ValueError("missing loaded grip interval")
        return dict(binding=key, start_q=start, command=command,
                    acceptance="remeasure",fallback="hold_and_replan")

    def _run(self, robot, next_package, validate, sense):
        retried = None
        while self.plan.queue and not self.plan.paused:
            key = self.binding()
            phase = key["phase"]
            if phase not in ("locate", "verify") and self.last_move != key and self.review_only != key:
                with self.timing.measure("plan"):
                    if self.correction:
                        package = self.correction_package(key)
                    else:
                        package = next_package(key.copy(), robot.state_payload(), self.cache, None)
                if package is None:
                    return "replan"
                self.dispatch(robot, package, validate)
                if self.plan.paused:
                    return "hold"
            with self.timing.measure("capture"):
                feedback = sense(key.copy(), self.last_receipt)
            facts = feedback["facts"]
            if facts.get("fault") or facts.get("device") is False:
                return self.handoff(facts.get("fault") or "device unavailable", "feedback",
                                    receipt=self.last_receipt, diagnostics=facts.get("diagnostics"))
            result = self.advance(key, **feedback)
            if result == "observe" and facts.get("local_align") and not self.plan.paused:
                # Re-read once under the same motion receipt. No duplicate close or descent.
                checkpoint = (key["part"],phase,key["scene_version"])
                if retried != checkpoint:
                    retried = checkpoint
                    continue
                return "observe"
            if self.plan.paused and self.events and "alignment" in self.events[-1]:
                return result
            if self.plan.paused and self.diagnostic is None and self.plan.queue:
                self.handoff(f"feedback {result} at {phase}", "feedback",
                             receipt=self.last_receipt, diagnostics=facts.get("diagnostics"))
                return result
            if (result == "release" and phase == "release" and self.unloaded
                    and self.last_move != self.binding()):
                continue
            if result == "align" and phase in ("approach","align","transfer") and self.correction:
                continue
            if result != self.plan.phase or result == phase:
                return result
            if result in ("locate", "final_review") and phase == "verify":
                measured = feedback["facts"].get("measured_part")
                if not measured:
                    self.plan.paused = True
                    return "observe"
                self.observed[key["part"]] = dict(measured, placed=True, stable=True)
        return "hold" if self.plan.paused else "final_review"

    def dispatch(self, robot, package, validate):
        """Send one already planned phase once. The station validator inspects the exact command."""
        with self.submission:
            return self._submit(robot, package, validate)

    def _submit(self, robot, package, validate):
        if self.context["source"] != "sdk":
            raise RuntimeError("archive cannot submit")
        if self.pending is not None or self.plan.paused or not self.plan.queue:
            raise RuntimeError("request pending or cycle stopped")
        binding = self.binding()
        if package["binding"] != binding or binding["phase"] in ("locate", "verify"):
            raise ValueError("refresh plan")
        if self.last_move == binding or self.review_only == binding:
            raise RuntimeError("await phase observation")
        status = robot.status()
        if status.get("fault"):
            self.handoff(status["fault"], "owner", diagnostics=status.get("diagnostics"))
            raise RuntimeError("station fault")
        if (status["serial"] != SERIAL or status["session"] != binding["session"]
                or status["busy"] or status["closed"]
                or revision() != binding["skill_version"]):
            raise RuntimeError("station unavailable or changed")
        start = robot.state_payload()
        if not np.allclose(start["q"], np.array(package["start_q"]).reshape(12), rtol=0, atol=.01):
            raise ValueError("refresh start pose")
        command = json.loads(json.dumps(package["command"], allow_nan=False))
        if command.get("kind") not in ("trajectory", "segment", "paired", "grip"):
            raise ValueError("unknown operation")
        if self.correction is not None and command != self.correction_package(binding)["command"]:
            raise ValueError("correction changed")
        if binding["phase"] in ("lift", "transfer", "seat") and self.plan.queue[0].paired:
            if command["kind"] != "paired":
                raise ValueError("loaded bridge requires paired feedback")
        if (command["kind"] == "grip") != (binding["phase"] in ("close", "release")):
            raise ValueError("grip phase mismatch")
        if command["kind"] == "grip":
            skill = self.plan.queue[0]
            if binding["phase"] == "release" and skill.paired and skill.relation == "stable_on":
                expected = "open" if self.unloaded else "unload"
                if package.get("release_stage") != expected or self.support is None:
                    raise ValueError("requires a staged release")
            sides = {"left": [0], "right": [1], "both": [0, 1]}[command["side"]]
            sign = 1 if binding["phase"] == "release" else -1
            if (self.plan.queue[0].paired != (len(sides) == 2)
                    or any(sign * (command["radians"] - start["grips"][i]) <= 0 for i in sides)):
                raise ValueError("grip direction or arm mismatch")
        if not package.get("acceptance") or not package.get("fallback"):
            raise ValueError("missing outcome or recovery contract")
        checks = validate(binding.copy(), start, json.loads(json.dumps(command)))
        if checks.get("fault") or checks.get("device_ready") is not True:
            self.handoff(checks.get("fault") or "device unavailable", "device_review",
                         diagnostics=checks.get("diagnostics"))
            raise ValueError("refresh motion review")
        for stage, proof in checks["segments"].items():
            if proof.get("limits") is False or proof.get("ik") is False:
                reason = "joint limit" if proof.get("limits") is False else "IK outside tolerance"
                self.handoff(f"{stage}: {reason}", "path_review")
                raise ValueError("refresh motion review")
        if binding["phase"] == "release" and checks.get("release_stage") != package.get("release_stage"):
            raise ValueError("release review mismatch")
        if (chain_check(checks["segments"], self.plan.scene_version) != ("complete", "checked")
                or checks["scene_matches"] is not True):
            raise ValueError("refresh motion review")
        if self.binding() != binding or self.plan.paused:
            raise ValueError("plan changed")
        self.prefetch()
        if not status["recording"].get("healthy"):
            with self.timing.measure("recording"):
                if not robot.start_recording().get("healthy"):
                    raise RuntimeError("recording unavailable")
        if self.binding() != binding or self.plan.paused:
            raise ValueError("scene changed before submission")
        current = robot.state_payload()
        for key, tol in (("q", .01), ("grips", .01), ("lift_m", .004)):
            if not np.allclose(current[key], start[key], atol=tol, rtol=0):
                raise ValueError("state changed before submission")
        self.pending = binding
        started = perf_counter()
        try:
            with self.timing.measure("sdk"):
                reply = robot.execute(command)
        except Exception as exc:
            self.handoff(exc, "unknown_sdk_result")
            raise
        self.events.append(dict(binding, reply=reply, elapsed_s=perf_counter() - started))
        self.last_move = binding
        self.last_receipt = reply
        self.phase_package = dict(binding=binding,command=command)
        if reply.get("session") != binding["session"]:
            self.handoff("session mismatch", "unknown_sdk_result", receipt=reply)
            return reply
        self.pending = None
        if reply.get("ok") is not True or reply.get("outcome") not in ("settled", "done"):
            self.plan.paused = True
            reason = reply.get("error") or reply.get("outcome")
            self.handoff(reason, "sdk_reply", receipt=reply, diagnostics=reply.get("diagnostics"))
        return reply

    def run_station(self, robot, next_package, validate, measure, uncertainty_mm):
        """Use an in-process Lean owner. The site supplies independent sensor and path checks.

        measure(binding, receipt, observation, frames) provides phase facts including
        independent contact evidence. Align handles calibrated local observations.
        """
        if self.context["source"] != "sdk" or robot.session != self.context["session"]:
            raise RuntimeError("wrong station session")

        def sense(binding, receipt):
            packet = robot.observe(include_images=True)
            if packet["session"] != binding["session"] or packet["errors"]:
                raise RuntimeError("refresh observation")
            frames = {}
            for name in ("head", "left", "right", "depth"):
                meta = packet["frames"][name]
                raw = base64.b64decode(meta["base64"], validate=True)
                if meta["source"] != "sdk" or sha256(raw).hexdigest() != meta["sha256"]:
                    raise ValueError("refresh " + name)
                frames[name] = raw
            state = packet["state"]
            jobs = {"depth": (decode_depth, (frames["depth"],))}
            active_side = self.phase_package["command"].get("side") if self.phase_package else None
            if binding["phase"] in ("approach","align"):
                kind = profile(binding["part"])
                part = self.observed[binding["part"]]
                top = part["support_z"] + part["dims"][2]
                sides = (active_side,) if active_side in ("left","right") else ("left","right")
                for side in sides:
                    jobs[side] = (image_measure, (frames[side],state["positions"].copy(),side,top,kind))
            stamps = {k:packet["frames"][k]["stamp_s"] for k in jobs}
            if binding["part"] == "roof" or binding["phase"] in ("approach","align"):
                stamps["head"] = packet["frames"]["head"]["stamp_s"]
            if any(t is None or not np.isfinite(t) or t <= self.last_visual.get(k,-1)
                   for k,t in stamps.items()):
                raise ValueError("refresh repeated observation")
            ticket = self.aligner.submit(binding, stamps, jobs)
            # Overlap local image work with independent pose, contact and status measurements.
            facts = dict(measure(binding.copy(), receipt, packet, frames))
            with self.timing.measure("queue_wait"):
                result = self.aligner.collect(ticket,self.binding())
            if result is None:
                raise ValueError("scene changed during alignment")
            self.last_visual.update(stamps)
            depth = result.pop("depth")
            facts["wrist_measurements"] = result
            if binding["phase"] in ("approach","align"):
                facts["align_frames"] = frames
                facts["align_joints"] = state["positions"]
                if binding["part"] == "base_board":
                    facts["registration_packet"] = packet
            else:
                self.registration65 = None
            facts["head_image"] = frames["head"]
            facts["local_align"] = True
            if "side" not in facts and self.phase_package:
                facts["side"] = self.phase_package["command"].get("side")
            facts["recording"] = packet["recording"].get("healthy") is True
            facts["q"] = packet["state"]["q"]
            facts["scene_version"] = binding["scene_version"]
            return dict(stamp=perf_counter(), facts=facts,
                        depth=depth, uncertainty_mm=uncertainty_mm,
                        capture_stamp=packet["frames"]["depth"]["stamp_s"])

        return self.run(robot, next_package, validate, sense)
