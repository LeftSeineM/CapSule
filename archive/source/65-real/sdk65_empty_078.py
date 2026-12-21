"""Independent supervised 0.78 m empty trial entry. No CLI or automatic dispatch."""

from dataclasses import dataclass
import math
import time


SERIAL = 'CONFIGURE_DEVICE_SERIAL'
LIFT_M = .78
JOINT_MARGIN_RAD = .03
HOME_BOUND_RAD = .04


class Blocked(RuntimeError):
    pass


def require(condition, message):
    if not condition:
        raise Blocked(message)


@dataclass(frozen=True)
class ReviewedPose:
    angles: tuple
    lift_m: float
    wall_s: float


@dataclass(frozen=True)
class ReviewedTrial:
    session: str
    generation: tuple
    phase: str
    expires_wall_s: float
    collision_evidence_sha256: str
    handover_evidence_sha256: str
    transfer_evidence_sha256: str
    origin: tuple
    goal: tuple


def guard_pose(pose, lower, upper, *, newer_than=0., margin=0.):
    require(newer_than < pose.wall_s and 0 <= time.time() - pose.wall_s < .30, 'stale SDK state')
    require(math.isfinite(pose.lift_m) and abs(pose.lift_m - LIFT_M) < .002, 'wrong lift for 0.78 m profile')
    require(len(pose.angles) == len(lower) == len(upper) == 12, 'incomplete dual-arm pose')
    for angle, lo, hi in zip(pose.angles, lower, upper, strict=True):
        require(all(map(math.isfinite, (angle, lo, hi))) and lo < hi, 'invalid joint value or limit')
        if margin:
            require(lo + margin < angle < hi - margin, '0.03 rad whole-arm margin not met')
        else:
            require(lo <= angle <= hi, 'joint readback outside limits')


def guard_review(owner, review, phase):
    owner.checked()
    require(owner.take and owner.take.healthy(), 'three-view recording unavailable')
    require(isinstance(review, ReviewedTrial) and review.phase == phase
            and review.session == owner.session and review.generation == owner.expected
            and time.time() < review.expires_wall_s, 'review is not current for this owner and phase')
    hashes = (review.collision_evidence_sha256, review.handover_evidence_sha256,
              review.transfer_evidence_sha256)
    require(all(len(value) == 64 and all(c in '0123456789abcdef' for c in value) for value in hashes),
            'missing independently reviewed evidence')


def close_to(actual, wanted, bound):
    return len(actual) == len(wanted) == 12 and all(
        math.isfinite(a) and math.isfinite(b) and abs(a-b) < bound
        for a,b in zip(actual, wanted, strict=True)
    )


def run_once(owner, site, guarded, record):
    """Invoke inside an existing exclusive owner; no motion without a complete review.

    The site adapter must verify the underlying evidence, not just provide digests.
    A vendor-supported ready transfer and its reverse must already be reviewed.
    The guarded adapter is session-owned, pins 0.78 m, verifies actual activation,
    and supplies tracking, protection, collision, gripper and recorder checks.
    This module intentionally has no implementation for an unverified ready transfer.
    """
    def log(event, **data):
        record(event, wall_s=time.time(), monotonic_ns=time.monotonic_ns(), **data)

    try:
        lower, upper = guarded.reviewed_joint_limits()
        origin = site.read_stationary(owner.client)
        guard_pose(origin, lower, upper)
        home_review = site.review(owner, 'home', origin)
        ready_review = site.review(owner, 'ready_follow_return', origin)
        guard_review(owner, home_review, 'home')
        guard_review(owner, ready_review, 'ready_follow_return')
        require(guarded.vendor_transfer_ready_verified(ready_review), 'no vendor-approved home-to-ready transfer')
        guard_pose(origin, lower, upper)
        require(close_to(origin.angles, home_review.origin, .004), 'current pose differs from reviewed homing start')
        for pose in (ready_review.origin, ready_review.goal):
            guard_pose(ReviewedPose(pose, origin.lift_m, origin.wall_s), lower, upper,
                       margin=JOINT_MARGIN_RAD)
        changed = [i for i, (a, b) in enumerate(zip(ready_review.origin, ready_review.goal, strict=True)) if a != b]
        require(len(changed) == 1 and changed[0] < 6, 'one independently reviewed left joint required')
        axis = changed[0]
        excursion = abs(ready_review.goal[axis] - ready_review.origin[axis])
        require(.034 < excursion <= .057001, 'probe excursion outside existing protected range')
        guarded.verify_sdk_work_ready(owner, home_review)
        guard_review(owner, home_review, 'home')
        guard_pose(origin, lower, upper)
        sent = time.time()
        log('home_requested', q=origin.angles)
        require(owner.client.robot_control.homing(timeout=20.).is_success, 'SDK homing rejected')
        homed = site.read_stationary(owner.client)
        guard_pose(homed, lower, upper, newer_than=sent)
        require(max(map(abs, homed.angles)) < HOME_BOUND_RAD, 'native home not confirmed')
        guarded.verify_homing_transition(owner, sent, homed.wall_s)
        log('home_verified', q=homed.angles)

        # The adapter cannot use the normal 0.03-margin segment to depart a
        # native home that is itself inside that margin.
        guard_review(owner, ready_review, 'ready_follow_return')
        ready = guarded.enter_reviewed_ready(owner, homed, ready_review)
        guard_pose(ready, lower, upper, newer_than=homed.wall_s, margin=JOINT_MARGIN_RAD)
        require(close_to(ready.angles, ready_review.origin, .004), 'reviewed interior start not reached')
        for name, target in (('outbound', ready_review.goal), ('return', ready_review.origin)):
            guard_review(owner, ready_review, 'ready_follow_return')
            guard_pose(ready, lower, upper, margin=JOINT_MARGIN_RAD)
            guarded.verify_fresh_path(owner, ready, target, ready_review)
            guard_pose(ready, lower, upper, margin=JOINT_MARGIN_RAD)
            sent = time.time()
            log(name + '_requested', q=ready.angles, target=target)
            guarded.segment_078(owner, ready.angles, target, speed=.07, grip_range=(-.015, .015))
            observed = site.read_stationary(owner.client)
            guard_pose(observed, lower, upper, newer_than=sent, margin=JOINT_MARGIN_RAD)
            log(name + '_readback', q=observed.angles, target=target)
            require(close_to(observed.angles, target, .017), 'measured endpoint did not follow')
            ready = observed
        guard_review(owner, ready_review, 'ready_follow_return')
        owner.end_binding()
        log('complete_at_reviewed_ready', q=ready.angles)
    except Exception as error:
        owner.invalidate(str(error))
        log('blocked', reason=str(error))
        raise
