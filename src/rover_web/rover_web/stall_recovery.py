"""
Getting a mission going again after a wheel stalled (no ROS here).

A STALL from the motor board means a wheel was pushed with all it may get and
did not turn. On a mission that is usually something too low for the lidar
and the camera: a threshold, a cable, a bag on the floor. Instead of dropping
the mission:

  1. wait until the drive fault clears (commands zero, wheels still),
  2. back off BACKOFF_M the way the robot came,
  3. mark the spot just ahead of that wheel as an obstacle (the map updater
     keeps it, both costmaps carry it). Only now: the wheel sits under the
     robot's outline, so a mark made where it stalled lies inside the
     footprint and Nav2 then refuses every move, backing off included
     (2026-11-25 simulation). Where there is no room to back off (a wall
     right behind) the mark goes just beyond the outline in front of that
     wheel instead: the planner steers round it from where the robot is,
  4. let the costmaps take the mark, then send the same mission again.

At most MAX_ATTEMPTS per mission. A fault that is not a stall (wires,
encoders, driver), a stall while backing off, a fault that doesn't clear or
backing off that never ends ends the mission: that is for a person to look at.

Navigation giving up (Nav2 aborted after its own recoveries: no path, no
progress) gets one more try per mission, after RETRY_WAIT_S with the
costmaps cleared of what may have been passing through: what the operator
would do by sending the goal again.
"""
import math

MAX_ATTEMPTS = 3
CLEAR_TIMEOUT_S = 10.0   # the fault must clear within this
BACKOFF_M = 0.30         # the mark (BUMP_RADIUS 0.10) then clears the outline's front
BACKOFF_SPEED = 0.08     # m/s: the loaded wheels stick-slip below ~0.07
BACKOFF_TIMEOUT_S = 20.0
SETTLE_S = 1.5           # the mark reaches both costmaps (global one updates at 1 Hz)
AHEAD_M = 0.06           # the mark's centre this far beyond the wheel's edge
MAX_ABORT_RETRIES = 1
RETRY_WAIT_S = 3.0


def bump_point(pose, side, forward, track, wheel_radius, ahead=None):
    """
    Map (x, y) just ahead of a stalled wheel.

    pose: the robot's {'x', 'y', 'yaw'} in the map; side: 'left' / 'right';
    forward: the wheel was commanded forward (else backward); ahead: the
    mark's distance from the axle (default: the wheel's edge + AHEAD_M).
    """
    if ahead is None:
        ahead = wheel_radius + AHEAD_M
    ahead *= 1.0 if forward else -1.0
    lateral = (track / 2.0) * (1.0 if side == 'left' else -1.0)
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return (pose['x'] + c * ahead - s * lateral, pose['y'] + s * ahead + c * lateral)


class StallRecovery:
    """The state of one mission's recovery: idle | wait_clear | backing | settling."""

    def __init__(self):
        self.mission = None    # what to send again: {'type': 'goto'|'route', ...}
        self.attempts = 0
        self.retries = 0       # navigation aborted and sent again
        self.state = 'idle'
        self.wait_s = SETTLE_S
        self.since = 0.0
        self.forward = True    # the stalled wheel was going forward: back off backward

    def new_mission(self, mission):
        self.mission = mission
        self.attempts = 0
        self.retries = 0
        self.state = 'idle'

    def end_mission(self):
        self.mission = None
        self.attempts = 0
        self.retries = 0
        self.state = 'idle'

    def on_abort(self, now):
        """Navigation gave up on the mission: True if it is sent again (after RETRY_WAIT_S)."""
        if self.mission is None or self.retries >= MAX_ABORT_RETRIES:
            self.end_mission()
            return False
        self.retries += 1
        self.state, self.since, self.wait_s = 'settling', now, RETRY_WAIT_S
        return True

    def busy(self):
        return self.state != 'idle'

    def on_fault(self, fault, now):
        """
        Decide on a new drive fault: ('recover', None) or ('stop', why).

        why: None (no mission), 'not_stall', 'attempts', 'backing'.
        """
        if self.mission is None:
            return 'stop', None
        if self.state == 'backing':
            self.end_mission()
            return 'stop', 'backing'
        if (fault.get('kind') or 'stall') != 'stall':
            self.end_mission()
            return 'stop', 'not_stall'
        if self.attempts >= MAX_ATTEMPTS:
            self.end_mission()
            return 'stop', 'attempts'
        self.attempts += 1
        self.state = 'wait_clear'
        self.since = now
        target = fault.get('target')
        self.forward = not (isinstance(target, (int, float)) and target < 0)
        return 'recover', None

    def step(self, now, fault_present, backoff_result=None):
        """
        Advance; returns the next action or None.

        'backoff': start backing off (direction: self.forward); 'backed_off':
        done (mark the spot now); 'no_room': it couldn't (mark beyond the
        outline, go on from where it is); 'resume': send self.mission again;
        'fault_stays' / 'backoff_failed': give up.
        backoff_result: None while backing off, then 'ok' or 'failed'.
        """
        if self.state == 'wait_clear':
            if not fault_present:
                self.state, self.since = 'backing', now
                return 'backoff'
            if now - self.since > CLEAR_TIMEOUT_S:
                self.end_mission()
                return 'fault_stays'
        elif self.state == 'backing':
            if backoff_result in ('ok', 'failed'):
                self.state, self.since, self.wait_s = 'settling', now, SETTLE_S
                return 'backed_off' if backoff_result == 'ok' else 'no_room'
            elif now - self.since > BACKOFF_TIMEOUT_S:
                self.end_mission()
                return 'backoff_failed'
        elif self.state == 'settling' and now - self.since >= self.wait_s:
            self.state = 'idle'
            return 'resume'
        return None
