"""IMU heading correction on top of a stored action file.

The action rows are played as stored; this only adds an offset to the two
hip_yaw joints when the IMU heading is off. It uses nothing but the row being
played, the IMU yaw and the file itself, so the robot firmware can do the same
thing with the same numbers (no gait planner needed).

Per row:
  1. Phase from the row index. Every file has the same layout: the first half
     of the cycle is the left step, the second half the right step; in each
     step the first `dsp` share has both feet down, the rest is the swing.
  2. Planned heading for that row, from the file's own hip_yaw values: while a
     foot stands, torso yaw = that foot's yaw - its hip_yaw. Straight walks
     plan 0; turns plan their turn.
  3. Error = IMU yaw - (heading at the start of the action + planned heading),
     averaged over each step (the body twists a few degrees back and forth
     within every step; reacting to that makes the feet twist and slip).
  4. At each swing start, from the last step's average error: inside
     +-deadband nothing changes and the rows play exactly as stored; outside,
     e = the part beyond the deadband and the landing offset for this swing is
     -(gain * e + ki * integral), capped at +-limit and changed by at most
     max_change from the previous one. Swinging leg: its hip_yaw offset blends
     to that over the swing, so the foot lands on the planned heading.
     Standing leg: its offset eases back to 0, which turns the body into line.
     Both feet down: offsets held. The integral adds e once per step.

Per step the heading error behaves like psi[k+1] = psi[k] + u[k] + d (d: the
robot's own drift); u = -gain * psi with gain 1 removes an error in one step.
"""

import math

import numpy as np


def _ease(s):
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def row_phase(f, dsp):
    """Phase at cycle fraction f in [0, 1): (swinging foot 'l'/'r'/'', swing progress 0..1)."""
    side = 'l' if f < 0.5 else 'r'
    s = (f % 0.5) / 0.5
    if s < dsp:
        return '', 0.0
    return side, (s - dsp) / (1.0 - dsp)


def planned_heading(l_hip_yaw, r_hip_yaw, dsp):
    """Planned torso heading for each row (relative to the cycle start) plus the
    heading gained over one full cycle, from the file's hip_yaw columns."""
    n = len(l_hip_yaw)
    psi = np.zeros(n + 1)
    foot = {'l': l_hip_yaw[0], 'r': r_hip_yaw[0]}  # world foot yaw, with psi[0] = 0
    hip = {'l': l_hip_yaw, 'r': r_hip_yaw}
    for r in range(n + 1):
        k = r % n
        swing, _ = row_phase(r / n if r < n else 0.0, dsp)
        stance = 'r' if swing == 'l' else 'l' if swing == 'r' else 'r'
        psi[r] = foot[stance] - hip[stance][k]
        if swing:
            foot[swing] = psi[r] + hip[swing][k]
        if r == n:
            # Row n is row 0 of the next cycle (both feet down after the right
            # step): the left foot stood last, use it.
            psi[r] = foot['l'] - hip['l'][0]
    return psi[:n], psi[n]


class HeadingCorrector:

    def __init__(self, gain=1.0, deadband=math.radians(2.0), ki=0.0, limit=0.25, dsp=0.35,
                 max_change=0.10):
        self.gain = gain
        self.max_change = max_change
        self.deadband = deadband
        self.ki = ki
        self.limit = limit
        self.dsp = dsp
        self.corr = {'l': 0.0, 'r': 0.0}
        self._from = {'l': 0.0, 'r': 0.0}
        self._swing = ''
        self.integral = {}       # per action: summed error, one sample per step
        self.err = 0.0           # last heading error [rad]
        self.step_err = 0.0      # average error over the last step [rad]
        self.ref0 = None         # heading at the start of the current cycle
        self._sum = 0.0
        self._count = 0
        self._target = 0.0       # landing offset of the current swing

    def start_action(self, yaw):
        """Called when an action starts (from stance or another action)."""
        self.ref0 = yaw
        self._swing = ''
        self._sum = 0.0
        self._count = 0

    def end_cycle(self, cycle_turn):
        """Called at the end of each cycle of the same action."""
        if self.ref0 is not None:
            self.ref0 += cycle_turn

    def update(self, action, f, psi_f, yaw):
        """Offsets {'l', 'r'} for hip_yaw at cycle fraction f, planned heading psi_f."""
        if self.gain == 0.0 or yaw is None or self.ref0 is None:
            return self.corr
        err = _wrap(yaw - (self.ref0 + psi_f))
        self.err = err
        self._sum += err
        self._count += 1
        swing, progress = row_phase(f, self.dsp)
        if swing != self._swing:
            self._from = dict(self.corr)
            self._swing = swing
            if swing:
                # New swing: one decision per step, from the last step's average error.
                avg = self._sum / max(self._count, 1)
                self.step_err = avg
                self._sum, self._count = 0.0, 0
                e = 0.0 if abs(avg) <= self.deadband else avg - math.copysign(self.deadband, avg)
                if self.ki:
                    lim = self.limit / self.ki
                    self.integral[action] = min(max(self.integral.get(action, 0.0) + e, -lim), lim)
                target = -(self.gain * e + self.ki * self.integral.get(action, 0.0))
                target = min(max(target, self._target - self.max_change), self._target + self.max_change)
                self._target = min(max(target, -self.limit), self.limit)
        if swing:
            stance = 'r' if swing == 'l' else 'l'
            b = _ease(progress)
            self.corr[swing] = self._from[swing] + (self._target - self._from[swing]) * b
            self.corr[stance] = self._from[stance] * (1 - b)
        return self.corr

    def decay(self, dt, tau=0.5):
        """Ease the offsets to zero (between actions, in stance)."""
        k = max(0.0, 1.0 - dt / tau)
        for s in 'lr':
            self.corr[s] *= k
        self._target *= k
        self.ref0 = None
