"""Waypoint mission with the post-fault plan from the brief: hold position, check health, then
continue the remaining waypoints at half speed if the drone holds its height, otherwise land.
Two paths, both starting and ending above the take-off point: a 0.5 m square (stops at each
corner) and a 0.5 m circle (flown smoothly, no stop at its points).

Used by both the simulator and the real-flight script, so they behave the same.
"""
import math

import numpy as np

SQUARE = [(0.5, 0.0), (0.5, 0.5), (0.0, 0.5), (0.0, 0.0)]
CIRCLE_RADIUS, CIRCLE_POINTS = 0.25, 12
# circle through the take-off point (its centre is 0.25 m along +x), counter-clockwise, back to the start
CIRCLE = [(CIRCLE_RADIUS * (1 + math.cos(math.pi + 2 * math.pi * k / CIRCLE_POINTS)),
           CIRCLE_RADIUS * math.sin(math.pi + 2 * math.pi * k / CIRCLE_POINTS)) for k in range(1, CIRCLE_POINTS + 1)]
PATHS = {"square": (SQUARE, 1.0), "circle": (CIRCLE, 0.0)}    # (x, y) offsets from take-off, stop at each point [s]
DEFAULT_WAYPOINTS = [(x, y, 0.6) for x, y in SQUARE]


def path_waypoints(name, start, alt):
    """Waypoints (x, y, z) of the named path, relative to the take-off point, and the stop at each."""
    pts, stop = PATHS[name]
    return [(start[0] + x, start[1] + y, alt) for x, y in pts], stop


class Mission:
    def __init__(self, start, waypoints=DEFAULT_WAYPOINTS, takeoff_alt=0.6,
                 speed=0.3, hold=1.0, settle=2.0, land_speed=0.15, fault_land_speed=None,
                 continue_speed=0.15, health_window=1.0, max_err_xy=0.3, max_err_z=0.1, max_tilt=20.0,
                 waypoint_hold=None):
        self.speed, self.hold, self.settle, self.land_speed = speed, hold, settle, land_speed
        # stop at the path's inner points (None: the same as `hold`; 0 flies through them smoothly)
        self.waypoint_hold = hold if waypoint_hold is None else waypoint_hold
        # health check over the last `health_window` s of the hold after the fault
        self.continue_speed, self.health_window = continue_speed, min(health_window, settle)
        self.max_err_xy, self.max_err_z, self.max_tilt = max_err_xy, max_err_z, max_tilt
        # after the fault: hold for `settle` s, then descend at this speed (the less time spent
        # spinning, the less a wobble can build up)
        self.fault_land_speed = fault_land_speed or land_speed
        start = np.asarray(start, dtype=float)
        self.pts = [start, np.array([start[0], start[1], takeoff_alt])]
        self.pts += [np.asarray(w, dtype=float) for w in waypoints]
        self.segments, self.t_end, self.waypoint_times = self._schedule(self.pts, speed, 0.0)
        self.end_point = self.pts[-1]
        self.fault_t = None
        self.fault_p = None
        self.max_drift = 0.45         # while continuing after the fault: land if this far off the route [m]
        self.drift_abort = False
        self.decision = None          # after the fault: None (holding), "continue" or "land"
        self.decision_t = None
        self.health = None
        self._samples = []
        self.done = False

    def _schedule(self, pts, speed, t):
        """Segments (t_start, t_end, from, to) through pts, with a hold at the first and last arrival
        and `waypoint_hold` at the points in between."""
        segments, arrivals = [], []
        n = len(pts) - 1
        for i, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
            dur = max(np.linalg.norm(b - a) / speed, 0.5 if self.waypoint_hold else 0.2)
            segments.append((t, t + dur, a, b))
            t += dur
            arrivals.append(t)
            hold = self.hold if i in (0, n - 1) else self.waypoint_hold
            if hold:
                segments.append((t, t + hold, b, b))
                t += hold
        return segments, t, arrivals

    def notify_fault(self, t, pos):
        if self.fault_t is None:
            self.fault_t = t
            # hold at the reference height, not the measured one: a drone with weak motors flies a bit
            # below its target, and resetting the target to where it is removes the height error
            # that was supplying the missing thrust, so it sinks. Health is judged against the
            # height it actually had at the fault.
            ref = self._nominal(t)
            z_ref = ref[2] if ref is not None else pos[2]
            self.fault_p = np.array([pos[0], pos[1], max(z_ref, 0.15)])
            self.fault_z = max(pos[2], 0.15)

    def observe(self, t, pos, tilt_deg):
        """Call every control step with the measured position and tilt. At the end of the hold after
        the fault it checks health over the last health_window s and decides: continue or land."""
        if self.fault_t is None:
            return
        if self.decision == "continue":
            # while continuing: if it drifts off the route (e.g. spinning too fast to steer), land
            ref = self._follow(self.cont_segments, t)
            if ref is not None and np.hypot(pos[0] - ref[0], pos[1] - ref[1]) > self.max_drift:
                self.decision, self.decision_t, self.drift_abort = "land", t, True
                self.fault_p = np.array([pos[0], pos[1], self.fault_p[2]])
                self.land_z = min(self.fault_p[2], float(pos[2]))
            return
        if self.decision is not None:
            return
        self._samples.append((t, np.array(pos, dtype=float), float(tilt_deg)))
        sinking = self.fault_z - pos[2] > self.max_err_z        # can't hold height: no point waiting
        if t < self.fault_t + self.settle and not sinking:
            return
        recent = [x for x in self._samples if x[0] >= t - self.health_window]
        p = np.array([x[1] for x in recent])
        err_xy = float(np.max(np.hypot(p[:, 0] - self.fault_p[0], p[:, 1] - self.fault_p[1])))
        err_z = float(np.max(np.abs(p[:, 2] - self.fault_z)))
        tilt = max(x[2] for x in recent)
        ok = err_xy < self.max_err_xy and err_z < self.max_err_z and tilt < self.max_tilt
        self.health = dict(ok=ok, err_xy=err_xy, err_z=err_z, tilt=tilt)
        self.decision, self.decision_t = ("continue" if ok else "land"), t
        self.land_z = min(self.fault_p[2], float(pos[2]))          # descend from where it is now
        if ok:   # the rest of the route from here, at reduced speed, then land at its end
            left = [self.pts[i + 1] for i, ta in enumerate(self.waypoint_times) if ta > self.fault_t]
            route = [self.fault_p] + [np.array([w[0], w[1], self.fault_p[2]]) for w in left]
            self.cont_segments, self.cont_end_t, _ = self._schedule(route, self.continue_speed, t)
            self.cont_end = route[-1]

    def _follow(self, segments, t):
        for t0, t1, a, b in segments:
            if t <= t1:
                s = 0.0 if t1 == t0 else np.clip((t - t0) / (t1 - t0), 0.0, 1.0)
                return a + s * (b - a)
        return None

    def _nominal(self, t):
        return self._follow(self.segments, t)

    def point(self, t):
        """Reference position and phase name at time t."""
        if self.fault_t is not None:
            if self.decision is None:
                return self.fault_p.copy(), "fault_settle"
            if self.decision == "land":
                z = self.land_z - self.fault_land_speed * (t - self.decision_t)
                return np.array([self.fault_p[0], self.fault_p[1], max(z, -0.1)]), "fault_land"
            p = self._follow(self.cont_segments, t)
            if p is not None:
                return p, "fault_continue"
            z = self.cont_end[2] - self.land_speed * (t - self.cont_end_t)
            return np.array([self.cont_end[0], self.cont_end[1], max(z, -0.1)]), "land"
        nominal = self._nominal(t)
        if nominal is not None:
            return nominal, "mission"
        z = self.end_point[2] - self.land_speed * (t - self.t_end)
        return np.array([self.end_point[0], self.end_point[1], max(z, -0.1)]), "land"

    def ref_traj(self, t, horizon, dt):
        pts = [self.point(t + i * dt)[0] for i in range(horizon + 1)]
        return np.array(pts), self.point(t)[1]
