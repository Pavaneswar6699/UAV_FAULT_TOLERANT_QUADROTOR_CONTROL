"""Waypoint mission with the post-fault plan from the brief: hold position, check health, then
continue the remaining waypoints at half speed if the drone holds its height, otherwise land.

Used by both the simulator and the real-flight script, so they behave the same.
"""
import numpy as np

DEFAULT_WAYPOINTS = [(0.5, 0.0, 0.6), (0.5, 0.5, 0.6), (0.0, 0.5, 0.6), (0.0, 0.0, 0.6)]


class Mission:
    def __init__(self, start, waypoints=DEFAULT_WAYPOINTS, takeoff_alt=0.6,
                 speed=0.3, hold=1.0, settle=2.0, land_speed=0.15, fault_land_speed=None,
                 continue_speed=0.15, health_window=1.0, max_err_xy=0.3, max_err_z=0.1, max_tilt=20.0):
        self.speed, self.hold, self.settle, self.land_speed = speed, hold, settle, land_speed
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
        self.abort_t = None
        self.abort_p = None
        self.decision = None          # after the fault: None (holding), "continue" or "land"
        self.decision_t = None
        self.health = None
        self._samples = []
        self.done = False

    def _schedule(self, pts, speed, t):
        """Segments (t_start, t_end, from, to) through pts, with a hold at each point."""
        segments, arrivals = [], []
        for a, b in zip(pts[:-1], pts[1:]):
            dur = max(np.linalg.norm(b - a) / speed, 0.5)
            segments.append((t, t + dur, a, b))
            t += dur
            arrivals.append(t)
            segments.append((t, t + self.hold, b, b))
            t += self.hold
        return segments, t, arrivals

    def notify_fault(self, t, pos):
        if self.fault_t is None:
            self.fault_t = t
            self.fault_p = np.array([pos[0], pos[1], max(pos[2], 0.15)])

    def abort(self, t, pos):
        """Land straight down from where the drone is now (e.g. the position source was lost)."""
        if self.abort_t is None:
            self.abort_t = t
            self.abort_p = np.array([pos[0], pos[1], max(pos[2], 0.0)])

    def observe(self, t, pos, tilt_deg):
        """Call every control step with the measured position and tilt. At the end of the hold after
        the fault it checks health over the last health_window s and decides: continue or land."""
        if self.fault_t is None or self.decision is not None:
            return
        self._samples.append((t, np.array(pos, dtype=float), float(tilt_deg)))
        sinking = self.fault_p[2] - pos[2] > self.max_err_z     # can't hold height: no point waiting
        if t < self.fault_t + self.settle and not sinking:
            return
        recent = [x for x in self._samples if x[0] >= t - self.health_window]
        p = np.array([x[1] for x in recent])
        err_xy = float(np.max(np.hypot(p[:, 0] - self.fault_p[0], p[:, 1] - self.fault_p[1])))
        err_z = float(np.max(np.abs(p[:, 2] - self.fault_p[2])))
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
        if self.abort_t is not None:
            z = self.abort_p[2] - self.land_speed * (t - self.abort_t)
            return np.array([self.abort_p[0], self.abort_p[1], max(z, -0.1)]), "abort_land"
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
