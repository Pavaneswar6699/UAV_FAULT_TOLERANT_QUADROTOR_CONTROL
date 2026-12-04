"""Fly the waypoint mission (square or circle) on the real Crazyflie or in CrazySim, MPC on the laptop.
The real drone uses its own position estimate from its deck (Flow deck v2; Lighthouse or Loco also work).

    # healthy flights
    python scripts/hw_fly_mission.py --controller ftc --path square --no-fault
    python scripts/hw_fly_mission.py --controller ftc --path circle --no-fault
    # fault on motor 1 halfway along the path (we emulate the 50% RPM limit ourselves)
    python scripts/hw_fly_mission.py --controller ftc --path square --fault-motor 1
    python scripts/hw_fly_mission.py --controller ftc --path circle --fault-motor 1
    # stock PID baseline (works on stock firmware)
    python scripts/hw_fly_mission.py --controller pid --path square --no-fault
    # demo day, if the evaluator applies the limit externally: only send the notification
    python scripts/hw_fly_mission.py --controller ftc --fault-motor 1 --fault-key --no-inject
    # rehearse in CrazySim (start CrazySim with CF2_BUILD=build_ftc first, see README)
    python scripts/hw_fly_mission.py --sim --model cf2x_L250 --controller ftc --path circle

Keys while flying:  f = trigger the fault now,  q (or Ctrl+C) = KILL motors.
Safety: no take-off without a position deck; motors are cut if the drone tilts past 70 deg or
does not take off when it should. Logs go to logs/flight_*.csv (plot with scripts/plot_log.py).
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import cflib.crtp  # noqa: E402
from cflib.crazyflie import Crazyflie  # noqa: E402
from cflib.crazyflie.log import LogConfig  # noqa: E402
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie  # noqa: E402

from ftqc.mission import PATHS, Mission, path_waypoints  # noqa: E402
from ftqc.mpc import MPCConfig, PositionMPC, acc_limits  # noqa: E402
from ftqc.params import QuadParams  # noqa: E402

STOCK_CONTROLLER_ID = {"pid": 1, "indi": 3}     # ours ("ftc") reports its own id: ftc.controllerId
SIM_URI = "udp://127.0.0.1:19850"               # CrazySim's first drone
POSITION_DECKS = ("deck.bcFlow2", "deck.bcFlow", "deck.bcLighthouse4", "deck.bcLoco")
KILL_TILT_DEG = 70.0
LANDED_Z = 0.04
SAFE_TOUCHDOWN_MS = 1.0                          # summary: faster (or tilted > 30 deg) counts as a crash
SAFE_TOUCHDOWN_TILT_DEG = 30.0
# CrazySim drone models (same numbers as sim/crazysim/rectangle_cflib.py), as ftc.* parameters
SIM_MODELS = {
    "cf2x_L250": dict(mass=0.0319, fMax=0.12, armLen=0.046, kTorque=0.00735086, ixx=1.68e-05, iyy=1.68e-05, izz=2.98e-05, tauMotor=0.1452),
    "cf2x_P250": dict(mass=0.0318, fMax=0.12, armLen=0.046, kTorque=0.00699289, ixx=1.68e-05, iyy=1.68e-05, izz=2.98e-05, tauMotor=0.1297),
    "cf2x_T350": dict(mass=0.0379, fMax=0.18, armLen=0.046, kTorque=0.00535599, ixx=1.68e-05, iyy=1.68e-05, izz=2.98e-05, tauMotor=0.08808),
    "cf21B_500": dict(mass=0.04338, fMax=0.2, armLen=0.05, kTorque=0.00593893, ixx=2.5e-05, iyy=2.8e-05, izz=4.9e-05, tauMotor=0.06486),
}


class KeyReader:
    """Non-blocking single-key reader for Windows and Linux terminals (inactive without a terminal)."""

    def __init__(self):
        self.win = os.name == "nt"
        self.tty = self.win or sys.stdin.isatty()
        if self.tty and not self.win:
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def get(self):
        if not self.tty:
            return None
        if self.win:
            import msvcrt
            return msvcrt.getwch() if msvcrt.kbhit() else None
        import select
        return sys.stdin.read(1) if select.select([sys.stdin], [], [], 0)[0] else None

    def close(self):
        if self.tty and not self.win:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def add_logs(cf, state, rows_lock, ftc):
    groups = [
        ("est", ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z",
                 "stateEstimate.vx", "stateEstimate.vy", "stateEstimate.vz"], "float"),
        ("att", ["stateEstimate.roll", "stateEstimate.pitch", "stateEstimate.yaw", "gyro.z"], "float"),
    ]
    if ftc:
        groups.append(("ftc", ["ftc.f1", "ftc.f2", "ftc.f3", "ftc.f4", "ftc.thrust"], "float"))
    configs = []
    for name, variables, typ in groups:
        lc = LogConfig(name=name, period_in_ms=20)
        for v in variables:
            lc.add_variable(v, typ)
        if name == "ftc":
            lc.add_variable("ftc.mode", "uint8_t")

        def cb(ts, data, logconf):
            with rows_lock:
                state.update(data)
        cf.log.add_config(lc)
        lc.data_received_cb.add_callback(cb)
        lc.start()
        configs.append(lc)
    return configs


def find_position_deck(cf):
    """Name of the attached deck that gives the drone a position on its own, or None."""
    for name in POSITION_DECKS:
        try:
            if int(cf.param.get_value(name)):
                return name.split(".bc")[1]
        except (KeyError, ValueError, TypeError, AttributeError):
            pass                                # deck not in this firmware
    return None


def set_param(cf, name, value, timeout=2.0):
    """Set a parameter and wait until the drone confirms it (cflib sets parameters asynchronously)."""
    cf.param.set_value(name, str(value))
    end = time.time() + timeout
    while time.time() < end:
        try:
            if abs(float(cf.param.get_value(name)) - float(value)) <= 1e-6 * max(1.0, abs(float(value))):
                return
        except (KeyError, ValueError, TypeError):
            pass
        time.sleep(0.02)
    raise RuntimeError(f"parameter {name} did not take the value {value}")


def tilt_deg(roll, pitch):
    c = math.cos(math.radians(roll)) * math.cos(math.radians(pitch))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def summary(rows, outcome, t_fault):
    """rows: (t, z, vz, tilt, gyro_z) per loop step."""
    if not rows:
        print(outcome)
        return
    a = np.array(rows)
    after = a[a[:, 0] >= t_fault] if t_fault is not None else a
    airborne = after[after[:, 1] > LANDED_Z]
    touchdown = -airborne[-5:, 2].min() if len(airborne) else float("nan")
    tilt_td = airborne[-5:, 3].max() if len(airborne) else float("nan")
    if outcome.startswith(("landed", "finished")) and (touchdown > SAFE_TOUCHDOWN_MS or tilt_td > SAFE_TOUCHDOWN_TILT_DEG):
        outcome = f"CRASHED: hit the ground at {touchdown:.2f} m/s, tilt {tilt_td:.0f} deg"
    print(f"RESULT: {outcome}  (safe touchdown: < {SAFE_TOUCHDOWN_MS} m/s and < {SAFE_TOUCHDOWN_TILT_DEG:.0f} deg)")
    print(f"    max tilt {a[:, 3].max():.1f} deg · peak spin {np.abs(a[:, 4]).max():.0f} deg/s (gyro limit 2000)")
    if t_fault is not None:
        print(f"    after the fault: max tilt {after[:, 3].max():.1f} deg · "
              f"touchdown speed {touchdown:.2f} m/s · descent {a[-1, 0] - t_fault:.1f} s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--uri", default=None, help="default: radio://0/80/2M/E7E7E7E7E7, or CrazySim with --sim")
    ap.add_argument("--sim", action="store_true", help="fly in CrazySim with the model's constants")
    ap.add_argument("--model", choices=list(SIM_MODELS), default="cf2x_L250", help="CrazySim model (--sim only)")
    ap.add_argument("--path", choices=list(PATHS), default="square", help="mission path (both 0.5 m wide)")
    ap.add_argument("--controller", choices=["ftc", *STOCK_CONTROLLER_ID], default="ftc")
    ap.add_argument("--no-fault", action="store_true")
    ap.add_argument("--fault-motor", type=int, choices=[1, 2, 3, 4], default=1)
    ap.add_argument("--fault-waypoint", type=int, default=None,
                    help="trigger 0.5 s after this waypoint (default: halfway, square 2 of 4, circle 6 of 12)")
    ap.add_argument("--fault-key", action="store_true", help="trigger only with the f key")
    ap.add_argument("--no-inject", action="store_true", help="do not emulate the limit (evaluator does)")
    ap.add_argument("--fault-rpm", type=float, default=0.5,
                    help="RPM left on the weak motor (brief: 0.5); thrust left = rpm^2, told to the controller")
    ap.add_argument("--fault-ramp", type=float, default=0.0,
                    help="lower the weak motor from 100%% to --fault-rpm over this many seconds while holding "
                         "position (0 = all at once) [s]")
    ap.add_argument("--inj-cap", type=float, default=None,
                    help="thrust fraction for the emulated limit if the bench calibration differs (default rpm^2)")
    ap.add_argument("--notify-delay", type=float, default=0.0)
    ap.add_argument("--alt", type=float, default=0.6, help="mission height [m]")
    ap.add_argument("--fault-settle", type=float, default=2.0,
                    help="hold after the fault before the health check (continue or land) [s]")
    ap.add_argument("--fault-land-speed", type=float, default=0.15, help="descent speed after the fault [m/s]")
    ap.add_argument("--max-drift", type=float, default=0.45,
                    help="while continuing after the fault: land if this far off the route [m]")
    ap.add_argument("--mass", type=float, default=None, help="flying mass [kg] (default: QuadParams, or the model)")
    ap.add_argument("--set", action="append", default=[], metavar="GROUP.NAME=VALUE",
                    help="set any firmware parameter before take-off, e.g. --set ftc.kRate=18 (repeatable)")
    args = ap.parse_args()

    n_wp = len(PATHS[args.path][0])
    if args.fault_waypoint is None:
        args.fault_waypoint = n_wp // 2
    if not args.no_fault and not args.fault_key and not 1 <= args.fault_waypoint < n_wp:
        ap.error(f"--fault-waypoint must be 1..{n_wp - 1} for the {args.path} ({n_wp} waypoints)")
    uri = args.uri or (SIM_URI if args.sim else "radio://0/80/2M/E7E7E7E7E7")
    model = dict(SIM_MODELS[args.model]) if args.sim else {}
    mass = args.mass or model.get("mass", QuadParams.mass)
    if args.mass:
        model["mass"] = args.mass
    # Fault injection: ours caps the motor inside the controller (ftc.injMotor). The stock controllers
    # can only be faulted in CrazySim, whose patched firmware has the fault.motor switch.
    fault_cap = args.fault_rpm ** 2                       # thrust ~ RPM^2: 50% RPM -> 25% thrust
    inj_cap = args.inj_cap if args.inj_cap is not None else fault_cap
    use_fault = not args.no_fault and (args.controller == "ftc" or args.sim)
    if not args.no_fault and not use_fault:
        print("note: the stock controller can only be faulted in CrazySim; flying without the fault")
    ramp = args.fault_ramp if args.controller == "ftc" and not args.no_inject else 0.0
    if args.fault_ramp and not ramp:
        print("note: --fault-ramp needs our controller and our own fault injection; applying the fault at once")

    p = QuadParams(mass=mass)
    cfg = MPCConfig()
    mpc = PositionMPC(cfg)
    lo, hi = acc_limits(p)

    cflib.crtp.init_drivers()
    os.makedirs("logs", exist_ok=True)
    where = "sim" if args.sim else "flight"
    log_path = os.path.join("logs", time.strftime(f"{where}_{args.controller}_%Y%m%d_%H%M%S.csv"))
    state, lock = {}, threading.Lock()
    keys = KeyReader()
    rows, outcome, t_fault = [], "stopped", None
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache="./cache")) as scf, open(log_path, "w", newline="") as fh:
        cf = scf.cf
        try:
            if not args.sim:
                deck = find_position_deck(cf)
                if deck is None:
                    print("ABORT before take-off: no position deck found (Flow deck v2, Lighthouse or Loco)")
                    return
                print(f"position from the {deck} deck")
                set_param(cf, "stabilizer.estimator", "2")          # Kalman, fuses the deck
            if args.controller == "ftc":
                for name, val in model.items():
                    set_param(cf, f"ftc.{name}", str(val))
                if not args.sim and args.mass:
                    set_param(cf, "ftc.mass", str(args.mass))
                for name, val in (("ftc.faultMotor", "0"), ("ftc.injMotor", "0"), ("ftc.faultCap", str(fault_cap)),
                                  ("ftc.injCap", str(inj_cap))):
                    set_param(cf, name, val)
                controller_id = int(cf.param.get_value("ftc.controllerId"))
                print(f"ftc: controller id {controller_id}, mass {float(cf.param.get_value('ftc.mass')) * 1000:.1f} g, "
                      f"fMax {float(cf.param.get_value('ftc.fMax')):.3f} N, tauMotor {float(cf.param.get_value('ftc.tauMotor')):.3f} s")
            else:
                controller_id = STOCK_CONTROLLER_ID[args.controller]
            for item in args.set:
                name, value = item.split("=", 1)
                set_param(cf, name.strip(), value.strip())
                print(f"set {name.strip()} = {value.strip()}")
            if args.sim:
                set_param(cf, "fault.motor", "0")
                set_param(cf, "fault.cap", str(inj_cap))
            set_param(cf, "stabilizer.controller", str(controller_id))
            time.sleep(1.0)
            cf.param.set_value("kalman.resetEstimation", "1")   # the firmware clears it itself
            time.sleep(0.1)
            cf.param.set_value("kalman.resetEstimation", "0")
            time.sleep(2.0)
            add_logs(cf, state, lock, args.controller == "ftc")
            time.sleep(0.5)
            with lock:
                start = np.array([state.get("stateEstimate.x", 0.0), state.get("stateEstimate.y", 0.0), 0.0])
            waypoints, stop = path_waypoints(args.path, start, args.alt)
            # with a ramp the drone holds position while the limit comes down, then settles as usual
            mission = Mission(start, takeoff_alt=args.alt, settle=args.fault_settle + ramp,
                              fault_land_speed=args.fault_land_speed, waypoints=waypoints, waypoint_hold=stop)
            mission.max_drift = args.max_drift

            arming = cf.supervisor if hasattr(cf, "supervisor") else cf.platform   # newer cflib: supervisor
            arming.send_arming_request(True)
            time.sleep(0.5)

            writer = csv.writer(fh)
            writer.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "rx", "ry", "rz", "phase", "roll", "pitch",
                             "yaw", "gyro_z", "f1", "f2", "f3", "f4", "mode", "fault_injected", "fault_notified"])
            t0 = time.time()
            injected = notified = decision_shown = False
            rpm_now, ramp_done, t_ramp_sent = (1.0 if ramp else args.fault_rpm), not ramp, -1.0
            t_max = mission.t_end + 15.0 + ramp
            print(f"flying {args.controller}, {args.path} ({'CrazySim ' + args.model if args.sim else 'real drone'}): "
                  "f = fault now, q = KILL")
            while True:
                t = time.time() - t0
                k = keys.get()
                if k == "q":
                    outcome = "KILLED with q"
                    break
                with lock:
                    s = dict(state)
                pos = np.array([s.get("stateEstimate.x", 0), s.get("stateEstimate.y", 0), s.get("stateEstimate.z", 0)])
                vel = np.array([s.get("stateEstimate.vx", 0), s.get("stateEstimate.vy", 0), s.get("stateEstimate.vz", 0)])
                tilt = tilt_deg(s.get("stateEstimate.roll", 0), s.get("stateEstimate.pitch", 0))

                if t > mission.waypoint_times[0] + 1.0 and mission.fault_t is None and max(r[1] for r in rows) < 0.15:
                    outcome = "DID NOT TAKE OFF (not armed, or no thrust): motors cut"
                    break
                if tilt > KILL_TILT_DEG:
                    outcome = f"FLIPPED (tilt {tilt:.0f} deg): motors cut"
                    break

                if use_fault and t_fault is None:
                    auto = (not args.fault_key) and t >= mission.waypoint_times[args.fault_waypoint] + 0.5
                    if auto or k == "f":
                        t_fault = t
                if t_fault is not None and not injected and not args.no_inject:
                    # in flight: never block or raise on a missed confirmation (that would cut the motors)
                    if args.controller == "ftc":
                        if ramp:                              # start the ramp from full thrust
                            cf.param.set_value("ftc.injCap", "1.0")
                            cf.param.set_value("ftc.faultCap", "1.0")
                        cf.param.set_value("ftc.injMotor", str(args.fault_motor))
                    else:
                        cf.param.set_value("fault.motor", str(args.fault_motor))
                    injected = True
                    if ramp:
                        print(f"FAULT: motor {args.fault_motor} ramping from 100% to {args.fault_rpm:.0%} RPM "
                              f"over {ramp:.1f} s at t={t:.2f}s (holding position)")
                    else:
                        print(f"FAULT: motor {args.fault_motor} limited to {args.fault_rpm:.0%} RPM ({inj_cap:.0%} thrust) at t={t:.2f}s")
                if t_fault is not None and not notified and t >= t_fault + args.notify_delay:
                    if args.controller == "ftc":
                        cf.param.set_value("ftc.faultMotor", str(args.fault_motor))
                        print("controller told: dropping yaw")
                    mission.notify_fault(t, pos)
                    lo, hi = acc_limits(p, args.fault_motor, rpm_now ** 2)
                    notified = True
                if notified and not ramp_done and mission.decision != "land":
                    # lower the limit step by step (RPM linear in time); the applied limit and the one the
                    # controller and the MPC are told move together, every 0.1 s
                    frac = min((t - t_fault) / ramp, 1.0)
                    rpm_now = 1.0 - frac * (1.0 - args.fault_rpm)
                    if t - t_ramp_sent >= 0.1 or frac >= 1.0:
                        cap_now = rpm_now ** 2
                        cf.param.set_value("ftc.injCap", f"{cap_now * inj_cap / fault_cap if fault_cap else cap_now:.4f}")
                        cf.param.set_value("ftc.faultCap", f"{cap_now:.4f}")
                        lo, hi = acc_limits(p, args.fault_motor, cap_now)
                        t_ramp_sent = t
                    if frac >= 1.0:
                        ramp_done = True
                        print(f"ramp done: motor {args.fault_motor} at {args.fault_rpm:.0%} RPM, t={t:.2f}s")

                mission.observe(t, pos, tilt)                 # after the fault: continue or land?
                if mission.decision and not decision_shown:
                    h = mission.health
                    print(f"health check {'PASS' if h['ok'] else 'FAIL'} (height err {h['err_z']:.2f} m, "
                          f"position err {h['err_xy']:.2f} m, tilt {h['tilt']:.0f} deg): "
                          f"{'continuing the mission at reduced speed' if h['ok'] else 'landing where it is'}")
                    if not ramp_done:
                        print(f"    (stopped the ramp at {rpm_now:.0%} RPM: it could not hold height below that)")
                    decision_shown = True
                if mission.drift_abort and decision_shown != "drift":
                    print(f"drifted more than {mission.max_drift:.2f} m off the route: landing where it is")
                    decision_shown = "drift"
                ref, phase = mission.ref_traj(t, cfg.horizon, cfg.dt)
                if args.controller == "ftc":
                    # MPC plan within the (post-fault) limits: next state + acceleration feed-forward
                    acc, p1, v1 = mpc.solve(pos, vel, ref, lo, hi)
                else:
                    # The stock controllers ignore acceleration feed-forward, and the MPC's next state is
                    # almost where the drone already is, so they would never take off: give them the
                    # mission trajectory itself (position and velocity), as the stock firmware expects.
                    p1, v1, acc = ref[1], (ref[2] - ref[0]) / (2 * cfg.dt), np.zeros(3)
                cf.commander.send_full_state_setpoint(p1, v1, acc, [0, 0, 0, 1], 0, 0, 0)

                writer.writerow([f"{t:.3f}", *pos, *vel, *ref[0], phase,
                                 s.get("stateEstimate.roll", 0), s.get("stateEstimate.pitch", 0),
                                 s.get("stateEstimate.yaw", 0), s.get("gyro.z", 0),
                                 s.get("ftc.f1", 0), s.get("ftc.f2", 0), s.get("ftc.f3", 0), s.get("ftc.f4", 0),
                                 s.get("ftc.mode", 0), int(injected), int(notified)])
                rows.append((t, pos[2], vel[2], tilt, s.get("gyro.z", 0)))
                if phase in ("land", "fault_land") and pos[2] < LANDED_Z:
                    outcome = {"land": ("finished the mission after the fault and landed" if mission.decision
                                        else "finished the mission and landed"),
                               "fault_land": "landed after the fault"}[phase]
                    break
                if t > t_max:
                    outcome = "timeout: motors cut"
                    break
                time.sleep(max(0.0, cfg.dt - ((time.time() - t0) - t)))
        except KeyboardInterrupt:
            outcome = "KILLED with Ctrl+C"
        finally:
            cf.commander.send_stop_setpoint()
            cf.commander.send_notify_setpoint_stop()
            if args.controller == "ftc":                # best effort: no waiting while shutting down
                cf.param.set_value("ftc.injMotor", "0")
                cf.param.set_value("ftc.faultMotor", "0")
            if args.sim:
                cf.param.set_value("fault.motor", "0")
            keys.close()
    summary(rows, outcome, t_fault)
    print(f"log saved to {log_path}")


if __name__ == "__main__":
    main()
