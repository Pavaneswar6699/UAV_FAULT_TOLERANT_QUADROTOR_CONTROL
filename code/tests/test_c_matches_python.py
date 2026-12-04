"""The C controller that flies (firmware/app_ftc/src/ftc_core.c) must compute the same motor forces as
its Python twin (ftqc/controller.py), which all the simulations use. Needs gcc; skipped without it.

A simulated flight is driven by the Python controller; at every step the C controller gets the same
measurements and setpoints, and both outputs are compared (healthy, then after the fault message)."""
import ctypes
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ftqc.controller import FTController  # noqa: E402
from ftqc.params import Gains, QuadParams  # noqa: E402
from ftqc.sim import QuadSim  # noqa: E402

SRC = os.path.join(os.path.dirname(__file__), "..", "firmware", "app_ftc", "src")
SHIM = r"""
#include <stdlib.h>
#include "ftc_core.h"
void *shim_new(const ftcPlant_t *p, const ftcGains_t *g) { ftcState_t *s = malloc(sizeof *s); ftcInit(s, p, g); return s; }
void shim_fault(void *s, int motor, float cap) { ((ftcState_t *)s)->faultMotor = motor; ((ftcState_t *)s)->faultCap = cap; }
void shim_step(void *s, const ftcMeas_t *m, const ftcSetpoint_t *sp, float f[4]) { ftcStep((ftcState_t *)s, m, sp, f); }
"""


def floats(*names_sizes):
    return [(n, ctypes.c_float * k) if k > 1 else (n, ctypes.c_float) for n, k in names_sizes]


class Plant(ctypes.Structure):
    _fields_ = floats(("mass", 1), ("arm", 1), ("fMax", 1), ("kTorque", 1), ("J", 3), ("tauMotor", 1))


class GainsC(ctypes.Structure):
    _fields_ = floats(("kpXY", 1), ("kdXY", 1), ("kpZ", 1), ("kdZ", 1), ("tiltMax", 1), ("kAtt", 1), ("kYaw", 1),
                      ("kRate", 1), ("lpfHz", 1), ("dt", 1), ("leadTime", 1), ("leadScale", 1), ("kAttFault", 1),
                      ("kRateFault", 1), ("leadGainMax", 1), ("yawDamp", 1))


class Meas(ctypes.Structure):
    _fields_ = [("pos", ctypes.c_float * 3), ("vel", ctypes.c_float * 3),
                ("R", (ctypes.c_float * 3) * 3), ("gyro", ctypes.c_float * 3)]


class Setpoint(ctypes.Structure):
    _fields_ = floats(("pos", 3), ("vel", 3), ("acc", 3), ("yaw", 1))


def arr(ctype, values):
    return ctype(*[float(v) for v in values])


@unittest.skipUnless(shutil.which("gcc"), "needs gcc")
class TestCMatchesPython(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        shim = os.path.join(cls.tmp, "shim.c")
        with open(shim, "w") as fh:
            fh.write(SHIM)
        lib = os.path.join(cls.tmp, "libftc.so")
        subprocess.run(["gcc", "-std=c99", "-O2", "-shared", "-fPIC", "-I", SRC, shim,
                        os.path.join(SRC, "ftc_core.c"), "-lm", "-o", lib], check=True)
        cls.lib = ctypes.CDLL(lib)
        cls.lib.shim_new.restype = ctypes.c_void_p
        cls.lib.shim_new.argtypes = [ctypes.POINTER(Plant), ctypes.POINTER(GainsC)]
        cls.lib.shim_fault.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_float]
        cls.lib.shim_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(Meas), ctypes.POINTER(Setpoint),
                                      ctypes.c_float * 4]

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def fly_both(self, p, steps=3000, fault_step=1000):
        g = Gains()
        py = FTController(p, g, "ftc")
        plant = Plant(p.mass, p.arm, p.f_max, p.k_torque, arr(ctypes.c_float * 3, np.diag(p.inertia)), p.tau_motor)
        gains = GainsC(g.kp_xy, g.kd_xy, g.kp_z, g.kd_z, g.tilt_max, g.k_att, g.k_yaw, g.k_rate, g.lpf_hz, g.dt,
                       g.lead_time, g.lead_scale, g.k_att_fault, g.k_rate_fault, 1.0, g.yaw_damp)
        c = self.lib.shim_new(ctypes.byref(plant), ctypes.byref(gains))
        sim = QuadSim(p, pos=[0.0, 0.0, 0.6], dt=g.dt, seed=1)
        worst, f_py = 0.0, sim.f.copy()
        for k in range(steps):
            if k == fault_step:
                sim.inj_motor = 1
                py.notify_fault(1, 0.25)
                self.lib.shim_fault(c, 1, 0.25)
            t = k * g.dt
            sp_pos = np.array([0.3 * np.sin(0.5 * t), 0.2 * np.sin(0.3 * t), 0.6])   # keeps every term busy
            sp_vel = np.array([0.15 * np.cos(0.5 * t), 0.06 * np.cos(0.3 * t), 0.0])
            sp_acc = np.array([-0.075 * np.sin(0.5 * t), -0.018 * np.sin(0.3 * t), 0.0])
            gyro = sim.gyro()
            f_py = py.step(sim.pos, sim.vel, sim.R, gyro, sp_pos, sp_vel, sp_acc, 0.0)
            meas = Meas(arr(ctypes.c_float * 3, sim.pos), arr(ctypes.c_float * 3, sim.vel),
                        ((ctypes.c_float * 3) * 3)(*[arr(ctypes.c_float * 3, row) for row in sim.R]),
                        arr(ctypes.c_float * 3, gyro))
            sp = Setpoint(arr(ctypes.c_float * 3, sp_pos), arr(ctypes.c_float * 3, sp_vel),
                          arr(ctypes.c_float * 3, sp_acc), 0.0)
            f_c = (ctypes.c_float * 4)()
            self.lib.shim_step(c, ctypes.byref(meas), ctypes.byref(sp), f_c)
            worst = max(worst, float(np.max(np.abs(np.array(f_c[:]) - f_py))))
            sim.step(f_py)
        return worst, sim

    def test_same_forces_healthy_and_after_fault_fast_motors(self):
        # 28 g: light enough to hold its height after the fault, so the flight stays airborne
        worst, sim = self.fly_both(QuadParams(mass=0.028))
        self.assertGreater(sim.pos[2], 0.2, "the flight itself should not have crashed")
        self.assertLess(worst, 2e-4, f"C and Python forces differ by up to {worst:.2e} N")

    def test_same_forces_with_slow_motors(self):
        worst, _ = self.fly_both(QuadParams(mass=0.0319, tau_motor=0.145, k_torque=0.00735086))
        self.assertLess(worst, 2e-4, f"C and Python forces differ by up to {worst:.2e} N")


if __name__ == "__main__":
    unittest.main()
