# Team LUGER – Project 6: Fault-tolerant control on the Crazyflie 2.1

One motor is limited to 50% RPM mid-mission (about 25% thrust). Our controller is told which
motor and **drops yaw** (the weak motor's diagonal partner slows to match it, so the drone stays
level while spinning). It then holds position for 2 s and checks its health: if it holds height
(10 cm), position (30 cm) and tilt (20°) it **continues** the remaining waypoints at half speed,
otherwise it **lands** where it is (`ftqc/mission.py`; it lands at once if it sinks during the hold). MPC (laptop) plans the path; INDI (drone)
controls the attitude.

```
laptop (Python)                                   Crazyflie (C, firmware app)
mission -> MPC (thrust limits) --radio-->  position tracking -> tilt control -> INDI rate loop
mocap -> extpos ---------------radio-->      -> fault-aware mixer (drops yaw) -> 4 motor forces
```

| Folder | What it is |
|---|---|
| `ftqc/` | Python: parameters, mixer, controller (twin of the C code), MPC, mission, simulator |
| `scripts/run_sim.py` | Simulates healthy / PID baseline with fault / our controller with fault |
| `scripts/hw_calibrate_motor.py` | Bench tool: tachometer readings -> command for 50% RPM |
| `scripts/hw_fly_mission.py` | Real flight: mocap bridge, MPC loop, fault trigger, CSV log |
| `scripts/plot_log.py` | Plots a real-flight log |
| `firmware/app_ftc/` | Crazyflie out-of-tree controller app (`stabilizer.controller = 6`) |
| `firmware/test_host/` | PC test for the C controller core |

## 1. Simulation (any laptop, start here)

```bash
cd code
python -m pip install numpy scipy matplotlib
python scripts/run_sim.py                     # results/*.png, *.csv, summary.json
python scripts/run_sim.py --notify-delay 0.1  # fault notification arrives 100 ms late
python scripts/run_sim.py --mass 0.029        # use your measured mass (kg)
python -m unittest discover -s tests -v       # tests
```

Expected (32 g): `baseline` lands, `pid` flips, `ftc` stays within ~3° tilt while spinning
~25 rad/s and lands upright at ~0.65 m/s.

**Margin warning:** with stock motors (0.12 N each), after the fault the drone has at most 0.30 N,
less than the weight of a 32 g drone (0.31 N), so it sinks whatever the controller does; the
controller keeps it level on the way down. Every gram counts: at 43 g (large markers on a plate)
it falls at ~1.75 m/s. Use flat retroreflective tape dots as markers and weigh the drone.

**Mass must match in two places.** After weighing (markers on), set `QuadParams.mass` in
`ftqc/params.py` (kg) and `CONFIG_MODIFIED_CF_MASS` in `firmware/app_ftc/app-config` (milligrams),
then rebuild the firmware. `tests/test_firmware_config.py` fails if they disagree. You can check
the value on the drone (`ftc.mass` in cfclient) or override it per flight with `--mass`.

`tests/test_c_matches_python.py` (needs gcc) checks that the C controller that flies computes the
same motor forces as the Python one the simulations use.

### CrazySim: rehearse the exact flight code on the real firmware

CrazySim (set up with `sim/LINUX_SETUP.md`) runs the Crazyflie firmware with *this* controller app,
and `hw_fly_mission.py --sim` flies it with the same MPC, mission, fault logic and safety checks as
the real flight. One-time build of the app into CrazySim (after applying `sim/crazysim/*.patch`):

```bash
cd ~/CrazySim/crazyflie-firmware && mkdir -p sitl_make/build_ftc && cd sitl_make/build_ftc
cmake -DOOT_CONTROLLER=ftc .. && make -j8 cf2      # rerun make after changing firmware/app_ftc
```
Each run: terminal 1 starts the simulator, terminal 2 flies; restart the simulator before every run.
```bash
# terminal 1 (model cf2x_L250 = Crazyflie 2.1 with legacy propellers)
cd ~/CrazySim/crazyflie-firmware
CF2_BUILD=build_ftc bash tools/crazyflie-simulation/simulator_files/mujoco/launch/sitl_singleagent.sh -m cf2x_L250 -x 0 -y 0 --yaw-drag 2e-5
# terminal 2 (from code/, with ~/cfenv active)
python scripts/hw_fly_mission.py --sim --model cf2x_L250 --controller ftc --no-fault   # healthy mission
python scripts/hw_fly_mission.py --sim --model cf2x_L250 --controller ftc              # fault on M1 at waypoint 2
python scripts/hw_fly_mission.py --sim --model cf2x_L250 --controller pid              # stock PID, same fault
```
Results (2026-11-29, `cf2x_L250`, motor time constant 0.145 s):

| Run | Ours | Stock PID |
|---|---|---|
| healthy mission | finishes, max tilt 8° | finishes, max tilt 3.5° |
| **50% RPM fault** (`--fault-rpm 0.5`, the brief) | health check fails (sinking) → **lands upright: tilt 12°, 0.68 m/s** | crashes at 2.5 m/s |
| 70% RPM fault (`--fault-rpm 0.7`) | health check passes → **finishes the rectangle**, lands at 0.15 m/s | crashes at 1.4 m/s |
| 50% fault, 28 g drone | holds height but drifts 0.5 m while spinning → check fails → lands at 0.37 m/s | |
| 50% fault, told 0.1 s late | crashes at 2.2 m/s (0.3 s late: flips) | |

At 50% RPM a 32 g drone has less thrust than weight (0.30 N vs 0.31 N), so it sinks however it is
controlled. Lighter than about 30 g it can hold its height; whether it can then also hold position
well enough to continue depends on how fast the real motors respond (yes in the Python model with
0.03 s motors, not with CrazySim's identified 0.145 s). A tilted spin axis (Mueller & D'Andrea's
relaxed hover) would add about 4% lift only if the drone spins faster than about 11 rad/s; not
implemented. `--fault-settle` and `--fault-land-speed` change the hold and descent after the fault.

Gains: `kAtt 4`, `kRate 20` in healthy flight; `kAttFault 3`, `kRateFault 15` once the fault is
reported (the firmer gains let a wobble grow during a long spinning descent); spin lead
`leadScale 0.35`, `leadTime 0.05`. Tuned in CrazySim and checked in the Python model for motor time
constants 0.03-0.145 s and spin rates 8-25 rad/s (all cases land), because the real drone's motor
time constant is not measured yet. The earlier gains (`kAtt 8`, `kRate 25`) flip the drone in
healthy flight if its motors are as slow as CrazySim's.

C core test (needs gcc):
```bash
cd firmware/test_host
gcc -std=c99 -O2 -I../app_ftc/src test_ftc_core.c ../app_ftc/src/ftc_core.c -lm -o test_ftc_core
./test_ftc_core
```

## 2. Build and flash the firmware (Ubuntu or WSL)

```bash
sudo apt install git make gcc-arm-none-eabi python3-pip
git clone --recursive https://github.com/bitcraze/crazyflie-firmware.git ~/crazyflie-firmware
pip install cflib                                  # provides the radio flasher
cd code/firmware/app_ftc
make CRAZYFLIE_BASE=~/crazyflie-firmware -j8
# bootloader: with the drone off, hold the power button ~3 s until the blue LEDs blink
make CRAZYFLIE_BASE=~/crazyflie-firmware cload
```

**On Windows with WSL:** `make` breaks on paths with spaces, and WSL can't see the Crazyradio.
Copy the app into WSL, build there, then flash from Windows PowerShell:

```bash
# in WSL (Ubuntu)
cp -r "/mnt/c/Users/Venkata Shashank/OneDrive/Documents/SEM 5 courses/UAV/Project/code/firmware/app_ftc" ~/app_ftc
cd ~/app_ftc && make -j8
cp build/cf2.bin /mnt/c/Users/Public/cf2_ftc.bin
```
```powershell
# in Windows PowerShell (drone on, Crazyradio plugged in)
cfloader flash C:\Users\Public\cf2_ftc.bin stm32-fw -w radio://0/80/2M/E7E7E7E7E7
```

If your drone is a plain Crazyflie 2.1 with the original propellers (not 2.1+), add
`CONFIG_CRAZYFLIE_LEGACY_PROPELLERS=y` to `app-config` before building. cfclient shows the model.

Parameters (group `ftc`, editable from cfclient or with `hw_fly_mission.py --set ftc.NAME=VALUE`):
`controllerId` (read-only: the value for `stabilizer.controller`, 6 in 2026.08), `faultMotor` (fault
notification, 0..4), `faultCap` (0.25), `injMotor`/`injCap` (test-only emulated limit), gains
`kpXY kdXY kpZ kdZ kAtt kRate kAttFault kRateFault leadTime leadScale leadGainMax`, drone constants `mass armLen kTorque
ixx iyy izz tauMotor` and `fMax` (read-only on the drone: it must stay THRUST_MAX). Drone constants
are read while the motors are off. Logs: `ftc.f1..f4`, `ftc.thrust`, `ftc.mode`.

## 3. Bench calibration of the 50% RPM limit (props on, drone clamped down)

```bash
python -m pip install cflib
python scripts/hw_calibrate_motor.py --motor 1
```

Type the tachometer reading at each step. Then do a tethered hover with `ftc.injMotor=1` and
adjust `ftc.injCap` until the tachometer shows 50% of max RPM on that motor.

## 4. Real flights (with the lab motion capture)

1. In the mocap software, create a rigid body named `cf` from 3–4 markers in an **uneven**
   pattern, with x pointing to the drone's front.
2. `python -m pip install -r requirements.txt`
3. Pick how the pose reaches the laptop. **VRPN** (Motive: Settings → Streaming → VRPN, enable,
   port 3883; the rigid-body name is the tracker name) works on any Ubuntu with no ROS: the
   `motioncapture` library speaks VRPN directly, use `--mocap-type vrpn`. NatNet is
   `--mocap-type optitrack`. Check the stream by hand before flying:
   `python scripts/mocap_check.py --mocap-type vrpn --mocap-host <PC IP>`
   Lifting the drone must raise z, and level must read body up ≈ (0, 0, 1). If y rises instead,
   the stream is Y up: add `--mocap-y-up` to the check and to every flight command.
4. Healthy baseline with the stock controller (no custom firmware needed):
   `python scripts/hw_fly_mission.py --controller pid --no-fault --mocap-type vrpn --mocap-host <PC IP>`
5. Our controller, healthy: `python scripts/hw_fly_mission.py --controller ftc --no-fault ...`
6. Fault tests, **tethered and low first** (`--alt 0.3` lowers the mission). Start mild, then the brief:
   `python scripts/hw_fly_mission.py --controller ftc --fault-rpm 0.7 ...` (70% RPM, should land gently)
   `python scripts/hw_fly_mission.py --controller ftc --fault-rpm 0.5 ...` (50% RPM, the brief)
   If the bench calibration gives a different thrust cap for 50% RPM, pass it with `--inj-cap`.
7. Demo day: press `f` (or let the waypoint trigger it): the script applies the limit **and**
   notifies the controller in the same step. Avoid `--fault-key --no-inject` (the evaluator applies
   the limit and you press `f` when told) unless their system notifies at the same instant: in
   CrazySim a notification only 0.1 s late turns the safe landing into a 2.2 m/s crash.

Keys: `f` = trigger the fault, `q` or Ctrl+C = **kill motors**. Logs: `logs/flight_*.csv`,
plot with `python scripts/plot_log.py logs/flight_....csv`.

Safety built into the script: it does not take off until mocap frames of the rigid body arrive
(5 s timeout); if they stop for 0.3 s mid-flight the drone lands where it is, after 2 s the motors
are cut; motors are cut if the tilt passes 70° or if the drone has not taken off when it should
(e.g. not armed). The mocap reader runs in its own process, because the motioncapture library
blocks the whole Python interpreter while it waits for data. The stock controllers get the mission
trajectory as setpoints (they ignore the MPC's acceleration feed-forward and would not take off).

### Without motion capture (Flow deck)

Replace `--mocap-type ... --mocap-host ...` with `--no-mocap`, e.g.
`python scripts/hw_fly_mission.py --controller ftc --fault-rpm 0.5 --no-mocap --alt 0.5`.
The drone then uses its own estimate from a Flow deck v2 (or Lighthouse/Loco); the script will not
take off if no such deck is detected. Fly over a textured floor (plain glossy floors confuse the
flow sensor), keep the mission below about 1 m, and tether it for the fault tests. Two things
change: the logged position is the drone's own estimate (no independent ground truth, so drift
does not show in the log; film the flight or mark the floor), and the flow sensor has not been
tested while the drone spins at ~25 rad/s after the fault, so expect more drift than in CrazySim.

## Before the first real flight

- The flight scripts and firmware app are written against the current Bitcraze firmware and
  cflib, but have not been flown yet. Fly the healthy `ftc` mission before any fault test.
- Gains in `ftqc/params.py` and the firmware defaults are the CrazySim-tuned values (see above).
  Tune on the real drone with `--set ftc.kRate=... --set ftc.kAtt=...`, no reflashing needed.
- `ftc.tauMotor` defaults to 0.145 s, the identified value for a 2.1 with legacy propellers.
  Assuming slow motors is safe if the real ones are faster (Python model: lands for 0.03-0.145 s);
  assuming 0.03 s flips the drone in healthy flight if they are as slow as identified (CrazySim).
  If you measure it on the bench, pass `--set ftc.tauMotor=...`.
- Check the spin rate in the logs: the gyro saturates at 2000 deg/s (~35 rad/s); the simulation
  predicts ~24 rad/s.

## Future work

- **Emergency thrust reserve.** The firmware caps each motor at THRUST_MAX (0.12 N) so thrust stays
  consistent as the battery drains; on a full battery the motors can give more (about 0.15 N, to be
  measured). Unlocking that reserve once the fault is reported would restore enough lift to hold
  height at 50% RPM (Python model: 1.08-1.19x weight). It needs a firmware change below the app and a
  measured motor maximum. Continuing the mission then also needs motors fast enough to hold position
  while spinning (with 0.145 s motors the drone held height but wobbled into a hard landing).
- **Tilted spin axis** (Mueller & D'Andrea's relaxed hover): about 4% more lift, only if the drone
  spins faster than about 11 rad/s. Worth it only if the real spin rate turns out that high.
- **Learned residual controller (RL).** Keep the MPC + INDI controller and train a small network
  (about 2x64) with PPO that adds a bounded correction to its commands, so a bad policy cannot do
  much harm and the gain over the baseline is easy to measure. Steps: wrap `ftqc/sim.py` as a
  vectorised Gymnasium environment with the fault injected mid-flight; randomise mass, motor lag
  (0.03-0.145 s), maximum thrust, fault time and sensor noise every episode; check the policy in
  CrazySim without retraining; export it to C as a firmware app with a C-vs-Python test; fly it
  tethered with the correction scaled down at first. Use the real flight logs to check the
  simulator before training. The post-fault thrust margin is tiny, so the gap between simulation
  and the real drone is the main risk.
