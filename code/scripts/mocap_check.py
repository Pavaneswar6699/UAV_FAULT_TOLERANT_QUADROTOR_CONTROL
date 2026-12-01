"""Check the mocap stream before flying: prints where the drone is and which way it points.

    python scripts/mocap_check.py --mocap-type vrpn --mocap-host <Motive PC IP>
    python scripts/mocap_check.py --mocap-type optitrack --mocap-host <Motive PC IP>

Hold the drone level and move it by hand. Correct (Z up) means:
  - lift it    -> z grows
  - level      -> "body up" is close to (0, 0, 1)
  - "front" is the direction of the drone's front arm pair (x axis of the rigid body)
If lifting changes y instead of z (and "body up" is (0, 1, 0)), the stream is Y up: run again
with --mocap-y-up and then fly with --mocap-y-up as well. Ctrl+C to stop.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from hw_fly_mission import y_up_to_z_up  # noqa: E402


def rotate(q, v):
    """Rotate vector v by the unit quaternion q = (x, y, z, w)."""
    u, w = np.array(q[:3]), q[3]
    return 2 * np.dot(u, v) * u + (w * w - np.dot(u, u)) * np.array(v) + 2 * w * np.cross(u, v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mocap-type", default="vrpn", help="vrpn, optitrack, ...")
    ap.add_argument("--mocap-host", required=True, help="IP of the mocap PC")
    ap.add_argument("--body", default="cf", help="rigid-body name in Motive")
    ap.add_argument("--mocap-y-up", action="store_true", help="convert a Y-up stream to Z up")
    args = ap.parse_args()

    import motioncapture
    print(f"connecting to {args.mocap_type} at {args.mocap_host} ...", flush=True)
    mc = motioncapture.connect(args.mocap_type, {"hostname": args.mocap_host})
    frames, t_last, t0, seen = 0, 0.0, time.time(), set()
    while True:
        mc.waitForNextFrame()
        frames += 1
        bodies = mc.rigidBodies
        seen |= set(bodies.keys())
        if time.time() - t_last < 0.2:
            continue
        t_last = time.time()
        obj = bodies.get(args.body)
        if obj is None:
            print(f"no rigid body '{args.body}' yet; bodies seen: {sorted(seen) or 'none'}")
            continue
        p = obj.position
        q = (obj.rotation.x, obj.rotation.y, obj.rotation.z, obj.rotation.w)
        if args.mocap_y_up:
            p, q = y_up_to_z_up(p, q)
        up, front = rotate(q, [0, 0, 1]), rotate(q, [1, 0, 0])
        rate = frames / (time.time() - t0)
        print(f"pos x={p[0]:+.3f} y={p[1]:+.3f} z={p[2]:+.3f} m | body up ({up[0]:+.2f},{up[1]:+.2f},"
              f"{up[2]:+.2f}) | front ({front[0]:+.2f},{front[1]:+.2f},{front[2]:+.2f}) | {rate:.0f} Hz")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
