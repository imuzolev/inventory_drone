"""Task 4 gate — 60s hover stability watchdog.

Assumes drone already airborne via PX4 `commander takeoff`. Polls AirSim API
every 1s, records (x, y, z, vx, vy, vz). Fails if:
  - disconnect / timeout
  - any NaN
  - altitude drift > 1.5m from initial average
Produces a compact pass/fail summary.
"""
from __future__ import annotations
import math
import sys
import time

import cosysairsim as airsim


def main() -> int:
    c = airsim.MultirotorClient()
    try:
        c.confirmConnection()
    except Exception as e:
        print(f"FAIL: connect: {e}")
        return 1

    samples = []
    t0 = time.time()
    for i in range(60):
        try:
            s = c.getMultirotorState()
        except Exception as e:
            print(f"FAIL@{i}s: rpc: {e}")
            return 1
        p = s.kinematics_estimated.position
        v = s.kinematics_estimated.linear_velocity
        if any(math.isnan(x) for x in (p.x_val, p.y_val, p.z_val,
                                        v.x_val, v.y_val, v.z_val)):
            print(f"FAIL@{i}s: NaN in state")
            return 1
        samples.append((p.x_val, p.y_val, p.z_val, v.x_val, v.y_val, v.z_val))
        if i % 10 == 0:
            print(f"  t={i:2d}s  x={p.x_val:+.2f} y={p.y_val:+.2f} "
                  f"z={p.z_val:+.2f}  |v|={math.sqrt(v.x_val**2 + v.y_val**2 + v.z_val**2):.3f}")
        time.sleep(1)

    zs = [s[2] for s in samples]
    z_mean = sum(zs) / len(zs)
    z_drift = max(zs) - min(zs)
    vmags = [math.sqrt(s[3]**2 + s[4]**2 + s[5]**2) for s in samples]
    vmax = max(vmags)
    elapsed = time.time() - t0

    print(f"\n=== 60s hover summary ===")
    print(f"samples      : {len(samples)} in {elapsed:.1f}s")
    print(f"z mean       : {z_mean:+.2f} m (NED, negative = up)")
    print(f"z drift      : {z_drift:.3f} m  (budget 1.5)")
    print(f"|v| max      : {vmax:.3f} m/s")

    if z_drift > 1.5:
        print("FAIL: altitude drift > 1.5 m")
        return 1
    if vmax > 1.0:
        print("FAIL: velocity spike > 1.0 m/s (unexpected in hover)")
        return 1

    print("\nTASK 4 WATCHDOG PASSED")
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.exit(main())
