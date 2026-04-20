"""Task 3 sanity: connect to AirSim SimpleFlight and perform takeoff -> forward -> land.

Run AFTER pressing Play in UE Editor. Expects AirSim API on 127.0.0.1:41451.
"""
import sys
import time

import cosysairsim as airsim


def main() -> int:
    print("[1/7] connecting to AirSim on 127.0.0.1:41451 ...")
    client = airsim.MultirotorClient()
    try:
        client.confirmConnection()
    except Exception as e:
        print(f"  FAILED: {e}")
        print("  hint: Play must be active in UE Editor with SimpleFlight vehicle.")
        return 1
    print("  ok")

    print("[2/7] enableApiControl(True) ...")
    client.enableApiControl(True)
    print("  ok")

    print("[3/7] armDisarm(True) ...")
    client.armDisarm(True)
    print("  ok")

    print("[4/7] takeoffAsync ...")
    client.takeoffAsync(timeout_sec=10).join()
    state = client.getMultirotorState()
    p = state.kinematics_estimated.position
    print(f"  pose after takeoff: x={p.x_val:.2f} y={p.y_val:.2f} z={p.z_val:.2f}")

    print("[5/7] moveByVelocity(1 m/s forward, 3s) ...")
    client.moveByVelocityAsync(1.0, 0.0, 0.0, 3.0).join()
    state = client.getMultirotorState()
    p = state.kinematics_estimated.position
    print(f"  pose after move:    x={p.x_val:.2f} y={p.y_val:.2f} z={p.z_val:.2f}")

    print("[6/7] landAsync ...")
    client.landAsync(timeout_sec=15).join()
    print("  ok")

    print("[7/7] armDisarm(False) + releaseApiControl ...")
    client.armDisarm(False)
    client.enableApiControl(False)
    print("  ok")

    print("\nSMOKE TEST PASSED")
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.exit(main())
