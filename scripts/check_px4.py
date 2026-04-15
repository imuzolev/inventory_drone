#!/usr/bin/env python3
"""Check PX4 status: vehicle_status, failsafe_flags, vehicle_local_position.
Used for diagnosing why ARM/OFFBOARD fails."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleStatus, FailsafeFlags, VehicleLocalPosition, EstimatorStatusFlags


class Check(Node):
    def __init__(self):
        super().__init__("check_px4")
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=5)
        self.vs = None
        self.ff = None
        self.lp = None
        self.es = None
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v2", self._vs, q)
        self.create_subscription(FailsafeFlags, "/fmu/out/failsafe_flags", self._ff, q)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self._lp, q)
        self.create_subscription(EstimatorStatusFlags, "/fmu/out/estimator_status_flags", self._es, q)

    def _vs(self, m):
        self.vs = m

    def _ff(self, m):
        self.ff = m

    def _lp(self, m):
        self.lp = m

    def _es(self, m):
        self.es = m


def main():
    rclpy.init()
    n = Check()
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.vs and n.ff and n.lp and n.es:
            break

    if n.vs:
        ARMING = {0: "INIT", 1: "STANDBY", 2: "ARMED", 3: "STANDBY_ERROR",
                  4: "SHUTDOWN", 5: "IN_AIR_RESTORE"}
        NAV = {0:"MANUAL",1:"ALTCTL",2:"POSCTL",3:"AUTO_MISSION",4:"AUTO_LOITER",
               5:"AUTO_RTL",10:"ACRO",12:"DESCEND",13:"TERMINATION",14:"OFFBOARD",
               15:"STAB",17:"AUTO_TAKEOFF",18:"AUTO_LAND",19:"AUTO_FOLLOW_TARGET",
               20:"AUTO_PRECLAND",21:"ORBIT",22:"AUTO_VTOL_TAKEOFF"}
        print(f"VehicleStatus: arming={n.vs.arming_state}({ARMING.get(n.vs.arming_state,'?')}) "
              f"nav={n.vs.nav_state}({NAV.get(n.vs.nav_state,'?')}) "
              f"failsafe={n.vs.failsafe} pre_flight_checks_pass={n.vs.pre_flight_checks_pass}")
    else:
        print("VehicleStatus: NOT RECEIVED")

    if n.ff:
        flags = []
        for attr in ['mode_req_angular_velocity','mode_req_attitude','mode_req_local_alt',
                     'mode_req_local_position','mode_req_local_position_relaxed',
                     'mode_req_global_position','mode_req_mission','mode_req_offboard_signal',
                     'mode_req_home_position','mode_req_prevent_arming','mode_req_manual_control',
                     'angular_velocity_invalid','attitude_invalid','local_altitude_invalid',
                     'local_position_invalid','local_position_invalid_relaxed','local_velocity_invalid',
                     'global_position_invalid','auto_mission_missing','offboard_control_signal_lost',
                     'home_position_invalid','manual_control_signal_lost','battery_unhealthy',
                     'battery_low_remaining_time','primary_geofence_breached','battery_warning']:
            try:
                v = getattr(n.ff, attr, None)
                if v is not None and (isinstance(v, bool) and v) or (isinstance(v, int) and v):
                    flags.append(f"{attr}={v}")
            except Exception:
                pass
        print(f"FailsafeFlags ({len(flags)} set):")
        for f in flags:
            print(f"  {f}")
    else:
        print("FailsafeFlags: NOT RECEIVED")

    if n.lp:
        print(f"LocalPos: xy_valid={n.lp.xy_valid} z_valid={n.lp.z_valid} "
              f"v_xy_valid={n.lp.v_xy_valid} v_z_valid={n.lp.v_z_valid} "
              f"x={n.lp.x:.2f} y={n.lp.y:.2f} z={n.lp.z:.2f}")
        print(f"  ref_lat={n.lp.ref_lat:.6f} ref_lon={n.lp.ref_lon:.6f} ref_alt={n.lp.ref_alt:.2f}")
    else:
        print("LocalPosition: NOT RECEIVED")

    if n.es:
        es_flags = [a for a in dir(n.es) if not a.startswith('_') and 'control' in a.lower() or 'fault' in a.lower()]
        print(f"EstimatorFlags: gps={getattr(n.es,'cs_gps',None)} "
              f"baro={getattr(n.es,'cs_baro_hgt',None)} "
              f"mag={getattr(n.es,'cs_mag_hdg',None)} "
              f"opt_flow={getattr(n.es,'cs_opt_flow',None)} "
              f"ev_pos={getattr(n.es,'cs_ev_pos',None)} "
              f"ev_yaw={getattr(n.es,'cs_ev_yaw',None)} "
              f"in_air={getattr(n.es,'cs_in_air',None)}")
    else:
        print("EstimatorFlags: NOT RECEIVED")

    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
