"""Local-only regression. Requires pyulog and NumPy. Keep inputs and outputs outside Git.

    c++ -std=c++20 -Iws/src/clover_core/src replay.cpp -o <local-executable>
    python -B replay_ulog.py <incident.ulg> <evidence.zip> <local-executable>

The archive may also be an extracted directory containing correlation/*.tsv.
Only derived position fields go to the local C++ guard on stdin. The ULog did
not capture MAVLink ODOMETRY, ROS range or transport latency. Do not invent
range data, infer actual launch readiness, or claim a closed-loop flight test.
"""

import argparse
import csv
from pathlib import Path
import subprocess
from zipfile import ZipFile

import numpy as np
from pyulog import ULog


def require(condition, message):
    if not condition:
        raise ValueError(message)


def table(source, name):
    member = f"correlation/{name}.tsv"
    if source.is_dir():
        data = (source / member).read_bytes()
    else:
        with ZipFile(source) as archive:
            data = archive.read(member)
    return list(csv.DictReader(data.decode("utf-8-sig").splitlines(), delimiter="\t"))


def controls(source):
    summary = {row["log"]: row for row in table(source, "summary")}
    events = table(source, "resets")
    for row in events:
        number = row["log"]
        left, switch, right = (float(row[k]) for k in ("before_s", "source_switch_s", "after_s"))
        require(left < switch <= right and row["ev_height"] == "0", "Unmatched height switch")
        require(int(row["counter_after"]) == (int(row["counter_before"]) + 1) % 256,
                "Unexpected reset sequence")
        if number == "9":
            continue
        require(row["mode"] == "STABILIZED", "Unexpected control mode")
        posctl = summary[number]["first_posctl_s"]
        lag = float(posctl) - right if posctl else None
        require(lag is None or lag > 0, "Manual control switched to POSCTL before Z reset")
        gap = f"POSCTL {lag:.6f} s later" if lag is not None else "no POSCTL"
        print(f"Table #{number} STABILIZED {row['old_source']}->{row['new_source']} "
              f"delta_z={row['delta_z_m']} m NED, {gap}. No vz or epv in table.")
    require(any(r["log"] == "7" and summary["7"]["first_posctl_s"] for r in events),
            "Missing manual control #7")
    return [row for row in events if row["log"] == "9"]


def changes(values):
    return np.flatnonzero(values[1:] != values[:-1]) + 1


def replay(executable, pos):
    # PX4 1.13.3 EKF2.cpp PublishOdometry sums these five counters in
    # single-estimator mode. heading_reset_counter uses the quaternion reset.
    counters = ("heading", "vxy", "vz", "xy", "z")
    stamps = pos["timestamp_sample"].astype(np.int64)
    require(np.all(np.diff(stamps) > 0), "Nonmonotonic PX4 samples")
    require(all(pos[k].all() for k in ("xy_valid", "v_xy_valid", "z_valid", "v_z_valid")),
            "Invalid local position or velocity")
    aggregate = [sum(int(pos[k + "_reset_counter"][i]) for k in counters) % 256
                 for i in range(len(stamps))]
    up, speed = -pos["z"].astype(float), -pos["vz"].astype(float)
    variance = pos["epv"].astype(float) ** 2
    lines = [" ".join(map(str, row)) for row in
             zip(pos["timestamp"], stamps, up, speed, variance, aggregate, strict=True)]
    result = subprocess.run([str(executable.resolve(strict=True))], input="\n".join(lines) + "\n",
                            text=True, stdout=subprocess.PIPE, timeout=30, check=True)
    pairs = {}
    for line in result.stdout.splitlines():
        index, local_fault, reason = line.split("\t")
        i = int(index)
        dt = (int(stamps[i]) - int(stamps[i - 1])) * 1e-6
        residual = up[i] - up[i - 1] - (speed[i] + speed[i - 1]) * 0.5 * dt
        pairs[i] = (int(local_fault), reason, residual)
    require(set(pairs) == set(range(1, len(lines))), "Incomplete guard replay")
    print(f"Guard accepted no start in {len(lines)} samples without primary ROS range. "
          "This stream is absent from the log. Its actual delivery is unknown.")
    print("Counterfactual isolated active pairs from local position, ENU, "
          "epv squared and reconstructed EKF2 aggregate. Passive observer never latched.")
    return pairs, aggregate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ulog", type=Path)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("guard", type=Path)
    args = parser.parse_args()
    events = controls(args.evidence)
    log = ULog(str(args.ulog))
    require(not log.file_corruption and log.msg_info_dict["ver_sw"].startswith("1c8ab2a0d7"),
            "Expected intact PX4 1.13.3 incident log")
    params = log.initial_parameters
    require(params["SENS_IMU_MODE"] == 1 and params["MAV_ODOM_LP"] == 0,
            "Expected single-estimator mode without visual loopback")

    def topic(name):
        return log.get_dataset(name).data

    status = topic("vehicle_status")
    pos = topic("vehicle_local_position")
    flags = topic("estimator_status_flags")
    trajectory = topic("trajectory_setpoint")
    controller = topic("vehicle_local_position_setpoint")
    thrust = topic("vehicle_attitude_setpoint")
    distance = topic("distance_sensor")
    armed = int(status["armed_time"][0])

    def relative(stamp):
        return (int(stamp) - armed) * 1e-6

    resets = changes(pos["z_reset_counter"])
    switches = changes(flags["cs_rng_hgt"])
    require(len(resets) == len(switches) == len(events) == 2, "Expected both height switches")
    require(not flags["cs_ev_hgt"].any() and flags["cs_baro_hgt"][0], "Unexpected height source")
    first = resets[0]
    ev_time = flags["timestamp"][np.flatnonzero(flags["cs_ev_pos"] & flags["cs_ev_yaw"])[0]]
    ev = int(np.searchsorted(pos["timestamp"], ev_time))
    require(ev in changes(pos["xy_reset_counter"]) and ev in changes(pos["heading_reset_counter"])
            and ev < first, "Expected separate XY and heading reset")

    # Use recorded targets and commands, not a reconstruction of multicopter dynamics.
    stamp = pos["timestamp"][first]
    j = np.searchsorted(trajectory["timestamp"], stamp)
    target = trajectory["z"][j]
    q = np.searchsorted(controller["timestamp"], pos["timestamp"][first - 1:first + 2])
    require(trajectory["z"][j - 1] == target and np.all(controller["z"][q] == target),
            "Expected unchanged numeric target across the Z reset")
    require(np.all(controller["timestamp"][q] - pos["timestamp"][first - 1:first + 2] < 1000),
            "Controller comparison over 1 ms apart")
    # Keep PX4's float32 subtraction before formatting the controller error.
    error = float(pos["z"][first] - target)
    command = -float(controller["vz"][q[-1]])
    require(error > 4 and command == params["MPC_Z_VEL_MAX_UP"], "Climb not reproduced")
    full_thrust = thrust["timestamp"][np.flatnonzero(thrust["thrust_body[2]"] < -0.99999)[0]]
    print(f"ULog #9 first saved PX4 distance at +{relative(distance['timestamp'][0]):.6f} s. "
          f"First RNG height +{relative(flags['timestamp'][switches[0]]):.6f} s.")
    print(f"Recorded target {-float(target):.6f} m up unchanged, error {error:.6f} m up, "
          f"command {command:.6f} m/s up at +{relative(controller['timestamp'][q[-1]]):.6f} s.")
    print(f"Full thrust request +{relative(full_thrust):.6f} s, first saved Z reset "
          f"+{relative(stamp):.6f} s. No evidence that a reactive guard prevents the initial impulse.")

    pairs, aggregate = replay(args.guard, pos)
    for i, switch, row in zip(resets, switches, events, strict=True):
        t = flags["timestamp"][switch]
        mode = status["nav_state"][np.searchsorted(status["timestamp"], t, side="right") - 1]
        require(pos["timestamp"][i - 1] < t <= pos["timestamp"][i]
                and f"{int(t) * 1e-6:.6f}" == row["source_switch_s"]
                and flags["cs_baro_hgt"][switch] == (row["new_source"] == "BARO")
                and flags["cs_rng_hgt"][switch] == (row["new_source"] == "RNG")
                and int(pos["z_reset_counter"][i]) == int(row["counter_after"])
                and f"{float(pos['delta_z'][i]):.6f}" == row["delta_z_m"]
                and {14: "OFFBOARD", 15: "STABILIZED"}[mode] == row["mode"],
                "ULog and source transition table disagree")
    for i, label in ((ev, "EV XY+yaw"), (first, "BARO->RNG"), (resets[1], "RNG->BARO")):
        local, reason, residual = pairs[i]
        require(reason == "PX4 odometry reset counter changed", "Aggregate reset missed")
        require(bool(local) == (i != ev) and (abs(residual) > params["EKF2_RNG_NOISE"]) == (i != ev),
                "Unexpected local Z or velocity residual classification")
        print(f"{label} +{relative(pos['timestamp'][i]):.6f} s, "
              f"delta_z={float(pos['delta_z'][i]):+.6f} m NED, residual={residual:+.6f} m ENU, "
              f"local fault={local}, aggregate={aggregate[i - 1]}->{aggregate[i]}, {reason}")
    require(all(pairs[i][:2] == (0, "continuous") for i in range(1, ev)),
            "Unexpected discontinuity before EV alignment")
    others = [i for i, (_, reason, _) in pairs.items()
              if reason != "continuous" and i not in (ev, *resets)]
    require(all(pairs[i][1] == "PX4 Z inconsistent with vertical velocity" and
                abs(pairs[i][2]) > params["EKF2_RNG_NOISE"] for i in others),
            "Unexpected reason for a discontinuity with unchanged counter")
    print(f"Other independent Z-velocity residual faults at {len(others)} pairs "
          f"(s after arming): {[round(relative(pos['timestamp'][i]), 3) for i in others]}. "
          "A fault alone does not identify a Z reset.")


if __name__ == "__main__":
    main()
