#pragma once
// Host-only fields referenced by the controller; no uORB calls or wire ABI.
struct vehicle_local_position_setpoint_s {
  float x, y, z, vx, vy, vz, yaw, yawspeed, acceleration[3], thrust[3];
};
