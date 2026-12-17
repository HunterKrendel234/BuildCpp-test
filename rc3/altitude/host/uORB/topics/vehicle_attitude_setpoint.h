#pragma once
// Host-only fields referenced by the controller; no uORB calls or wire ABI.
struct vehicle_attitude_setpoint_s {
  float thrust_body[3], q_d[4], roll_body, pitch_body, yaw_body, yaw_sp_move_rate;
};
