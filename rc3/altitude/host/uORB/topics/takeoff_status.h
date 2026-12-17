#pragma once
// Host-only state constants from PX4 v1.13.3 msg/takeoff_status.msg.
struct takeoff_status_s {
  enum {
    TAKEOFF_STATE_UNINITIALIZED=0,
    TAKEOFF_STATE_DISARMED=1,
    TAKEOFF_STATE_SPOOLUP=2,
    TAKEOFF_STATE_READY_FOR_TAKEOFF=3,
    TAKEOFF_STATE_RAMPUP=4,
    TAKEOFF_STATE_FLIGHT=5
  };
};
