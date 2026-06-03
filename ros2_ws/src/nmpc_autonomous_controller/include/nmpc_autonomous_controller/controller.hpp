#pragma once
#include <cmath>
#include <algorithm>

namespace nmpc_autonomous_controller {

struct VehicleState {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};
  double r{0.0};
};

struct ControlCommand {
  double steering{0.0};
  double acceleration{0.0};
};

inline double clamp(double v, double lo, double hi) {
  return std::min(std::max(v, lo), hi);
}

inline double wrapToPi(double a) {
  while (a > M_PI) a -= 2.0*M_PI;
  while (a < -M_PI) a += 2.0*M_PI;
  return a;
}

class SafetyAwareController {
public:
  ControlCommand update(const VehicleState& state, double y_ref, double psi_ref, double v_ref, double dt) {
    const double ey = state.y - y_ref;
    const double epsi = wrapToPi(state.yaw - psi_ref);
    double delta_des = psi_ref - ky_*ey - kpsi_*epsi - kr_*state.r;
    delta_des = wrapToPi(delta_des);

    const double ddelta = clamp(delta_des - previous_.steering, -steering_rate_max_*dt, steering_rate_max_*dt);
    ControlCommand cmd;
    cmd.steering = clamp(previous_.steering + ddelta, -steering_max_, steering_max_);
    cmd.acceleration = clamp(kv_*(v_ref - state.vx), accel_min_, accel_max_);
    previous_ = cmd;
    return cmd;
  }

  void setEmergencyBrake() { previous_.acceleration = accel_min_; }

private:
  double ky_{0.45};
  double kpsi_{1.20};
  double kr_{0.55};
  double kv_{0.65};
  double steering_max_{32.0*M_PI/180.0};
  double steering_rate_max_{42.0*M_PI/180.0};
  double accel_min_{-6.5};
  double accel_max_{2.4};
  ControlCommand previous_{};
};

}  // namespace nmpc_autonomous_controller
