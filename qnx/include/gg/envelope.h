// Pure friction-envelope mathematics (proposal Section 9, SRS Appendix B).
// No state, no I/O: every function is unit-testable on any host.
#pragma once

namespace gg {
namespace env {

constexpr double kMinCurvature = 1e-4;  // 1/m; below this a path is treated as straight
constexpr double kMinSpeed = 0.5;       // m/s; below this lateral demand is negligible

// Kinematic bicycle curvature kappa = tan(delta) / L. Returns 0 for invalid input.
double curvature(double steer_rad, double wheelbase_m);

// Signed lateral acceleration demand a_y = v^2 * kappa.
double lateral_accel(double v, double kappa);

// Envelope radius A = eta * mu * g (m/s^2). Returns 0 for invalid input.
double envelope_radius(double eta, double mu);

// Normalized combined demand rho = sqrt(ax^2 + ay^2) / A (infinite when A <= 0).
double demand_ratio(double ax, double ay, double A);

// Capacity left on one axis after the other: sqrt(max(A^2 - other^2, 0)).
double residual_capacity(double A, double other);

// Speed at which curvature kappa reaches lateral acceleration a_lat (huge for straight paths).
double curve_speed(double a_lat, double kappa);

// Steering angle that produces lateral acceleration ay at speed v (kinematic).
double steer_for_lateral(double ay, double v, double wheelbase_m);

// Highest approach speed from which v_curve is reachable within distance d at deceleration a_plan.
double allowed_approach_speed(double v_curve, double a_plan, double d);

// Deceleration needed to go from v to v_curve within distance d (0 if already slow enough).
double required_decel(double v, double v_curve, double d);

// Grip-aware minimum-risk deceleration: min(mrm_max, residual longitudinal capacity).
double mrm_decel(double A, double ay, double mrm_max);

}  // namespace env
}  // namespace gg
