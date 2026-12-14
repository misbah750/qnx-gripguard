#include "gg/envelope.h"

#include <cmath>

#include "gg/types.h"

namespace gg {
namespace env {

namespace {
constexpr double kHuge = 1e6;
}

double curvature(double steer_rad, double wheelbase_m) {
    if (!is_finite(steer_rad) || !is_finite(wheelbase_m) || wheelbase_m <= 0.0) return 0.0;
    if (std::fabs(steer_rad) >= 1.5) return 0.0;  // near pi/2: tan() explodes; rejected upstream
    return std::tan(steer_rad) / wheelbase_m;
}

double lateral_accel(double v, double kappa) {
    if (!is_finite(v) || !is_finite(kappa)) return 0.0;
    return v * v * kappa;
}

double envelope_radius(double eta, double mu) {
    if (!is_finite(eta) || !is_finite(mu) || eta <= 0.0 || mu <= 0.0) return 0.0;
    return eta * mu * kG;
}

double demand_ratio(double ax, double ay, double A) {
    if (!(A > 0.0) || !is_finite(A)) return kHuge;
    double r = std::sqrt(ax * ax + ay * ay) / A;
    return is_finite(r) ? r : kHuge;
}

double residual_capacity(double A, double other) {
    if (!(A > 0.0)) return 0.0;
    double s = A * A - other * other;  // guard against negative square-root arguments
    return s > 0.0 ? std::sqrt(s) : 0.0;
}

double curve_speed(double a_lat, double kappa) {
    double k = std::fabs(kappa);
    if (!(a_lat > 0.0)) return 0.0;
    if (k < kMinCurvature) return kHuge;
    return std::sqrt(a_lat / k);
}

double steer_for_lateral(double ay, double v, double wheelbase_m) {
    if (v < kMinSpeed || !(wheelbase_m > 0.0)) return 0.0;
    return std::atan(ay * wheelbase_m / (v * v));
}

double allowed_approach_speed(double v_curve, double a_plan, double d) {
    if (v_curve >= kHuge) return kHuge;
    double s = v_curve * v_curve + 2.0 * (a_plan > 0.0 ? a_plan : 0.0) * (d > 0.0 ? d : 0.0);
    return std::sqrt(s);
}

double required_decel(double v, double v_curve, double d) {
    if (v <= v_curve) return 0.0;
    double dd = d > 0.1 ? d : 0.1;
    return (v * v - v_curve * v_curve) / (2.0 * dd);
}

double mrm_decel(double A, double ay, double mrm_max) {
    double cap = residual_capacity(A, ay);
    return cap < mrm_max ? cap : mrm_max;
}

}  // namespace env
}  // namespace gg
