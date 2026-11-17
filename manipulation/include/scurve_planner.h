#pragma once

#include <cmath>
#include <algorithm>
#include <iostream>

#define  VMAX_TRANSLATION  (0.5)   // m/s   (这里暂不严格约束，仅保留接口)
#define  AMAX_TRANSLATION  (2.5)   // m/s^2
#define  JMAX_TRANSLATION  (25.0)  // m/s^3
#define  VMAX_ROTATION     (5.0)   // rad/s
#define  AMAX_ROTATION     (50.0)  // rad/s^2
#define  JMAX_ROTATION     (200.0) // rad/s^3

namespace Trajectory
{

struct Params {
    double S = 0.0;
    double V_max = 0.0;
    double A_max = 0.0;
    double J_max = 0.0;

    double V_peak = 0.0;
    double T_j = 0.0;
    double T_a = 0.0;
    double T_v = 0.0;
    double T = 0.0;
    bool is_valid = false;
};

class SCurvePlanner {
public:
    SCurvePlanner() = default;

    SCurvePlanner(double total_distance, double max_velocity, double max_acceleration, double max_jerk) {
        Params p;
        p.S = total_distance; p.V_max = max_velocity; p.A_max = max_acceleration; p.J_max = max_jerk;
        if (calculate_params(p)) params_ = p;
    }

    bool setup(double S, double V_max, double A_max, double J_max) {
        Params p; p.S = S; p.V_max = V_max; p.A_max = A_max; p.J_max = J_max;
        if (calculate_params(p)) { params_ = p; return true; }
        return false;
    }

    bool setup_with_time(double S, double V_max, double A_max, double J_max, double T_desired) {
        Params p; p.S = S; p.V_max = V_max; p.A_max = A_max; p.J_max = J_max;
        if (calculate_params_with_time(p, T_desired)) { params_ = p; return true; }
        return false;
    }

    // 归一化位置 s(t) ∈ [0,1]
    inline double get_position(double t) const {
        if (!params_.is_valid || params_.T <= 1e-9) return 0.0;
        t = std::clamp(t, 0.0, params_.T);
        double tau = t / params_.T; // [0,1]
        // quintic smoothstep: 10τ^3 - 15τ^4 + 6τ^5
        return (10.0*tau*tau*tau - 15.0*tau*tau*tau*tau + 6.0*tau*tau*tau*tau*tau);
    }

    // 归一化速度 s_dot(t)
    inline double get_velocity(double t) const {
        if (!params_.is_valid || params_.T <= 1e-9) return 0.0;
        t = std::clamp(t, 0.0, params_.T);
        double tau = t / params_.T;
        // derivative: (30τ^2 - 60τ^3 + 30τ^4) / T
        return (30.0*tau*tau - 60.0*tau*tau*tau + 30.0*tau*tau*tau*tau) / params_.T;
    }

    double get_total_time() const { return params_.T; }
    bool is_valid() const { return params_.is_valid; }

private:
    Params params_;
    const double EPSILON = 1e-9;

    // 最小实现：给一个“保守”的总时间（用于 setup）
    inline bool calculate_params(Params &p) {
        if (p.S <= EPSILON) { p.T = 0.0; p.is_valid = true; return true; }
        if (p.V_max <= EPSILON) return false;
        // 粗略用 S/V 作为时间（不做 jerk 真实求解）
        p.T = std::max(p.S / p.V_max, 1e-3);
        p.is_valid = true;
        return true;
    }

    // 关键：你工程里真正用的是 setup_with_time，所以这里要保证可用
    inline bool calculate_params_with_time(Params &p, double T_desired) {
        if (T_desired <= 1e-6) return false;
        p.T = T_desired;
        p.is_valid = true;
        return true;
    }
};

} // namespace Trajectory
