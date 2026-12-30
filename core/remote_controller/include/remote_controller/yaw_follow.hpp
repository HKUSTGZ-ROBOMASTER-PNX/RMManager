#pragma once
#include <algorithm>
#include <cmath>

namespace RM_REMOTE_CONTROLLER {
// 单线程遥控回调使用。输入为连续关节角和底盘实测角速度，输出为限速后的底盘角速度。
// Single executor owner. Relative yaw PD plus wheel-odometry rate feedback.
// No I/O or allocation. The neutral angle must be calibrated in joint coordinates.
struct YawFollow
{
    double relative_rate = 0, filtered_rate = 0, filtered_at = -1;
    double target = 0, derivative = 0;
    double yaw = 0, rate = 0, yaw_time = -1, rate_time = -1;
    double previous = 0, previous_time = -1;

    void reset()
    {
        *this = YawFollow{};
    }

    bool fresh(double now, double timeout) const
    {
        return std::isfinite(relative_rate) && std::isfinite(yaw) && std::isfinite(rate) && std::isfinite(now) &&
            yaw_time >= 0 && rate_time >= 0 && now >= yaw_time && now >= rate_time &&
            now - yaw_time <= timeout && now - rate_time <= timeout;
    }

    template<class Config>
    bool update(const Config & cfg, double now, double max_z, double & output)
    {
        output = 0;
        const double dt = now - previous_time;
        const double timeout = cfg.timeout;
        if (!(fresh(now, timeout) &&
            std::isfinite(cfg.center) && std::abs(cfg.direction) == 1 &&
            max_z > 0 && cfg.max_rate > 0 && cfg.max_accel > 0 &&
            (previous_time < 0 || (dt > 0 && dt <= timeout)))) {
            reset();
            return false;
        }
        const bool first = previous_time < 0;
        previous_time = now;
        // 每条编码器反馈只滤波一次。 Filter on sensor time, not remote packet rate.
        if (first) {
            filtered_rate = derivative = target = 0;
            filtered_at = yaw_time;
            return true;
        }
        const double elapsed = yaw_time - filtered_at;
        if (elapsed < 0 || elapsed > timeout) {
            reset();
            return false;
        }
        if (elapsed > 0) {
            filtered_rate += elapsed / (.02 + elapsed) * (relative_rate - filtered_rate);
            filtered_at = yaw_time;
        }
        // Do not wrap across the forbidden mechanical arc.
        double error = (yaw - cfg.center) * cfg.direction;
        error -= std::clamp(error, -cfg.deadband, cfg.deadband);
        // RM27 中档独立限速，max_z 为零仍禁止旋转。 Preserve the zero-speed inhibit.
        const double limit = cfg.independent_rate_limit ? cfg.max_rate :
            std::min(cfg.max_rate, max_z);
        derivative = cfg.position_kd * cfg.direction * filtered_rate;
        target = std::clamp(cfg.position_kp * error + derivative, -limit, limit);
        const double command = target + cfg.speed_kp * (target - rate);
        const double step = cfg.max_accel * dt;
        previous = std::clamp(previous + std::clamp(command - previous, -step, step),
                              -limit, limit);
        output = previous;
        return true;
    }
};
}  // namespace RM_REMOTE_CONTROLLER
