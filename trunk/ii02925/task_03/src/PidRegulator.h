/**
 * @file PidRegulator.h
 * @brief Discrete incremental PID controller with actuator saturation (anti-windup).
 */

#ifndef OTIS_II02925_TASK03_PID_REGULATOR_H
#define OTIS_II02925_TASK03_PID_REGULATOR_H

/**
 * @struct DiscretePidGains
 * @brief Equivalent recurrent discrete coefficients q0, q1, q2 for delta_u(k).
 */
struct DiscretePidGains {
    double q0; /**< Weight for current error e(k). */
    double q1; /**< Weight for previous error e(k - 1). */
    double q2; /**< Weight for two-steps-ago error e(k - 2). */
};

/**
 * @class PidRegulator
 * @brief Implements the discrete velocity (incremental) PID control law.
 *
 * Uses the recurrence relation:
 * @f$ \Delta u_\tau = K_p(e_\tau - e_{\tau-1}) + K_i e_\tau \Delta t + \frac{K_d}{\Delta t}(e_\tau - 2e_{\tau-1} + e_{\tau-2}) @f$
 * with output clamping @f$ u_\tau \in [u_{\min}, u_{\max}] @f$ to prevent integrator windup.
 */
class PidRegulator {
private:
    double kp_;
    double ki_;
    double kd_;
    double dt_;
    double uMin_;
    double uMax_;
    double prevError1_;
    double prevError2_;
    double prevOutput_;

public:
    /**
     * @brief Constructs a discrete PID controller.
     * @param kp Proportional gain Kp.
     * @param ki Integral gain Ki.
     * @param kd Derivative gain Kd.
     * @param dt Sampling period delta_t (> 0).
     * @param uMin Lower actuator saturation limit.
     * @param uMax Upper actuator saturation limit (> uMin).
     * @throws std::invalid_argument If parameters are non-finite, dt <= 0, or uMin >= uMax.
     */
    PidRegulator(
        double kp,
        double ki,
        double kd,
        double dt = 1.0,
        double uMin = -100.0,
        double uMax = 100.0
    );

    /**
     * @brief Computes the next control signal u(tau) from current regulation error.
     * @param error Current error e(tau) = w(tau) - y(tau).
     * @return Saturated control signal u(tau) within [uMin, uMax].
     * @throws std::invalid_argument If error is not finite.
     */
    [[nodiscard]] double compute(double error);

    /**
     * @brief Resets stored error history and previous control output to zero.
     */
    void reset() noexcept;

    /**
     * @brief Returns equivalent recurrent coefficients q0, q1, q2.
     * @return DiscretePidGains structure containing q0, q1, q2.
     */
    [[nodiscard]] DiscretePidGains discreteGains() const noexcept;

    /**
     * @brief Returns the last computed control signal u(tau - 1).
     * @return Last control value.
     */
    [[nodiscard]] double lastOutput() const noexcept;
};

#endif // OTIS_II02925_TASK03_PID_REGULATOR_H