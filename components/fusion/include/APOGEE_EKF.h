#pragma once

#include "ekf.h"

/**
 * @brief Configuration parameters for ApogeeEKF
 */
struct ApogeeEKFConfig {
    float beta_coef = 0.19025f;   // Atmospheric model beta coefficient
    float gamma_coef = -941.21f;  // Atmospheric model gamma coefficient
    float sigma_p = 0.01f;        // Pa: pressure std-dev
    float sigma_x = 0.01f;        // m/s^2: x-axis acceleration std-dev
    float sigma_y = 0.01f;        // m/s^2: y-axis acceleration std-dev
    float sigma_z = 0.01f;        // m/s^2: z-axis acceleration std-dev
    float sigma_wx = 0.01f;       // rad/s: x-axis angular rate std-dev
    float sigma_wy = 0.01f;       // rad/s: y-axis angular rate std-dev
    float sigma_wz = 0.01f;       // rad/s: z-axis angular rate std-dev
    float Dt = 0.1f;              // s: Expected filter time step
    float S_p = 0.01f;            // (Pa)^2/Hz: barometer PSD
    float S_x = 5.80e-5f;         // (m/s^2)^2/Hz: x-axis accelerometer PSD
    float S_y = 5.80e-5f;         // (m/s^2)^2/Hz: y-axis accelerometer PSD
    float S_z = 5.80e-5f;         // (m/s^2)^2/Hz: z-axis accelerometer PSD
    float S_wx = 5.80e-5f;        // (rad/s)^2/Hz: x-axis gyrometer PSD
    float S_wy = 5.80e-5f;        // (rad/s)^2/Hz: y-axis gyrometer PSD
    float S_wz = 5.80e-5f;        // (rad/s)^2/Hz: z-axis gyrometer PSD
};

/**
 * @brief 3-state Extended Kalman Filter implementation
 */
class ApogeeEKF : public ekf {
   public:
    /**
     * @brief Construct a new ApogeeEKF instance
     * @param config Configuration parameters (defaults provided if omitted)
     */
    explicit ApogeeEKF(const ApogeeEKFConfig& config = ApogeeEKFConfig());

    virtual ~ApogeeEKF() override = default;

    /**
     * @brief Initializes state vector X and covariance matrices P and Q
     */
    void Init() override;

    /**
     * @brief Computes system Jacobian matrix F and control matrix G
     * @param x Current state estimate vector
     * @param u Control input vector (unused in this model)
     */
    void LinearizeFG(dspm::Mat& x, float* u) override;

    /**
     * @brief State derivative function for Runge-Kutta integration
     * @param x Current state vector
     * @param u Control input vector
     * @return dspm::Mat Time derivative vector (Xdot)
     */
    dspm::Mat StateXdot(dspm::Mat& x, float* u) override;

    ApogeeEKFConfig config;
};
