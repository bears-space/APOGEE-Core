#include "APOGEE_EKF.h"

#include <cmath>

#include "ekf.h"

constexpr float sqr(float x) { return x * x; }
constexpr float cub(float x) { return x * x * x; }
constexpr float tet(float x) { return x * x * x * x; }

ApogeeEKF::ApogeeEKF(const ApogeeEKFConfig& config)
    : ekf(16, 16), config(config) {}

void ApogeeEKF::Init() {
    int p_id = NUMX - 1;
    // Initial state is null
    X *= 0;
    X(p_id, 0) = 101325;  // Pa

    // Initial filter covariance matrix
    P = dspm::Mat::eye(NUMX);
    G = dspm::Mat::eye(NUMW);

    // Model noise covariance matrix
    Q *= 0;
    Q(0, 0) = tet(config.Dt) / 4.0f * sqr(config.sigma_x);
    Q(1, 0) = cub(config.Dt) / 2.0f * sqr(config.sigma_x);
    Q(0, 1) = cub(config.Dt) / 2.0f * sqr(config.sigma_x);
    Q(1, 1) = sqr(config.Dt) * sqr(config.sigma_x);
    Q(2, 2) = sqr(config.sigma_x);
    Q(3, 3) = tet(config.Dt) / 4.0f * sqr(config.sigma_y);
    Q(4, 3) = cub(config.Dt) / 2.0f * sqr(config.sigma_y);
    Q(3, 4) = cub(config.Dt) / 2.0f * sqr(config.sigma_y);
    Q(4, 4) = sqr(config.Dt) * sqr(config.sigma_y);
    Q(5, 5) = sqr(config.sigma_y);
    Q(6, 6) = tet(config.Dt) / 4.0f * sqr(config.sigma_z);
    Q(7, 6) = cub(config.Dt) / 2.0f * sqr(config.sigma_z);
    Q(6, 7) = cub(config.Dt) / 2.0f * sqr(config.sigma_z);
    Q(7, 7) = sqr(config.Dt) * sqr(config.sigma_z);
    Q(8, 8) = sqr(config.sigma_z);
    Q(9, 9) = sqr(config.Dt) * sqr(config.sigma_wx);
    Q(10, 10) = sqr(config.sigma_wx);
    Q(11, 11) = sqr(config.Dt) * sqr(config.sigma_wy);
    Q(12, 12) = sqr(config.sigma_wy);
    Q(13, 13) = sqr(config.Dt) * sqr(config.sigma_wz);
    Q(14, 14) = sqr(config.sigma_wz);
    Q(p_id, p_id) = sqr(config.sigma_p);
}

void ApogeeEKF::LinearizeFG(dspm::Mat& x, float* u) {
    // Continuous F
    int dotz_id = 7;
    int p_id = NUMX - 1;
    F *= 0;

    F(0, 1) = 1.0f;
    F(1, 2) = 1.0f;
    F(3, 4) = 1.0f;
    F(4, 5) = 1.0f;
    F(6, 7) = 1.0f;
    F(7, 8) = 1.0f;
    F(9, 10) = 1.0f;
    F(11, 12) = 1.0f;
    F(13, 14) = 1.0f;
    F(p_id, dotz_id) =
        std::pow(x(p_id, 0), 1.0f - config.beta_coef) / config.gamma_coef;
    F(p_id, p_id) = (1.0f - config.beta_coef) / config.gamma_coef *
                    x(dotz_id, 0) * std::pow(x(p_id, 0), -config.beta_coef);
}

dspm::Mat ApogeeEKF::StateXdot(dspm::Mat& x, float* u) {
    int dotz_id = 7;
    int p_id = NUMX - 1;

    // Continuous Xdot
    dspm::Mat Xdot(NUMX, 1);
    Xdot *= 0;

    Xdot(0, 0) = x(1, 0);
    Xdot(1, 0) = x(2, 0);
    // Xdot(2, 0) = 0;
    Xdot(3, 0) = x(4, 0);
    Xdot(4, 0) = x(5, 0);
    // Xdot(5, 0) = 0;
    Xdot(6, 0) = x(7, 0);
    Xdot(7, 0) = x(8, 0);
    // Xdot(8, 0) = 0;
    Xdot(9, 0) = x(10, 0);
    // Xdot(10, 0) = 0;
    Xdot(11, 0) = x(12, 0);
    // Xdot(12, 0) = 0;
    Xdot(13, 0) = x(14, 0);
    // Xdot(14, 0) = 0;
    Xdot(p_id, 0) = x(dotz_id, 0) *
                    std::pow(x(p_id, 0), 1.0f - config.beta_coef) /
                    config.gamma_coef;

    return Xdot;
}
