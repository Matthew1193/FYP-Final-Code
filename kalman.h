#pragma once
#include <math.h>
#include "pico/stdlib.h"

class KalmanFilter {
public:
    float x, y;
    float vx, vy;

    float p_xx, p_yy; // Uncertainty in position
    float p_vxvx, p_vyvy; // Uncertainty in velocity
    float p_xv_x, p_yv_y; // Correlation between position and velocity

    // Process error
    float q_pos; 
    float q_vel;


    float r_pos; 

    const float Q_BASE_POS = 900.0f; 
    const float Q_BASE_VEL = 5000.0f;

    const float R_BASE_VALUE = 100.0f;
    
    const float Q_MAX_MULT = 10.0f; // Max 10x baseline
    const float Q_MIN_MULT = 0.5f;  // Min 0.5x baseline

    float smoothed_factor = 1.0f;
    uint64_t last_kalman_noise_adjustment_time;
    uint64_t last_kalman_noise_leak;
    static constexpr float RANGE_BIN_MM = 360.0f;

    KalmanFilter() {
        q_pos = Q_BASE_POS;
        q_vel = Q_BASE_VEL;

        r_pos = R_BASE_VALUE;
        reset(0, 0);
    }

    float adjustNoise(float threat_score, uint64_t current_time) {
        float target_factor = threat_score / 2.0f;

        if (target_factor > Q_MAX_MULT) target_factor = Q_MAX_MULT;
        if (target_factor < Q_MIN_MULT) target_factor = Q_MIN_MULT;

        smoothed_factor = (0.9f * smoothed_factor) + (0.1f * target_factor);

        q_pos = Q_BASE_POS * smoothed_factor;
        q_vel = Q_BASE_VEL * smoothed_factor;

        return q_pos/Q_BASE_POS;
    }

    void reset(float start_x, float start_y) {
        x = start_x;
        y = start_y;
        vx = 0.0f;
        vy = 0.0f;

        p_xx = p_yy = 100.0f;
        p_vxvx = p_vyvy = 500.0f;
        p_xv_x = p_yv_y = 0.0f;

        last_kalman_noise_adjustment_time = time_us_64();
    }


    void predict(float dt) {
        x = x + (vx * dt);
        y = y + (vy * dt);
        
        p_xx += dt * (2.0f * p_xv_x + dt * p_vxvx) + q_pos * dt;
        p_yy += dt * (2.0f * p_yv_y + dt * p_vyvy) + q_pos * dt; 
        
        p_xv_x += dt * p_vxvx;
        p_yv_y += dt * p_vyvy;
        
        p_vxvx += q_vel * dt;
        p_vyvy += q_vel * dt;
    }

    float getMahalanobisDistance(float meas_x, float meas_y, int16_t distResolution) {
        float dx = meas_x - x;
        float dy = meas_y - y;

        float range = sqrtf(x*x + y*y); 
        float r_dynamic = computeDynamicR(range);

        float s_x = p_xx + r_dynamic;
        float s_y = p_yy + r_dynamic;

        return (dx * dx / s_x) + (dy * dy / s_y);
    }

    float computeDynamicR(float target_range_mm) const {
        const float SIGMA_RANGE = 150.0f;
        float r_range = SIGMA_RANGE * SIGMA_RANGE; 

        const float SIGMA_ANGLE_RAD = 5.0f * (M_PI / 180.0f);
        float sigma_cross = target_range_mm * tanf(SIGMA_ANGLE_RAD);
        float r_cross = sigma_cross * sigma_cross;

        float r = (r_range > r_cross) ? r_range : r_cross;

        const float R_BIN_FLOOR = (RANGE_BIN_MM * 0.5f) * (RANGE_BIN_MM * 0.5f);
        return (r < R_BIN_FLOOR) ? R_BIN_FLOOR : r;
     }


    void update(float meas_x, float meas_y) {
        float dx = meas_x - x;
        float dy = meas_y - y;

        float range = sqrtf(x*x + y*y);
        float r_dynamic = computeDynamicR(range);

        float s_x = p_xx + r_dynamic;
        float s_y = p_yy + r_dynamic;

        float k_pos_x = p_xx / s_x;
        float k_vel_x = p_xv_x / s_x;
        
        float k_pos_y = p_yy / s_y;
        float k_vel_y = p_yv_y / s_y;

        x += k_pos_x * dx;
        vx += k_vel_x * dx;
        
        y += k_pos_y * dy;
        vy += k_vel_y * dy;

        p_vxvx -= k_vel_x * p_xv_x;
        if (p_vxvx < 1000.0f) p_vxvx = 1000.0f;

        p_xx *= (1.0f - k_pos_x);
        if (p_xx < 100.0f) p_xx = 100.0f; 
        p_xv_x *= (1.0f - k_pos_x);

        p_vyvy -= k_vel_y * p_yv_y;
        if (p_vyvy < 1000.0f) p_vyvy = 1000.0f;

        p_yy *= (1.0f - k_pos_y);
        if (p_yy < 100.0f) p_yy = 100.0f; 
        p_yv_y *= (1.0f - k_pos_y);
    }
};