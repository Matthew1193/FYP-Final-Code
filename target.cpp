#include<cmath>
#include<cstdint>
#include<iostream>
#include<vector>
#include<deque>
#include<numeric>
#include "pico/stdlib.h"
#include<string> // debug
#include"tracker.h"
#include "target.h"
#include "globals.h"

Target::Target(double _x, double _y, double _speed, uint32_t _last_frame_seen) : x(_x), y(_y), speed(_speed), last_frame_seen(_last_frame_seen), status(UNCONFIRMED), match_count(1), state(BehaviourState::INITIALISING), state_start_frame(_last_frame_seen) {
    compute();
    targetId = -1;
    kf.reset(_x, _y);
    hasMoved = false;
    init_x = _x;
    init_y = _y;
    erratic_movement_latch = false;
    reported_threat_score = 0.0f;
    last_kalman_predict_us = time_us_64();
    suspicion_area = 0.0f;
    bucket_suspicious_behaviour = false;
    kf.last_kalman_noise_adjustment_time = time_us_64();
}

void Target::compute() {
    distance = static_cast<float>(sqrt(x * x + y * y));
    angle = static_cast<float>(atan2(x, y) * 180.0 / M_PI);

    float headingRad = atan2(kf.vy, kf.vx);
    float headingDeg = headingRad * 180.0f / M_PI; // use Kalman filter heading direction to eliminate noise and jitter from the calculation

    speedHistory.push(speed);
    angleHistory.push(angle);
    distanceHistory.push(distance);

    if (speed > STOP_SPEED_THRESH) {
        headingHistory.push(headingDeg);
    } else {
        headingHistory.clear();
    }

    if (!hasMoved) {
        if (sqrt(pow((x - init_x), 2) + pow((y - init_y), 2)) > HAS_MOVED_THRESH_MM) { 
            // 100mm movement, variation of ~300mm for stationary targets, 
            // legitmate targets easily satisfy this conditons but ghosts do not
            hasMoved = true;
        }
    }
}

float Target::getAvgThreatScore(float threat_score) {
    threatScoreHistory.push(threat_score);
    float sum = 0.0f;
    for (int i = 0; i < threatScoreHistory.size(); i++) {
        sum += threatScoreHistory[i];
    }
    return sum / threatScoreHistory.size();
}

float Target::getAngleDiff() {
    if (angleHistory.size() < 2) {
        return 0.0f;
    }
    float totalDiff = 0.0f;


    for (size_t i = 1; i < angleHistory.size(); ++i) {
        float prev = angleHistory[i - 1];
        float curr = angleHistory[i];
        
        float diff = curr - prev;

        if (diff > 180.0f)  diff -= 360.0f;
        if (diff < -180.0f) diff += 360.0f;

        totalDiff += std::abs(diff);
    }

    return totalDiff / (angleHistory.size() - 1);
}

float Target::getDistanceDiff() {
    int size = distanceHistory.size();
    if (size < 2) return 0.0f;

    float totalDiff = 0.0f;

    for (size_t i = 1; i < size; ++i) {
        float prev = distanceHistory[i - 1];
        float curr = distanceHistory[i];
        
        float diff = std::abs(curr - prev);

        totalDiff += diff;
    }
    return totalDiff / (size - 1);
}

float Target::getHeadingChange() {
    if (headingHistory.size() < 5) return 0.0f;

    float startHeading = headingHistory.front();
    float endHeading = headingHistory.back();

    float diff = endHeading - startHeading;

    if (diff > 180.0f)  diff -= 360.0f;
    if (diff < -180.0f) diff += 360.0f;

    return std::abs(diff);
}

float Target::getSpeedVariance() {
    if (speedHistory.size() < 3) return 0.0f;

    double sum = 0;
    for (int i = 0; i < speedHistory.size(); i++) {
        sum += speedHistory[i];
    }
   double mean = sum / speedHistory.size();

    double sqDiff = 0.0;
    for (int i = 0; i < speedHistory.size(); i++) {
        sqDiff += (speedHistory[i] - mean) * (speedHistory[i] - mean);
    }
    
    return static_cast<float>(sqDiff / speedHistory.size());
}


float Target::get_distance() const {
    return distance;
}

float Target::get_angle() const {
    return angle;
}

int Target::get_id() const {
    return targetId;
}

int Target::get_last_frame_seen() const {
    return last_frame_seen;
}

std::string Target::get_status() const {
    switch(status) {
        case CONFIRMED:
            return "confirmed";
        case UNCONFIRMED:
            return "unconfirmed";
    }
    return "unknown";
}

std::string Target::getState() const {
    switch (state) {
        case BehaviourState::INITIALISING: return "INITIALISING";
        case BehaviourState::MOVING:       return "MOVING";
        case BehaviourState::STOPPED:      return "STOPPED";
        case BehaviourState::LOITERING:    return "LOITERING";
        case BehaviourState::SUSPICIOUS:   return "SUSPICIOUS";
        default: return "UNKNOWN";
    }
} 

void Target::updateBehaviour(float threat_score, uint32_t current_time_frame) {
    double avgSpeed = speedHistory.average();
    float avgThreatScore = getAvgThreatScore(threat_score);
    uint64_t current_time = time_us_64();

    float old_filter_effort = kf.q_pos/kf.Q_BASE_POS;
    float filter_effort = kf.adjustNoise(avgThreatScore, current_time);
    float dt = (float)(current_time - kf.last_kalman_noise_adjustment_time) / 1000000.0f;
    if (dt > 1.0f) dt = 0.1f;
    
    float current_suspicious = filter_effort;
    float old_suspicious = old_filter_effort;
    if (filter_effort <= 1.2f) current_suspicious = 0.0f;
    if (old_filter_effort <= 1.2f) old_suspicious = 0.0f;

    float area = (dt / 2.0f) * (old_suspicious + current_suspicious);    suspicion_area += area;
    kf.last_kalman_noise_adjustment_time = current_time;

    suspicion_area = std::min(suspicion_area, BUCKET_MAX);

    bool isMoving = (avgSpeed > STOP_SPEED_THRESH);
 
    if (suspicion_area > BUCKET_THRESHOLD) { // need to set this threshold value
        state = BehaviourState::SUSPICIOUS;
        bucket_suspicious_behaviour = true;
    }
    else if (bucket_suspicious_behaviour && suspicion_area < THRESH_CLEAR) {
        bucket_suspicious_behaviour = false;
    }

    else {
        if (isMoving) {
                state = BehaviourState::MOVING;
                state_start_frame = current_time_frame;
        }

        else {
            if (state != BehaviourState::STOPPED && state != BehaviourState::LOITERING) {
                state = BehaviourState::STOPPED;
                state_start_frame = current_time_frame;
            }

            else if (state == BehaviourState::STOPPED && (current_time_frame - state_start_frame) > LOITER_FRAMES) {
                state = BehaviourState::LOITERING;
                state_start_frame = current_time_frame;
            }
        }
    }

    if (state == BehaviourState::SUSPICIOUS || state == BehaviourState::LOITERING) {
            tracker.triggerCamera(current_time_frame);
    }
}

double Target::getX() const {
    return x;
}

double Target::getY() const {
    return y;
}

double Target::getSpeed() const {
    return speed;
}

void Target::setX(double new_x) {
    x = new_x;
}

void Target::setY(double new_y) {
    y = new_y;
}

void Target::setSpeed(double new_speed) {
    speed = new_speed;
}

void Target::setLastFrameSeen (uint32_t _last_frame_seen) {
    last_frame_seen = _last_frame_seen;
}

void Target::incrementMatchCount() {
    match_count++;
}

TargetStatus Target::getCurrentStatus() const {
    return status;
}

int Target::getMatchCount() const {
    return match_count;
}

void Target::setID(int newID) {
    targetId = newID;
}

void Target::setStatus(TargetStatus newStatus) {
    status = newStatus;
}

void Target::setState(BehaviourState new_state) {
    state = new_state;
}

void Target::setStateStartTime(uint32_t current_time_frame) {
    state_start_frame = current_time_frame;
}

bool Target::getHasMoved() const {
    return hasMoved;
}

uint64_t Target::get_last_kalman_predict() const {
    return last_kalman_predict_us;
}

void Target::set_last_kalman_predict(uint64_t current_time) {
    last_kalman_predict_us = current_time;
}

float Target::get_suspicion_area() const {
    return suspicion_area;
}

float Target::get_lifetime(uint32_t current_frame_time) const {
    return (current_frame_time - first_frame_seen);
}

void Target::leak_suspicion_area(float dt, uint64_t current_time) {
    if (dt <= 0.0f) return;
    suspicion_area -= BUCKET_LEAK_RATE * dt;
    if (suspicion_area < 0.0f) suspicion_area = 0.0f;
    kf.last_kalman_noise_leak = current_time;
}