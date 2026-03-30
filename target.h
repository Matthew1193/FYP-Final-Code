#pragma once
#include<vector>
#include<cstdint>
#include<deque>
#include<string> //debug 
#include"kalman.h"
#include"fixedBuffer.h"

enum TargetStatus {
    UNCONFIRMED,
    CONFIRMED
};

enum class BehaviourState {      // why is it not just enum?
    INITIALISING,
    MOVING,
    STOPPED,
    LOITERING,
    SUSPICIOUS
};

class Target {
    private:
        double x;
        double y;
        int targetId; // change to type that is specific number of bits like uint32 etc, for completeness sake
        double speed;

        float reported_threat_score;
        bool erratic_movement_latch;

        FixedBuffer<double, 5> speedHistory;
        FixedBuffer<float, 5> angleHistory;
        FixedBuffer<float, 5> distanceHistory;
        FixedBuffer<float, 10>  headingHistory;
        FixedBuffer<float, 3>  threatScoreHistory;

        float distance;
        float angle;

        TargetStatus status;
        int match_count; // makes sure this object gets deleted if not 5 consecutive frames

        double init_x, init_y;
        bool hasMoved;
        float suspicion_area;

        BehaviourState state;
        uint32_t state_start_frame;
        uint32_t last_frame_seen;
        uint64_t last_kalman_predict_us;
        bool bucket_suspicious_behaviour;

        static constexpr int LOITER_FRAMES = 50;
        static constexpr float STOP_SPEED_THRESH = 0.0f; // speed reported in multiples of 8 cm/s, hence case of a low, non-zero value being reported for stationary target is not possible 
        static constexpr float ANGLE_DIFF_THRESH = 0.5f;
        static constexpr float DIST_CHANGE_THRESH = 15.0f;             
        static constexpr float ERRATIC_THRESH = 40000.0f; 
        static constexpr float TURN_THRESHOLD = 45.0f; 
        static constexpr float SPEED_VAR_THRESHOLD = 500.0f;
        static constexpr float HAS_MOVED_THRESH_MM = 100.0f; // 100 mm displacement to confirm real motion
        static constexpr float MAX_BUCKET_SIZE = 50.0f;
        static constexpr float BUCKET_LEAK_RATE = 2.0f;
        static constexpr float BUCKET_THRESHOLD = 15.0f;
        static constexpr float THRESH_CLEAR = 10.0f;
        static constexpr float BUCKET_MAX = 500.0f;


        uint32_t first_frame_seen;
    public:
        Target(double _x, double _y, double _speed, uint32_t _last_frame_seen);
        Target();

        KalmanFilter kf;

        void compute();
        int matchDetection();

        float get_distance() const;
        float get_angle() const;
        int get_id() const;
        int get_last_frame_seen() const;
        std::string get_status() const;

        float cost(Target &b);
        float KFcost(float pred_x, float pred_y);
        
        void updateBehaviour(float deviation_sq, uint32_t current_time_frame);
        std::string getState() const;

        float getAverageSpeed();
        float getAngleDiff(); 
        float getDistanceDiff();
        float getHeadingChange();
        float getSpeedVariance();
        float getAvgThreatScore(float threat_score);

        bool updatedThisFrame() const;
        double getX() const;
        double getY() const;
        double getSpeed() const;
        int getMatchCount() const;
        bool getHasMoved() const;
        uint64_t get_last_kalman_predict() const;

        void setX(double new_x);
        void setY(double new_y);
        void setSpeed(double new_speed);
        void setLastFrameSeen (uint32_t _last_frame_seen);
        void incrementMatchCount();
        void wasUpdatedThisFrame();
        void resetUpdateFlag();
        void setID(int newID);
        void setStatus (TargetStatus newStatus);
        void setState(BehaviourState new_state);
        void setStateStartTime(uint32_t current_time);
        void set_last_kalman_predict(uint64_t current_time);

        TargetStatus getCurrentStatus() const;
        void leak_suspicion_area(float dt, uint64_t current_time);

        float get_suspicion_area() const;
        float get_lifetime(uint32_t current_frame_time) const;
};
