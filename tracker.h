#pragma once
#include<vector>
#include<unordered_map>
#include<queue>
#include<array>
#include<cstdint>
#include<memory>
#include "newDetection.h"

constexpr float MAX_MATCH_DIST2 = 1000.0f;
constexpr int MAX_LOST_FRAMES = 50;
constexpr int MIN_CONFIRM_MATCHES = 20;

class Target;

class Tracker {
    private:
        std::queue<int> availableIds;
        std::vector<std::unique_ptr<Target>> createdTargets;

        bool trigger_active;
        uint32_t last_trigger_frame;
        uint64_t last_trigger_us;
    public:
        Tracker();
        int acquireId();
        void releaseId(int id);

        void removeStaleTargets(uint32_t current_frame_time);
        void findValidity(std::vector<std::unique_ptr<newDetection>>& newDetections);
        void assignTarget(newDetection& new_detection,  Target* existing, float cost);
        const std::vector<std::unique_ptr<Target>>& getCreatedTargets() const;

        void triggerCamera(uint32_t current_time_frame);
        bool isPersonDetected() const;
        void updateTriggerTime(uint64_t current_time);
};

struct Pairings {
    uint8_t targetIdx;
    uint8_t detectionIdx;
    float cost;

    bool operator<(const Pairings &pair) const;

    Pairings(uint8_t _targetIdx, uint8_t _detectionIdx, float _cost) : targetIdx(_targetIdx), detectionIdx(_detectionIdx), cost(_cost) {};
};
