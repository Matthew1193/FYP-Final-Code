#include<algorithm>
#include"target.h"
#include "tracker.h"
#include "globals.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include<iostream>
#include<memory>

Tracker::Tracker() {
    for (int i = 1; i <= 3; ++i) {
        availableIds.push(i);
    }
    last_trigger_frame = 0;
    last_trigger_us = 0;
    trigger_active = false;
}

int Tracker::acquireId() {
    if (availableIds.empty()) return -1;

    int id = availableIds.front();
    availableIds.pop();

    return id;
}

void Tracker::releaseId(int id) {
    availableIds.push(id);
}


void Tracker::removeStaleTargets(uint32_t current_frame_time) {
    auto it = createdTargets.begin();
    uint64_t current_time = time_us_64();
    while (it != createdTargets.end()) {
        uint32_t frames_lost = current_frame_time - (*it)->get_last_frame_seen();
        uint32_t allowed_lost_frames = ((*it)->getCurrentStatus() == CONFIRMED) ? MAX_LOST_FRAMES : 3;

        float dt = (current_time - (*it)->kf.last_kalman_noise_leak) / 1000000.0f;
        (*it)->leak_suspicion_area(dt, current_time);
        if (frames_lost > allowed_lost_frames) { 
            printf("LIFETIME,%f\n", (*it)->get_lifetime(current_frame_time));
             if ((*it)->get_id() != -1) {
                 this->releaseId((*it)->get_id());
             }

             it = createdTargets.erase(it); 
        } else {
             ++it;
        }
    }
}

void Tracker::findValidity(std::vector<std::unique_ptr<newDetection>>& newDetections) {
    const float GATING_THRESHOLD = 16.0f;
    uint64_t current_time_us = time_us_64();
    for (auto& target : createdTargets) {
        float dt = (current_time_us - target->get_last_kalman_predict()) / 1000000.0f;
        if (dt > 0.001f) {
            target->kf.predict(dt);
            target->set_last_kalman_predict(current_time_us);
        }
    }


    float bestScore = GATING_THRESHOLD;
    std::vector<std::unique_ptr<Pairings>> potentialPairings;

    std::vector<bool> createdTargetsBool(createdTargets.size(), false);
    std::vector<bool> newDetectionsBool(newDetections.size(), false);

    for (uint8_t i = 0; i < createdTargets.size(); ++i) { // O(N * M), where N = max 3 for targets in sensor frame, M = number of targets created
        for (uint8_t j = 0; j < newDetections.size(); ++j) {
            // how much the new detection 'surprises' the system
            float score = createdTargets[i]->kf.getMahalanobisDistance(newDetections[j]->x, newDetections[j]->y, newDetections[j]->dist_resolution);

            if (score < GATING_THRESHOLD) {
                Pairings new_pairing(i, j, score);
                potentialPairings.emplace_back(std::make_unique<Pairings>(new_pairing));
            }
        }
    }

    std::sort(potentialPairings.begin(), potentialPairings.end(), [](const std::unique_ptr<Pairings>& a, const std::unique_ptr<Pairings>& b) {
        return *a < *b;
    }); // O(N * M), where N = max 3 for targets in sensor frame, M = number of targets created
    
    for (std::unique_ptr<Pairings>& pairing : potentialPairings) {
        if (!createdTargetsBool[pairing->targetIdx] && !newDetectionsBool[pairing->detectionIdx]) {
            assignTarget(*newDetections[pairing->detectionIdx], (createdTargets[pairing->targetIdx]).get(), pairing->cost);
            createdTargetsBool[pairing->targetIdx] = true;
            newDetectionsBool[pairing->detectionIdx] = true;
        }
    }

    for (int i = 0; i < newDetectionsBool.size(); ++i) {
        if (!newDetectionsBool[i]) {
            createdTargets.emplace_back(std::make_unique<Target>(newDetections[i]->x, newDetections[i]->y, newDetections[i]->speed, newDetections[i]->frame_seen)); // emplace_back constructs the pointer directly in the vector
        }
    }
}


void Tracker::assignTarget(newDetection& new_detection, Target* existing, float mahalanobisDist) {
    uint32_t current_time_frame = GLOBAL_FRAME_CLOCK.load();
    existing->kf.update(new_detection.x, new_detection.y);

    existing->setX(existing->kf.x);
    existing->setY(existing->kf.y);
    existing->setSpeed(abs(new_detection.speed));

    existing->compute();

    if (existing->getCurrentStatus() == CONFIRMED) {
        existing->updateBehaviour(mahalanobisDist, current_time_frame);
    }

    existing->setLastFrameSeen(current_time_frame);
    existing->incrementMatchCount();
    
    if (existing->getCurrentStatus() == UNCONFIRMED && existing->getMatchCount() >= MIN_CONFIRM_MATCHES && existing->getHasMoved()) {
        int newId = acquireId();
        if (newId != -1) {
            existing->setID(newId);
            existing->setStatus(CONFIRMED);
            existing->setState(BehaviourState::MOVING); // TODO: Call updateBehaviour so new target objects aren't automatically instantiated as moving
            existing->setStateStartTime(current_time_frame);
        }
    }
    printf("distance = %.2f, speed = %f, angle = %f, Id = %d, state = %s, Q_pos:%.2f\n", existing->get_distance(), existing->getSpeed(), existing->get_angle(), existing->get_id(), existing->getState().c_str(), existing->kf.q_pos);

    if (existing->getCurrentStatus() == CONFIRMED) {
        float filter_effort = existing->kf.q_pos / existing->kf.Q_BASE_POS;
        printf("DATA,%d,%.2f,%.4f,%.2f,%.2f,%.4f,%s\n",
            existing->get_id(),
            existing->get_distance(),
            existing->getSpeed(),
            existing->kf.q_pos,
            filter_effort,
            existing->get_suspicion_area(),
            existing->getState().c_str()
        );
    }
}


const std::vector<std::unique_ptr<Target>>& Tracker::getCreatedTargets() const {
    return createdTargets;
}

void Tracker::triggerCamera(uint32_t current_frame) {
    uint64_t now = time_us_64();
    if (now - last_trigger_us > 2000000) {
        last_trigger_frame = current_frame;
        last_trigger_us = time_us_64();

        trigger_active = true;
        gpio_put(PI_OUT_PIN, true);
        printf("\n\n*** Trigger Camera ***\n\n");
    }
}

void Tracker::updateTriggerTime(uint64_t current_time_us) {
    if (trigger_active) {
        if (current_time_us - last_trigger_us > 200000) {
            gpio_put(PI_OUT_PIN, false);
            trigger_active = false;
        }
    }
}

bool Tracker::isPersonDetected() const {
    for (const std::unique_ptr<Target>& t : createdTargets) {
        if (t && t->getCurrentStatus() == CONFIRMED) {
            return true;
        }
    }
    return false;
}


bool Pairings::operator<(const Pairings &pair) const { 
    return this->cost < pair.cost;
}