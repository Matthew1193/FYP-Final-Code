#pragma once

struct newDetection {
        double x;
        double y;
        double speed;
        uint32_t frame_seen;
        int16_t dist_resolution;

        newDetection(double _x, double _y, double _speed, int16_t _dist_resolution, uint32_t _frame_seen) : x(_x), y(_y), speed(_speed), dist_resolution(_dist_resolution), frame_seen(_frame_seen) {}
};