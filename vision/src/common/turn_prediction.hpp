#pragma once
#include "pose.hpp"
#include <algorithm>

// Only rank C4-equivalent rotations. Never synthesize a measurement.
struct TurnHistory {
    double stamp_ms = 0;
    std::string domain;
    double rate = 0; // rad/s about object +Z
    unsigned consistent = 0;

    double interval(const TurnHistory &next) const {
        double dt = (next.stamp_ms - stamp_ms) * .001;
        return !domain.empty() && domain == next.domain && dt >= .005 && dt <= .20 ? dt : 0;
    }

    std::optional<Pose> predict(const Pose &previous, const TurnHistory &next) const {
        double angle = rate * interval(next);
        if (consistent < 2 || std::abs(angle) < CV_PI / 36 || std::abs(angle) > CV_PI / 3)
            return {};
        // Stay below the C4 midpoint so an abrupt stop cannot imply a quarter-turn.
        angle = std::clamp(angle, -CV_PI / 5, CV_PI / 5);
        Mat3 spin;
        cv::Rodrigues(Vec(0, 0, angle), spin);
        return Pose{previous.r * spin, previous.t};
    }

    void update(const TurnHistory &old, double step_rad) {
        double dt = old.interval(*this);
        if (!dt || std::abs(step_rad) > CV_PI / 2)
            return;
        rate = step_rad / dt;
        consistent = 1;
        if (old.consistent && rate * old.rate > 0 &&
            std::abs(rate - old.rate) <= .35 * std::abs(old.rate)) {
            consistent = 2;
            rate = .5 * (rate + old.rate);
        }
    }
};
