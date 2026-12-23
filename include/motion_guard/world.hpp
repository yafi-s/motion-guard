#pragma once
#include "bvh.hpp"
#include <set>

namespace motion_guard {
struct Audit {
    std::vector<Contact> contacts;
    std::size_t narrow_checks{}, node_visits{};
};
class World {
    double horizon_;
    std::vector<Segment> obstacles_;
    Bvh index_;

  public:
    World(double horizon, const std::vector<Track> &tracks) : horizon_(horizon) {
        if (!std::isfinite(horizon) || horizon <= 0 || horizon > 3600)
            throw std::invalid_argument("invalid horizon");
        std::set<std::uint64_t> ids;
        for (const auto &t : tracks) {
            validate(t, horizon);
            if (!ids.insert(t.id).second)
                throw std::invalid_argument("duplicate obstacle id");
            auto seg = segments(t);
            obstacles_.insert(obstacles_.end(), seg.begin(), seg.end());
        }
        std::vector<Box> boxes;
        boxes.reserve(obstacles_.size());
        for (const auto &s : obstacles_)
            boxes.push_back(bounds(s));
        index_ = Bvh(std::move(boxes));
    }
    Audit audit(const Track &ego, double margin = 0, bool brute = false) const {
        validate(ego, horizon_);
        if (!std::isfinite(margin) || margin < 0 || margin > 100)
            throw std::invalid_argument("invalid margin");
        Audit out;
        for (const auto &s : segments(ego)) {
            auto check = [&](std::size_t i) {
                ++out.narrow_checks;
                if (auto hit = contact(s, obstacles_[i], margin))
                    out.contacts.push_back(*hit);
            };
            if (brute)
                for (std::size_t i = 0; i < obstacles_.size(); ++i)
                    check(i);
            else
                index_.query(bounds(s, margin), out.node_visits, check);
        }
        std::sort(out.contacts.begin(), out.contacts.end(), [](const Contact &a, const Contact &b) {
            if (a.enter != b.enter)
                return a.enter < b.enter;
            if (a.obstacle != b.obstacle)
                return a.obstacle < b.obstacle;
            if (a.ego_segment != b.ego_segment)
                return a.ego_segment < b.ego_segment;
            return a.obstacle_segment < b.obstacle_segment;
        });
        return out;
    }
};
struct Limits {
    double speed = 20, acceleration = 8;
};
struct Evaluation {
    bool feasible;
    double max_speed, max_acceleration;
    Audit collision;
};
inline Evaluation evaluate(const World &world, const Track &candidate, Limits limits = {},
                           double margin = 0) {
    if (!std::isfinite(limits.speed) || !std::isfinite(limits.acceleration) || limits.speed <= 0 ||
        limits.acceleration <= 0)
        throw std::invalid_argument("invalid kinematic limits");
    auto audit = world.audit(candidate, margin); // validates before finite differences
    double max_speed = 0, max_acceleration = 0;
    auto seg = segments(candidate);
    Vec previous{};
    double previous_dt = 0;
    for (std::size_t i = 0; i < seg.size(); ++i) {
        double dt = seg[i].b.t - seg[i].a.t;
        auto v = (seg[i].b.p - seg[i].a.p) * (1 / dt);
        max_speed = std::max(max_speed, norm(v));
        if (i)
            max_acceleration =
                std::max(max_acceleration, norm(v - previous) / ((dt + previous_dt) / 2));
        previous = v;
        previous_dt = dt;
    }
    bool feasible = audit.contacts.empty() && max_speed <= limits.speed &&
                    max_acceleration <= limits.acceleration;
    return {feasible, max_speed, max_acceleration, std::move(audit)};
}
} // namespace motion_guard
