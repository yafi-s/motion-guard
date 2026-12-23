#pragma once
#include "bvh.hpp"
#include <numbers>
#include <set>
#include <tuple>

// Continuous collision checking for oriented rectangles whose center and heading
// both vary linearly between samples. See docs/RECTANGLES.md for the bound, its
// proof and the rounding budget.
namespace motion_guard {
struct Pose {
    double t;
    Vec p;
    double heading; // radians, any winding
};
struct RectTrack {
    std::uint64_t id;
    double length, width; // along and across the heading, centered on the pose
    std::vector<Pose> poses;
};
struct RectSegment {
    std::uint64_t id;
    std::size_t ordinal;
    double half_length, half_width;
    Pose a, b;
    double turn; // signed shortest rotation from a to b
    double reach() const { return std::hypot(half_length, half_width); }
    double fraction(double t) const { return (t - a.t) / (b.t - a.t); }
};
struct RectContact {
    std::uint64_t obstacle;
    std::size_t ego_segment, obstacle_segment;
    // Every earlier instant of this segment pair is separated by more than the margin.
    double time;
    // Separation along the certifying axis at `time`; negative means overlap.
    double separation;
    // False if the step budget ran out: reported as contact, but not confirmed.
    bool resolved;
    bool operator==(const RectContact &) const = default;
};

inline constexpr double default_tolerance = 1e-3;
inline constexpr double min_tolerance = 1e-5;
// Absolute allowance for rounding, in meters, at the validated input limits.
inline constexpr double rounding_guard = 1e-7;
inline constexpr int step_budget = 4096;

inline void validate(const RectTrack &track, double horizon) {
    auto bad_side = [](double s) { return !std::isfinite(s) || s <= 0 || s > 100; };
    if (bad_side(track.length) || bad_side(track.width))
        throw std::invalid_argument("invalid rectangle dimensions");
    Track centers{track.id, 1, {}};
    centers.samples.reserve(track.poses.size());
    for (const auto &pose : track.poses)
        centers.samples.push_back({pose.t, pose.p});
    validate(centers, horizon);
    for (std::size_t i = 0; i < track.poses.size(); ++i) {
        if (!std::isfinite(track.poses[i].heading) || std::abs(track.poses[i].heading) > 1e4)
            throw std::invalid_argument("invalid heading");
        // At half a turn the input does not say which way the body rotated.
        if (i && std::abs(std::remainder(track.poses[i].heading - track.poses[i - 1].heading,
                                         2 * std::numbers::pi)) > std::numbers::pi - 1e-6)
            throw std::invalid_argument("ambiguous half-turn between samples");
    }
}
inline std::vector<RectSegment> segments(const RectTrack &t) {
    std::vector<RectSegment> out;
    out.reserve(t.poses.size() - 1);
    for (std::size_t i = 1; i < t.poses.size(); ++i) {
        const auto &a = t.poses[i - 1], &b = t.poses[i];
        out.push_back({t.id, i - 1, t.length / 2, t.width / 2, a, b,
                       std::remainder(b.heading - a.heading, 2 * std::numbers::pi)});
    }
    return out;
}

inline double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y; }
// Rectangle at an instant, centered at the origin. `u` is the unit heading.
struct Oriented {
    double half_length, half_width;
    Vec u;
    Oriented(double hl, double hw, double heading)
        : half_length(hl), half_width(hw), u{std::cos(heading), std::sin(heading)} {}
    Vec v() const { return {-u.y, u.x}; }
    // Support function: how far the rectangle extends along unit direction n.
    double extent(Vec n) const {
        return half_length * std::abs(dot(n, u)) + half_width * std::abs(dot(n, v()));
    }
};
struct Separation {
    Vec axis; // unit, pointing from A toward B
    double value;
};
// Largest gap between A at the origin and B at `offset` over a small set of axes:
// the four face normals and the direction between closest features. For disjoint
// rectangles this is the Euclidean distance. The caller's guarantee does not rely
// on that: the gap along *any* unit axis is a valid lower bound on distance, so a
// poorly chosen axis costs steps, never a missed contact.
inline Separation separation(Vec offset, const Oriented &a, const Oriented &b) {
    Separation best{{1, 0}, -std::numeric_limits<double>::infinity()};
    auto try_axis = [&](Vec n) {
        double along = dot(offset, n);
        if (along < 0) {
            n = n * -1;
            along = -along;
        }
        const double gap = along - a.extent(n) - b.extent(n);
        if (gap > best.value)
            best = {n, gap};
    };
    for (Vec n : {a.u, a.v(), b.u, b.v()})
        try_axis(n);
    if (best.value <= 0)
        return best;
    // Disjoint convex polygons have a closest pair that includes a vertex.
    Vec nearest{};
    double nearest_sq = std::numeric_limits<double>::infinity();
    auto corners_to_box = [&](Vec from_box, const Oriented &box, const Oriented &other) {
        for (double i : {-1., 1.})
            for (double j : {-1., 1.}) {
                const Vec corner = from_box + other.u * (i * other.half_length) +
                                   other.v() * (j * other.half_width);
                const double x = dot(corner, box.u), y = dot(corner, box.v());
                const double ex = x - std::clamp(x, -box.half_length, box.half_length),
                             ey = y - std::clamp(y, -box.half_width, box.half_width);
                if (const double sq = ex * ex + ey * ey; sq < nearest_sq) {
                    nearest_sq = sq;
                    nearest = box.u * ex + box.v() * ey;
                }
            }
    };
    corners_to_box(offset, a, b);
    corners_to_box(offset * -1, b, a);
    if (const double length = norm(nearest); length > 0)
        try_axis(nearest * (1 / length));
    return best;
}

struct RectQuery {
    double margin = 0, tolerance = default_tolerance;
};
// Conservative advancement. If the rectangles ever come within `margin`, a contact
// is returned. If a resolved contact is returned, they are within margin + tolerance
// at the reported time. Assumes validated segments and query.
inline std::optional<RectContact> contact(const RectSegment &a, const RectSegment &b,
                                          RectQuery query = {}, std::size_t *steps = nullptr) {
    const double lo = std::max(a.a.t, b.a.t), hi = std::min(a.b.t, b.b.t);
    if (lo > hi)
        return std::nullopt;
    const double a0 = a.fraction(lo), a1 = a.fraction(hi), b0 = b.fraction(lo), b1 = b.fraction(hi);
    // Everything below is affine in s in [0,1], the fraction of the overlap interval.
    const Vec start = (b.a.p + (b.b.p - b.a.p) * b0) - (a.a.p + (a.b.p - a.a.p) * a0);
    const Vec travel = (b.b.p - b.a.p) * (b1 - b0) - (a.b.p - a.a.p) * (a1 - a0);
    const double heading_a = a.a.heading + a.turn * a0, turn_a = a.turn * (a1 - a0);
    const double heading_b = b.a.heading + b.turn * b0, turn_b = b.turn * (b1 - b0);
    const double reach_a = a.reach(), reach_b = b.reach();
    const double threshold = query.margin + query.tolerance;

    // Bounding discs: outside [s,end] no rotation can bring the rectangles together.
    double s = 0, end = 1;
    const double discs = reach_a + reach_b + threshold + rounding_guard;
    if (norm(travel) < 1e-6) {
        if (norm(start) > discs + 1e-6)
            return std::nullopt;
    } else {
        const auto near = disc_interval(start.x, start.y, travel.x, travel.y, discs);
        if (!near || near->first > 1 || near->second < 0)
            return std::nullopt;
        s = std::max(0., static_cast<double>(near->first));
        end = std::min(1., static_cast<double>(near->second));
    }

    const double spin = std::abs(turn_a) * reach_a + std::abs(turn_b) * reach_b;
    auto report = [&](double value, bool resolved) {
        return RectContact{b.id,  a.ordinal, b.ordinal, std::min(hi, lo + s * (hi - lo)),
                           value, resolved};
    };
    double value = 0;
    for (int step = 0; step < step_budget; ++step) {
        if (steps)
            ++*steps;
        const auto gap = separation(start + travel * s,
                                    Oriented(a.half_length, a.half_width, heading_a + turn_a * s),
                                    Oriented(b.half_length, b.half_width, heading_b + turn_b * s));
        value = gap.value;
        if (value <= threshold)
            return report(value, true);
        // Along the fixed axis the gap shrinks no faster than closing translation
        // plus each rectangle's angular rate times its half-diagonal.
        const double rate = std::max(0., -dot(gap.axis, travel)) + spin;
        const double safe = value - query.margin - rounding_guard;
        if (safe > rate * (end - s))
            return std::nullopt;
        s += safe / rate;
    }
    return report(value, false);
}

// Box containing the rectangle over the whole segment. extent() is Lipschitz in
// heading with constant reach(), which bounds it between the two endpoints.
inline Box bounds(const RectSegment &s, double margin = 0) {
    const Oriented first(s.half_length, s.half_width, s.a.heading),
        last(s.half_length, s.half_width, s.a.heading + s.turn);
    const double reach = s.reach(), sweep = std::abs(s.turn) * reach;
    auto extent = [&](Vec n) {
        return std::min(reach, (first.extent(n) + last.extent(n) + sweep) / 2) + margin;
    };
    const double x = extent({1, 0}), y = extent({0, 1});
    return padded({std::min(s.a.p.x, s.b.p.x) - x, std::min(s.a.p.y, s.b.p.y) - y,
                   std::max(s.a.p.x, s.b.p.x) + x, std::max(s.a.p.y, s.b.p.y) + y, s.a.t, s.b.t});
}

enum class Search {
    bvh,       // space/time index
    box_scan,  // every time-overlapping pair, rejected by its box first
    all_pairs, // every time-overlapping pair goes to the narrow phase
};
struct RectAudit {
    std::vector<RectContact> contacts;
    std::size_t narrow_checks{}, steps{}, node_visits{};
};
class RectWorld {
    double horizon_;
    std::vector<RectSegment> obstacles_;
    std::vector<std::size_t> starts_; // first segment of each track, plus the end
    Bvh index_;

  public:
    RectWorld(double horizon, const std::vector<RectTrack> &tracks) : horizon_(horizon) {
        if (!std::isfinite(horizon) || horizon <= 0 || horizon > 3600)
            throw std::invalid_argument("invalid horizon");
        std::set<std::uint64_t> ids;
        starts_.push_back(0);
        for (const auto &t : tracks) {
            validate(t, horizon);
            if (!ids.insert(t.id).second)
                throw std::invalid_argument("duplicate obstacle id");
            const auto seg = segments(t);
            obstacles_.insert(obstacles_.end(), seg.begin(), seg.end());
            starts_.push_back(obstacles_.size());
        }
        std::vector<Box> boxes;
        boxes.reserve(obstacles_.size());
        for (const auto &s : obstacles_)
            boxes.push_back(bounds(s));
        index_ = Bvh(std::move(boxes));
    }
    RectAudit audit(const RectTrack &ego, RectQuery query = {}, Search search = Search::bvh) const {
        validate(ego, horizon_);
        if (!std::isfinite(query.margin) || query.margin < 0 || query.margin > 100)
            throw std::invalid_argument("invalid margin");
        if (!std::isfinite(query.tolerance) || query.tolerance < min_tolerance ||
            query.tolerance > 1)
            throw std::invalid_argument("invalid tolerance");
        RectAudit out;
        const auto path = segments(ego);
        const double grow = query.margin + query.tolerance + rounding_guard;
        auto check = [&](const RectSegment &s, std::size_t i) {
            const auto &o = obstacles_[i];
            // Pairs meeting only at a shared knot are covered by the pairs around it.
            if (s.a.t >= o.b.t || o.a.t >= s.b.t)
                return;
            ++out.narrow_checks;
            if (auto hit = contact(s, o, query, &out.steps))
                out.contacts.push_back(*hit);
        };
        if (search == Search::bvh) {
            for (const auto &s : path)
                index_.query(bounds(s, grow), out.node_visits, [&](std::size_t i) { check(s, i); });
        } else {
            std::vector<Box> boxes;
            for (const auto &s : path)
                boxes.push_back(bounds(s, grow));
            for (std::size_t track = 0; track + 1 < starts_.size(); ++track)
                // Both segment lists are sorted in time: walk them together.
                for (std::size_t i = 0, j = starts_[track];
                     i < path.size() && j < starts_[track + 1];) {
                    if (search == Search::all_pairs || boxes[i].overlaps(index_.box(j)))
                        check(path[i], j);
                    if (path[i].b.t < obstacles_[j].b.t)
                        ++i;
                    else
                        ++j;
                }
        }
        std::sort(out.contacts.begin(), out.contacts.end(),
                  [](const RectContact &a, const RectContact &b) {
                      return std::tie(a.time, a.obstacle, a.ego_segment, a.obstacle_segment) <
                             std::tie(b.time, b.obstacle, b.ego_segment, b.obstacle_segment);
                  });
        return out;
    }
};
} // namespace motion_guard
