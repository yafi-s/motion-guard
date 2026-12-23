#include "motion_guard/rect.hpp"
#include "oracle.hpp"
#include <cstring>
#include <iostream>
#include <map>
#include <random>
#include <string>

using namespace motion_guard;
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x))                                                                                  \
            throw std::runtime_error(std::string(#x) + " at line " + std::to_string(__LINE__));    \
    } while (false)
constexpr double pi = std::numbers::pi;
// Room for rounding in the oracle's inputs and in the checker's own guard.
constexpr double slack = 2 * rounding_guard;

struct Random {
    std::mt19937_64 engine;
    double operator()(double lo, double hi) {
        return lo + (hi - lo) * static_cast<double>(engine() >> 11) * 0x1p-53;
    }
    std::uint64_t below(std::uint64_t n) { return engine() % n; }
    double log(double lo, double hi) { return std::exp((*this)(std::log(lo), std::log(hi))); }
};
RectTrack rect(std::uint64_t id, double length, double width, std::vector<Pose> poses) {
    return {id, length, width, std::move(poses)};
}
RectTrack moving(Vec from, Vec to, double h0 = 0, double h1 = 0) {
    return rect(1, 4, 2, {{0, from, h0}, {1, to, h1}});
}
RectTrack parked(Vec at, double heading = 0) {
    return rect(2, 4, 2, {{0, at, heading}, {1, at, heading}});
}
std::optional<RectContact> hit(const RectTrack &a, const RectTrack &b, RectQuery q = {}) {
    return contact(segments(a)[0], segments(b)[0], q);
}
template <class F> void rejects(F f) {
    bool bad = false;
    try {
        f();
    } catch (const std::invalid_argument &) {
        bad = true;
    }
    CHECK(bad);
}
// First contact is reported early by at most the time taken to close the tolerance.
void near_time(const std::optional<RectContact> &h, double expected, double speed) {
    CHECK(h && h->resolved);
    CHECK(h->time <= expected + 1e-9 && h->time >= expected - 1.01 * default_tolerance / speed);
}

void analytic_cases() {
    // Head-on: 20 m apart, 4 m long, closing 20 m/s -> bumpers meet at 0.8 s.
    near_time(hit(moving({-20, 0}, {0, 0}), parked({0, 0})), .8, 20);
    // T-bone: 2 m half-length against 1 m half-width.
    near_time(hit(moving({-20, 0}, {0, 0}), parked({0, 0}, pi / 2)), .85, 20);
    // Corner first, 45 degrees: half-diagonal extent of a 4x2 body is 3/sqrt(2).
    near_time(hit(moving({-20, 0}, {0, 0}), parked({0, 0}, pi / 4)),
              // Leading edge x=2-20+20t meets the corner at -3/sqrt(2), whose height
              // (1/sqrt(2)) lies inside the edge.
              (18 - 3 / std::sqrt(2.)) / 20, 20);
    // Rotating in place beside a wall: the corner reaches 2.1 m when
    // 2 cos(q) + sin(q) = 2.1, i.e. q = atan(1/2) - acos(2.1/sqrt(5)).
    const double q = std::atan(.5) - std::acos(2.1 / std::sqrt(5.));
    near_time(hit(moving({0, 0}, {0, 0}, 0, 1), parked({4.1, 0})), q, .5);
    // Same start and end pose is contact-free at both ends but not in between.
    CHECK(!hit(moving({0, 0}, {0, 0}), parked({4.1, 0})));

    // Adjacent lanes: the bounding discs overlap, the bodies stay 0.5 m apart.
    CHECK(!hit(moving({-20, 0}, {20, 0}), parked({0, 2.5})));
    CHECK(hit(moving({-20, 0}, {20, 0}), parked({0, 2.5}), {.5}));
    // Touching along a full edge is contact; beyond the tolerance is not.
    CHECK(hit(moving({-20, 0}, {20, 0}), parked({0, 2})));
    CHECK(hit(moving({-20, 0}, {20, 0}), parked({0, 2.0009})));
    CHECK(!hit(moving({-20, 0}, {20, 0}), parked({0, 2.0011})));
    // Corner-to-corner touch.
    CHECK(hit(parked({0, 0}), parked({4, 2}))->time == 0);
    CHECK(!hit(parked({0, 0}), parked({4.001, 2.001})));
    // Zero relative velocity while both move.
    CHECK(!hit(moving({0, 0}, {30, 5}), rect(2, 4, 2, {{0, {0, 2.1}, 0}, {1, {30, 7.1}, 0}})));
    CHECK(hit(moving({0, 0}, {30, 5}), rect(2, 4, 2, {{0, {0, 1.9}, 0}, {1, {30, 6.9}, 0}})));
    // Contact only at the first or last instant.
    CHECK(hit(moving({4, 0}, {24, 0}), parked({0, 0}))->time == 0);
    near_time(hit(moving({24, 0}, {4, 0}), parked({0, 0})), 1, 20);
    // Receding immediately.
    CHECK(!hit(moving({4.002, 0}, {24, 0}), parked({0, 0})));

    // Wrap-around: 179 to -179 degrees is a 2 degree turn, not 358.
    const double d = pi / 180;
    CHECK(std::abs(segments(moving({}, {}, 179 * d, -179 * d))[0].turn - 2 * d) < 1e-12);
    CHECK(!hit(moving({0, 0}, {0, 0}, 179 * d, -179 * d), parked({0, 2.2})));
    CHECK(hit(moving({0, 0}, {0, 0}, 100 * d, -100 * d), parked({4.1, 0}, 0))); // through 180
    CHECK(hit(moving({-20, 0}, {0, 0}, 1000 * 2 * pi, 0), parked({0, 0})).has_value());

    // Non-overlapping times never touch; a shared instant is checked.
    auto later = rect(2, 4, 2, {{1, {0, 0}, 0}, {2, {0, 0}, 0}});
    CHECK(hit(moving({9, 0}, {0, 0}), later)->time == 1);
    later.poses[0].t = 1.5;
    CHECK(!hit(moving({9, 0}, {0, 0}), later));
}

void invalid_input() {
    const RectWorld empty(1, {});
    const double nan = std::nan(""), inf = INFINITY;
    CHECK(empty.audit(moving({}, {})).contacts.empty());
    for (double bad : {nan, inf, -inf}) {
        rejects([&] { empty.audit(moving({bad, 0}, {})); });
        rejects([&] { empty.audit(moving({}, {0, bad})); });
        rejects([&] { empty.audit(moving({}, {}, bad)); });
        rejects([&] { empty.audit(moving({}, {}, 0, bad)); });
        rejects([&] { empty.audit(rect(1, bad, 2, {{0, {}, 0}, {1, {}, 0}})); });
        rejects([&] { empty.audit(rect(1, 4, bad, {{0, {}, 0}, {1, {}, 0}})); });
        rejects([&] { empty.audit(rect(1, 4, 2, {{0, {}, 0}, {bad, {}, 0}, {1, {}, 0}})); });
        rejects([&] { empty.audit(moving({}, {}), {bad}); });
        rejects([&] { empty.audit(moving({}, {}), {0, bad}); });
    }
    rejects([&] { empty.audit(moving({}, {}, 0, 1e5)); });
    rejects([&] { empty.audit(moving({2e6, 0}, {})); });
    rejects([&] { empty.audit(moving({}, {}), {0, 0}); });
    rejects([&] { empty.audit(moving({}, {}), {-1}); });
    rejects([&] { empty.audit(moving({}, {}, 0, pi)); });
    rejects([&] { empty.audit(moving({}, {}, 0, -pi)); });
    rejects([&] { RectWorld(1, {parked({}), parked({9, 9})}); });
}

oracle::Body body(const RectTrack &t) {
    const auto &a = t.poses[0], &b = t.poses[1];
    return {t.length, t.width, a.t, a.p.x, a.p.y, a.heading, b.t, b.p.x, b.p.y, b.heading};
}
const std::vector<std::string> regimes = {"generic",       "spinning",    "lanes",
                                          "zero-relative", "microsecond", "far-from-origin",
                                          "slivers",       "wrapped"};
// Two one-segment tracks with partly overlapping time spans.
std::pair<RectTrack, RectTrack> random_pair(Random &rng, std::size_t regime) {
    const std::string &name = regimes[regime];
    const double span = name == "microsecond" ? 1e-6 : rng.log(.05, 10), begin = rng(0, 5);
    const double range = rng.log(3, 60);
    auto one = [&](std::uint64_t id, double t0, double t1) {
        const double heading = rng(-pi, pi),
                     turn = name == "spinning" ? rng(-3.1, 3.1) : rng(-.6, .6);
        const Vec from{rng(-range, range), rng(-range, range)};
        return rect(
            id, rng.log(.5, 18), rng.log(.4, 3),
            {{t0, from, heading}, {t1, {rng(-range, range), rng(-range, range)}, heading + turn}});
    };
    auto a = one(1, begin, begin + span),
         b = one(2, begin + span * rng(-.5, .5), begin + span * rng(.6, 1.5));
    if (name == "lanes") { // same road direction, lateral gap near zero, heading noise
        const double road = rng(-pi, pi), gap = (a.width + b.width) / 2 + rng(-.05, .3);
        const Vec along{std::cos(road), std::sin(road)}, left{-along.y, along.x};
        for (auto *t : {&a, &b})
            for (auto &p : t->poses) {
                p.p = along * rng(-range, range) + left * (t == &b ? gap : 0);
                p.heading = road + rng(-.01, .01) * static_cast<double>(rng.below(2));
            }
    } else if (name == "zero-relative") {
        for (std::size_t i : {0, 1})
            b.poses[i].t = a.poses[i].t;
        const Vec offset{rng(-8, 8), rng(-8, 8)};
        for (std::size_t i : {0, 1})
            b.poses[i].p = a.poses[i].p + offset;
        if (rng.below(2))
            for (auto *t : {&a, &b})
                t->poses[1].heading = t->poses[0].heading;
    } else if (name == "far-from-origin") {
        const Vec shift{rng(-9e5, 9e5), rng(-9e5, 9e5)};
        for (auto *t : {&a, &b})
            for (auto &p : t->poses)
                p.p = p.p + shift;
    } else if (name == "slivers") {
        a.length = rng(20, 100);
        a.width = rng.log(1e-3, .1);
    } else if (name == "wrapped") {
        for (auto *t : {&a, &b})
            for (auto &p : t->poses)
                p.heading += 2 * pi * (static_cast<double>(rng.below(2001)) - 1000);
    }
    return {a, b};
}
struct Tally {
    std::size_t queries{}, contacts{}, clear{}, knife_edge{}, unresolved{}, steps{}, worst_steps{};
};
// The whole contract, checked against the oracle: contacts it can witness are
// reported, and everything reported is real to within the tolerance.
void against_oracle(int cases, std::map<std::string, Tally> &tallies) {
    Random rng{std::mt19937_64(2026)};
    for (int i = 0; i < cases; ++i) {
        const std::size_t regime = static_cast<std::size_t>(i) % regimes.size();
        const auto [a, b] = random_pair(rng, regime);
        const auto A = body(a), B = body(b);
        const auto truth = oracle::closest(A, B, 200);
        const double nearest = static_cast<double>(truth.distance);
        const double tolerance = rng.log(1e-5, 1e-1);
        auto &tally = tallies[regimes[regime]];
        // Put the margin on both sides of the true minimum so that every case is a
        // near-miss or a graze, whatever the random geometry was.
        for (double margin : {0., nearest + slack, nearest - tolerance - slack}) {
            if (margin < 0 || margin > 100)
                continue;
            std::size_t steps = 0;
            const auto h = contact(segments(a)[0], segments(b)[0], {margin, tolerance}, &steps);
            ++tally.queries;
            tally.steps += steps;
            tally.worst_steps = std::max(tally.worst_steps, steps);
            const std::string where =
                " in regime " + regimes[regime] + ", case " + std::to_string(i);
            if (!h) {
                ++tally.clear;
                if (nearest <= margin - slack || margin == nearest + slack)
                    throw std::runtime_error("false negative" + where);
                tally.knife_edge += nearest <= margin + 2 * tolerance;
                continue;
            }
            ++tally.contacts;
            if (!h->resolved)
                ++tally.unresolved;
            else if (static_cast<double>(oracle::distance(A, B, h->time)) >
                     margin + tolerance + slack +
                         // h->time is rounded to a double; allow for motion in one ulp.
                         1e-15 * h->time *
                             (200 / (a.poses[1].t - a.poses[0].t) +
                              200 / (b.poses[1].t - b.poses[0].t)))
                throw std::runtime_error("contact outside tolerance" + where);
            for (const auto &[t, d] : truth.samples)
                if (static_cast<double>(t) < h->time - 1e-12 && d < margin - slack)
                    throw std::runtime_error("late first contact" + where);
        }
    }
}

RectTrack random_track(Random &rng, std::uint64_t id, double range, std::size_t poses) {
    RectTrack t{id, rng(1, 12), rng(.5, 3), {}};
    Pose p{0, {rng(-range, range), rng(-range, range)}, rng(-pi, pi)};
    for (std::size_t i = 0; i < poses; ++i) {
        p.t = i + 1 == poses ? 5
                             : 5 * (static_cast<double>(i) + (i ? rng(-.3, .3) : 0)) /
                                   static_cast<double>(poses - 1);
        t.poses.push_back(p);
        p.p = p.p + Vec{rng(-8, 8), rng(-8, 8)};
        p.heading = std::remainder(p.heading + rng(-1, 1), 2 * pi);
    }
    return t;
}
std::size_t search_parity(int worlds) {
    Random rng{std::mt19937_64(7)};
    std::size_t contacts = 0;
    for (int w = 0; w < worlds; ++w) {
        const double range = rng.log(5, 300), shift = w % 4 ? 0 : 9e5;
        std::vector<RectTrack> tracks;
        for (std::uint64_t i = 1; i <= 60; ++i)
            tracks.push_back(random_track(rng, i, range, 2 + rng.below(8)));
        for (auto &t : tracks)
            for (auto &p : t.poses)
                p.p.x += shift;
        const RectWorld world(5, tracks);
        for (int k = 0; k < 10; ++k) {
            auto ego = random_track(rng, 1000, range, 2 + rng.below(12));
            for (auto &p : ego.poses)
                p.p.x += shift;
            const RectQuery q{k % 2 ? rng(0, 1) : 0};
            const auto all = world.audit(ego, q, Search::all_pairs);
            CHECK(world.audit(ego, q, Search::bvh).contacts == all.contacts);
            CHECK(world.audit(ego, q, Search::box_scan).contacts == all.contacts);
            contacts += all.contacts.size();
        }
    }
    CHECK(contacts > 0);
    return contacts;
}

// Hostile values: every input is either rejected with invalid_argument or audited
// into finite, ordered, in-range contacts that all search modes agree on.
std::size_t hostile_values(int cases) {
    Random rng{std::mt19937_64(99)};
    const std::vector<double> odd = {0.,       -0.,  1e-6, 1e-300,   5e-324,    1.,
                                     1 + 1e-6, 1e6,  -1e6, 1e4,      -1e4,      pi,
                                     -pi,      100., 1e9,  INFINITY, -INFINITY, NAN};
    auto value = [&](double lo, double hi) {
        const auto pick = rng.below(24);
        if (pick == 0) {
            const std::uint64_t bits = rng.engine();
            double d;
            std::memcpy(&d, &bits, sizeof d);
            return d;
        }
        return pick <= 2 ? odd[rng.below(odd.size())] : rng(lo, hi);
    };
    std::size_t accepted = 0;
    for (int i = 0; i < cases; ++i) {
        const double extreme = rng.below(2) ? 1e6 : 10;
        auto track = [&](std::uint64_t id) {
            RectTrack t{id, value(.1, 20), value(.1, 5), {}};
            t.poses.push_back(
                {0, {value(-extreme, extreme), value(-extreme, extreme)}, value(-4, 4)});
            if (rng.below(2))
                t.poses.push_back({rng.below(2) ? 1e-6 : value(0, 1),
                                   {value(-extreme, extreme), value(-extreme, extreme)},
                                   value(-1, 1)});
            t.poses.push_back(
                {1, {value(-extreme, extreme), value(-extreme, extreme)}, value(-1, 1)});
            return t;
        };
        const auto ego = track(1), other = track(2);
        const RectQuery q{std::abs(value(0, 1)), rng.log(1e-5, 1)};
        try {
            const RectWorld world(1, {other});
            const auto fast = world.audit(ego, q), all = world.audit(ego, q, Search::all_pairs);
            ++accepted;
            CHECK(fast.contacts == all.contacts);
            for (const auto &c : all.contacts)
                CHECK(std::isfinite(c.separation) && c.time >= 0 && c.time <= 1);
        } catch (const std::invalid_argument &) {
        }
    }
    CHECK(accepted > static_cast<std::size_t>(cases) / 10);
    return accepted;
}

int main(int argc, char **argv) {
    try {
        const int cases = argc > 1 ? std::stoi(argv[1]) : 20000;
        analytic_cases();
        invalid_input();
        std::map<std::string, Tally> tallies;
        against_oracle(cases, tallies);
        Tally sum;
        for (const auto &[name, t] : tallies) {
            sum.queries += t.queries;
            sum.contacts += t.contacts;
            sum.clear += t.clear;
            sum.knife_edge += t.knife_edge;
            sum.unresolved += t.unresolved;
            std::cout << name << ": " << t.queries << " queries, " << t.contacts << " contact, "
                      << t.clear << " clear, " << t.unresolved << " unresolved, mean steps "
                      << static_cast<double>(t.steps) / static_cast<double>(t.queries) << ", max "
                      << t.worst_steps << '\n';
        }
        const auto contacts = search_parity(cases / 100);
        const auto accepted = hostile_values(cases * 2);
        std::cout << "PASS: " << cases << " oracle pairs, " << sum.queries << " queries ("
                  << sum.contacts << " contact, " << sum.clear << " clear, " << sum.knife_edge
                  << " of those within 2x tolerance), 0 false negatives; search parity on "
                  << contacts << " contacts; " << accepted << " of " << cases * 2
                  << " hostile inputs accepted and consistent\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
