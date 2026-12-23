#include "motion_guard/rect.hpp"
#include "motion_guard/world.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>

using namespace motion_guard;
namespace {
using Pairs = std::set<std::pair<std::uint64_t, std::uint64_t>>;

struct Random {
    std::mt19937_64 engine;
    double operator()(double lo, double hi) {
        return lo + (hi - lo) * static_cast<double>(engine() >> 11) * 0x1p-53;
    }
};
constexpr double horizon = 5;
constexpr std::size_t knots = 11; // 0.5 s apart
// Constant speed and yaw rate from a random start, heading along the path.
RectTrack drive(Random &rng, std::uint64_t id, double length, double width, double side,
                double min_speed, double max_speed) {
    RectTrack t{id, length, width, {}};
    Vec p{rng(0, side), rng(0, side)};
    double heading = rng(-std::numbers::pi, std::numbers::pi);
    const double speed = rng(min_speed, max_speed), yaw_rate = rng(-.3, .3);
    const double dt = horizon / static_cast<double>(knots - 1);
    for (std::size_t i = 0; i < knots; ++i) {
        t.poses.push_back({dt * static_cast<double>(i), p, heading});
        heading += yaw_rate * dt;
        const double middle = heading - yaw_rate * dt / 2;
        p = p + Vec{std::cos(middle), std::sin(middle)} * (speed * dt);
    }
    return t;
}
Track bounding_disc(const RectTrack &t) {
    Track out{t.id, std::hypot(t.length, t.width) / 2, {}};
    for (const auto &p : t.poses)
        out.samples.push_back({p.t, p.p});
    return out;
}
// What a fixed-rate checker sees: the exact footprint test, at multiples of dt only.
bool sampled_hit(const RectTrack &a, const RectTrack &b, double dt, double threshold) {
    const auto sa = segments(a), sb = segments(b);
    const double end = a.poses.back().t;
    const auto count = static_cast<std::size_t>(std::llround(end / dt));
    std::size_t i = 0, j = 0;
    for (std::size_t k = 0; k <= count; ++k) {
        const double t = std::min(end, static_cast<double>(k) * dt);
        while (sa[i].b.t < t)
            ++i;
        while (sb[j].b.t < t)
            ++j;
        const double fa = sa[i].fraction(t), fb = sb[j].fraction(t);
        const Vec pa = sa[i].a.p + (sa[i].b.p - sa[i].a.p) * fa,
                  pb = sb[j].a.p + (sb[j].b.p - sb[j].a.p) * fb;
        const Oriented oa(a.length / 2, a.width / 2, sa[i].a.heading + sa[i].turn * fa),
            ob(b.length / 2, b.width / 2, sb[j].a.heading + sb[j].turn * fb);
        if (separation(pb - pa, oa, ob).value <= threshold)
            return true;
    }
    return false;
}
struct Comparison {
    std::size_t pairs{};
    Pairs rectangle, disc;
    std::map<double, Pairs> sampled;
    std::size_t unresolved{};
};
void compare(const std::vector<RectTrack> &egos, const std::vector<RectTrack> &others, double end,
             double margin, const std::vector<double> &steps, Comparison &out) {
    std::vector<Track> discs;
    std::map<std::uint64_t, const RectTrack *> by_id;
    for (const auto &t : others) {
        discs.push_back(bounding_disc(t));
        by_id[t.id] = &t;
    }
    const RectWorld rects(end, others);
    const World circles(end, discs);
    for (const auto &ego : egos) {
        out.pairs += others.size() - by_id.count(ego.id);
        for (const auto &c : rects.audit(ego, {margin}).contacts)
            if (c.obstacle != ego.id) {
                out.rectangle.insert({ego.id, c.obstacle});
                out.unresolved += !c.resolved;
            }
        for (const auto &c : circles.audit(bounding_disc(ego), margin).contacts)
            if (c.obstacle != ego.id)
                out.disc.insert({ego.id, c.obstacle});
        for (double dt : steps)
            for (const auto &pair : out.disc) // sampled contacts are a subset of these
                if (pair.first == ego.id &&
                    sampled_hit(ego, *by_id.at(pair.second), dt, margin + default_tolerance))
                    out.sampled[dt].insert(pair);
    }
}
void print(const Comparison &c, const std::vector<double> &steps, bool list_pairs) {
    std::size_t disc_only = 0, rect_only = 0;
    for (const auto &p : c.disc)
        disc_only += !c.rectangle.count(p);
    for (const auto &p : c.rectangle)
        rect_only += !c.disc.count(p);
    std::cout << "\"pairs\":" << c.pairs << ",\"rectangle_contacts\":" << c.rectangle.size()
              << ",\"unresolved\":" << c.unresolved << ",\"disc_contacts\":" << c.disc.size()
              << ",\"disc_only\":" << disc_only << ",\"rectangle_only\":" << rect_only
              << ",\"missed_by_sampling\":{";
    const char *comma = "";
    for (double dt : steps) {
        std::size_t missed = 0;
        const auto found = c.sampled.find(dt);
        for (const auto &p : c.rectangle)
            missed += found == c.sampled.end() || !found->second.count(p);
        std::cout << comma << '"' << dt << "\":" << missed;
        comma = ",";
    }
    std::cout << '}';
    if (list_pairs) {
        std::cout << ",\"contacts\":[";
        comma = "";
        for (const auto &[a, b] : c.rectangle) {
            std::cout << comma << '[' << a << ',' << b << ']';
            comma = ",";
        }
        std::cout << ']';
    }
}

// Synthetic free-driving traffic: how often does the footprint model or a sampling
// rate change the answer?
void accuracy() {
    struct Mix {
        const char *name;
        double length, width, min_speed, max_speed;
    };
    const std::vector<double> steps{.5, .2, .1, .05, .02};
    for (const Mix &mix : {Mix{"car", 4.5, 1.9, 0, 15}, Mix{"truck", 12, 2.6, 0, 15},
                           Mix{"pedestrian", .6, .6, 0, 2}}) {
        for (int seed = 1; seed <= 5; ++seed) {
            Random rng{std::mt19937_64(static_cast<std::uint64_t>(seed))};
            std::vector<RectTrack> egos, others;
            for (std::uint64_t i = 1; i <= 400; ++i)
                others.push_back(
                    drive(rng, i, mix.length, mix.width, 200, mix.min_speed, mix.max_speed));
            for (std::uint64_t i = 0; i < 1000; ++i)
                egos.push_back(drive(rng, 100000 + i, 4.5, 1.9, 200, 5, 20));
            Comparison c;
            compare(egos, others, horizon, 0, steps, c);
            std::cout << "{\"obstacle\":\"" << mix.name << "\",\"seed\":" << seed << ',';
            print(c, steps, false);
            std::cout << "}\n";
        }
    }
}

double quantile(std::vector<double> v, double q) {
    const auto k = static_cast<std::ptrdiff_t>(q * static_cast<double>(v.size() - 1) + .5);
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[static_cast<std::size_t>(k)];
}
// Wall-clock per candidate. One JSON row per repetition and search mode; every mode
// must return the same contacts.
void performance(std::size_t obstacles, int repetitions, std::size_t requested) {
    using Clock = std::chrono::steady_clock;
    auto micros = [](auto d) { return std::chrono::duration<double, std::micro>(d).count(); };
    struct Scene {
        const char *name;
        double per_hectare;
    };
    for (const Scene &scene :
         {Scene{"sparse", 10}, Scene{"busy", 100}, Scene{"gridlock", 400}, Scene{"pile", 0}}) {
        const bool pile = scene.per_hectare == 0;
        // Every pair in the pile is a contact, so each audit costs far more.
        const std::size_t candidates = pile ? std::max<std::size_t>(1, requested / 10) : requested;
        const double side =
            pile ? 1 : 100 * std::sqrt(static_cast<double>(obstacles) / scene.per_hectare);
        Random rng{std::mt19937_64(obstacles)};
        std::vector<RectTrack> tracks, egos;
        for (std::uint64_t i = 1; i <= obstacles; ++i)
            tracks.push_back(drive(rng, i, 4.5, 1.9, side, 0, pile ? 0 : 15));
        for (std::uint64_t i = 0; i < candidates; ++i)
            egos.push_back(drive(rng, 1000000 + i, 4.5, 1.9, side, pile ? 0 : 5, pile ? 0 : 20));
        for (int repetition = 0; repetition < repetitions; ++repetition) {
            const auto begin = Clock::now();
            const RectWorld world(horizon, tracks);
            const double build = micros(Clock::now() - begin);
            std::vector<std::vector<RectContact>> expected(candidates);
            for (auto [name, search] :
                 {std::pair{"all_pairs", Search::all_pairs},
                  std::pair{"box_scan", Search::box_scan}, std::pair{"bvh", Search::bvh}}) {
                std::vector<double> times;
                std::size_t checks = 0, steps = 0, contacts = 0;
                double total = 0;
                for (std::size_t i = 0; i < candidates; ++i) {
                    const auto start = Clock::now();
                    auto result = world.audit(egos[i], {}, search);
                    times.push_back(micros(Clock::now() - start));
                    total += times.back();
                    checks += result.narrow_checks;
                    steps += result.steps;
                    contacts += result.contacts.size();
                    if (search == Search::all_pairs)
                        expected[i] = std::move(result.contacts);
                    else if (expected[i] != result.contacts)
                        throw std::runtime_error("search modes disagree");
                }
                std::cout << "{\"scene\":\"" << scene.name << "\",\"obstacles\":" << obstacles
                          << ",\"segments\":" << obstacles * (knots - 1)
                          << ",\"candidates\":" << candidates << ",\"repetition\":" << repetition
                          << ",\"search\":\"" << name << "\",\"build_us\":" << build
                          << ",\"p50_us\":" << quantile(times, .5)
                          << ",\"p99_us\":" << quantile(times, .99)
                          << ",\"mean_us\":" << total / static_cast<double>(candidates)
                          << ",\"narrow_checks\":" << checks << ",\"steps\":" << steps
                          << ",\"contacts\":" << contacts << "}" << std::endl;
            }
        }
    }
}

std::vector<RectTrack> read(const std::string &path) {
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("cannot open CSV");
    std::map<std::uint64_t, RectTrack> tracks;
    std::string line;
    for (std::size_t row = 1; std::getline(in, line); ++row) {
        if (line.empty() || line[0] == '#')
            continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream fields(line);
        std::uint64_t id{};
        double length, width, t, x, y, heading;
        std::string extra;
        if (line[0] == '-' || !(fields >> id >> length >> width >> t >> x >> y >> heading) ||
            fields >> extra)
            throw std::runtime_error("bad CSV row " + std::to_string(row));
        auto &track = tracks.try_emplace(id, RectTrack{id, length, width, {}}).first->second;
        if (track.length != length || track.width != width)
            throw std::runtime_error("dimensions changed on row " + std::to_string(row));
        track.poses.push_back({t, {x, y}, heading});
    }
    std::vector<RectTrack> out;
    for (auto &entry : tracks)
        out.push_back(std::move(entry.second));
    return out;
}
int usage() {
    std::cerr << "usage: rect_experiment accuracy\n"
                 "       rect_experiment perf obstacles [repetitions] [candidates]\n"
                 "       rect_experiment audit tracks.csv margin\n";
    return 2;
}
} // namespace

int main(int argc, char **argv) {
    try {
        const std::string mode = argc > 1 ? argv[1] : "";
        std::cout << std::setprecision(6);
        if (mode == "accuracy" && argc == 2)
            accuracy();
        else if (mode == "perf" && argc >= 3 && argc <= 5) {
            const int repetitions = argc > 3 ? std::stoi(argv[3]) : 5,
                      candidates = argc > 4 ? std::stoi(argv[4]) : 1000;
            const int obstacles = std::stoi(argv[2]);
            if (obstacles < 1 || obstacles > 1000000 || repetitions < 1 || candidates < 1)
                return usage();
            performance(static_cast<std::size_t>(obstacles), repetitions,
                        static_cast<std::size_t>(candidates));
        } else if (mode == "audit" && argc == 4) {
            // Every track against every other; pairs are listed in both directions.
            const auto tracks = read(argv[2]);
            if (tracks.size() < 2)
                throw std::runtime_error("need at least two tracks");
            const std::vector<double> steps{1, .5, .1};
            Comparison c;
            compare(tracks, tracks, tracks.front().poses.back().t, std::stod(argv[3]), steps, c);
            std::cout << '{';
            print(c, steps, true);
            std::cout << "}\n";
        } else
            return usage();
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
