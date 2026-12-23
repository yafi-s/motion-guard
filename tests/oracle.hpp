#pragma once
// Reference for the rectangle checker. Deliberately includes nothing from
// motion_guard: corners come from complex rotation, distance from brute-force
// point/edge tests in long double, and time from dense sampling plus refinement.
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <vector>

namespace oracle {
using Real = long double;
using Point = std::complex<Real>;
using Polygon = std::array<Point, 4>;
struct Body {
    Real length, width;
    Real t0, x0, y0, h0;
    Real t1, x1, y1, h1;
};
inline Polygon polygon(const Body &b, Real t) {
    const Real two_pi = 2 * std::acos(-1.L), f = (t - b.t0) / (b.t1 - b.t0);
    Real turn = std::fmod(b.h1 - b.h0, two_pi);
    if (turn > two_pi / 2)
        turn -= two_pi;
    if (turn < -two_pi / 2)
        turn += two_pi;
    const Point center{b.x0 + (b.x1 - b.x0) * f, b.y0 + (b.y1 - b.y0) * f};
    const Point spin = std::polar(1.L, b.h0 + turn * f);
    const Real l = b.length / 2, w = b.width / 2;
    return {center + spin * Point{l, w}, center + spin * Point{-l, w},
            center + spin * Point{-l, -w}, center + spin * Point{l, -w}};
}
inline Real cross(Point a, Point b) { return a.real() * b.imag() - a.imag() * b.real(); }
inline Real point_edge(Point p, Point a, Point b) {
    const Point d = b - a, r = p - a;
    const Real f = (r.real() * d.real() + r.imag() * d.imag()) / std::norm(d);
    return std::abs(r - d * std::clamp(f, 0.L, 1.L));
}
inline bool inside(Point p, const Polygon &q) { // counter-clockwise
    for (int i = 0; i < 4; ++i)
        if (cross(q[(i + 1) % 4] - q[i], p - q[i]) < 0)
            return false;
    return true;
}
// Zero when the polygons touch or overlap.
inline Real distance(const Polygon &a, const Polygon &b) {
    Real best = INFINITY;
    for (int i = 0; i < 4; ++i) {
        if (inside(a[i], b) || inside(b[i], a))
            return 0;
        for (int j = 0; j < 4; ++j) {
            const Point p = a[i], q = a[(i + 1) % 4], r = b[j], s = b[(j + 1) % 4];
            if (cross(q - p, r - p) * cross(q - p, s - p) < 0 &&
                cross(s - r, p - r) * cross(s - r, q - r) < 0)
                return 0;
            best = std::min({best, point_edge(p, r, s), point_edge(r, p, q)});
        }
    }
    return best;
}
inline Real distance(const Body &a, const Body &b, Real t) {
    return distance(polygon(a, t), polygon(b, t));
}
struct Minimum {
    Real time, distance;
    std::vector<std::pair<Real, Real>> samples;
};
// The result is attained at `time`, so it can only overestimate the true minimum.
inline Minimum closest(const Body &a, const Body &b, int count) {
    const Real lo = std::max(a.t0, b.t0), hi = std::min(a.t1, b.t1);
    Minimum out{lo, INFINITY, {}};
    for (int i = 0; i <= count; ++i) {
        const Real t = i == count ? hi : lo + (hi - lo) * i / count;
        out.samples.push_back({t, distance(a, b, t)});
    }
    auto offer = [&](Real t, Real d) {
        if (d < out.distance) {
            out.time = t;
            out.distance = d;
        }
    };
    for (int i = 0; i <= count; ++i) {
        const Real here = out.samples[i].second;
        offer(out.samples[i].first, here);
        if ((i && out.samples[i - 1].second < here) ||
            (i < count && out.samples[i + 1].second < here) || here == 0)
            continue;
        Real l = out.samples[std::max(i - 1, 0)].first,
             r = out.samples[std::min(i + 1, count)].first;
        for (int k = 0; k < 60; ++k) {
            const Real m1 = l + (r - l) / 3, m2 = r - (r - l) / 3;
            const Real d1 = distance(a, b, m1), d2 = distance(a, b, m2);
            offer(m1, d1);
            offer(m2, d2);
            (d1 < d2 ? r : l) = d1 < d2 ? m2 : m1;
        }
    }
    return out;
}
} // namespace oracle
