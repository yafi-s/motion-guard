#pragma once
#include "geometry.hpp"
#include <numeric>

namespace motion_guard {
// Immutable median-split BVH over space/time boxes. Knows nothing about shapes:
// callers supply conservative boxes and run their own narrow phase.
class Bvh {
    struct Node {
        Box box;
        std::size_t begin, end;
        int left = -1, right = -1;
    };
    std::vector<Box> boxes_;
    std::vector<std::size_t> order_;
    std::vector<Node> nodes_;
    int build(std::size_t begin, std::size_t end) {
        Box box = boxes_[order_[begin]];
        for (auto i = begin + 1; i < end; ++i)
            box = unite(box, boxes_[order_[i]]);
        const int index = static_cast<int>(nodes_.size());
        nodes_.push_back({box, begin, end});
        if (end - begin > 8) {
            const bool split_x = box.x1 - box.x0 >= box.y1 - box.y0;
            const auto mid = begin + (end - begin) / 2;
            std::nth_element(order_.begin() + begin, order_.begin() + mid, order_.begin() + end,
                             [&](auto a, auto b) {
                                 const Box &x = boxes_[a], &y = boxes_[b];
                                 const double ca = split_x ? x.x0 + x.x1 : x.y0 + x.y1,
                                              cb = split_x ? y.x0 + y.x1 : y.y0 + y.y1;
                                 return ca == cb ? a < b : ca < cb;
                             });
            const int left = build(begin, mid), right = build(mid, end);
            nodes_[index].left = left;
            nodes_[index].right = right;
        }
        return index;
    }
    template <class F>
    void visit(int index, const Box &query, std::size_t &visits, F &found) const {
        const auto &node = nodes_[index];
        ++visits;
        if (!node.box.overlaps(query))
            return;
        if (node.left >= 0) {
            visit(node.left, query, visits, found);
            visit(node.right, query, visits, found);
            return;
        }
        for (auto i = node.begin; i < node.end; ++i)
            if (boxes_[order_[i]].overlaps(query))
                found(order_[i]);
    }

  public:
    Bvh() = default;
    explicit Bvh(std::vector<Box> boxes) : boxes_(std::move(boxes)), order_(boxes_.size()) {
        std::iota(order_.begin(), order_.end(), std::size_t{0});
        if (!order_.empty())
            build(0, order_.size());
    }
    const Box &box(std::size_t i) const { return boxes_[i]; }
    // Calls found(i) once for every box overlapping the query, in no particular order.
    template <class F> void query(const Box &query, std::size_t &visits, F found) const {
        if (!nodes_.empty())
            visit(0, query, visits, found);
    }
};
} // namespace motion_guard
