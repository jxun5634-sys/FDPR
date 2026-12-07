#pragma once
#include "hsa_packing.hpp"

namespace hsa {
// Independently implemented from Leung, Zhang & Sim (2011), Section 2,
// Table 1 and Fig. 2; source text/figures are archived in evidence/.
inline int leung_score(double available_width, double left_wall, double right_wall,
                       double item_width, double item_length) {
    if (item_width > available_width + eps) return -1;
    const double wall = std::max(left_wall, right_wall);
    if (std::abs(available_width - item_width) <= eps) {
        if (std::abs(wall - item_length) <= eps) return 4;
        return item_length > wall ? 3 : 2;
    }
    return std::abs(wall - item_length) <= eps ? 1 : 0;
}

inline Layout leung_construct(const std::vector<Item>& items, const std::vector<int>& sequence,
                              double strip_width, bool rotate, const Stop& stop) {
    if (!std::isfinite(strip_width) || strip_width <= 0 || sequence.size() != items.size())
        throw std::invalid_argument("invalid Leung construction input");
    std::vector<int> seen(items.size());
    // Equal-sized items receive identical scores for every space. Keep the
    // earliest still-available occurrence of each shape in X, which is the
    // occurrence the original left-to-right scan would select on a tie.
    struct Shape {
        double width, length;
        std::vector<std::size_t> positions;
        std::size_t next = 0;
    };
    std::vector<Shape> shapes;
    shapes.reserve(items.size());
    for (std::size_t position = 0; position < sequence.size(); ++position) {
        const int i = sequence[position];
        if (i < 0 || i >= int(items.size()) || seen[i]++)
            throw std::invalid_argument("packing sequence is not a permutation");
        const auto& item = items[i];
        if (!std::isfinite(item.width) || !std::isfinite(item.length) || item.width <= 0 || item.length <= 0)
            throw std::invalid_argument("invalid item dimensions");
        if (item.width > strip_width + eps && (!rotate || item.length > strip_width + eps))
            return {}; // No finite strip layout exists for this width.
        auto group = std::find_if(shapes.begin(),shapes.end(),[&](const Shape& shape) {
            return shape.width == item.width && shape.length == item.length;
        });
        if (group == shapes.end()) {
            shapes.push_back({item.width,item.length,{position},0});
        } else {
            group->positions.push_back(position);
        }
    }
    // Space array S ordered by x. Wall heights are derived from its neighbors.
    struct Space { double x, width, y; };
    std::vector<Space> spaces{{0, strip_width, 0}};
    spaces.reserve(items.size()+1);
    Layout layout; layout.height = 0;
    layout.placements.reserve(items.size());
    auto merge_equal = [&] {
        std::size_t write = 1;
        for (std::size_t read = 1; read < spaces.size(); ++read) {
            if (std::abs(spaces[write-1].y - spaces[read].y) <= eps)
                spaces[write-1].width += spaces[read].width;
            else
                spaces[write++] = spaces[read];
        }
        spaces.resize(write);
    };
    std::size_t remaining_count = sequence.size();
    while (remaining_count) {
        if (stop()) return {}; // Incomplete construction is not a witness.
        std::size_t k = 0;
        for (std::size_t j = 1; j < spaces.size(); ++j)
            if (spaces[j].y < spaces[k].y - eps) k = j;
        const Space s = spaces[k];
        const double infinity = std::numeric_limits<double>::infinity();
        const double h1 = k ? spaces[k-1].y - s.y : infinity;
        const double h2 = k+1 < spaces.size() ? spaces[k+1].y - s.y : infinity;
        int best_score = -1, best_position = -1, best_shape = -1;
        double chosen_width = 0, chosen_length = 0;
        for (std::size_t group_index = 0; group_index < shapes.size(); ++group_index) {
            const auto& shape = shapes[group_index];
            if (shape.next == shape.positions.size()) continue;
            const int position = int(shape.positions[shape.next]);
            // Rotation is the industrial adapter. Score remains Table 1's rule.
            // Ties: earliest item in X; within that item prefer lower height.
            // The original fixed-orientation paper has no rotation tie rule.
            for (int turn = 0; turn < (rotate ? 2 : 1); ++turn) {
                double w = turn ? shape.length : shape.width;
                double l = turn ? shape.width : shape.length;
                int score = leung_score(s.width, h1, h2, w, l);
                if (score > best_score || (score >= 0 && score == best_score &&
                    (position < best_position ||
                     (position == best_position && l < chosen_length-eps)))) {
                    best_score = score; best_position = position; best_shape = int(group_index);
                    chosen_width = w; chosen_length = l;
                }
            }
        }
        if (best_position < 0) {
            // Section 2: an unusably narrow lowest space merges with the lower
            // neighboring wall. The covered void is never reopened.
            const double raise = std::min(h1, h2);
            if (!std::isfinite(raise) || raise <= eps)
                throw std::runtime_error("non-progressing strip space merge");
            spaces[k].y += raise;
            merge_equal();
            continue;
        }
        // HSA Fig. 5 uses >, whereas Leung Fig. 2 uses >=. Follow HSA on ties.
        const bool left = h1 > h2;
        double x = left ? s.x : s.x + s.width - chosen_width;
        if (std::abs(chosen_width-s.width) <= eps) x = s.x;
        layout.placements.push_back({sequence[best_position],x,s.y,chosen_width,chosen_length});
        layout.height = std::max(layout.height, s.y+chosen_length);
        ++shapes[best_shape].next;
        --remaining_count;
        if (s.width - chosen_width <= eps) {
            spaces[k].y += chosen_length;
        } else if (left) {
            spaces[k] = {s.x,chosen_width,s.y+chosen_length};
            spaces.insert(spaces.begin()+k+1,{s.x+chosen_width,s.width-chosen_width,s.y});
        } else {
            spaces[k].width -= chosen_width;
            spaces.insert(spaces.begin()+k+1,{x,chosen_width,s.y+chosen_length});
        }
        merge_equal();
    }
    layout.complete = true;
    return layout;
}
} // namespace hsa
