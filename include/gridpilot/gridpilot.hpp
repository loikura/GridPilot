#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace gridpilot {

struct Cell { int x, y; };
inline bool operator==(Cell a, Cell b) { return a.x == b.x && a.y == b.y; }
inline bool operator!=(Cell a, Cell b) { return !(a == b); }
enum class Movement { four, eight };
using Cost = std::int64_t;

class Grid {
public:
    explicit Grid(std::vector<std::string> rows) : rows_(std::move(rows)) {
        if (rows_.empty() || rows_.front().empty() ||
            rows_.front().size() > size_t(std::numeric_limits<int>::max()) / rows_.size())
            throw std::invalid_argument("empty map or too many cells");
        for (const auto& row : rows_) {
            if (row.size() != rows_.front().size()) throw std::invalid_argument("ragged map");
            for (char c : row) validate(c);
        }
    }
    Grid(const Grid&) = default;
    Grid& operator=(const Grid&) = delete; // Followers observe this specific map's revision.
    int width() const { return int(rows_[0].size()); }
    int height() const { return int(rows_.size()); }
    std::uint64_t revision() const { return revision_; }
    bool contains(Cell p) const { return p.x >= 0 && p.y >= 0 && p.x < width() && p.y < height(); }
    bool walkable(Cell p) const { return contains(p) && rows_[p.y][p.x] != '#'; }
    int weight(Cell p) const {
        if (!walkable(p)) throw std::invalid_argument("not a walkable cell");
        char c = rows_[p.y][p.x];
        return c == '.' ? 1 : c - '0';
    }
    void set(Cell p, char tile) {
        if (!contains(p)) throw std::out_of_range("cell outside map");
        validate(tile);
        if (rows_[p.y][p.x] != tile) {
            rows_[p.y][p.x] = tile;
            ++revision_;
        }
    }
private:
    static void validate(char c) {
        if (c != '.' && c != '#' && (c < '1' || c > '9'))
            throw std::invalid_argument("expected #, . or a terrain cost 1..9");
    }
    std::vector<std::string> rows_;
    std::uint64_t revision_ = 0;
};

struct Path {
    std::vector<Cell> cells; // Includes both endpoints.
    Cost cost;
};

inline std::optional<Path> find_path(const Grid& map, Cell start, Cell goal,
                                     Movement movement = Movement::eight) {
    if (!map.walkable(start) || !map.walkable(goal)) return std::nullopt;
    if (start == goal) return Path{{start}, 0};
    const int width = map.width();
    auto index = [width](Cell p) { return p.y * width + p.x; };
    auto cell = [width](int i) -> Cell { return {i % width, i / width}; };
    auto estimate = [&](Cell p) -> Cost {
        Cost dx = std::abs(p.x - goal.x), dy = std::abs(p.y - goal.y);
        return 10 * (dx + dy) - (movement == Movement::eight ? 6 * std::min(dx, dy) : 0);
    };
    struct Node { Cost f, h, g; int id; };
    auto later = [](const Node& a, const Node& b) {
        return std::tie(a.f,a.h,a.id) > std::tie(b.f,b.h,b.id);
    };
    std::priority_queue<Node,std::vector<Node>,decltype(later)> open(later);
    const int source = index(start), target = index(goal);
    std::vector<Cost> distance(width * map.height(), std::numeric_limits<Cost>::max());
    std::vector<int> parent(distance.size(), -1);
    distance[source] = 0;
    open.push({estimate(start), estimate(start), 0, source});
    constexpr std::array<Cell,8> dirs{{{1,0},{0,1},{-1,0},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}}};
    while (!open.empty()) {
        const Node node = open.top();
        open.pop();
        if (node.g != distance[node.id]) continue;
        if (node.id == target) {
            Path path{{}, node.g};
            for (int id = target; id != -1; id = parent[id]) path.cells.push_back(cell(id));
            std::reverse(path.cells.begin(), path.cells.end());
            return path;
        }
        const Cell p = cell(node.id);
        for (int i = 0; i < (movement == Movement::eight ? 8 : 4); ++i) {
            const Cell q{p.x + dirs[i].x, p.y + dirs[i].y};
            if (!map.walkable(q)) continue;
            const bool diagonal = i >= 4;
            if (diagonal && (!map.walkable({q.x,p.y}) || !map.walkable({p.x,q.y}))) continue;
            const Cost g = node.g + (diagonal ? 14 : 10) * map.weight(q);
            const int neighbor = index(q);
            if (g >= distance[neighbor]) continue;
            distance[neighbor] = g;
            parent[neighbor] = node.id;
            const Cost h = estimate(q);
            open.push({g+h,h,g,neighbor});
        }
    }
    return std::nullopt;
}

enum class State { moving, arrived, unreachable };
struct Step { Cell position; State state; bool replanned; };

class Navigator {
public:
    Navigator(const Grid& map, Cell start, Movement movement = Movement::eight)
        : map_(map), position_(start), movement_(movement) {}
    Navigator(const Grid&&, Cell, Movement = Movement::eight) = delete;
    Cell position() const { return position_; }
    Step advance(Cell goal) {
        bool replan = !goal_ || *goal_ != goal || revision_ != map_.revision();
        if (replan) {
            path_ = find_path(map_, position_, goal, movement_);
            goal_ = goal;
            revision_ = map_.revision();
            next_ = 1;
        }
        if (!path_) return {position_, State::unreachable, replan};
        if (next_ < path_->cells.size()) position_ = path_->cells[next_++];
        return {position_, position_ == goal ? State::arrived : State::moving, replan};
    }
private:
    const Grid& map_;
    Cell position_;
    Movement movement_;
    std::optional<Cell> goal_;
    std::uint64_t revision_ = 0;
    std::optional<Path> path_;
    size_t next_ = 0;
};
} // namespace gridpilot
