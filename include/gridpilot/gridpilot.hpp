#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <optional>
#include <queue>
#include <set>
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
            edits_.push_back(p);
            if (edits_.size() > 256) edits_.pop_front();
            rows_[p.y][p.x] = tile;
            ++revision_;
        }
    }
    template<class Visit>
    bool changes_since(std::uint64_t version, Visit visit) const {
        auto count = revision_ - version;
        if (count > edits_.size()) return false;
        for (size_t i = edits_.size() - size_t(count); i < edits_.size(); ++i) visit(edits_[i]);
        return true;
    }
private:
    static void validate(char c) {
        if (c != '.' && c != '#' && (c < '1' || c > '9'))
            throw std::invalid_argument("expected #, . or a terrain cost 1..9");
    }
    std::vector<std::string> rows_;
    std::deque<Cell> edits_;
    std::uint64_t revision_ = 0;
};

struct Path {
    std::vector<Cell> cells; // Includes both endpoints.
    Cost cost;
};

namespace detail {
constexpr std::array<Cell,8> dirs{{{1,0},{0,1},{-1,0},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}}};
inline Cost lower_bound(Cell a, Cell b, Movement movement) {
    Cost dx = std::abs(a.x-b.x), dy = std::abs(a.y-b.y);
    return 10*(dx+dy) - (movement == Movement::eight ? 6*std::min(dx,dy) : 0);
}
inline bool legal_edge(const Grid& map, Cell p, Cell q) {
    return map.walkable(q) && (p.x == q.x || p.y == q.y ||
                              (map.walkable({q.x,p.y}) && map.walkable({p.x,q.y})));
}
template<class Visit>
void neighbors(const Grid& map, Cell p, Movement movement, Visit visit) {
    if (!map.walkable(p)) return;
    for (int i = 0; i < (movement == Movement::eight ? 8 : 4); ++i) {
        Cell q{p.x+dirs[i].x,p.y+dirs[i].y};
        if (legal_edge(map,p,q)) visit(q,(i < 4 ? 10 : 14)*map.weight(q));
    }
}
// A legal monotone walk on unit-cost tiles attains the geometric lower bound.
inline std::optional<Path> direct(const Grid& map, Cell start, Cell goal, Movement movement) {
    Path path{{start},0};
    Cell p = start;
    while (p != goal) {
        int dx = (goal.x > p.x) - (goal.x < p.x);
        int dy = (goal.y > p.y) - (goal.y < p.y);
        if (movement == Movement::four && dx) dy = 0;
        Cell q{p.x+dx,p.y+dy};
        if (!legal_edge(map,p,q) || map.weight(q) != 1) return std::nullopt;
        path.cells.push_back(q);
        path.cost += (dx && dy) ? 14 : 10;
        p = q;
    }
    return path;
}
} // namespace detail

struct SearchStats { size_t expanded = 0; };
inline std::optional<Path> find_path(const Grid& map, Cell start, Cell goal,
                                     Movement movement, SearchStats& stats) {
    stats = {};
    if (!map.walkable(start) || !map.walkable(goal)) return std::nullopt;
    if (auto direct = detail::direct(map,start,goal,movement)) return direct;
    const int width = map.width();
    auto index = [width](Cell p) { return p.y * width + p.x; };
    auto cell = [width](int i) -> Cell { return {i % width, i / width}; };
    auto estimate = [&](Cell p) -> Cost {
        return detail::lower_bound(p,goal,movement);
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
    while (!open.empty()) {
        const Node node = open.top();
        open.pop();
        if (node.g != distance[node.id]) continue;
        ++stats.expanded;
        if (node.id == target) {
            Path path{{}, node.g};
            for (int id = target; id != -1; id = parent[id]) path.cells.push_back(cell(id));
            std::reverse(path.cells.begin(), path.cells.end());
            return path;
        }
        const Cell p = cell(node.id);
        detail::neighbors(map,p,movement,[&](Cell q, Cost cost) {
            const Cost g = node.g + cost;
            const int neighbor = index(q);
            if (g >= distance[neighbor]) return;
            distance[neighbor] = g;
            parent[neighbor] = node.id;
            const Cost h = estimate(q);
            open.push({g+h,h,g,neighbor});
        });
    }
    return std::nullopt;
}
inline std::optional<Path> find_path(const Grid& map, Cell start, Cell goal,
                                     Movement movement = Movement::eight) {
    SearchStats stats;
    return find_path(map,start,goal,movement,stats);
}

enum class State { moving, arrived, unreachable };
struct Step { Cell position; State state; bool replanned; };

class Navigator {
public:
    Navigator(const Grid& map, Cell start, Movement movement = Movement::eight)
        : map_(map), position_(start), movement_(movement) {}
    Navigator(const Grid&&, Cell, Movement = Movement::eight) = delete;
    Cell position() const { return position_; }
    SearchStats last_search() const { return stats_; }
    Step advance(Cell goal) {
        const bool changed_goal = !goal_ || *goal_ != goal;
        const bool replan = changed_goal || revision_ != map_.revision();
        stats_ = {};
        if (!map_.contains(position_) || !map_.contains(goal)) {
            goal_ = goal;
            revision_ = map_.revision();
            return {position_,State::unreachable,replan};
        }
        goal_ = goal;
        if (changed_goal) reset();
        else if (replan) {
            offset_ += detail::lower_bound(anchor_,position_,movement_);
            anchor_ = position_;
            // A changed corner can alter a diagonal edge between two other tiles.
            bool retained = map_.changes_since(revision_,[&](Cell edit) {
                update(id(edit));
                adjacent(edit,[&](int neighbor) { update(neighbor); });
            });
            if (!retained) reset();
        }
        if (replan) repair();
        revision_ = map_.revision();
        if (nodes_[id(position_)].g == infinity) return {position_,State::unreachable,replan};
        if (position_ != goal) {
            Cell next = position_;
            Cost best = infinity;
            detail::neighbors(map_,position_,movement_,[&](Cell q,Cost step) {
                Cost total = step + nodes_[id(q)].g;
                Cell direction{q.x-position_.x,q.y-position_.y};
                if (total < best || (total == best && direction == heading_)) {
                    best = total;
                    next = q;
                }
            });
            heading_ = {next.x-position_.x,next.y-position_.y};
            position_ = next;
        }
        return {position_, position_ == goal ? State::arrived : State::moving, replan};
    }
private:
    static constexpr Cost infinity = std::numeric_limits<Cost>::max()/4;
    using Key = std::pair<Cost,Cost>;
    struct Vertex {
        Cost g = infinity, rhs = infinity;
        std::optional<Key> queued;
    };
    int id(Cell p) const { return p.y*map_.width()+p.x; }
    Cell cell(int u) const { return {u%map_.width(),u/map_.width()}; }
    Key key(int u) const {
        Cost distance = std::min(nodes_[u].g,nodes_[u].rhs);
        return {distance + detail::lower_bound(position_,cell(u),movement_) + offset_, distance};
    }
    template<class Visit>
    void adjacent(Cell p, Visit visit) const {
        for (int i=0;i<(movement_==Movement::eight ? 8 : 4);++i) {
            Cell q{p.x+detail::dirs[i].x,p.y+detail::dirs[i].y};
            if (map_.contains(q)) visit(id(q));
        }
    }
    void reset() {
        anchor_ = position_;
        offset_ = 0;
        nodes_.assign(map_.width()*map_.height(),Vertex{});
        open_.clear();
        update(id(*goal_));
    }
    void enqueue(int u) {
        auto k = key(u);
        open_.emplace(k,u);
        nodes_[u].queued = k;
    }
    void update(int u) {
        auto& v = nodes_[u];
        if (v.queued) {
            open_.erase({*v.queued,u});
            v.queued.reset();
        }
        const Cell p = cell(u);
        v.rhs = infinity;
        if (p == *goal_) {
            if (map_.walkable(p)) v.rhs = 0;
        } else {
            detail::neighbors(map_,p,movement_,[&](Cell q,Cost cost) {
                v.rhs = std::min(v.rhs,cost+nodes_[id(q)].g);
            });
        }
        if (v.g != v.rhs) enqueue(u);
    }
    // D* Lite: g is the cached cost-to-go, rhs its one-step lookahead.
    void repair() {
        const int start = id(position_);
        while (!open_.empty()) {
            const auto [old,u] = *open_.begin();
            if (old >= key(start) && nodes_[start].g == nodes_[start].rhs) break;
            open_.erase(open_.begin());
            auto& v = nodes_[u];
            v.queued.reset();
            if (old < key(u)) { enqueue(u); continue; }
            ++stats_.expanded;
            if (v.g > v.rhs) v.g = v.rhs;
            else { v.g = infinity; update(u); }
            adjacent(cell(u),[&](int predecessor) { update(predecessor); });
        }
    }
    const Grid& map_;
    Cell position_;
    Movement movement_;
    std::optional<Cell> goal_;
    std::uint64_t revision_ = 0;
    Cell anchor_{};
    Cell heading_{};
    Cost offset_ = 0;
    std::vector<Vertex> nodes_;
    std::set<std::pair<Key,int>> open_;
    SearchStats stats_;
};
} // namespace gridpilot
