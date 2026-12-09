#include <gridpilot/gridpilot.hpp>
#include <iostream>
#include <random>

using namespace gridpilot;
using Rows=std::vector<std::string>;
void require(bool ok,const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Reference solver uses a linear scan of all unsettled cells. No A* helpers.
int reference(const Rows& rows, Cell start, Cell goal, bool diagonal) {
    const int h=int(rows.size()), w=int(rows[0].size()), n=w*h, inf=10000000;
    std::vector<int> dist(n,inf);
    std::vector<bool> done(n);
    auto open=[&](int x,int y){return x>=0 && y>=0 && x<w && y<h && rows[y][x]!='#';};
    if (!open(start.x,start.y) || !open(goal.x,goal.y)) return -1;
    dist[start.y*w+start.x]=0;
    for (;;) {
        int best=-1;
        for (int i=0;i<n;++i)
            if (!done[i] && dist[i]<inf && (best<0 || dist[i]<dist[best])) best=i;
        if (best<0) return -1;
        int x=best%w,y=best/w;
        if (Cell{x,y}==goal) return dist[best];
        done[best]=true;
        for (int v=y-1;v<=y+1;++v) for (int u=x-1;u<=x+1;++u) {
            if ((u==x && v==y) || !open(u,v)) continue;
            bool cross=u!=x && v!=y;
            if (cross && (!diagonal || !open(x,v) || !open(u,y))) continue;
            int weight=rows[v][u]=='.'?1:rows[v][u]-'0';
            dist[v*w+u]=std::min(dist[v*w+u],dist[best]+(cross?14:10)*weight);
        }
    }
}

void compare_random() {
    std::mt19937 rng(1699);
    for (int trial=0;trial<1000;++trial) {
        int w=2+rng()%10,h=2+rng()%9;
        Rows rows(h,std::string(w,'.'));
        for (auto& row:rows) for (char& tile:row) {
            unsigned kind=rng()%10;
            if (kind<3) tile='#';
            else if (kind<7) tile=char('1'+rng()%9);
        }
        Cell s{int(rng()%w),int(rng()%h)},g{int(rng()%w),int(rng()%h)};
        for (bool eight:{false,true}) {
            auto path=find_path(Grid(rows),s,g,eight?Movement::eight:Movement::four);
            int expected=reference(rows,s,g,eight);
            require((path?path->cost:-1)==expected,"reference cost mismatch");
            if (!path) continue;
            require(path->cells.front()==s && path->cells.back()==g,"wrong endpoints");
            Cost actual=0;
            for (size_t i=1;i<path->cells.size();++i) {
                auto a=path->cells[i-1],b=path->cells[i];
                int dx=std::abs(b.x-a.x),dy=std::abs(b.y-a.y);
                require(b.x>=0 && b.y>=0 && b.x<w && b.y<h && rows[b.y][b.x]!='#',"invalid route");
                require(dx<=1 && dy<=1 && dx+dy>0,"invalid step");
                if (dx && dy) require(eight && rows[a.y][b.x]!='#' && rows[b.y][a.x]!='#',"cut corner");
                char c=rows[b.y][b.x];
                actual+=(dx && dy?14:10)*(c=='.'?1:c-'0');
            }
            require(actual==path->cost,"invalid reconstructed cost");
        }
    }
}

void compare_dynamic() {
    std::mt19937 rng(8731);
    for (bool eight : {false,true}) for (int trial=0;trial<60;++trial) {
        Rows rows(7,std::string(8,'.'));
        Grid map(rows);
        Navigator npc(map,{0,0},eight?Movement::eight:Movement::four);
        Cell goal{7,6};
        auto random_cell=[&]() -> Cell { return {int(rng()%8),int(rng()%7)}; };
        for (int tick=0;tick<80;++tick) {
            if (tick%15==14) goal=random_cell();
            for (unsigned n=rng()%5;n;--n) {
                Cell c=random_cell();
                char tile="..##29"[rng()%6];
                map.set(c,tile);
                rows[c.y][c.x]=tile;
            }
            Cell from=npc.position();
            int optimal=reference(rows,from,goal,eight);
            auto step=npc.advance(goal);
            if (optimal<0) {
                require(step.state==State::unreachable && step.position==from,"unreachable tick");
                continue;
            }
            Cell to=step.position;
            require((step.state==State::arrived)==(to==goal) && step.state!=State::unreachable,"state mismatch");
            if (from==goal) { require(to==from,"left goal"); continue; }
            int dx=std::abs(to.x-from.x),dy=std::abs(to.y-from.y);
            require(dx<=1 && dy<=1 && dx+dy>0 && map.walkable(to),"invalid dynamic move");
            if (dx && dy) require(eight && rows[from.y][to.x]!='#' && rows[to.y][from.x]!='#',"dynamic corner");
            int remaining=reference(rows,to,goal,eight);
            require(remaining>=0 && (dx && dy?14:10)*map.weight(to)+remaining==optimal,"suboptimal dynamic step");
        }
    }
    Grid map({".....","....."});
    Navigator npc(map,{0,0},Movement::four);
    npc.advance({4,0});
    for (int i=0;i<300;++i) map.set({2,0},i%2?'9':'.');
    require(npc.advance({4,0}).position==Cell{1,1},"lost history fallback");
}

int main() {
    compare_random();
    compare_dynamic();
    Grid open_map({".....",".....","....."});
    SearchStats direct_stats;
    auto direct=find_path(open_map,{0,0},{4,2},Movement::eight,direct_stats);
    require(direct && direct->cost==48 && direct_stats.expanded==0,"direct lower-bound route");
    Grid shortcut({".....",".###.","....."});
    Navigator seeker(shortcut,{0,1},Movement::four);
    auto first=seeker.advance({4,1});
    // Open and cheapen a route while the previous corridor remains walkable.
    for (int x=1;x<=3;++x) shortcut.set({x,1},'.');
    shortcut.set({1,first.position.y},'9');
    auto second=seeker.advance({4,1});
    require(second.position==Cell{0,1},"ignored cheaper alternative");
    Grid line({"....."});
    Navigator npc(line,{0,0});
    require(npc.advance({4,0}).position==Cell{1,0},"first tick");
    line.set({2,0},'#');
    auto blocked=npc.advance({4,0});
    require(blocked.replanned && blocked.state==State::unreachable && blocked.position==Cell{1,0},"blocked");
    require(!npc.advance({4,0}).replanned,"cached failure");
    line.set({2,0},'.');
    require(npc.advance({4,0}).position==Cell{2,0},"reopened");
    line.set({2,0},'.');
    require(!npc.advance({4,0}).replanned,"no-op update");
    auto arrived=npc.advance({4,0});
    require(arrived.state==State::arrived && !arrived.replanned,"arrival");
    require(npc.advance({4,0}).position==Cell{4,0},"stable at goal");
    auto changed=npc.advance({0,0});
    require(changed.replanned && changed.position==Cell{3,0},"changed goal");
    require(!find_path(line,{-1,0},{0,0}),"invalid start");
    try { Grid bad({"..","."}); require(false,"ragged map accepted"); } catch (const std::invalid_argument&) {}
    Grid field({".....","....."});
    Navigator walker(field,{0,0},Movement::four);
    walker.advance({4,0});
    field.set({2,0},'9');
    auto detour=walker.advance({4,0});
    require(detour.replanned && detour.position==Cell{1,1},"terrain change");
    std::cout<<"2000 static comparisons and 9600 dynamic ticks checked against Dijkstra\n";
}
