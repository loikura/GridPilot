#include <gridpilot/gridpilot.hpp>
#include <iostream>

using namespace gridpilot;
int main() {
    std::vector<std::string> rows(48,std::string(96,'.'));
    for (int x:{24,48,72}) for (int y=0;y<48;++y) {
        int gap=x==48?4:43;
        if (std::abs(y-gap)>1) rows[y][x]='#';
    }
    Grid map(rows);
    const Cell goal{93,24};
    Navigator npc(map,{2,24});
    size_t full=0,incremental=0;
    // Replay both solvers from the same actual position on identical map snapshots.
    // Alternate a toll a few steps ahead and its removal on the following tick.
    std::optional<Cell> toll;
    auto previous=find_path(map,npc.position(),goal).value();
    int ticks=0;
    while (npc.position()!=goal && ticks<96) {
        if (toll) { map.set(*toll,'.'); toll.reset(); }
        else {
            toll=previous.cells[std::min<size_t>(4,previous.cells.size()-1)];
            map.set(*toll,'9');
        }
        SearchStats stats;
        auto baseline=find_path(map,npc.position(),goal,Movement::eight,stats);
        if (!baseline) return 1;
        full+=stats.expanded;
        auto step=npc.advance(goal);
        if (step.state==State::unreachable) return 1;
        incremental+=npc.last_search().expanded;
        previous=std::move(*baseline);
        ++ticks;
    }
    std::cout<<"ticks="<<ticks<<" fresh_astar_expansions="<<full
             <<" dstar_lite_expansions="<<incremental<<'\n';
}
