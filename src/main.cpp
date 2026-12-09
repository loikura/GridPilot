#include <gridpilot/gridpilot.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>

using namespace gridpilot;
using Rows = std::vector<std::string>;

struct Level { Rows tiles; Cell start, goal; };
Level parse(Rows rows) {
    std::optional<Cell> start, goal;
    for (size_t y=0; y<rows.size(); ++y) for (size_t x=0; x<rows[y].size(); ++x) {
        char& tile=rows[y][x];
        if (tile!='S' && tile!='G') continue;
        auto& marker=tile=='S' ? start : goal;
        if (marker) throw std::invalid_argument("duplicate start or goal");
        marker=Cell{int(x),int(y)};
        tile='.';
    }
    if (!start || !goal) throw std::invalid_argument("map needs one S and one G");
    return {std::move(rows),*start,*goal};
}

void draw(Rows rows, Cell start, Cell goal, const Path& path) {
    for (Cell p:path.cells) rows[p.y][p.x]='*';
    rows[start.y][start.x]='@';
    rows[goal.y][goal.x]='G';
    for (const auto& row:rows) std::cout<<row<<'\n';
    std::cout<<"Route cost: "<<path.cost<<"\n\n";
}

// Preview the same follower the demo advances, including equal-cost turn choices.
Path preview(Navigator npc, const Grid& map, Cell goal) {
    Path result{{npc.position()},0};
    while (npc.position()!=goal) {
        Cell from=npc.position();
        auto step=npc.advance(goal);
        if (step.state==State::unreachable) throw std::runtime_error("demo goal unreachable");
        Cell to=step.position;
        result.cells.push_back(to);
        result.cost+=(from.x!=to.x && from.y!=to.y ? 14 : 10)*map.weight(to);
    }
    return result;
}

int demo() {
    auto level=parse({"###############","#......#......#","#......#......#",
                      "#S...........G#","#......#......#","#......#......#",
                      "#.............#","###############"});
    Grid map(level.tiles);
    Navigator npc(map,level.start);
    std::cout<<"Gate open (@ actor, * route, G goal)\n";
    draw(level.tiles,level.start,level.goal,preview(npc,map,level.goal));
    for (int tick=0; tick<3; ++tick) npc.advance(level.goal);
    map.set({7,3},'#');
    level.tiles[3][7]='#';
    std::cout<<"Gate shuts after three steps. Route from the current position:\n";
    draw(level.tiles,npc.position(),level.goal,preview(npc,map,level.goal));
    int steps=0, replans=0;
    Step s{};
    do {
        s=npc.advance(level.goal);
        ++steps;
        if (s.replanned) ++replans;
    } while (s.state==State::moving);
    std::cout<<"After closure: "<<steps<<" steps, "<<replans<<" replan(s), "
             <<(s.state==State::arrived?"arrived":"unreachable")<<"\n";
    return s.state==State::arrived ? 0 : 1;
}

#ifdef _WIN32
int wmain(int argc,wchar_t** argv) {
#else
int main(int argc,char** argv) {
#endif
    try {
        if (argc==1 || (argc==2 && std::filesystem::path(argv[1])=="demo")) return demo();
        if ((argc!=3 && argc!=4) || std::filesystem::path(argv[1])!="route" ||
            (argc==4 && std::filesystem::path(argv[3])!="--four"))
            throw std::invalid_argument("usage: gridpilot demo | gridpilot route MAP.txt [--four]");
        std::ifstream file{std::filesystem::path(argv[2])};
        if (!file) throw std::runtime_error("cannot open map");
        Rows rows;
        for (std::string line;std::getline(file,line);) {
            if (!line.empty() && line.back()=='\r') line.pop_back();
            rows.push_back(std::move(line));
        }
        if (file.bad()) throw std::runtime_error("cannot read map");
        auto level=parse(std::move(rows));
        auto path=find_path(Grid(level.tiles),level.start,level.goal,argc==4?Movement::four:Movement::eight);
        if (!path) {
            std::cout<<"{\"status\":\"unreachable\",\"path\":[]}\n";
        } else {
            std::cout<<"{\"status\":\"found\",\"cost\":"<<path->cost<<",\"path\":[";
            for (size_t i=0;i<path->cells.size();++i) {
                if (i) std::cout<<',';
                std::cout<<'['<<path->cells[i].x<<','<<path->cells[i].y<<']';
            }
            std::cout<<"]}\n";
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<"gridpilot: "<<e.what()<<'\n';
        return 2;
    }
}
