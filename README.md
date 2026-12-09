# GridPilot

一个用于 2D 游戏的 C++17 单头文件寻路库。给定地图、角色位置和目的地，A* 找到总代价最低的路线。游戏逻辑每次调用 `Navigator::advance` 走一格；地图变化时，角色用 D* Lite 修复受影响的路线，从当前位置继续走。

![角色前进三格后闸门关闭，角色经南侧通道绕行抵达目标](examples/gate.gif)

## 动态最短路

`Navigator` 从目标反向搜索，跨游戏帧保存各格到终点的代价和待处理队列。门关闭、捷径开放或地形涨价时，重新评估编辑格和相邻格，再沿依赖关系传播变化。即使旧路仍能通行，新开放的便宜路线也能被选中。多个同代价下一步中优先延续当前方向。每一步针对当前地图求最优，后续未知变化留到发生时处理。[D* Lite 原论文](https://publications.ri.cmu.edu/d-lite)

地图保存最近 256 次有效编辑；每个角色按自己的地图版本读取。更换目标或错过改动记录时，会从新目标重新建立搜索。增量模式每个角色持有 O(地图格数) 的状态，适合目标相对稳定的角色。大范围改图时，修复也可能波及整张地图。

单次查询 `find_path` 会先检查一条单调前进的候选路线。沿途可通行、无斜穿墙角、且每一步均取得最低单位代价时，它已达到几何下界，可以直接返回。其余情况由 A* 完成搜索。

### 复现对比

[基准程序](tests/benchmark.cpp) 在 96 × 48 的地图中布置三面墙与交错通道，在角色前方反复提高和恢复地形代价。两种求解器逐帧使用相同起点、目标及地图快照。计数包含首次搜索，统计弹出并实际处理的节点，已失效的队列条目跳过。

| 96 次移动 | 累计节点展开数 |
| --- | ---: |
| 每次重新运行 A*（含直达优化） | 167,135 |
| D* Lite 跨步复用搜索 | 3,326 |

该场景的展开数减少 98.0%。耗时还取决于队列维护、邻居检查和具体地图。执行下方构建命令后运行 `build/Release/gridpilot_bench.exe`（单配置构建为 `build/gridpilot_bench`）。在游戏内可用 `npc.last_search().expanded` 读取最近一步的展开数。

## 运行演示

从 [v1.1.0 发布页](https://github.com/loikura/GridPilot/releases/tag/v1.1.0) 下载 Windows x64 压缩包，解压后执行：

```powershell
.\gridpilot.exe demo
.\gridpilot.exe route .\examples\marsh.txt
.\gridpilot.exe route .\examples\marsh.txt --four
```

在闸门演示中，角色走三格后门关闭。程序打印关门前后的路线，并逐步驱动角色沿新路线到达目的地。第二个示例有一条看似很近的沼泽路。八向模式下角色绕开高代价格，最低总代价为 108。

## 在游戏循环中使用

```cpp
#include <gridpilot/gridpilot.hpp>

int main() {
    using namespace gridpilot;
    Grid map({".....", ".###.", "....."});
    Navigator npc(map, {0, 0}, Movement::four);
    Cell goal{4, 0};

    npc.advance(goal);       // 角色走到 (1,0)
    map.set({2, 0}, '#');    // 游戏事件：关闭前方的门
    for (;;) {
        Step step = npc.advance(goal);
        // 将 step.position 交给角色控制器，用于格子间的移动或渲染插值。
        if (step.state == State::arrived) return 0;
        if (step.state == State::unreachable) return 1;
    }
}
```

- `find_path(map, start, goal, movement)` 一次性返回 `std::optional<Path>`。路径含起点与终点；起终点相同且可通行时，路径只有一格，总代价为 0。
- `Navigator` 引用同一张地图。请让地图的生命周期覆盖其上的角色。按游戏的移动节拍调用 `advance`，每次最多前进一格。角色速度和格子间插值由游戏控制器决定。
- `map.set(cell, tile)` 修改障碍或地形。发生实际修改后，使用该地图的角色会在下次行动前重算路线。切换目的地也会触发重算。地图和目标稳定时，角色沿已有代价场前进，或复用不可达结果。当前位置或目标越界、被封住或互不连通时，角色留在原地并返回 `unreachable`。
- 同一地图可供多个角色读取；多个角色之间的移动碰撞与占位预约由游戏层处理。若在多线程修改地图，调用方需同步读写。

## 地图与代价

CLI 读取矩形文本地图，`S` 和 `G` 分别标记唯一的起点与目标。`#` 是墙，`.` 和 `1` 的权重为 1，`2` 至 `9` 表示越来越难走的地形。C++ 接口单独接收起点和目标坐标，左上为 (0,0)。

直行代价为 10 × 进入格的权重，斜行代价为 14 × 权重。八向移动仅当两个相邻直角格均可通行时才允许沿对角线穿过。四向模式使用曼哈顿距离，八向模式使用按 10/14 缩放的八向距离。两种启发函数都以最小地形权重 1 为下界，因此可以安全地在目标出队时结束搜索。

`route` 正常运行时向标准输出写一行 JSON，包括 `status`、`path` 和可达时的 `cost`。路径由 `[x,y]` 数组组成。无路可走时输出 `{"status":"unreachable","path":[]}`，退出码为 0。地图或参数错误时向标准错误输出说明，退出码为 2。

## 接入与构建

直接复制 [gridpilot.hpp](include/gridpilot/gridpilot.hpp) 和 [MIT 许可](LICENSE)，或在已有 CMake 项目里引用版本标签：

```cmake
include(FetchContent)
FetchContent_Declare(gridpilot
    GIT_REPOSITORY https://github.com/loikura/GridPilot.git
    GIT_TAG v1.1.0)
FetchContent_MakeAvailable(gridpilot)
target_link_libraries(your_game PRIVATE GridPilot::gridpilot)
```

库仅使用 C++17 标准库。从源码构建 CLI 并运行测试：

```sh
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

[测试代码](tests/pathfinding.cpp) 在 1,000 张固定种子的随机地图上分别以四向、八向模式对照独立的 Dijkstra 实现，检查可达性、最短代价和每一步的合法性。另有动态关门、重新开放、地形代价变化、切换目标、到达后停止和不可达缓存等回归用例。

动态测试另用 9,600 个移动步对照独立 Dijkstra。在每个可达步检查「实际一步代价 + 下一格到目标的最短代价 = 走之前的最短代价」，并检查新墙、地形变化、斜行边界和不可达时原地等待。
