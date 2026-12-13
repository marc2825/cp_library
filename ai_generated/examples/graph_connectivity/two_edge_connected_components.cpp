#include <iostream>
#include "graph_connectivity/two_edge_connected_components.hpp"
int main() {
    cp::Graph<> g(5); // 三角形 0-1-2 と、橋 2-3・3-4
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 0); g.add_edge(2, 3); g.add_edge(3, 4);
    auto result = cp::two_edge_connected_components(g);
    for (int v = 0; v < 5; ++v) std::cout << result.component[v] << ' ';
    std::cout << '\n'; // 0 0 0 1 2
    std::cout << result.groups.size() << ' ' << result.forest.edge_count() << '\n'; // 3 2
    for (int idx : result.original_edge) std::cout << idx << ' '; // 橋の元の辺番号
    std::cout << '\n'; // 3 4
}
