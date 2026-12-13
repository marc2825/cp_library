#include <iostream>
#include "graph_connectivity/biconnected_components.hpp"
int main() {
    cp::Graph<> g(5); // 三角形 0-1-2、辺 1-3、孤立点 4
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 0); g.add_edge(1, 3);
    for (const auto& block : cp::biconnected_components(g)) {
        for (int v : block) std::cout << v << ' ';
        std::cout << '\n';
    }
}
