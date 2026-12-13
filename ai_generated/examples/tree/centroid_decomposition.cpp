#include <iostream>
#include "tree/centroid_decomposition.hpp"
int main() {
    cp::Graph<> g(7); // パス 0-1-2-3-4-5-6
    for (int v = 0; v + 1 < 7; ++v) g.add_edge(v, v + 1);
    for (int c : cp::tree_centroids(g)) std::cout << c << ' ';
    std::cout << '\n'; // 3
    cp::CentroidDecomposition<> cd(g);
    int root = cd.roots[0];
    std::cout << root << ' ' << cd.component_size[root] << '\n'; // 3 7
    // 重心分解木での v の祖先は O(log N) 個。距離に関するクエリはこれを順にたどる。
    for (int c = 6; c != -1; c = cd.parent[c]) std::cout << c << ':' << cd.level[c] << ' ';
    std::cout << '\n'; // 6:2 5:1 3:0
}
