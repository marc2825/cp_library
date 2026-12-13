#include <iostream>
#include <vector>
#include "range_query/fenwick_tree.hpp"
#include "tree/heavy_light_decomposition.hpp"
int main() {
    cp::Graph<> g(5);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(1, 3); g.add_edge(3, 4);
    cp::HeavyLightDecomposition<> hld(g, 0);
    std::vector<long long> value{5, 1, 4, 2, 3};
    cp::FenwickTree<long long> bit(5);
    for (int v = 0; v < 5; ++v) bit.add(hld.pos[v], value[v]);
    auto path_sum = [&](int u, int v) {
        long long sum = 0;
        for (auto segment : hld.path_segments(u, v)) sum += bit.sum(segment.l, segment.r);
        return sum;
    };
    auto [l, r] = hld.subtree_interval(1);
    std::cout << path_sum(0, 4) << ' ' << bit.sum(l, r) << '\n'; // 11 10
    bit.add(hld.pos[3], 10); // 頂点 3 の値に 10 を足す
    std::cout << path_sum(2, 4) << ' ' << hld.lca(2, 4) << '\n'; // 20 1
}
