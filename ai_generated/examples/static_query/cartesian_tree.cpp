#include <iostream>
#include <vector>
#include "static_query/cartesian_tree.hpp"
int main() {
    std::vector<int> a{3, 1, 4, 1, 5, 9, 2, 6};
    cp::CartesianTree<int> tree(a); // 最小値が根。同じ値は最左が上
    std::cout << tree.root << '\n';
    for (int v = 0; v < tree.size(); ++v) std::cout << tree.parent[v] << ' ';
    std::cout << '\n';
    cp::CartesianTree<int> rightmost(a, cp::CartesianTreeTieBreak::rightmost);
    cp::MaxCartesianTree<int> max_tree(a); // 最大値が根
    std::cout << rightmost.root << ' ' << max_tree.root << '\n';
}
