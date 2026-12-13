#include <iostream>
#include <string>
#include <vector>
#include "basic_utility/grid_bfs.hpp"
int main() {
    std::vector<std::string> grid{"..#.", ".##.", "...."};
    auto dist = cp::grid_bfs(grid, 0, 0); // (行 0, 列 0) から
    for (const auto& row : dist) {
        for (int d : row) std::cout << d << ' ';
        std::cout << '\n';
    }
}
