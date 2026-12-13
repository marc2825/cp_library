---
title: グリッド上の BFS（grid_bfs）
documentation_of: //basic_utility/grid_bfs.hpp
---

# グリッド上の BFS（grid_bfs）

文字列の配列で表したグリッドで、指定したマスから上下左右に 1 マスずつ動くときの最短手数を全マスについて求めます。壁の文字（既定は `'#'`）のマスには入りません。

[カテゴリ索引](README.md) / [操作できる図解（grid の BFS）](../../visualizations/basic_utility/index.html#grid) / [実装](../../basic_utility/grid_bfs.hpp) / [グリッド共通処理（近傍・回転・転置）](grid.md)

## usage

```cpp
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
```

出力:

```text
0 1 -1 7 
1 -1 -1 6 
2 3 4 5 
```

[動く使用例](../../examples/basic_utility/grid_bfs.cpp)。リポジトリのルートを include パスに指定します。

## API・使用条件

`grid_bfs(grid, row, col, blocked='#')` は `vector<vector<int>>` を返します。`dist[r][c]` が (row, col) から (r, c) への最短手数で、たどり着けないマスと壁のマスは `-1` です。

- 座標は (行, 列) の 0 始まりです。`grid[r][c]` の順に添字を付けます。
- 各行の長さはそろっていること。そろっていなければ `invalid_argument` を投げます（[grid_shape](grid.md) で検査）。
- 始点がグリッドの外なら `out_of_range`。始点が壁ならすべて `-1` です。
- 空のグリッド（行が 0 個）は空の配列を返します。列が 0 個のときは行数分の空の行を返します。
- マスの数が `int` の範囲を超えると `length_error` を投げます。
- 動ける方向は上下左右の 4 方向です。斜めにも動く場合や、マスごとにコストがある場合は、[grid.md](grid.md) の `neighbors8` などで隣接を作り、[グラフの BFS・Dijkstra](../graph_basic/README.md) を使います。

旧名 `Grid_BFS`（`graph_theory/grid_bfs.hpp`）と旧パス `graph/grid_bfs.hpp` も同じ関数を読み込みます。

## 原理・計算量・注意点

時間 O(HW)、空間 O(HW)（H は行数、W は列数）。始点から幅優先探索で、近いマスから順に手数を確定します。

## 使用する問題・検証

AtCoder の迷路の最短路（ABC 007 C「幅優先探索」など）。

[検証入口](../../verify/run_foundation_tools.py) で、3×3 のグリッドの壁の置き方 512 通りすべてと全始点について、Floyd–Warshall で求めた距離と一致することを確認しています。空のグリッド・列が 0 個のグリッド・始点が壁の場合も確認します。**オンライン AC は未確認**です。
