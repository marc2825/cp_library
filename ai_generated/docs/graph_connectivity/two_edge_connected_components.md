---
title: 2 重辺連結成分分解
documentation_of: //graph_connectivity/two_edge_connected_components.hpp
---

# 2 重辺連結成分分解

無向グラフを、橋（取り除くと連結成分が増える辺）で切り分けた成分に分けます。同じ成分の 2 頂点は、どの 1 本の辺を取り除いても行き来できます。成分を 1 頂点に縮めると橋だけが残り、森になります。

[カテゴリ索引](README.md) / [実装](../../graph_connectivity/two_edge_connected_components.hpp) / [橋の列挙](bridges.md) / [LowLink](low_link.md) / [図解：橋の判定（橋を除いた残りが成分）](../../visualizations/graph_connectivity/index.html#bridges)

## usage

```cpp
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
```

[動く使用例](../../examples/graph_connectivity/two_edge_connected_components.cpp)。リポジトリのルートを include パスに指定します。

## API・使用条件

`two_edge_connected_components(g)` は `TwoEdgeConnectedComponentsResult<T>` を返します。

| フィールド | 意味 |
|---|---|
| `component[v]` | 頂点 v の成分番号（0 始まり） |
| `groups[c]` | 成分 c の頂点の列 |
| `forest` | 成分を頂点とし、橋を辺とする `Graph<T>`（重みは元の辺の重み） |
| `original_edge[i]` | `forest` の辺 i に対応する元の辺番号（橋の辺番号を昇順に並べたもの） |

- `g` は無向グラフ。重みは成分の分け方に関係しません。
- 多重辺と自己ループを扱えます。同じ 2 頂点を結ぶ辺が 2 本以上あれば、それらは橋になりません。自己ループは橋になりません。
- 非連結でもかまいません。孤立点は 1 頂点だけの成分です。`forest` の連結成分の数は `g` の連結成分の数と同じです。
- 成分番号の付け方と `groups[c]` の中の順番は決めていません。

橋だけが要るなら [`bridges(g)`](bridges.md)、関節点も同時に要るなら [`low_link(g)`](low_link.md) を使います。頂点を取り除く場合（2 重頂点連結成分）は [biconnected_components](biconnected_components.md) と [Block-Cut Tree](block_cut_tree.md) です。

## 原理・計算量・注意点

時間 O(V+E)、空間 O(V+E) です。

[LowLink](low_link.md) で橋を求め、橋を通らない辺だけで連結成分を数えます。その後、橋ごとに両端の成分を結ぶ辺を `forest` に加えます。再帰は使いません。

## 使用する問題・検証

[Two-Edge-Connected Components](https://judge.yosupo.jp/problem/two_edge_connected_components)。

[検証入口](../../verify/run_graph_tree.py) で、多重辺・自己ループを含む 8 頂点以下のランダムなグラフについて確認しています。各辺を取り除いて連結成分が増えるかどうかで橋を素朴に求め、すべての橋を取り除いた後も同じ成分に残る 2 頂点の組が `component` と一致すること、`original_edge` が橋の列と一致すること、`forest` の連結成分の数を確認します。**オンライン AC は未確認**です。
