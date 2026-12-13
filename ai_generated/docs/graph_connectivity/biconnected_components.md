---
title: 2 重頂点連結成分（ブロック）
documentation_of: //graph_connectivity/biconnected_components.hpp
---

# 2 重頂点連結成分（ブロック）

無向グラフを、どの 1 頂点を取り除いても内部が連結のまま残る極大な部分（ブロック）に分けます。関節点は複数のブロックに属します。ブロックと元の頂点の所属関係を森にしたいときは [Block-Cut Tree](block_cut_tree.md) を使います。

[カテゴリ索引](README.md) / [実装](../../graph_connectivity/biconnected_components.hpp) / [Block-Cut Tree](block_cut_tree.md) / [LowLink](low_link.md) / [図解：辺のスタックでブロックを切り出す](../../visualizations/graph_connectivity/index.html#block_cut_tree)

## usage

```cpp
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
```

出力:

```text
1 3 
2 0 1 
4 
```

[動く使用例](../../examples/graph_connectivity/biconnected_components.cpp)。リポジトリのルートを include パスに指定します。

## API・使用条件

`biconnected_components(g)` は各ブロックの頂点の列 `vector<vector<int>>` を返します。同じヘッダの `block_cut_forest(g)` は、このブロックと所属関係の森をまとめて返します（[Block-Cut Tree](block_cut_tree.md)）。

- `g` は無向グラフ。重みは関係しません。非連結でもかまいません。
- 橋は 2 頂点のブロック、辺を持たない孤立点は 1 頂点のブロックになります。
- 多重辺を扱えます。自己ループは頂点の連結性に関係しないので無視します。
- ブロックの順番とブロック内の頂点の順番は決めていません。比較するときは並べ替えてください。

## 原理・計算量・注意点

時間 O(V+E)、空間 O(V+E) です。

[LowLink](low_link.md) の `ord`・`low` を使い、DFS で通った辺をスタックに積みます。子 c から親 p へ戻るとき `low[c] >= ord[p]` なら、p-c の辺までスタックから取り出した辺の端点が 1 つのブロックです。再帰は使わないので、深いグラフでもスタックあふれは起きません。

## 使用する問題・検証

[Biconnected Components](https://judge.yosupo.jp/problem/biconnected_components)。

[検証入口](../../verify/run_graph_tree.py) で、多重辺・自己ループを含む 8 頂点以下のランダムなグラフについて、素朴に求めたブロックと（並べ替えた上で）一致することを確認しています。2 万頂点の一本道（`--stress` では 20 万頂点）で、ブロックが辺の数だけできることも確認します。**オンライン AC は未確認**です。
