---
title: HL 分解（Heavy-Light Decomposition）
documentation_of: //tree/heavy_light_decomposition.hpp
---

# HL 分解（Heavy-Light Decomposition）

木の頂点を一列に並べ直し、部分木を 1 個の区間、パスを O(log N) 個の区間に分けます。セグメント木や Fenwick Tree と組み合わせて、パス・部分木への更新や集約を O(log² N) などで処理します。

[カテゴリ索引](README.md) / [実装](../../tree/heavy_light_decomposition.hpp) / [図解：pos の振り方とパスの区間](../../visualizations/tree/index.html#heavy_light_decomposition) / [グラフ・木ガイドの HLD の節](../graph_tree.md#hld-と区間の向き)

## usage

```cpp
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
```

[動く使用例](../../examples/tree/heavy_light_decomposition.cpp)。順序が意味を持つ演算（文字列の連結など）の例は [tree_hld.cpp](../../examples/tree_hld.cpp) にあります。リポジトリのルートを include パスに指定します。

使い方は 3 段階です。

1. 頂点 v の値を、配列の位置 `pos[v]` に置いてデータ構造を作る。
2. 部分木は `subtree_interval(v)` の 1 区間、パスは `path_segments(u, v)` の区間列を、それぞれデータ構造に問い合わせる。
3. 頂点 v の値の更新は、位置 `pos[v]` の 1 点更新になる。

## API・使用条件

| API / フィールド | 意味 |
|---|---|
| `HeavyLightDecomposition<T>(g, root=0)` | 無向の木・森 `g` から作る。`root` の成分から始め、残りの成分は [RootedTree](rooted_tree.md) と同じ順に根を選ぶ |
| `pos[v]` / `vertex_at[i]` | 頂点 v の位置 / 位置 i の頂点（`vertex_at[pos[v]] == v`） |
| `head[v]` / `heavy[v]` | v を含む heavy path の先頭 / v の heavy な子（なければ `-1`） |
| `tree` | 親・深さ・部分木サイズなどを持つ [RootedTree](rooted_tree.md) |
| `subtree_interval(v)` | v の部分木の位置の半開区間 `{l, r}` |
| `lca(u, v)` | 最小共通祖先。別の成分なら `-1` |
| `path_segments(u, v, edge_values=false)` | u から v へのパスを区間 `PathSegment{l, r, reversed}` の列で返す。区間は半開で、空の区間は含まない |

`PathSegment` の区間は u から v へ進む順に並びます。`reversed == true` の区間は、位置 r-1, r-2, …, l の順にたどるとパスの向きになります。和・最大値など順序に関係しない演算では `reversed` を無視してかまいません。行列積・文字列の連結など順序が意味を持つ演算では、`reversed` の区間を逆向きに集約してください。

辺に値を持たせるときは、辺 (親 p, 子 c) の値を子の位置 `pos[c]` に置き、`path_segments(u, v, true)` を使います。LCA の位置が除かれるので、パス上の辺だけが区間に入ります。`u == v` なら空の列です。

- `g` は無向で閉路がないこと。有向グラフや閉路があると `RootedTree` が `invalid_argument` を投げます。
- 森も扱えます。各成分の頂点は連続した位置に並びます。`path_segments` の u, v は同じ成分であること（assert で検査）。
- 頂点は 0 始まり。型 `T` は辺の重みの型で、`tree.distance_from_root` にだけ使います。

## 原理・計算量・注意点

前計算は時間 O(N)、空間 O(N) です。`subtree_interval` は O(1)、`lca` と `path_segments` は O(log N) です。データ構造の 1 区間あたりの操作が O(log N) なら、パスへの操作は O(log² N) になります。

各頂点で部分木が最大の子を heavy な子とし、heavy な子の辺をつないだ列（heavy path）が連続した位置に並ぶように前順で番号を振ります。根からどの頂点へ下りても、heavy でない辺を通るたびに部分木のサイズが半分以下になるので、パスは O(log N) 本の heavy path に分かれます。heavy な子を先にたどるので、部分木も連続した区間になります。

再帰は使わないので、20 万頂点のパスのような深い木でもスタックあふれは起きません。

## 使用する問題・検証

[Vertex Add Path Sum](https://judge.yosupo.jp/problem/vertex_add_path_sum)、[Vertex Add Subtree Sum](https://judge.yosupo.jp/problem/vertex_add_subtree_sum)（Fenwick Tree と組み合わせる）。

[検証入口](../../verify/run_graph_tree.py) で、ランダムな森の全頂点対について `path_segments` が素朴に求めたパスと同じ頂点列（`reversed` の向きも含む）になること、辺モードで LCA が除かれること、`lca` と部分木区間を確認しています。深い一本道では 1 区間になることも確認します。**オンライン AC は未確認**です。
