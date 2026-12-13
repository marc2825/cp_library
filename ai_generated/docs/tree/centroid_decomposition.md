---
title: 木の重心・重心分解
documentation_of: //tree/centroid_decomposition.hpp
---

# 木の重心・重心分解

木の重心（取り除くと残りの各成分が半分以下になる頂点）を求めます。重心分解は、重心を取り除いて残った成分ごとに同じことを繰り返し、深さ O(log N) の「重心分解木」を作ります。木上の距離に関する集計（距離 K 以下の頂点対の数、最も近い印付き頂点など）を、各頂点の O(log N) 個の祖先に分けて処理するときに使います。

[カテゴリ索引](README.md) / [実装](../../tree/centroid_decomposition.hpp) / [図解：重心を選んで成分を分ける手順](../../visualizations/tree/index.html#centroid_decomposition) / [グラフ・木ガイドの重心の節](../graph_tree.md#euler-tour直径重心)

## usage

```cpp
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
```

[動く使用例](../../examples/tree/centroid_decomposition.cpp)。リポジトリのルートを include パスに指定します。重心分解を使う具体的なクエリの例として、距離帯の和・加算を扱う [Contour Query](contour_query.md) があります。

## API・使用条件

| API / フィールド | 意味 |
|---|---|
| `tree_centroids(g)` | 各連結成分の重心（成分ごとに 1 個か 2 個）を頂点番号の昇順で返す |
| `CentroidDecomposition<T>(g)` | 無向の木・森 `g` の重心分解を作る。`g` は変更しない |
| `parent[v]` | 重心分解木での v の親。各成分の最初の重心は `-1` |
| `level[v]` | 重心分解木での v の深さ（最初の重心が 0）。O(log N) 以下 |
| `component_size[v]` | v を重心として選んだときの成分の頂点数 |
| `roots` | 各連結成分で最初に選んだ重心 |

重心分解木で u と v の共通祖先のうち最も深いもの c は、元の木の u-v パス上にあります。そのため u-v 間の距離は「u から c」と「c から v」の和に分けられ、各頂点について祖先 c ごとに距離を前計算しておくと、パスを全部たどらずに集計できます。

- `g` は無向で閉路がないこと。有向グラフや閉路があると `invalid_argument` を投げます（[RootedTree](rooted_tree.md) で検査）。
- 森も扱えます。成分ごとに独立した重心分解木になり、`roots` の要素数が成分数になります。
- 辺の重みは重心の選び方に影響しません。型 `T` は `Graph<T>` に合わせるためのものです。
- 重心が 2 個ある成分で `CentroidDecomposition` がどちらを選ぶかは決めていません。

## 原理・計算量・注意点

`tree_centroids` は時間 O(N)。`CentroidDecomposition` の構築は時間 O(N log N)、空間 O(N) です。

重心を取り除くと各成分の頂点数は半分以下になるので、どの頂点も O(log N) 回しか成分に含まれません。各段で成分の頂点を走査して部分木サイズを求め、重心を見つけて取り除きます。再帰は使わず、作業をスタックに積んで処理するので、深い木でもスタックあふれは起きません。

## 使用する問題・検証

[Frequency Table of Tree Distance](https://judge.yosupo.jp/problem/frequency_table_of_tree_distance)（重心分解と畳み込み）、[Vertex Add Range Contour Sum on Tree](https://judge.yosupo.jp/problem/vertex_add_range_contour_sum_on_tree)。

[検証入口](../../verify/run_graph_tree.py) で、ランダムな森について次を確認しています。

- `tree_centroids`：各頂点を取り除いたときの最大成分を素朴に数え、半分以下になる頂点の集合と一致すること。
- `CentroidDecomposition`：選んだ重心ごとに成分の頂点数が `component_size` と一致し、取り除いた後の各成分が半分以下であること、`level` が親の深さ + 1 であること、`roots` の要素数が成分数と一致すること。
- 2 万頂点の一本道（`--stress` では 20 万頂点）でも `level` の最大値が 20 未満であること。

**オンライン AC は未確認**です。
