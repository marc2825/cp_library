# 3.3 セグメント木・Fenwick Tree

0 始まり・半開区間 `[l,r)` に統一した、C++17 の区間クエリ用ライブラリです。必要なヘッダだけ include できます。まとめて使う場合は `range_query/all.hpp` を指定します。

| やりたいこと | 型・実装 | 詳細 | 図解 |
|---|---|---|---|
| 一点加算・区間和、頻度の k 番目 | [`cp::FenwickTree<T>`](../../range_query/fenwick_tree.hpp) | [API・usage](fenwick_tree.md) | [BIT と lower_bound](../../visualizations/range_query/index.html#fenwick) |
| 一点代入・区間の集約・境界探索 | [`cp::Segtree<S,op,e>`](../../range_query/segtree.hpp) | [API・usage](segtree.md) | [区間の分解](../../visualizations/range_query/index.html#segtree) |
| 区間更新・区間の集約・境界探索 | [`cp::LazySegtree<S,op,e,F,mapping,composition,id>`](../../range_query/lazy_segtree.hpp) | [API・usage](lazy_segtree.md) | [遅延・伝播](../../visualizations/range_query/index.html#lazy) |
| 区間更新・一点取得 | [`cp::DualSegtree<S,F,mapping,composition,id>`](../../range_query/dual_segtree.hpp) | [API・usage](dual_segtree.md) | [更新の合成](../../visualizations/range_query/index.html#dual) |
| 区間加算・区間和に特化 | [`cp::RangeAddRangeSumFenwickTree<T>`](../../range_query/range_add_range_sum_fenwick_tree.hpp) | [API・usage](range_add_range_sum_fenwick_tree.md) | [2 本の BIT](../../visualizations/range_query/index.html#range-bit) |

和だけなら Fenwick Tree、逆演算のない min/max や順序のある関数合成なら Segtree を選びます。区間更新が必要なら Lazy、取得が一点だけなら Dual を選べます。加算と和だけの区間操作には 2 本の BIT が簡潔です。

## 共通の契約

- `size()` は論理要素数です。長さは `0 <= n <= 100000000`、実際の上限は使用できるメモリによります。
- `0 <= p < n`、`0 <= l <= r <= n` を呼び出し側で守ります。デバッグ時は `assert` で検査します。
- 空配列・空区間に対応します。空区間の集約は単位元、更新は何もしません。一点操作は空配列には使えません。
- 演算・コピーが O(1) の場合の計算量を記載しています。文字列連結など、サイズに依存する演算ではその分増えます。
- 整数の中間値も型に収まる必要があります。signed 整数のオーバーフローを処理する機能はありません。
- Lazy と Dual の `composition(f,g)` は「古い `g` を適用してから、新しい `f`」です。

## 検証

```sh
python3 verify/run_range_query.py
python3 verify/run_range_query.py --sanitize
node verify/visualizations/range_query_model_test.js
```

8 ヘッダの単独 include と再 include（debug/release）、逆順 include、複数翻訳単位、3 使用例、5 ジャッジ形式の入出力、720 ランダム系列・154,400 操作と素朴配列の比較、20 万要素を検証します。境界探索、0 の並ぶ累積和、負数、剰余型、文字列の順序、加算／代入／アフィン変換の合成を含みます。

ジャッジ用プログラムは [`verify/range_query/`](../../verify/range_query/) にあります。Library Checker / AOJ の形式でローカル比較しています。オンライン提出による AC を表すものではありません。

旧 `data_structure/segment_tree.hpp` の `segtree` は新実装への別名です。旧 `BIT` は公開メンバ `n/bit/val` の互換性のため保持しています。新規コードはこのカテゴリの API を使ってください。

[主要資料と設計判断](references.md) / [動く C++ 使用例](../../examples/range_query/) / [説明一覧](../README.md) / [すべての図解](../../visualizations/index.html)

## Segment Tree Beats

- [Segment Tree Beats](segment_tree_beats.md) / [操作できる図解](../../visualizations/range_query/index.html#beats)

この節の項目は `python3 verify/run_advanced.py`（`--sanitize`対応）で検証します。[高度なアルゴリズムと既存項目の対応表](../advanced/README.md)。

## 動的Segtree・作用付きモノイド・二次元Fenwick/Segtree

| 機能 | 実装 | 説明・usage・計算量 | 図解 |
|---|---|---|---|
| Dynamic Segtree | [hpp](../../range_query/dynamic_segtree.hpp) | [説明](dynamic_segtree.md) | [操作](../../visualizations/range_query/index.html#dynamic_segtree) |
| Dynamic Lazy Segtree | [hpp](../../range_query/dynamic_lazy_segtree.hpp) | [説明](dynamic_lazy_segtree.md) | [操作](../../visualizations/range_query/index.html#dynamic_lazy_segtree) |
| Add/Assign/Affineと区間和モノイド | [hpp](../../range_query/range_actions.hpp) | [説明](range_actions.md) | [操作](../../visualizations/range_query/index.html#range_actions) |
| 二次元Fenwick Tree | [hpp](../../range_query/fenwick_tree_2d.hpp) | [説明](fenwick_tree_2d.md) | [操作](../../visualizations/range_query/index.html#fenwick_tree_2d) |
| 二次元Segtree | [hpp](../../range_query/segtree_2d.hpp) | [説明](segtree_2d.md) | [操作](../../visualizations/range_query/index.html#segtree_2d) |

3.1〜3.6 A項目の補完で追加したヘッダは `python3 verify/run_a_priority.py` / `--sanitize`（`make verify-a-priority`）で検証します。[検証範囲・共有設計](../a_priority/README.md) / [一次資料・問題例](../a_priority/references.md)。オンラインACは未確認です。

## 疎な動的Segtree・Rollback・永続遅延・Sortable・Range Tree・2D Dual

| 機能 | 実装 | 詳細 | 図解 |
|---|---|---|---|
| Sparse Dynamic Segtree | [hpp](../../range_query/sparse_dynamic_segtree.hpp) | [説明・usage](sparse_dynamic_segtree.md) | [操作](../../visualizations/range_query/index.html#sparse_dynamic_segtree) |
| Rollback Segtree | [hpp](../../range_query/rollback_segtree.hpp) | [説明・usage](rollback_segtree.md) | [操作](../../visualizations/range_query/index.html#rollback_segtree) |
| Persistent Lazy Segtree | [hpp](../../range_query/persistent_lazy_segtree.hpp) | [説明・usage](persistent_lazy_segtree.md) | [操作](../../visualizations/range_query/index.html#persistent_lazy_segtree) |
| Sortable Segtree | [hpp](../../range_query/sortable_segtree.hpp) | [説明・usage](sortable_segtree.md) | [操作](../../visualizations/range_query/index.html#sortable_segtree) |
| Range Tree | [hpp](../../range_query/range_tree.hpp) | [説明・usage](range_tree.md) | [操作](../../visualizations/range_query/index.html#range_tree) |
| Segtree with Fractional Cascading | [hpp](../../range_query/segtree_fractional_cascading.hpp) | [説明・usage](segtree_fractional_cascading.md) | [操作](../../visualizations/range_query/index.html#segtree_fractional_cascading) |
| 2D Dual Segtree | [hpp](../../range_query/dual_segtree_2d.hpp) | [説明・usage](dual_segtree_2d.md) | [操作](../../visualizations/range_query/index.html#dual_segtree_2d) |

検証: `python3 verify/run_b_1_6.py` / `--sanitize` / `make verify-b-1-6`。[対応範囲・検証](../b_1_6/README.md) / [一次資料](../b_1_6/references.md)。

## モノイドカタログ・多項式加算（共通基盤 F-10）

[Monoid／ActedMonoidカタログ](monoid_catalog.md)は、min/max＋個数・最大部分配列・行列・関数・一次分数・hashを既存Segtreeへ接続します。[等差数列・多項式加算と区間和](polynomial_add_sum.md)は座標のmomentを保持してLazySegtreeへ接続します。[操作できる図解](../../visualizations/range_query/index.html#monoid_catalog) / [追加分の検証](../foundation_structures/README.md)。`make verify-foundation-structures`。

## 頻度クエリ・merge/split・区間被覆（D-05・D-07・D-08）

- [D-05：Point Set Range Frequency](point_set_range_frequency.md) / [図解](../../visualizations/range_query/index.html#point_set_range_frequency)
- [D-07：Dynamic Segtree merge/split](dynamic_segtree_merge_split.md) / [図解](../../visualizations/range_query/index.html#dynamic_segtree_merge_split)
- [D-08：Segment Tree Cover](segment_tree_cover.md) / [図解](../../visualizations/range_query/index.html#segment_tree_cover)

[共通の検証・共有設計](../data_structure_extensions/README.md)。`make verify-data-structure-extensions`。

## 動的・永続・多次元データ構造（D-20〜D-35）

次の5項目は[動的・永続・多次元データ構造の検証](../data_structure_advanced/README.md)（`make verify-data-structure-advanced`）で検証しています。

- [Kinetic Segment Tree](kinetic_segtree.md)（D-22） / [図解](../../visualizations/range_query/index.html#kinetic_segtree)：整数時刻の線形値、certificate・点変更・区間最小。
- [Floor Division Segment Tree Beats](division_segment_tree_beats.md)（D-24） / [図解](../../visualizations/range_query/index.html#division_segment_tree_beats)：非負整数のfloor除算・加算・代入・sum/min/max。
- [Dynamic Wavelet Matrix](dynamic_wavelet_matrix.md)（D-28） / [図解](../../visualizations/range_query/index.html#dynamic_wavelet_matrix)：uint64の挿入・削除・点変更、rank/select・順序統計。
- [Dynamic Multidimensional Nearest Neighbor](dynamic_nearest_neighbor.md)（D-34） / [図解](../../visualizations/range_query/index.html#dynamic_nearest_neighbor)：1〜10次元、追加・削除・移動と最近傍。
- [Sparse Multidimensional Fenwick Tree](fenwick_tree_nd.md)（D-35） / [図解](../../visualizations/range_query/index.html#fenwick_tree_nd)：疎な登録座標、点加算・prefix/box和。
