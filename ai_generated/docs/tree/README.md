# 3.11 木アルゴリズム

木・森のアルゴリズムを `tree/` にまとめます。共有の [Graph](../../graph_basic/graph.hpp) を使い、C++17・`namespace cp`・0始まり・半開区間が基本です。必要なヘッダだけ、または `tree/all.hpp` を include します。

| 解きたいこと | 実装・API | 説明 | 図解 |
|---|---|---|---|
| 親・深さ・部分木サイズ・DFS順 | `rooted_tree.hpp` / `RootedTree<T>` | [説明](rooted_tree.md) | [図解](../../visualizations/tree/index.html#rooted) |
| LCA・祖先・距離・パス上の移動 | `doubling_lca.hpp` / `DoublingLCA<T>` | [説明](doubling_lca.md) | [図解](../../visualizations/tree/index.html#lca) |
| Euler Tour・部分木区間 | `euler_tour.hpp` / `EulerTour<T>` | [説明](euler_tour.md) | [図解](../../visualizations/tree/index.html#euler) |
| 木の直径・復元 | `diameter.hpp` / `tree_diameter` | [説明](diameter.md) | [図解](../../visualizations/tree/index.html#diameter) |
| 一意な遷移を k 回適用 | `binary_lifting.hpp` / `BinaryLifting` | [説明](binary_lifting.md) | [図解](../../visualizations/tree/index.html#lifting) |
| 子から親への基本の木DP | `tree_dp.hpp` / `tree_dp` | [説明](tree_dp.md) | [図解](../../visualizations/tree/index.html#dp) |
| 全ての頂点を根とした木DP | `rerooting.hpp` / `rerooting` | [説明](rerooting.md) | [図解](../../visualizations/tree/index.html#rerooting) |
| パス・部分木を区間に分け、セグメント木などで更新・集約する | `heavy_light_decomposition.hpp` / `HeavyLightDecomposition<T>` | [説明](heavy_light_decomposition.md) | [図解](../../visualizations/tree/index.html#heavy_light_decomposition) |
| 木の重心・重心分解（距離に関する集計） | `centroid_decomposition.hpp` / `tree_centroids`・`CentroidDecomposition<T>` | [説明](centroid_decomposition.md) | [図解](../../visualizations/tree/index.html#centroid_decomposition) |

HLD・重心分解とほかの前計算の選び方は[グラフ・木のガイド](../graph_tree.md#木の前計算を選ぶ)にまとめています。旧 `graph_theory/Tree/tree_template.hpp` も利用できます。

## 共通条件と選び方

Graph を受け取る API は無向の木・森を入力とし、有向・自己ループ・多重辺・閉路を`invalid_argument`で拒否します。根付きの処理は指定した根の成分を先に、それ以外は最小番号の頂点を根にします。距離の算術条件は [RootedTree](rooted_tree.md) に記載。連結な木を要求するのは tree_diameter・tree_center・weighted_tree_center・unrooted_tree_hash・tree_isomorphism・prufer_encode、非負の重みを要求するのは tree_diameter（assert）・weighted_tree_center・DynamicTreeDiameter（`invalid_argument`）です。prufer_encode と prufer_decode(0,…) は空を拒否します。LinkCutTree・EulerTourTree・Dynamic/Lazy Top Tree・MergeTree は Graph を受け取らず、頂点数を指定して構築します。

BinaryLifting は Graph を使わず遷移先の配列を受け取り、閉路・自己ループを許容します。`-1` は終端です。LCA が必要なら DoublingLCA、祖先や任意の遷移の反復だけなら BinaryLifting を選びます。

木DPのコールバックは `merge(S,S)->S`、`add_vertex(S,v)->R`、`lift(R,送信元→受信先の辺)->S`。S と R は別の型にできます。全方位木DPでは結合則と単位元が必要です。親側も含めて隣接順を保つので、非可換の演算にも対応します。状態の演算が重い場合はその費用を計算量に掛けます。

部分木クエリでは preorder 上の `[tin,tout)` を [Fenwick](../range_query/fenwick_tree.md) や [Segtree](../range_query/segtree.md) へ渡します。RMQ の LCA を実装したい場合は EulerTour.walk と [Sparse Table](../static_query/sparse_table.md) を組み合わせられます。

## 検証

```sh
python3 verify/run_tree.py
python3 verify/run_tree.py --sanitize
python3 verify/run_graph_tree.py --sanitize --stress
node verify/visualizations/tree_model_test.js
node verify/visualizations/tree_variants_model_test.js
node verify/visualizations/tree_browser_test.mjs --browser /path/to/chromium
```

`--compiler clang++` 等でコンパイラを変更できます。C++17・警告エラー、`tree/` の全ヘッダの単独 include（debug/release）、既存カテゴリ・旧APIとの混在、複数翻訳単位、基本7項目の使用例7本、7ジャッジ形式・336ケースを確認します。

単体検証は339個の非空な小さな森を全根で、300個のランダムな森／木を全頂点対で確認します。再帰DFS・BFSパス・全頂点部分集合・全根からのDPと比較し、文字列連結による非可換集約と辺の送受信方向も確認。終端を含む遷移表700個、uint64の境界、20万頂点のパス・星型・閉路を含みます。空・不正な木・距離超過も検査します。オンライン AC は未確認です。

図解は 25 件を [木](../../visualizations/tree/index.html) の 1 ページにまとめています。基本の 7 件は `model.js`、残りの 18 件は `variants_model.js`・`dynamic_model.js` で計算し、どれも C++ と同じ手順（DFS の隣接順、HLD で子を積む順、splay の回転、treap の優先度など）で動きます。`tree_variants_model_test.js` は C++ の出力 154 個（基本の 7 件を含む 25 件）、全探索との比較 2700 回、解説の使用例 22 個、誤った入力 45 個を確かめます。`tree_model_test.js` は1720バッチ・34238スナップショットを独立オラクルと比較します。全方位DPの各有向メッセージ・prefix/suffix、部分木区間、往復列、全DP状態、巨大なkの閉路も検査します。ブラウザの操作・入力検査・再生・リンク・390px表示は別のブラウザ検証で確認します。

[一次資料と設計判断](references.md) / [動く使用例](../../examples/tree/) / [全図解](../../visualizations/index.html)

## 仮想木・DSU on Tree・Link-Cut Tree

- [Virtual Tree](virtual_tree.md) / [操作できる図解](../../visualizations/tree/index.html#virtual_tree)
- [DSU on Tree](dsu_on_tree.md) / [操作できる図解](../../visualizations/tree/index.html#dsu_on_tree)
- [Link-Cut Tree](link_cut_tree.md) / [操作できる図解](../../visualizations/tree/index.html#link_cut_tree)

この節の項目は `python3 verify/run_advanced.py`（`--sanitize`対応）で検証します。[高度なアルゴリズムと既存項目の対応表](../advanced/README.md)。

## 木のハッシュ

| 機能 | 実装 | 説明・使用例 | 図解 |
|---|---|---|---|
| 木のハッシュ | [hpp](../../tree/tree_hash.hpp) | [説明](tree_hash.md) | [操作](../../visualizations/tree/index.html#tree_hash) |

`python3 verify/run_graph_a.py` / `--sanitize`（`make verify-graph-a`）で検証します。[検証範囲・共有設計](../graph_a/README.md) / [一次資料と問題例](../graph_a/references.md)。オンラインACは未確認です。

## Top Tree・動的森・木の構造

[全体の対応範囲・比較検証](../b_7_11/README.md) / [一次資料・設計判断](../b_7_11/references.md)。`make verify-b-7-11`でまとめて検証します。

| API | 説明・条件 | 操作できる図解 |
|---|---|---|
| [static_top_tree.hpp](../../tree/static_top_tree.hpp) | [Static Top Tree](static_top_tree.md) | [図解](../../visualizations/tree/index.html#static_top_tree) |
| [link_cut_tree.hpp](../../tree/link_cut_tree.hpp) | [Link-Cut Tree（動的森の例）](link_cut_tree_b.md) | [図解](../../visualizations/tree/index.html#link_cut_tree) |
| [euler_tour_tree.hpp](../../tree/euler_tour_tree.hpp) | [Euler Tour Tree](euler_tour_tree.md) | [図解](../../visualizations/tree/index.html#euler_tour_tree) |
| [dynamic_rerooting.hpp](../../tree/dynamic_rerooting.hpp) | [動的木DP（Rerooting対応）](dynamic_rerooting.md) | [図解](../../visualizations/tree/index.html#dynamic_rerooting) |
| [tree_isomorphism.hpp](../../tree/tree_isomorphism.hpp) | [木の同型判定](tree_isomorphism.md) | [図解](../../visualizations/tree/index.html#tree_isomorphism) |
| [tree_distance_distribution.hpp](../../tree/tree_distance_distribution.hpp) | [木の距離分布](tree_distance_distribution.md) | [図解](../../visualizations/tree/index.html#tree_distance_distribution) |
| [contour_query.hpp](../../tree/contour_query.hpp) | [Contour Query](contour_query.md) | [図解](../../visualizations/tree/index.html#contour_query) |
| [dynamic_tree_diameter.hpp](../../tree/dynamic_tree_diameter.hpp) | [動的木直径](dynamic_tree_diameter.md) | [図解](../../visualizations/tree/index.html#dynamic_tree_diameter) |
| [merge_tree.hpp](../../tree/merge_tree.hpp) | [木上のマージ過程](merge_tree.md) | [図解](../../visualizations/union_find/index.html#merge_tree) |

## 木の中心・Prüfer 符号・動的 Top Tree

[木の中心](tree_center.md)・[Prüfer 符号](prufer_code.md)・[根変更時の部分木](rerooted_subtree.md)・[Dynamic Top Tree](dynamic_top_tree.md)・[Lazy Top Tree](lazy_top_tree.md)・[動的部分木集約](dynamic_subtree_aggregate.md)・[Fully Dynamic Tree DP](fully_dynamic_tree_dp.md)。[API・検証の一覧](../tree_extensions/README.md) / [図解](../../visualizations/tree/index.html#tree_center)。`make verify-tree-extensions`でまとめて検証できます。
