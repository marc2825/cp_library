# 3.2 Union-Find・連結性管理

| ランク | 機能 | 実装 | 詳細 | 操作できる解説 |
|---|---|---|---|---|
| S | 通常版・成分サイズ・個数 | [hpp](../../union_find/disjoint_set_union.hpp) | [説明](disjoint_set_union.md) | [図解](../../visualizations/union_find/index.html#ordinary) |
| S | 重み付き版・差分制約・矛盾判定 | [hpp](../../union_find/potentialized_disjoint_set_union.hpp) | [説明](potentialized_disjoint_set_union.md) | [図解](../../visualizations/union_find/index.html#potential) |

必要なヘッダだけ include できます。一括利用は `union_find/all.hpp`。C++17 以降、外部依存なしです。

このカテゴリの図解 17 件は [Union-Find の図解](../../visualizations/union_find/index.html) の 1 ページにまとめてあり、ページ上部のメニューで切り替えられます。

[参考資料と設計](references.md) / [通常版の使用例](../../examples/union_find/connectivity.cpp) / [重み付き版の使用例](../../examples/union_find/potential_constraints.cpp)

```sh
python3 verify/run_union_find.py
python3 verify/run_union_find.py --sanitize
```

## Rollback DSU

- [Rollback DSU](rollback_disjoint_set_union.md) / [操作できる図解](../../visualizations/union_find/index.html#rollback)

この節の項目は `python3 verify/run_advanced.py`（`--sanitize`対応）で検証します。[高度なアルゴリズムと既存項目の対応表](../advanced/README.md)。

## 永続化・成分の集約・二部判定・区間・マージ履歴

| 機能 | 実装 | 説明・usage・計算量 | 図解 |
|---|---|---|---|
| 部分永続Union-Find | [hpp](../../union_find/partially_persistent_disjoint_set_union.hpp) | [説明](partially_persistent_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#partially_persistent_disjoint_set_union) |
| 完全永続Union-Find | [hpp](../../union_find/persistent_disjoint_set_union.hpp) | [説明](persistent_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#persistent_disjoint_set_union) |
| 連結成分のモノイド集約 | [hpp](../../union_find/aggregate_disjoint_set_union.hpp) | [説明](aggregate_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#aggregate_disjoint_set_union) |
| 二部グラフ判定付きUnion-Find | [hpp](../../union_find/bipartite_disjoint_set_union.hpp) | [説明](bipartite_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#bipartite_disjoint_set_union) |
| 区間Union-Find | [hpp](../../union_find/interval_disjoint_set_union.hpp) | [説明](interval_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#interval_disjoint_set_union) |
| マージ履歴木 | [hpp](../../union_find/merge_tree.hpp) | [説明](merge_tree.md) | [操作](../../visualizations/union_find/index.html#merge_tree) |

3.1〜3.6 A項目の補完で追加したヘッダは `python3 verify/run_a_priority.py` / `--sanitize`（`make verify-a-priority`）で検証します。[検証範囲・共有設計](../a_priority/README.md) / [一次資料・問題例](../a_priority/references.md)。オンラインACは未確認です。

## 辺の削除を含む連結性・並列・動的・加算・橋の連結性

| 機能 | 実装 | 詳細 | 図解 |
|---|---|---|---|
| Offline Dynamic Connectivity（共通入口） | [hpp](../../union_find/offline_dynamic_connectivity.hpp) | [説明・usage](offline_dynamic_connectivity.md) | [操作](../../visualizations/union_find/index.html#offline_dynamic_connectivity) |
| Parallel Union-Find | [hpp](../../union_find/parallel_disjoint_set_union.hpp) | [説明・usage](parallel_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#parallel_disjoint_set_union) |
| 動的Union-Find | [hpp](../../union_find/dynamic_disjoint_set_union.hpp) | [説明・usage](dynamic_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#dynamic_disjoint_set_union) |
| 加算操作付きDSU | [hpp](../../union_find/additive_disjoint_set_union.hpp) | [説明・usage](additive_disjoint_set_union.md) | [操作](../../visualizations/union_find/index.html#additive_disjoint_set_union) |
| Incremental Bridge Connectivity | [hpp](../../union_find/incremental_bridge_connectivity.hpp) | [説明・usage](incremental_bridge_connectivity.md) | [操作](../../visualizations/union_find/index.html#incremental_bridge_connectivity) |

検証: `python3 verify/run_b_1_6.py` / `--sanitize` / `make verify-b-1-6`。[対応範囲・検証](../b_1_6/README.md) / [一次資料](../b_1_6/references.md)。

## 併合のcallback・巻き戻しデータ（D-10）

- [D-10：DSU callback / Rollback data](rollback_disjoint_set_union_with_data.md) / [図解](../../visualizations/union_find/index.html#rollback_disjoint_set_union_with_data)

[共通の検証・共有設計](../data_structure_extensions/README.md)。`make verify-data-structure-extensions`。

## 動的・永続・多次元データ構造（D-20〜D-35）

次の2項目は[動的・永続・多次元データ構造の検証](../data_structure_advanced/README.md)（`make verify-data-structure-advanced`）で検証しています。

- [非可換群上のPotentialized DSU](group_potentialized_disjoint_set_union.md)（D-20） / [図解](../../visualizations/union_find/index.html#group_potentialized_disjoint_set_union)：群の順序を保持する差分制約、矛盾判定。
- [Fully Dynamic Connectivity](fully_dynamic_connectivity.md)（D-21） / [図解](../../visualizations/union_find/index.html#fully_dynamic_connectivity)：ETTの全域森・小成分の代替辺走査、多重辺・自己ループ。
