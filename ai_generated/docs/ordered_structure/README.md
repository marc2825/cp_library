# 3.5 平衡二分探索木・永続データ構造

基本の入口は、標準連想コンテナの典型操作と、座標圧縮＋BIT による順位管理です。C++17、`namespace cp`、0 始まりの順位を使います。必要なヘッダだけ include でき、まとめる場合は `ordered_structure/all.hpp` を指定します。

| やりたいこと | 入口 | 説明 | 図解 |
|---|---|---|---|
| set/map/multiset の挿入・検索・削除、前後の要素 | [`ordered_associative.hpp`](../../ordered_structure/ordered_associative.hpp) | [典型操作・計算量・usage](ordered_associative.md) | [標準コンテナ](../../visualizations/ordered_structure/index.html#set) |
| 元の値を残して座標圧縮、値域の境界を探す | [`CoordinateCompression<T,Compare>`](../../ordered_structure/coordinate_compression.hpp) | [説明・usage](coordinate_compression.md) | [座標と添字](../../visualizations/ordered_structure/index.html#compression) |
| 重複を含む個数・順位・k 番目・前後検索 | [`CompressedOrderStatistics<T,Compare>`](../../ordered_structure/compressed_order_statistics.hpp) | [説明・usage](compressed_order_statistics.md) | [頻度・BIT・k 番目](../../visualizations/ordered_structure/index.html#statistics) |

値が逐次増える前後検索には std::set/map/multiset を使います。挿入される値を先に集められ、順位や k 番目も必要なら圧縮＋BIT を選べます。標準コンテナをラップし直さず、そのまま使える補助関数と使用例を用意しています。

このカテゴリの図解 30 件は [平衡二分探索木・永続データ構造の図解](../../visualizations/ordered_structure/index.html) の 1 ページにまとめてあり、ページ上部のメニューで切り替えられます。

## 共通の契約

- 順序・同値判定は比較器に従います。同値は `!comp(x,y) && !comp(y,x)` であり、T の `==` は不要です。
- 既定は `std::less<T>`。greater なら降順です。「前／後」「未満／以下」は比較器が定める順序で解釈します。
- 標準コンテナの補助検索は、見つからない場合にそのコンテナの end() を返します。圧縮版の k 番目・前後検索は optional を返します。-1 の値そのものも格納できます。
- 比較・値のコピーが O(1) の場合の計算量を記載します。文字列等ではその分増えます。
- 圧縮版は登録済みの座標に対してのみ挿入できます。**問い合わせの閾値は未登録でも使えます。**
- BIT の頻度は非負の long long。個数不足・負の個数・総数の上限超過は false を返し、内容を変更しません。

## 検証

```sh
python3 verify/run_ordered_structure.py
python3 verify/run_ordered_structure.py --sanitize
node verify/visualizations/ordered_structure_model_test.js
node verify/visualizations/ordered_structure_variants_model_test.js
```

全ヘッダの単独／重複 include（debug/release）、逆順 include、複数翻訳単位、3 使用例、4 ジャッジ用プログラムを確認します。5 座標の頻度 0/1/2 を昇順・降順で全探索した 486 状態、400 ランダム履歴・152,000 更新操作と素朴な列を比較します。

空集合、未登録値、同値、個数不足、k の範囲外、const 検索、異種キー検索、コピーできない mapped 型での検索・削除、カスタム比較器、デフォルト構築／大小・等値演算子のない値型、LLONG_MAX の個数、20 万座標を含みます。オンライン提出による AC を表すものではありません。

[動く使用例](../../examples/ordered_structure/) / [検証プログラム](../../verify/ordered_structure/) / [参考資料・設計判断](references.md) / [すべての図解](../../visualizations/index.html)

## 永続セグメント木・永続順序統計・Implicit Treap

- [Persistent Segment Tree](persistent_segment_tree.md) / [操作できる図解](../../visualizations/ordered_structure/index.html#persistent_segment_tree)
- [Persistent Order Statistics](persistent_order_statistics.md) / [操作できる図解](../../visualizations/ordered_structure/index.html#persistent_order_statistics)
- [Implicit Treap](implicit_treap.md) / [操作できる図解](../../visualizations/ordered_structure/index.html#implicit_treap)

この節の項目は `python3 verify/run_advanced.py`（`--sanitize`対応）で検証します。[高度なアルゴリズムと既存項目の対応表](../advanced/README.md)。

## Treap・RBST・Ordered Set・永続Stack/Queue

| 機能 | 実装 | 説明・usage・計算量 | 図解 |
|---|---|---|---|
| Treap | [hpp](../../ordered_structure/treap.hpp) | [説明](treap.md) | [操作](../../visualizations/ordered_structure/index.html#treap) |
| RBST | [hpp](../../ordered_structure/rbst.hpp) | [説明](rbst.md) | [操作](../../visualizations/ordered_structure/index.html#rbst) |
| Ordered Set | [hpp](../../ordered_structure/ordered_set.hpp) | [説明](ordered_set.md) | [操作](../../visualizations/ordered_structure/index.html#ordered_set) |
| Lazy Reversible Treap | [hpp](../../ordered_structure/lazy_reversible_treap.hpp) | [説明](lazy_reversible_treap.md) | [操作](../../visualizations/ordered_structure/index.html#lazy_reversible_treap) |
| 永続Stack | [hpp](../../ordered_structure/persistent_stack.hpp) | [説明](persistent_stack.md) | [操作](../../visualizations/ordered_structure/index.html#persistent_stack) |
| 永続Queue | [hpp](../../ordered_structure/persistent_queue.hpp) | [説明](persistent_queue.md) | [操作](../../visualizations/ordered_structure/index.html#persistent_queue) |

3.1〜3.6 A項目の補完で追加したヘッダは `python3 verify/run_a_priority.py` / `--sanitize`（`make verify-a-priority`）で検証します。[検証範囲・共有設計](../a_priority/README.md) / [一次資料・問題例](../a_priority/references.md)。オンラインACは未確認です。

## Splay・赤黒木・重み平衡木・永続平衡BST・ヒープ

| 機能 | 実装 | 詳細 | 図解 |
|---|---|---|---|
| Splay Tree | [hpp](../../ordered_structure/splay_tree.hpp) | [説明・usage](splay_tree.md) | [操作](../../visualizations/ordered_structure/index.html#splay_tree) |
| Red-Black Tree | [hpp](../../ordered_structure/red_black_tree.hpp) | [説明・usage](red_black_tree.md) | [操作](../../visualizations/ordered_structure/index.html#red_black_tree) |
| Weight-Balanced Tree | [hpp](../../ordered_structure/weight_balanced_tree.hpp) | [説明・usage](weight_balanced_tree.md) | [操作](../../visualizations/ordered_structure/index.html#weight_balanced_tree) |
| Lazy Balanced BST（共通入口） | [hpp](../../ordered_structure/lazy_balanced_bst.hpp) | [説明・usage](lazy_balanced_bst.md) | [操作](../../visualizations/ordered_structure/index.html#lazy_balanced_bst) |
| 永続平衡BST | [hpp](../../ordered_structure/persistent_balanced_bst.hpp) | [説明・usage](persistent_balanced_bst.md) | [操作](../../visualizations/ordered_structure/index.html#persistent_balanced_bst) |
| Skew Heap | [hpp](../../ordered_structure/skew_heap.hpp) | [説明・usage](skew_heap.md) | [操作](../../visualizations/ordered_structure/index.html#skew_heap) |
| Leftist Heap | [hpp](../../ordered_structure/leftist_heap.hpp) | [説明・usage](leftist_heap.md) | [操作](../../visualizations/ordered_structure/index.html#leftist_heap) |
| Radix Heap（共通入口） | [hpp](../../ordered_structure/radix_heap.hpp) | [説明・usage](radix_heap.md) | [操作](../../visualizations/ordered_structure/index.html#radix_heap) |
| Erasable Priority Queue | [hpp](../../ordered_structure/erasable_priority_queue.hpp) | [説明・usage](erasable_priority_queue.md) | [操作](../../visualizations/ordered_structure/index.html#erasable_priority_queue) |

検証: `python3 verify/run_b_1_6.py` / `--sanitize` / `make verify-b-1-6`。[対応範囲・検証](../b_1_6/README.md) / [一次資料](../b_1_6/references.md)。

## 両端優先度付きキュー・永続Leftist Heap（D-02・D-06）

- [D-02：Double-Ended Priority Queue](double_ended_priority_queue.md) / [図解](../../visualizations/ordered_structure/index.html#double_ended_priority_queue)
- [D-06：Persistent Leftist Heap](persistent_leftist_heap.md) / [図解](../../visualizations/ordered_structure/index.html#persistent_leftist_heap)

[共通の検証・共有設計](../data_structure_extensions/README.md)。`make verify-data-structure-extensions`。

## 動的・永続・多次元データ構造（D-20〜D-35）

次の5項目は[動的・永続・多次元データ構造の検証](../data_structure_advanced/README.md)（`make verify-data-structure-advanced`）で検証しています。

- [RBST-based Segment Tree](rbst_segment_tree.md)（D-23） / [図解](../../visualizations/ordered_structure/index.html#rbst_segment_tree)：動的列の点更新・区間積・反転・split/concat。
- [Dynamic Rank/Select Bit Vector](dynamic_bit_vector.md)（D-29） / [図解](../../visualizations/ordered_structure/index.html#dynamic_bit_vector)：挿入・削除・rank/select、ノードを再利用。
- [Measured Persistent Finger Tree](finger_tree.md)（D-30） / [図解](../../visualizations/ordered_structure/index.html#finger_tree)：計測付き永続2–3木、両端・split/concat。
- [Partially Retroactive Priority Queue](partially_retroactive_priority_queue.md)（D-31） / [図解](../../visualizations/ordered_structure/index.html#partially_retroactive_priority_queue)：bridge法、登録時刻で過去操作を編集、更新O(log m)。
- [Fully Persistent Lazy RBST](persistent_lazy_rbst.md)（D-32） / [図解](../../visualizations/ordered_structure/index.html#persistent_lazy_rbst)：完全永続の列、monoid作用・反転、過去版の分岐。
