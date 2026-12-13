# 3.1 基本ユーティリティ・探索

C++17、namespace cp。共通入口は `basic_utility/all.hpp`。各ヘッダを単独でincludeできます。[図解 43 件](../../visualizations/basic_utility/index.html)（整数 k 乗根と商の列挙の 2 件は[基本数論の図解](../../visualizations/number_theory_basic/index.html#integer_kth_root)）。

[V-05：デバッグ出力](debug.md)：コンテナ・tuple・任意型の整形と、提出時に引数評価ごと消すCP_DEBUG。[図解](../../visualizations/development/index.html#debug)。`make verify-development-runtime`。

## 探索・列挙・順列・時刻列のユーティリティ（U-01〜U-11・U-20〜U-22）

[14項目の対応範囲・検証](../utility_search/README.md)。`make verify-utility-search`。

| ID | 説明・API | 図解 |
|---|---|---|
| U-01 | [尺取り法](two_pointers.md) | [操作](../../visualizations/basic_utility/index.html#two_pointers) |
| U-02 | [最大部分配列和・区間復元](maximum_subarray.md) | [操作](../../visualizations/basic_utility/index.html#maximum_subarray) |
| U-03 | [重複付き動的MEX](dynamic_mex.md) | [操作](../../visualizations/basic_utility/index.html#dynamic_mex) |
| U-04 | [半分全列挙・部分和の個数と復元](meet_in_the_middle.md) | [操作](../../visualizations/basic_utility/index.html#meet_in_the_middle) |
| U-05 | [順列の合成・逆・サイクル・符号・冪](permutation.md) | [操作](../../visualizations/basic_utility/index.html#permutation) |
| U-06 | [黄金分割探索・整数フィボナッチ探索](unimodal_search.md) | [操作](../../visualizations/basic_utility/index.html#unimodal_search) |
| U-07 | [集合・多重集合ハッシュ](collection_hash.md) | [操作](../../visualizations/basic_utility/index.html#collection_hash) |
| U-08 | [順列木・共通区間分解](permutation_tree.md) | [操作](../../visualizations/basic_utility/index.html#permutation_tree) |
| U-09 | [括弧列・順序木・辞書順k番目](parentheses.md) | [操作](../../visualizations/basic_utility/index.html#parentheses) |
| U-10 | [整数分割の列挙](integer_partitions.md) | [操作](../../visualizations/basic_utility/index.html#integer_partitions) |
| U-11 | [集合分割・Restricted Growth列挙](set_partitions.md) | [操作](../../visualizations/basic_utility/index.html#set_partitions) |
| U-20 | [部分永続配列と最初の成立時刻の探索](partial_persistent_search.md) | [操作](../../visualizations/basic_utility/index.html#partial_persistent_search) |
| U-21 | [過去の操作を編集する時刻列](retroactive_operations.md) | [操作](../../visualizations/basic_utility/index.html#retroactive_operations) |
| U-22 | [特殊な整数の昇順列挙](special_integer_enumeration.md) | [操作](../../visualizations/basic_utility/index.html#special_integer_enumeration) |

## 共通基盤：modint・FastIO・安全な整数演算（F-01〜F-07）

[対応範囲・検証](foundation.md) / [一次資料](references.md)。`make verify-foundation` / `python3 verify/run_foundation.py --sanitize`。

| ID | 機能 | 実装 | 図解 |
|---|---|---|---|
| F-01 | [固定法modint](static_modint.md) | [hpp](../../basic_utility/static_modint.hpp) | [操作](../../visualizations/basic_utility/index.html#static_modint) |
| F-02 | [実行時法modint](dynamic_modint.md) | [hpp](../../basic_utility/dynamic_modint.hpp) | [操作](../../visualizations/basic_utility/index.html#dynamic_modint) |
| F-03 | [Barrett Reduction](barrett_reduction.md) | [hpp](../../basic_utility/barrett_reduction.hpp) | [操作](../../visualizations/basic_utility/index.html#barrett_reduction) |
| F-04 | [Montgomery Reduction・64bit modint](montgomery_modint.md) | [hpp](../../basic_utility/montgomery_modint.hpp) | [操作](../../visualizations/basic_utility/index.html#montgomery_modint) |
| F-05 | [2^61−1 modint](modint61.md) | [hpp](../../basic_utility/modint61.hpp) | [操作](../../visualizations/basic_utility/index.html#modint61) |
| F-06 | [共通FastIO](fast_io.md) | [hpp](../../basic_utility/fast_io.hpp) | [操作](../../visualizations/basic_utility/index.html#fast_io) |
| F-07 | [安全な整数演算](safe_integer.md) | [hpp](../../basic_utility/safe_integer.hpp) | [操作](../../visualizations/basic_utility/index.html#safe_integer) |

## 共通基盤：ハッシュとハッシュマップ（F-08）

[seed付き複合キーハッシュ](seeded_hash.md) / [Open Addressing Hash Map](hash_map.md) / [操作できる図解](../../visualizations/basic_utility/index.html#hash_map)。整数・pair・tuple・列のhash、衝突・削除・再構築、固定seedでの再現に対応します。[検証範囲](../foundation_structures/README.md)。`make verify-foundation-structures`。

## 共通基盤：多倍長整数（F-11）

[多倍長整数BigInt](big_integer.md) / [図解](../../visualizations/basic_utility/index.html#big_integer)。Boostヘッダが必要な符号付き任意精度整数です。加減乗除・剰余・GCD・LCM、厳密な10進／16進変換、128bitまでの範囲検査付き変換を扱います。入力1万桁・積2万桁まで独立比較。`make verify-big-integer`。

## 共通基盤：有理数・Arena・ビット演算・グリッド・Rollback配列・基数ソート（F-12〜F-17）

[対応範囲・検証](../foundation_tools/README.md)。`make verify-foundation-tools`。

| ID | 説明・API | 図解 |
|---|---|---|
| F-12 | [多倍長有理数](big_rational.md) | [操作](../../visualizations/basic_utility/index.html#big_rational) |
| F-13 | [型付きArena](arena.md) | [操作](../../visualizations/basic_utility/index.html#arena) |
| F-14 | [ビット演算・固定popcount列挙](bit_operations.md) | [操作](../../visualizations/basic_utility/index.html#bit_operations) |
| F-15 | [グリッド共通処理](grid.md) | [操作](../../visualizations/basic_utility/index.html#grid) |
| — | [グリッド上の BFS（grid_bfs）](grid_bfs.md) | [操作](../../visualizations/basic_utility/index.html#grid) |
| F-16 | [Rollback配列](rollback_array.md) | [操作](../../visualizations/basic_utility/index.html#rollback_array) |
| F-17 | [安定基数ソート](radix_sort.md) | [操作](../../visualizations/basic_utility/index.html#radix_sort) |

## 循環列・区間・列挙・ダブリング

| 機能 | 実装 | 説明・usage・計算量 | 図解 |
|---|---|---|---|
| 循環列の操作 | [hpp](../../basic_utility/cyclic_sequence.hpp) | [説明](cyclic_sequence.md) | [操作](../../visualizations/basic_utility/index.html#cyclic_sequence) |
| 区間のマージ・分割 | [hpp](../../basic_utility/interval_operations.hpp) | [説明](interval_operations.md) | [操作](../../visualizations/basic_utility/index.html#interval_operations) |
| 商列挙 | [hpp](../../basic_utility/quotient_enumeration.hpp) | [説明](quotient_enumeration.md) | [操作](../../visualizations/number_theory_basic/index.html#quotient_enumeration) |
| 範囲内の倍数列挙 | [hpp](../../basic_utility/multiple_enumeration.hpp) | [説明](multiple_enumeration.md) | [操作](../../visualizations/basic_utility/index.html#multiple_enumeration) |
| Gray Code | [hpp](../../basic_utility/gray_code.hpp) | [説明](gray_code.md) | [操作](../../visualizations/basic_utility/index.html#gray_code) |
| 部分集合の部分集合列挙 | [hpp](../../basic_utility/subset_pairs.hpp) | [説明](subset_pairs.md) | [操作](../../visualizations/basic_utility/index.html#subset_pairs) |
| 順列のランク・アンランク | [hpp](../../basic_utility/permutation_rank.hpp) | [説明](permutation_rank.md) | [操作](../../visualizations/basic_utility/index.html#permutation_rank) |

既存のA項目は実装を共有します。

- [ダブリング](../tree/binary_lifting.md)
- [一つのmaskの部分集合列挙](../set_function/submask_enumeration.md)
- [Cartesian Tree](../static_query/cartesian_tree.md)
- [XOR基底](../linear_algebra/xor_basis.md)
- [約数列挙](../number_theory_basic/divisors.md)

3.1〜3.6 A項目の補完で追加したヘッダは `python3 verify/run_a_priority.py` / `--sanitize`（`make verify-a-priority`）で検証します。[検証範囲・共有設計](../a_priority/README.md) / [一次資料・問題例](../a_priority/references.md)。オンラインACは未確認です。

## 分数・k乗根・平方分割・探索の補助

| 機能 | 実装 | 詳細 | 図解 |
|---|---|---|---|
| Fractional Cascading | [hpp](../../basic_utility/fractional_cascading.hpp) | [説明・usage](fractional_cascading.md) | [操作](../../visualizations/basic_utility/index.html#fractional_cascading) |
| 整数k乗根 | [hpp](../../basic_utility/integer_kth_root.hpp) | [説明・usage](integer_kth_root.md) | [操作](../../visualizations/number_theory_basic/index.html#integer_kth_root) |
| Stern–Brocot Tree | [hpp](../../basic_utility/stern_brocot_tree.hpp) | [説明・usage](stern_brocot_tree.md) | [操作](../../visualizations/basic_utility/index.html#stern_brocot_tree) |
| 分数二分探索 | [hpp](../../basic_utility/fraction_binary_search.hpp) | [説明・usage](fraction_binary_search.md) | [操作](../../visualizations/basic_utility/index.html#fraction_binary_search) |
| 平方分割テンプレート | [hpp](../../basic_utility/sqrt_decomposition.hpp) | [説明・usage](sqrt_decomposition.md) | [操作](../../visualizations/basic_utility/index.html#sqrt_decomposition) |
| 非単調関数の探索 | [hpp](../../basic_utility/nonmonotone_search.hpp) | [説明・usage](nonmonotone_search.md) | [操作](../../visualizations/basic_utility/index.html#nonmonotone_search) |
| 連続区間集合の管理 | [hpp](../../basic_utility/range_set.hpp) | [説明・usage](range_set.md) | [操作](../../visualizations/basic_utility/index.html#range_set) |

検証: `python3 verify/run_b_1_6.py` / `--sanitize` / `make verify-b-1-6`。[対応範囲・検証](../b_1_6/README.md) / [一次資料](../b_1_6/references.md)。

[二進浮動小数点とBigRationalの共通変換](binary_rational.md)：厳密な二進値への変換と近似への復帰。幾何・数値解析で共有。
