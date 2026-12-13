# ドキュメント

`ai_generated/` の C++17 競技プログラミング用ライブラリの説明です。ブラウザで読む場合は [HTML 版](../html/docs/README.html)、図解は [図解一覧](../visualizations/index.html) から開けます。

## はじめに

- [競技での使い方](usage.md)：ヘッダの include の仕方、提出用の展開、旧ディレクトリとの対応。
- [実装済み機能一覧・検索](../FEATURES.md)：機能名やキーワードから、ヘッダ・説明・検証状況を探せます。
- [グラフ・木のガイド](graph_tree.md)：グラフ・木の型と、目的ごとに使うヘッダ。
- [図解一覧](../visualizations/index.html)：入力を変えて手順を追える図解。
- [ローカル検証](development/testing.md)：テストの実行方法。

## カテゴリ索引

各カテゴリの索引から、ヘッダごとの説明（API・使用例・計算量・注意点）へ進めます。

- [3.1 基本ユーティリティ・探索](basic_utility/README.md)
- [3.2 Union-Find・連結性管理](union_find/README.md)
- [3.3 セグメント木・Fenwick Tree](range_query/README.md)
- [3.4 静的クエリ・順序統計・集合管理](static_query/README.md)
- [3.5 平衡二分探索木・永続データ構造](ordered_structure/README.md)
- [3.6 オフラインクエリ・二次元データ構造](offline_query/README.md)
- [3.7 グラフ：基本探索・最短路・MST](graph_basic/README.md)
- [3.8 グラフ：連結成分・構造分解](graph_connectivity/README.md)
- [3.9 グラフ：フロー・マッチング・最適化](graph_flow/README.md)
- [3.10 グラフ：組合せ構造・数え上げ](graph_combinatorics/README.md)
- [3.11 木アルゴリズム](tree/README.md)
- [3.12 DP・最適化](dp_optimization/README.md)
- [3.13 数論：基本整数演算](number_theory_basic/README.md)
- [3.14 数論：乗法的関数・高度な整数問題](number_theory_convolution/README.md)
- [3.15 組合せ論・数え上げ](combinatorics/README.md)
- [3.16 畳み込み・高速変換](convolution/README.md)
- [3.17 多項式・形式的冪級数（FPS）](fps/README.md)
- [3.18 線形漸化式・母関数](linear_recurrence/README.md)
- [3.19 集合関数・Bitmask変換](set_function/README.md)
- [3.20 線形代数](linear_algebra/README.md)
- [3.21 文字列アルゴリズム](string_algorithm/README.md)
- [3.22 計算幾何](computational_geometry/README.md)
- [3.23 組合せ最適化・マトロイド](combinatorial_optimization/README.md)
- [3.24 ゲーム理論](game_theory/README.md)
- [3.25 探索・ヒューリスティック](heuristic_search/README.md)
- [数値解析](numerical_analysis/README.md)：求根・数値積分・安定な集計・実根分離・三重対角ソルバ。
- [構文解析・有限オートマトン](parsing/README.md)
- [開発補助・テスト・検証](development/README.md)：制約付きテストケース生成・stress テスト連携・機能検索カタログなどの開発用ツール。

[高度なアルゴリズム20項目の対応表](advanced/README.md) は、発展的なアルゴリズム 20 項目と、それを実装しているヘッダの対応表です。

## 共通基盤

複数のカテゴリが使う型と部品です。

- [F-01〜F-07：modint・FastIO・安全な整数演算](basic_utility/foundation.md) / [図解](../visualizations/basic_utility/index.html#static_modint)（7 件とも基本ユーティリティの図解にあります）。`make verify-foundation`。
- [F-08〜F-10：ハッシュ表・CSR グラフ・モノイド](foundation_structures/README.md) / [図解](../visualizations/basic_utility/index.html#seeded_hash)（F-08 は[基本ユーティリティの図解](../visualizations/basic_utility/index.html#hash_map)、F-09 は[グラフの図解](../visualizations/graph_basic/index.html#csr_graph)、F-10 は[区間クエリの図解](../visualizations/range_query/index.html#monoid_catalog)にあります）。`make verify-foundation-structures`。
- [F-11：多倍長整数](basic_utility/big_integer.md) / [図解](../visualizations/basic_utility/index.html#big_integer)。`make verify-big-integer`。Boost ヘッダが必要です。
- [F-12〜F-17：多倍長有理数・Arena・ビット演算・グリッド・Rollback配列・基数ソート](foundation_tools/README.md) / [図解](../visualizations/basic_utility/index.html#big_rational)（6 件とも[基本ユーティリティの図解](../visualizations/basic_utility/index.html)にあります）。`make verify-foundation-tools`。

## 開発・検証ツール

- [開発・検証基盤 V-01〜V-04](development/README.md) / [図解 7 件](../visualizations/development/index.html)（実行・観察ツールの 3 件を含む）。`make verify-development`。
- [実行・観察ツール V-05〜V-07](development_runtime/README.md) / [図解](../visualizations/development/index.html#debug)（3 件とも[開発補助・テスト・検証の図解](../visualizations/development/index.html)にあります）。`make verify-development-runtime`。
- [出典・検証台帳と共通検証モード V-08〜V-10](development_records/README.md)。`make verify-development-records`。
- [制約付きテストケース生成](development/generation.md) / [JSON・CLI](development/generation_json.md)。

## 追加したまとまりごとの一覧

ここに並ぶ項目は、どれも上のカテゴリ索引から辿れます。このページでは、項目を追加した時のまとまりごとに、一覧・検証コマンド・図解の場所をまとめています。項目番号（A・B・D-20 など）は、実装計画の一覧表での番号です。

### A 項目の補完

- [3.1〜3.6](a_priority/README.md) / 図解は 27 件とも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-a-priority`。
- [3.7〜3.11](graph_a/README.md) / 図解は 14 モードとも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-graph-a`。
- [3.12〜3.15](math_a/README.md) / 図解 18 件は分野ごとのページにあります：[動的計画法・DP最適化](../visualizations/dp_optimization/index.html)・[基本数論](../visualizations/number_theory_basic/index.html)・[組合せ論](../visualizations/combinatorics/index.html#stirling)に 6 件ずつ。`make verify-math-a`。
- [3.16〜3.20](transform_a/README.md)（不足していた 9 掲載箇所）/ 図解（Karatsuba・FWHT・AND/OR/XOR は[畳み込みの図解](../visualizations/convolution/index.html#karatsuba)に、Ranked Zeta は[集合関数の図解](../visualizations/set_function/index.html#ranked_zeta_transform)に、逆行列・GF(2) 消去・空間の交差・特性多項式は[線形代数の図解](../visualizations/linear_algebra/index.html#inverse)にあります）。`make verify-transform-a`。
- [3.21〜3.25](final_a/README.md)（不足していた 10 項目）/ 図解は 10 件とも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-final-a`。

### B 項目

- [3.1〜3.6（43 掲載箇所）](b_1_6/README.md) / 図解は 35 件とも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-b-1-6`。
- [3.7〜3.11（36 掲載箇所）](b_7_11/README.md) / 図解は 36 モードとも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-b-7-11`。
- [3.12〜3.15（30 掲載箇所）](b_12_15/README.md) / 図解 30 件は分野ごとのページにあります：[動的計画法・DP最適化](../visualizations/dp_optimization/index.html)に 7 件、[基本数論](../visualizations/number_theory_basic/index.html)に 8 件、[高度な数論](../visualizations/number_theory_convolution/index.html)に 6 件、[組合せ論](../visualizations/combinatorics/index.html#eulerian_numbers)に 9 件。`make verify-b-12-15`。
- [3.16〜3.20（31 項目）](b_16_20/README.md) / 図解は 31 件とも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-b-16-20`。
- [3.21〜3.25（28 項目）](b_21_25/README.md) / 図解は 28 件とも分野ごとのページにあります（[図解の一覧](../visualizations/index.html)）。`make verify-b-21-25`。

### 分野ごとの追加項目

- [U：基本ユーティリティ・列挙・探索（14 項目）](utility_search/README.md)。`make verify-utility-search`。
- [D-02〜D-10：データ構造（9 項目）](data_structure_extensions/README.md)。`make verify-data-structure-extensions`。
- [D-20〜D-35：動的・永続・多次元データ構造（16 項目）](data_structure_advanced/README.md)（使用例・比較検証・操作できる図解）。`make verify-data-structure-advanced`。
- [T：木（7 項目）](tree_extensions/README.md) / [図解（木のページ）](../visualizations/tree/index.html#tree_center)。木の中心・Prüfer符号・根変更区間と、link/cut を伴う Top Tree・lazy・部分木集約・木DP。`make verify-tree-extensions`。
- [G-01〜G-15：グラフ](graph_extensions/README.md)。区間辺・被覆・カット木・st順序・平均閉路・次数列・暗黙/増分MST・なもり・反鎖・辺彩色・差分制約・負閉路・最小費用素パス。`make verify-graph-extensions`。
- [G-16・G-20〜G-33：グラフ（15 項目）](graph_advanced/README.md)。Cost Scaling、少種類重み/群ラベル最短路、最小直径木、SPQR、一般木幅、cograph標準形、重み付き/順位matching、動的単位容量フロー、連結/強連結/Euler計数、厳密同型、二端子直並列分解。`make verify-graph-advanced`。
- [P：DP（14 項目）](dp_extensions/README.md)。Frontier・bit並列LCS/Myers・Exact Cover・A*/IDA*/双方向BFS・SAT・ナップサック復元と個数・Monge積・重み付きSlope Trick・動的DP・少種類重量Knapsack。[図解](../visualizations/dp_optimization/index.html#frontier_dp)。`make verify-dp-extensions`。
- [N：数論（19 項目）](number_theory_extensions/README.md)。区間篩・位数・多項式Floor Sum・逆元・巨大二項係数/階乗・再利用BSGS・mod根・Gaussian整数・連分数/Pell/二平方数和・商prefix・素数和・Min_25・重み付きmod和。図解は分野ごとのページにあります（12 件は[基本数論の図解](../visualizations/number_theory_basic/index.html)、商prefix・素数和・Min_25 など 5 件は[高度な数論の図解](../visualizations/number_theory_convolution/index.html)、巨大二項係数・巨大階乗の 2 件は[組合せ論の図解](../visualizations/combinatorics/index.html#prime_power_binomial)）。`make verify-number-theory-extensions`。
- [C：組合せ（8 項目）](combinatorics_extensions/README.md)。q二項係数、上下境界付き列、小素数法Stirling、ラベルなし木、RSK、Young盤、Hook-Length、Lah/Euler変換と逆変換。図解 8 件は[組合せ論の図解](../visualizations/combinatorics/index.html#q_binomial)にあります。`make verify-combinatorics-extensions`。
- [Q：畳み込み・多項式・母関数（31 項目）](polynomial_extensions/README.md)。`make verify-polynomial-extensions`。
- [L：線形代数・専門的代数（11 項目）](linear_algebra_extensions/README.md)。`make verify-linear-algebra-extensions`。
- [S：文字列・圧縮索引（11 項目）](string_extensions/README.md)。`make verify-string-extensions`。
- [H：計算幾何・平面グラフ（22 項目）](geometry_extensions/README.md)。`make verify-geometry-extensions`。
- [O：最適化（8 項目）と B-20：ゲーム](optimization_extensions/README.md)。`make verify-optimization-extensions`。
- [E：ヒューリスティック探索と X：構文解析](search_parsing_extensions/README.md)。`make verify-search-parsing-extensions`。

## 文書の構成

カテゴリごとに独立したフォルダがあり、説明はヘッダと同じ名前の Markdown として `docs/<カテゴリ>/` に置いています。

```text
union_find/                 # 3.2 の実装
docs/union_find/            # 同じ名前の .md とカテゴリ索引
visualizations/union_find/  # 図を操作できるアルゴリズム解説
examples/union_find/        # コンパイルして動かす使用例
verify/union_find/          # 差分テスト・ジャッジ形式のプログラム
```

各ヘッダの説明には、次を揃えています。

1. 何を解くか、使用条件、API。
2. 最小の usage と動く使用例。
3. 構築・操作・メモリの計算量。
4. 使用する問題へのリンク、検証済み範囲。
5. 原理・境界条件・実装上の注意点。
6. 図解を組み合わせたインタラクティブな解説。
7. 参考にした一次資料。

ヘッダ内には短い用途・重要な契約・説明の場所だけを書き、長い説明は Markdown に置きます。実装を Markdown に複製しません。説明の先頭の `documentation_of: //カテゴリ/ファイル.hpp` で、説明と実装を紐付けています。

図解は `visualizations/` に独立して置き、各説明・カテゴリ索引・[共通の解説一覧](../visualizations/index.html) から開けます。HTML はローカルで直接開ける形式です。
