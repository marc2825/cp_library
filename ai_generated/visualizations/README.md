# インタラクティブ図解

**[図解一覧を開く](index.html)** — `visualizations/index.html` をブラウザで直接開きます。サーバー・ビルド・外部通信は不要です。
GitHub 上では HTML が表示されないため、手元に clone して開いてください。

- 開き方の例：Windows（WSL）は `explorer.exe "$(wslpath -w visualizations/index.html)"`、macOS は `open visualizations/index.html`、Linux は `xdg-open visualizations/index.html`。
- 一覧では分野別の目次、検索（日本語・英名・略称。ひらがな・全角も可）、A–Z 索引から各図解へ移動できます。`index.html?q=segtree` のように検索語を付けて開くこともできます。
- 図解の「解説」「仕様・使い方」リンクは、Markdown を変換した [html/](../html/README.html) のページを開きます。元の `.md` は GitHub や VS Code で読むためのものです。
- 一覧は [entries.json](entries.json) から生成します。図解を追加・変更したら `entries.json` を編集し、`make site` で一覧と `html/` を再生成、`make check-site` で最新か確認します。新しいページには `<script defer src="../assets/doc-links.js"></script>` を入れてください。
- 図解 UI の共通仕様は [DESIGN.md](DESIGN.md)（[見本](design/mock.html)）にあります。新しい UI に移したページの一覧も DESIGN.md にあります。ほかのページは分野ごとに順に移します（issue #22）。移した図解の古い URL は新しいページへ転送します（[assets/moved.js](assets/moved.js)）。

## 更新メモ

[S全11項目の図解](string_extensions/index.html)を追加しました（11 件とも[文字列アルゴリズムの図解](string_algorithm/index.html#subsequence_automaton)へ移し、旧ページは移した先の一覧です）。byte列・BWT・seaweed・borderリンク・回文の変化を操作できます。[API・検証](../docs/string_extensions/README.md)。

[L全11項目の実装・API・検証](../docs/linear_algebra_extensions/README.md)を追加しました。整数標準形・合同線形系・半環・拡大体・Frobenius形。図解は 12 件とも[線形代数の図解](linear_algebra/index.html#determinant_any_mod)へ移しました（[旧ページ](linear_algebra_extensions/index.html)は移した先の一覧です）。`make verify-linear-algebra-extensions`。

[Q全31項目の実装・API・検証](../docs/polynomial_extensions/README.md)を追加しました。有限体多項式、64bit/AVX2変換、高速合成、母関数、オンライン集合演算。[図解](polynomial_extensions/index.html)（畳み込み・変換の 11 件は[畳み込みの図解](convolution/index.html#convolution_u64)へ、多項式・形式的冪級数の 13 件は[多項式・形式的冪級数の図解](fps/index.html#polynomial_extended_gcd)へ、線形漸化式・母関数の 4 件は[線形漸化式・母関数の図解](linear_recurrence/index.html#holonomic)へ、集合関数の 3 件は[集合関数の図解](set_function/index.html#sps_power_projection)へ移しました。旧ページは移した先の一覧を表示します）。`make verify-polynomial-extensions`。

[D-02〜D-10の9項目](../docs/data_structure_extensions/README.md)を追加しました。区間MEX・過半数・更新付き頻度、永続heap、動的セグ木merge/split、時間軸とRollback付随情報。図解はすべて分野ごとのページへ移しました（更新付き頻度・merge/split・Segment Tree Cover は[区間クエリの図解](range_query/index.html)、Rollback 付随情報は [Union-Find の図解](union_find/index.html#rollback_disjoint_set_union_with_data)、区間MEX・過半数は[静的クエリの図解](static_query/index.html#static_range_mex)、両端優先度付きキュー・永続 Leftist Heap は[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html#double_ended_priority_queue)、時間軸の Segment Tree は[オフラインクエリの図解](offline_query/index.html#segment_tree_over_time)。[旧ページ](data_structure_extensions/index.html)は移動先の一覧を表示します）。`make verify-data-structure-extensions`。

[D-01：SWAG Deque](../docs/static_query/swag_deque.md)を追加しました。両端push/popと順序を保つ全体積。[半分ずつの再構築を追う図解](static_query/index.html#swag_deque)。`make verify-static-query`。

[U-01〜U-11・U-20〜U-22の14項目](../docs/utility_search/README.md)を追加しました。区間・MEX・部分和・順列・単峰探索・集合hash・順列木・括弧・分割列挙・過去版検索・過去操作編集・特殊整数列挙。図解は 14 件とも[基本ユーティリティの図解](basic_utility/index.html#two_pointers)へ移しました。`make verify-utility-search`。


## ページ別の説明

[実行・観察ツール V-05〜V-07 の移した先の一覧](development_runtime/index.html) / [図の範囲・検証](development_runtime/README.md) / [API・使用例](../docs/development_runtime/README.md)。3 件（デバッグ出力・対話型のローカルジャッジ・複数 seed のスコア比較）とも[開発補助・テスト・検証の図解](development/index.html#debug)へ移したので、旧ページは移した先の一覧です。

[開発・検証基盤 V-01〜V-04](development/index.html) / [API・使用例](../docs/development/README.md)。4 件（CI・差分テスト・seed 付き生成・include 展開）は同じフォルダの新しいページにしました（下の「3.27 開発補助・テスト・検証」）。

[F-12〜F-17 の移した先の一覧](foundation_tools/index.html) / [図の範囲・検証](foundation_tools/README.md) / [API・使用例](../docs/foundation_tools/README.md)。6 件（有理数・Arena・ビット演算・グリッド・巻き戻せる配列・基数ソート）とも[基本ユーティリティの図解](basic_utility/index.html#big_rational)へ移したので、旧ページは移した先の一覧です。

[F-11：多倍長整数の移した先の一覧](big_integer/index.html) / [図の範囲・検証](big_integer/README.md) / [API・使用例](../docs/basic_utility/big_integer.md)。4 つのモードは[基本ユーティリティの図解](basic_utility/index.html#big_integer)の 1 件にまとめたので、旧ページは移した先の一覧です。

[共通基盤 F-08〜F-10 の移した先の一覧](foundation_structures/index.html) / [図の範囲・検証](foundation_structures/README.md) / [API・使用例](../docs/foundation_structures/README.md)。SeededHash と Hash Map は[基本ユーティリティの図解](basic_utility/index.html#seeded_hash)へ移しました。CSR の辺配置は[グラフの探索・最短路・全域木の図解](graph_basic/index.html#csr_graph)にあります。F-10 の Monoid と多項式作用は[区間クエリの図解](range_query/index.html#monoid_catalog)にあります。旧ページは移した先の一覧です。

[共通基盤 F-01〜F-07 の移した先の一覧](foundation/index.html) / [図の範囲・検証](foundation/README.md) / [API・使用例](../docs/basic_utility/foundation.md)。7 件（modint・高速剰余・高速入出力・整数境界）とも[基本ユーティリティの図解](basic_utility/index.html#static_modint)へ移したので、旧ページは移した先の一覧です。

[3.21〜3.25 B の移した先の一覧](b_21_25/index.html) / [モデルの範囲・検証](b_21_25/README.md) / [API・使用例](../docs/b_21_25/README.md)。28 件とも分野ごとのページへ移したので、旧ページは移した先の一覧です。Runs・接尾辞木・ワイルドカード照合・動的ローリングハッシュ・最小巡回シフト・複数文字列の比較・回文分割の 7 件は[文字列アルゴリズムの図解](string_algorithm/index.html#runs_enumeration)へ移しました。最小包含円・円の交点・凸包の層・ミンコフスキー和・最遠点対・Pick の定理・半平面の共通部分の 7 件は[計算幾何の図解](computational_geometry/index.html#minimum_enclosing_circle)へ、manhattan_mst は[グラフの探索・最短路・全域木の図解](graph_basic/index.html#manhattan_mst)へ移しました。マトロイド交差・グラフ的マトロイド・分割マトロイド・最大重み独立集合・線形マトロイドパリティの 5 件は[組合せ最適化の図解](combinatorial_optimization/index.html#matroid_intersection)へ、nimber・グラフゲーム・partizan game の 3 件は[ゲーム理論の図解](game_theory/index.html#nimber)へ移しました。

[3.16〜3.20 B の図解](b_16_20/index.html) / [図の範囲・操作・検証](b_16_20/README.md) / [API・使用例](../docs/b_16_20/README.md)。Relaxed・GCD/LCM・Min-Plus・多次元・巨大配列・中間積・Chirp-Z の 7 件は[畳み込みの図解](convolution/index.html#relaxed_convolution)へ、合成・合成逆関数・疎な FPS・オンライン FPS・多項式 GCD・剰余つき累乗・積木・部分分数分解の 8 件は[多項式・形式的冪級数の図解](fps/index.html#composition)へ、漸化式の推定と第 N 項・P-recursive・EGF・係数抽出・有理母関数・多項式重みの等比和の 6 件は[線形漸化式・母関数の図解](linear_recurrence/index.html#infer_nth)へ、SPS の exp・log・inv、SPS の合成、集合分割、素数 mod の部分集合畳み込みの 4 件は[集合関数の図解](set_function/index.html#set_power_series)へ、疎行列・ブラックボックス・Wiedemann・最小多項式・低ランク更新の 5 件は[線形代数の図解](linear_algebra/index.html#sparse_matrix)へ、Matrix Tree は[グラフの組合せ構造の図解](graph_combinatorics/index.html#trees)へ移しました。31 件とも移したので、旧ページは移した先の一覧です。

[移した先の一覧](b_7_11/index.html) / [モデルの範囲と検証](b_7_11/README.md) / [公開API](../docs/b_7_11/README.md)。Directed MST・Manhattan MST・最短有向／無向閉路・MST の感度解析・2 番目の全域木は[グラフの探索・最短路・全域木の図解](graph_basic/index.html)へ、支配木・3 重辺連結成分・サボテン分解・弦グラフ・木幅 2 以下の木分解・Incremental SCC・DAG の到達可能性は[グラフの連結性・分解の図解](graph_connectivity/index.html)へ、Push-Relabel・Stoer–Wagner・DM 分解・二部グラフの辺彩色・最大重み二部マッチング・最小費用 b-フロー・最小費用循環流は[フロー・マッチングの図解](graph_flow/index.html)へ、彩色多項式・C4 の個数・極大クリーク列挙・Steiner 木・DAG の最小パス被覆・辺素／頂点素なパス・グラフ同型の簡易判定は[グラフの組合せ構造・数え上げの図解](graph_combinatorics/index.html)へ、Static Top Tree・Link-Cut Tree・Euler Tour Tree・動的全方位木 DP・木の同型判定・距離分布・Contour Query・動的直径は[木の図解](tree/index.html)へ、マージ過程の木は [Union-Find の図解](union_find/index.html#merge_tree)へ移しました。

[すべての解説を開く](index.html)

[3.1〜3.6 B の移した先の一覧](b_1_6/index.html) / [モデルの範囲と簡略化](b_1_6/README.md) / [公開API・使用例・検証](../docs/b_1_6/README.md)。42 件とも分野ごとのページへ移したので、旧ページは移した先の一覧です。Stern–Brocot 木・分数の二分探索・非単調探索・平方分割・Fractional Cascading・Range Set の 6 件は[基本ユーティリティの図解](basic_utility/index.html#stern_brocot_tree)へ、整数の k 乗根は[基本数論の図解](number_theory_basic/index.html#integer_kth_root)へ、セグメント木系の7件（Sparse・Rollback・Persistent Lazy・Sortable・Range Tree・Fractional Cascading・2D Dual）は[区間クエリの図解](range_query/index.html)へ、DSU の5件（Offline Dynamic Connectivity・Parallel・動的・加算・Incremental Bridge）は [Union-Find の図解](union_find/index.html)へ、Wavelet 系・Trie・Bitset などの8件（重み付き Wavelet Matrix・Wavelet Tree・永続 Binary Trie・Priority Sum・Dynamic Bitset・Succinct Bit Vector・Linear RMQ・Sqrt Tree）は[静的クエリの図解](static_query/index.html)へ、平衡木・heap の9件（Splay Tree・赤黒木・重み平衡木・Lazy Balanced BST・永続平衡 BST・Skew Heap・Leftist Heap・Radix Heap・削除できる優先度付きキュー）は[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html)へ、二次元の長方形・Kd 木・Hilbert Mo などの6件（Rectangle Add Rectangle Sum・Rectangle Add Point Get・Kd Tree・Hilbert Order Mo・静的区間種類数・動的長方形 Affine）は[オフラインクエリ・二次元データ構造の図解](offline_query/index.html)へ移しました。

検証: `node verify/visualizations/b_1_6_model_test.js` / `node verify/visualizations/b_1_6_browser_test.mjs --browser /path/to/chromium`。

[高度なアルゴリズムの追加：2モード](advanced/index.html) / [図の範囲と操作方法](advanced/README.md)。Aho–Corasick・回文木は[文字列アルゴリズムの図解](string_algorithm/index.html#aho_corasick)へ移しました。Subset Convolution は[集合関数の図解](set_function/index.html#subset_convolution)へ、任意 mod 畳み込み（CRT）は[畳み込みの図解](convolution/index.html#convolution_mod)へ、64bit の Miller–Rabin・Pollard–Rho は[高度な数論の図解](number_theory_convolution/index.html#primality)へ、Li Chao・Monotone Minima・SMAWK・凸 Min-Plus 畳み込みは[動的計画法・DP最適化の図解](dp_optimization/index.html)へ、Virtual Tree・DSU on Tree・Link-Cut Tree は[木の図解](tree/index.html)へ、Segment Tree Beats は[区間クエリの図解](range_query/index.html#beats)へ、Rollback DSU と時間区間木の動的連結性は [Union-Find の図解](union_find/index.html#rollback)へ、更新付き Mo は[オフラインクエリの図解](offline_query/index.html#mo_with_updates)へ、Wavelet Matrix は[静的クエリの図解](static_query/index.html#wavelet)へ、永続セグメント木・永続 k 番目・Implicit Treap は[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html)へ移しました。

各カテゴリのフォルダに実装を置きます。実装言語は自由ですが、このカテゴリは外部通信や追加パッケージなしで開ける HTML / CSS / JavaScript / SVG で作っています。

## 3.1 基本ユーティリティ（43 件）

[基本ユーティリティの図解](basic_utility/index.html) / [API・usage・計算量・問題例](../docs/basic_utility/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 27 番目のページです。

- 剰余と多倍長：[固定法の modint](basic_utility/index.html#static_modint)、[実行時に法を決める modint](basic_utility/index.html#dynamic_modint)、[Barrett reduction](basic_utility/index.html#barrett_reduction)、[Montgomery 乗算](basic_utility/index.html#montgomery_modint)、[法 2^61 − 1 の modint](basic_utility/index.html#modint61)、[溢れを検出する整数演算](basic_utility/index.html#safe_integer)、[多倍長整数](basic_utility/index.html#big_integer)、[多倍長有理数](basic_utility/index.html#big_rational)、[long double の二進の値と有理数](basic_utility/index.html#binary_rational)
- ビット・列挙：[ビット演算と popcount 固定の列挙](basic_utility/index.html#bit_operations)、[Gray 符号](basic_utility/index.html#gray_code)、[部分集合の組の列挙](basic_utility/index.html#subset_pairs)、[倍数の列挙](basic_utility/index.html#multiple_enumeration)、[整数の分割](basic_utility/index.html#integer_partitions)、[集合の分割](basic_utility/index.html#set_partitions)、[回文・使える数字・素因数を限った整数の列挙](basic_utility/index.html#special_integer_enumeration)、[順列の演算](basic_utility/index.html#permutation)、[順列の辞書順の番号](basic_utility/index.html#permutation_rank)、[正しい括弧列](basic_utility/index.html#parentheses)
- 探索：[しゃくとり法](basic_utility/index.html#two_pointers)、[最大部分配列（Kadane 法）](basic_utility/index.html#maximum_subarray)、[半分全列挙](basic_utility/index.html#meet_in_the_middle)、[単峰関数の最小（Fibonacci 探索・黄金分割探索）](basic_utility/index.html#unimodal_search)、[分数の二分探索](basic_utility/index.html#fraction_binary_search)、[Stern–Brocot 木](basic_utility/index.html#stern_brocot_tree)、[下界を使う最小の探索](basic_utility/index.html#nonmonotone_search)、[部分永続配列と版の二分探索](basic_utility/index.html#partial_persistent_search)
- 区間・列・データ構造：[区間の集合 RangeSet](basic_utility/index.html#range_set)、[区間の併合と分割](basic_utility/index.html#interval_operations)、[循環列](basic_utility/index.html#cyclic_sequence)、[Fractional Cascading](basic_utility/index.html#fractional_cascading)、[平方分割](basic_utility/index.html#sqrt_decomposition)、[順列木](basic_utility/index.html#permutation_tree)、[過去を編集できる操作列](basic_utility/index.html#retroactive_operations)、[巻き戻せる配列](basic_utility/index.html#rollback_array)、[動的 MEX](basic_utility/index.html#dynamic_mex)、[安定な基数ソート](basic_utility/index.html#radix_sort)
- ハッシュ・メモリ・入出力：[seed を明示するハッシュ](basic_utility/index.html#seeded_hash)、[開番地法のハッシュ表 HashMap](basic_utility/index.html#hash_map)、[集合と多重集合のハッシュ](basic_utility/index.html#collection_hash)、[型付き Arena](basic_utility/index.html#arena)、[グリッドの道具](basic_utility/index.html#grid)、[高速入出力](basic_utility/index.html#fast_io)

剰余と多倍長の 9 件は `basic_utility/modint_model.js`、ビット・列挙の 10 件は `enumeration_model.js`、探索の 8 件は `search_model.js`、区間・列・データ構造の 10 件は `structure_model.js`、ハッシュ・メモリ・入出力の 6 件は `memory_model.js` で計算します（入力の読み取りと例外の表し方は `common_model.js` に共通化）。foundation の 7 件、foundation_structures の 2 件、foundation_tools の 6 件、big_integer の 4 モード（1 件にまとめました）、a_priority の 6 件、b_1_6 の 6 件、utility_search の 14 件を移し、long double の二進の値と有理数を新しく加えました。整数の k 乗根と商の列挙は同じヘッダの図解が[基本数論の図解](number_theory_basic/index.html#integer_kth_root)にあるので、そちらへ転送します。どれも C++ ドライバとの乱択の突き合わせで、値・順序・例外の種類が一致することを確かめています。HashMap は for_each で回るスロットの順まで、FastScanner は strtod の丸め・ERANGE・128 ビット整数まで C++ と一致します。long double は `numerical_analysis/long_double.js` を使います。C++ で debug assert になる入力（倍数の列挙の step 0、逆向きの区間など）は、図解では入力エラーとして示します。

## 3.2 Union-Find（素集合データ構造 17 件）

[Union-Find の図解](union_find/index.html) / [仕様・使用例・計算量・問題例](../docs/union_find/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 2 番目のページです。

- 基本：[通常版・成分サイズと個数](union_find/index.html#ordinary)、[重み付き版・差分制約・矛盾判定](union_find/index.html#potential)
- 値・制約を持つ：連結成分のモノイド集約、加算操作付き DSU、二部グラフ判定付き Union-Find、非可換群上の Potentialized DSU
- 巻き戻し・永続：Rollback DSU、DSU callback と付随データの Rollback、部分永続 Union-Find、完全永続 Union-Find
- 併合のしかた：区間 Union-Find、Parallel Union-Find、動的 Union-Find、マージ履歴木
- 動的な連結性：Incremental Bridge Connectivity、Offline Dynamic Connectivity、Fully Dynamic Connectivity

図の線は DSU 内部の親ポインタで、入力グラフの辺そのものではありません。Fully Dynamic Connectivity だけはグラフと全域森を、Incremental Bridge Connectivity は橋でつないだブロック（二重辺連結成分）の森を描きます。変化の欄は C++ のメンバー名（par・siz・parent_・offset_ など）で出します。

基本の 2 件は `union_find_model.js`、派生の 15 件は `union_find/variants_model.js` で計算し、C++ と同じ併合の向き・経路圧縮の有無・返り値で動かします。`union_find_model_test.js` と `union_find_variants_model_test.js` が素朴な実装と比べます。派生の 15 件は旧ページ（b_1_6・a_priority・advanced・data_structure_extensions・data_structure_advanced）から移したもので、旧ページの URL はこのページへ転送します。

以降のカテゴリを追加するときは、`index.html` と該当する `docs/` の両方からリンクします。

## 3.3 区間クエリ（セグメント木・Fenwick Tree など 28 件）

[区間クエリの図解](range_query/index.html) / [仕様・使用例・計算量・問題例](../docs/range_query/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の最初のページです。

- 基本：[Fenwick Tree・lower_bound](range_query/index.html#fenwick)、[Segtree](range_query/index.html#segtree)、[Lazy Segtree](range_query/index.html#lazy)、[Dual Segtree](range_query/index.html#dual)、[区間加算・区間和 BIT](range_query/index.html#range-bit)、[Segment Tree Cover](range_query/index.html#segment_tree_cover)
- 動的・永続・巻き戻し：Dynamic Segtree、Dynamic Lazy Segtree、Sparse Dynamic Segtree、Rollback Segtree、Persistent Lazy Segtree、Dynamic Segtree merge/split
- 作用とモノイド：Add/Assign/Affine、Segment Tree Beats、Monoid の集約、多項式加算と区間和、Kinetic Segment Tree、Floor Division Beats
- 列の並べ替え・頻度：Sortable Segtree、Fractional Cascading、Point Set Range Frequency、Dynamic Wavelet Matrix
- 二次元・多次元：二次元 Fenwick Tree・Segtree、2D Dual Segtree、Range Tree、動的最近傍、多次元 Fenwick Tree

左の欄で初期値と操作列を編集し（1 件ずつ追加・削除、またはテキストでまとめて編集）、中央の図・説明・再生バーで 1 手順ずつ追います。タイムラインの目盛りは操作ごとにまとまり、値が変わった手順に印が付きます。右の欄には、その手順で変わった値、問い合わせの答え、押さえること、図で省略していることが出ます。入力は URL（`#モード&input=…`）に残るので、リンクで共有できます。

基本の 5 件は再帰的な区間分解で描き、C++ の反復実装の各命令との対応は意図していません。全モードの結果を素朴配列と比較します（`range_query_model_test.js`）。そのほかの 23 件は各ページのモデル（`b_1_6/model.js` など）をそのまま使い、旧ページの URL（例：`b_1_6/index.html#range_tree`）はこのページへ転送します。

## 3.4 静的クエリ・順序統計・集合管理（22 件）

[静的クエリの図解](static_query/index.html) / [仕様・使用例・計算量・問題例](../docs/static_query/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 3 番目のページです。

- 区間の積・最小：[Sparse Table](static_query/index.html#sparse)、Disjoint Sparse Table、Sqrt Tree、Linear RMQ
- 単調な候補・スライド窓：[単調スタック](static_query/index.html#stack)、[単調キュー](static_query/index.html#queue)、[スライド窓の最小値](static_query/index.html#window)、[SWAG](static_query/index.html#swag)、[SWAG Deque（D-01）](static_query/index.html#swag_deque)
- ビット列とウェーブレット：簡潔ビットベクトル、Wavelet Matrix、重み付き Wavelet Matrix、Wavelet Tree
- 整数の集合：Fast Set、Dynamic Bitset、Binary Trie、永続 Binary Trie、Priority Sum
- 区間の統計：区間 mex（D-03）、区間の過半数（D-04）、区間の最頻値（D-25）、区間 LIS（D-26）

基本の 6 件（Sparse Table・単調スタック・単調キュー・スライド窓・SWAG・SWAG Deque）は `static_query/model.js`、残りの 16 件は `static_query/variants_model.js` で計算し、C++ と同じ手順・返り値で動かします。`static_query_model_test.js` と `static_query_variants_model_test.js` が素朴な実装と比べ、区間 mex・過半数・最頻値・LIS は C++ のブリッジの出力（`verify/*/visualization_expected.json`）とも比べます。16 件は旧ページ（b_1_6・a_priority・advanced・data_structure_extensions・data_structure_advanced）から移したもので、旧ページの URL はこのページへ転送します。語の幅（C++ は 64 bit）やブロック幅など、図のために変えたところは各図解の「図で省略していること」に書いています。

## 3.5 平衡二分探索木・永続データ構造（30 件）

[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html) / [仕様・使用例・計算量・問題例](../docs/ordered_structure/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 4 番目のページです。

- 標準コンテナと座標：[set](ordered_structure/index.html#set)、[multiset](ordered_structure/index.html#multiset)、[map](ordered_structure/index.html#map)、[座標圧縮](ordered_structure/index.html#compression)、[圧縮＋BIT の順位管理](ordered_structure/index.html#statistics)
- 順位つきの平衡二分探索木：[Treap](ordered_structure/index.html#treap)、RBST、Ordered Set、[Splay Tree](ordered_structure/index.html#splay_tree)、[赤黒木](ordered_structure/index.html#red_black_tree)、重み平衡木
- 列を扱う木：[Implicit Treap](ordered_structure/index.html#implicit_treap)、Lazy Reversible Treap、Lazy Balanced BST、RBST Segment Tree（D-23）、永続 Lazy RBST（D-32）、[Finger Tree（D-30）](ordered_structure/index.html#finger_tree)、動的 bit 列（D-29）
- 永続データ構造：[永続 Stack](ordered_structure/index.html#persistent_stack)、永続 Queue、[永続セグメント木](ordered_structure/index.html#persistent_segment_tree)、永続 k 番目、永続平衡 BST
- ヒープ・優先度付きキュー：[Leftist Heap](ordered_structure/index.html#leftist_heap)、Skew Heap、永続 Leftist Heap（D-06）、[Radix Heap](ordered_structure/index.html#radix_heap)、削除できる優先度付きキュー、両端優先度付きキュー（D-02）、[部分的に遡及可能な優先度付きキュー（D-31）](ordered_structure/index.html#partially_retroactive_priority_queue)

標準コンテナの 5 件は `ordered_structure/model.js`、残りの 25 件は `ordered_structure/variants_model.js` で計算します。木の形は C++ と同じ乱数（splitmix64）と同じ手順で作るので、優先度・赤黒の色・遅延の印・永続の共有まで C++ と節点ごとに一致します。`ordered_structure_model_test.js` と `ordered_structure_variants_model_test.js` が素朴な実装と比べ、RBST セグ木・永続 Lazy RBST・Finger Tree・動的 bit 列・Retroactive PQ・両端優先度付きキュー・永続 Leftist Heap は C++ のブリッジの出力（`verify/*/visualization_expected.json`）とも比べます。25 件は旧ページ（b_1_6・a_priority・advanced・data_structure_extensions・data_structure_advanced）から移したもので、旧ページの URL はこのページへ転送します（advanced の `#persistent`・`#persistent-kth`・`#treap` は `#persistent_segment_tree`・`#persistent_order_statistics`・`#implicit_treap` へ）。標準コンテナの図は論理的な並びと比較の概念で、実装依存の木の形は再現していません。図のために入力の大きさを絞ったところは各図解の「図で省略していること」に書いています。

## 3.6 オフラインクエリ・二次元データ構造（19 件）

[オフラインクエリ・二次元データ構造の図解](offline_query/index.html) / [仕様・使用例・計算量・問題例](../docs/offline_query/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 5 番目のページです。

- Mo の並べ替え：[Mo](offline_query/index.html#mo)、[Mo with Updates](offline_query/index.html#mo_with_updates)、[Rollback Mo](offline_query/index.html#rollback_mo)、Hilbert Order Mo、[Mo on Tree](offline_query/index.html#mo_on_tree)、静的転倒数（D-27）
- 右端で走査する区間クエリ・区間の集合：Static Range Count Distinct、[Offline RMQ](offline_query/index.html#offline_rmq)、[Range Set](offline_query/index.html#range_set)
- 時間軸でまとめる：[並列二分探索](offline_query/index.html#pbs)、[Segment Tree over Time（D-09）](offline_query/index.html#segment_tree_over_time)
- 二次元の点と長方形：[Sweep Line](offline_query/index.html#sweep)、[CDQ](offline_query/index.html#cdq)、[座標圧縮 2D BIT](offline_query/index.html#compressed_fenwick_tree_2d)、長方形加算・点取得、長方形加算・長方形和、多次元直交範囲（D-33）
- kd 木：[Kd-Tree](offline_query/index.html#kd_tree)、[Dynamic Rectangle Affine Sum](offline_query/index.html#dynamic_rectangle_affine_sum)

Mo・並列二分探索・Sweep Line・CDQ の 4 件は `offline_query/model.js`、残りの 15 件は `offline_query/variants_model.js` で計算します。Kd 木の形は libstdc++ の `std::nth_element`（introselect）と同じ手順で作るので、同じ座標の点があっても C++ と節点ごとに一致します。点と長方形は共通の平面の図（`F.plane`）に描き、長方形は半開区間なので辺を目盛りの少し手前に引きます（右と上の辺の上の点は外に見える）。`offline_query_model_test.js` と `offline_query_variants_model_test.js` が素朴な実装と比べ、時間軸のセグメント木・静的転倒数・多次元直交範囲は C++ のブリッジの出力（`verify/*/visualization_expected.json`）とも比べます。15 件は旧ページ（b_1_6・a_priority・advanced・data_structure_extensions・data_structure_advanced）から移したもので、旧ページの URL はこのページへ転送します（advanced の `#mo` は `#mo_with_updates` へ。advanced の `#connectivity` は [Union-Find のページ](union_find/index.html#offline_dynamic_connectivity) へ）。図のために入力の大きさを絞ったところは、各図解の「図で省略していること」に書いています。

## 3.7 グラフの探索・最短路・全域木（36 件）

[グラフの探索・最短路・全域木の図解](graph_basic/index.html) / [API・usage・計算量・問題例](../docs/graph_basic/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 6 番目のページです。

- 探索：[BFS](graph_basic/index.html#bfs)、[DFS](graph_basic/index.html#dfs)、[閉路の検出・復元](graph_basic/index.html#cycle)、[トポロジカルソート](graph_basic/index.html#topological)、[補グラフの BFS](graph_basic/index.html#complement_bfs)、[Functional Graph](graph_basic/index.html#functional_graph)
- 単一始点の最短路：[0-1 BFS](graph_basic/index.html#zero-one)、[Dijkstra](graph_basic/index.html#dijkstra)、[Radix Heap Dijkstra](graph_basic/index.html#radix_heap_dijkstra)、[Dial](graph_basic/index.html#dial_shortest_path)、[少種類重みの最短路](graph_basic/index.html#few_weight_shortest_path)、[Bellman–Ford](graph_basic/index.html#bellman)、[DAG の最短路](graph_basic/index.html#dag_shortest_path)、[経路復元](graph_basic/index.html#path)
- 全点対の最短路・負閉路：[Warshall–Floyd](graph_basic/index.html#floyd)、[Johnson](graph_basic/index.html#johnson)、[負閉路の復元](graph_basic/index.html#negative_cycle)、[差分制約](graph_basic/index.html#difference_constraints)、[最小平均閉路（Karp）](graph_basic/index.html#minimum_mean_cycle)
- 経路・閉路を数え上げる：[K-th Shortest Path（Yen）](graph_basic/index.html#k_shortest_paths)、[K-th Shortest Walk（Eppstein）](graph_basic/index.html#k_shortest_walks)、[最短有向閉路](graph_basic/index.html#shortest_directed_cycle)、[最短無向閉路](graph_basic/index.html#shortest_undirected_cycle)、[Shortest Nonzero Path](graph_basic/index.html#shortest_nonzero_path)
- 全域木：[Kruskal](graph_basic/index.html#kruskal)、[Prim](graph_basic/index.html#prim)、[Borůvka](graph_basic/index.html#boruvka)、[XOR 最小全域木](graph_basic/index.html#xor_minimum_spanning_tree)、[Incremental MSF](graph_basic/index.html#incremental_msf)、[最小有向全域木（Chu–Liu/Edmonds）](graph_basic/index.html#directed_mst)、[Manhattan MST](graph_basic/index.html#manhattan_mst)、[MST の感度解析](graph_basic/index.html#mst_sensitivity)、[2 番目に軽い全域木](graph_basic/index.html#second_best_mst)、[最小直径全域木](graph_basic/index.html#minimum_diameter_spanning_tree)
- グラフの表現：[CSR](graph_basic/index.html#csr_graph)、[Segment Tree Graph](graph_basic/index.html#segment_tree_graph)

BFS〜経路復元の 11 件は `graph_basic/model.js`、残りの 25 件は `graph_basic/variants_model.js` で計算します。25 件は C++ の手順（Bellman–Ford の緩和の順、Karp の分数の比較、Eppstein の永続 leftist heap、Chu–Liu の縮約、Manhattan の 4 方向スイープ、HLD のパス分割、線分木の節点の作り方など）をそのままたどるので、同じ入力なら返す閉路・経路・選ぶ辺まで C++ と一致します。`graph_basic_variants_model_test.js` は作業中に C++ で出した 126 件の出力と比べ、Bellman–Ford・単純路と閉路の全列挙・全域木の全列挙・Kruskal・区間の辺を展開したグラフの最短路とも乱択で比べます。グラフの図は頂点を円周に並べ、自己ループは頂点の外側に輪を描き、同じ 2 頂点を結ぶ辺の重みは真ん中に 1 行ずつ重ねて書きます。Manhattan MST は平面の図に候補の辺を線分で描きます。25 件のうち 24 件は旧ページ（graph_a・graph_extensions・graph_advanced・b_7_11・foundation_structures）から移したもので、旧ページの URL はこのページへ転送します（graph_extensions の `#boruvka` の例は値の xor を重みにした完全グラフだったので `#xor_minimum_spanning_tree` へ）。Borůvka 法そのものの図解（`#boruvka`）は新しく足しました。図のために入力の大きさを絞ったところは、各図解の「図で省略していること」に書いています。

頂点数・向き・辺・重み・始点・終点を変更できます。基本／非連結／負閉路／多重辺等の例を選び、入力から履歴を再生成します。全 11 モードで戻る／次へ／再生が可能です。最短路モードは「経路復元へ」で親の逆走査へ移動できます。DFS は全成分の dfs_forest、優先度付きキューは取り出し順の候補列で示します。C++ の各命令や内部ヒープ形状との一致は意図していません。

## 3.8 グラフの連結性・分解（22 件）

[グラフの連結性・分解の図解](graph_connectivity/index.html) / [API・usage・計算量・問題例](../docs/graph_connectivity/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 7 番目のページです。

- 連結成分・二部グラフ・一筆書き：[連結成分](graph_connectivity/index.html#components)、[二部グラフ判定](graph_connectivity/index.html#bipartite)、[Euler 路（Hierholzer）](graph_connectivity/index.html#eulerian_trail)
- 強連結成分と有向グラフ：[SCC（Kosaraju）](graph_connectivity/index.html#scc)、[SCC の縮約](graph_connectivity/index.html#condensation)、[2-SAT](graph_connectivity/index.html#two_sat)、[Incremental SCC](graph_connectivity/index.html#incremental_scc)、[DAG の到達可能性](graph_connectivity/index.html#dag_reachability)、[支配木（Lengauer–Tarjan）](graph_connectivity/index.html#dominator_tree)
- 橋・関節点・ブロック：[Lowlink](graph_connectivity/index.html#lowlink)、[橋](graph_connectivity/index.html#bridges)、[関節点](graph_connectivity/index.html#articulation)、[Block-Cut Tree](graph_connectivity/index.html#block_cut_tree)、[3 重辺連結成分](graph_connectivity/index.html#three_edge_connected_components)、[サボテン分解](graph_connectivity/index.html#cactus_decomposition)、[単閉路グラフの分解](graph_connectivity/index.html#unicyclic_decomposition)
- 分解と特別なグラフ：[st-numbering](graph_connectivity/index.html#st_numbering)、[SPQR Tree](graph_connectivity/index.html#spqr_tree)、[弦グラフ](graph_connectivity/index.html#chordal_graph)、[木幅 2 以下の木分解](graph_connectivity/index.html#tree_decomposition_width_2)、[木分解（厳密な DP・min-fill）](graph_connectivity/index.html#tree_decomposition)、[Cograph の標準形](graph_connectivity/index.html#cograph_canonical_form)

連結成分・二部グラフ・SCC・縮約・Lowlink・橋・関節点の 7 件は `graph_connectivity/model.js`、残りの 15 件は `graph_connectivity/variants_model.js` で計算します。どちらも C++ の手順（スタックで取り出した順に成分へ加える連結成分、Kosaraju の 2 回の探索、Hierholzer 法、Lengauer–Tarjan の link・eval、path absorption、Maximum Cardinality Search、消去順序の部分集合 DP、cotree の子の並べ方など）をたどるので、同じ入力なら返す成分の順・辺番号・木の形・文字列まで C++ と一致します。`graph_connectivity_variants_model_test.js` は作業中に C++ で出した 141 件の出力と比べ、単純閉路・カット・順列・支配の定義・誘導部分グラフの全探索や 2-SAT の全割当とも乱択で比べます。15 件はすべて旧ページ（graph_a・graph_extensions・graph_advanced・b_7_11）から移したもので、旧ページの URL はこのページへ転送します。図のために入力の大きさを絞ったところは、各図解の「図で省略していること」に書いています。

SCC は逆グラフでの 2 回目の探索まで追え、縮約では重複辺をまとめるか残すかを選べます。Lowlink／橋／関節点では辺 ID または頂点を仮に削除して成分数の増減を確認できます。そのとき ord/low は元のグラフの値、色分けと成分一覧は削除後です。二部グラフの衝突辺は説明用で、奇閉路全体の復元ではありません。

## 3.9 フロー・マッチング（18 件）

[フロー・マッチングの図解](graph_flow/index.html) / [API・usage・計算量・問題例](../docs/graph_flow/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 8 番目のページです。

- 最大流：[Dinic 最大流](graph_flow/index.html#dinic)、[Push-Relabel（FIFO）](graph_flow/index.html#push_relabel)、[辺を足し・消せる単位容量の最大流](graph_flow/index.html#dynamic_unit_flow)
- カット：[最小カットの復元](graph_flow/index.html#cut)、[全域最小カット（Stoer–Wagner）](graph_flow/index.html#stoer_wagner)、[Gomory–Hu 木](graph_flow/index.html#gomory_hu_tree)、[Project Selection（燃やす埋める）](graph_flow/index.html#project_selection)
- マッチング・被覆：[二部最大マッチング（Hopcroft–Karp）](graph_flow/index.html#matching)、[最小頂点被覆・最大独立集合](graph_flow/index.html#bipartite_vertex_cover)、[Dulmage–Mendelsohn 分解](graph_flow/index.html#dulmage_mendelsohn)、[二部グラフの辺彩色](graph_flow/index.html#bipartite_edge_coloring)、[最大重み二部マッチング](graph_flow/index.html#maximum_weight_bipartite_matching)、[Rank-Maximal マッチング](graph_flow/index.html#rank_maximal_matching)、[一般グラフの最大重みマッチング（重み付き Blossom）](graph_flow/index.html#general_weighted_matching)
- 費用・下限つきの流れ：[最小費用 b-フロー（逐次最短路）](graph_flow/index.html#min_cost_b_flow)、[最小費用循環流](graph_flow/index.html#min_cost_circulation)、[最小費用 b-フロー（コストスケーリング）](graph_flow/index.html#cost_scaling_b_flow)、[下限つきの流れ](graph_flow/index.html#lower_bound_flow)

Dinic・最小カット・二部最大マッチングの 3 件は `graph_flow/model.js`、残りの 15 件は `graph_flow/variants_model.js` で計算します。どちらも C++ の手順（Dinic の層と current arc、FIFO の push・relabel、Gusfield 法の親の付け替え、Hopcroft–Karp の最短交互路、ハンガリアン法のポテンシャル、Boost の重み付き Blossom の双対の更新、ε を半分ずつ下げるコストスケーリングなど）をたどるので、同じ入力なら流量・辺番号・ポテンシャル・組の並びまで C++ と一致します。`graph_flow_variants_model_test.js` は作業中に C++ で出した 131 件の出力と比べ、カット・マッチング・流れ・選び方の全探索とも乱択で比べます。最小費用の 3 件は被約費用の相補性も確かめます。15 件はすべて旧ページ（graph_a・graph_extensions・graph_advanced・b_7_11）から移したもので、旧ページの URL はこのページへ転送します。図のために入力の大きさを絞ったところは、各図解の「図で省略していること」に書いています。

Dinic・最小カット・Push-Relabel の図は始点からの BFS の層ごとに頂点を列に並べ、二部グラフは左右 2 列に並べます。Dinic は流量の上限 limit を指定でき、残余辺で終点に届く間は最小カットを未確定と表示します。最小カットは常に流し切ります。Project Selection と DynamicUnitFlow は操作列で、条件や辺を足しながら答えの変化を追えます。

## 3.10 グラフの組合せ構造・数え上げ（23 件）

[グラフの組合せ構造・数え上げの図解](graph_combinatorics/index.html) / [API・usage・計算量・問題例](../docs/graph_combinatorics/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 9 番目のページです。

- 部分構造の列挙：[三角形の列挙](graph_combinatorics/index.html#triangles)、[長さ 4 の閉路 C4 を数える](graph_combinatorics/index.html#count_four_cycles)、[クリークの列挙](graph_combinatorics/index.html#cliques)、[極大クリークの列挙（Bron–Kerbosch）](graph_combinatorics/index.html#maximal_clique_enumeration)
- クリーク・独立集合・彩色：[最大クリーク](graph_combinatorics/index.html#maximum)、[最大独立集合](graph_combinatorics/index.html#independent)、[彩色数・最小彩色](graph_combinatorics/index.html#coloring)、[彩色多項式](graph_combinatorics/index.html#chromatic_polynomial)、[辺彩色（Vizing の Δ + 1 色）](graph_combinatorics/index.html#vizing_edge_coloring)
- 数え上げ：[全域木の数（行列木定理）](graph_combinatorics/index.html#trees)、[有向 Euler 閉路の数（BEST 定理）](graph_combinatorics/index.html#euler_circuit_count)、[ラベル付き連結グラフの数](graph_combinatorics/index.html#connected_graph_count)、[強連結な有向グラフの数](graph_combinatorics/index.html#strongly_connected_graph_count)
- パス・被覆・木：[辺素・頂点素なパス](graph_combinatorics/index.html#disjoint_paths)、[費用最小の辺素・頂点素なパス](graph_combinatorics/index.html#min_cost_disjoint_paths)、[最小 Steiner 木（Dreyfus–Wagner）](graph_combinatorics/index.html#steiner_tree)、[DAG の最小パス被覆](graph_combinatorics/index.html#dag_minimum_path_cover)、[DAG の最大反鎖（Dilworth）](graph_combinatorics/index.html#dag_maximum_antichain)、[最小辺被覆](graph_combinatorics/index.html#minimum_edge_cover)
- 同型・構造・次数列：[グラフ同型の簡易判定（1-WL）](graph_combinatorics/index.html#graph_isomorphism_filter)、[グラフの厳密な同型判定](graph_combinatorics/index.html#graph_isomorphism)、[二端子直並列グラフの分解](graph_combinatorics/index.html#series_parallel_decomposition)、[次数列の判定と構成（Erdős–Gallai・Havel–Hakimi）](graph_combinatorics/index.html#degree_sequence)

三角形・クリーク・極大クリーク・最大クリーク・最大独立集合・彩色数・行列木定理の 7 件は `graph_combinatorics/model.js`、残りの 16 件は `graph_combinatorics/variants_model.js` で計算します。辺素・頂点素なパス（Dinic）と、最小パス被覆・最大反鎖・二部グラフの最小辺被覆（Hopcroft–Karp）は、フロー・マッチングのページの `graph_flow/variants_model.js` を使います。どちらも C++ の手順（(次数, 番号) の向き、Bron–Kerbosch の pivot、部分集合 DP、素数 mod の行列式、Dreyfus–Wagner の併合と Dijkstra、Edmonds の花、KACTL の fan と交互路、ポテンシャル付きの最小費用流、1-WL の色の辞書、直並列の縮約のキューなど）をたどるので、同じ入力なら列挙の順・辺番号・色・分解木の節の番号まで C++ と一致します。`graph_combinatorics_variants_model_test.js` は作業中に C++ で出した 138 件の出力と比べ、彩色・閉路・辺部分集合・パスの組・頂点置換・グラフの全列挙とも乱択で比べます。移した 17 件は旧ページ（graph_extensions・graph_advanced・b_7_11）から移したもので、旧ページの URL はこのページへ転送します。図のために入力の大きさを絞ったところは、各図解の「図で省略していること」に書いています。

二部グラフ（最小パス被覆・最大反鎖の左右、二部グラフの最小辺被覆）は左右 2 列に、頂点を入口・出口に分けた網（素なパスの 2 件）は頂点ごとの列に、ほかのグラフは円に並べます。行列式を使う 2 件（行列木定理・BEST 定理）は消去の各段の行列を、数え上げの 2 件は漸化式の表を、Steiner 木は terminal の部分集合ごとの dp の表を出します。

## 3.11 木（25 件）

[木の図解](tree/index.html) / [API・usage・計算量・問題例](../docs/tree/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 10 番目のページです。

- 根付き木の基本：[根付き木（親・深さ・部分木の区間）](tree/index.html#rooted)、[オイラーツアー](tree/index.html#euler)、[LCA（ダブリング）](tree/index.html#lca)、[ダブリング（k 回先の遷移）](tree/index.html#lifting)、[仮想木](tree/index.html#virtual_tree)
- 木 DP：[木 DP（独立集合の数）](tree/index.html#dp)、[全方位木 DP（距離の和）](tree/index.html#rerooting)、[DSU on Tree](tree/index.html#dsu_on_tree)
- 分解と距離のクエリ：[根を変えたときの部分木（HLD の区間）](tree/index.html#rerooted_subtree)、[Contour Query](tree/index.html#contour_query)、[木の距離分布](tree/index.html#tree_distance_distribution)
- 木の形・同型：[木の直径](tree/index.html#diameter)、[木の中心](tree/index.html#tree_center)、[木のハッシュ](tree/index.html#tree_hash)、[木の同型判定](tree/index.html#tree_isomorphism)、[Prüfer Code](tree/index.html#prufer_code)
- Static Top Tree：[Static Top Tree](tree/index.html#static_top_tree)、[動的な全方位木 DP](tree/index.html#dynamic_rerooting)、[動的な木の直径](tree/index.html#dynamic_tree_diameter)
- 動的な木（link・cut）：[Link-Cut Tree](tree/index.html#link_cut_tree)、[Euler Tour Tree](tree/index.html#euler_tour_tree)、[Dynamic Top Tree](tree/index.html#dynamic_top_tree)、[Lazy Top Tree](tree/index.html#lazy_top_tree)、[動的な部分木の集約](tree/index.html#dynamic_subtree_aggregate)、[完全動的木 DP](tree/index.html#fully_dynamic_tree_dp)

根付き木・オイラーツアー・LCA・ダブリング・木 DP・全方位木 DP・直径の 7 件は `tree/model.js`、静的な 12 件は `tree/variants_model.js`、辺を足し消しする 6 件は `tree/dynamic_model.js` で計算します。どれも C++ の手順（RootedTree の DFS の隣接順、HLD で子を積む順、Static Top Tree の平衡な分け方、ContourIndex の重心の順、std::map で振る AHU の番号、splitmix64 の salt と treap の優先度、Link-Cut Tree と Top Tree の splay の回転・rake の木の形）をなぞるので、答えだけでなく中の構造も C++ と同じになります。作業中に C++ を動かして突き合わせ、その出力 154 個を `verify/visualizations/tree_variants_model_test.js` に残しています。

木は根から下へ、子を行きがけ順に左から並べて描きます。Link-Cut Tree・Euler Tour Tree・Top Tree は「表している森」と「中の二分木（splay・treap）」を並べ、path-parent や light の辺を点線で描きます。

## 3.12 DP・最適化（42 件）

[動的計画法・DP最適化の図解](dp_optimization/index.html) / [API・usage・計算量・問題例](../docs/dp_optimization/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 11 番目のページです。

- 列の DP：[LIS](dp_optimization/index.html#lis)、[LCS](dp_optimization/index.html#lcs)、[編集距離](dp_optimization/index.html#edit)、[ビット並列 LCS](dp_optimization/index.html#bit_parallel_lcs)、[Myers の編集距離](dp_optimization/index.html#myers_edit_distance)、[最適解の個数](dp_optimization/index.html#optimal_solution_count)
- ナップサック：[0-1](dp_optimization/index.html#zero-one)、[個数制限なし](dp_optimization/index.html#unbounded)、[個数制限](dp_optimization/index.html#bounded)、[Bitset](dp_optimization/index.html#bitset)、[復元](dp_optimization/index.html#knapsack_reconstruction)、[重さの種類が少ない](dp_optimization/index.html#small_weight_knapsack)、[分枝限定法](dp_optimization/index.html#branch_bound_knapsack)
- 区間・桁・部分集合・長方形：[区間 DP](dp_optimization/index.html#interval)、[桁 DP](dp_optimization/index.html#digit)、[部分集合 DP](dp_optimization/index.html#subset)、[最大長方形](dp_optimization/index.html#rectangle)、[二値グリッドの最大長方形](dp_optimization/index.html#grid)、[Knuth 最適化](dp_optimization/index.html#knuth_optimization)
- Monge・単調性による高速化：[分割統治 DP](dp_optimization/index.html#divide_conquer_dp)、[Monotone Minima](dp_optimization/index.html#monotone_minima)、[SMAWK](dp_optimization/index.html#smawk)、[LARSCH](dp_optimization/index.html#larsch)、[Monge 最短路](dp_optimization/index.html#monge_shortest_path)、[辺の数を指定した Monge 最短路](dp_optimization/index.html#monge_shortest_path_k_edges)、[Monge 行列の min-plus 積](dp_optimization/index.html#monge_matrix_product)、[Min-Plus 畳み込み](dp_optimization/index.html#min_plus_convolution)、[Aliens Trick](dp_optimization/index.html#aliens_trick)
- 直線・凸関数：[CHT で DP](dp_optimization/index.html#convex_hull_trick_dp)、[Li Chao 木](dp_optimization/index.html#li_chao_tree)、[Li Chao 木で DP](dp_optimization/index.html#li_chao_dp)、[Slope Trick](dp_optimization/index.html#slope_trick)、[重み付き Slope Trick](dp_optimization/index.html#weighted_slope_trick)
- 行列・畳み込みの DP：[動的な有限状態 DP](dp_optimization/index.html#dynamic_finite_state_dp)、[オンライン畳み込み DP](dp_optimization/index.html#online_offline_dp)、[Four Russians](dp_optimization/index.html#four_russians)
- 状態空間の探索：[フロンティア法](dp_optimization/index.html#frontier_dp)、[Exact Cover](dp_optimization/index.html#exact_cover)、[SAT](dp_optimization/index.html#sat_solver)、[A*](dp_optimization/index.html#a_star)、[IDA*](dp_optimization/index.html#ida_star)、[双方向 BFS](dp_optimization/index.html#bidirectional_search)

基本の 12 件（LIS・LCS・編集距離・ナップサック 4 種・区間・桁・部分集合・最大長方形 2 種）は `dp_optimization/model.js`、移してきた 30 件は `dp_optimization/variants_model.js`・`convex_model.js`（CHT・Li Chao・Slope Trick）・`search_model.js`（探索）で計算します。どれも C++ と同じ手順・同じ同点の扱い（最大長方形は最初の棒・上の行、Monge の最小は最も左など）で動かし、204 件の C++ の出力・素朴解と比べています。探索のグラフは start からの距離で列に並べます。

## 3.13 基本数論（34 件）

[基本数論の図解](number_theory_basic/index.html) / [API・usage・計算量・問題例](../docs/number_theory_basic/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 12 番目のページです。

- GCD・逆元・合同式：[GCD・LCM](number_theory_basic/index.html#gcd)、[拡張 Euclid](number_theory_basic/index.html#extended)、[mod 逆元](number_theory_basic/index.html#inverse)、[線形合同方程式](number_theory_basic/index.html#linear_congruence)、[中国剰余定理](number_theory_basic/index.html#crt)、[Garner](number_theory_basic/index.html#garner)、[Batch Inversion](number_theory_basic/index.html#batch_inversion)
- 累乗・根・位数・離散対数：[mod 累乗](number_theory_basic/index.html#pow)、[整数 k 乗根](number_theory_basic/index.html#integer_kth_root)、[mod テトレーション](number_theory_basic/index.html#mod_tetration)、[mod 平方根](number_theory_basic/index.html#mod_sqrt)、[mod k 乗根](number_theory_basic/index.html#mod_kth_root)、[原始根](number_theory_basic/index.html#primitive_root)、[Carmichael 関数と位数](number_theory_basic/index.html#multiplicative_order)、[離散対数](number_theory_basic/index.html#discrete_log)、[使い回せる離散対数の表](number_theory_basic/index.html#discrete_log_table)
- 素数・約数・乗法的関数：[エラトステネスの篩](number_theory_basic/index.html#sieve)、[SPF の線形篩](number_theory_basic/index.html#spf)、[区間篩](number_theory_basic/index.html#segmented_sieve)、[素因数分解](number_theory_basic/index.html#factor)、[約数の列挙](number_theory_basic/index.html#divisors)、[Euler の φ](number_theory_basic/index.html#euler_phi)、[Möbius の μ](number_theory_basic/index.html#mobius)、[素数の個数（Lucy DP）](number_theory_basic/index.html#prime_count)、[商の列挙](number_theory_basic/index.html#quotient_enumeration)
- Floor Sum とその仲間：[Floor Sum](number_theory_basic/index.html#floor_sum)、[多項式の Floor Sum](number_theory_basic/index.html#floor_sum_polynomial)、[重み付きの mod の和](number_theory_basic/index.html#mod_sum_polynomial)、[一次式の mod の最小値](number_theory_basic/index.html#min_mod_linear)
- 二項係数・連分数・二次の整数：[Lucas の定理](number_theory_basic/index.html#lucas)、[連分数と最良近似](number_theory_basic/index.html#continued_fraction)、[Pell 方程式](number_theory_basic/index.html#pell_equation)、[Gaussian 整数](number_theory_basic/index.html#gaussian_integer)、[二平方和](number_theory_basic/index.html#sum_two_squares)

基本の 8 件（GCD・拡張 Euclid・mod 逆元・mod 累乗・篩・SPF・素因数分解・約数）は `number_theory_basic/model.js`、移してきた 26 件は `number_theory_basic/modular_model.js`（合同式・累乗・根・離散対数・Lucas）・`arithmetic_model.js`（篩・乗法的関数・商・Floor Sum・連分数・Pell・Gaussian 整数）で計算します。どれも C++ と同じ手順・同じ打ち切り・同じ例外の条件で動かし、C++ の出力と比べています。

8モードで負数・整数極値・指数・法・篩の上限・分解する数を変更できます。0・1・逆元なし・LCM超過・平方等の例、前後のステップ・再生・次の段階への移動に対応します。計算はBigIntで行い、Euclidの係数・累乗のビット・篩の除去・SPFの生成と分解経路・約数の2列を表示します。図解の上限は篩80・試し割り10,000です。余り0の係数もBigIntで表示しますが、C++はその不要な計算を省きます。mod乗算の各加算は再現しません。

## 3.14 高度な数論（21 件）

[高度な数論の図解](number_theory_convolution/index.html) / [API・usage・計算量・問題例](../docs/number_theory_convolution/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 13 番目のページです。

- 約数・倍数のゼータ／メビウス変換：[約数ゼータ変換](number_theory_convolution/index.html#divisor-zeta)、[約数メビウス変換](number_theory_convolution/index.html#divisor-mobius)、[倍数ゼータ変換](number_theory_convolution/index.html#multiple-zeta)、[倍数メビウス変換](number_theory_convolution/index.html#multiple-mobius)
- Dirichlet・GCD・LCM 畳み込みと逆元：[Dirichlet 畳み込み](number_theory_convolution/index.html#dirichlet)、[GCD 畳み込み](number_theory_convolution/index.html#gcd)、[LCM 畳み込み](number_theory_convolution/index.html#lcm)、[Dirichlet 逆元（配列）](number_theory_convolution/index.html#dirichlet_inverse)、[乗法的関数の表と累積和](number_theory_convolution/index.html#multiplicative_function_sum)
- 商 floor(N/i) の表で数える：[約数の個数の和](number_theory_convolution/index.html#divisor_count_sum)、[φ の総和](number_theory_convolution/index.html#summatory_totient)、[Mertens 関数](number_theory_convolution/index.html#mertens)、[平方因子を持たない数の個数](number_theory_convolution/index.html#square_free_counting)、[商の表の Dirichlet 積](number_theory_convolution/index.html#dirichlet_prefix_product)、[商の表の Dirichlet 逆元](number_theory_convolution/index.html#dirichlet_prefix_inverse)
- 素数の個数・和と乗法的関数の総和：[素数の個数（Lucy DP）](number_theory_convolution/index.html#prime_counting)、[素数の和](number_theory_convolution/index.html#prime_sum)、[Min_25 篩](number_theory_convolution/index.html#min25_sieve)、[素数での和からの総和](number_theory_convolution/index.html#multiplicative_summatory)
- 64 ビットの素数判定・素因数分解：[Miller–Rabin](number_theory_convolution/index.html#primality)、[Pollard–Rho](number_theory_convolution/index.html#rho)

変換と畳み込みの 7 件は `number_theory_convolution/model.js`、移してきた 13 件と商の表の Dirichlet 逆元は `number_theory_convolution/summatory_model.js`（商の表・篩・Lucy DP・Min_25）・`factor_model.js`（Miller–Rabin・Pollard–Rho）で計算します。どれも C++ と同じ手順・同じ例外の条件で動かし、C++ の出力と比べています。法 0（long long）の変換・畳み込みは、C++ と同じく途中の値があふれた時点で overflow_error です。Pollard–Rho は C++ と同じ seed・SplitMix64・Brent の手順なので、見つかる因数の順まで一致します。

## 3.15 組合せ論（32 件）

[組合せ論の図解](combinatorics/index.html) / [API・usage・計算量・問題例](../docs/combinatorics/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 14 番目のページです。

- 階乗・二項係数：[階乗・逆階乗](combinatorics/index.html#factorial)、[二項係数](combinatorics/index.html#binomial)、[順列](combinatorics/index.html#permutation)、[組合せ](combinatorics/index.html#combination)、[Catalan 数](combinatorics/index.html#catalan)、[重複組合せ](combinatorics/index.html#multiset)、[二項係数の累積和](combinatorics/index.html#binomial_prefix_sum)、[任意の法での二項係数](combinatorics/index.html#prime_power_binomial)、[大きな n の階乗](combinatorics/index.html#large_factorial)、[q 二項係数](combinatorics/index.html#q_binomial)
- 包除・軌道の数え上げ：[包除原理](combinatorics/index.html#inclusion)、[Montmort 数](combinatorics/index.html#derangements)、[Burnside の補題](combinatorics/index.html#burnside)、[Pólya の数え上げ](combinatorics/index.html#polya)
- 数の三角表と数列：[Stirling 数](combinatorics/index.html#stirling)、[Bell 数](combinatorics/index.html#bell)、[分割数](combinatorics/index.html#partition_numbers)、[Eulerian 数](combinatorics/index.html#eulerian_numbers)、[Bernoulli 数](combinatorics/index.html#bernoulli_numbers)、[Narayana 数](combinatorics/index.html#narayana)、[小さな素数を法とする Stirling 数](combinatorics/index.html#stirling_small_prime)、[ラベルなし木の数](combinatorics/index.html#unlabeled_trees)
- 数列の変換：[Stirling 変換](combinatorics/index.html#stirling_transform)、[二項変換](combinatorics/index.html#binomial_transform)、[冪基底と階乗冪基底](combinatorics/index.html#factorial_basis)、[Lagrange 反転](combinatorics/index.html#lagrange_inversion)、[標本点のずらし](combinatorics/index.html#shift_sample_points)、[Lah・Euler 変換](combinatorics/index.html#combinatorial_transforms)
- Young 図形・RSK・単調列：[標準盤の列挙](combinatorics/index.html#young_tableaux)、[フック長公式](combinatorics/index.html#hook_length)、[RSK 対応](combinatorics/index.html#rsk)、[境界つき単調列](combinatorics/index.html#bounded_monotone)

階乗・二項係数・包除の 7 件は `combinatorics/model.js`、移してきた 25 件は `combinatorics/sequences_model.js`（三角表・数列・変換・包除と軌道）と `structure_model.js`（素冪・巨大な引数・Young 図形・RSK・単調列）で計算します。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。法 1・合成数の法・2^63 − 1 近くの法も C++ と同じ値になります。漸化式・表・挿入の手順は C++ のとおりにたどります。C++ が速さのために使う部分（大きな n の階乗の多点評価、境界つき単調列の NTT による分割統治、Lah・Euler 変換の exp・log、標本点のずらしの多点評価など）は、図では素朴な計算に置き換えています。置き換えと入力の上限は、各図解の「図で省略していること」に書いています。

## 3.16 畳み込み（28 件）

[畳み込みの図解](convolution/index.html) / [API・usage・計算量・問題例](../docs/convolution/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 15 番目のページです。

- NTT と mod の畳み込み：[NTT](convolution/index.html#ntt)、[mod p の畳み込み](convolution/index.html#convolution)、[整数の畳み込み（3 素数の CRT）](convolution/index.html#integer)、[任意の法の畳み込み](convolution/index.html#convolution_mod)、[mod 2^64 の畳み込み](convolution/index.html#convolution_u64)、[64 ビットの NTT](convolution/index.html#ntt64)、[AVX2 の NTT](convolution/index.html#ntt_avx2)、[NTT の長さの倍化](convolution/index.html#ntt_doubling)、[NTT の上限を超える畳み込み](convolution/index.html#convolution_large)
- FFT（浮動小数点）：[実数の FFT](convolution/index.html#fft-real)、[複素数の FFT](convolution/index.html#fft-complex)、[FFT による畳み込み](convolution/index.html#convolution-fft)、[Rader 法](convolution/index.html#rader_fft)、[Bluestein 法](convolution/index.html#bluestein_fft)
- 中間積・転置・オンライン・等比点：[中間積](convolution/index.html#middle_product)、[巡回積による中間積](convolution/index.html#fast_middle_product)、[転置原理](convolution/index.html#transposed_convolution)、[オンライン（Relaxed）畳み込み](convolution/index.html#relaxed_convolution)、[Chirp-Z 変換](convolution/index.html#chirp_z)
- 係数の環・添字を変えた畳み込み：[Karatsuba 法](convolution/index.html#karatsuba)、[nimber の畳み込み](convolution/index.html#convolution_nimber)、[添字の積の畳み込み](convolution/index.html#multiplicative_convolution)、[多次元の畳み込み](convolution/index.html#multidimensional_convolution)、[多次元の巡回畳み込み](convolution/index.html#multidimensional_cyclic_convolution)、[GCD・LCM 畳み込み](convolution/index.html#gcd_lcm_convolution)、[Min-Plus 畳み込み](convolution/index.html#min_plus_convolution)
- ビット演算の添字（集合関数）：[Walsh–Hadamard 変換](convolution/index.html#fwht)、[AND・OR・XOR の畳み込み](convolution/index.html#bitwise_convolution)

NTT・FFT と mod p・整数の畳み込みの 6 件は `convolution/model.js`、移してきた 20 件は `convolution/product_model.js`（係数の環・中間積・転置・オンライン・多次元・等比点）と `transform_model.js`（64 ビット・AVX2・倍化の NTT、Rader・Bluestein の FFT、FWHT・ビット演算の畳み込み）で計算します。GCD・LCM 畳み込みは[高度な数論の図解](number_theory_convolution/index.html#gcd)、Min-Plus 畳み込みは[動的計画法・DP最適化の図解](dp_optimization/index.html#min_plus_convolution)と同じモデルを使います。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています（浮動小数点の FFT は 10^-6 の桁まで）。NTT の容量（法 17 なら 16、法 97 なら 32）を超える長さの例外、素朴な積と NTT・Karatsuba の切り替え（短い方が 32 以下か）、long long の範囲の確認も C++ のとおりです。巡回積・桁の畳み込み・ブロックの積など、内側で使う畳み込みの値は定義どおりの和で求め、NTT の各段は NTT の図解で追えるようにしています。置き換えと入力の上限は、各図解の「図で省略していること」に書いています。

## 3.17 多項式・形式的冪級数（33 件）

[多項式・形式的冪級数の図解](fps/index.html) / [API・usage・計算量・問題例](../docs/fps/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 16 番目のページです。

- 多項式の基本演算：[加減乗](fps/index.html#polynomial)、[微分・積分・切り詰め](fps/index.html#calculus)、[除算](fps/index.html#division)、[Taylor Shift](fps/index.html#taylor)、[不定和分](fps/index.html#polynomial_prefix_sum)
- FPS の Newton 法・係数の漸化式：[逆数](fps/index.html#inv)、[対数](fps/index.html#log)、[指数](fps/index.html#exp)、[累乗](fps/index.html#pow)、[平方根](fps/index.html#sqrt)、[疎な FPS](fps/index.html#sparse_fps)、[オンライン FPS](fps/index.html#online_fps)、[合成逆関数](fps/index.html#compositional_inverse)、[微分方程式](fps/index.html#differential_equation)、[多変数 FPS](fps/index.html#multivariate_fps)
- 係数の取り出し・合成・変数変換：[Bostan–Mori](fps/index.html#bostan)、[Power Projection](fps/index.html#power_projection)、[合成](fps/index.html#composition)、[高速合成](fps/index.html#fast_composition)、[一次分数変換](fps/index.html#fractional_linear_transform)、[部分和の数え上げ](fps/index.html#sharp_p_subset_sum)
- 多点評価・補間・部分分数：[多点評価](fps/index.html#multipoint)、[補間](fps/index.html#interpolation)、[積木](fps/index.html#subproduct_tree)、[部分分数分解](fps/index.html#partial_fraction)、[多項式行列](fps/index.html#polynomial_matrix)
- 有限体の多項式：[GCD](fps/index.html#polynomial_gcd)、[拡張互除法・剰余の逆元](fps/index.html#polynomial_extended_gcd)、[剰余つき累乗](fps/index.html#polynomial_mod_pow)、[終結式・判別式](fps/index.html#polynomial_resultant)、[因数分解](fps/index.html#polynomial_factorization)、[根の列挙](fps/index.html#polynomial_roots)、[Composed Sum / Product](fps/index.html#composed_polynomial)

基本の 12 件は `fps/model.js`、移してきた 21 件は `fps/polynomial_model.js`（GCD・終結式・因数分解・根・積木・部分分数・多項式行列・Composed など、多項式としての操作）と `series_model.js`（合成・合成逆関数・疎な FPS・オンライン FPS・Power Projection・高速合成・一次分数変換・多変数 FPS・微分方程式・部分和の数え上げ）で計算します。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。fps_max_size（法 17 なら 8、法 97 なら 16）を超える精度の例外、因数分解・根の列挙の乱択（C++ と同じ SplitMix64 の乱数）も同じです。

## 3.18 線形漸化式・母関数（14 件）

[線形漸化式・母関数の図解](linear_recurrence/index.html) / [API・usage・計算量・問題例](../docs/linear_recurrence/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 17 番目のページです。

- 定数係数の漸化式の第 N 項：[行列累乗](linear_recurrence/index.html#matrix)、[Kitamasa 法](linear_recurrence/index.html#kitamasa)、[Bostan–Mori](linear_recurrence/index.html#bostan)、[連続する項](linear_recurrence/index.html#recurrence_slice)
- 観測からの推定：[Berlekamp–Massey](linear_recurrence/index.html#berlekamp)、[漸化式の推定と第 N 項](linear_recurrence/index.html#infer_nth)、[Reeds–Sloane（合成数の法）](linear_recurrence/index.html#reeds_sloane)
- 多項式係数の漸化式：[P-recursive 数列](linear_recurrence/index.html#p_recursive)、[Holonomic 数列](linear_recurrence/index.html#holonomic)
- 母関数：[有理母関数](linear_recurrence/index.html#rational_generating_function)、[係数抽出](linear_recurrence/index.html#coefficient_extraction)、[多項式重みの等比和](linear_recurrence/index.html#polynomial_geometric_sum)、[指数型母関数](linear_recurrence/index.html#egf)、[SET・SEQ・CYC](linear_recurrence/index.html#combinatorial_composition)

行列累乗・Kitamasa・Berlekamp–Massey・Bostan–Mori の 4 件は `linear_recurrence/model.js`、移してきた 10 件は `linear_recurrence/variants_model.js` で計算します（多項式の演算は[多項式・形式的冪級数の図解](fps/index.html)の `polynomial_model.js` を共有します）。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。fps_max_size（法 17 なら 8、法 97 なら 16）を超える長さの例外、holonomic_nth の予算（budget）と多項式行列の積の容量の検査、Reeds–Sloane の素数冪ごとの計算と中国剰余定理も C++ のとおりです。C++ が速さのために使う NTT の積や、holonomic_nth のブロックごとの多項式行列と多点評価は、図では定義どおりの和や 1 項ずつの計算に置き換えています。置き換えと入力の上限は、各図解の「図で省略していること」に書いています。

## 3.19 集合関数・Bitmask変換（16 件）

[集合関数の図解](set_function/index.html) / [API・usage・計算量・問題例](../docs/set_function/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 18 番目のページです。

- 部分集合・上位集合の列挙：[Submask の列挙](set_function/index.html#submask)、[Supermask の列挙](set_function/index.html#supermask)
- ゼータ・メビウス変換：[SOS DP](set_function/index.html#sos)、[部分集合ゼータ変換](set_function/index.html#subset-zeta)、[部分集合メビウス変換](set_function/index.html#subset-mobius)、[上位集合ゼータ変換](set_function/index.html#superset-zeta)、[上位集合メビウス変換](set_function/index.html#superset-mobius)、[Ranked Zeta Transform](set_function/index.html#ranked_zeta_transform)
- 部分集合畳み込み：[部分集合畳み込み](set_function/index.html#subset_convolution)、[素数 mod の部分集合畳み込み](set_function/index.html#fast_subset_convolution)、[交差の大きさ別の畳み込み](set_function/index.html#intersection_convolution)、[オンライン部分集合畳み込み](set_function/index.html#online_subset_convolution)
- 集合冪級数（SPS）：[inv・exp・log](set_function/index.html#set_power_series)、[SPS の合成](set_function/index.html#sps_composition)、[集合分割](set_function/index.html#set_partition)、[SPS Power Projection](set_function/index.html#sps_power_projection)

列挙と 5 つの変換の 7 件は `set_function/model.js`、移してきた 9 件は `set_function/variants_model.js` で計算します（mod の演算は[基本数論の図解](number_theory_basic/index.html)の `modular_model.js` を共有します）。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。長さが 2 冪でないときの invalid_argument、long long の途中の超過で投げる overflow_error、素数でない法を素数の法が要る API に渡したときのコンパイルエラー（static_assert）、SPS の inv・exp・log の f[∅] の条件（domain_error）、OnlineSubsetConvolution の 24 ビットを超える長さや満杯での push（length_error）も C++ のとおりです。表は 16 項（4 ビット）まで、列挙は自由なビット 8 個までにしています。C++ にこの上限はありません。

## 3.20 線形代数（26 件）

[線形代数の図解](linear_algebra/index.html) / [API・usage・計算量・問題例](../docs/linear_algebra/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 19 番目のページです。

- 行列と演算：[行列（転置・単位行列）](linear_algebra/index.html#matrix)、[行列積](linear_algebra/index.html#product)、[行列累乗](linear_algebra/index.html#power)、[半環の行列](linear_algebra/index.html#semiring_matrix)、[疎行列（CSR）](linear_algebra/index.html#sparse_matrix)
- 連立一次方程式・逆行列・部分空間：[連立一次方程式](linear_algebra/index.html#gauss)、[逆行列](linear_algebra/index.html#inverse)、[GF(2) の連立方程式](linear_algebra/index.html#gf2_gauss)、[XOR 基底](linear_algebra/index.html#xor)、[部分空間の交差](linear_algebra/index.html#space_intersection)、[低ランク更新](linear_algebra/index.html#low_rank_update)
- 行列式・Pfaffian・パーマネント：[任意の法の行列式](linear_algebra/index.html#determinant_any_mod)、[整数の行列式（Bareiss）](linear_algebra/index.html#determinant_integer)、[Pfaffian](linear_algebra/index.html#pfaffian)、[パーマネント（Ryser）](linear_algebra/index.html#permanent)、[ハフニアン](linear_algebra/index.html#hafnian)
- 特性多項式・最小多項式・標準形：[特性多項式（Hessenberg）](linear_algebra/index.html#characteristic_polynomial)、[特性多項式の Krylov 法](linear_algebra/index.html#characteristic_polynomial_fast)、[最小多項式](linear_algebra/index.html#minimal_polynomial)、[Frobenius 標準形](linear_algebra/index.html#frobenius_normal_form)、[Smith 標準形・整数／合同式の連立方程式](linear_algebra/index.html#smith_normal_form)、[Hermite 標準形](linear_algebra/index.html#hermite_normal_form)
- ブラックボックス線形代数：[ブラックボックス線形代数](linear_algebra/index.html#black_box)、[Wiedemann 法](linear_algebra/index.html#wiedemann)
- 有限体の多項式：[GF(2) の多項式](linear_algebra/index.html#gf2_polynomial)、[有限体の拡大](linear_algebra/index.html#finite_extension_field)

基本の 5 件（行列・行列積・行列累乗・連立一次方程式・XOR 基底）は `linear_algebra/model.js`、移してきた 21 件のうち体（素数 mod・double）の上の 12 件は `linear_algebra/field_model.js`、整数・半環・組合せの 9 件は `linear_algebra/integer_model.js` で計算します（mod の演算は[基本数論の図解](number_theory_basic/index.html)の `modular_model.js` を共有します）。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。乱数を使う wiedemann_solve・characteristic_polynomial_fast は C++ と同じ std::mt19937_64 と libstdc++ の uniform_int_distribution で同じ乱数を引きます。形の違反の invalid_argument、long long の途中の超過で投げる overflow_error、素数でない法を素数の法が要る API に渡したときのコンパイルエラー（static_assert）、0 の逆元の domain_error、範囲外の格納項の out_of_range も C++ のとおりです。行列は 4×4〜8×8 まで（API ごとに違います）、GF(2) の多項式は 2^128 未満にしています。C++ にこの上限はありません。行列木定理（linear_algebra/matrix_tree.hpp は graph_combinatorics/matrix_tree.hpp の転送）は[グラフの組合せ構造の図解](graph_combinatorics/index.html#trees)にあります。

## 3.21 文字列アルゴリズム（32 件）

[文字列アルゴリズムの図解](string_algorithm/index.html) / [API・usage・計算量・問題例](../docs/string_algorithm/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 20 番目のページです。

- 照合・border：[Z Algorithm](string_algorithm/index.html#z)、[Prefix Function](string_algorithm/index.html#prefix)、[KMP 法](string_algorithm/index.html#kmp)、[Border Tree・周期](string_algorithm/index.html#border_tree)、[Online Z](string_algorithm/index.html#online_z)、[ワイルドカード照合](string_algorithm/index.html#wildcard_pattern_matching)
- ハッシュ：[ローリングハッシュ](string_algorithm/index.html#hash)、[二次元ローリングハッシュ](string_algorithm/index.html#rolling_hash_2d)、[動的ローリングハッシュ](string_algorithm/index.html#dynamic_rolling_hash)
- 接尾辞配列・索引：[接尾辞配列](string_algorithm/index.html#suffix)、[LCP 配列](string_algorithm/index.html#lcp)、[接尾辞木](string_algorithm/index.html#suffix_tree)、[BWT と逆 BWT](string_algorithm/index.html#burrows_wheeler)、[FM-index](string_algorithm/index.html#fm_index)、[LZ77 分解](string_algorithm/index.html#lempel_ziv)、[複数文字列の比較](string_algorithm/index.html#multi_string_compare)、[区間の周期](string_algorithm/index.html#substring_period)、[Runs の列挙](string_algorithm/index.html#runs_enumeration)
- Trie・オートマトン：[Trie](string_algorithm/index.html#trie)、[Aho–Corasick](string_algorithm/index.html#aho_corasick)、[Suffix Automaton](string_algorithm/index.html#suffix_automaton)、[SAM の k 番目・全出現位置](string_algorithm/index.html#suffix_automaton_utilities)、[一般化 Suffix Automaton](string_algorithm/index.html#generalized_suffix_automaton)、[最長共通部分文字列](string_algorithm/index.html#longest_common_substring)、[部分列オートマトン](string_algorithm/index.html#subsequence_automaton)
- 回文：[Manacher](string_algorithm/index.html#manacher)、[回文木](string_algorithm/index.html#eertree)、[両端回文木](string_algorithm/index.html#double_ended_eertree)、[最小回文分割](string_algorithm/index.html#palindrome_partition)
- 語の性質・比較：[Lyndon 分解](string_algorithm/index.html#lyndon_factorization)、[最小巡回シフト](string_algorithm/index.html#minimum_rotation)、[Semi-local LCS](string_algorithm/index.html#semi_local_lcs)

基本の 8 件（Z・Prefix Function・KMP・ローリングハッシュ・Trie・接尾辞配列・LCP 配列・Manacher）は `string_algorithm/model.js`、移してきた 24 件のうちオートマトン・回文木などの 9 件は `string_algorithm/automaton_model.js`、接尾辞配列を土台にする 9 件は `string_algorithm/index_model.js`、照合・ハッシュ・border の 6 件は `string_algorithm/matching_model.js` で計算します。どれも C++ と同じ値・同じ例外の条件になるように作り、C++ の出力と比べています。文字は UTF-8 のバイト（0〜255、C++ の unsigned char）として扱います。区間や位置の範囲外の out_of_range、不正な base・sample_rate・法・周期の invalid_argument、空の両端回文木からの取り出しの out_of_range も C++ のとおりです。文字列は 6〜32 バイト程度まで（図解ごとに違います）にしています。C++ にこの上限はありません。

## 構文解析（3 件）

[構文解析の図解](parsing/index.html) / [API・usage・計算量](../docs/parsing/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 21 番目のページです。

- 構文解析・オートマトン：[式の構文解析と評価](parsing/index.html#expression_parser)、[DFA・NFA の操作](parsing/index.html#automata)、[正規表現から NFA](parsing/index.html#regex_nfa)

3 件とも `parsing/model.js` で計算します（search_parsing_extensions から移しました）。C++ と同じ節点の番号・状態の番号・同じ例外の条件（ParseError の種類とバイト位置を含む）になるように作り、C++ の出力と比べています。式は 40 バイト、正規表現は 24 バイト、DFA は 12 状態までにしています。C++ にこの上限はありません。

## 3.22 計算幾何（41 件）

[計算幾何の図解](computational_geometry/index.html) / [API・usage・計算量・問題例](../docs/computational_geometry/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 22 番目のページです。

- 点・線分・直線：[点とベクトル](computational_geometry/index.html#vectors)、[線分の交差](computational_geometry/index.html#segments)、[直線の交点](computational_geometry/index.html#lines)、[射影と距離](computational_geometry/index.html#projection)、[頑健な判定](computational_geometry/index.html#robust_predicates)
- 凸包・凸多角形：[凸包](computational_geometry/index.html#hull)、[偏角ソート](computational_geometry/index.html#angle)、[凸多角形の包含判定](computational_geometry/index.html#convex)、[凸多角形の切断](computational_geometry/index.html#cut)、[回転キャリパー](computational_geometry/index.html#calipers)、[最遠点対](computational_geometry/index.html#farthest_pair)、[凸包の層](computational_geometry/index.html#convex_layers)、[ミンコフスキー和](computational_geometry/index.html#minkowski_sum)、[凸多角形の共通部分](computational_geometry/index.html#convex_polygon_intersection)、[凸多角形の各頂点の最遠点](computational_geometry/index.html#convex_farthest_neighbors)、[半平面の共通部分](computational_geometry/index.html#half_plane_intersection)、[動的凸包](computational_geometry/index.html#dynamic_convex_hull)、[三次元の凸包](computational_geometry/index.html#geometry3d)
- 多角形・格子点：[多角形の面積](computational_geometry/index.html#area)、[点と多角形の位置](computational_geometry/index.html#inside)、[多角形の重心](computational_geometry/index.html#polygon_centroid)、[格子多角形の格子点](computational_geometry/index.html#pick)、[有理凸多角形の格子点](computational_geometry/index.html#rational_lattice)、[三角形内の点の数](computational_geometry/index.html#triangle_point_count)、[多角形の三角形分割](computational_geometry/index.html#polygon_triangulation)、[多角形の和集合の面積](computational_geometry/index.html#polygon_union_area)
- 円：[最小包含円](computational_geometry/index.html#minimum_enclosing_circle)、[円の交点](computational_geometry/index.html#circle_intersection)、[円の接線](computational_geometry/index.html#circle_tangents)、[三角形の外接円・内接円・重心・垂心](computational_geometry/index.html#triangle_centers)、[円と多角形の共通部分の面積](computational_geometry/index.html#circle_polygon_area)、[2 円の共通部分の面積](computational_geometry/index.html#circle_intersection_area)、[円の和集合の面積](computational_geometry/index.html#circle_union_area)
- 点集合・平面分割：[最近点対](computational_geometry/index.html#closest)、[Delaunay 三角形分割](computational_geometry/index.html#delaunay)、[Voronoi 図](computational_geometry/index.html#voronoi)、[線分の arrangement](computational_geometry/index.html#segment_arrangement)、[平面埋め込みの面](computational_geometry/index.html#planar_embedding)
- 長方形の和集合：[長方形の和集合の面積](computational_geometry/index.html#rectangle_area)、[長方形の和集合の周長](computational_geometry/index.html#rectangle_perimeter)、[原点を角とする長方形の和集合](computational_geometry/index.html#origin_rectangle_union)

基本の 12 件（点とベクトル・線分の交差・直線の交点・射影と距離・凸包・偏角ソート・凸多角形の包含と切断・回転キャリパー・面積・点と多角形・最近点対）は `computational_geometry/model.js` で計算し、`core_model.js` で手順と図に直します。exact（BigInt の有理数）と floating（double と EPS）を切り替えられます。geometry_extensions の 22 件と b_21_25 の 7 件を移した 29 件は、円の 7 件を `circle_model.js`、凸包・凸多角形の 8 件を `hull_model.js`、長方形と格子点の 5 件を `region_model.js`、平面分割の 6 件を `structure_model.js`、動的凸包・頑健な判定・三次元の凸包を `misc_model.js` で計算します（共通の計算は `kernel.js`）。どれも C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめています。floating の C++ は long double、図は double です。exact の C++ は 64 ビット整数と 128 ビットの有理数なので、図では座標を小さくしてあふれない範囲にしています。b_21_25#manhattan_mst は計算幾何からの共通入口で同じ関数なので、[グラフの探索・最短路・全域木の図解](graph_basic/index.html#manhattan_mst)へ転送します。

## 3.23 組合せ最適化（17 件）

[組合せ最適化の図解](combinatorial_optimization/index.html) / [API・usage・計算量・問題例](../docs/combinatorial_optimization/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 23 番目のページです。

- 割当・マッチング・フロー：[ハンガリアン法](combinatorial_optimization/index.html#hungarian)、[割当問題（最小化・最大化）](combinatorial_optimization/index.html#assignment_problem)、[一般グラフの最大マッチング](combinatorial_optimization/index.html#general_matching)、[最小費用流](combinatorial_optimization/index.html#min_cost_flow)
- マトロイド：[マトロイド交差](combinatorial_optimization/index.html#matroid_intersection)、[グラフ的マトロイド](combinatorial_optimization/index.html#graphic_matroid)、[分割マトロイド](combinatorial_optimization/index.html#partition_matroid)、[最大重み独立集合](combinatorial_optimization/index.html#maximum_weight_independent_set)、[線形マトロイドパリティ](combinatorial_optimization/index.html#linear_matroid_parity)、[マトロイド和・分割](combinatorial_optimization/index.html#matroid_union)、[重み付きマトロイド交差](combinatorial_optimization/index.html#weighted_matroid_intersection)
- 線形計画・整数計画：[線形計画（二段階単体法）](combinatorial_optimization/index.html#linear_program)、[低次元の線形計画](combinatorial_optimization/index.html#low_dimensional_lp)、[整数計画（分枝限定）](combinatorial_optimization/index.html#integer_program)、[分数計画](combinatorial_optimization/index.html#fractional_programming)
- 劣モジュラ関数：[基多面体の貪欲法・Lovász 拡張](combinatorial_optimization/index.html#base_polyhedron)、[劣モジュラ最適化](combinatorial_optimization/index.html#submodular_optimization)

割当・マッチング・最小費用流の 4 件は `combinatorial_optimization/assignment_model.js`、マトロイドの 7 件は `matroid_model.js`、線形計画・整数計画・分数計画・劣モジュラ関数の 6 件は `lp_model.js` で計算します。optimization_extensions の 8 件と b_21_25 のマトロイド 5 件を移しました。どれも C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめています。C++ の独立性オラクルは任意の関数なので、図では一様・分割・グラフ的マトロイドを文で書いて渡します。BigRational（多倍長の有理数）と __int128 の途中の計算は BigInt で同じ値を計算し、分数計画だけは C++ と同じ double で計算します。旧ページの二部最大マッチング（combinatorial_optimization#bipartite）は C++ に同じ名前のヘッダがなく、[フロー・マッチングの二部マッチング](graph_flow/index.html#matching)へ転送します。

## 3.24 ゲーム理論（10 件）

[ゲーム理論の図解](game_theory/index.html) / [API・usage・計算量・問題例](../docs/game_theory/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 24 番目のページです。

- Nim と Grundy 数：[Nim](game_theory/index.html#nim)、[Misère Nim](game_theory/index.html#misere_nim)、[Grundy 数](game_theory/index.html#grundy)、[DAG ゲーム（独立な駒の和）](game_theory/index.html#dag_game)、[周期的な Grundy 数列](game_theory/index.html#periodic_grundy)
- 閉路のあるゲーム・partizan game：[閉路のあるゲーム（retrograde 解析）](game_theory/index.html#graph_game)、[partizan game（和・負号・比較）](game_theory/index.html#partizan_game)、[Q(ω)（ω を含む超現実数）](game_theory/index.html#omega_rational)
- nimber：[nim 積](game_theory/index.html#nim_product)、[nimber（GF(2^64) の四則・累乗・平方根）](game_theory/index.html#nimber)

Nim・Misère Nim・Grundy 数・DAG ゲーム・周期・閉路のあるゲームの 6 件は `game_theory/impartial_model.js`、nim 積と nimber は `nimber_model.js`、partizan game と Q(ω) は `partizan_model.js` で計算します。b_21_25 の 3 件（nimber・graph_game・partizan_game）、final_a の 2 件（nim_product・periodic_grundy）、optimization_extensions の Q(ω) を移しました。どれも C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめています。石数・nimber は BigInt で uint64 の全域を、Q(ω) の BigRational は BigInt の分数で同じ値を計算します。このページの古い `#misere`・`#dag` は新しい名前（`misere_nim`・`dag_game`）で開きます。

4モードでNimのXOR、Misèreの終盤と最後の一個、Kahn法と逆順のmex、独立成分のXOR・勝ち手を追います。山はBigIntでuint64の全ビットを保持し、表示する16ビットの区間を切り替えられます。山12個・DAG10局面45辺・駒12個まで。合法手や勝ち手を適用すると、次の手番の局面を最初から解析できます。

## 3.25 探索・ヒューリスティック（22 件）

[探索・ヒューリスティックの図解](heuristic_search/index.html) / [API・usage・計算量・問題例](../docs/heuristic_search/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 25 番目のページです。

- 乱数・時間・データ構造：[乱数生成器（SplitMix64）](heuristic_search/index.html#random)、[Timer](heuristic_search/index.html#timer)、[分布からのサンプリング（Alias 法・非復元抽出・連続分布）](heuristic_search/index.html#distribution_sampling)、[IndexSet](heuristic_search/index.html#index_set)、[Zobrist hash](heuristic_search/index.html#zobrist_hash)、[Undo Manager](heuristic_search/index.html#undo_manager)
- 局所探索・焼きなまし：[局所探索](heuristic_search/index.html#local_search)、[焼きなまし](heuristic_search/index.html#simulated_annealing)、[tabu search](heuristic_search/index.html#tabu_search)、[TSP の近傍（2-opt・Or-opt）](heuristic_search/index.html#tsp_neighborhood)、[差分評価の焼きなまし](heuristic_search/index.html#incremental_score)、[表引きの採択判定](heuristic_search/index.html#fast_annealing_acceptance)、[温度の調整](heuristic_search/index.html#temperature_control)、[近傍の重み付き選択](heuristic_search/index.html#neighborhood_manager)
- 多点スタート・パラメータ調整：[多点スタートの焼きなまし](heuristic_search/index.html#multi_start_sa)、[並列の多点スタート](heuristic_search/index.html#parallel_search)、[多腕バンディット（UCB1・ε-greedy）](heuristic_search/index.html#multi_armed_bandit)、[パラメータ調整](heuristic_search/index.html#parameter_tuning)
- ビームサーチ：[ビームサーチ](heuristic_search/index.html#beam_search)、[重複を除くビームサーチ](heuristic_search/index.html#beam_search_unique)、[差分のビームサーチ](heuristic_search/index.html#delta_beam_search)、[chokudai search](heuristic_search/index.html#chokudai_search)

乱数・時間・データ構造の 7 件（TSP の近傍を含む）は `heuristic_search/basics_model.js`、焼きなましと多点スタートの 11 件は `annealing_model.js`、ビームサーチの 4 件は `beam_model.js` で計算します。search_parsing_extensions の 8 件、final_a の 4 件（Zobrist hash・tabu search・重複を除くビームサーチ・差分評価）、b_21_25 の 5 件（多点スタート・温度の調整・パラメータ調整・多腕バンディット・近傍の管理）を移しました。どれも C++ ドライバとの乱択の突き合わせで、値・経路・例外の種類が一致することを確かめています。SplitMix64 は BigInt で 64 ビットの全域を計算し、バンディットの UCB の値は long double の丸め（glibc の logl のずれを含む）まで再現します。C++ が long double で計算する温度・近傍の重み・平均は相対 10^−9、連続分布の値は JS の Math.log と glibc の log の差で相対 10^−15 程度まで違うことがあります。探索の問題は、位置ごとのスコアと移動幅で決まる小さな地形、2 次元の点の巡回路（距離は llround(√(dx² + dy²))）、整数に手を足して目標に近づける問題の 3 つです。このページの古い `#annealing`・`#beam`・`#local` は新しい名前（`simulated_annealing`・`beam_search`・`local_search`）で開きます。

## 3.26 数値解析（11 件）

[数値解析の図解](numerical_analysis/index.html) / [API・usage・計算量・問題例](../docs/numerical_analysis/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 26 番目のページです。

- 方程式の根：[安定な二次方程式](numerical_analysis/index.html#quadratic)、[二分法](numerical_analysis/index.html#bisection)、[Brent 法](numerical_analysis/index.html#brent)、[Newton 法](numerical_analysis/index.html#newton)、[多項式の実根の分離（Sturm 列）](numerical_analysis/index.html#polynomial_roots)
- 数値積分：[合成 Simpson 則](numerical_analysis/index.html#simpson)、[適応 Simpson 則](numerical_analysis/index.html#adaptive_simpson)
- 誤差を抑える計算：[補償和（Kahan・Neumaier）](numerical_analysis/index.html#summation)、[log-sum-exp](numerical_analysis/index.html#log_sum_exp)、[許容誤差での比較（almost_equal）](numerical_analysis/index.html#tolerance)
- 連立一次方程式：[三重対角の連立一次方程式](numerical_analysis/index.html#tridiagonal)

C++ はすべて long double（x86-64 の 80 ビット拡張倍精度、仮数 64 ビット）で計算するので、`numerical_analysis/long_double.js` で long double を BigInt で再現しました。四則・fma・sqrt・frexp・ldexp・10 進の読み書きは最近接偶数丸め（非正規化数・±0・±∞・NaN を含む）で、C++ とビット単位で一致します。exp と log1p は正しく丸めた値を返します（glibc の expl・log1pl は x87 の命令を使うので、約 9% の引数で最後の 1 ulp が違います）。求根の 5 件は `roots_model.js`（判別式と Sturm 列は BigInt の有理数）、Simpson 則の 2 件は `integration_model.js`（適応 Simpson の優先度付きキューは libstdc++ の push_heap・pop_heap と同じ並び）、補償和・log-sum-exp・許容誤差・三重対角の 4 件は `arithmetic_model.js` で計算し、共通の部品は `common_model.js` です。C++ ドライバとの乱択の突き合わせで、値・status・例外の種類が一致することを確かめています。C++ のコールバック（関数）の代わりに、係数で決まる 4 つの形（多項式・有理関数・√・exp）から選びます。関数のグラフは `Figures.geo` の `free`（x と y を別の縮尺）で描きます。

## 3.27 開発補助・テスト・検証（7 件）

[開発補助・テスト・検証の図解](development/index.html) / [API・使用例](../docs/development/README.md)・[実行・観察ツール](../docs/development_runtime/README.md)。新しい共通 UI（[DESIGN.md](DESIGN.md)）の 28 番目のページです。

- テスト生成・差分テスト：[再現できるテストデータ random_data](development/index.html#random)、[差分テスト stress](development/index.html#stress)
- 提出・CI：[提出用バンドラ bundle](development/index.html#bundle)、[CI の検証の流れ verify_ci](development/index.html#ci)
- 実行・観察：[デバッグ出力 debug_string / CP_DEBUG](development/index.html#debug)、[対話型のローカルジャッジ interactive](development/index.html#interactive)、[複数 seed のスコア比較 benchmark](development/index.html#benchmark)

テストデータの生成と差分テストの 2 件は `development/generation_model.js`、提出用バンドラと CI の 2 件は `build_model.js`、デバッグ出力・対話の中継・複数 seed の評価の 3 件は `runtime_model.js` で計算します。旧 development の 4 件は同じフォルダ（URL もそのまま）の新しいページにし、development_runtime の 3 件を移しました。どれも `tools/` の Python（random_data・stress・bundle・verify_ci・benchmark・interactive）と `basic_utility/debug.hpp` を実際に動かした結果との乱択の突き合わせで、出力が一致することを確かめています。bundle の正規表現は Python の re と同じ意味（`\s` は Python の空白、`\w` は Unicode の文字）に書き直し、guard の名前の SHA-256 も計算します。debug の double は printf の %g と同じ最近接偶数丸め、benchmark の平均・中央値は Fraction と同じ正確な有理数から double への丸め、float() と repr は Python と同じ書式です。外部のプロセスは動かさないので、stress・benchmark はプロセスの出力と終了のしかたを、ci は competitive-verifier の結果を欄に書きます。interactive は「誰が何をしたか」の台本を再生します（時間は wait の行だけ進みます）。

## 検証

```sh
node verify/visualizations/union_find_model_test.js
node verify/visualizations/union_find_variants_model_test.js
node verify/visualizations/union_find_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/range_query_model_test.js
node verify/visualizations/range_query_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/static_query_model_test.js
node verify/visualizations/static_query_variants_model_test.js
node verify/visualizations/static_query_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/ordered_structure_model_test.js
node verify/visualizations/ordered_structure_variants_model_test.js
node verify/visualizations/ordered_structure_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/offline_query_model_test.js
node verify/visualizations/offline_query_variants_model_test.js
node verify/visualizations/offline_query_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/graph_basic_model_test.js
node verify/visualizations/graph_basic_variants_model_test.js
node verify/visualizations/graph_basic_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/graph_connectivity_model_test.js
node verify/visualizations/graph_connectivity_variants_model_test.js
node verify/visualizations/graph_connectivity_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/graph_flow_model_test.js
node verify/visualizations/graph_flow_variants_model_test.js
node verify/visualizations/graph_flow_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/graph_combinatorics_model_test.js
node verify/visualizations/graph_combinatorics_variants_model_test.js
node verify/visualizations/graph_combinatorics_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/tree_model_test.js
node verify/visualizations/tree_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/dp_optimization_model_test.js
node verify/visualizations/dp_optimization_variants_model_test.js
node verify/visualizations/dp_optimization_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/number_theory_basic_model_test.js
node verify/visualizations/number_theory_basic_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/number_theory_convolution_model_test.js
node verify/visualizations/number_theory_convolution_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/combinatorics_model_test.js
node verify/visualizations/combinatorics_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/convolution_model_test.js
node verify/visualizations/convolution_variants_model_test.js
node verify/visualizations/convolution_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/fps_model_test.js
node verify/visualizations/fps_variants_model_test.js
node verify/visualizations/fps_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/linear_recurrence_model_test.js
node verify/visualizations/linear_recurrence_variants_model_test.js
node verify/visualizations/linear_recurrence_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/set_function_model_test.js
node verify/visualizations/set_function_variants_model_test.js
node verify/visualizations/set_function_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/linear_algebra_model_test.js
node verify/visualizations/linear_algebra_variants_model_test.js
node verify/visualizations/linear_algebra_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/string_algorithm_model_test.js
node verify/visualizations/string_algorithm_variants_model_test.js
node verify/visualizations/string_algorithm_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/parsing_model_test.js
node verify/visualizations/parsing_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/computational_geometry_model_test.js
node verify/visualizations/computational_geometry_variants_model_test.js
node verify/visualizations/computational_geometry_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/combinatorial_optimization_model_test.js
node verify/visualizations/combinatorial_optimization_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/game_theory_model_test.js
node verify/visualizations/game_theory_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/heuristic_search_model_test.js
node verify/visualizations/heuristic_search_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/basic_utility_model_test.js
node verify/visualizations/basic_utility_browser_test.mjs --browser /path/to/chromium
node verify/visualizations/development_model_test.js
node verify/visualizations/development_browser_test.mjs --browser /path/to/chromium
```

モデルの状態は独立した BFS オラクルと比較します。ブラウザ検証は Node.js 22 以降と、必要な OS ライブラリが揃った Chromium で実行できます。追加の npm パッケージは不要です。

3.1 のモデル（`basic_utility_model_test.js`）は、C++ ドライバで記録した出力 387 件（43 件すべて）に一致することを確かめ、BigInt での剰余・多倍長整数・有理数、Gray 符号・部分集合の組・倍数・整数の分割の総当たり、順列の番号、最大部分配列・半分全列挙・しゃくとり法の総当たり、区間の集合・動的 MEX・循環列・平方分割・基数ソートの素朴な実装、HashMap と辞書、集合のハッシュと多重集合の一致、Arena の値と容量、グリッドの回転、整数の読み取りと乱択で比べます（5,449 件）。ページの例 157 件、入力の誤り 32 件、どの手順にも図があることも確かめます。ブラウザでは 43 件のすべての例と手順、入力の変更 13 件、誤りの表示、名前で開く検索、旧ページからの転送 47 件と 390px 幅を確かめます。

3.27 のモデル（`development_model_test.js`）は、Python と C++ を実際に動かして記録した結果 405 件（7 件すべて）と、`run_development.py` が random_data.py と照合している 200 件に一致することを確かめ、生成したグラフの形（木・森の成分の数・無向グラフの制約・DAG・凸多角形）、差分テストの判定、SHA-256（node:crypto）、分数から double への最近接の丸め、%g の書式、Python の float()・repr と乱択で比べます（11,668 件）。ページの例 61 件、入力の誤り 51 件、どの手順にも図があることも確かめます。ブラウザでは 7 件のすべての例と手順、入力の変更 8 件、誤りの表示、名前で開く検索、旧ページからの転送 3 件と 390px 幅を確かめます。

3.3 のモデルは 500 個の系列・50,000 操作を独立した素朴配列と比較します。各ブラウザ検証に `--screenshot /tmp/visualization.png` を付けると、デスクトップとモバイルの画像を保存できます。

3.4 のモデルは 160 個の入力配列と 189,940 操作について、全区間・最近傍・窓・FIFO・集約を素朴解と比較します。SWAG は移し替え途中の論理順序と集約も確認します。

3.5 のモデルは 200 個の入力と 133,200 操作を素朴配列・辞書と比較します。重複・map の挿入規則・圧縮境界・全 BIT ブロック・順位・失敗時の状態維持を確認します。

3.6 のモデルは 647 バッチ・53,519 スナップショットを配列・BFS・時刻付き点列の素朴解と比較します。頻度、探索範囲、BIT 全ブロック、過去／未来の関係、巻き戻し後の 0 を確認します。

3.7 のモデルは 1,042 バッチ・11,022 スナップショットを独立した歩道 DP・DFS・到達探索・辺部分集合と比較します。負閉路の影響する組、全成分の訪問順、閉路の辺番号と向き、多重辺、復元経路を確認します。

3.8 のモデルは 1,559 ケース・37,101 スナップショットを相互到達性・辺／頂点削除・全彩色の素朴解と比較します。縮約辺の重複と元辺対応、根の特例、仮削除後の成分数も確認します。移した 15 件は 2,530 回・22,350 手順を全探索の素朴解と比べ、C++ の出力 141 件と一致することも確かめます。

3.9 のモデルは 1,479 バッチ・20,355 スナップショットを全カット列挙・右部分集合 DP と比較します。各フレームの容量制約・流量保存・左右の一意性、残余到達性、上限停止、カット元辺 ID、逆向きの増加路と長い交互路も検証します。移した 15 件は 2,320 回・14,914 手順を全探索の素朴解と比べ、C++ の出力 131 件と一致することも確かめます。

3.10 のモデルは 1,809 バッチ・34,537 スナップショットを全頂点部分集合・色割当の直接探索・全辺部分集合と比較します。枝刈りの上界、極大性、全ての DP 状態、行消去の各操作、多重辺・負の重み・行交換・連結でも0 mod pになるケースも確認します。移した 17 件のうち `variants_model.js` の 16 件は 5,372 回・34,353 手順を全探索の素朴解と比べ、23 件とも C++ の出力 138 件と一致することも確かめます。

3.11のモデルは1720バッチ・34238スナップショットをBFS距離・再帰DFS・全頂点部分集合・独立した閉路走査と比較します。全方位の各メッセージとprefix/suffix、根変更、森・空、負辺と0重み、uint64の境界、スナップショットの独立性を確認します。移してきた 18 件と基本の 7 件は `tree_variants_model_test.js` が、C++ の出力 154 個・全探索との比較 2700 回・解説の使用例 22 個・誤った入力 45 個で確かめます。

3.12のモデルは1,784入力・19,679スナップショットを独立した部分列、編集する文字列のBFS、品物個数、十進接頭辞、隣接結合順、巡回路順列、全長方形と比較します。途中のdp・候補キュー・tight/started・全集合状態・語境界・スナップショットの独立性も確認します。

3.13のモデルは8,529入力・58,563スナップショットを約数・素数・分解の全走査、反復乗算と剰余の周期、Bézoutの恒等式と照合します。全係数・消された候補・SPFの一意な生成・約数の重複なし・64ビット境界・スナップショットの独立性を確認します。

3.14のモデルは4,082入力・70,761スナップショットについて、素因数の集合を制限した定義式から各更新途中の行を求めます。μの定義・全添字対の独立走査、素数／kの方向、添字0、異なる長さ、上限での切り捨て、合成数法、整数境界、スナップショットの独立性も検証します。

3.15のモデルは3,011入力・32,543スナップショット、96個の構築／範囲の拒否条件を確認します。部分集合・順序付き選択・括弧列の列挙、弱合成のDP、要素ごとの部分集合係数から独立に比較します。階乗・逆階乗の全エントリ、Pascalの各行、空集合の呼び出し、負の途中係数、合成数法・法1、スナップショットの独立性も確認します。

3.16のモデルは1,017入力・73,158スナップショットと17個の拒否条件を検証します。有限体／複素数の直接DFT、ビット反転で対応する各部分列のDFT、素朴な多項式積、CRTの剰余と符号を独立に比較します。全バタフライ・各段階・正規化・0埋め・空・極値・スナップショットの独立性も確認します。

3.17のモデルは4,116入力・26,757スナップショット、15拒否条件を検証します。log/expの級数定義・平方根の全候補・多項式の恒等式・全積木・各Newton精度・Bostan–Moriの分母と縮約後の係数を独立に比較し、uint64の極値とスナップショットの独立性も確認します。

3.18のモデルは3,446入力・55,104スナップショット、15拒否条件を検証します。行列の各段階を逐次遷移、Kitamasaの各還元を単位初期値の数列、BMの各処理済み接頭辞の最短次数を独立な連立方程式と照合します。母関数の高次が消える条件・Bostan–Moriの分母と縮約係数、uint64最大値とスナップショットの独立性も確認します。

3.19のモデルは2,853入力・50,838スナップショット、15拒否条件を検証します。処理済みビットだけを変えられる集合の定義式から各更新途中の行を独立に求めます。4変換の向き・符号、SOSの4演算、列挙順と64ビット境界、整数超過、スナップショットの独立性も確認します。

3.20のモデルは2,413入力・27,172スナップショット、17拒否条件を検証します。直接の内積と各接頭辞、反復積、行基本変形による元の拡大行列との同値性、有限体の全解、XORの部分集合を独立オラクルにします。零空間の全出力、巨大指数、64ビット境界、空の次元、スナップショットの独立性も確認します。

3.21のモデルは3,096入力・51,386スナップショット、16拒否条件を検証します。全prefix/border/出現位置、直接のsuffix比較・中心拡張、二つの多項式の定義式、辞書の個数を独立オラクルにします。コピーした一致区間・fallback後のborder・順位の組と圧縮・LCPの持越し・奇数／偶数の半径・Trieの各ノードの個数・00/FF/UTF-8・スナップショット独立性も確認します。

3.22のモデルは5,016入力・38,475スナップショット・13拒否条件を検証します。gift wrapping・直線方程式・射線交差・実行可能な切断頂点の列挙・全点対が独立オラクルです。鎖の凸性、面積の部分和、分数の保持、EPSと近接距離、スナップショット独立性も確認します。

3.23のモデル（`combinatorial_optimization_model_test.js`）は C++ の出力 74 件とページの例 72 件に一致することを確かめ、割当の全列挙・頂点の部分集合の DP・辺の流量の総当たり・マトロイドの部分集合の総当たり・線形計画の頂点の列挙と双対／Farkas／ray の証拠・整数計画の格子点の総当たり・全順列の貪欲基・劣モジュラ関数の部分集合の最小値と乱択で 4,100 回比べます。

3.24のモデルは5,366入力・93,244スナップショット・3,057合法勝ち手・19拒否条件を検証。完全ゲーム木・集合のmex・積ゲーム・到達性による閉路判定を独立オラクルにし、XOR接頭辞・入次数・mexの記録・独立和・勝ち手適用・スナップショット独立性も確認します。

3.25のモデルは26,367入力・110,981スナップショット・25拒否条件を検証。独立した64ビット演算・時刻計算・近傍歩行・採否判定・候補の逐次選択と比較し、同点順・重複・最良解保持・フレームの独立性を確認します。ブラウザでは5モード、64ビット境界と棄却、期限ちょうど／0秒、SAの悪化採用／拒否／再現、候補枯渇、局所探索の両モード、入力拒否・再生・リンク・SVG範囲と390px幅を検証します。

## 3.1〜3.6 A項目の補完

[移した先の一覧](a_priority/index.html)（循環列・区間の併合と分割・倍数の列挙・Gray 符号・部分集合の組・順列の番号は[基本ユーティリティの図解](basic_utility/index.html#cyclic_sequence)へ、商の列挙は[基本数論の図解](number_theory_basic/index.html#quotient_enumeration)へ、Dynamic Segtree・Dynamic Lazy・Add/Assign/Affine・二次元 Fenwick／Segtree は[区間クエリの図解](range_query/index.html)へ、Union-Find の6件は [Union-Find の図解](union_find/index.html)へ、Disjoint Sparse Table・Binary Trie・Fast Set は[静的クエリの図解](static_query/index.html)へ、Treap・RBST・Ordered Set・Lazy Reversible Treap・永続 Stack・永続 Queue は[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html)へ、圧縮二次元 Fenwick・Range Set・Offline RMQ・Rollback Mo・木上の Mo は[オフラインクエリ・二次元データ構造の図解](offline_query/index.html)へ移しました） / [図の範囲・実装との差](a_priority/README.md) / [API・検証](../docs/a_priority/README.md)。モデル検証は `node verify/visualizations/a_priority_model_test.js`、ブラウザ検証は `node verify/visualizations/a_priority_browser_test.mjs --browser /path/to/chromium`。

## 3.7〜3.11 A項目の補完

[移した先の一覧](graph_a/index.html) / [図の範囲とC++との差](graph_a/README.md) / [APIと検証](../docs/graph_a/README.md)。Radix Heap Dijkstra・Dial・DAG の最短路・Johnson・K-th Shortest Path／Walk・補グラフの BFS・Functional Graph は[グラフの探索・最短路・全域木の図解](graph_basic/index.html)へ、Block-Cut Tree・2-SAT・Euler 路は[グラフの連結性・分解の図解](graph_connectivity/index.html)へ、下限つきの流れ・Project Selection は[フロー・マッチングの図解](graph_flow/index.html)へ、木のハッシュは[木の図解](tree/index.html#tree_hash)へ移しました。モデル: `node verify/visualizations/graph_a_model_test.js`、ブラウザ: `node verify/visualizations/graph_a_browser_test.mjs --browser /path/to/chromium`。

## 3.12〜3.15 A項目の補完

[移した先の一覧](math_a/index.html) / [図の範囲・数値・簡略化](math_a/README.md) / [実装・使用例・検証](../docs/math_a/README.md)

D&C/Knuth・CHT/Li Chao DP・Slope Trick・WQS は[動的計画法・DP最適化の図解](dp_optimization/index.html)へ、φ/μ・CRT/Garner・floor_sum・原始根は[基本数論の図解](number_theory_basic/index.html)へ、Stirling/Bell/分割/Montmort・Burnside/Pólya は[組合せ論の図解](combinatorics/index.html#stirling)へ移しました。図解はすべて分野ごとのページへ移したので、旧ページは移した先の一覧だけを出します。

## 3.16〜3.20 A項目

[操作できる図解](transform_a/index.html) / [範囲と教材モデルの違い](transform_a/README.md) / [実装と検証](../docs/transform_a/README.md)。Karatsuba・FWHT・AND/OR/XOR は[畳み込みの図解](convolution/index.html#karatsuba)へ、Ranked Zeta は[集合関数の図解](set_function/index.html#ranked_zeta_transform)へ、逆行列・GF(2) 消去・空間の交差・特性多項式は[線形代数の図解](linear_algebra/index.html#inverse)へ移しました。8 件とも移したので、旧ページは移した先の一覧です。

## 3.21〜3.25 A項目

[移した先の一覧](final_a/index.html) / [範囲と教材モデルの違い](final_a/README.md) / [実装と検証](../docs/final_a/README.md)。SAM・Lyndon 分解・最長共通部分文字列・二次元ハッシュの 4 件は[文字列アルゴリズムの図解](string_algorithm/index.html#suffix_automaton)へ、nim 積・周期 Grundy の 2 件は[ゲーム理論の図解](game_theory/index.html#nim_product)へ、Zobrist hash・tabu search・重複を除くビームサーチ・差分評価の 4 件は[探索・ヒューリスティックの図解](heuristic_search/index.html#zobrist_hash)へ移しました。10 件とも移したので、旧ページは移した先の一覧です。

[3.12〜3.15 B の移した先の一覧](b_12_15/index.html) / [図解モデルの範囲](b_12_15/README.md) / [公開API](../docs/b_12_15/README.md)。Min-Plus 畳み込み・Monge 最短路 2 件・LARSCH・オンライン DP・分枝限定ナップサック・Four Russians は[動的計画法・DP最適化の図解](dp_optimization/index.html)へ、離散対数・mod 平方根・整数 k 乗根・テトレーション・商の列挙・線形合同式・Lucas・素数の個数は[基本数論の図解](number_theory_basic/index.html)へ、約数の個数の和・φ の総和・Mertens・素数の個数（Lucy DP）・乗法的関数の和・平方因子なしの個数は[高度な数論の図解](number_theory_convolution/index.html)へ、Eulerian・Bernoulli・Narayana・Lagrange 反転・Stirling 変換・二項変換・階乗冪基底・標本点シフト・二項係数の累積和は[組合せ論の図解](combinatorics/index.html#eulerian_numbers)へ移しました。図解はすべて分野ごとのページへ移したので、旧ページは移した先の一覧だけを出します。

- [D-20〜D-35](data_structure_advanced/index.html)：図解はすべて分野ごとのページへ移しました（旧ページは移動先の一覧を表示します）。Inversions・多次元 box は[オフラインクエリ・二次元データ構造の図解](offline_query/index.html#static_range_inversions)へ、RBST セグ木・動的 bit 列・Finger Tree・Retroactive PQ・永続 lazy RBST は[平衡二分探索木・永続データ構造の図解](ordered_structure/index.html)へ、Kinetic・除算Beats・動的Wavelet・最近傍・多次元Fenwickは[区間クエリの図解](range_query/index.html)へ、非可換DSU・動的連結は [Union-Find の図解](union_find/index.html)へ、区間最頻値・区間 LIS は[静的クエリの図解](static_query/index.html#static_range_mode)へ移しました。

## 木の追加項目 T全7項目

[移した先の一覧](tree_extensions/index.html) / [対応範囲](tree_extensions/README.md)。木の中心・Prüfer Code・根を変えたときの部分木・Dynamic Top Tree・Lazy Top Tree・動的な部分木の集約・完全動的木 DP は、7 件とも[木の図解](tree/index.html)へ移しました。旧ページは移した先の一覧を出し、旧 URL を転送します。

## グラフの追加項目 G-01〜G-15

[移した先の一覧](graph_extensions/index.html) / [入力・モデルの範囲](graph_extensions/README.md) / [APIと検証](../docs/graph_extensions/README.md)。区間辺グラフ・最小平均閉路・Borůvka（XOR-MST）・Incremental MSF・差分制約・負閉路は[グラフの探索・最短路・全域木の図解](graph_basic/index.html)へ、st-numbering・単閉路グラフの分解は[グラフの連結性・分解の図解](graph_connectivity/index.html)へ、Gomory–Hu 木・二部グラフの最小頂点被覆は[フロー・マッチングの図解](graph_flow/index.html)へ、最小辺被覆・次数列・DAG の最大反鎖・Vizing の辺彩色・最小費用の素なパスは[グラフの組合せ構造・数え上げの図解](graph_combinatorics/index.html)へ移しました。図解はすべて分野ごとのページへ移したので、旧ページは移した先の一覧だけを出します。

## グラフの残り G-16・G-20〜G-33

[移した先の一覧](graph_advanced/index.html) / [モデルの範囲](graph_advanced/README.md) / [APIと検証](../docs/graph_advanced/README.md)。少種類重みの最短路・Shortest Nonzero Path・最小直径全域木は[グラフの探索・最短路・全域木の図解](graph_basic/index.html)へ、SPQR Tree・木分解・Cograph の標準形は[グラフの連結性・分解の図解](graph_connectivity/index.html)へ、Rank-Maximal マッチング・コストスケーリング・DynamicUnitFlow・一般グラフの最大重みマッチングは[フロー・マッチングの図解](graph_flow/index.html)へ、連結グラフ・強連結グラフの数・Euler 閉路の数・厳密な同型判定・二端子直並列グラフの分解は[グラフの組合せ構造・数え上げの図解](graph_combinatorics/index.html)へ移しました。図解はすべて分野ごとのページへ移したので、旧ページは移した先の一覧だけを出します。

[P全14項目のAPI・検証](../docs/dp_extensions/README.md)を追加しました。Frontier・bit並列LCS/Myers・Exact Cover・A*/IDA*/双方向BFS・SAT・ナップサック復元と個数・Monge積・重み付きSlope Trick・動的DP・少種類重量Knapsack。図解はすべて[動的計画法・DP最適化の図解](dp_optimization/index.html)へ移しました（[旧ページ](dp_extensions/index.html)は移した先の一覧を出します）。`make verify-dp-extensions`。

[N全19項目のAPI・検証](../docs/number_theory_extensions/README.md)を追加しました。区間篩・位数・多項式Floor Sum・逆元・巨大二項係数/階乗・再利用BSGS・mod根・Gaussian整数・連分数/Pell/二平方数和・商prefix・素数和・Min_25・重み付きmod和。図解はすべて分野ごとのページへ移しました（[旧ページ](number_theory_extensions/index.html)は移した先の一覧を出します。区間篩・位数・多項式Floor Sum・Batch Inversion・再利用BSGS・mod根・Gaussian整数・連分数・Pell・二平方数和・重み付きmod和・一次式modの最小値の 12 件は[基本数論の図解](number_theory_basic/index.html)へ、商prefixの積・Dirichlet逆元・素数和・Min_25・乗法的関数の総和の 5 件は[高度な数論の図解](number_theory_convolution/index.html)へ、巨大二項係数・巨大階乗の 2 件は[組合せ論の図解](combinatorics/index.html#prime_power_binomial)へ）。`make verify-number-theory-extensions`。

## 組合せ C全8項目（2026-10-26）

[C全8項目のAPI・検証](../docs/combinatorics_extensions/README.md)。q二項係数、上下境界付き列、小素数法Stirling、ラベルなし木、RSK、Young盤、Hook-Length、Lah/Euler変換と逆変換。図解 8 件はすべて[組合せ論の図解](combinatorics/index.html#q_binomial)へ移しました（[旧ページ](combinatorics_extensions/index.html)は移した先の一覧を出します）。`make verify-combinatorics-extensions`。

[H全22項目の幾何図解](geometry_extensions/README.md)：矩形・円・平面グラフ・有理領域・Delaunay/Voronoi・動的凸包・3D。22 件とも[計算幾何の図解](computational_geometry/index.html#rectangle_area)へ移し、旧ページは移した先の一覧です。

Y 全 5 項目の数値解析の図解 11 件（求根・積分・補償和・実根分離・三重対角）は、新しい共通 UI の[数値解析の図解](numerical_analysis/index.html)に作り直しました（「3.26 数値解析」）。

[O全8項目・B-20の9モード図解](optimization_extensions/README.md)：Simplexのpivot、交換路、貪欲基、上下界と分枝、無限大・無限小。O の 8 件は[組合せ最適化の図解](combinatorial_optimization/index.html#linear_program)へ、B-20（Q(ω)）は[ゲーム理論の図解](game_theory/index.html#omega_rational)へ移したので、旧ページは移した先の一覧だけを出します。

[E全8項目・X全3項目の図解](search_parsing_extensions/README.md)：E の 8 件は[探索・ヒューリスティックの図解](heuristic_search/index.html#undo_manager)へ、X の 3 件（式の構文解析・DFA/NFA・正規表現から NFA）は[構文解析の図解](parsing/index.html)へ移したので、旧ページは移した先の一覧だけを出します。
