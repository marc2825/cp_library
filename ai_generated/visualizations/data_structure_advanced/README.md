# D-20〜D-35の操作できる図解

[図解を開く](index.html) / [API・検証一覧](../../docs/data_structure_advanced/README.md) / [全図解](../index.html)。HTMLを直接開けます。通信・ビルドは不要です。

> 区間クエリの 5 件（[kinetic_segtree](../range_query/index.html#kinetic_segtree)・[division_segment_tree_beats](../range_query/index.html#division_segment_tree_beats)・[dynamic_wavelet_matrix](../range_query/index.html#dynamic_wavelet_matrix)・[dynamic_nearest_neighbor](../range_query/index.html#dynamic_nearest_neighbor)・[fenwick_tree_nd](../range_query/index.html#fenwick_tree_nd)）は、新しい UI の[区間クエリの図解](../range_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移動先の「図で省略していること」が最新です。
>
> Union-Find の 2 件（[group_potentialized_disjoint_set_union](../union_find/index.html#group_potentialized_disjoint_set_union)・[fully_dynamic_connectivity](../union_find/index.html#fully_dynamic_connectivity)）は、新しい UI の[Union-Find の図解](../union_find/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。
>
> 静的クエリの 2 件（[static_range_mode](../static_query/index.html#static_range_mode)・[static_range_lis](../static_query/index.html#static_range_lis)）は、新しい UI の[静的クエリの図解](../static_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。

> 平衡二分探索木・永続データ構造の 5 件（[rbst_segment_tree](../ordered_structure/index.html#rbst_segment_tree)・[dynamic_bit_vector](../ordered_structure/index.html#dynamic_bit_vector)・[finger_tree](../ordered_structure/index.html#finger_tree)・[partially_retroactive_priority_queue](../ordered_structure/index.html#partially_retroactive_priority_queue)・[persistent_lazy_rbst](../ordered_structure/index.html#persistent_lazy_rbst)）は、新しい UI の[平衡二分探索木・永続データ構造の図解](../ordered_structure/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。
>
> オフラインクエリ・二次元データ構造の 2 件（[static_range_inversions](../offline_query/index.html#static_range_inversions)・[orthogonal_range_query](../offline_query/index.html#orthogonal_range_query)）は、新しい UI の[オフラインクエリ・二次元データ構造の図解](../offline_query/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。
>
> このページの図解はすべて新しい UI のページへ移しました。`index.html` を開くと、モードごとの移動先の一覧を表示します（古い URL の `#モード名` 付きで開くと、そのまま移動先へ転送します）。

モードを選び、JSONを変更して「実行」します。「次へ」「戻る」「再生」で制約の伝播、成分、線形値の交差、列と集約、区間の頻度、bit段の安定分割、retroactiveのbridge、boxと距離を追えます。範囲は0-based・半開区間です。ブラウザ用に列60要素・操作200件・安全な整数の範囲へ制限しています。

- D-20は3要素の置換群を扱い、根からの積の順序を表示します。
- D-21は全辺探索による成分比較、D-22は線形値と最初のトーナメントcertificateを表示します。
- D-23/D-32は非可換列・過去版・prefix集約、D-24は商または差分が一様になる条件を表示します。RBSTの乱数形状は再現しません。
- D-25は頻度表、D-26はLISの意味をtails法、D-27は転倒ペアで確認します。C++ではそれぞれブロック分割・Seaweed・Moを使います。
- D-28はbit段ごとの安定分割、D-29は0/1のprefix個数を表示します。JavaScriptのbit幅は1〜20、C++の1〜64全域はC++テストで検証します。
- D-30はdigit/middleの概念配置と版の保持を表示します。C++で選ばれる具体的な形とは異なります。
- D-31は履歴を再生して生存集合を求め、bridge重みを表示します。C++は全再生せずO(log m)で編集します。
- D-33/D-35は半開boxと第1軸Fenwick経路、D-34は移動・削除後の全候補距離を表示します。C++のKD枝刈りとは異なります。

[モデル検証](../../verify/visualizations/data_structure_advanced_model_test.js)は16使用例のC++出力と同じ参照値、全列挙LIS・転倒ペア・配列作用などの独立計算で3,016比較を行います。[ブラウザ検証](../../verify/visualizations/data_structure_advanced_browser_test.mjs)は全16モード・5変更入力・再生・エラー・リンク・390px表示を確認します。
