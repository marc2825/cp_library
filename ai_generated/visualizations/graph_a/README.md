# 3.7〜3.11 A項目の操作できる解説

[index.html](index.html) を直接開き、JSON入力を変更して「入力を反映」します。14モードの履歴を前後移動・再生できます。[実装と検証](../../docs/graph_a/README.md) / [一次資料](../../docs/graph_a/references.md)。

> グラフの探索・最短路・全域木の 8 件（[radix_heap_dijkstra](../graph_basic/index.html#radix_heap_dijkstra)・[dial_shortest_path](../graph_basic/index.html#dial_shortest_path)・[dag_shortest_path](../graph_basic/index.html#dag_shortest_path)・[johnson](../graph_basic/index.html#johnson)・[k_shortest_paths](../graph_basic/index.html#k_shortest_paths)・[k_shortest_walks](../graph_basic/index.html#k_shortest_walks)・[complement_bfs](../graph_basic/index.html#complement_bfs)・[functional_graph](../graph_basic/index.html#functional_graph)）は、新しい UI の[グラフの探索・最短路・全域木の図解](../graph_basic/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> グラフの連結性・分解の 3 件（[block_cut_tree](../graph_connectivity/index.html#block_cut_tree)・[two_sat](../graph_connectivity/index.html#two_sat)・[eulerian_trail](../graph_connectivity/index.html#eulerian_trail)）は、新しい UI の[グラフの連結性・分解の図解](../graph_connectivity/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> フロー・マッチングの 2 件（[lower_bound_flow](../graph_flow/index.html#lower_bound_flow)・[project_selection](../graph_flow/index.html#project_selection)）は、新しい UI の[フロー・マッチングの図解](../graph_flow/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 木の 1 件（[tree_hash](../tree/index.html#tree_hash)）は、新しい UI の[木の図解](../tree/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

頂点は原則10個、辺24本、K-shortestは10個まで。番号は0始まりです。重みと費用は小さな整数を用い、C++の全整数型や最大規模は再現しません。グラフの矢印は向き、辺ラベルは重み/容量、色は選択した経路や処理対象です。

- Radixは現在キーとのXORによるバケット、Dialは循環バケット、DAGはトポロジカル順、Johnsonはpotentialとreweightを表示します。
- K-th PathはYenの禁止頂点/辺と分岐候補。K-th WalkはEppsteinのsidetrack heapと候補置換/追加を表示します。図解は短いwalkをその場で復元し、C++は要求したものだけ遅延復元します。
- Functional Graphは閉路/深さ/入口を表示。jumpは図解では閉路長で剰余を取り、C++の64段BinaryLiftingそのものは描きません。stepsは十進文字列でuint64上限まで入力できます。
- Block-Cutは辺スタックとlow、2-SATは含意とSCC、Eulerは使用辺とHierholzerのスタックを表示します。教材の小さなDFSは再帰、C++は反復です。
- 下限制約/Project Selectionは構築した網と増加路を表示。教材はBFS増加路で流し、C++のDinicの層/反復DFSはこの図解では再現しません。人工辺の容量は図のsoft/upper総和から設定し、C++の整数上限の扱いとは異なります。
- 木ハッシュはC++と同じSplitMix64の固定seedと二重modをBigIntで計算。部分木の高さ・salt・積を表示します。衝突があり得る点はC++と同じです。

```sh
node verify/visualizations/graph_a_model_test.js
node verify/visualizations/graph_a_browser_test.mjs --browser /path/to/chromium
```
