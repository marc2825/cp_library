---
title: グラフ：フロー・マッチング・最適化
documentation_of: //graph_flow/all.hpp
---

# 3.9 グラフ：フロー・マッチング・最適化

最大流・最小カット（Dinic／Push-Relabel／動的単位容量／Gomory–Hu／Stoer–Wagner）、下限付き流・最小費用 b-flow／循環流、二部・一般グラフのマッチングと応用（頂点被覆・DM 分解・辺彩色・rank-maximal）、Project Selection を扱います。C++17、`namespace cp`、0 始まりです。まとめて使う入口は `graph_flow/all.hpp` で、一般グラフの重み付きマッチングと rank-maximal matching のために Boost.Graph・Boost.Multiprecision のヘッダが必要です。Boost なしで使うときは個別のヘッダを include します。最小費用流などは GCC/Clang 拡張の `__int128` を使います。

| やりたいこと | 説明・usage | 実装 | 操作できる図解 |
|---|---|---|---|
| 容量制約の下で、始点から終点へ最大限流す | [Dinic](dinic.md) | [dinic.hpp](../../graph_flow/dinic.hpp) | [層・増加路・逆辺](../../visualizations/graph_flow/index.html#dinic) |
| 始点側の頂点と、切る元辺を復元する | [最小カット](min_cut.md) | [min_cut.hpp](../../graph_flow/min_cut.hpp) | [到達範囲・S→T の辺](../../visualizations/graph_flow/index.html#cut) |
| 左右から、一頂点一組で最大数の組を作る | [二部最大マッチング](bipartite_matching.md) | [bipartite_matching.hpp](../../graph_flow/bipartite_matching.hpp) | [交互路と組み替え](../../visualizations/graph_flow/index.html#matching) |

[3.23 組合せ最適化](../combinatorial_optimization/README.md)には、一般グラフのBlossom最大マッチング、Hungarian／Assignment、最小費用流があります。二部版はこのカテゴリと同じ実装を共有します。

## Dinic・最小カット・二部マッチングの条件

- Dinic は容量と残余辺を内部管理する独立したクラスです。3.7 / 3.8 の `Graph` とは別に構築します。容量は距離・コストと異なり、非負の整数です。
- `Dinic<Cap>` は `bool` 以外の整数型。通常は `int` / `long long` を使います。各辺容量と問題全体の最大流量・カット容量を表せる型を選びます。
- フローは有向辺を登録し、残余逆辺を自動で作ります。平行辺・逆向きの元辺・自己ループ・容量 0・非連結に対応します。
- `max_flow(s,t,limit)` の戻り値は**この呼び出しで追加した量**です。残余状態を保持します。同じ s,t で繰り返せますが、始点・終点を変える前には `reset_flow()` が必要です。上限 0 の最初の呼出しでも s,t を固定します。
- `min_cut(s)` は現在の残余到達範囲だけを返します。上限付き最大流の直後には、最小カットとは限りません。`minimum_cut(network,s,t)` は残りを流してから容量・頂点側・元辺 ID を復元します。
- 二部最大マッチングは左右の分割を入力で指定します。左右それぞれ 0 始まり。3.8 の [二部グラフ判定](../graph_connectivity/bipartite.md) と用途が異なります。最大数を保証し、辞書順の最小性は保証しません。
- この 3 つの頂点番号・非負条件・s≠t は assert による使用条件です。`NDEBUG` 時は利用者が条件を守ります。返された配列は値のスナップショットです。他の API の多くは不正入力を `invalid_argument`／`out_of_range` で知らせます（各解説を参照）。
- 空の Dinic は構築できますが、フローには異なる二頂点が必要です。マッチングは片側が 0 でも利用できます。

Dinic と Hopcroft–Karp は反復実装で、深い経路でも再帰しません。

## 計算量

V は頂点数、E は登録した元辺数です。マッチングでは V=L+R です。

| 操作 | 時間 | 記憶 |
|---|---|---|
| Dinic 構築 / 辺追加 | O(V) / ならし O(1) | O(V+E) |
| 一般容量の最大流 | O(V²E)、E=0 なら O(V) | 追加作業 O(V)、本体 O(V+E) |
| 最大流後のカット復元 | O(V+E) | O(V+E)（結果を含む） |
| Hopcroft–Karp | O((V+E)√(V+1)) | O(V+E) |

最小カットの高水準関数は必要なら最大流の時間もかかります。上限を小さく指定して何度も max_flow を呼ぶと、それぞれ BFS 等をやり直します。

## 使用例と検証

- [制限付き追加流量・辺の流量](../../examples/graph_flow/dinic.cpp)
- [最小カットの頂点側・元辺 ID](../../examples/graph_flow/min_cut.cpp)
- [最大マッチングの組一覧](../../examples/graph_flow/bipartite_matching.cpp)

```sh
python3 verify/run_graph_flow.py
python3 verify/run_graph_flow.py --sanitize
node verify/visualizations/graph_flow_model_test.js
node verify/visualizations/graph_flow_variants_model_test.js
node verify/visualizations/graph_flow_browser_test.mjs --browser /path/to/chromium
```

graph_flow/ の全ヘッダ（all.hpp を含むので Boost が必要）の単独 include（debug/release）、逆順 include、他カテゴリとの混在、複数翻訳単位、3 使用例、3 ジャッジ形式・192 ケースを確認します。C++ は 738 容量割当と 689 二部グラフの全探索、700 組のランダムケースを独立した全カット列挙・部分集合 DP と比較します。流量保存則、残余到達性、各辺の上限、上限停止／再開、リセット、容量型の極値も検証します。20 万頂点のフロー経路と 20 万左頂点の長い交互路を含みます。**オンライン AC 済みという意味ではありません。**

図解は [フロー・マッチング](../../visualizations/graph_flow/index.html) の 1 ページに 18 件をまとめています。図解のモデルは作業中に C++ で出した値（131 件。作業中は 18 件それぞれ 2,000 件の乱択入力でも一致を確認）・独立オラクル（2,320 回・14,914 手順と、カット・マッチング・流れ・選び方の全探索）と比較し、ブラウザでは 18 件のすべての例・手順、入力の誤り、スマホ幅を検証します。**オンライン提出・AC を実施したという意味ではありません。**

[参考資料・設計判断](references.md) / [図解一覧](../../visualizations/index.html)

## 下限制約付きフロー・Project Selection

| 機能 | 実装 | 説明・使用例 | 図解 |
|---|---|---|---|
| 下限制約付きフロー | [hpp](../../graph_flow/lower_bound_flow.hpp) | [説明](lower_bound_flow.md) | [操作](../../visualizations/graph_flow/index.html#lower_bound_flow) |
| Project Selection Problem | [hpp](../../graph_flow/project_selection.hpp) | [説明](project_selection.md) | [操作](../../visualizations/graph_flow/index.html#project_selection) |

3.7〜3.11 A項目の補完で追加したヘッダと共有入口は `python3 verify/run_graph_a.py` / `--sanitize`（`make verify-graph-a`）で検証します。[検証範囲・共有設計](../graph_a/README.md) / [一次資料と問題例](../graph_a/references.md)。オンラインACは未確認です。

## B項目

[全体の対応範囲・比較検証](../b_7_11/README.md) / [一次資料・設計判断](../b_7_11/references.md)。`make verify-b-7-11`でまとめて検証します。

| API | 説明・条件 | 操作できる図解 |
|---|---|---|
| [min_cost_b_flow.hpp](../../graph_flow/min_cost_b_flow.hpp) | [Min-Cost b-Flow](min_cost_b_flow.md) | [図解](../../visualizations/graph_flow/index.html#min_cost_b_flow) |
| [stoer_wagner.hpp](../../graph_flow/stoer_wagner.hpp) | [一般グラフの最小カット（Stoer–Wagner）](stoer_wagner.md) | [図解](../../visualizations/graph_flow/index.html#stoer_wagner) |
| [push_relabel.hpp](../../graph_flow/push_relabel.hpp) | [Push-Relabel](push_relabel.md) | [図解](../../visualizations/graph_flow/index.html#push_relabel) |
| [min_cost_circulation.hpp](../../graph_flow/min_cost_circulation.hpp) | [最小費用循環流](min_cost_circulation.md) | [図解](../../visualizations/graph_flow/index.html#min_cost_circulation) |
| [dulmage_mendelsohn.hpp](../../graph_flow/dulmage_mendelsohn.hpp) | [DM分解](dulmage_mendelsohn.md) | [図解](../../visualizations/graph_flow/index.html#dulmage_mendelsohn) |
| [bipartite_edge_coloring.hpp](../../graph_flow/bipartite_edge_coloring.hpp) | [二部グラフ辺彩色](bipartite_edge_coloring.md) | [図解](../../visualizations/graph_flow/index.html#bipartite_edge_coloring) |
| [maximum_weight_bipartite_matching.hpp](../../graph_flow/maximum_weight_bipartite_matching.hpp) | [最大重み二部マッチング](maximum_weight_bipartite_matching.md) | [図解](../../visualizations/graph_flow/index.html#maximum_weight_bipartite_matching) |

## 二部グラフの頂点被覆・Gomory–Hu木（G-01〜G-15）

[対応範囲・検証](../graph_extensions/README.md) / [出典](../graph_extensions/references.md)。

| API | 説明 | 図解 |
|---|---|---|
| [bipartite_vertex_cover.hpp](../../graph_flow/bipartite_vertex_cover.hpp) | [二部最小頂点被覆・最大独立集合](bipartite_vertex_cover.md) | [操作](../../visualizations/graph_flow/index.html#bipartite_vertex_cover) |
| [gomory_hu_tree.hpp](../../graph_flow/gomory_hu_tree.hpp) | [Gomory–Hu Tree](gomory_hu_tree.md) | [操作](../../visualizations/graph_flow/index.html#gomory_hu_tree) |

## コストスケーリング・一般グラフの重み付きマッチング・動的単位フロー（G-16・G-20〜G-33）

[対応範囲・検証](../graph_advanced/README.md) / [出典](../graph_advanced/references.md)。

| API | 説明 | 図解 |
|---|---|---|
| [cost_scaling_b_flow.hpp](../../graph_flow/cost_scaling_b_flow.hpp) | [Cost Scaling Min-Cost b-Flow](cost_scaling_b_flow.md) | [操作](../../visualizations/graph_flow/index.html#cost_scaling_b_flow) |
| [general_weighted_matching.hpp](../../graph_flow/general_weighted_matching.hpp) | [一般グラフ最大重みMatching](general_weighted_matching.md) | [操作](../../visualizations/graph_flow/index.html#general_weighted_matching) |
| [rank_maximal_matching.hpp](../../graph_flow/rank_maximal_matching.hpp) | [Rank-Maximal Matching](rank_maximal_matching.md) | [操作](../../visualizations/graph_flow/index.html#rank_maximal_matching) |
| [dynamic_unit_flow.hpp](../../graph_flow/dynamic_unit_flow.hpp) | [動的単位容量Max Flow](dynamic_unit_flow.md) | [操作](../../visualizations/graph_flow/index.html#dynamic_unit_flow) |
