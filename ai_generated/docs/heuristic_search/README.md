# 3.25 探索・ヒューリスティック

[ライブラリ一覧](../../README.md) / [全図解](../../visualizations/index.html) / [一次資料・設計判断](references.md)

S項目を[heuristic_search/all.hpp](../../heuristic_search/all.hpp)へまとめています。固定seedと反復上限で再現でき、[Timer](timer.md)をstopへ接続して実時間でも打ち切れます。

| 説明・usage | 主な計算量 | 図解 |
|---|---|---|
| [乱数生成器](random.md) | raw/real O(1)、整数範囲は期待O(1)、shuffle期待O(n) | [操作](../../visualizations/heuristic_search/index.html#random) |
| [Timer](timer.md) | 各操作O(1) | [操作](../../visualizations/heuristic_search/index.html#timer) |
| [Simulated Annealing](simulated_annealing.md) | I回の提案・評価と状態コピー | [操作](../../visualizations/heuristic_search/index.html#simulated_annealing) |
| [Beam Search](beam_search.md) | 各深さの候補数Cに対して通常O(C log C) | [操作](../../visualizations/heuristic_search/index.html#beam_search) |
| [局所探索](local_search.md) | I回の近傍生成・評価、最大B近傍ならO(IB)回の評価 | [操作](../../visualizations/heuristic_search/index.html#local_search) |

追加項目 E（8 項目）のAPI・使用例・検証は[ヒューリスティック探索E・構文解析X](../search_parsing_extensions/README.md)にあります。

- [汎用Undo Manager・スコア検算](../search_parsing_extensions/undo_manager.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#undo_manager)
- [IndexSet・一様ランダム選択](../search_parsing_extensions/index_set.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#index_set)
- [TSPの2-opt・Or-opt](../search_parsing_extensions/tsp_neighborhood.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#tsp_neighborhood)
- [SA受理判定の対数テーブル](../search_parsing_extensions/fast_annealing_acceptance.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#fast_annealing_acceptance)
- [差分更新型Beam Search](../search_parsing_extensions/delta_beam_search.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#delta_beam_search)
- [Chokudai Search](../search_parsing_extensions/chokudai_search.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#chokudai_search)
- [多点並列探索・並列Multi-Start SA](../search_parsing_extensions/parallel_search.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#parallel_search)
- [Alias法・重み付き抽出・連続分布](../search_parsing_extensions/distribution_sampling.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#distribution_sampling)

## 共通仕様

- 共通の型 `SearchGoal`・`SearchOptions`・`SearchResult`・`SearchTermination` は [search_common.hpp](../../heuristic_search/search_common.hpp) にあり、各探索ヘッダが読み込みます（直接 include する必要はありません）。
- C++17、namespace cp、各ヘッダは単独include可能。外部依存・共有する大域乱数状態はありません。添字は0始まり。
- 探索のStateはコピー・ムーブ可能で、コピーした状態を独立に変更できる必要があります。デフォルト構築や比較演算子は不要。ポインタ等で可変データを共有する場合は利用側でコピーの独立性を保ってください。
- evaluate(const State&)はbool以外の64ビット以下の算術型を返す純粋関数。float/doubleは有限値のみ。整数は型のまま比較し、SAの悪化幅も整数で差を取ってから変換します。評価関数内のオーバーフローや制約違反は利用側で防ぎます。
- SearchGoal::minimizeが既定。maximizeに切替可能。初期解を必ず一度評価し、上限0ならそのまま返します。同点の最良解は先に得た状態を保持します。
- SearchOptionsはmax_iterations=1000、goal、任意のstd::function<bool()> stop。SA/局所探索のOptionsはこれを継承します。stopはtrueで中断。Beamはwidth=10、max_depth=100を独立に指定します。
- SearchResultはbest_state/current_state、best_score/current_score、iterations、evaluations、accepted、terminationを保持。評価回数は初期解を含み、採用数にはSAの同点も含みます。局所探索の反復数には改善なしの完了した走査も含みます。
- SearchTerminationはiteration_limit、depth_limit、local_optimum、exhausted、stopped。局所最適・候補枯渇・予算終了を区別します。最適解の証明や保証は返しません。
- stopは協調的に確認します。コールバック・評価・コピー・ソートの途中には割り込めません。初期評価はstopより先です。時間制限は厳密な実行時間上限ではありません。
- 不正な範囲・モード・温度・非有限評価値はinvalid_argument、評価回数のsize_t超過はoverflow_error（乱数・Timer・SA・局所探索・Beamの規約）。追加のヘッダは、存在しないID・位置にout_of_range、Undoの順序違反にlogic_error、全近傍が無効な選択にdomain_errorなども使うので、各ページを見てください。NDEBUGでも検査します。コールバックや確保の例外はそのまま伝播し、乱数・時計・利用側の副作用は巻き戻しません。
- 状態の合法性・近傍の完全性は利用側が保証します。SAは制約違反の候補を自動修復せず、既存beam_searchは同一状態の統合をせず、追加のbeam_search_uniqueがkeyで統合します。探索の品質は目的関数、近傍、温度、幅、予算に依存します。

## 検証

```sh
python3 verify/run_heuristic_search.py
python3 verify/run_heuristic_search.py --sanitize
node verify/visualizations/heuristic_search_model_test.js
node verify/visualizations/heuristic_search_browser_test.mjs --browser /path/to/chromium
```

25ヘッダ（detail を含む）の単独・重複includeと、使う標準ヘッダを自分でincludeしていること、不正型拒否、他カテゴリとの逆順include・複数翻訳単位を検証。解説22ページのコードは使用例と同じで、runnerがコンパイルして解説に書いた出力と比べます（E の 8 件は docs/search_parsing_extensions のページ）。ローカルリンクも確かめます。C++では局所探索24,060ケース、Beam 2,000ケース、SA 800ケースを独立シミュレーションと比較します。Pythonでは任意精度64ビット乱数・範囲と3探索の1,550ケースを照合。[乱択比較](../../verify/heuristic_search/random_test.cpp)では約259万回、素朴な実装と比べます：Undo Managerの入れ子のtransaction・古いsnapshot・clear、非復元抽出の鍵の並べ直しと乱数の消費数、バンディットのUCB1（最初の最大）とepsilon-greedy、近傍の重みの更新式、温度の制御式と較正の採択率、パラメータの直積の順と平均・同点の扱い、tabu search・重複を除くビームサーチ・chokudai searchの素朴なシミュレーション。debug/release、ASan/UBSan対応。時計は待機せず模擬Clockで境界を検査し、20万回の改善、幅200・深さ200、64ビット極値も扱います。

ヒューリスティックの解品質は固定出力のAC判定と異なるため、オンラインジャッジ用PROBLEMを仮置きせず、ローカルの決定的プロトコルで検証します。オンライン提出・ACやスコア改善は未確認です。通常・ASan/UBSan/LeakSanitizerのdebug/releaseで成功しています。

図解は[探索・ヒューリスティックの図解](../../visualizations/heuristic_search/index.html)の 22 件です（乱数・Timer・分布からのサンプリング・IndexSet・Zobrist hash・Undo Manager、局所探索・焼きなまし・tabu search・TSP の近傍・差分評価の焼きなまし・表引きの採択判定・温度の調整・近傍の重み付き選択、多点スタート・並列の多点スタート・多腕バンディット・パラメータ調整、ビームサーチ・重複を除くビームサーチ・差分のビームサーチ・chokudai search）。C++ と同じ手順で、乱数は BigInt で 64 ビットの全域を、バンディットの UCB の値は long double の丸めまで計算します。探索の問題は位置ごとのスコアと移動幅の小さな地形、2 次元の点の巡回路、整数に手を足していく問題です。C++ ドライバと例・乱択入力（約 55 万件）で値・経路・例外の種類を突き合わせています（`node verify/visualizations/heuristic_search_model_test.js`）。long double の温度や平均は相対 10^−9、連続分布の値は相対 10^−15 程度まで許します。

図解のモデルテストは C++ の出力 169 件とページの例 107 件のほか、SplitMix64 の既知の値と別実装・alias 表が表す確率（整数で正確に）・IndexSet・Undo・tabu search・ビームサーチの素朴な実装・巡回路の長さの再計算・局所最適と最良値の定義・並列と逐次の一致・chokudai search が探索し尽くしたときの深さごとの最適値（総当たり）と、乱択で 4,950 回比べます。

## Zobrist Hash・Tabu Search・Beamの重複除去・差分更新

- [Zobrist Hash](zobrist_hash.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#zobrist_hash)
- [Tabu Search](tabu_search.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#tabu_search)
- [Beam Searchの重複除去](beam_search_unique.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#beam_search_unique)
- [スコア差分更新とapply/undo](incremental_score.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#incremental_score)

[追加APIの条件・検証一覧](../final_a/README.md)。`python3 verify/run_final_a.py` / `--sanitize` / `make verify-final-a`。

## 3.21〜3.25 B項目

- [Multi-Start SA](multi_start_sa.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#multi_start_sa)
- [温度制御・採用率の較正](temperature_control.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#temperature_control)
- [パラメータチューニング](parameter_tuning.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#parameter_tuning)
- [多腕バンディット](multi_armed_bandit.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#multi_armed_bandit)
- [焼きなましの近傍管理](neighborhood_manager.md) / [操作できる図解](../../visualizations/heuristic_search/index.html#neighborhood_manager)

[全28項目のAPI・条件・比較検証](../b_21_25/README.md)。`python3 verify/run_b_21_25.py` / `--sanitize` / `make verify-b-21-25`。
