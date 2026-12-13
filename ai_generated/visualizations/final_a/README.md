# 3.21〜3.25 A項目の操作できる図解

[移した先の一覧](index.html) / [全図解](../index.html) / [API・検証一覧](../../docs/final_a/README.md) / [一次資料](../../docs/final_a/references.md)

> 探索・ヒューリスティックの 4 件（[zobrist → zobrist_hash](../heuristic_search/index.html#zobrist_hash)・[tabu → tabu_search](../heuristic_search/index.html#tabu_search)・[beam_unique → beam_search_unique](../heuristic_search/index.html#beam_search_unique)・[incremental → incremental_score](../heuristic_search/index.html#incremental_score)）は、新しい UI の[探索・ヒューリスティックの図解](../heuristic_search/index.html)へ移しました。新しいページは C++ と同じ手順で計算し、C++ の出力と乱択で比べています。これで 10 件すべてを移したので、このページは移した先の一覧を出し、古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述は移す前の記録です。移動先の「図で省略していること」が最新です。

> ゲーム理論の 2 件（[nim_product](../game_theory/index.html#nim_product)・[periodic_grundy](../game_theory/index.html#periodic_grundy)）は、新しい UI の[ゲーム理論の図解](../game_theory/index.html)へ移しました。新しいページは C++ と同じ手順で計算し、C++ の出力と乱択で比べています。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 文字列アルゴリズムの 4 件（[suffix_automaton](../string_algorithm/index.html#suffix_automaton)・[lyndon → lyndon_factorization](../string_algorithm/index.html#lyndon_factorization)・[common_substring → longest_common_substring](../string_algorithm/index.html#longest_common_substring)・[hash_2d → rolling_hash_2d](../string_algorithm/index.html#rolling_hash_2d)）は、新しい UI の[文字列アルゴリズムの図解](../string_algorithm/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

10モードでJSON入力を変え、最初・前・次・最後・再生を操作できます。SVGの状態遷移・suffix link・係数表・期限・スコアを表示し、各手順の理由と内部状態を確認できます。外部通信・追加パッケージは不要です。

| モード | 追跡する状態 |
|---|---|
| Suffix Automaton | 新しい末尾状態、遷移、clone、suffix link、出現数の集約 |
| Lyndon | i/j/kの比較位置、確定した因子と長さ |
| Longest Common Substring | secondの走査、遷移不能時のsuffix link、一致長と最良区間 |
| 2D Rolling Hash | 二方向のprefix、上・左の除去、左上の追加、二つの法の値 |
| Nim Product | 小さい値のmex、二次拡大の分割と組立て |
| 周期Grundy | mex列、逆順Z値、反復候補、同じM窓の周期証明、巨大添字 |
| Zobrist | 位置×値の乱数表、oldの取消し、newの追加と再現するhash |
| Tabu | 訪問keyの期限、候補の許可・aspiration、悪化手と全体最良 |
| Beam重複除去 | 全候補の安定ソート、keyごとの代表、幅の制限 |
| 差分スコア | moveのdelta、apply後の一時状態、採用またはundo |

## C++との違い

- 教材用の小入力です。文字列は16byte、patternは8byte、グリッドは4行×6列、グラフは8局面、近傍12個、Tabuは12走査、Beamは12段まで。文字列JSONはUTF-8へ変換し、byte配列なら0〜255を直接指定できます。
- Nim値・乱数・hashの64bit演算はBigIntです。安全なJSON整数または10進文字列を受け取ります。Nimの説明モデルは4bitのmex表を使い、最上位3段までの再帰を描きます。C++は8bit表を使います。結果は同じnim積です。
- 2DハッシュはBigIntで二つの素数法を正確に計算します。SVGには長い値を小さく表示し、表で全桁を確認できます。C++の大きい配列・容量制限の例外は再現しません。
- 周期検出は64項まで。入力を`kind:"observed", values:[...], repetitions:3`へ変えると候補検出になります。教材ではZ値を直接比較で作ります。引き算ゲームで証明できない未観測値はvalue:nullと表示します（C++のvalue関数はout_of_range）。
- Zobristのoldを取り消した直後は、一時的に盤面全体のhashではありません。次のnewを加えるまで同じ変更を続けます。
- 探索のscoreは小さい整数、keyは整数の同値類です。Tabuのsize_t期限の飽和とstopコールバックはC++で検証します。Beamは同じ深さだけを統合します。
- 差分スコアは二乗誤差を例にし、rule:"improve"またはmovesと同じ長さのaccept:[true,false,...]で採否を変えます。差分SAの温度・乱数は[既存SAの図解](../heuristic_search/index.html#simulated_annealing)とC++の再現検証を参照してください。

## 検証

```sh
node verify/visualizations/final_a_model_test.js
node verify/visualizations/final_a_browser_test.mjs --browser /path/to/chromium
```

3,078入力・32,128状態・14拒否条件を独立解と比較します。各prefixのendposと状態長、全Lyndon分割、共通区間の総当たり、二つの法の直接矩形多項式、nimの単項基底、mex列と窓一致、全盤面のhash再計算、別のkey集約順のBeam、訪問時刻からのTabu許可、apply直後とundo後の全スコアを確認します。スナップショットの独立性も検査します。

ブラウザは10モードの入力変更・手順移動・再生・エラー復帰・相互リンク・390px表示を検証します。`--screenshot /tmp/final-a.png`で画像を保存できます。
