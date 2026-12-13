/* 探索・ヒューリスティック（heuristic_search）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 乱数・Timer・分布・IndexSet・Zobrist hash・Undo Manager・TSP の近傍の 7 件は basics_model.js（HSBasics）、
 * 局所探索・焼きなまし・tabu search・差分評価・表引きの採択・多点スタート・温度・近傍の重み・バンディット・パラメータ調整の 11 件は
 * annealing_model.js（HSAnnealing）、ビームサーチ 3 件と chokudai search は beam_model.js（HSBeam）。どのモデルも C++ ヘッダとの
 * 乱択の突き合わせで、値と例外の種類が一致することを確かめている（long double の計算は丸めまで再現）。
 */
/* global Viewer, Figures, HSBasics, HSAnnealing, HSBeam */
(function () {
  "use strict";
  // 旧ページの #モード（annealing・beam・local）を新しい名前へ
  const OLD = {annealing: "simulated_annealing", beam: "beam_search", local: "local_search"};
  const oldId = location.hash.slice(1).split("&")[0];
  if (OLD[oldId]) history.replaceState(null, "", `#${OLD[oldId]}`);

  const F = Figures;
  const range = n => Array.from({length: n}, (_, i) => i);
  const code = name => `../../heuristic_search/${name}.hpp`;
  const doc = name => `../../docs/heuristic_search/${name}.md`;
  const docE = name => `../../docs/search_parsing_extensions/${name}.md`;

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "ノードがありません。"); continue; }
        F.graph(target, {n: g.n, edges: g.edges, tree: !!g.tree, undirected: !g.directed, circle: false, labels: g.labels || range(g.n).map(String),
          sublabels: g.sub, activeVertices: g.active || [], activeEdges: [], nodeClasses: g.classes || []}, null, {title: panel.title});
      } else if (panel.geo) {
        F.geo(target, {...panel.geo, title: panel.title, empty: panel.empty || "都市がありません。"});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.grid) {
        if (!panel.grid.length || !panel.grid[0].length) empty(panel.empty || "表が空です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND_BASIC = [["now", "この手順で使う値・操作した位置"], ["changed", "前の手順から変わった値"], ["outside", "範囲の外・空き"]];
  const LEGEND_SEARCH = [["now", "現在の解・選んだ候補"], ["mark", "それまでの最良解"], ["pending", "この反復で調べた候補"], ["outside", "tabu（禁止中）の状態"], ["changed", "前の手順から変わった値"]];
  const LEGEND_BEAM = [["now", "この手順で作った子・最良"], ["changed", "残した状態（ビーム）・前の手順から変わった値"], ["outside", "幅から外れて捨てた子（図では破線の枠）"]];
  // chokudai search は木を描かず、深さごとの最良とキューを見せる
  const LEGEND_CHOKUDAI = [["now", "子を入れた深さ（最良の行）"], ["changed", "前の手順から変わったキュー・値"], ["outside", "まだ状態のない深さ"]];
  const MODELS = {basics: () => HSBasics, annealing: () => HSAnnealing, beam: () => HSBeam};
  const LEGENDS = {basics: LEGEND_BASIC, annealing: LEGEND_SEARCH, beam: LEGEND_BEAM};
  const mode = (id, model, menuGroup, docPath, source, def) => ({legend: LEGENDS[model], ...def, id, menuGroup, doc: docPath, source: code(source),
    run: input => MODELS[model]().run(id, input), draw: drawPanels});
  const str = (key, label, hint) => ({key, label, type: "string", hint});
  const lines = (key, label, hint) => ({key, label, type: "lines", hint});
  const choice = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  // 例の値を、欄から読み直したときと同じ形にする（lines は 1 語の行だけなら文字列の配列）
  const LN = text => { const rows = text ? text.split(";").map(r => r.trim().split(/\s+/)) : []; return rows.every(r => r.length === 1) ? rows.map(r => r[0]) : rows; };

  // ---- 共通の欄 ----------------------------------------------------------------------------------
  const SEED = str("seed", "seed", "0〜2^64 − 1。同じ seed なら同じ乱数列です。");
  const SCORES = str("scores", "位置ごとの評価値（空白区切り。位置が状態）", "1〜24 個。整数（絶対値 10^6 以下）。");
  const START = str("start", "開始位置", "0 〜 位置の数 − 1");
  const REACH = str("reach", "近傍の幅 reach", "1〜3。近傍は −1, +1, −2, +2, … の順の位置（範囲内だけ）。");
  const GOAL = choice("goal", "目的", [["minimize", "minimize（小さいほど良い）"], ["maximize", "maximize（大きいほど良い）"]]);
  const COOLING = choice("cooling", "冷却 cooling", [["geometric", "geometric（等比：log T を直線で）"], ["linear", "linear（等差）"]]);
  const T0 = str("start_temperature", "開始温度 start_temperature", "正の数（10^12 以下）。0 以下は invalid_argument。");
  const T1 = str("end_temperature", "終了温度 end_temperature", "正の数（10^12 以下）。開始温度より高くてもよい。");
  const POINTS = lines("points", "都市の座標（1 行に x y）", "10 都市まで。−1000〜1000 の整数。距離はユークリッド距離を四捨五入した整数。");
  const TOUR = str("tour", "巡回路（都市の番号の並び）", "0 〜 都市の数 − 1 を 1 回ずつ。");
  const SA_RESULT = {best_state: "best_state", best_score: "best_score", current_state: "current_state", current_score: "current_score",
    iterations: "iterations", evaluations: "evaluations", accepted: "accepted", termination: "termination"};
  const LAND = "6 3 4 2 5 1 7 0 3";
  const sa = o => ({scores: LAND, start: "0", reach: "1", seed: "42", iterations: "20", start_temperature: "5", end_temperature: "0.1", cooling: "geometric", goal: "minimize", ...o});
  const TSP_PTS = "0 0;6 0;6 4;0 4;3 7;3 -3";
  const dsa = o => ({points: LN(TSP_PTS), tour: "0 2 1 3 5 4", seed: "7", iterations: "30", start_temperature: "5", end_temperature: "0.5", cooling: "geometric", ...o});
  const temp = o => ({method: "calibrate", losses: "1 2 4 8", target: "0.5", temperature: "10", gain: "1", minimum: "0.01", maximum: "1000", ops: [], ...o});
  const nbr = o => ({method: "manager", weights: "1 2 1", seed: "3", ops: LN("select;select;observe 1 1 1;observe 0 0 0;observe 2 1 0;adapt 1 0.01;select;set 2 0;select"),
    scores: LAND, start: "0", moves: "1 2 3", iterations: "20", start_temperature: "5", end_temperature: "0.1", cooling: "geometric", goal: "minimize", ...o});
  const multi = o => ({scores: LAND, reach: "1", starts: "4", seed: "20261018", iterations: "12", start_temperature: "3", end_temperature: "0.1", cooling: "geometric", goal: "minimize", workers: "2", ...o});
  const multiSeq = o => { const x = multi(o); delete x.workers; return x; };
  const bandit = o => ({probabilities: "0.2 0.5 0.8", policy: "ucb1", exploration: "1.4142135623730950488", epsilon: "0.1", seed: "5", rounds: "20", ...o});
  const tune = o => ({axes: [["1", "5", "20"], ["0.1", "1"]], seeds: "1 2 3", scores: LAND, start: "0", reach: "1", iterations: "12", cooling: "geometric", goal: "minimize", ...o});
  const toy = o => ({start: "0", moves: "-1 2", target: "5", width: "3", depth: "4", goal: "minimize", ...o});
  const cho = o => ({start: "0", moves: "-1 2", target: "5", depth: "4", expansions_per_depth: "1", max_expansions: "12", max_nodes: "60", goal: "minimize", ...o});
  const TOY_FIELDS = [str("start", "開始値", "−1000〜1000 の整数"), str("moves", "手（1 手で足す数。空白区切り）", "4 個まで。−50〜50。空なら子がない。"),
    str("target", "目標値 target（評価値は (v − target)²）", "−1000〜1000 の整数"), GOAL];

  const G1 = "乱数・時間・データ構造", G2 = "局所探索・焼きなまし", G3 = "多点スタート・パラメータ調整", G4 = "ビームサーチ";

  const modes = [
    // ================================ 乱数・時間・データ構造 ================================
    mode("random", "basics", G1, doc("random"), "random", {
      title: "乱数生成器 Random（SplitMix64）", keywords: "random 乱数 splitmix64 uniform integer real shuffle seed 棄却 偏り",
      fields: [SEED, lines("calls", "呼び出し（1 行に 1 つ）", "raw・uniform b・integer lo hi・real・shuffle n。12 行まで。shuffle は 16 個まで。")],
      stageNote: "状態に定数を足してから 3 回の xor シフトと掛け算で混ぜる。uniform は下の端数を棄却して剰余の偏りをなくす",
      resultLabels: {results: "結果", draws: "生の乱数を引いた回数"},
      examples: [{name: "C++ の使用例（seed 0）", input: {seed: "0", calls: LN("raw;raw;integer -7 -7;shuffle 4")}},
        {name: "uniform の棄却（上限が 2^63 より大きい）", input: {seed: "3", calls: LN("uniform 9223372036854775809;uniform 9223372036854775809;uniform 9223372036854775809")}},
        {name: "real と integer", input: {seed: "20261018", calls: LN("real;real;integer -5 5;integer 10 12;uniform 6")}},
        {name: "64 ビット全域の integer", input: {seed: "18446744073709551615", calls: LN("integer -9223372036854775808 9223372036854775807;raw")}},
        {name: "上限 0（invalid_argument）", input: {seed: "1", calls: LN("raw;uniform 0")}}],
      points: ["SplitMix64 は状態に 0x9e3779b97f4a7c15 を足し、xor シフトと掛け算を 3 回してから返します。状態は 64 ビット 1 つで、seed が同じなら同じ列です（大域の状態はありません）。",
        "uniform(b) は threshold = (2^64 − b) mod b 未満の値を棄却してから v mod b を返すので、偏りがありません。棄却の確率は b / 2^64 未満です。",
        "integer(lo, hi) は幅 hi − lo + 1 の uniform を lo に足します（64 ビット全域では生の値そのまま）。real は上位 53 ビットを 2^53 で割り、shuffle は後ろから Fisher–Yates です。"],
      omissions: ["図の integer は long long の範囲です（C++ は 64 ビット以下の任意の整数型）。real は値と、元の 53 ビットの整数を示します。"],
    }),
    mode("timer", "basics", G1, doc("timer"), "timer", {
      title: "Timer（経過時間と期限）", keywords: "timer 時間 制限時間 期限 経過 残り progress steady_clock 時間管理",
      fields: [str("limit", "制限時間 limit（秒）", "0 以上の数か inf（既定は inf）。負は invalid_argument。"),
        lines("ops", "操作（1 行に 1 つ）", "advance 秒（模擬の時計を進める）・reset・reset 秒。10 行まで。")],
      stageNote: "経過 = 今 − 開始。残り = max(0, 制限 − 経過)。期限は 経過 ≥ 制限。progress = 経過 / 制限（[0, 1] に収める）",
      resultLabels: {elapsed: "elapsed()", remaining: "remaining()", expired: "expired()", progress: "progress()"},
      examples: [{name: "C++ の使用例（1.9 秒、reset(0)）", input: {limit: "1.9", ops: LN("advance 0.5;reset 0")}},
        {name: "期限ちょうど（経過 = 制限で期限切れ）", input: {limit: "1.5", ops: LN("advance 0.5;advance 1;advance 0.25")}},
        {name: "reset で測り直す", input: {limit: "2", ops: LN("advance 1.5;reset;advance 0.5;reset 1;advance 1")}},
        {name: "制限なし（inf）", input: {limit: "inf", ops: LN("advance 3;advance 100")}},
        {name: "負の制限（invalid_argument）", input: {limit: "-1", ops: []}}],
      points: ["Timer は作った時刻（steady_clock）から測り、elapsed は秒の double です。期限は elapsed ≥ limit なので、ちょうど制限の時刻で expired になります。",
        "progress は焼きなましの温度などに使う 0〜1 の値で、limit = 0 なら 1、inf なら 0 です。remaining は負になりません。",
        "reset() は開始時刻だけを今にし、reset(秒) は制限も変えます。時計は呼ぶたびに読むので、ループの中で expired() を見て止めます。"],
      omissions: ["図は時計を本物の時刻ではなく、advance で進める模擬の時計にしています（C++ も時計の型を差し替えられます）。"],
    }),
    mode("distribution_sampling", "basics", G1, docE("distribution_sampling"), "distribution_sampling", {
      title: "分布からのサンプリング AliasSampler / 重み付き非復元抽出 / 連続分布", keywords: "alias 法 walker サンプリング 重み 非復元 指数分布 正規分布 box muller 打ち切り",
      fields: [choice("method", "関数", [["alias", "AliasSampler（重みに比例、O(1)）"], ["without_replacement", "weighted_sample_without_replacement"], ["exponential", "sample_exponential(rate)"],
        ["truncated", "sample_truncated_exponential(rate, lower, upper)"], ["normal", "NormalSampler::sample(mean, sd)"]]),
        str("weights", "重み（alias・非復元。空白区切り）", "16 個まで。alias は 0〜2^64 − 1 の整数、非復元は 0 以上の数。"),
        str("params", "パラメータ（連続分布）", "exponential は rate、truncated は rate lower upper、normal は mean sd"),
        str("count", "個数", "0〜20（非復元は取る個数 k）"), SEED],
      stageNote: "alias 法は各列を「自分か相棒か」の 2 択にして、列を一様に選び、閾値と比べるだけで引く",
      resultLabels: {thresholds: "thresholds()", aliases: "aliases()", samples: "引いた値"},
      examples: [{name: "C++ の使用例（重み 1 3 2 の alias 表）", input: {method: "alias", weights: "1 3 2", params: "", count: "6", seed: "0"}},
        {name: "非復元抽出（重み 0 は選ばれない）", input: {method: "without_replacement", weights: "5 1 0 3 1", params: "", count: "3", seed: "4"}},
        {name: "指数分布", input: {method: "exponential", weights: "", params: "2", count: "5", seed: "1"}},
        {name: "打ち切った指数分布", input: {method: "truncated", weights: "", params: "1 0.5 2", count: "5", seed: "1"}},
        {name: "正規分布（Box–Muller で 2 個ずつ）", input: {method: "normal", weights: "", params: "10 2", count: "5", seed: "1"}},
        {name: "重みがすべて 0（invalid_argument）", input: {method: "alias", weights: "0 0", params: "", count: "1", seed: "0"}}],
      points: ["AliasSampler は n 列の表で、列 i を選んだら閾値の確率で i、そうでなければ相棒 alias[i] を返します。重みの平均より軽い列に重い列の余りを詰めて作り、整数の重みは 128 ビットの整数で正確に分けます。",
        "非復元抽出は、重み w の要素ごとに key = log(−log U) − log w を作り、key の小さい k 個を取ります（指数時計：速さ w の指数分布が早く鳴った順）。",
        "連続分布は逆関数法です。打ち切った指数分布は記憶のなさと expm1・log1p で、正規分布は Box–Muller の cos と sin の 2 個のうち 1 個をとっておきます。"],
      omissions: ["C++ の対数などは glibc の関数で、正規分布は fma(sd, z, mean) です。図は JS の Math.log などと sd · z + mean で計算するので、連続分布の値は最後の桁（相対 10^−15 程度）が違うことがあります。使う乱数と順番は同じです。"],
    }),
    mode("index_set", "basics", G1, docE("index_set"), "index_set", {
      title: "IndexSet（O(1) の追加・削除・一様な選択）", keywords: "index set 集合 一様 ランダム 選択 削除 末尾 swap 密な配列 位置",
      fields: [str("universe", "要素の範囲 n（要素は 0〜n − 1）", "0〜16。負は invalid_argument。"),
        lines("ops", "操作（1 行に 1 つ）", "insert x・erase x・contains x・position x・at p・clear・sample。16 行まで。"), SEED],
      stageNote: "要素の密な配列と、要素 → 配列の位置の表を持つ。削除は末尾の要素を穴へ移して O(1)",
      resultLabels: {results: "結果", values: "values()"},
      examples: [{name: "C++ の使用例（2, 4, 1 を入れて 4 を消す）", input: {universe: "6", ops: LN("insert 2;insert 4;insert 1;erase 4;at 0;at 1;sample"), seed: "7"}},
        {name: "削除で末尾が穴へ移る", input: {universe: "8", ops: LN("insert 0;insert 3;insert 5;insert 7;erase 3;position 7;contains 3"), seed: "1"}},
        {name: "二重の追加・削除は false", input: {universe: "4", ops: LN("insert 1;insert 1;erase 2;erase 1;erase 1"), seed: "1"}},
        {name: "空の集合から sample", input: {universe: "3", ops: LN("sample;insert 2;sample;clear;sample"), seed: "9"}},
        {name: "範囲外の要素（out_of_range）", input: {universe: "3", ops: LN("insert 3"), seed: "1"}}],
      points: ["dense に要素を詰めて並べ、pos[x] に x の位置（なければ −1）を持ちます。insert は末尾に足し、erase は末尾の要素を消す位置へ移してから末尾を消すので、どちらも O(1) です。",
        "sample は dense から一様に 1 つ選ぶだけです（空なら nullopt）。焼きなましで「今使っている要素から 1 つ」「使っていない要素から 1 つ」を選ぶのに使います。",
        "要素の番号は変わりませんが、dense の中の位置（position・at）は削除のたびに変わります。"],
      omissions: [],
    }),
    mode("zobrist_hash", "basics", G1, doc("zobrist_hash"), "zobrist_hash", {
      title: "Zobrist hash（盤面の差分ハッシュ）", keywords: "zobrist hash ハッシュ 盤面 xor 差分 重複検出 置換表",
      fields: [str("positions", "位置の数", "0〜16"), str("values", "値の種類", "1〜16。0 は invalid_argument。"), SEED,
        str("state", "盤面（位置ごとの値。空白区切り）", "長さは位置の数。値は 0 〜 値の種類 − 1。"),
        lines("ops", "変更（1 行に change 位置 新しい値）", "8 行まで")],
      stageNote: "位置 × 値ごとに 64 ビットの乱数を決め、盤面のハッシュはその XOR。1 か所の変更は古い鍵と新しい鍵の XOR だけ",
      resultLabels: {hash: "変更後のハッシュ（差分）", recomputed: "hash(盤面) で計算し直した値"},
      examples: [{name: "C++ の使用例（3 位置 × 4 値、seed 42）", input: {positions: "3", values: "4", seed: "42", state: "0 1 2", ops: LN("change 1 3;change 1 1")}},
        {name: "変更を重ねる", input: {positions: "4", values: "3", seed: "1", state: "0 0 0 0", ops: LN("change 0 1;change 2 2;change 0 0")}},
        {name: "同じ値への変更は変わらない", input: {positions: "2", values: "2", seed: "5", state: "1 0", ops: LN("change 0 1")}},
        {name: "値の種類が 0（invalid_argument）", input: {positions: "2", values: "0", seed: "1", state: "", ops: []}},
        {name: "盤面の長さが違う（invalid_argument）", input: {positions: "3", values: "2", seed: "1", state: "0 1", ops: []}}],
      points: ["ZobristHash(positions, values, seed) は Random(seed) で位置 × 値の鍵の表を作ります。盤面のハッシュは各位置の鍵 key[p][v] の XOR です。",
        "XOR は自分自身で打ち消し合うので、位置 p の値を a から b に変えたハッシュは h ⊕ key[p][a] ⊕ key[p][b] です（O(1)）。戻すと元の値に戻ります。",
        "64 ビットのハッシュなので衝突は起こりえます。ビームサーチの重複除去などでは、まれな衝突を許すか、状態そのものも比べます。"],
      omissions: ["図の鍵の表は下位 16 ビットだけを 16 進で示します。"],
    }),
    mode("undo_manager", "basics", G1, docE("undo_manager"), "undo_manager", {
      title: "Undo Manager（変更の記録・巻き戻し・トランザクション）", keywords: "undo 巻き戻し rollback snapshot transaction 履歴 記録 局所探索",
      fields: [str("array", "配列の初期値（空白区切り）", "8 個まで。整数。"),
        lines("ops", "操作（1 行に 1 つ）", "set i v・snapshot・rollback k（k 番目の snapshot へ）・undo・begin・commit・abort・clear。16 行まで。")],
      stageNote: "set は元の値を記録してから書く。rollback は記録を新しい順に戻す。トランザクションは例外で抜けると全部戻す",
      resultLabels: {array: "配列", history: "history_size()"},
      examples: [{name: "C++ の使用例（トランザクションで 2 か所を書き、snapshot へ戻す）", input: {array: "1 2", ops: LN("snapshot;begin;set 0 3;set 1 4;commit;rollback 0")}},
        {name: "abort で途中の変更を全部戻す", input: {array: "1 2 3", ops: LN("set 0 5;begin;set 1 7;set 2 9;abort")}},
        {name: "undo で 1 つずつ戻す", input: {array: "0 0 0", ops: LN("set 0 1;set 1 2;set 2 3;undo;undo")}},
        {name: "入れ子のトランザクション", input: {array: "1 1", ops: LN("begin;set 0 2;begin;set 1 3;abort;commit")}},
        {name: "戻すものがない undo（out_of_range）", input: {array: "1", ops: LN("undo")}}],
      points: ["set(x, v) は x の元の値を履歴に積んでから v にします。rollback(snapshot) はその時点より後の記録を新しい順に戻し、undo_last は 1 つだけ戻します。",
        "transaction(f) は f の中の変更をまとめ、f が例外で抜けたら中の変更を全部戻してから例外を投げ直します。正常に終わると、外側の履歴の 1 つの記録になります。",
        "焼きなましで「手を試して、だめなら戻す」を、状態をコピーせずに書けます。スコアの差分が正しいかは audit_score で全体の再計算と比べられます。"],
      omissions: ["C++ は任意の値の set と、任意の戻し方の perform を記録できます。図は整数の配列の set だけを示し、abort はトランザクションの中で例外を投げることを表します。"],
    }),

    // ================================ 局所探索・焼きなまし ================================
    mode("local_search", "annealing", G2, doc("local_search"), "local_search", {
      title: "局所探索 local_search（first / best improvement）", keywords: "local search 局所探索 山登り hill climbing 局所最適 first improvement best improvement",
      fields: [SCORES, START, REACH, choice("mode", "選び方 mode", [["best", "best_improvement（全部調べて最良へ）"], ["first", "first_improvement（最初の改善へ）"]]), GOAL,
        str("iterations", "反復の上限 max_iterations", "0〜50")],
      stageNote: "近傍を列挙し、厳密に良くなる近傍があれば移る。なければ局所最適で止まる",
      resultLabels: SA_RESULT,
      examples: [{name: "C++ の使用例（(x − 3)²、8 から）", input: {scores: "9 4 1 0 1 4 9 16 25 36 49", start: "8", reach: "1", mode: "best", goal: "minimize", iterations: "50"}},
        {name: "局所最適で止まる（全体の最適は位置 7）", input: {scores: LAND, start: "0", reach: "1", mode: "best", goal: "minimize", iterations: "50"}},
        {name: "reach 2 なら局所最適を越えられる", input: {scores: LAND, start: "0", reach: "2", mode: "best", goal: "minimize", iterations: "50"}},
        {name: "first improvement（列挙順で最初の改善）", input: {scores: "5 4 3 6 0 1 2", start: "3", reach: "3", mode: "first", goal: "minimize", iterations: "50"}},
        {name: "最大化", input: {scores: LAND, start: "8", reach: "1", mode: "best", goal: "maximize", iterations: "50"}}],
      points: ["局所探索は今の解の近傍を列挙し、厳密に良い近傍へ移ることを繰り返します。同じ値の近傍へは移らないので、平らな所でも止まります。",
        "best_improvement は近傍を全部評価して最良へ（同点は先に列挙した方）、first_improvement は列挙順で最初の改善へ移ります。改善がなければ local_optimum で終わります。",
        "局所最適は「この近傍で改善がない」だけで、全体の最適とは限りません。近傍を広げるか、焼きなまし・tabu search・多点スタートで抜け出します。"],
      omissions: ["C++ の状態と近傍は任意で、neighbors(state) が候補の列を返します。図は「位置 = 状態、評価値の表」の 1 次元の問題です。stop による中断は扱いません。"],
    }),
    mode("simulated_annealing", "annealing", G2, doc("simulated_annealing"), "simulated_annealing", {
      title: "焼きなまし simulated_annealing", keywords: "simulated annealing 焼きなまし 温度 冷却 採択確率 metropolis exp 悪化 受理",
      fields: [SCORES, START, REACH, SEED, str("iterations", "反復回数 max_iterations", "0〜60"), T0, T1, COOLING, GOAL],
      stageNote: "悪くない候補は必ず採用、悪化する候補は確率 exp(−悪化幅 / T) で採用。T は反復とともに下げる",
      resultLabels: SA_RESULT,
      examples: [{name: "C++ の使用例の評価値 x²（8 から、T 10 → 0.1）", input: sa({scores: "0 1 4 9 16 25 36 49 64", start: "8", iterations: "12", start_temperature: "10", end_temperature: "0.1"})},
        {name: "局所最適を越える（位置 0 から）", input: sa({})},
        {name: "低温だと局所探索に近い", input: sa({start_temperature: "0.1", end_temperature: "0.01"})},
        {name: "linear 冷却・最大化", input: sa({cooling: "linear", goal: "maximize", start: "3"})},
        {name: "温度 0（invalid_argument）", input: sa({start_temperature: "0"})}],
      points: ["毎回 propose で候補を 1 つ作り、悪くなければ必ず採用、悪化幅 Δ > 0 なら乱数 U < exp(−Δ / T) のとき採用します。乱数は悪化するときだけ引きます。",
        "温度は step / (max_iterations − 1) を進み具合として、geometric なら log T を、linear なら T を開始温度から終了温度へ直線で動かします。options.progress で時間に合わせることもできます。",
        "現在の解は悪化することがあるので、最良の解は別に覚えます（best_state）。終わったときの current_state は最良とは限りません。"],
      omissions: ["C++ の温度と exp は long double です。図は double で計算します（採否が変わるのは乱数と確率が 10^−16 程度まで近いときだけで、乱択の比較では一度も起きていません）。",
        "図の propose は近傍（±1〜±reach）から一様に 1 つ選ぶものです。C++ では任意の propose(state, rng) を渡します。"],
    }),
    mode("tabu_search", "annealing", G2, doc("tabu_search"), "tabu_search", {
      title: "tabu search", keywords: "tabu search タブー 禁止 tenure aspiration 局所最適 脱出",
      fields: [SCORES, START, REACH, str("tenure", "tenure（禁止する走査の数）", "0〜10。0 なら禁止しない。"), str("iterations", "反復の上限 max_iterations", "0〜50"), GOAL],
      stageNote: "訪れた状態を tenure 回の走査の間 tabu にする。悪化しても、許される近傍で最良の候補へ移る",
      resultLabels: SA_RESULT,
      examples: [{name: "C++ の使用例（0 と 1 を行き来、tenure 1）", input: {scores: "0 1", start: "0", reach: "1", tenure: "1", iterations: "3", goal: "minimize"}},
        {name: "局所最適から抜け出す", input: {scores: LAND, start: "0", reach: "1", tenure: "3", iterations: "12", goal: "minimize"}},
        {name: "aspiration（tabu でも最良を更新するなら許す）", input: {scores: "3 1 2 0 4", start: "1", reach: "2", tenure: "4", iterations: "6", goal: "minimize"}},
        {name: "移れる近傍がなくなる（exhausted）", input: {scores: "2 1 3", start: "0", reach: "1", tenure: "5", iterations: "10", goal: "minimize"}},
        {name: "tenure 0（禁止なし＝往復する）", input: {scores: LAND, start: "0", reach: "1", tenure: "0", iterations: "6", goal: "minimize"}}],
      points: ["tabu search は毎回、tabu でない近傍のうち最良の候補へ移ります（悪化しても移る）。移った状態の key を tenure 回の走査の間 tabu にして、すぐ戻るのを防ぎます。",
        "tabu の候補でも、全体の最良を更新するなら許します（aspiration）。許される候補が 1 つもなければ exhausted で終わります。",
        "期限切れの key は、期限の順に並べたキューで消します。key は状態の要約（ここでは位置そのもの）で、同じ key の状態はまとめて禁止されます。"],
      omissions: ["C++ の key_of・hash・equal は任意です。図は位置を key にします。"],
    }),
    mode("tsp_neighborhood", "basics", G2, docE("tsp_neighborhood"), "tsp_neighborhood", {
      title: "TSP の近傍 2-opt / Or-opt（差分と適用）", keywords: "tsp 巡回セールスマン 2-opt or-opt 近傍 差分 反転 巡回路",
      fields: [POINTS, TOUR, lines("ops", "操作（1 行に 1 つ）", "2opt first last（位置 [first, last) を反転）・oropt first count after（ブロックを after の後ろへ）。12 行まで。")],
      stageNote: "2-opt は区間の反転で 2 辺を付け替える。差分は外す 2 辺と足す 2 辺だけで O(1)",
      resultLabels: {cost: "巡回路の長さ", tour: "巡回路"},
      examples: [{name: "C++ の使用例に近い形（2-opt [1, 3)）", input: {points: LN("0 0;8 0;4 3;4 -3"), tour: "0 1 2 3", ops: LN("2opt 1 3;2opt 1 3")}},
        {name: "交差をほどく 2-opt", input: {points: LN("0 0;4 0;4 4;0 4"), tour: "0 2 1 3", ops: LN("2opt 1 3")}},
        {name: "Or-opt（ブロックを移す）", input: {points: LN(TSP_PTS), tour: "0 1 2 3 4 5", ops: LN("oropt 4 1 2;oropt 0 2 4")}},
        {name: "全体の反転は差分 0", input: {points: LN(TSP_PTS), tour: "0 1 2 3 4 5", ops: LN("2opt 0 6")}},
        {name: "区間が逆向き（out_of_range）", input: {points: LN(TSP_PTS), tour: "0 1 2 3 4 5", ops: LN("2opt 4 2")}}],
      points: ["2-opt [l, r) は巡回路の位置 l〜r − 1 を反転します。変わる辺は (tour[l−1], tour[l]) と (tour[r−1], tour[r]) の 2 本だけなので、差分は 4 回の距離で求まります。",
        "Or-opt は長さ count のブロックを after の後ろへ移します。外す 3 辺と足す 3 辺の差分で O(1)、適用はブロックの回転です。",
        "差分を先に計算し、良ければ適用、だめなら適用しない（または undo で戻す）ことで、焼きなましの 1 回を O(1)〜O(n) にできます。"],
      omissions: ["C++ の距離は任意の関数です。図は座標のユークリッド距離を四捨五入した整数にします。"],
    }),
    mode("incremental_score", "annealing", G2, doc("incremental_score"), "incremental_score", {
      title: "差分評価の焼きなまし simulated_annealing_delta / try_scored_move", keywords: "incremental score 差分 評価 apply undo 焼きなまし delta 2-opt",
      fields: [POINTS, TOUR, SEED, str("iterations", "反復回数 max_iterations", "0〜60"), T0, T1, COOLING],
      stageNote: "評価は最初の 1 回だけ。以降は手（2-opt）の差分で評価値を更新し、採用しなければ undo で戻す",
      resultLabels: {best_score: "best_score", current_score: "current_score", iterations: "iterations", evaluations: "evaluations", accepted: "accepted", best_tour: "best_state"},
      examples: [{name: "6 都市の 2-opt 焼きなまし", input: dsa({})},
        {name: "交差を含む 4 都市", input: dsa({points: LN("0 0;4 0;4 4;0 4"), tour: "0 2 1 3", iterations: "10"})},
        {name: "低温（悪化をほとんど採用しない）", input: dsa({start_temperature: "0.1", end_temperature: "0.01"})},
        {name: "反復 0（初期の評価だけ）", input: dsa({iterations: "0"})},
        {name: "終了温度が負（invalid_argument）", input: dsa({end_temperature: "-1"})}],
      points: ["simulated_annealing_delta は状態を 1 つだけ持ち、propose は手（Move）だけを返します。評価値は delta(state, move) を足して求め、全体の評価は最初の 1 回だけです。",
        "try_scored_move は apply してから採否を決め、採用しなければ undo します（例外でも undo）。apply は強い例外保証、undo は例外を投げないことが条件です。",
        "最良の状態は、最良を更新したときだけコピーします。evaluations は初期評価 + 差分評価の回数です。"],
      omissions: ["C++ の温度と exp は long double です。図は double で計算します。図の手は「a, b を一様に選び、位置 [min, max + 1) を反転する 2-opt」です。"],
    }),
    mode("fast_annealing_acceptance", "annealing", G2, docE("fast_annealing_acceptance"), "fast_annealing_acceptance", {
      title: "表引きの採択判定 FastAnnealingAcceptance", keywords: "fast annealing acceptance 採択 表 log テーブル 高速化 exp 量子化",
      fields: [str("bits", "表の大きさ bits（2^bits 個）", "1〜12（C++ は 1〜24。範囲外は invalid_argument）"), POINTS, TOUR, SEED, str("iterations", "反復回数", "0〜60"), T0, T1, COOLING],
      stageNote: "U < exp(−Δ/T) ⇔ Δ < T · (−log U)。−log U を中点で量子化した表にして、乱数の上位ビットで引く",
      resultLabels: {best_score: "best_score", current_score: "current_score", iterations: "iterations", evaluations: "evaluations", accepted: "accepted", best_tour: "best_state"},
      examples: [{name: "C++ の使用例と同じ表（bits 4）で焼きなまし", input: dsa({bits: "4"})},
        {name: "bits 12（既定）", input: dsa({bits: "12"})},
        {name: "bits 1（閾値 2 個だけ）", input: dsa({bits: "1"})},
        {name: "bits 0（invalid_argument）", input: dsa({bits: "0"})}],
      points: ["U < exp(−Δ / T) は −log U > Δ / T、つまり Δ < T · (−log U) と同じです。−log U を 2^bits 個の区間の中点 −log((i + 0.5) / 2^bits) の表にします。",
        "乱数の上位 bits ビットを番号 i にして表を引くので、exp も log も呼びません。採択の確率の誤差は 1 / 2^(bits+1) 以下です。",
        "simulated_annealing_delta_acceptance に渡すと、差分評価の焼きなましの採否がこの表になります。悪化しない手は表を引かずに採用します。"],
      omissions: ["C++ の表は long double です。図は double で計算します。"],
    }),
    mode("temperature_control", "annealing", G2, doc("temperature_control"), "temperature_control", {
      title: "温度の調整 calibrate_annealing_temperature / AcceptanceTemperatureController", keywords: "temperature 温度 較正 calibrate 採択率 制御 controller 開始温度",
      fields: [choice("method", "関数", [["calibrate", "calibrate_annealing_temperature(losses, target)"], ["controller", "AcceptanceTemperatureController"]]),
        str("losses", "悪化幅の標本（calibrate。空白区切り）", "12 個まで。正の数（10^−6〜10^12）。"), str("target", "目標の採択率 target", "(0, 1)"),
        str("temperature", "初めの温度（controller）", "下限〜上限"), str("gain", "gain（controller）", "0 以上"),
        str("minimum", "温度の下限（controller）", "正の数"), str("maximum", "温度の上限（controller）", "下限以上"),
        lines("ops", "操作（controller。1 行に 1 つ）", "observe 悪化(0/1) 採用(0/1)・update。16 行まで。")],
      stageNote: "平均採択率 = 平均 exp(−悪化幅 / T) は T について単調。log T の二分探索で目標の採択率になる T を探す",
      resultLabels: {temperature: "温度"},
      examples: [{name: "C++ の使用例（悪化幅 2 2 2、目標 0.5）", input: temp({losses: "2 2 2"})},
        {name: "ばらばらの悪化幅", input: temp({})},
        {name: "controller：採択が少ないと温度を上げる", input: temp({method: "controller", ops: LN("observe 1 0;observe 1 0;observe 1 1;observe 0 0;update;observe 1 1;observe 1 1;update")})},
        {name: "controller：上限で止まる", input: temp({method: "controller", temperature: "900", gain: "5", ops: LN("observe 1 0;update;observe 1 0;update")})},
        {name: "目標 1（invalid_argument）", input: temp({target: "1"})}],
      points: ["calibrate は悪化幅の標本から「平均の採択率が target になる温度」を求めます。平均 exp(−Δ / T) は T について単調に増えるので、log T の上で 160 回二分探索します。",
        "controller は悪化する候補の採否を数え、update で log T に gain × (目標 − 実際の採択率) を足します（範囲に収める）。採択が少なすぎれば温度を上げます。",
        "どちらも焼きなましの開始温度の目安や、時間で冷やす代わりに採択率を一定に保つのに使えます。"],
      omissions: ["C++ は long double で計算します。図の値は double で、末尾の桁が違うことがあります（相対誤差 10^−12 以下）。"],
    }),
    mode("neighborhood_manager", "annealing", G2, doc("neighborhood_manager"), "neighborhood_manager", {
      title: "近傍の重み付き選択 NeighborhoodManager / managed_simulated_annealing", keywords: "neighborhood manager 近傍 重み 選択 適応 adaptive 焼きなまし 統計",
      fields: [choice("method", "関数", [["manager", "NeighborhoodManager の操作"], ["managed", "managed_simulated_annealing（近傍を選ぶ焼きなまし）"]]),
        str("weights", "近傍の重み（空白区切り）", "8 個まで。0 以上の数（0 の近傍は選ばれない）。"), SEED,
        lines("ops", "操作（manager。1 行に 1 つ）", "select・observe id 採用 改善・adapt prior floor・set id w。16 行まで。"),
        SCORES, START, str("moves", "近傍 i の移動幅（managed。重みと同じ個数）", "1〜24。近傍 i は ±移動幅の位置へ動く。"),
        str("iterations", "反復回数（managed）", "0〜60"), T0, T1, COOLING, GOAL],
      stageNote: "重みを完全二分木の和に持ち、乱数 × 合計 を左の子の和と比べながら下りて O(log k) で近傍を選ぶ",
      resultLabels: {...SA_RESULT, results: "結果", statistics: "近傍ごとの 試行,採用,改善"},
      examples: [{name: "C++ の使用例（重み 0 1 なら必ず 1）", input: nbr({weights: "0 1", seed: "1", ops: LN("select")})},
        {name: "選択・記録・重みの適応", input: nbr({})},
        {name: "managed：3 種類の幅の近傍で焼きなまし", input: nbr({method: "managed"})},
        {name: "全部の重みが 0（domain_error）", input: nbr({weights: "0 0", ops: LN("select")})},
        {name: "改善したのに採用しない記録（invalid_argument）", input: nbr({ops: LN("observe 0 0 1")})}],
      points: ["NeighborhoodManager は近傍の重みを完全二分木の和に持ちます。select は U × 合計 を、左の子の和と比べながら根から下りて選ぶので O(log k)、set_weight も O(log k) です。",
        "observe で近傍ごとに試行・採用・改善の回数を数え、adapt_weights で重みを (改善/2 + prior/2) / (試行/2 + prior)（下限 floor）にします。うまくいく近傍ほど選ばれやすくなります。",
        "managed_simulated_annealing は毎回 select で近傍を選び、propose(state, id, rng) で候補を作り、焼きなましの採否を observe へ記録します。重みの更新は呼ぶ側が adapt_weights で行います。"],
      omissions: ["C++ の重みと和は long double です。図は double で計算します（選ぶ近傍が変わるのは乱数が境界に 10^−16 程度まで近いときだけ）。"],
    }),

    // ================================ 多点スタート・パラメータ調整 ================================
    mode("multi_start_sa", "annealing", G3, doc("multi_start_sa"), "multi_start_sa", {
      title: "多点スタートの焼きなまし multi_start_sa", keywords: "multi start 多点スタート 焼きなまし seed 独立 run 再現",
      fields: [SCORES, REACH, str("starts", "run の数 starts", "1〜6。0 は invalid_argument。"), SEED, str("iterations", "1 run の反復回数", "0〜30"), T0, T1, COOLING, GOAL],
      stageNote: "Random(seed) から run ごとの seed を作り、run ごとに初期解と焼きなましを独立に行って最良の run を選ぶ",
      resultLabels: {best_run_index: "best_run_index", best_state: "best_run().best_state", best_score: "best_run().best_score"},
      examples: [{name: "4 run（初期位置は run ごとに乱数）", input: multiSeq({})},
        {name: "C++ の使用例の形（3 run、反復 0）", input: multiSeq({starts: "3", seed: "1", iterations: "0"})},
        {name: "1 run（ふつうの焼きなまし）", input: multiSeq({starts: "1"})},
        {name: "最大化", input: multiSeq({goal: "maximize"})},
        {name: "run 0 個（invalid_argument）", input: multiSeq({starts: "0"})}],
      points: ["multi_start_sa は Random(seed) から run ごとの seed を順に作り、run ごとに Random(その seed) で factory(run, rng) の初期解と焼きなましを行います。",
        "run どうしは乱数を共有しないので、run の数を変えても前の run の結果は変わりません。最良の run は best_score で比べ、同じなら番号の小さい run です。",
        "局所最適が多い問題では、1 回を長くするより、短い焼きなましを何回もする方が良いことがあります。"],
      omissions: ["図の factory は rng.uniform(位置の数) で初期位置を選びます。C++ の使用例は factory が run の番号をそのまま返します。"],
    }),
    mode("parallel_search", "annealing", G3, docE("parallel_search"), "parallel_search", {
      title: "並列の多点スタート parallel_multi_start / parallel_multi_start_sa", keywords: "parallel 並列 多点スタート thread スレッド seed 再現 worker",
      fields: [SCORES, REACH, str("starts", "run の数", "1〜6"), str("workers", "worker（スレッド）の数", "1〜8。0 は invalid_argument。"), SEED,
        str("iterations", "1 run の反復回数", "0〜30"), T0, T1, COOLING, GOAL],
      stageNote: "run ごとの seed を先に全部決めてから worker に配るので、どの順に実行しても結果は同じ",
      resultLabels: {best_run_index: "best_run_index", best_state: "best_run().best_state", best_score: "best_run().best_score", completed: "completed"},
      examples: [{name: "4 run を 2 worker で", input: multi({})},
        {name: "worker を増やしても結果は同じ", input: multi({workers: "8"})},
        {name: "6 run・最大化", input: multi({starts: "6", goal: "maximize", seed: "42"})},
        {name: "worker 0（invalid_argument）", input: multi({workers: "0"})}],
      points: ["parallel_multi_start は Random(seed) で run ごとの seed を先に全部作り、worker がまだ始めていない run を 1 つずつ取って実行します。結果は run の番号の位置に入るので、実行の順に依存しません。",
        "どこかの run が例外を投げると cancel を立て、全部の worker を join してから例外を投げ直します。stop が真になると、まだ始めていない run は実行しません。",
        "最良の run は完了した run の中から best_score で選び、同じなら番号の小さい run です。parallel_multi_start_sa は各 run が焼きなましをする版です。"],
      omissions: ["図は run を番号の順に 1 つずつ示します（実際は worker が並列に実行します。結果は同じです）。stop による中断は扱いません。"],
    }),
    mode("multi_armed_bandit", "annealing", G3, doc("multi_armed_bandit"), "multi_armed_bandit", {
      title: "多腕バンディット MultiArmedBandit（UCB1 / ε-greedy）", keywords: "multi armed bandit バンディット ucb1 epsilon greedy 探索 活用 報酬",
      fields: [str("probabilities", "腕ごとの当たりの確率（図の報酬。空白区切り）", "6 本まで。0〜1。"),
        choice("policy", "方策", [["ucb1", "select_ucb1()"], ["epsilon", "select_epsilon_greedy(rng, ε)"]]),
        str("exploration", "探索係数 c（UCB1）", "0 以上。C++ の既定は √2 = 1.4142135623730950488"), str("epsilon", "ε（ε-greedy）", "0〜1"), SEED, str("rounds", "回数", "0〜40")],
      stageNote: "UCB1 = 平均 + c √(log 総回数 / 回数)。よく引いた腕ほど上乗せが小さくなり、まだ分からない腕も試す",
      resultLabels: {arms: "選んだ腕", pulls: "pulls()", means: "means()"},
      examples: [{name: "C++ の使用例（2 本、1 回目は報酬 1）", input: bandit({probabilities: "1 0", rounds: "2"})},
        {name: "UCB1（3 本）", input: bandit({})},
        {name: "ε-greedy", input: bandit({policy: "epsilon", epsilon: "0.2"})},
        {name: "c = 0（平均だけで選ぶ）", input: bandit({exploration: "0", rounds: "12"})},
        {name: "ε が 1 より大きい（invalid_argument）", input: bandit({policy: "epsilon", epsilon: "1.5"})}],
      points: ["どちらの方策も、まだ引いていない腕があればそれを先に引きます。update(arm, reward) は回数を足し、平均を mean += (reward − mean) / 回数 で更新します（報酬は [0, 1]）。",
        "UCB1 は 平均 + c √(log 総回数 / 回数) が最大の腕を選びます（同点は番号の小さい腕）。c > 1 のときは全体を c で割った 平均 / c + √(…) で比べます（順位は同じ）。",
        "ε-greedy は確率 ε で一様に、残りは平均が最大の腕を選びます。焼きなましの近傍やパラメータの候補を腕にして、うまくいくものを多く試すのに使えます。"],
      omissions: ["図の報酬は「乱数 < 当たりの確率 なら 1」で、方策と同じ Random から引きます。",
        "C++ の平均と UCB1 は long double です。図は long double の丸めを有理数で再現し、log は x86-64 の glibc（logl）の値に合わせています。ほかの環境では、同じ値に近い腕の選び方が変わることがあります。"],
    }),
    mode("parameter_tuning", "annealing", G3, doc("parameter_tuning"), "parameter_tuning", {
      title: "パラメータ調整 parameter_grid / tune_parameters", keywords: "parameter tuning パラメータ 調整 グリッド grid search seed 平均 温度",
      fields: [lines("axes", "候補（1 行目：開始温度の候補、2 行目：終了温度の候補）", "各行 3 個まで。正の数。"),
        str("seeds", "seed の列（空白区切り）", "4 個まで。全部の設定で同じ列を使う。"), SCORES, START, REACH, str("iterations", "焼きなましの反復回数", "0〜30"), COOLING, GOAL],
      stageNote: "設定の直積を作り、全部の設定を同じ seed の列で評価して平均を比べる（乱数の運の差を消す）",
      resultLabels: {best_index: "best_index", best_config: "最良の設定（開始温度 → 終了温度）", best_mean: "その平均"},
      examples: [{name: "開始温度 3 通り × 終了温度 2 通り", input: tune({})},
        {name: "最大化", input: tune({goal: "maximize"})},
        {name: "seed 1 個（運に左右される）", input: tune({seeds: "7"})},
        {name: "seed なし（invalid_argument）", input: tune({seeds: ""})}],
      points: ["parameter_grid(axes) は各軸の候補の直積を、前の軸を外側にして並べます。どれかの軸が空なら空の格子です。",
        "tune_parameters は全部の設定を同じ seed の列で評価し、平均（mean += (値 − mean) / k）が最も良い設定を選びます（同じなら先の設定）。同じ seed を使うので、設定の差だけを比べられます。",
        "評価の関数は自由です。ここでは焼きなましの最良値を、開始温度と終了温度の組ごとに比べます。"],
      omissions: ["C++ の Config と評価の関数は任意です。図は「開始温度・終了温度の 2 軸、評価は焼きなましの最良値」に固定しています。平均は long double の丸めを再現します。"],
    }),

    // ================================ ビームサーチ ================================
    mode("beam_search", "beam", G4, doc("beam_search"), "beam_search", {
      title: "ビームサーチ beam_search", keywords: "beam search ビームサーチ 幅 深さ 候補 枝刈り frontier",
      fields: [...TOY_FIELDS, str("width", "幅 width", "1〜4。0 は invalid_argument。"), str("depth", "深さの上限 max_depth", "0〜6")],
      stageNote: "各深さで、ビームの全状態を展開し、子を評価値の順に安定ソートして上位 width 個だけを残す",
      resultLabels: {best_state: "best().state", best_score: "best().score", frontier: "frontier", depth: "depth", evaluations: "evaluations", termination: "termination"},
      examples: [{name: "幅 3・深さ 4（target 5、手 −1 と +2）", input: toy({})},
        {name: "幅 1（貪欲法と同じ）", input: toy({width: "1"})},
        {name: "同じ値が重複して残る", input: toy({moves: "1 1 2", width: "4", depth: "2", target: "3"})},
        {name: "手がない（exhausted）", input: toy({moves: "", depth: "3"})},
        {name: "幅 0（invalid_argument）", input: toy({width: "0"})}],
      points: ["ビームサーチは深さごとに、今のビームの状態を全部展開し、子を評価値の順に並べて上位 width 個だけを次のビームにします。幅を広げるほど網羅に近づきます。",
        "並べ替えは安定ソートなので、同点の子は親の順・手の順のままです。同じ状態が何度出ても別々に残します（重複をまとめるのは beam_search_unique）。",
        "子が 1 つもなければ exhausted、max_depth まで進めば depth_limit です。結果は最後の深さの frontier で、途中の深さのもっと良い状態は返しません。"],
      omissions: ["C++ の状態と展開は任意です。図は「整数に手を足す、評価値は (v − target)²」の問題です。C++ の使用例（ナップサック）はこの形にできないので、例に入れていません。"],
    }),
    mode("beam_search_unique", "beam", G4, doc("beam_search_unique"), "beam_search_unique", {
      title: "重複を除くビームサーチ beam_search_unique", keywords: "beam search unique 重複 除去 key ハッシュ ビームサーチ 統合",
      fields: [...TOY_FIELDS, str("width", "幅 width", "1〜4。0 は invalid_argument。"), str("depth", "深さの上限 max_depth", "0〜6")],
      stageNote: "子を評価値の順に並べ、同じ key（ここでは値）の 2 個目以降を消しながら上位 width 個を残す",
      resultLabels: {best_state: "best().state", best_score: "best().score", frontier: "frontier", depth: "depth", evaluations: "evaluations", termination: "termination"},
      examples: [{name: "C++ の使用例（子 1 1 2 3、幅 3、深さ 1）", input: toy({moves: "1 1 2 3", target: "-10", width: "3", depth: "1"})},
        {name: "重複が多い手（+1 と +2 の組み合わせ）", input: toy({moves: "1 2", target: "8", width: "3", depth: "4"})},
        {name: "beam_search と比べる（同じ入力）", input: toy({moves: "1 1 2", width: "4", depth: "2", target: "3"})},
        {name: "幅 0（invalid_argument）", input: toy({width: "0"})}],
      points: ["beam_search_unique は並べ替えた子を先頭から見て、まだ出ていない key の子だけを残し、width 個になったら止めます。各 key で評価値が最良（同点なら先）の子が残ります。",
        "同じ状態が何度も残ると、ビームの幅が実質的に狭くなります。重複を除くと、同じ幅でもより多様な状態を残せます。",
        "key は状態の要約で、Zobrist hash などを使います。異なる状態が同じ key になると、片方が消えます。"],
      omissions: ["C++ の key_of・hash・equal は任意です。図は値そのものを key にします。"],
    }),
    mode("delta_beam_search", "beam", G4, docE("delta_beam_search"), "delta_beam_search", {
      title: "差分のビームサーチ delta_beam_search", keywords: "delta beam search 差分 ビームサーチ apply undo 木 dfs 状態 共有",
      fields: [...TOY_FIELDS, str("width", "幅 width", "1〜4。0 は invalid_argument。"), str("depth", "深さの上限 max_depth", "0〜6")],
      stageNote: "状態は 1 つだけ。ノードには親・手・評価値だけを保存し、深さ優先で apply・undo しながらビームの状態を作る",
      resultLabels: {best_state: "best_state", best_score: "best_score", moves: "moves", depth: "depth", evaluations: "evaluations", stored_nodes: "stored_nodes", termination: "termination"},
      examples: [{name: "C++ の使用例（target 5、手 −1 と +2、幅 3・深さ 4）", input: toy({})},
        {name: "幅 1", input: toy({width: "1", depth: "5"})},
        {name: "最大化", input: toy({goal: "maximize", depth: "3"})},
        {name: "手がない（exhausted）", input: toy({moves: "", depth: "3"})},
        {name: "幅 0（invalid_argument）", input: toy({width: "0"})}],
      points: ["delta_beam_search はビームの状態をコピーして持たず、ノードに「親・手・評価値」だけを保存します。状態は呼び出し側の 1 つを、手の apply・undo で行き来させます。",
        "各深さで、根からビームのノードの祖先だけを深さ優先でたどります。共通の手順は 1 回の apply で済み、ビームのノードでは各手を apply → 評価値 = 親 + delta → undo します。",
        "候補は評価値の順（同点はビームの順・手の順）に並べ、上位 width 個をノードにします。最後に最良のノードの手順を apply して best_state を作り、状態は元に戻します。"],
      omissions: ["C++ の状態と手は任意です。図は「整数に手を足す、評価値は (v − target)²」の問題で、delta は (v + m − target)² − (v − target)² です。"],
    }),
    mode("chokudai_search", "beam", G4, docE("chokudai_search"), "chokudai_search", {
      title: "chokudai search", legend: LEGEND_CHOKUDAI, keywords: "chokudai search ビーム 優先度付きキュー 深さ 周回 anytime",
      fields: [...TOY_FIELDS, str("depth", "深さの上限 max_depth", "0〜6"), str("expansions_per_depth", "1 周で深さごとに展開する数", "1〜3。0 は invalid_argument。"),
        str("max_expansions", "展開の上限 max_expansions", "0〜20"), str("max_nodes", "評価の上限 max_nodes", "1〜60。0 は invalid_argument。")],
      stageNote: "深さごとの優先度付きキューを残したまま、浅い方から各キューの良い状態を少しずつ展開する周回を繰り返す",
      resultLabels: {best_state: "best().state", best_score: "best().score", deepest: "deepest", expansions: "expansions", evaluations: "evaluations", queued: "queued", termination: "termination", reached_target: "reached_target()"},
      examples: [{name: "C++ の使用例（展開の上限を 12 に縮めたもの）", input: cho({})},
        {name: "1 周で 2 個ずつ展開", input: cho({expansions_per_depth: "2", max_expansions: "20"})},
        {name: "評価の上限で止まる（node_limit）", input: cho({max_nodes: "9"})},
        {name: "キューが空になる（exhausted）", input: cho({moves: "1", depth: "3", max_expansions: "20"})},
        {name: "展開数 0（invalid_argument）", input: cho({expansions_per_depth: "0"})}],
      points: ["chokudai search は深さごとに優先度付きキューを持ちます。1 周では深さ 0 から順に、各キューの良い状態（同点は先に入れた方）を expansions_per_depth 個ずつ取り出して展開し、子を 1 つ深いキューへ入れます。",
        "キューは周回をまたいで残るので、1 周目で見送った状態も後の周で展開されます。ビームサーチの幅を、時間（周回の数）に合わせて後から広げていくような動きです。",
        "展開の上限・評価の上限・全部のキューが空、のどれかで止まり、いちばん深く届いた深さの最良が best() です。"],
      omissions: ["C++ の状態と展開は任意です。図は「整数に手を足す、評価値は (v − target)²」の問題です。"],
    }),
  ];
  Viewer.start({folder: "heuristic_search", category: "heuristic_search", categoryName: "探索・ヒューリスティック", groupId: "optimization", groupName: "DP・最適化・探索", defaultMode: "simulated_annealing", modes});
})();
