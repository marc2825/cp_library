/* ゲーム理論（game_theory）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * Nim・Misère Nim・Grundy 数・DAG ゲーム・周期的な Grundy 数列・閉路のあるゲームの 6 件は impartial_model.js（GTImpartial）、
 * nim 積・nimber の 2 件は nimber_model.js（GTNimber）、partizan game と Q(ω) の 2 件は partizan_model.js（GTPartizan。有理数は
 * ../computational_geometry/kernel.js）。どのモデルも C++ ヘッダとの乱択の突き合わせで、値と例外の種類が一致することを確かめている。
 */
/* global Viewer, Figures, GTImpartial, GTNimber, GTPartizan */
(function () {
  "use strict";
  // 旧ページの #モード（misere・dag）を新しい名前へ
  const OLD = {misere: "misere_nim", dag: "dag_game"};
  const oldId = location.hash.slice(1).split("&")[0];
  if (OLD[oldId]) history.replaceState(null, "", `#${OLD[oldId]}`);

  const F = Figures;
  const range = n => Array.from({length: n}, (_, i) => i);
  const code = name => `../../game_theory/${name}.hpp`;
  const doc = name => `../../docs/game_theory/${name}.md`;

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "局面がありません。"); continue; }
        const oldSub = old && old.graph && old.graph.n === g.n && old.graph.sub ? old.graph.sub : null;
        const classes = range(g.n).map(v => [g.classes && g.classes[v], oldSub && g.sub && String(oldSub[v]) !== String(g.sub[v]) ? "changed" : ""].filter(Boolean).join(" "));
        F.graph(target, {n: g.n, edges: g.edges, undirected: !g.directed, circle: !!g.directed && !g.columns, columns: g.columns, labels: g.labels || range(g.n).map(String),
          sublabels: g.sub, topLabels: g.top, activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: classes}, null, {title: panel.title});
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
  const LEGEND = [["now", "この手順で注目する局面・山・辺"], ["changed", "決まった値・新しく作ったノード"]];
  const MODELS = {impartial: () => GTImpartial, nimber: () => GTNimber, partizan: () => GTPartizan};
  const mode = (id, model, menuGroup, docPath, source, def) => ({legend: LEGEND, ...def, id, menuGroup, doc: docPath, source: code(source),
    run: input => MODELS[model]().run(id, input), draw: drawPanels});
  const str = (key, label, hint) => ({key, label, type: "string", hint});
  const lines = (key, label, hint) => ({key, label, type: "lines", hint});
  const choice = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  // 例の値を、欄から読み直したときと同じ形にする（lines は 1 語の行だけなら文字列の配列）
  const LN = text => { const rows = text ? text.split(";").map(r => r.trim().split(/\s+/)) : []; return rows.every(r => r.length === 1) ? rows.map(r => r[0]) : rows; };

  const G1 = "Nim と Grundy 数", G2 = "閉路のあるゲーム・partizan game", G3 = "nimber（nim 積）";
  const MOVES_HINT = "1 行に 1 局面（行の番号が局面の番号）。その局面から 1 手で移れる局面を空白区切りで、移動先がなければ -。10 局面・40 辺まで。";
  const PILES = str("piles", "山の石数（空白区切り）", "12 個まで。0〜2^64 − 1。");

  const modes = [
    // ================================ Nim と Grundy 数 ================================
    mode("nim", "impartial", G1, doc("nim"), "nim", {
      title: "Nim nim_sum / nim_winning / nim_winning_move", keywords: "nim ニム xor 必勝 勝ち手 grundy 通常ルール nim sum",
      fields: [PILES],
      stageNote: "山の XOR が 0 でなければ手番側の勝ち。山 ⊕ XOR < 山 になる山を、山 ⊕ XOR 個に減らして XOR を 0 にする",
      resultLabels: {nim_sum: "nim_sum", nim_winning: "nim_winning", nim_winning_move: "nim_winning_move"},
      examples: [{name: "C++ の使用例（3 4 5）", input: {piles: "3 4 5"}},
        {name: "XOR が 0（手番側の負け）", input: {piles: "3 5 6"}},
        {name: "山がない（空の局面は負け）", input: {piles: ""}},
        {name: "64 ビットの山", input: {piles: "18446744073709551615 9223372036854775808 1"}},
        {name: "負の山（invalid_argument）", input: {piles: "4 -2"}}],
      points: ["通常ルール（最後の石を取った側が勝ち）の Nim は、山の石数の XOR（nim sum）が 0 でなければ手番側の勝ちです（Bouton の定理）。",
        "XOR = s ≠ 0 なら、s の最上位ビットが 1 の山 x では x ⊕ s < x なので、その山を x ⊕ s 個に減らすと XOR が 0 になります。C++ は番号の小さい山から探します。",
        "XOR = 0 の局面からはどの手も XOR を 0 でなくするので、相手はまた 0 に戻せます。石数は uint64 の全域で扱えます。"],
      omissions: ["C++ の Int は 64 ビット以下の整数型（bool 以外）です。図は unsigned long long として読み、負の値は Int が符号付きのときの invalid_argument として示します。"],
    }),
    mode("misere_nim", "impartial", G1, doc("misere_nim"), "misere_nim", {
      title: "Misère Nim misere_nim_winning / misere_nim_winning_move", keywords: "misere nim ミゼール 最後を取ると負け 逆形 nim xor",
      fields: [PILES],
      stageNote: "2 個以上の山が 2 つ以上あるうちは通常の Nim と同じ。1 つになったら 1 個の山を奇数個だけ相手に残す",
      resultLabels: {misere_nim_winning: "misere_nim_winning", misere_nim_winning_move: "misere_nim_winning_move"},
      examples: [{name: "C++ の使用例（1 1 5）", input: {piles: "1 1 5"}},
        {name: "山がない（合法手なし・手番側の勝ち）", input: {piles: ""}},
        {name: "1 個の山が奇数個（負け）", input: {piles: "1 1 1"}},
        {name: "1 個の山が偶数個と空の山", input: {piles: "1 0 1"}},
        {name: "大きい山が 2 つ以上（通常の Nim と同じ手）", input: {piles: "2 4 1"}},
        {name: "大きい山が 2 つ以上で XOR が 0（負け）", input: {piles: "3 5 6"}}],
      points: ["最後の石を取った側が負け（misère）です。2 個以上の山が 1 つもなければ、1 個の山の数が偶数のときだけ手番側の勝ちです（相手が最後の 1 個を取る）。",
        "2 個以上の山がちょうど 1 つなら必ず勝ちで、その山を 0 か 1 個にして、1 個の山を奇数個だけ相手に残します。",
        "2 個以上の山が 2 つ以上なら、通常の Nim と同じ XOR の戦略で勝ち負けも手も決まります。石がない局面は合法手がなく、決まりにより手番側の勝ちです。"],
      omissions: ["C++ の Int は 64 ビット以下の整数型（bool 以外）です。図は unsigned long long として読み、負の値は Int が符号付きのときの invalid_argument として示します。"],
    }),
    mode("grundy", "impartial", G1, doc("grundy"), "grundy", {
      title: "Grundy 数 calculate_grundy / grundy_mex", keywords: "grundy グランディ mex nimber sprague grundy dag トポロジカル 公平ゲーム",
      fields: [choice("method", "関数", [["calculate_grundy", "calculate_grundy(moves)：全局面の Grundy 数"], ["grundy_mex", "grundy_mex(values)：mex だけ"]]),
        lines("moves", "移動先（calculate_grundy）", MOVES_HINT), str("values", "値の列（grundy_mex。空白区切り）", "16 個まで。int の範囲。")],
      stageNote: "トポロジカル順の後ろから、移動先の Grundy 数の mex を求める",
      resultLabels: {values: "values", topological_order: "topological_order", grundy_mex: "grundy_mex"},
      examples: [{name: "C++ の使用例（4 局面）", input: {method: "calculate_grundy", moves: LN("-;0;0 1;1 2"), values: ""}},
        {name: "grundy_mex の使用例（大きな値は読み飛ばす）", input: {method: "grundy_mex", moves: [], values: "0 2 2 1000000000"}},
        {name: "到達しない成分もある", input: {method: "calculate_grundy", moves: LN("1 2;2;-;4;-"), values: ""}},
        {name: "閉路がある（invalid_argument）", input: {method: "calculate_grundy", moves: LN("1;2;0"), values: ""}},
        {name: "移動先が範囲外（out_of_range）", input: {method: "calculate_grundy", moves: LN("1;5"), values: ""}}],
      points: ["通常ルールの公平な有限ゲームでは、局面 v の Grundy 数 g(v) = mex{g(移動先)}（現れない最小の非負整数）です。g(v) = 0 の局面が手番側の負けです。",
        "C++ は入次数 0 の局面から Kahn 法でトポロジカル順を作り、その後ろ（終局の側）から mex を計算します。O(V + E)。",
        "全成分が DAG でなければいけません。始めの局面から到達しない閉路も invalid_argument です（閉路があるゲームは graph_game）。"],
      omissions: ["C++ は Graph<Cost>（有向）からも計算できます。図は moves（1 局面に 1 行の移動先）だけを使います。"],
    }),
    mode("dag_game", "impartial", G1, doc("dag_game"), "dag_game", {
      title: "DAG ゲーム DAGGame（独立な駒の和）", keywords: "dag game grundy nim sum 駒 独立和 sprague grundy 勝ち手 xor",
      fields: [lines("moves", "移動先", MOVES_HINT), str("tokens", "駒の位置（空白区切り）", "12 個まで。同じ局面に何個置いてもよい。")],
      stageNote: "各駒の Grundy 数の XOR が 0 でなければ勝ち。g ⊕ XOR < g の駒を、その値の局面へ動かす",
      resultLabels: {grundy: "grundy()", nim_sum: "nim_sum", winning: "winning", winning_move: "winning_move"},
      examples: [{name: "C++ の使用例（駒 1 と 2）", input: {moves: LN("-;0;0 1;1 2"), tokens: "1 2"}},
        {name: "同じ局面の駒は打ち消し合う", input: {moves: LN("-;0;0 1;1 2"), tokens: "2 2"}},
        {name: "駒がない（XOR 0）", input: {moves: LN("-;0;0 1;1 2"), tokens: ""}},
        {name: "6 局面・駒 3 つ", input: {moves: LN("-;0;0 1;1 2;0 1 2;3 4"), tokens: "5 4 1"}},
        {name: "駒の位置が範囲外（out_of_range）", input: {moves: LN("-;0"), tokens: "0 3"}}],
      points: ["駒ごとに独立なゲームで、1 手で 1 つの駒だけを動かし、動かせなくなった側が負けです。Sprague–Grundy の定理により、和の Grundy 数は各駒の Grundy 数の XOR です。",
        "XOR = s ≠ 0 なら、g ⊕ s < g の駒があります。mex の定義から g より小さい値の移動先は必ずあるので、値 g ⊕ s の移動先へ動かすと XOR が 0 になります。",
        "Grundy 数は構築のときに calculate_grundy で全部求めます。ほかに grundy(v)・winning(v)・move_to_grundy(v, target) も使えます。"],
      omissions: ["C++ は Graph<Cost>（有向）からも作れます。図は moves（1 局面に 1 行の移動先）だけを使います。"],
    }),
    mode("periodic_grundy", "impartial", G1, doc("periodic_grundy"), "periodic_grundy", {
      title: "周期的な Grundy 数列 subtraction_grundy / detect_grundy_period", keywords: "periodic grundy 周期 引き算ゲーム subtraction game 周期性 z algorithm preperiod",
      fields: [choice("method", "関数", [["subtraction_grundy", "subtraction_grundy(moves, max_terms)：引き算ゲームの周期を証明"], ["detect_grundy_period", "detect_grundy_period(values, …)：観測列の周期の候補"]]),
        str("moves", "引き算の手（subtraction_grundy。空白区切り）", "8 個まで。正の整数。"), str("max_terms", "max_terms（subtraction_grundy）", "1〜200（C++ の既定は 100000）"),
        str("index", "value(index) の index（subtraction_grundy）", "0〜2^64 − 1"),
        str("values", "観測した列（detect_grundy_period。空白区切り）", "48 個まで"), str("min_repetitions", "min_repetitions（detect_grundy_period）", "既定 3。2 未満は invalid_argument。"),
        str("max_period", "max_period（detect_grundy_period）", "空なら上限なし（既定）")],
      stageNote: "g(n) は直前の「最大の手」個の値で決まるので、同じ並びが p ずれて現れれば、その先はずっと周期 p",
      resultLabels: {values: "values", period: "period", value: "value(index)", detect_grundy_period: "detect_grundy_period"},
      examples: [{name: "C++ の使用例（手 1, 3, 4 の周期）", input: {method: "subtraction_grundy", moves: "1 3 4", max_terms: "40", index: "18446744073709551615", values: "", min_repetitions: "3", max_period: ""}},
        {name: "C++ の使用例（観測列の周期の候補）", input: {method: "detect_grundy_period", moves: "", max_terms: "40", index: "0", values: "9 0 1 0 1 0 1", min_repetitions: "3", max_period: ""}},
        {name: "前周期のある引き算ゲーム（手 2, 5, 6）", input: {method: "subtraction_grundy", moves: "2 5 6", max_terms: "60", index: "1000000", values: "", min_repetitions: "3", max_period: ""}},
        {name: "max_terms が短く証明できない（value は out_of_range）", input: {method: "subtraction_grundy", moves: "1 3 4", max_terms: "8", index: "100", values: "", min_repetitions: "3", max_period: ""}},
        {name: "手がない（全部 0）", input: {method: "subtraction_grundy", moves: "", max_terms: "5", index: "7", values: "", min_repetitions: "3", max_period: ""}},
        {name: "min_repetitions が 1（invalid_argument）", input: {method: "detect_grundy_period", moves: "", max_terms: "40", index: "0", values: "0 1 0 1", min_repetitions: "1", max_period: ""}}],
      points: ["引き算ゲームでは石が n 個の局面から手 m ∈ moves（m ≤ n）だけ取れます。g(n) = mex{g(n − m)} を max_terms 個計算します。",
        "g(n) は直前の M 個（M = 最大の手）だけで決まるので、同じ M 個の並びが p ずれて現れれば、その先は周期 p です。逆順の列の Z 配列で z[p] ≥ M の p を探し、始まりが最も早いものを選びます。",
        "detect_grundy_period は観測した列の末尾が min_repetitions 回以上繰り返す周期の候補を返すだけで、その先も周期的という証明ではありません。"],
      omissions: ["図では max_terms を 200 まで、観測列を 48 個までにしています。"],
    }),

    // ================================ 閉路のあるゲーム・partizan game ================================
    mode("graph_game", "impartial", G2, doc("graph_game"), "graph_game", {
      title: "閉路のあるゲーム graph_game（retrograde 解析）", keywords: "graph game 閉路 引き分け draw retrograde 後退解析 remoteness 勝ち 負け",
      fields: [lines("moves", "移動先", MOVES_HINT + " 閉路・自己ループも使えます。")],
      stageNote: "終局（負け）から逆向きに：負けへ動ければ勝ち、移動先が全部勝ちなら負け、残りは引き分け",
      resultLabels: {status: "status", move: "move", remoteness: "remoteness"},
      examples: [{name: "C++ の使用例（自己ループは引き分け）", input: {moves: LN("1;-;2")}},
        {name: "閉路から抜けられる", input: {moves: LN("1;2;0 3;-")}},
        {name: "引き分けと勝ち負けが混ざる", input: {moves: LN("1 2;0;3;-;3 5;4")}},
        {name: "一本道（remoteness が伸びる）", input: {moves: LN("1;2;3;4;-")}},
        {name: "移動先が範囲外（out_of_range）", input: {moves: LN("1;7")}}],
      points: ["終局で手番側が負けの、閉路を許す公平なゲームです。終局を負け（remoteness 0）として待ち行列に入れ、逆辺をたどって勝ち負けを広げます。",
        "負けの局面へ動ける局面は勝ち（remoteness = 移動先 + 1）、移動先が全部勝ちの局面は負け（remoteness = 移動先の最大 + 1）です。どちらにも決まらない局面は引き分け（draw、remoteness −1）です。",
        "move は、勝ちの局面では負けの局面への手、引き分けの局面では引き分けを保つ最初の手、負けの局面では −1 です。O(V + E)。"],
      omissions: [],
    }),
    mode("partizan_game", "partizan", G2, doc("partizan_game"), "partizan_game", {
      title: "partizan game PartizanGameArena（和・負号・比較）", keywords: "partizan game 組合せゲーム理論 conway left right star up 和 比較 fuzzy 超現実数 birthday",
      fields: [lines("calls", "呼び出し（1 行に 1 つ）", "「L の ID… | R の ID…」（make）・integer k・negate a・add a b・subtract a b・compare a b・less_equal a b・outcome a。12 行まで。ID 0 は零ゲーム {|}。"),
        str("max_nodes", "max_nodes", "既定 100000（図ではノードを 500 個まで）"), str("max_birthday", "max_birthday", "既定 128。0〜256。")],
      stageNote: "G ≤ H ⇔ G^L ≥ H となる G^L も、H^R ≤ G となる H^R もない。和は片方の成分だけを動かす",
      resultLabels: {results: "呼び出しの結果", nodes: "arena のノード数"},
      examples: [{name: "C++ の使用例（* と * + *）", input: {calls: LN("0 | 0;compare 1 0;add 1 1;compare 2 0"), max_nodes: "100000", max_birthday: "128"}},
        {name: "↑ = {0 | *} は正で、* とは比べられない", input: {calls: LN("0 | 0;0 | 1;outcome 2;compare 2 1;add 2 2;outcome 5"), max_nodes: "100000", max_birthday: "128"}},
        {name: "整数と 1/2 = {0 | 1}", input: {calls: LN("integer 1;0 | 1;add 2 2;compare 5 1;integer -2;add 7 1;outcome 9"), max_nodes: "100000", max_birthday: "128"}},
        {name: "ID は形ごと（値が等しくても別の ID）", input: {calls: LN("0 | 0;add 1 1;compare 2 0;make |;negate 1"), max_nodes: "100000", max_birthday: "128"}},
        {name: "誕生日の予算を超える（length_error）", input: {calls: LN("integer 2"), max_nodes: "100000", max_birthday: "1"}}],
      points: ["有限の short game G = {G^L | G^R} を ID で持ちます。make は選択肢の集合が同じなら同じ ID を返しますが、値が等しい別の形（* + * と 0 など）は別の ID です（正規形への簡約はしません）。",
        "和 G + H = {G^L + H, G + H^L | G^R + H, G + H^R}、負号 −G = {−G^R | −G^L} を再帰で作り、memo します。比較は G ≤ H を定義どおり再帰で調べます（fuzzy もある部分順序）。",
        "outcome は 0 との比較で、G > 0 なら Left、G < 0 なら Right、G = 0 なら後手、比べられないなら先手の勝ちです。誕生日とノード数の予算を超えると length_error です。"],
      omissions: ["図では arena のノードを 500 個までにしています（C++ の既定の上限は 100000）。図の勝敗の列は、表示のために別に計算しています。"],
    }),
    mode("omega_rational", "partizan", G2, "../../docs/optimization_extensions/omega_rational.md", "omega_rational", {
      title: "Q(ω) OmegaRational（ω を含む超現実数の有理関数）", keywords: "omega rational surreal 超現実数 ω 無限小 infinitesimal 有理関数 standard part 標準部分",
      fields: [choice("operation", "演算", [["normalize", "x を約分するだけ"], ["add", "x + y"], ["subtract", "x − y"], ["multiply", "x · y"], ["divide", "x / y"], ["negate", "−x"], ["compare", "x と y を比べる"]]),
        str("x_numerator", "x の分子（ω の昇冪の係数）", "6 個まで。整数・分数・小数、絶対値 10^6 以下。"), str("x_denominator", "x の分母（ω の昇冪の係数）", "0 の多項式は domain_error"),
        str("y_numerator", "y の分子", "2 項の演算だけ"), str("y_denominator", "y の分母", "")],
      stageNote: "分子・分母を gcd で約分して分母をモニックにする。符号は分子の最高次の係数の符号",
      resultLabels: {compare: "比較（x − y の符号）", value: "値", to_string: "to_string()", sign: "sign()", is_finite: "is_finite()", is_infinitesimal: "is_infinitesimal()", standard_part: "standard_part()", outcome: "outcome()"},
      examples: [{name: "C++ の使用例：(ω² − 1)/(ω − 1) = ω + 1", input: {operation: "compare", x_numerator: "-1 0 1", x_denominator: "-1 1", y_numerator: "1 1", y_denominator: "1"}},
        {name: "C++ の使用例：1/ω > 0", input: {operation: "compare", x_numerator: "1", x_denominator: "0 1", y_numerator: "0", y_denominator: "1"}},
        {name: "C++ の使用例：1 + 1/ω の標準部分", input: {operation: "add", x_numerator: "1", x_denominator: "1", y_numerator: "1", y_denominator: "0 1"}},
        {name: "ω/2 − 3 は無限大", input: {operation: "subtract", x_numerator: "0 1/2", x_denominator: "1", y_numerator: "3", y_denominator: "1"}},
        {name: "0 で割る（domain_error）", input: {operation: "divide", x_numerator: "1", x_denominator: "1", y_numerator: "", y_denominator: "1"}}],
      points: ["ω は全ての有理数より大きい正の超現実数です。Q(ω) は ω の有理関数 p(ω)/q(ω)（係数は有理数）全体で、順序体になります。",
        "分子と分母を多項式の Euclid の互除法で約分し、分母をモニックにした形が一つに決まるので、== は係数の比較です。符号は分子の最高次の係数の符号、大小は差の符号です。",
        "分子の次数 ≤ 分母の次数なら有限で、標準部分（最も近い有理数）を持ちます。< なら無限小です。順序数や nimber の演算とは違い、全ての超現実数を表せるわけではありません。"],
      omissions: ["C++ の係数は BigRational です。図は BigInt の分数で同じ値を計算し、係数の絶対値を 10^6 以下にしています。C++ の omega()・infinitesimal() は、図では係数で書きます（ω は分子 0 1、1/ω は分母 0 1）。"],
    }),

    // ================================ nimber（nim 積）================================
    mode("nim_product", "nimber", G3, doc("nim_product"), "nim_product", {
      title: "nim 積 nim_product", keywords: "nim product nim 積 nimber 体 GF(2^64) fermat karatsuba mex",
      fields: [str("a", "a", "0〜2^64 − 1"), str("b", "b", "0〜2^64 − 1")],
      stageNote: "16 × 16 は mex の定義から、それより大きい値は X = 2^(w/2) の 2 次拡大（X² = X ⊕ 2^(w/2 − 1)）で半分に分ける",
      resultLabels: {nim_product: "nim_product(a, b)"},
      examples: [{name: "C++ の使用例（2 ⊗ 3）", input: {a: "2", b: "3"}},
        {name: "C++ の使用例（16 ⊗ 16）", input: {a: "16", b: "16"}},
        {name: "C++ の使用例（2^32 ⊗ 2^32）", input: {a: "4294967296", b: "4294967296"}},
        {name: "64 ビットの値", input: {a: "18446744073709551615", b: "12345678901234567890"}},
        {name: "0 との積", input: {a: "0", b: "77"}}],
      points: ["nim 積は a ⊗ b = mex{a′⊗b ⊕ a⊗b′ ⊕ a′⊗b′ : a′ < a, b′ < b} で定義され、XOR を足し算として 2^(2^k) 未満の整数が体になります。",
        "C++ は 0〜15 の表を定義から作り、4 ビットずつ分けて 256 × 256 の表にします。大きい値は w ビットを半分に分け、Karatsuba のように 3 回の積と high ⊗ 2^(w/2 − 1) で掛けます。",
        "Fermat 2 冪 X = 2^(w/2) は X ⊗ X = X ⊕ 2^(w/2 − 1) を満たします（例：16 ⊗ 16 = 24、2^32 ⊗ 2^32 = 2^32 ⊕ 2^31）。"],
      omissions: ["16 ビット以上の呼び出しだけを手順にし、8 ビット以下は表を引いた値として示します。"],
    }),
    mode("nimber", "nimber", G3, doc("nimber"), "nimber", {
      title: "nimber Nimber（GF(2^64) の四則と累乗・平方根）", keywords: "nimber 体 GF(2^64) 逆元 inverse 平方根 sqrt power 累乗 nim 積",
      fields: [choice("operation", "演算", [["multiply", "a · b"], ["divide", "a / b"], ["add", "a + b（XOR）"], ["subtract", "a − b（XOR）"], ["inverse", "a.inverse()"], ["power", "a.power(e)"], ["sqrt", "nimber_sqrt(a)"]]),
        str("a", "a", "0〜2^64 − 1"), str("b", "b（2 項の演算）", "0〜2^64 − 1"), str("e", "e（power）", "0〜2^64 − 1")],
      stageNote: "足し算は XOR、掛け算は nim 積。逆元は a^(2^64 − 2)、平方根は 63 回の 2 乗",
      resultLabels: {},
      examples: [{name: "C++ の使用例（(3 · 5) / 5）", input: {operation: "divide", a: "15", b: "5", e: "0"}},
        {name: "C++ の使用例（3 + 3 = 0）", input: {operation: "add", a: "3", b: "3", e: "0"}},
        {name: "逆元（2 の逆元は 3）", input: {operation: "inverse", a: "2", b: "0", e: "0"}},
        {name: "累乗（2^3 = 1）", input: {operation: "power", a: "2", b: "0", e: "3"}},
        {name: "平方根", input: {operation: "sqrt", a: "8", b: "0", e: "0"}},
        {name: "0 で割る（domain_error）", input: {operation: "divide", a: "3", b: "0", e: "0"}}],
      points: ["64 ビットの nimber は体 GF(2^64) です。足し算と引き算は XOR、掛け算は nim 積で、0 以外の元は逆元を持ちます。",
        "0 でない a は a^(2^64 − 1) = 1 を満たすので、逆元は a^(2^64 − 2) です。C++ は指数のビットを下から見る二分累乗（nim 積 約 128 回）で求めます。0 の逆元は domain_error です。",
        "2 乗は Frobenius 写像（体の自己同型）なので、a を 63 回 2 乗した a^(2^63) が a の平方根です。"],
      omissions: ["C++ の使用例は Nimber a(3), b(5) で (a · b) / b を求めます。図では a = 3 · 5 = 15 を入れて 15 / 5 を示します。"],
    }),
  ];
  Viewer.start({folder: "game_theory", category: "game_theory", categoryName: "ゲーム理論", groupId: "optimization", groupName: "DP・最適化・探索", defaultMode: "nim", modes});
})();
