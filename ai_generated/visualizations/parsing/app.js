/* 構文解析（parsing）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 3 件（式の再帰下降構文解析と評価・DFA/NFA の操作・正規表現から NFA）は model.js（ParsingModel）で計算する。
 * search_parsing_extensions から移した。モデルは C++ ドライバとの乱択の突き合わせで、値と例外（ParseError の種類と位置）が一致することを確かめている。
 */
/* global Viewer, Figures, ParsingModel */
(function () {
  "use strict";
  const F = Figures, P = ParsingModel;
  const docs = name => `../../docs/search_parsing_extensions/${name}.md`, code = name => `../../parsing/${name}.hpp`;

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, cols: panel.cols,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND = [["now", "この手順で決めた値・注目する所"], ["changed", "前の手順から変わった値"]];
  const mode = (id, menuGroup, def) => ({legend: LEGEND, ...def, id, menuGroup, doc: docs(id), source: code(id), run: input => P.run(id, input), draw: drawPanels});
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const linesField = (key, label, hint) => ({key, label, type: "lines", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const G = "構文解析・オートマトン";
  const EDGES = "1 行に「状態 記号 行き先」。行き先 −1 は遷移なし。40 本まで。";

  const modes = [
    mode("expression_parser", G, {
      title: "式の構文解析と評価 parse_expression / evaluate_integer_expression", keywords: "expression parser 構文解析 再帰下降 precedence climbing 構文木 ast 評価 bigint parse error",
      fields: [strField("expression", "式", "整数・識別子（英字と _ で始まる）・+ − * / % ^・単項の + −・かっこ。40 バイトまで。"),
        linesField("variables", "変数（1 行に「名前 値」）", "8 個まで。値は整数。"), strField("max_exponent", "max_exponent", "^ の指数の上限（既定 1000000）。図では指数を 256 まで計算します。"),
        numField("max_depth", "max_depth（再帰の深さ）", "既定 256"), numField("max_nodes", "max_nodes（節点の数）", "既定 1000000")],
      stageNote: "優先順位の山登り：+ − は 1、* / % は 2、単項の符号は 3、^ は 4 で右結合",
      resultLabels: {nodes: "節点の数", root: "根", value: "値"},
      examples: [{name: "C++ の使用例（−2^2 + 3*(x+1)、x = 4）", input: {expression: "-2^2 + 3*(x+1)", variables: ["x 4"], max_exponent: "1000000", max_depth: 256, max_nodes: 1000000}},
        {name: "右結合の ^ と剰余", input: {expression: "2^3^2 % 7 - -5 / 2", variables: [], max_exponent: "1000000", max_depth: 256, max_nodes: 1000000}},
        {name: "閉じかっこが無い", input: {expression: "3*(x+1", variables: ["x 4"], max_exponent: "1000000", max_depth: 256, max_nodes: 1000000}},
        {name: "0 で割る", input: {expression: "7 / (x - 4)", variables: ["x 4"], max_exponent: "1000000", max_depth: 256, max_nodes: 1000000}},
        {name: "知らない変数", input: {expression: "a + 1", variables: [], max_exponent: "1000000", max_depth: 256, max_nodes: 1000000}}],
      points: ["節点は子より後に作るので帰りがけ順に並び、評価は前から 1 回で畳めます（evaluate_expression は値の型を自由に選べます）。",
        "−2^2 は −(2^2)、2^3^2 は 2^(3^2)、−a*b は (−a)*b です。/ は 0 方向への切り捨て、% は被除数の符号です（BigInt）。",
        "誤りは ParseError（invalid_argument の派生）で、種類（expected_operand・expected_closing・unexpected_token・depth_limit・node_limit・unknown_identifier・division_by_zero・negative_exponent・exponent_limit）とバイト位置を持ちます。"],
      omissions: ["図では式を 40 バイト、^ の指数を 256 までにしています（C++ は max_exponent まで計算します）。"],
    }),
    mode("automata", G, {
      title: "DFA・NFA の操作 DFA / NFA / determinize / minimize_dfa", keywords: "dfa nfa automata オートマトン 部分集合構成 determinize 最小化 minimize moore product 積 補集合 complement digit dp 桁",
      fields: [choiceField("op", "操作", [["dfa", "DFA：受理・補集合・最小化"], ["product", "2 つの DFA の積"], ["nfa", "NFA：受理・部分集合構成・最小化"], ["digits", "DFA で 0〜上限の整数を数える（dfa_digit_count）"]]),
        numField("alphabet", "アルファベットの大きさ", "記号は 0〜大きさ − 1（digits は 10）。10 まで。"), numField("states", "状態の数", "12 まで。"), numField("start", "開始状態", ""),
        linesField("edges", "遷移", `${EDGES} NFA では記号 −1 が ε 遷移、同じ状態・記号の辺を何本でも置けます。`), strsField("accepting", "受理状態", "空白区切り"),
        linesField("words", "語（1 行に 1 つ）", "記号を空白区切り。空の語は -。8 個まで。"),
        strField("states_b", "DFA B の状態の数", "積だけ（空なら 1）"), strField("start_b", "DFA B の開始状態", "空なら 0"), linesField("edges_b", "DFA B の遷移", EDGES), strsField("accepting_b", "DFA B の受理状態", ""),
        choiceField("boolean", "積の演算", [["intersection", "intersection（両方）"], ["unite", "unite（どちらか）"], ["difference", "difference（A だけ）"], ["symmetric_difference", "symmetric_difference（片方だけ）"]]),
        strField("upper", "上限（digits）", "10 進の数字列。18 桁まで。"), choiceField("canonical", "表記（digits）", [["yes", "先頭の 0 を除く（0 は「0」）"], ["no", "上限と同じ桁数に 0 で埋める"]]),
        numField("max_states", "max_states（作る状態の予算）", "既定 1000000")],
      stageNote: "遷移の無い所は行き止まり。部分集合構成・積は見つけた順に状態の番号を付ける",
      resultLabels: {accepts: "語の受理", complement_states: "補集合の状態数", minimized_states: "最小 DFA の状態数", original_to_state: "元の状態 → 最小 DFA", dfa_states: "部分集合構成の状態数", states: "積の状態数", count: "dfa_digit_count"},
      examples: [{name: "C++ の使用例（NFA「01 を含む」→ DFA → 最小化）", input: {op: "nfa", alphabet: 2, states: 3, start: 0, edges: ["0 0 0", "0 1 0", "2 0 2", "2 1 2", "0 0 1", "1 1 2"], accepting: ["2"], words: ["-", "0", "0 1", "1 0 0", "1 1 0 1 1"], max_states: 1000000}},
        {name: "DFA の補集合と最小化（行き止まりあり）", input: {op: "dfa", alphabet: 2, states: 4, start: 0, edges: ["0 0 1", "0 1 2", "1 0 3", "2 0 3", "3 0 3", "3 1 3"], accepting: ["3"], words: ["0 0", "1 0 1", "1"], max_states: 1000000}},
        {name: "積（偶数個の 0 かつ 1 で終わる）", input: {op: "product", alphabet: 2, states: 2, start: 0, edges: ["0 0 1", "0 1 0", "1 0 0", "1 1 1"], accepting: ["0"], states_b: 2, start_b: 0, edges_b: ["0 0 0", "0 1 1", "1 0 0", "1 1 1"], accepting_b: ["1"], boolean: "intersection", words: ["0 0 1", "0 1", "1"], max_states: 1000000}},
        {name: "3 の倍数の個数（0〜100）", input: {op: "digits", alphabet: 10, states: 3, start: 0, edges: [0, 1, 2].flatMap(q => [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map(d => `${q} ${d} ${(q * 10 + d) % 3}`)), accepting: ["0"], upper: "100", canonical: "yes", max_states: 1000000}},
        {name: "状態の範囲外（out_of_range）", input: {op: "dfa", alphabet: 2, states: 2, start: 0, edges: ["0 0 5"], accepting: [], words: [], max_states: 1000000}}],
      points: ["DFA は遷移の無い所を −1（行き止まり）として持ち、complete_dfa は吸い込み状態を 1 つ足して埋めます。complement_dfa は完全化してから受理を反転します。",
        "determinize は ε 閉包の集合を状態にする部分集合構成、dfa_product は状態の組（行き止まりも含む）、minimize_dfa は到達できる状態の Moore の細分です（到達できない元の状態は −1 に対応）。",
        "dfa_digit_count は桁 DP で、0〜上限の整数のうち DFA が受理する表記の個数を数えます。状態・記号の範囲外は out_of_range、不正な大きさは invalid_argument、予算超過は length_error です。"],
      omissions: ["図では状態を 12 個、アルファベットを 10 記号、遷移を 40 本、語を 8 個（12 記号）までにしています。"],
    }),
    mode("regex_nfa", G, {
      title: "正規表現から NFA regex_to_nfa / regex_full_match", keywords: "regex 正規表現 nfa thompson 構成 全体一致 full match 文字クラス エスケープ parse error",
      fields: [strField("pattern", "正規表現", "文字・エスケープ（\\n \\t \\xHH など）・.・[ ] のクラスと範囲・連結・|・( )・* + ?。24 バイトまで。"),
        linesField("words", "照合する文字列（1 行に 1 つ）", "空の文字列は \"\"。8 個・16 バイトまで。"),
        numField("max_nodes", "max_nodes（NFA の状態の予算）", "既定 1000000"), numField("max_depth", "max_depth（再帰の深さ）", "既定 256")],
      stageNote: "文字・選択・連結・繰り返しごとに入口と出口が 1 つの断片を作り、ε 遷移でつなぐ",
      resultLabels: {states: "NFA の状態数", start: "開始", accept: "受理", matches: "全体一致"},
      examples: [{name: "C++ の使用例（(ab|c)*d?）", input: {pattern: "(ab|c)*d?", words: ['""', "abccabd", "ac", "d", "abc"], max_nodes: 1000000, max_depth: 256}},
        {name: "文字クラスと否定", input: {pattern: "[a-c]+[^a]?", words: ["abc", "cab", "a", "bx"], max_nodes: 1000000, max_depth: 256}},
        {name: "空の選択肢", input: {pattern: "a(|b)c", words: ["ac", "abc", "abbc"], max_nodes: 1000000, max_depth: 256}},
        {name: "繰り返しの重ね（ParseError）", input: {pattern: "a**", words: [], max_nodes: 1000000, max_depth: 256}}],
      points: ["全体一致です（部分一致・後方参照・{m,n} は扱いません）。空の選択肢は ε を表します。^ $ { } は対応していない演算子として ParseError（unexpected_token）です。",
        "状態の数は正規表現の長さに比例し、照合は状態の集合を 1 文字ずつ進めて O(状態数 × 長さ) です（文字クラスは 256 本までの辺）。",
        "誤りは ParseError（invalid_argument の派生）で、種類（expected_operand・expected_closing・invalid_escape・invalid_range・unexpected_token・depth_limit・node_limit）とバイト位置を持ちます。"],
      omissions: ["図では正規表現を 24 バイト、文字列を 16 バイトまでにしています。辺は「行き先ごとに記号をまとめて」表示します。"],
    }),
  ];
  Viewer.start({folder: "parsing", category: "parsing", categoryName: "構文解析", groupId: "strings", groupName: "文字列・構文解析", defaultMode: "expression_parser", modes});
})();
