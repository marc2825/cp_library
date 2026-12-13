/* 組合せ論（combinatorics）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 7 件（階乗・二項係数・順列・組合せ・Catalan 数・重複組合せ・包除原理）は model.js（CombinatoricsModel）の場面を共通の枠に載せ、
 * 移してきた 25 件は sequences_model.js（CombSequences：数の表・軌道・数列の変換）と structure_model.js（CombStructure：素数・素冪の法、
 * Young 図形・RSK・単調列）の計算モデルを使う。各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, CombinatoricsModel, CombSequences, CombStructure */
(function () {
  "use strict";
  const F = Figures, M = CombinatoricsModel, LEGEND = F.LEGEND;
  const SQ = typeof CombSequences === "object" ? CombSequences : null, ST = typeof CombStructure === "object" ? CombStructure : null;
  const docs = name => `../../docs/combinatorics/${name}.md`, code = name => `../../combinatorics/${name}.hpp`;
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const last = rows => (rows.length ? [rows.length - 1] : []);

  // ---- 図の部品 -------------------------------------------------------------------------
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else {
          F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, cols: panel.cols,
            label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
          // 大きな値（64 ビットの法での値や多倍長の木の数）でも数の途中で折り返さないよう、列の幅を一番長い値に合わせる
          const longest = Math.max(...panel.strip.map(v => String(v).length * 10), ...(panel.labels || []).map(v => String(v).length * 7.5));
          const strips = target.querySelectorAll(".strip"), row = strips[strips.length - 1];
          if (row && longest + 18 > 44) row.style.gridTemplateColumns = `repeat(var(--cols), minmax(${Math.min(220, Math.ceil(longest + 18))}px, 1fr))`;
        }
      } else if (panel.grid) {
        if (!panel.grid.length) empty(panel.empty || "空です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const CB_LEGEND = [LEGEND.now, LEGEND.changed, ["mark", "答え・確定した値"]];
  const CORE_LEGEND = [["now", "この手順で読む・作る値"], ["changed", "前の手順から変わった値"]];
  const strip = (title, values, {labels, states, hot, place, empty} = {}) => ({title, place, empty, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});
  const grid = (title, rows, {rowLabels, colLabels, hot, place, empty} = {}) => ({title, place, empty, grid: rows, rowLabels, colLabels, hot});

  // ---- 基本の 7 件（model.js の場面を手順にする）------------------------------------------
  function coreHot(mode, f) {
    const [a, b] = f.selection || [];
    if (f.stage === "factorial") return {fact: [f.i], inv: [], cells: []};
    if (f.stage === "inverse-anchor") return {fact: [f.i], inv: [f.i], cells: []};
    if (f.stage === "inverse-factorial") return {fact: [], inv: [f.i - 1, f.i], cells: []};
    if (a === undefined) return {fact: [], inv: [], cells: []};
    if (mode === "factorial") return {fact: [a], inv: [a], cells: []};
    if (mode === "catalan") return {fact: [a], inv: [b, a - b, b + 1, a - b - 1], cells: [[a, b], [a, b + 1]]};
    if (mode === "permutation") return {fact: [a], inv: [a - b], cells: [[a, b]]};
    return {fact: [a], inv: [b, a - b], cells: [[a, b]]};
  }
  const setName = (mask, count) => (mask ? range(0, count).filter(i => (mask >> i) & 1).map(i => `A${i}`).join(" ∩ ") : "なし（全体集合）");
  function corePanels(mode, f, c) {
    if (mode === "inclusion") {
      const inter = f.intersection || [], elements = range(0, c.universe).map(String), panels = [];
      panels.push(strip("要素ごとの係数（その要素を数えた回数）", f.weights.map(String), {labels: elements, hot: inter, empty: "全体集合が空です。"}));
      panels.push(grid("集合（● が要素）", c.sets.map(s => range(0, c.universe).map(x => (s.includes(x) ? "●" : ""))),
        {rowLabels: c.sets.map((_, i) => `A${i}`), colLabels: elements, empty: "集合がありません。",
          hot: f.mask === null || f.mask === undefined ? [] : c.sets.flatMap((_, i) => ((f.mask >> i) & 1 ? inter.map(x => [i, x]) : []))}));
      const rows = f.terms.map(t => [setName(t.mask, c.sets.length), t.bitCount, t.sign > 0 ? "+" : "−", t.count, String(t.sum)]);
      panels.push(table("項（選んだ集合の共通部分）", ["選ぶ集合", "個数", "符号", "共通部分の大きさ", "累計"], rows, {hot: last(rows), empty: "まだ項を足していません。"}));
      return panels;
    }
    const hot = coreHot(mode, f), panels = [], labels = range(0, c.bound + 1).map(String), inside = i => i >= 0 && i <= c.bound;
    if (c.backend === "factorial") {
      panels.push(strip("階乗 i!", range(0, c.bound + 1).map(i => (i < f.fact.length ? String(f.fact[i]) : "?")), {labels, hot: hot.fact.filter(inside)}));
      panels.push(strip("逆階乗 1/i!（? はまだ作っていない、または逆元がない）", range(0, c.bound + 1).map(i => (f.invfact[i] === null || f.invfact[i] === undefined ? "?" : String(f.invfact[i]))),
        {labels, hot: hot.inv.filter(inside)}));
    } else {
      const building = f.stage === "pascal" && f.i !== null;
      panels.push(grid("Pascal の三角形 C(n, k)", f.pascal.map(row => [...row.map(String), ...Array(c.bound + 1 - row.length).fill("")]),
        {rowLabels: f.pascal.map((_, i) => `n=${i}`), colLabels: labels.map(k => `k=${k}`), empty: "まだ行を作っていません。",
          hot: building ? range(0, f.i + 1).map(k => [f.i, k]) : hot.cells.filter(([r, k]) => inside(r) && k >= 0 && k <= r)}));
    }
    const rows = f.terms.map(t => [t.label, String(t.value)]);
    if (f.accumulator !== null && f.accumulator !== undefined && mode !== "catalan") rows.push(["いまの積", String(f.accumulator)]);
    if (rows.length || f.expression) panels.push(table(f.expression ? `式 ${f.expression}` : "式の項", ["項", "値"], rows, {hot: last(rows), empty: "まだ項がありません。"}));
    return panels;
  }
  function coreRun(mode) {
    return input => {
      const {config, frames} = M.run({...input, mode, ...(mode === "inclusion" ? {modulus: "0"} : {})});
      const end = frames[frames.length - 1];
      const steps = frames.map((f, i) => ({title: f.title, detail: f.description, line: f.line, op: i ? 0 : -1,
        state: {phase: f.phase, ...(f.i !== null && f.i !== undefined ? {i: f.i} : {}), ...(f.mask !== null && f.mask !== undefined ? {mask: f.mask} : {})},
        panels: corePanels(mode, f, config)}));
      const result = {value: String(end.result)};
      if (mode === "factorial") result.inverse = end.inverseAvailable === false ? "なし（FactorialTable は domain_error）" : String(end.invfact[config.n]);
      return {steps, answers: {}, result};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: CORE_LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: CB_LEGEND, answerHeads: ["操作", "値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const linesField = (key, label, hint) => ({key, label, type: "lines", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const OPS = (args, label, query = true) => ({label, args, query});
  const G_BINOM = "階乗・二項係数", G_ORBIT = "包除・軌道の数え上げ", G_TABLE = "数の三角表と数列", G_TRANS = "数列の変換", G_YOUNG = "Young 図形・RSK・単調列";

  const MOD = strField("modulus", "法", "1〜2^63 − 1（0 以下は invalid_argument）。合成数でもよい。");
  const BOUND = numField("bound", "前計算の上限 max_n", "0〜30（負は invalid_argument）。");
  const N = numField("n", "n", "−5〜60。"), K = numField("k", "k", "−5〜60。");
  const BACKEND = choiceField("backend", "表", [["factorial", "FactorialTable（階乗と逆階乗）"], ["pascal", "PascalBinomial（Pascal の三角形）"]],
    "Pascal の三角形は足し算だけで作るので、合成数の法でも使えます。");
  const CORE_POINTS_TABLE = "FactorialTable は 0〜max_n の階乗を作り、最後の 1/max_n! だけを逆元で求めて 1/(i−1)! = 1/i!·i で逆向きに埋めます。逆元の計算は 1 回だけで、問い合わせは O(1) です。";
  const CORE_POINTS_RANGE = "表に入らない n（max_n を超える）を問い合わせると out_of_range です。法 1 では答えはいつも 0 です。";
  const CORE_OMIT = ["前計算の上限は 30、n と k は −5〜60 にしています。"];

  const CORE_MODES = [
    core("factorial", G_BINOM, {
      name: "factorials", title: "階乗・逆階乗の表 FactorialTable", keywords: "factorial inverse factorial FactorialTable factorials 階乗 逆階乗 前計算",
      fields: [numField("n", "問い合わせる n", "0〜max_n（外は out_of_range）。"), BOUND, MOD],
      stageNote: "0! から順に i! を作り、最後の 1/max_n! を 1 回だけ逆元で求めて、逆向きに 1/i! を埋める",
      resultLabels: {value: "factorial(n)", inverse: "inverse_factorial(n)"},
      examples: [
        {name: "C++ の使用例（max_n = 6、mod 10^9 + 7、5!）", input: {n: 5, bound: 6, modulus: "1000000007"}},
        {name: "逆元がない（mod 7 で 7! ≡ 0）", input: {n: 5, bound: 7, modulus: "7"}},
        {name: "合成数の法 12（4! = 24 ≡ 0）", input: {n: 3, bound: 4, modulus: "12"}},
        {name: "法 1", input: {n: 3, bound: 3, modulus: "1"}},
        {name: "64 ビットの大きな素数の法（2^63 − 25）", input: {n: 20, bound: 20, modulus: "9223372036854775783"}},
      ],
      points: [CORE_POINTS_TABLE,
        "max_n! が法と互いに素でないと（素数の法 p で max_n ≥ p など）逆元が無く、FactorialTable の構築は domain_error です。逆元が要らない factorials() だけなら使えます。",
        "掛け算は 64 ビットを超えないよう安全な mod 乗算で行うので、2^63 − 1 までの法で使えます。", CORE_POINTS_RANGE],
      omissions: [...CORE_OMIT, "擬似コードの finv は逆階乗 1/i! の表です。逆元は拡張 Euclid の互除法で 1 回だけ求めます。"],
    }),
    core("binomial", G_BINOM, {
      name: "binomial", title: "二項係数 C(n, k)", keywords: "binomial coefficient nCk PascalBinomial 二項係数 パスカル",
      fields: [N, K, BOUND, BACKEND, MOD],
      stageNote: "表（階乗と逆階乗、または Pascal の三角形）を 1 回作り、C(n, k) = n! · (1/k!) · (1/(n−k)!) か表の (n, k) を読む",
      resultLabels: {value: "binomial(table, n, k)"},
      examples: [
        {name: "C++ の使用例（C(5, 2)、FactorialTable）", input: {n: 5, k: 2, bound: 10, backend: "factorial", modulus: "998244353"}},
        {name: "C++ の使用例（C(6, 3) mod 12、PascalBinomial）", input: {n: 6, k: 3, bound: 10, backend: "pascal", modulus: "12"}},
        {name: "k > n は 0", input: {n: 3, k: 5, bound: 6, backend: "factorial", modulus: "998244353"}},
        {name: "表の端（C(30, 15)、64 ビットの法）", input: {n: 30, k: 15, bound: 30, backend: "factorial", modulus: "9223372036854775783"}},
      ],
      points: ["C(n, k) = n! · (1/k!) · (1/(n−k)!)。表を作れば問い合わせは掛け算 2 回です。", CORE_POINTS_TABLE,
        "PascalBinomial は C(n, k) = C(n−1, k−1) + C(n−1, k) の O(max_n²) の表で、逆元を使わないので合成数の法でも正しい値です。",
        "n < 0、k < 0、k > n は 0 を返します。" + CORE_POINTS_RANGE],
      omissions: CORE_OMIT,
    }),
    core("permutation", G_BINOM, {
      name: "permutation_combination", title: "順列 P(n, k) = n! / (n−k)!", keywords: "permutation nPk 順列 並べ方 permutations",
      fields: [N, K, BOUND, MOD],
      stageNote: "FactorialTable を作り、n! と 1/(n−k)! を掛ける",
      resultLabels: {value: "permutations(table, n, k)"},
      examples: [
        {name: "C++ の使用例（P(5, 3)）", input: {n: 5, k: 3, bound: 10, modulus: "998244353"}},
        {name: "全部並べる（P(6, 6) = 6!）", input: {n: 6, k: 6, bound: 6, modulus: "1000000007"}},
        {name: "合成数の法 15（2! が逆元を持つ）", input: {n: 2, k: 1, bound: 2, modulus: "15"}},
      ],
      points: ["P(n, k) = n·(n−1)⋯(n−k+1) = n! / (n−k)!。k 個を順序つきで並べる数です。",
        "C++ の permutations は FactorialTable を受け取り、n! と逆階乗 1/(n−k)! の積で求めます。逆元の表が要るので、max_n! が法と互いに素でないと構築で domain_error です。",
        "k < 0、k > n、n < 0 は 0 です。" + CORE_POINTS_RANGE],
      omissions: CORE_OMIT,
    }),
    core("combination", G_BINOM, {
      name: "permutation_combination", title: "組合せ C(n, k)（順序を区別しない選び方）", keywords: "combination nCk 組合せ 選び方 combinations",
      fields: [N, K, BOUND, BACKEND, MOD],
      stageNote: "順列 P(n, k) を k! で割った数。表から C(n, k) を読む",
      resultLabels: {value: "combinations(table, n, k)"},
      examples: [
        {name: "C++ の使用例（C(5, 3)）", input: {n: 5, k: 3, bound: 10, backend: "factorial", modulus: "998244353"}},
        {name: "0 個選ぶ（C(4, 0) = 1）", input: {n: 4, k: 0, bound: 4, backend: "factorial", modulus: "998244353"}},
        {name: "Pascal で mod 12", input: {n: 7, k: 3, bound: 8, backend: "pascal", modulus: "12"}},
      ],
      points: ["順列 P(n, k) は同じ k 個の組を k! 通りずつ数えるので、C(n, k) = P(n, k) / k! です。",
        "combinations(table, n, k) は binomial(table, n, k) と同じ値を返します（読みやすさのための別名）。", CORE_POINTS_RANGE],
      omissions: CORE_OMIT,
    }),
    core("catalan", G_BINOM, {
      name: "catalan", title: "Catalan 数 C_n = C(2n, n) − C(2n, n+1)", keywords: "catalan number Catalan数 括弧列 Dyck 反射",
      fields: [numField("n", "n", "−5〜60（2n が max_n を超えると out_of_range）。"), BOUND, BACKEND, MOD],
      stageNote: "全部の括弧の並べ方 C(2n, n) から、反射で対応づけた違反する並べ方 C(2n, n+1) を引く",
      resultLabels: {value: "catalan(table, n)"},
      examples: [
        {name: "C++ の使用例（C_5 = 42）", input: {n: 5, bound: 10, backend: "factorial", modulus: "998244353"}},
        {name: "C++ の使用例（C_4 mod 12、PascalBinomial）", input: {n: 4, bound: 10, backend: "pascal", modulus: "12"}},
        {name: "C_0 = 1", input: {n: 0, bound: 0, backend: "factorial", modulus: "998244353"}},
        {name: "表の端（2n = max_n = 30）", input: {n: 15, bound: 30, backend: "factorial", modulus: "1000000007"}},
      ],
      points: ["n 組の括弧の並べ方は C(2n, n) 通り。途中で閉じ括弧が多くなる並べ方は、最初に違反した所までを反転すると開き括弧 n+1 個の並べ方と一対一に対応するので、C(2n, n+1) を引きます。",
        "1/(n+1) を使わない差の形なので、Pascal の表（合成数の法）でも同じ式で計算できます。",
        "2n まで前計算が必要で、2n > max_n なら out_of_range。n < 0 は 0 です。"],
      omissions: CORE_OMIT,
    }),
    core("multiset", G_BINOM, {
      name: "multiset_combination", title: "重複組合せ H(n, k) = C(n+k−1, k)", keywords: "multiset combination 重複組合せ nHk 星と仕切り stars and bars",
      fields: [numField("n", "種類 n", "−5〜60。"), numField("k", "選ぶ個数 k", "−5〜60。"), BOUND, BACKEND, MOD],
      stageNote: "k 個の星と n−1 本の仕切りの並べ方として C(n+k−1, k) を読む",
      resultLabels: {value: "multiset_combination(table, n, k)"},
      examples: [
        {name: "C++ の使用例（H(3, 4) = 15）", input: {n: 3, k: 4, bound: 10, backend: "factorial", modulus: "998244353"}},
        {name: "C++ の使用例（0 種類から 4 個は 0）", input: {n: 0, k: 4, bound: 10, backend: "factorial", modulus: "998244353"}},
        {name: "H(0, 0) = 1", input: {n: 0, k: 0, bound: 0, backend: "factorial", modulus: "998244353"}},
        {name: "Pascal で mod 12", input: {n: 4, k: 5, bound: 8, backend: "pascal", modulus: "12"}},
      ],
      points: ["n 種類から重複を許して k 個選ぶ方法は、k 個の星と n−1 本の仕切りを一列に並べる方法と同じで C(n+k−1, k) です。",
        "H(0, 0) = 1（何も選ばない 1 通り）、H(0, k > 0) = 0、負の引数は 0 です。",
        "n + k − 1 が max_n を超えると out_of_range です。"],
      omissions: CORE_OMIT,
    }),
    core("inclusion", G_ORBIT, {
      name: "inclusion_exclusion", title: "包除原理（和集合・補集合の大きさ）", keywords: "inclusion exclusion principle 包除原理 和集合 補集合 部分集合",
      fields: [choiceField("target", "求める範囲", [["union", "少なくとも 1 つに入る（inclusion_exclusion_union）"], ["complement", "どれにも入らない（inclusion_exclusion_complement）"]]),
        numField("universe", "全体集合の要素数", "0〜12。要素は 0〜要素数−1。"),
        linesField("sets", "集合 A0, A1, …（1 行に 1 つ、空集合は -）", "6 個まで。要素を空白で区切ります。")],
      stageNote: "集合の選び方 mask を順に見て、共通部分の大きさを選んだ個数の偶奇で足し引きする",
      resultLabels: {value: "数えた要素の個数"},
      examples: [
        {name: "C++ の使用例（{0,1,2} と {1,2,3} の和集合）", input: {target: "union", universe: 5, sets: [["0", "1", "2"], ["1", "2", "3"]]}},
        {name: "C++ の使用例（同じ集合でどれにも入らない数）", input: {target: "complement", universe: 5, sets: [["0", "1", "2"], ["1", "2", "3"]]}},
        {name: "3 つの集合", input: {target: "union", universe: 8, sets: [["0", "1", "2", "3"], ["2", "3", "4", "5"], ["3", "5", "6"]]}},
        {name: "集合がない（補集合は全体）", input: {target: "complement", universe: 4, sets: []}},
      ],
      points: ["|A0 ∪ … ∪ A(m−1)| = Σ_{空でない S} (−1)^(|S|+1) |∩_{i∈S} Ai|。補集合は S = ∅（全体集合）も含めて (−1)^|S| を掛けます。",
        "要素ごとに見ると、j 個の集合に入る要素は Σ_{i≥1} (−1)^(i+1) C(j, i) = 1 回だけ数えられます（係数の列がそれを示します）。",
        "C++ は mask を 1（補集合は 0）から 2^m − 1 まで増やしながら、選んだ集合の共通部分の大きさをコールバックで受け取ります。2^m 項なので m は小さくします。",
        "途中の和は負にもなるので符号つき整数か mod 型を使います。long long では途中の和があふれると overflow_error です。"],
      omissions: ["集合は 6 個、全体集合は 12 要素まで。値は long long（法なし）で数えます。",
        "擬似コードの s と σ は、和集合（inclusion_exclusion_union）なら 1 と 1、補集合（inclusion_exclusion_complement）なら 0 と −1 です。intersection(mask) は、mask で選んだ集合の共通部分の大きさを返すコールバックです。"],
    }),
  ];

  // ---- 移してきた 25 件 --------------------------------------------------------------------
  const SMOD = strField("modulus", "法", "1〜2^63 − 1（0 以下は invalid_argument）。合成数でもよい。");
  const SEQ = (label, hint = "0〜16 個。−2^63〜2^63 − 1 の整数（法で [0, 法) に直します）。") => strsField("a", label, hint);
  const P998 = "法は 998244353 に固定です（C++ のテンプレート引数の既定値）。値は [0, 法) に直します。";
  const SEQ_MODES = !SQ ? [] : [
    variant(SQ, "stirling", G_TABLE, {
      title: "Stirling 数（第 1 種・第 2 種）の三角表", keywords: "stirling number first second kind 第1種 第2種 スターリング数 巡回 集合分割",
      fields: [choiceField("kind", "種類", Object.entries(SQ.STIRLING)), numField("n", "n（表の行数 − 1）", "0〜20。"), numField("k", "見る列 k", "0〜n。"), SMOD],
      stageNote: "0 行目の 1 から始め、各行を前の行から漸化式で作る",
      resultLabels: {value: "表の (n, k)", row: "n 行目"},
      examples: [
        {name: "C++ の使用例（第 1 種、n = 5）", input: {kind: "first", n: 5, k: 2, modulus: "998244353"}},
        {name: "C++ の使用例（第 2 種、n = 5）", input: {kind: "second", n: 5, k: 2, modulus: "998244353"}},
        {name: "符号付き第 1 種（n = 6）", input: {kind: "signed", n: 6, k: 3, modulus: "998244353"}},
        {name: "合成数の法 10", input: {kind: "second", n: 8, k: 3, modulus: "10"}},
      ],
      points: ["第 1 種 c(n, k)：n 要素の順列で巡回がちょうど k 個のもの。c(n,k) = c(n−1,k−1) + (n−1)·c(n−1,k)（要素 n を新しい巡回にするか、既存の n−1 要素の後ろに割り込ませるか）。",
        "符号付き s(n, k) = (−1)^(n−k) c(n, k) は下降階乗 x(x−1)⋯(x−n+1) の x^k の係数です。",
        "第 2 種 S(n, k)：n 要素を空でない k 組に分ける方法。S(n,k) = S(n−1,k−1) + k·S(n−1,k)（要素 n を新しい組にするか、既存の k 組のどれかに入れるか）。",
        "C++ は 0〜n の三角表全体を O(n²) で返します。割り算を使わないので任意の正の法で使えます。"],
      omissions: ["n は 20 までにしています。"],
    }),
    variant(SQ, "bell", G_TABLE, {
      title: "Bell 数（集合の分け方の総数）", keywords: "bell number Bell数 ベル数 集合分割 Bell triangle",
      fields: [numField("n", "n", "0〜40。"), SMOD],
      stageNote: "Bell 三角形の各行を、前の行の末尾から始めて左の値と前の行の値を足して伸ばす。行頭が B(n)",
      resultLabels: {value: "B(n)", list: "B(0..n)"},
      examples: [
        {name: "C++ の使用例（B(0..5)）", input: {n: 5, modulus: "998244353"}},
        {name: "n = 0", input: {n: 0, modulus: "998244353"}},
        {name: "合成数の法 1000", input: {n: 15, modulus: "1000"}},
      ],
      points: ["B(n) = Σ_k S(n, k)：n 要素の集合を空でない組に分ける方法の総数です。",
        "Bell 三角形（Aitken の配列）：各行は前の行の末尾から始め、next[k] = next[k−1] + row[k−1] で伸ばします。行頭が B(n) です。O(n²)。",
        "割り算を使わないので任意の正の法で使えます。"],
      omissions: ["n は 40 までにしています。"],
    }),
    variant(SQ, "partition_numbers", G_TABLE, {
      title: "整数の分割数 p(n)（五角数定理）", keywords: "partition number 分割数 五角数定理 pentagonal Euler",
      fields: [numField("n", "n", "0〜100。"), SMOD],
      stageNote: "p(n) を、五角数 k(3k∓1)/2 だけ戻った値の +, +, −, −, … の和で求める",
      resultLabels: {value: "p(n)", list: "p(0..n)"},
      examples: [
        {name: "C++ の使用例（p(0..10)）", input: {n: 10, modulus: "998244353"}},
        {name: "p(100) mod 10^9 + 7", input: {n: 100, modulus: "1000000007"}},
        {name: "法 1", input: {n: 5, modulus: "1"}},
      ],
      points: ["p(n)：n を正整数の和に分ける方法（和の順序は区別しない）。母関数は Π_k 1/(1 − x^k) です。",
        "Euler の五角数定理 Π(1 − x^k) = Σ_k (−1)^k x^(k(3k−1)/2)（k は全整数）から、p(n) = Σ_{k≥1} (−1)^(k+1) (p(n − k(3k−1)/2) + p(n − k(3k+1)/2))。",
        "各 n で O(√n) 項なので全体で O(n√n)。割り算を使わないので任意の正の法で使えます。"],
      omissions: ["n は 100 までにしています。"],
    }),
    variant(SQ, "derangements", G_ORBIT, {
      title: "Montmort 数（完全順列・攪乱順列）", keywords: "derangement Montmort 完全順列 攪乱順列 固定点なし",
      fields: [numField("n", "n", "0〜60。"), SMOD],
      stageNote: "D(0) = 1、D(1) = 0 から D(n) = (n−1)(D(n−1) + D(n−2))",
      resultLabels: {value: "D(n)", list: "D(0..n)"},
      examples: [
        {name: "C++ の使用例（D(0..5)）", input: {n: 5, modulus: "998244353"}},
        {name: "D(20) mod 10^9 + 7", input: {n: 20, modulus: "1000000007"}},
        {name: "合成数の法 12", input: {n: 10, modulus: "12"}},
      ],
      points: ["D(n)：1〜n の順列で、どの i も i 番目に来ないもの（固定点のない順列）の数です。",
        "D(n) = (n−1)(D(n−1) + D(n−2))：n の行き先 i を選び（n−1 通り）、i が n の位置に来る（残りは D(n−2)）か来ない（D(n−1)）かで分けます。",
        "包除原理で D(n) = Σ_k (−1)^k n!/k! とも書け、D(n)/n! は 1/e に近づきます。割り算を使わないので任意の正の法で使えます。"],
      omissions: ["n は 60 までにしています。"],
    }),
    variant(SQ, "burnside", G_ORBIT, {
      title: "Burnside の補題（軌道の数 = 固定点の数の平均）", keywords: "burnside lemma Burnsideの補題 軌道 群作用 固定点 orbit",
      fields: [strsField("fixed", "各群要素の固定点の数", "1〜24 個。0〜2^64 − 1 の整数。"),
        strField("modulus", "法（0 は正確な整数）", "0 なら burnside_orbits_exact（64 ビットの正確な和を位数で割る）。正なら burnside_orbits（mod で平均）。")],
      stageNote: "固定点の数を足し、群の位数で割る（mod なら位数の逆元を掛ける）",
      resultLabels: {orbits: "軌道の数"},
      examples: [
        {name: "C++ の使用例（3 珠の首飾り、2 色：8, 2, 2）", input: {fixed: ["8", "2", "2"], modulus: "0"}},
        {name: "正方形の 4 マスを 2 色、回転（16, 2, 4, 2）", input: {fixed: ["16", "2", "4", "2"], modulus: "0"}},
        {name: "mod 998244353 で平均", input: {fixed: ["1000000000000", "2", "4", "2"], modulus: "998244353"}},
      ],
      points: ["群 G が集合に作用するとき、軌道（同じとみなすものの組）の数 = (1/|G|) Σ_{g∈G} |Fix(g)|。各群要素で動かないものの数を平均します。",
        "burnside_orbits(位数, fixed, 法) は fixed(i) を mod で足して位数の逆元を掛けます。逆元が無ければ domain_error、固定点の数が負なら invalid_argument です。",
        "burnside_orbits_exact は 64 ビットの符号なし整数で足し（あふれたら overflow_error）、位数で割り切れなければ群作用になっていないので domain_error です。"],
      omissions: ["群の要素は 24 個までにしています。固定点の数は入力で与えます（群作用そのものは作りません）。"],
    }),
    variant(SQ, "polya", G_ORBIT, {
      title: "Pólya の数え上げ（巡回指数）", keywords: "polya enumeration cycle index Pólya 巡回指数 色塗り necklace",
      fields: [linesField("group", "群の置換（1 行に 1 つ、0〜次数−1 の並べ替え）", "24 個まで、次数 12 まで。"),
        strField("colors", "色の数 colorings(k)", "0〜2^63 − 1（負は invalid_argument）。"),
        strsField("weights", "evaluate の重み w[0..次数]（空なら省く）", "次数 + 1 個。w[i] を長さ i の巡回に代入します。"), SMOD],
      stageNote: "各置換を巡回に分けて型ごとに数え（巡回指数）、x_i に色の数や重みを代入して位数で割る",
      resultLabels: {colorings: "colorings(k)", evaluate: "evaluate(w)"},
      examples: [
        {name: "C++ の使用例（3 珠の回転群、2 色、重み 1 と 2）", input: {group: [["0", "1", "2"], ["1", "2", "0"], ["2", "0", "1"]], colors: "2", weights: ["0", "3", "5", "9"], modulus: "998244353"}},
        {name: "正方形の回転群（4 マス、3 色）", input: {group: [["0", "1", "2", "3"], ["1", "2", "3", "0"], ["2", "3", "0", "1"], ["3", "0", "1", "2"]], colors: "3", weights: [], modulus: "998244353"}},
        {name: "対称群 S3（3 色）", input: {group: [["0", "1", "2"], ["1", "0", "2"], ["0", "2", "1"], ["2", "1", "0"], ["1", "2", "0"], ["2", "0", "1"]], colors: "3", weights: [], modulus: "998244353"}},
      ],
      points: ["巡回指数 Z(G) = (1/|G|) Σ_g Π_i x_i^(c_i(g))。c_i(g) は置換 g の長さ i の巡回の個数です。",
        "colorings(k) は x_i = k を代入したもの（k 色での塗り分けの軌道の数。巡回ごとに同じ色を塗ると g で動かない）。evaluate(w) は x_i = w[i] を代入します（色の重みが u_c なら w[i] = Σ_c u_c^i で重みつきの数え上げ）。",
        "C++ は巡回の型ごとの個数を std::map に持ち、最後に位数の逆元を掛けます（逆元が無ければ domain_error）。置換が並べ替えでない・長さが揃わないときは invalid_argument です。",
        "群として閉じているか（積で閉じるか）は確かめません。"],
      omissions: ["群の要素は 24 個、次数は 12 までにしています。"],
    }),
    variant(SQ, "eulerian_numbers", G_TABLE, {
      title: "Eulerian 数（上昇の個数で順列を数える）", keywords: "eulerian number Eulerian数 オイラー数 上昇 ascent 順列",
      fields: [numField("n", "n（表の行数 − 1）", "0〜20。"), numField("k", "見る列 k", "0〜n。"), SMOD],
      stageNote: "各行を A(n,k) = (n−k)·A(n−1,k−1) + (k+1)·A(n−1,k) で前の行から作る",
      resultLabels: {value: "A(n, k)", row: "n 行目"},
      examples: [
        {name: "C++ の使用例（n = 4）", input: {n: 4, k: 1, modulus: "998244353"}},
        {name: "n = 10 の真ん中", input: {n: 10, k: 4, modulus: "998244353"}},
        {name: "合成数の法 100", input: {n: 12, k: 5, modulus: "100"}},
      ],
      points: ["A(n, k)：1〜n の順列で上昇（p_i < p_(i+1)）がちょうど k 個のもの。各行の和は n! です。",
        "n を n−1 要素の順列に入れる n 箇所のうち、上昇の間か末尾（k+1 箇所）なら上昇の数は変わらず、それ以外（n−k 箇所）なら 1 増えます。",
        "C++ は 0〜n の三角表を返し、n ≥ 1 の行の末尾 A(n, n) は 0 です。割り算を使わないので任意の正の法で使えます。"],
      omissions: ["n は 20 までにしています。"],
    }),
    variant(SQ, "bernoulli_numbers", G_TABLE, {
      title: "Bernoulli 数 B(0..n)", keywords: "bernoulli number Bernoulli数 ベルヌーイ数 冪乗和",
      fields: [numField("n", "n", "0〜30。"), SMOD],
      stageNote: "Σ_{k=0}^{i} C(i+1, k)·B(k) = 0 から B(i) を順に決める",
      resultLabels: {list: "B(0..n)", value: "B(n)"},
      examples: [
        {name: "C++ の使用例（mod 101 で B(0..2)）", input: {n: 2, modulus: "101"}},
        {name: "B(0..12) mod 998244353", input: {n: 12, modulus: "998244353"}},
        {name: "逆元が足りる最大（mod 7 で n = 5）", input: {n: 5, modulus: "7"}},
      ],
      points: ["Σ_{k=0}^{i} C(i+1, k)·B(k) = 0（i ≥ 1）なので、B(i) = −(Σ_{k<i} C(i+1, k)·B(k)) / (i+1)。B(1) = −1/2 の規約で、B(0..n) を O(n²) で求めます。",
        "冪乗和 Σ_{x<m} x^p を Bernoulli 数で表す（Faulhaber の公式）のに使います。3 以上の奇数番目は 0 です。",
        "C++ は FactorialTable(n + 1) を作るので、(n+1)! が法で逆元を持つ必要があります（素数 p なら n + 1 < p）。持たなければ domain_error です。"],
      omissions: ["n は 30 までにしています。"],
    }),
    variant(SQ, "narayana", G_TABLE, {
      title: "Narayana 数 N(n, k)（山の数で括弧列を分ける）", keywords: "narayana number Narayana数 ナラヤナ数 Dyck 山 括弧列",
      fields: [numField("bound", "前計算の上限 max_n", "0〜60。"), SMOD, numField("n", "n", "整数（max_n を超えると out_of_range）。"), numField("k", "k", "整数。")],
      stageNote: "FactorialTable を作り、C(n, k) · C(n, k−1) · (1/n) を計算する",
      resultLabels: {value: "narayana(table, n, k)"},
      examples: [
        {name: "C++ の使用例（N(5, 3) = 20）", input: {bound: 5, modulus: "998244353", n: 5, k: 3}},
        {name: "N(0, 0) = 1", input: {bound: 0, modulus: "998244353", n: 0, k: 0}},
        {name: "k > n は 0", input: {bound: 6, modulus: "998244353", n: 4, k: 5}},
      ],
      points: ["N(n, k) = (1/n)·C(n, k)·C(n, k−1)：n 組の括弧列（Dyck 路）で山「()」がちょうど k 個のものの数です。k について足すと Catalan 数 C_n。",
        "FactorialTable を受け取ります。n が max_n を超えると out_of_range、表の構築で max_n! が逆元を持たなければ domain_error です。",
        "N(0, 0) = 1。n ≤ 0、k ≤ 0、k > n は 0 です。"],
      omissions: ["前計算の上限は 60 までにしています。"],
    }),
    variant(SQ, "stirling_transform", G_TRANS, {
      title: "Stirling 変換とその逆", keywords: "stirling transform Stirling変換 第2種 指数型母関数 Bell",
      fields: [SEQ("数列 a[0..]"), choiceField("direction", "向き", [["forward", "Stirling 変換 Σ S(n,k)·a[k]"], ["inverse", "逆変換 Σ s(n,k)·a[k]"]]), SMOD],
      stageNote: "Stirling 数の表の n 行目と a を掛けて足し、b[n] を作る",
      resultLabels: {b: "結果 b"},
      examples: [
        {name: "C++ の使用例（1, 1, 1, 1, 1 → Bell 数）", input: {a: ["1", "1", "1", "1", "1"], direction: "forward", modulus: "998244353"}},
        {name: "逆変換で Bell 数から 1 に戻す", input: {a: ["1", "1", "2", "5", "15"], direction: "inverse", modulus: "998244353"}},
        {name: "合成数の法 12", input: {a: ["3", "-1", "4", "1", "5", "9"], direction: "forward", modulus: "12"}},
      ],
      points: ["b[n] = Σ_k S(n, k)·a[k]（S は第 2 種）。指数型母関数では B(x) = A(e^x − 1) にあたり、a = 1, 1, … を変換すると Bell 数です。",
        "逆変換は符号付き第 1 種 s(n, k) で b[n] = Σ_k s(n, k)·a[k]（A(x) = B(log(1 + x))）。2 つの表は互いに逆行列です。",
        "C++ は Stirling 数の三角表を作って O(n²) で掛けて足します。割り算を使わないので任意の正の法で使えます。"],
      omissions: ["数列は 16 項までにしています。"],
    }),
    variant(SQ, "binomial_transform", G_TRANS, {
      title: "二項変換とその逆", keywords: "binomial transform 二項変換 Pascal 差分",
      fields: [SEQ("数列 a[0..]"), choiceField("direction", "向き", [["forward", "二項変換 Σ C(n,k)·a[k]"], ["inverse", "逆変換 Σ (−1)^(n−k) C(n,k)·a[k]"]]), SMOD],
      stageNote: "Pascal の三角形の n 行目と a を掛けて足し（逆は符号を交互に）、b[n] を作る",
      resultLabels: {b: "結果 b"},
      examples: [
        {name: "C++ の使用例（1, 2, 3, 4）", input: {a: ["1", "2", "3", "4"], direction: "forward", modulus: "998244353"}},
        {name: "逆変換で戻す", input: {a: ["1", "3", "8", "20"], direction: "inverse", modulus: "998244353"}},
        {name: "合成数の法 10", input: {a: ["7", "7", "7", "7", "7"], direction: "forward", modulus: "10"}},
      ],
      points: ["b[n] = Σ_k C(n, k)·a[k]。指数型母関数では B(x) = e^x·A(x) にあたります。",
        "逆変換 a[n] = Σ_k (−1)^(n−k) C(n, k)·b[k] は差分を n 回とる操作で、多項式の値の列なら次数より先は 0 になります。",
        "C++ は PascalBinomial（足し算だけ）で O(n²)。合成数の法でも使えます。"],
      omissions: ["数列は 16 項までにしています。"],
    }),
    variant(SQ, "factorial_basis", G_TRANS, {
      title: "冪基底と階乗冪基底の変換", keywords: "factorial basis falling rising factorial 下降階乗 上昇階乗 基底変換 Stirling",
      fields: [choiceField("kind", "変換", Object.entries(SQ.BASIS).map(([k, v]) => [k, v[0]])), SEQ("係数 a[0..]（次数の低い順）"), SMOD],
      stageNote: "a[k] に Stirling 数の k 行目を掛け、b[0..k] へ配る",
      resultLabels: {b: "結果 b（次数の低い順）"},
      examples: [
        {name: "C++ の使用例（x² = x(x−1) + x）", input: {kind: "power_to_falling", a: ["0", "0", "1"], modulus: "998244353"}},
        {name: "x³ を上昇階乗で", input: {kind: "power_to_rising", a: ["0", "0", "0", "1"], modulus: "998244353"}},
        {name: "x(x−1)(x−2) を冪に戻す", input: {kind: "falling_to_power", a: ["0", "0", "0", "1"], modulus: "998244353"}},
      ],
      points: ["x^k = Σ_j S(k, j)·x(x−1)⋯(x−j+1)（第 2 種）なので、冪の係数 a[k] を S(k, j) 倍して下降階乗の係数 b[j] へ配ります。上昇階乗では (−1)^(k−j) を掛けます。",
        "逆向きは第 1 種：下降階乗 = Σ_j s(k, j)·x^j（符号付き）、上昇階乗 = Σ_j c(k, j)·x^j（符号なし）。",
        "階乗冪の基底は差分・和分と相性がよく、Σ_{x<n} x(x−1)⋯(x−j+1) = n(n−1)⋯(n−j) / (j+1) で冪乗和を求められます。C++ は表を作って O(n²)。"],
      omissions: ["係数は 16 個までにしています。"],
    }),
    variant(SQ, "binomial_prefix_sum", G_BINOM, {
      title: "二項係数の累積和 Σ_{j≤k} C(n, j)", keywords: "binomial prefix sum 二項係数 累積和 Pascal 部分和",
      fields: [numField("bound", "前計算の上限 max_n", "0〜30（負は invalid_argument）。"), SMOD],
      ops: {prefix: OPS([["n", "n"], ["k", "k"]], "Σ_{j=0}^{k} C(n, j) を返す prefix(n, k)"), sum: OPS([["n", "n"], ["l", "l"], ["r", "r"]], "Σ_{l≤j<r} C(n, j) を返す sum(n, l, r)")},
      addHint: "操作は 8 個までです。引数は 0〜1000（n が max_n を超えると out_of_range）。",
      stageNote: "Pascal の三角形を作り各行の累積和を持つ。問い合わせは表を 1 回か 2 回読む",
      examples: [
        {name: "C++ の使用例（max_n = 5、prefix(5, 2)）", input: {bound: 5, modulus: "998244353", ops: [["prefix", 5, 2]]}},
        {name: "区間の和と端", input: {bound: 8, modulus: "998244353", ops: [["sum", 8, 2, 5], ["sum", 8, 0, 100], ["prefix", 8, 100], ["sum", 8, 5, 5]]}},
        {name: "合成数の法 12", input: {bound: 10, modulus: "12", ops: [["prefix", 10, 4], ["sum", 10, 3, 7]]}},
      ],
      points: ["BinomialPrefixSum(max_n, 法) は PascalBinomial の各行を累積和にした表で、prefix(n, k) は表を 1 回、sum(n, l, r) は 2 回読んで引きます（半開区間 [l, r)）。",
        "k ≥ n は n に切り詰め（行の和 2^n）、r は n + 1 に切り詰めます。n < 0、k < 0、l ≥ r は 0 です。",
        "足し算だけで作るので合成数の法でも使えます。構築 O(max_n²)、問い合わせ O(1)。"],
      omissions: ["前計算の上限は 30 までにしています。"],
    }),
    variant(SQ, "lagrange_inversion", G_TRANS, {
      title: "Lagrange 反転 [x^n] F(g)（g = x·φ(g)）", keywords: "lagrange inversion Lagrange反転 逆関数 形式的冪級数 木の数え上げ",
      fields: [numField("n", "n", "0〜30。"), strsField("phi", "φ(t) の係数（低い順）", "0〜31 個。int の整数。"), strsField("f", "F(t) の係数（低い順）", "0〜31 個。int の整数。")],
      stageNote: "φ(t)^n を mod t^n まで作り、Σ_i i·F[i]·[t^(n−i)] φ^n を n で割る",
      resultLabels: {value: "[x^n] F(g(x))"},
      examples: [
        {name: "C++ の使用例（φ = (1+t)²、F = t → Catalan 数 14）", input: {n: 4, phi: ["1", "2", "1"], f: ["0", "1"]}},
        {name: "順序木（φ = 1/(1−t)、F = t → C_4 = 14）", input: {n: 5, phi: ["1", "1", "1", "1", "1", "1"], f: ["0", "1"]}},
        {name: "n = 0 は F の定数項", input: {n: 0, phi: ["1", "1"], f: ["7", "1"]}},
      ],
      points: ["g = x·φ(g) を満たす冪級数 g について、[x^n] F(g) = (1/n) [t^(n−1)] F'(t)·φ(t)^n = (1/n) Σ_i i·F[i]·[t^(n−i)] φ(t)^n（n ≥ 1）。",
        "φ = (1+t)² なら g は「各頂点の子が 0〜2 個で左右を区別する木」、F = t のとき [x^n] g は Catalan 数です。",
        "C++ は fps_pow（log と exp、NTT）で φ^n を O(n log n) で作ります。φ(0) = 0 のときは冪が先頭の 0 だけずれます。n = 0 は F[0]（F が空なら 0）です。" + P998],
      omissions: ["n は 30 までにしています。φ^n は素朴な多項式の掛け算で作ります（値は同じです）。"],
    }),
    variant(SQ, "shift_sample_points", G_TRANS, {
      title: "標本点のずらし f(0..n−1) → f(first..)", keywords: "shift of sampling points 標本点 シフト 補間 多点評価 Lagrange",
      fields: [strsField("samples", "f(0), f(1), …, f(n−1)", "0〜16 個。int の整数。"), strField("first", "first", "−2^63〜2^63 − 1。"), numField("count", "count", "0〜16。")],
      stageNote: "次数 < n の多項式を f(0..n−1) で決め、x = first, first+1, … の値を Lagrange の式で求める",
      resultLabels: {values: "f(first), f(first+1), …"},
      examples: [
        {name: "C++ の使用例（x² の 0, 1, 4 から f(3..5)）", input: {samples: ["0", "1", "4"], first: "3", count: 3}},
        {name: "負の first（法で回る）", input: {samples: ["1", "2", "4", "8"], first: "-2", count: 4}},
        {name: "標本点が無い（0 を返す）", input: {samples: [], first: "5", count: 3}},
      ],
      points: ["n 個の値 f(0..n−1) から次数 n−1 以下の多項式がただ 1 つ決まります。f(x) = Σ_i f(i)·Π_{j≠i} (x − j)/(i − j)。",
        "C++ は補間（polynomial_interpolation）と多点評価を NTT で行い O((n + count) log²)。x は mod 998244353 で数えるので first は法で回ります。",
        "count = 0 は空、標本点が無いときは 0 を count 個返します。" + P998],
      omissions: ["標本点と count は 16 個までにしています。各点を Lagrange の式で直接計算します（値は同じです）。"],
    }),
    variant(SQ, "combinatorial_transforms", G_TRANS, {
      title: "Lah 変換・Euler 変換とその逆", keywords: "lah transform euler transform Lah変換 Euler変換 多重集合 無向 構造",
      fields: [choiceField("kind", "変換", Object.entries(SQ.CT)), strsField("a", "数列 a[0..]", "0〜20 個。int の整数。")],
      stageNote: "Lah は Lah 数 L(i, j) を掛けて足す（畳み込み）。Euler は Π(1 − x^k)^(−a[k]) の log をとって exp する",
      resultLabels: {b: "結果 b"},
      examples: [
        {name: "C++ の使用例（Lah：0, 1, 1, 1, 1, 1）", input: {kind: "lah", a: ["0", "1", "1", "1", "1", "1"]}},
        {name: "C++ の使用例（Euler：0, 1, 1, 1, 1, 1 → 分割数）", input: {kind: "euler", a: ["0", "1", "1", "1", "1", "1"]}},
        {name: "C++ の使用例（逆 Euler：分割数 → 1）", input: {kind: "euler_inverse", a: ["1", "1", "2", "3", "5", "7"]}},
        {name: "逆 Lah で戻す", input: {kind: "lah_inverse", a: ["0", "1", "3", "13", "73", "501"]}},
      ],
      points: ["Lah 変換 b[i] = Σ_j L(i, j)·a[j]、L(i, j) = C(i−1, j−1)·i!/j!（i 要素を j 個の空でない順序つきの列に分ける方法）。逆は (−1)^(i−j) を掛けます。",
        "Euler 変換 Σ b[n] x^n = Π_{k≥1} (1 − x^k)^(−a[k])：大きさ k の部品が a[k] 種類あるとき、部品の多重集合の数です。a = 0, 1, 1, … なら分割数。",
        "C++ は Lah を NTT の畳み込み 1 回で、Euler を log（約数ごとに d·a[d] を配って i で割る）と exp で O(n log n)。Euler は a[0] = 0、逆 Euler は a[0] = 1 が必要で、違えば invalid_argument です。" + P998],
      omissions: ["数列は 20 項までにしています。畳み込みと exp・log は素朴な O(n²) で計算します（値は同じです）。"],
    }),
  ];
  const STR_MODES = !ST ? [] : [
    variant(ST, "prime_power_binomial", G_BINOM, {
      title: "任意の法での二項係数（素冪に分けて CRT）", keywords: "binomial coefficient prime power arbitrary modulus 任意mod 二項係数 CRT Lucas 素冪",
      fields: [strField("modulus", "法 m", "1〜2^64 − 1（0 は invalid_argument）。素冪の表の大きさの合計が 2·10^6 を超えると length_error。"),
        strField("n", "n", "0〜2^64 − 1。"), strField("k", "k", "0〜2^64 − 1。")],
      stageNote: "m を素冪 q = p^e に分け、各 q で p を除いた階乗の積と p の指数から C(n, k) mod q を求めて、CRT で合わせる",
      resultLabels: {value: "choose(n, k)"},
      examples: [
        {name: "C++ の使用例（mod 72 で C(100, 30)）", input: {modulus: "72", n: "100", k: "30"}},
        {name: "mod 10^6 で C(10^12, 5·10^11)", input: {modulus: "1000000", n: "1000000000000", k: "500000000000"}},
        {name: "mod 1 は 0", input: {modulus: "1", n: "10", k: "3"}},
        {name: "素数の法 13（C(1000, 7)、Lucas と同じ値）", input: {modulus: "13", n: "1000", k: "7"}},
      ],
      points: ["m = Π q_i（q_i = p^e）に分け、C(n, k) mod q_i を求めて中国剰余定理で合わせます。係数 (m/q)·((m/q)^(−1) mod q) は mod q で 1、ほかの素冪で 0 です。",
        "C(n, k) の p の指数は Legendre の公式 v_p(n!) − v_p(k!) − v_p((n−k)!)。e 以上なら mod q で 0 です。",
        "p を除いた階乗 (n!)_p は、q までの p と互いに素な数の積の表 prefix で (n!)_p = prefix[q]^(n/q)·prefix[n mod q]·((n/p)!)_p と再帰します（Granville の方法）。",
        "構築は素冪の表で O(Σ q)、問い合わせは O(素冪の数 × log n)。k > n は 0 です。"],
      omissions: ["法の素因数分解は 2·10^6 未満の試し割りで行います（C++ は 64 ビットの Pollard–Rho）。それより大きい素因数があれば、どちらも length_error です。"],
    }),
    variant(ST, "large_factorial", G_BINOM, {
      title: "大きな n の階乗 n! mod p", keywords: "large factorial mod p 巨大 階乗 Wilson 多点評価 sqrt",
      fields: [strField("n", "n", "0〜2^64 − 1。"), numField("p", "素数 p", "2〜2·10^9 の素数（ほかは invalid_argument）。")],
      stageNote: "n ≥ p は 0。Wilson の定理で n を (p−1)/2 以下に寄せ、幅 √n のブロックの積 P(i·b) を掛ける",
      resultLabels: {value: "large_factorial_mod(n, p)"},
      examples: [
        {name: "C++ の使用例（1000! mod 1009）", input: {n: "1000", p: 1009}},
        {name: "10^6! mod 998244353", input: {n: "1000000", p: 998244353}},
        {name: "(p−2)! ≡ 1（Wilson の定理）", input: {n: "1000000005", p: 1000000007}},
        {name: "n ≥ p は 0", input: {n: "18446744073709551615", p: 1000000007}},
      ],
      points: ["n ≥ p なら n! は p を含むので 0。n > (p−1)/2 なら Wilson の定理 (p−1)! ≡ −1 から n! ≡ (−1)^(m+1) / m!（m = p−1−n）に寄せます。",
        "幅 b = ⌊√n⌋ の多項式 P(x) = (x+1)(x+2)⋯(x+b) を作り、x = 0, b, 2b, … で多点評価すると各ブロックの積が出ます。残り n mod b 個は 1 つずつ掛けます。",
        "C++ は積の木と剰余の木（大きい所は NTT の畳み込み）で O(√n log² n)。p は int に収まる素数です。"],
      omissions: ["図では（寄せた後の）n を 10^6 までにして、各ブロックの積を直接掛けます（値は同じです）。"],
    }),
    variant(ST, "q_binomial", G_BINOM, {
      title: "q 二項係数・q 階乗 mod p", keywords: "q binomial q-analog q二項係数 q階乗 Gauss binomial q-Lucas",
      fields: [numField("p", "素数 p", "2〜2·10^6 の素数（素数でなければ invalid_argument、大きすぎると length_error）。"), strField("q", "q", "−2^63〜2^63 − 1（mod p に直します）。"),
        strField("n", "n", "0〜2^64 − 1。"), strField("k", "k", "0〜2^64 − 1。")],
      stageNote: "q mod p の位数（[i]_q が 0 になる周期）まで [i]_q! の表を作り、q-Lucas の定理で C(n / 周期, k / 周期) × C_q(n mod 周期, k mod 周期)",
      resultLabels: {value: "q 二項係数 C_q(n, k)", factorial: "[n]_q!", period: "zero_period()"},
      examples: [
        {name: "C++ の使用例（p = 7、q = 2、C_q(8, 3)）", input: {p: 7, q: "2", n: "8", k: "3"}},
        {name: "q ≡ 1 は普通の二項係数（Lucas）", input: {p: 13, q: "14", n: "100", k: "30"}},
        {name: "q ≡ 0 はいつも 1", input: {p: 5, q: "10", n: "6", k: "2"}},
        {name: "巨大な n（p = 1009、q = 3、C_q(10^12, 173)）", input: {p: 1009, q: "3", n: "1000000000000", k: "173"}},
      ],
      points: ["[i]_q = 1 + q + … + q^(i−1)、[n]_q! = [1]_q⋯[n]_q、C_q(n, k) = [n]_q! / ([k]_q! [n−k]_q!)。q → 1 で普通の二項係数です。",
        "q ≢ 0, 1 なら [i]_q ≡ 0 になるのは i が q の位数 d の倍数のときだけ。q-Lucas の定理 C_q(n, k) ≡ C(⌊n/d⌋, ⌊k/d⌋)·C_q(n mod d, k mod d) で巨大な n を扱えます。",
        "q ≡ 1 なら Lucas の定理（周期 p）、q ≡ 0 なら [i]_q = 1 なのでいつも 1（周期 0）。構築 O(p)、問い合わせ O(log_p n)。"],
      omissions: ["[i]_q と [i]_q! の表は先頭 16 個と末尾 4 個だけ見せます。"],
    }),
    variant(ST, "stirling_small_prime", G_TABLE, {
      title: "小さな素数を法とする巨大な n の Stirling 数", keywords: "stirling number small prime modulus Lucas 巨大 第1種 第2種 周期",
      fields: [numField("p", "素数 p", "2〜1409 の素数（素数でなければ invalid_argument、p × p の表が予算を超えると length_error）。"),
        strField("n", "n", "0〜2^64 − 1。"), strField("k", "k", "0〜2^64 − 1。")],
      stageNote: "第 1 種は x^(n) ≡ (x^p − x)^⌊n/p⌋ · x^(n mod p) の展開、第 2 種は S(k+t, k) の周期性と Lucas の定理を使う",
      resultLabels: {first: "first(n, k)", signed: "first(n, k, true)", second: "second(n, k)"},
      examples: [
        {name: "C++ の使用例（p = 5、n = 10^12 + 3、k = 3）", input: {p: 5, n: "1000000000003", k: "3"}},
        {name: "小さな n で表と同じ値（p = 7、n = 10、k = 4）", input: {p: 7, n: "10", k: "4"}},
        {name: "p = 2（偶奇）", input: {p: 2, n: "1000000", k: "500000"}},
      ],
      points: ["上昇階乗 x^(n) = x(x+1)⋯(x+n−1) = Σ c(n, k) x^k。mod p では x^(p) ≡ x^p − x なので x^(n) ≡ (x^p − x)^q · x^(r)（n = qp + r）。二項展開の係数は Lucas の定理で求めます。",
        "第 2 種 S(r + t, r) は t について周期 p−1 を持ち、S(n, k) ≡ S(r + v, r)·C(⌊k/p⌋ + u, u)（k = ⌊k/p⌋p + r、n − k = u(p−1) + v、r > 0）。r = 0 なら v = 0 のときだけ C(⌊k/p⌋ + u − 1, u)。",
        "構築は p × p の表で O(p²)、問い合わせは Lucas の定理で O(log_p n)。符号付きは (−1)^(n−k) を掛けます。"],
      omissions: ["p が大きいときは、表の行のうち使うマスのまわり 21 個だけ見せます。"],
    }),
    variant(ST, "unlabeled_trees", G_TABLE, {
      title: "ラベルなし木の数（根付き・根なし）", keywords: "unlabeled tree count rooted unrooted Otter ラベルなし木 同型 根付き木",
      fields: [numField("n", "頂点数の上限 n", "0〜40（2000 を超えると length_error）。")],
      stageNote: "根付き木 a(v) を Euler 変換の漸化式で、根なし木 t(v) を Otter の式で、v = 1〜n の順に求める",
      resultLabels: {rooted: "根付き a(n)", unrooted: "根なし t(n)"},
      examples: [
        {name: "C++ の使用例（n = 8）", input: {n: 8}},
        {name: "n = 40（多倍長）", input: {n: 40}},
        {name: "n = 0", input: {n: 0}},
      ],
      points: ["根付き木の数 a は A(x) = x·Π_k (1 − x^k)^(−a(k))（根の子の多重集合）を満たし、a(v) = (1/(v−1)) Σ_{k<v} (Σ_{d|k} d·a(d))·a(v−k) で求まります。",
        "根なし木は Otter の式 t(v) = a(v) − (Σ_k a(k)a(v−k) − [v 偶数] a(v/2)) / 2（中心の辺で 2 つの根付き木をつなぐ数え過ぎを引く）。",
        "値は指数的に大きくなるので C++ は多倍長整数（BigInt）で O(n²) 回の掛け算をします。"],
      omissions: ["n は 40 までにしています。"],
    }),
  ];
  const YOUNG_MODES = !ST ? [] : [
    variant(ST, "young_tableaux", G_YOUNG, {
      title: "Young 図形と標準盤の列挙", keywords: "young diagram tableau standard Young図形 標準盤 共役 列挙",
      fields: [strsField("shape", "Young 図形の行の長さ（上から）", "正で上から広い順（非増加）。マスは 10 個まで。")],
      stageNote: "1, 2, …, n を順に、入れられる一番上の行の右端へ入れる深さ優先探索で標準盤を列挙する",
      resultLabels: {count: "標準盤の数", conjugate: "共役（列の長さ）"},
      examples: [
        {name: "C++ の使用例（(3, 2)）", input: {shape: ["3", "2"]}},
        {name: "階段 (3, 2, 1)", input: {shape: ["3", "2", "1"]}},
        {name: "1 列 (1, 1, 1, 1)", input: {shape: ["1", "1", "1", "1"]}},
        {name: "空の図形", input: {shape: []}},
      ],
      points: ["Young 図形は行の長さが上から広い順（非増加）に並んだマスの集まり。正でない行や広くなる行は invalid_argument です。",
        "標準盤は 1〜n を各行（左から右）・各列（上から下）で増えるように入れたもの。数 i は「上の行が自分の行より長い」行の右端にしか置けません。",
        "C++ の enumerate_standard_young_tableaux は盤をコールバックに渡し、false で止められます（盤が 10^5 個を超えると length_error）。共役は行と列を入れ替えた図形です。"],
      omissions: ["マスは 10 個まで、図にする盤は最初の 24 個までにしています。"],
    }),
    variant(ST, "hook_length", G_YOUNG, {
      title: "フック長公式・フック内容公式", keywords: "hook length formula hook content Young 標準盤 半標準盤 フック長",
      fields: [strsField("shape", "Young 図形の行の長さ（上から）", "正で非増加。マスは 60 個まで。"),
        strField("modulus", "法（standard_young_tableaux_count_mod）", "1〜2^64 − 1（0 は invalid_argument）。"),
        strField("alphabet", "文字の数 N（半標準盤）", "0〜2^64 − 1。")],
      stageNote: "各マスのフック長を求め、n! / Π h（標準盤）と Π (N + c − r) / Π h（半標準盤）を計算する",
      resultLabels: {count: "標準盤の数", mod: "標準盤の数 mod 法", semistandard: "半標準盤の数"},
      examples: [
        {name: "C++ の使用例（(3, 2)、mod 4、N = 3）", input: {shape: ["3", "2"], modulus: "4", alphabet: "3"}},
        {name: "正方形 (4, 4, 4, 4)", input: {shape: ["4", "4", "4", "4"], modulus: "1000000007", alphabet: "5"}},
        {name: "文字が行数より少ない（0 個）", input: {shape: ["2", "2", "2"], modulus: "998244353", alphabet: "2"}},
      ],
      points: ["マス (r, c) のフック長 = 右の腕 + 下の脚 + 1。標準盤の数は f^λ = n! / Π h（フック長公式）です。",
        "1〜N で行は広義増加・列は狭義増加の半標準盤の数は Π (N + c − r) / Π h（Stanley のフック内容公式）。N が行数より少なければ 0。",
        "C++ は n! / Π h を素因数の指数で計算するので、mod 版は法が合成数でも割り算なしで求まります（多倍長版は BigInt）。"],
      omissions: ["マスは 60 個までにしています。値は多倍長整数で直接 n! / Π h を計算します（値は同じです）。"],
    }),
    variant(ST, "rsk", G_YOUNG, {
      title: "RSK 対応（語 → 2 つの盤）と逆対応", keywords: "RSK Robinson Schensted Knuth 行挿入 bumping Young 盤 最長増加部分列",
      fields: [strsField("word", "語（整数の列）", "0〜16 個。−2^63〜2^63 − 1。")],
      stageNote: "各文字を挿入盤 P に行挿入し（大きい数をはじき出して下の行へ）、止まったマスの位置の記録盤 Q に番号を書く",
      resultLabels: {P: "挿入盤 P", Q: "記録盤 Q", shape: "形"},
      examples: [
        {name: "C++ の使用例（3 1 4 1 5）", input: {word: ["3", "1", "4", "1", "5"]}},
        {name: "減少列（1 列になる）", input: {word: ["5", "4", "3", "2", "1"]}},
        {name: "同じ値を含む", input: {word: ["2", "2", "1", "2", "1", "3"]}},
      ],
      points: ["行挿入：行の中で x より大きい最初の数（upper_bound）を x で置き換え、はじき出した数を次の行へ。重複した値は同じ行で右に並びます（P は半標準盤、Q は標準盤）。",
        "語と（同じ形の P, Q）の組は一対一に対応し、逆は Q の最大の番号のマスから外して逆向きにはじき戻します（行で自分より小さい最後の数と入れ替え）。",
        "P の 1 行目の長さは最長の広義増加部分列の長さ、行数は最長の狭義減少部分列の長さです（Schensted）。"],
      omissions: ["語は 16 文字までにしています。"],
    }),
    variant(ST, "bounded_monotone", G_YOUNG, {
      title: "上下の境界つき単調列の数（格子路）", keywords: "bounded monotone sequence lattice path corridor 単調列 格子路 境界",
      fields: [strsField("lower", "下限 lo[0..n−1]", "0〜16 個（−2^63〜2^63 − 1）。"), strsField("upper", "上限 hi[0..n−1]", "下限と同じ個数（違えば invalid_argument）。"),
        choiceField("strict", "単調の種類", [["0", "広義増加 x_0 ≤ x_1 ≤ …"], ["1", "狭義増加 x_0 < x_1 < …"]])],
      stageNote: "境界を詰め、値ごとの通り数 f_i(v) = Σ_{u≤v} f_(i−1)(u) を i = 0, 1, … の順に作る（mod 998244353）",
      resultLabels: {count: "数（mod 998244353）"},
      examples: [
        {name: "C++ の使用例（lo = 0 1 1 2、hi = 2 3 4 4）", input: {lower: ["0", "1", "1", "2"], upper: ["2", "3", "4", "4"], strict: "0"}},
        {name: "狭義増加（1〜6 から 4 個を選ぶ＝C(6, 4)）", input: {lower: ["1", "1", "1", "1"], upper: ["6", "6", "6", "6"], strict: "1"}},
        {name: "作れない（詰めると下限 > 上限）", input: {lower: ["3", "0"], upper: ["5", "2"], strict: "0"}},
      ],
      points: ["lo[i] ≤ x_i ≤ hi[i] の広義増加列は、右と上へ進む格子路のうち通路の中を通るものと一対一です。狭義増加は x_i − i を考えれば広義増加になります。",
        "下限は左から max、上限は右から min で詰めても数は変わりません。詰めて下限 > 上限の所があれば 0 です。",
        "C++ は通路を分割統治し、通路が広い所は二項係数の畳み込み（NTT）で辺から辺へ値を運んで O((n + 値の幅) log²) です。小さい所は直接 DP します。"],
      omissions: ["列は 16 個、値の幅は 40 までにしています。値ごとの DP で同じ数を求めます。"],
    }),
  ];

  const modes = [...CORE_MODES.slice(0, 6), ...SEQ_MODES.filter(m => m.id === "binomial_prefix_sum"), ...STR_MODES.filter(m => m.menuGroup === G_BINOM),
    CORE_MODES[6], ...SEQ_MODES.filter(m => m.menuGroup === G_ORBIT),
    ...SEQ_MODES.filter(m => m.menuGroup === G_TABLE), ...STR_MODES.filter(m => m.menuGroup === G_TABLE),
    ...SEQ_MODES.filter(m => m.menuGroup === G_TRANS), ...YOUNG_MODES];
  Viewer.start({folder: "combinatorics", category: "combinatorics", categoryName: "組合せ論", groupId: "math", groupName: "数学", defaultMode: "factorial", modes});
})();
