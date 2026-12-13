/* 線形代数（linear_algebra）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 5 件（Matrix・行列積・行列累乗・Gauss–Jordan・XOR 基底）は model.js（LinearAlgebraModel）の場面を共通の枠に載せ、
 * linear_algebra_extensions・transform_a・b_16_20 から移した 21 件は field_model.js（LinearAlgebraField、体の上の 12 件）と
 * integer_model.js（LinearAlgebraInteger、整数・半環・組合せの 9 件）を使う。
 * この 2 つのモデルは C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめている。
 * 行列木定理（matrix_tree.hpp）は graph_combinatorics/matrix_tree.hpp と同じ API なので、グラフの組合せ構造のページ（#trees）で扱う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, LinearAlgebraModel, LinearAlgebraField, LinearAlgebraInteger */
(function () {
  "use strict";
  const F = Figures, M = LinearAlgebraModel;
  const LF = typeof LinearAlgebraField === "object" ? LinearAlgebraField : null, LI = typeof LinearAlgebraInteger === "object" ? LinearAlgebraInteger : null;
  const docs = name => `../../docs/linear_algebra/${name}.md`, code = name => `../../linear_algebra/${name}.hpp`;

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
          // 998244353 の値や多項式でも途中で折り返さないよう、列の幅を一番長い値に合わせる
          const longest = Math.max(...panel.strip.map(v => String(v).length * 10), ...(panel.labels || []).map(v => String(v).length * 7.5));
          const strips = target.querySelectorAll(".strip"), row = strips[strips.length - 1];
          if (row && longest + 18 > 44) row.style.gridTemplateColumns = `repeat(var(--cols), minmax(${Math.min(260, Math.ceil(longest + 18))}px, 1fr))`;
        }
      } else if (panel.grid) {
        if (!panel.grid.length) empty(panel.empty || "空の行列（0×0）です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND = [["now", "この手順で決めた値・注目する所"], ["changed", "前の手順から変わった値"]];
  const fmt = x => (typeof x === "number" ? (Object.is(x, -0) ? "0" : Number.isInteger(x) && Math.abs(x) < 1e15 ? String(x) : String(Number(x.toPrecision(6)))) : String(x));
  const show = m => m.data.map(r => r.map(fmt));
  const rowsText = m => (m.rows ? m.data.map(r => r.map(fmt).join(" ")).join("; ") : "（0×0）");
  const fail = (kind, why) => { throw new Error(`${why}（C++ は ${kind} を投げます）。`); };
  const binary = (x, width) => BigInt(x).toString(2).padStart(width, "0");

  // ---- 基本の 5 件（model.js の場面を手順にする）-------------------------------------------
  // 行列欄（1 行が 1 つの行）を model.js の入力（行数・列数と空白区切りの値）に直す
  function shape(rows, name) {
    rows = rows || [];
    if (!Array.isArray(rows) || rows.some(r => !Array.isArray(r) || !r.length)) throw new Error(`${name}は 1 行に 1 つの行を空白区切りで書いてください。`);
    const cols = rows.length ? rows[0].length : 0;
    if (rows.some(r => r.length !== cols)) fail("invalid_argument", `${name}の行の長さがそろっていません（Matrix のコンストラクタ）`);
    if (rows.length > 5 || cols > 5) throw new Error(`図では${name}を 5×5 までにしています。`);
    return {rows: rows.length, cols, text: rows.map(r => r.join(" ")).join("\n")};
  }
  function coreInput(mode, input) {
    const raw = {mode, rows: "0", inner: "0", cols: "0", a: "", b: "", rhs: "", exponent: String(input.exponent === undefined ? "0" : input.exponent),
      modulus: String(input.modulus || (mode === "gauss" ? "real" : "integer")), epsilon: String(input.epsilon === undefined ? "1e-10" : input.epsilon),
      vectors: (input.vectors || []).join(" "), seed: String(input.seed === undefined ? "0" : input.seed), operation: String(input.operation || "max")};
    if (mode === "xor") return raw;
    const a = shape(input.a, "A");
    Object.assign(raw, {rows: String(a.rows), inner: String(a.cols), cols: String(a.cols), a: a.text});
    if (mode === "product") {
      const b = shape(input.b, "B");
      if (a.cols !== b.rows) fail("invalid_argument", `A の列数 ${a.cols} と B の行数 ${b.rows} が違います（matrix product dimension mismatch）`);
      Object.assign(raw, {cols: String(b.cols), b: b.text});
    }
    if (mode === "power" && a.rows !== a.cols) fail("invalid_argument", `正方行列ではありません（${a.rows}×${a.cols}。matrix power requires a square matrix）`);
    if (mode === "gauss") {
      const rhs = input.rhs || [];
      if (rhs.length !== a.rows) fail("invalid_argument", `b の長さ ${rhs.length} が A の行数 ${a.rows} と違います（linear system right-hand side dimension differs）`);
      raw.rhs = rhs.join(" ");
    }
    return raw;
  }
  const STAGES = {input: "入力", copy: "転置", term: "部分和", start: "開始", complete: "確定", done: "完了", pivot: "pivot 選択", swap: "行交換", normalize: "正規化",
    eliminate: "消去", skip: "自由列", select: "採用", square: "二乗", reduce: "消去", insert: "挿入", dependent: "従属", query: "問い合わせ"};
  function corePanels(mode, f, c) {
    if (mode === "matrix") return [
      {title: "A", grid: show(f.a), hot: f.cell ? [f.cell] : []},
      {title: "Aᵀ（転置）", grid: show(f.target), hot: f.cell ? [[f.cell[1], f.cell[0]]] : []},
      {title: "行優先の保存順（data()）", columns: ["位置", "行", "列", "値"], rows: c.a.data.flatMap((row, i) => row.map((v, j) => [String(i * c.a.cols + j), String(i), String(j), fmt(v)])),
        hot: f.cell ? [f.cell[0] * c.a.cols + f.cell[1]] : [], place: "details", empty: "要素はありません。"}];
    if (mode === "product") {
      const [i, j] = f.cell || [-1, -1], k = f.k;
      return [
        {title: "A", grid: show(f.a), hot: i < 0 ? [] : range(c.inner).filter(x => k === undefined || x <= k).map(x => [i, x])},
        {title: "B", grid: show(f.b), hot: j < 0 ? [] : range(c.inner).filter(x => k === undefined || x <= k).map(x => [x, j])},
        {title: "C = A·B", grid: show(f.out), hot: i < 0 ? [] : [[i, j]]},
        {title: i < 0 ? "内積の項" : `C(${i}, ${j}) の内積の項`, columns: ["k", "A(i, k)", "B(k, j)", "取り込んだか"], place: "details", empty: "行列が空です。",
          rows: i < 0 ? [] : range(c.inner).map(x => [String(x), fmt(c.a.data[i][x]), fmt(c.b.data[x][j]), f.stage === "complete" || (k !== undefined && x <= k) ? "✓" : ""]), hot: k === undefined ? [] : [k]}];
    }
    if (mode === "power") return [
      {title: `答え A^${f.used}`, grid: show(f.acc), hot: f.stage === "select" ? allCells(f.acc) : []},
      {title: `基底 A^${f.weight}`, grid: show(f.base), hot: f.stage === "square" ? allCells(f.base) : []},
      {title: "二分累乗の不変条件", columns: ["", "値"], rows: [["答え", `A^${f.used}`], ["基底", `A^${f.weight}`], ["残りの指数", String(f.remaining)], ["次のビット", String(f.bit)]], place: "details"}];
    if (mode === "gauss") {
      const hot = [];
      if (f.stage === "pivot" || f.stage === "swap" || f.stage === "normalize") for (let j = 0; j <= c.cols; ++j) hot.push([f.row, j]);
      if (f.stage === "eliminate") for (let j = 0; j <= c.cols; ++j) hot.push([f.target, j]);
      if (f.stage === "skip") for (let i = f.row; i < c.rows; ++i) hot.push([i, f.col]);
      const panels = [{title: "[A | b]（右端が右辺）", grid: show(f.r), colLabels: [...range(c.cols).map(j => `x${j}`), "b"], hot},
        {title: "pivot 列", columns: ["pivot 行", "変数の列"], rows: f.pivots.map((col, row) => [String(row), `x${col}`]), empty: "まだありません。"}];
      if (f.result) {
        const r = f.result;
        panels.push({title: "解", columns: ["", "値"], rows: r.status === "none" ? [["status", "no_solution（解なし）"]]
          : [["status", r.status === "unique" ? "unique（一意）" : "multiple（自由変数あり）"], ["particular", r.particular.map(fmt).join(" ")], ...r.basis.map((v, k) => [`nullspace_basis[${k}]`, v.map(fmt).join(" ")])]});
      }
      return panels;
    }
    const width = Math.max(4, ...[...c.vectors, c.seed, ...(f.value === undefined ? [] : [f.value])].map(v => BigInt(v).toString(2).length));
    const rows = [];
    if (f.value !== undefined) rows.push(["現在値", binary(f.value, width), String(f.value)]);
    if (f.candidate !== undefined) rows.push(["候補（XOR 後）", binary(f.candidate, width), String(f.candidate)]);
    for (let bit = 63; bit >= 0; --bit) if (f.pivots[bit]) rows.push([`pivot（ビット ${bit}）`, binary(f.pivots[bit], width), String(f.pivots[bit])]);
    const hot = f.bit === undefined ? [] : [rows.findIndex(r => r[0] === `pivot（ビット ${f.bit}）`)].filter(x => x >= 0);
    return [{title: "ビット表現（上位ビットから）", columns: ["", "二進表現", "整数"], rows, hot: [...(f.value === undefined ? [] : [0]), ...hot]},
      {title: "入力した値", columns: ["順", "値"], rows: f.prefix.map((v, i) => [String(i), String(v)]), hot: f.inputIndex === undefined ? [] : [f.inputIndex], place: "details", empty: "まだありません。"}];
  }
  const range = n => Array.from({length: n}, (_, i) => i);
  const allCells = m => m.data.flatMap((row, i) => row.map((_, j) => [i, j]));
  function coreRun(mode) {
    return input => {
      const out = M.run(coreInput(mode, input)), c = out.config;
      const steps = out.frames.map((f, i) => ({title: f.title, detail: f.description, op: i ? 0 : -1,
        state: mode === "xor" ? {rank: String(f.rank), 段階: STAGES[f.stage] || f.stage} : mode === "power" ? {used: String(f.used), remaining: String(f.remaining)}
          : mode === "gauss" ? {rank: String(f.rank), 段階: STAGES[f.stage] || f.stage} : {段階: STAGES[f.stage] || f.stage},
        panels: corePanels(mode, f, c), line: f.line, calls: f.calls}));
      const r = out.result;
      if (mode === "xor") return {steps, answers: {}, result: {value: String(r)}};
      if (mode === "gauss") return {steps, answers: {}, result: {status: {none: "no_solution（解なし）", unique: "unique（一意）", multiple: "multiple（自由変数あり）"}[r.status],
        rank: String(r.rank), particular: r.status === "none" ? "（空）" : r.particular.map(fmt).join(" ") || "（空）", basis: r.basis.length ? r.basis.map(v => v.map(fmt).join(" ")).join(" / ") : "（空）"}};
      return {steps, answers: {}, result: {matrix: rowsText(r)}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(id, menuGroup, def) {
    const model = def.integer ? LI : LF;
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id), run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const matField = (key, label, hint) => ({key, label, type: "matrix", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const M2 = rows => rows.map(r => r.map(String));
  const S = xs => xs.map(String);
  const G_BASIC = "行列と演算", G_SOLVE = "連立一次方程式・逆行列・部分空間", G_DET = "行列式・Pfaffian・パーマネント", G_POLY = "特性多項式・最小多項式・標準形",
    G_BLACK = "ブラックボックス線形代数", G_FIELD = "有限体の多項式";

  const MAT = "1 行に 1 つの行（値は空白区切り）。図では 5×5 まで。";
  const PRIME_OPTIONS = [["998244353", "998244353"], ["1000000007", "10^9 + 7"], ["101", "101"], ["97", "97"], ["17", "17"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"]];
  const MOD_PRIME = (api, extra = "") => choiceField("mod", "法 Mod（テンプレート引数、素数）", PRIME_OPTIONS, `${api}は素数の法が要ります（合成数は static_assert でコンパイルエラー）。${extra}`);
  const MOD_ANY = (api, extra = "") => choiceField("mod", "法 Mod（テンプレート引数）", [...PRIME_OPTIONS, ["12", "12（合成数）"], ["1", "1"]],
    `${api}は加算と乗算だけなので、1〜2·10^9 のどの法でもよい（合成数や 1 も可）。${extra}`);
  const MOD_REAL = (api) => choiceField("mod", "要素の型", [...PRIME_OPTIONS.map(([k, l]) => [k, `PrimeField<${l}>（${api}_mod<${l}>）`]), ["double", "double（epsilon つき）"]],
    "素数の法は *_mod<Mod>（int の行列を受け取る）。double は浮動小数点の版で、部分ピボット選択をします。");
  const V_OMIT = "図では行列を小さく（多くは 5×5 まで）、手順が 400 を超えると途中の表示を省きます。C++ に大きさの上限はありません（計算量の分だけ時間がかかります）。";
  const CORE_OMIT = "図では各次元を 5 まで、XOR 基底の値を 12 個までにしています。C++ に上限はありません。";

  const CORE_MODES = [
    core("matrix", G_BASIC, {
      name: "matrix", title: "行列 Matrix（転置・単位行列）", keywords: "matrix 行列 転置 transposed identity 行優先 row-major at",
      fields: [matField("a", "A", `long long の値。${MAT}`)],
      stageNote: "行優先（row-major）で 1 次元の配列に持ち、(i, j) は data[i·cols + j]",
      resultLabels: {matrix: "Aᵀ"},
      examples: [
        {name: "C++ の使用例（2×3）", input: {a: M2([[1, 2, 3], [4, 5, 6]])}},
        {name: "正方行列", input: {a: M2([[1, 2], [3, 4]])}},
        {name: "1 行", input: {a: M2([[7, 8, 9]])}},
        {name: "空の行列（0×0）", input: {a: []}},
      ],
      points: ["Matrix<T> は行と列の数と、行優先に並べた値の配列を持ちます。(i, j) 成分は data()[i·cols + j] です。",
        "transposed() は (i, j) を (j, i) に移した新しい行列、identity(n) は n×n の単位行列です。",
        "行の長さがそろわない初期化（vector<vector> や初期化子リスト）は invalid_argument、at(i, j) の範囲外は out_of_range です（operator() は assert だけ）。"],
      omissions: [CORE_OMIT],
    }),
    core("product", G_BASIC, {
      name: "matrix_product", title: "行列積 matrix_multiply / operator*", keywords: "matrix product 行列積 内積 matrix_vector_multiply overflow long long",
      fields: [matField("a", "A", `long long の値。${MAT}`), matField("b", "B", "A の列数と同じ行数。"),
        choiceField("modulus", "要素の型", [["integer", "long long（超過を調べる）"], ["998244353", "mod 998244353 の型"], ["17", "mod 17 の型"], ["12", "mod 12 の型（合成数）"], ["2", "mod 2 の型"], ["1", "mod 1 の型"]])],
      stageNote: "C(i, j) = Σ_k A(i, k)·B(k, j)。long long は積と和の超過を調べる",
      resultLabels: {matrix: "C = A·B"},
      examples: [
        {name: "C++ の使用例（2×3 と 3×2）", input: {a: M2([[1, 2, 3], [4, 5, 6]]), b: M2([[7, 8], [9, 10], [11, 12]]), modulus: "integer"}},
        {name: "A·B ≠ B·A", input: {a: M2([[0, 1], [0, 0]]), b: M2([[0, 0], [1, 0]]), modulus: "integer"}},
        {name: "mod 12 の型", input: {a: M2([[5, 7], [3, 11]]), b: M2([[2, 9], [4, 6]]), modulus: "12"}},
        {name: "long long の超過", input: {a: M2([["9223372036854775807"]]), b: M2([[2]]), modulus: "integer"}},
      ],
      points: ["A が n×m、B が m×p なら C は n×p で、C(i, j) は A の行 i と B の列 j の内積です。O(nmp)。",
        "A の列数と B の行数が違うと invalid_argument。long long などの標準整数は積と和が型を超えると overflow_error です（mod 型ならその型の演算）。",
        "matrix_vector_multiply(A, x) は行列とベクトルの積です（x の長さが列数と違えば invalid_argument）。"],
      omissions: [CORE_OMIT, "C++ はループを i, k, j の順に回します（C(i, j) に足す順は k の昇順で、図と同じです）。"],
    }),
    core("power", G_BASIC, {
      name: "matrix_power", title: "行列累乗 matrix_power", keywords: "matrix power 行列累乗 二分累乗 binary exponentiation fibonacci 漸化式",
      fields: [matField("a", "A（正方行列）", `long long の値。${MAT}`), strField("exponent", "exponent（uint64_t）", "0〜2^64 − 1。"),
        choiceField("modulus", "要素の型", [["integer", "long long（超過を調べる）"], ["998244353", "mod 998244353 の型"], ["17", "mod 17 の型"], ["12", "mod 12 の型（合成数）"], ["2", "mod 2 の型"], ["1", "mod 1 の型"]])],
      stageNote: "指数を 2 進で見て、ビットが 1 なら答えに基底を掛け、基底を二乗する",
      resultLabels: {matrix: "A^exponent"},
      examples: [
        {name: "C++ の使用例（Fibonacci、10 乗）", input: {a: M2([[1, 1], [1, 0]]), exponent: "10", modulus: "integer"}},
        {name: "0 乗は単位行列", input: {a: M2([[1, 1], [1, 0]]), exponent: "0", modulus: "integer"}},
        {name: "mod 998244353 で 2^64 − 1 乗", input: {a: M2([[1, 1], [1, 0]]), exponent: "18446744073709551615", modulus: "998244353"}},
        {name: "long long の超過", input: {a: M2([[1, 1], [1, 0]]), exponent: "100", modulus: "integer"}},
      ],
      points: ["result = 単位行列から始め、指数のビットごとに「1 なら result ← result·base」「残りがあれば base ← base²」とします。O(n³ log e)。",
        "最後のビットの後は二乗しないので、不要な計算で long long を超えることはありません。",
        "正方行列でなければ invalid_argument。Fibonacci のような線形漸化式の第 e 項を O(log e) 回の行列積で求められます。"],
      omissions: [CORE_OMIT],
    }),
  ];
  const CORE_SOLVE = [
    core("gauss", G_SOLVE, {
      name: "gauss_jordan", title: "連立一次方程式 gauss_jordan / gauss_jordan_mod", keywords: "gauss jordan 掃き出し 連立一次方程式 rank 零空間 nullspace 特解 部分ピボット",
      fields: [matField("a", "A", `係数。${MAT}`), strsField("rhs", "右辺 b", "A の行数と同じ個数。"),
        choiceField("modulus", "要素の型", [["real", "double（epsilon つき）"], ["998244353", "gauss_jordan_mod<998244353>"], ["17", "gauss_jordan_mod<17>"], ["2", "gauss_jordan_mod<2>"]]),
        strField("epsilon", "epsilon（double のとき）", "|x| ≤ epsilon を 0 とみなす。正の有限値。")],
      stageNote: "pivot の行を 1 に正規化し、ほかの全行からその列を消す（簡約階段形）",
      resultLabels: {status: "status", rank: "rank", particular: "particular（特解）", basis: "nullspace_basis（/ で区切る）"},
      examples: [
        {name: "C++ の使用例（double、一意解）", input: {a: M2([[1, 1], [2, -1]]), rhs: S([3, 0]), modulus: "real", epsilon: "1e-10"}},
        {name: "自由変数あり（mod 17）", input: {a: M2([[1, 2, 3], [2, 4, 6]]), rhs: S([4, 8]), modulus: "17", epsilon: "1e-10"}},
        {name: "解なし", input: {a: M2([[1, 2, 3], [2, 4, 6]]), rhs: S([4, 9]), modulus: "17", epsilon: "1e-10"}},
        {name: "行交換（先頭が 0）", input: {a: M2([[0, 1], [1, 1]]), rhs: S([2, 3]), modulus: "real", epsilon: "1e-10"}},
        {name: "epsilon 以下は 0 とみなす", input: {a: M2([["0.00000000000000000001", 1], [1, 1]]), rhs: S([2, 3]), modulus: "real", epsilon: "1e-10"}},
      ],
      points: ["列ごとに pivot を選び、その行を pivot で割って 1 にし、ほかのすべての行からその列を消します。O(nm·min(n, m))。",
        "double は残りの行で絶対値が最大の値を pivot にし（部分ピボット選択）、|x| ≤ epsilon を 0 とみなします。mod 版（PrimeField）は最初の 0 でない値を選びます。",
        "status は no_solution・unique・multiple。解があれば particular（自由変数を 0 にした解）と nullspace_basis（自由変数を 1 つずつ 1 にした零空間の基底）を返します。",
        "b の長さが行数と違う・epsilon が正の有限値でない・値が有限でないと invalid_argument。整数型は static_assert でコンパイルエラーです（gauss_jordan_mod を使う）。"],
      omissions: [CORE_OMIT, "擬似コードの n は A の行数、m は列数です。pivot は、double なら残りの行で絶対値が最大の係数、mod なら最初の 0 でない係数を選びます。"],
    }),
    core("xor", G_SOLVE, {
      name: "xor_basis", title: "XOR 基底 XorBasis", keywords: "xor basis 線形基底 GF(2) max_xor min_xor contains 掃き出し",
      fields: [strsField("vectors", "insert する値（順に）", "uint64_t（0〜2^64 − 1）。図では 12 個まで。"),
        choiceField("operation", "問い合わせ", [["max", "max_xor(seed)"], ["min", "min_xor(seed)"], ["contains", "contains(seed)"]]), strField("seed", "seed", "0〜2^64 − 1。")],
      stageNote: "最上位の 1 が同じ pivot があれば XOR で消し、無ければその位置の pivot にする",
      resultLabels: {value: "問い合わせの答え"},
      examples: [
        {name: "C++ の使用例（3, 5 → max_xor）", input: {vectors: S([3, 5, 6]), operation: "max", seed: "0"}},
        {name: "contains(6)", input: {vectors: S([3, 5]), operation: "contains", seed: "6"}},
        {name: "min_xor(1)", input: {vectors: S([3, 5]), operation: "min", seed: "1"}},
        {name: "最上位ビット", input: {vectors: S(["9223372036854775808", "1", "9223372036854775809"]), operation: "max", seed: "18446744073709551615"}},
      ],
      points: ["pivot[b] は最上位ビットが b の基底ベクトルです。insert は上位ビットから見て、pivot があれば XOR で消し、無ければそこに置きます（0 まで消えたら従属で false）。",
        "max_xor(seed) は上位の pivot から「XOR すると大きくなるなら取る」、min_xor は「小さくなるなら取る」。contains(x) は min_xor(x) == 0 です。",
        "rank 個の基底で 2^rank 通りの値を表せます。UInt は符号なし整数型（既定 uint64_t）。merge で別の基底をまとめて insert できます。"],
      omissions: [CORE_OMIT],
    }),
  ];

  const VARIANT_MODES = [
    variant("semiring_matrix", G_BASIC, {
      integer: true, title: "半環の行列 semiring_matrix_power / product", keywords: "semiring tropical min plus max plus boolean 最短路 到達可能 行列累乗 半環",
      fields: [choiceField("semiring", "半環", [["min", "MinPlusSemiring<long long>（min, +）"], ["max", "MaxPlusSemiring<long long>（max, +）"], ["boolean", "BooleanSemiring（OR, AND）"]]),
        choiceField("op", "関数", [["power", "semiring_matrix_power(A, e)"], ["product", "semiring_matrix_product(A, B)"]]),
        matField("a", "A", "long long の値か inf（nullopt＝辺なし）。boolean は 0〜255（0 以外は真）。"), matField("b", "B（product のとき）", "A の列数と同じ行数。"),
        strField("exponent", "exponent（power のとき）", "0〜2^64 − 1。")],
      stageNote: "行列積の「和」を min / max / OR、「積」を + / AND に置き換える",
      resultLabels: {matrix: "結果（∞ は nullopt）"},
      examples: [
        {name: "C++ の使用例（min-plus、2 乗）", input: {semiring: "min", op: "power", a: M2([["inf", 3], [-1, "inf"]]), exponent: "2"}},
        {name: "ちょうど 3 辺の最短路", input: {semiring: "min", op: "power", a: M2([["inf", 1, 4], ["inf", "inf", 2], [1, "inf", "inf"]]), exponent: "3"}},
        {name: "最長路（max-plus の積）", input: {semiring: "max", op: "product", a: M2([[1, 5], ["inf", 2]]), b: M2([[3, "inf"], [0, 4]])}},
        {name: "到達可能性（boolean）", input: {semiring: "boolean", op: "power", a: M2([[0, 1, 0], [0, 0, 1], [1, 0, 0]]), exponent: "4"}},
        {name: "long long の超過", input: {semiring: "min", op: "power", a: M2([["4611686018427387904"]]), exponent: "2"}},
      ],
      points: ["半環 S（zero・one・add・multiply）の上の行列積 C(i, j) = ⊕_k A(i, k) ⊗ B(k, j) です。add は結合的・可換、multiply は結合的で add に分配すること。",
        "MinPlus では A^e(i, j) が「ちょうど e 辺の歩道」の最短の長さ（無ければ nullopt）。MaxPlus は最長、Boolean は到達可能性です。",
        "semiring_matrix_power は単位行列（対角 one、ほか zero）から二分累乗します。正方でない・積の形が合わないと invalid_argument。MinPlus/MaxPlus の + は long long の超過で overflow_error です。"],
      omissions: [V_OMIT],
    }),
    variant("sparse_matrix", G_BASIC, {
      title: "疎行列 SparseMatrix（CSR）", keywords: "sparse matrix CSR 疎行列 row_offsets column_indices 行列ベクトル積 nonzeros",
      fields: [numField("rows", "rows", "0〜6。"), numField("cols", "cols", "0〜6。"),
        {key: "entries", label: "格納項（1 行に「行 列 値」）", type: "matrix", hint: "同じ位置の項も別々に格納します（積では足し合わさる）。12 個まで。"},
        strsField("x", "x", "長さ cols。"), choiceField("mod", "型・法", [["long long", "SparseMatrix<long long>::multiply"], ...PRIME_OPTIONS.map(([k, l]) => [k, `sparse_matrix_vector_multiply_mod<${l}>`]),
          ["12", "…_mod<12>（合成数）"], ["1", "…_mod<1>"]], "_mod は SparseMatrix<int> の値を法で正規化して掛けます（どの法でもよい）。")],
      stageNote: "行ごとの項数を数えて累積和にし、行 r の項を [offsets[r], offsets[r + 1]) に並べる",
      resultLabels: {y: "y = A·x", offsets: "row_offsets"},
      examples: [
        {name: "C++ の使用例（重複した項は足される）", input: {rows: 2, cols: 3, entries: M2([[0, 1, 2], [0, 1, 3], [1, 2, -1]]), x: S([7, 8, 9]), mod: "long long"}},
        {name: "mod 97", input: {rows: 3, cols: 3, entries: M2([[2, 0, 4], [0, 1, 2], [1, 2, -1], [0, 1, 3]]), x: S([1, 2, 3]), mod: "97"}},
        {name: "空の行", input: {rows: 3, cols: 2, entries: M2([[2, 1, 5]]), x: S([1, 1]), mod: "long long"}},
        {name: "範囲外の項（out_of_range）", input: {rows: 2, cols: 2, entries: M2([[0, 0, 1], [2, 0, 1]]), x: S([1, 1]), mod: "long long"}},
      ],
      points: ["CSR（compressed sparse row）：row_offsets（長さ rows + 1）、column_indices と values（長さ = 格納項数）で持ちます。行の中は入力の順です。",
        "multiply(x) は格納項だけをたどるので O(rows + 格納項数)。値 0 の項や同じ位置の項もそのまま格納します（nonzeros() は格納項数）。",
        "項の位置が範囲外なら out_of_range、x の長さが cols と違えば invalid_argument。long long は積と和の超過で overflow_error です。"],
      omissions: [V_OMIT],
    }),
    variant("inverse", G_SOLVE, {
      title: "逆行列 matrix_inverse / matrix_inverse_mod", keywords: "inverse 逆行列 gauss jordan 掃き出し singular 特異 nullopt",
      fields: [matField("a", "A（正方行列）", MAT), MOD_REAL("matrix_inverse"), strField("epsilon", "epsilon（double のとき）", "|x| ≤ epsilon を 0 とみなす。正の有限値（既定 1e-10）。")],
      stageNote: "[A | I] を行基本変形して [I | A⁻¹] にする",
      resultLabels: {inverse: "A⁻¹（行を ; で区切る）"},
      examples: [
        {name: "C++ の使用例（mod 998244353）", input: {a: M2([[1, 2], [3, 4]]), mod: "998244353", epsilon: "1e-10"}},
        {name: "double（部分ピボット選択）", input: {a: M2([[0, 2, 1], [1, 1, 0], [3, 0, 1]]), mod: "double", epsilon: "1e-10"}},
        {name: "特異（nullopt）", input: {a: M2([[1, 2], [2, 4]]), mod: "97", epsilon: "1e-10"}},
        {name: "mod 7 では特異", input: {a: M2([[1, 2], [3, 13]]), mod: "7", epsilon: "1e-10"}},
      ],
      points: ["列ごとに pivot を選んで行を入れ替え、pivot の行を pivot で割り、ほかのすべての行からその列を消します。同じ操作を単位行列にも行うと A⁻¹ になります。O(n³)。",
        "pivot が見つからない（double では |pivot| ≤ epsilon）列があれば特異で、nullopt を返します。double は絶対値が最大の値を pivot にします。",
        "正方でなければ invalid_argument。double で epsilon が正の有限値でない・値が有限でないと invalid_argument、途中が有限でなくなると overflow_error。整数型は static_assert（matrix_inverse_mod を使う）。"],
      omissions: [V_OMIT],
    }),
    variant("gf2_gauss", G_SOLVE, {
      title: "GF(2) の連立方程式 gf2_gauss_jordan / gf2_rank", keywords: "gf2 bitset gauss jordan xor 二元体 連立方程式 rank 零空間",
      fields: [numField("bits", "Bits（std::bitset の幅）", "1〜8。"), matField("a", "A（各行が bitset）", "0 / 1 を Bits 個（左から x0, x1, …）。6 行まで。"),
        strsField("b", "右辺 b", "0 / 1。A の行数と同じ個数。"), strField("variables", "variables（空なら Bits）", "使う変数の数。これ以上のビットは 0 であること。")],
      stageNote: "行を bitset で持ち、消去は行どうしの XOR",
      resultLabels: {status: "status", rank: "rank", pivots: "pivot_columns", particular: "particular（ビット 0 から）", basis: "nullspace_basis"},
      examples: [
        {name: "C++ の使用例（bitset<8>(3), (6)、3 変数）", input: {bits: 8, a: M2([[1, 1, 0, 0, 0, 0, 0, 0], [0, 1, 1, 0, 0, 0, 0, 0]]), b: S([1, 0]), variables: "3"}},
        {name: "一意解", input: {bits: 3, a: M2([[1, 1, 0], [0, 1, 1], [1, 0, 0]]), b: S([1, 0, 1]), variables: ""}},
        {name: "解なし", input: {bits: 2, a: M2([[1, 1], [1, 1]]), b: S([0, 1]), variables: ""}},
        {name: "使わないビットが 1（invalid_argument）", input: {bits: 4, a: M2([[1, 0, 0, 1]]), b: S([1]), variables: "2"}},
      ],
      points: ["GF(2) では足し算も引き算も XOR、割り算は不要（0 でない値は 1）です。行の消去は bitset の XOR 1 回なので O(nm·rank / w)。",
        "status・rank・pivot_columns・reduced・particular・nullspace_basis は gauss_jordan と同じ意味です。gf2_rank は右辺なしで rank だけ返します。",
        "variables > Bits・行数と b の長さが違う・b が 0 / 1 でない・variables 以上のビットが 1、のどれも invalid_argument です。"],
      omissions: [V_OMIT, "図では Bits を 8 まで、行を 6 までにしています。"],
    }),
    variant("space_intersection", G_SOLVE, {
      title: "部分空間の交差 linear_space_intersection / xor_space_intersection", keywords: "space intersection 部分空間 交差 零空間 基底 xor basis 共通部分",
      fields: [choiceField("kind", "種類", [["mod", "linear_space_intersection_mod（行が張る空間）"], ["xor", "xor_space_intersection（XorBasis）"]]),
        matField("a", "A（mod のとき）", "行ベクトルが張る空間。4×4 まで。"), matField("b", "B（mod のとき）", "A と同じ列数。"), MOD_PRIME("linear_space_intersection_mod"),
        strsField("xa", "a に insert する値（xor のとき）", "uint64_t。"), strsField("xb", "b に insert する値（xor のとき）", "uint64_t。")],
      stageNote: "Σ α_i u_i = Σ β_i v_i となる係数 (α, β) を零空間として求め、Σ α_i u_i を基底にする",
      resultLabels: {basis: "交差の基底", rank: "次元", max: "max_xor()"},
      examples: [
        {name: "C++ の使用例（xy 平面 ∩ yz 平面）", input: {kind: "mod", a: M2([[1, 0, 0], [0, 1, 0]]), b: M2([[0, 1, 0], [0, 0, 1]]), mod: "998244353"}},
        {name: "C++ の使用例（XOR：{3, 5} ∩ {6}）", input: {kind: "xor", xa: S([3, 5]), xb: S([6])}},
        {name: "従属な行を含む（mod 7）", input: {kind: "mod", a: M2([[1, 2, 3], [2, 4, 6], [0, 1, 1]]), b: M2([[1, 3, 4], [1, 0, 0]]), mod: "7"}},
        {name: "交差が {0}", input: {kind: "mod", a: M2([[1, 0]]), b: M2([[0, 1]]), mod: "17"}},
      ],
      points: ["A・B の行基底 u・v を gauss_jordan で作り、[uᵀ | −vᵀ] の零空間の基底 (α, β) から Σ α_i u_i を作ると、交差の基底になります。O(d·(r_A + r_B)²) 程度。",
        "xor_space_intersection は a の基底を「像 = 自分」、b の基底を「像 = 0」で 1 つの消去表に入れ、b の値が 0 まで消えたときの像（a 側の XOR）を答えに入れます。",
        "列数（周囲の次元）が違うと invalid_argument。行列版は double（epsilon）や任意の体の型でも使えます。"],
      omissions: [V_OMIT, "行が 0 個の行列は 0×0 として扱います（C++ の Matrix<int>{} と同じ）。"],
    }),
    variant("low_rank_update", G_SOLVE, {
      title: "低ランク更新 low_rank_inverse_update_mod", keywords: "low rank update woodbury sherman morrison 逆行列 更新 行列式 比 determinant lemma",
      fields: [matField("inverse", "A⁻¹（既知の逆行列）", "n×n。4×4 まで。"), matField("u", "U", "n×k。"), matField("v", "V", "n×k。"), MOD_PRIME("Woodbury の公式")],
      stageNote: "(A + UVᵀ)⁻¹ = A⁻¹ − A⁻¹U (I + VᵀA⁻¹U)⁻¹ VᵀA⁻¹",
      resultLabels: {inverse: "(A + UVᵀ)⁻¹", ratio: "det(A + UVᵀ) / det(A)"},
      examples: [
        {name: "C++ の使用例（A = I、u = e0、v = 2e0）", input: {inverse: M2([[1, 0], [0, 1]]), u: M2([[1], [0]]), v: M2([[2], [0]]), mod: "998244353"}},
        {name: "rank 2 の更新（mod 97）", input: {inverse: M2([[1, 0, 0], [0, 1, 0], [0, 0, 1]]), u: M2([[1, 0], [0, 1], [1, 1]]), v: M2([[2, 0], [0, 3], [0, 1]]), mod: "97"}},
        {name: "更新後が特異（nullopt）", input: {inverse: M2([[1, 0], [0, 1]]), u: M2([[1], [0]]), v: M2([[-1], [0]]), mod: "17"}},
      ],
      points: ["A⁻¹ を知っているとき、k ≪ n の更新 A + UVᵀ の逆行列を k×k の核 K = I + VᵀA⁻¹U の逆行列だけで求めます（Woodbury の公式）。O(n²k + k³)。",
        "low_rank_determinant_ratio_mod は det(A + UVᵀ) / det(A) = det(K) を返します（行列式の補題）。",
        "K が特異なら更新後も特異で nullopt。形が合わないと invalid_argument。inverse が本当に A⁻¹ かは調べません。"],
      omissions: [V_OMIT],
    }),
    variant("determinant_any_mod", G_DET, {
      integer: true, title: "任意の法の行列式 determinant_any_mod", keywords: "determinant 行列式 任意mod 合成数 euclid 互除法 逆元なし",
      fields: [matField("a", "A（正方行列）", `整数（多倍長でよい）。${MAT}`), strField("modulus", "modulus（uint64_t）", "1〜2^64 − 1。合成数でよい。")],
      stageNote: "逆元を使わず、行どうしの Euclid の互除法で対角より下を消す",
      resultLabels: {det: "det(A) mod modulus"},
      examples: [
        {name: "C++ の使用例（mod 12）", input: {a: M2([[2, 4], [6, 8]]), modulus: "12"}},
        {name: "3×3（mod 1000000）", input: {a: M2([[3, 1, 4], [1, 5, 9], [2, 6, 5]]), modulus: "1000000"}},
        {name: "2^64 − 1 の法", input: {a: M2([["123456789012345678901", 2], [3, "98765432109876543210"]]), modulus: "18446744073709551615"}},
        {name: "法 1", input: {a: M2([[5]]), modulus: "1"}},
      ],
      points: ["法が合成数だと逆元が無い値があるので、列ごとに「行 k −= ⌊a(k, k) / a(i, k)⌋·行 i、交換」を a(i, k) = 0 まで繰り返します（Euclid の互除法）。O(n³ + n² log m)。",
        "行の交換ごとに符号を反転し、最後に対角を掛けます。積は 128 ビットで計算して法で割ります。",
        "modulus = 0 や正方でない行列は invalid_argument。入力は BigInt を通して剰余にするので、どの整数型・多倍長でもよいです。"],
      omissions: [V_OMIT],
    }),
    variant("determinant_integer", G_DET, {
      integer: true, title: "整数の行列式 determinant_integer（Bareiss）", keywords: "determinant integer bareiss 整数 行列式 多倍長 BigInt 分数なし",
      fields: [matField("a", "A（正方行列）", `整数（多倍長でよい）。${MAT}`)],
      stageNote: "a(i, j) ← (a(i, j)·a(k, k) − a(i, k)·a(k, j)) / previous（必ず割り切れる）",
      resultLabels: {det: "det(A)（BigInt）"},
      examples: [
        {name: "C++ の使用例（21 桁の値、det = 1）", input: {a: M2([["100000000000000000001", "100000000000000000002"], ["100000000000000000000", "100000000000000000001"]])}},
        {name: "3×3", input: {a: M2([[2, -1, 0], [-1, 2, -1], [0, -1, 2]])}},
        {name: "行交換（先頭が 0）", input: {a: M2([[0, 1, 2], [3, 4, 5], [6, 7, 9]])}},
        {name: "特異（det = 0）", input: {a: M2([[1, 2], [2, 4]])}},
      ],
      points: ["Bareiss 法：k 段目の値は元の行列の (k + 1) 次の小行列式なので、割り算は常に割り切れ、分数を使わずに O(n³) 回の多倍長演算で求まります。",
        "pivot が 0 なら下の行と交換して符号を反転します。列の残りがすべて 0 なら det = 0 です。0×0 は 1。",
        "正方でなければ invalid_argument。途中の値の桁数は入力の桁数 × n 程度に抑えられます。"],
      omissions: [V_OMIT],
    }),
    variant("pfaffian", G_DET, {
      integer: true, title: "Pfaffian pfaffian_mod", keywords: "pfaffian 交代行列 skew symmetric 完全マッチング 行列式 平方根",
      fields: [matField("a", "A（交代行列）", "a(j, i) = −a(i, j)、対角 0（法で見る）。6×6 まで。"), MOD_PRIME("pfaffian_mod")],
      stageNote: "行と列を同時に入れ替え・消去し、(k, k + 1) の値を掛けていく",
      resultLabels: {pf: "Pf(A) mod Mod"},
      examples: [
        {name: "C++ の使用例（4×4、mod 101）", input: {a: M2([[0, 2, 3, 5], [-2, 0, 7, 11], [-3, -7, 0, 13], [-5, -11, -13, 0]]), mod: "101"}},
        {name: "入れ替えが要る（a(0, 1) = 0）", input: {a: M2([[0, 0, 1, 2], [0, 0, 3, 4], [-1, -3, 0, 5], [-2, -4, -5, 0]]), mod: "998244353"}},
        {name: "奇数次は 0", input: {a: M2([[0, 1, 2], [-1, 0, 3], [-2, -3, 0]]), mod: "998244353"}},
        {name: "交代でない（invalid_argument）", input: {a: M2([[0, 1], [1, 0]]), mod: "998244353"}},
      ],
      points: ["交代行列の Pfaffian は Pf(A)² = det(A) を満たし、Σ_{完全マッチング} 符号 × 辺の積です。O(n³)。",
        "k = 0, 2, 4, … で行 k の右側から 0 でない値を (k, k + 1) に持ってきて（行と列を同時に交換し符号を反転）、answer に掛け、残りを交代性を保ったまま更新します。",
        "対角が 0 でない・a(i, j) + a(j, i) ≠ 0（法で）・正方でない、のどれも invalid_argument。奇数次は 0 です。"],
      omissions: [V_OMIT],
    }),
    variant("permanent", G_DET, {
      integer: true, title: "パーマネント permanent（Ryser 法）", keywords: "permanent パーマネント ryser gray code 完全マッチング 二部グラフ 数え上げ",
      fields: [matField("a", "A（正方行列）", "6×6 まで。"), choiceField("type", "要素の型 T", [["BigInt", "BigInt（多倍長）"], ["long long", "long long（超過を調べる）"]]),
        strField("max_dimension", "max_dimension", "これを超える n は length_error（既定 24）。")],
      stageNote: "列集合 S を Gray code の順にたどり、行和を 1 列ずつ加減して Π(行和) を符号つきで足す",
      resultLabels: {per: "perm(A)"},
      examples: [
        {name: "C++ の使用例（3×3）", input: {a: M2([[1, 2, 0], [0, 3, 4], [5, 0, 6]]), type: "BigInt", max_dimension: "24"}},
        {name: "全 1 の 4×4（4! = 24）", input: {a: M2([[1, 1, 1, 1], [1, 1, 1, 1], [1, 1, 1, 1], [1, 1, 1, 1]]), type: "BigInt", max_dimension: "24"}},
        {name: "long long の超過", input: {a: M2([["3037000500", "3037000500"], ["3037000500", "3037000500"]]), type: "long long", max_dimension: "24"}},
        {name: "max_dimension を超える（length_error）", input: {a: M2([[1, 2], [3, 4]]), type: "BigInt", max_dimension: "1"}},
      ],
      points: ["perm(A) = Σ_σ Π a(i, σ(i))（行列式の符号なし版）。Ryser の式 Σ_S (−1)^(n−|S|) Π_i Σ_{j∈S} a(i, j) を Gray code 順にすると O(2^n n) です。",
        "0/1 行列なら二部グラフの完全マッチングの数です。行列式と違って多項式時間の方法は知られていません（#P 完全）。",
        "正方でなければ invalid_argument、n > max_dimension（既定 24）なら length_error。0×0 は 1。T は整数・多倍長・mod 型・double など。"],
      omissions: [V_OMIT],
    }),
    variant("hafnian", G_DET, {
      integer: true, title: "ハフニアン hafnian", keywords: "hafnian ハフニアン 完全マッチング 一般グラフ 対称行列 bit dp",
      fields: [matField("a", "A（対称行列）", "対角は使いません。8×8 まで。"), choiceField("type", "要素の型 T", [["BigInt", "BigInt（多倍長）"], ["long long", "long long（超過を調べる）"]]),
        strField("max_dimension", "max_dimension", "これを超える n は length_error（既定 22）。")],
      stageNote: "dp[mask] = mask の頂点の完全マッチングの重みの和。最小の頂点の相手を決める",
      resultLabels: {haf: "haf(A)"},
      examples: [
        {name: "C++ の使用例（4×4）", input: {a: M2([[0, 2, 3, 5], [2, 0, 7, 11], [3, 7, 0, 13], [5, 11, 13, 0]]), type: "BigInt", max_dimension: "22"}},
        {name: "K6 の完全マッチング（15 通り）", input: {a: M2([[0, 1, 1, 1, 1, 1], [1, 0, 1, 1, 1, 1], [1, 1, 0, 1, 1, 1], [1, 1, 1, 0, 1, 1], [1, 1, 1, 1, 0, 1], [1, 1, 1, 1, 1, 0]]), type: "BigInt", max_dimension: "22"}},
        {name: "奇数次は 0", input: {a: M2([[0, 1, 1], [1, 0, 1], [1, 1, 0]]), type: "BigInt", max_dimension: "22"}},
        {name: "対称でない（invalid_argument）", input: {a: M2([[0, 1], [2, 0]]), type: "BigInt", max_dimension: "22"}},
      ],
      points: ["haf(A) = Σ_{完全マッチング M} Π_{(i,j)∈M} a(i, j)。一般グラフの完全マッチングの数え上げです。O(2^n n)。",
        "最小の頂点 i を必ず含める（相手 j を選ぶ）ので、同じマッチングを 2 度数えません。頂点数が偶数の mask だけ計算します。",
        "正方でない・対称でない（対角は見ない）と invalid_argument、n > max_dimension（既定 22）なら length_error。奇数次は 0、0×0 は 1。"],
      omissions: [V_OMIT],
    }),
    variant("characteristic_polynomial", G_POLY, {
      title: "特性多項式 characteristic_polynomial（Hessenberg 法）", keywords: "characteristic polynomial 特性多項式 hessenberg 相似変形 固有多項式 det(xI-A)",
      fields: [matField("a", "A（正方行列）", MAT), MOD_REAL("characteristic_polynomial")],
      stageNote: "相似変形で Hessenberg 行列にしてから、左上の主小行列の特性多項式を漸化式で求める",
      resultLabels: {coefficients: "det(xI − A) の係数（昇冪）", polynomial: "多項式"},
      examples: [
        {name: "C++ の使用例（2×2、mod 998244353）", input: {a: M2([[1, 2], [3, 4]]), mod: "998244353"}},
        {name: "3×3（mod 17）", input: {a: M2([[1, 2, 0], [0, 3, 4], [5, 6, 7]]), mod: "17"}},
        {name: "入れ替えが要る（mod 97）", input: {a: M2([[1, 2, 3, 4], [0, 1, 2, 3], [5, 0, 1, 2], [0, 6, 0, 1]]), mod: "97"}},
        {name: "double", input: {a: M2([[2, 1, 1], [1, 3, 1], [1, 1, 4]]), mod: "double"}},
      ],
      points: ["det(xI − A) をモニック・昇冪の係数列で返します。O(n³)。",
        "列 col ごとに (col + 1, col) に 0 でない値を置き（double は絶対値最大）、その下の行を消して逆の列操作もする（相似変形）と、Hessenberg 行列（i > j + 1 で 0）になります。",
        "Hessenberg 行列では最後の行で展開した漸化式で p_1, …, p_n を順に求められます。正方でなければ invalid_argument。整数型は static_assert（_mod を使う）。"],
      omissions: [V_OMIT],
    }),
    variant("characteristic_polynomial_fast", G_POLY, {
      title: "特性多項式の Krylov 法 characteristic_polynomial_fast", keywords: "characteristic polynomial fast krylov berlekamp massey strassen 乱択 特性多項式 倍増",
      fields: [matField("a", "A（正方行列）", "6×6 まで。"), MOD_PRIME("characteristic_polynomial_fast"), strField("attempts", "attempts", "乱択の試行回数（既定 2、図では 20 まで）。"),
        strField("seed", "seed（uint64_t）", "std::mt19937_64 の種（既定 20261027）。"), strField("cutoff", "strassen_cutoff", "n ≤ cutoff なら Hessenberg 法（既定 32）。0 は invalid_argument。")],
      stageNote: "乱数の u・v₀ で s_k = u·A^k v₀ を 2n 項作り、Berlekamp–Massey の漸化式の長さが n なら特性多項式",
      resultLabels: {coefficients: "係数（昇冪）", polynomial: "多項式", used: "used_krylov", attempts: "attempts"},
      examples: [
        {name: "C++ の使用例（{2, 42, 1}：Krylov 法）", input: {a: M2([[1, 2], [3, 4]]), mod: "998244353", attempts: "2", seed: "42", cutoff: "1"}},
        {name: "既定（n ≤ 32 は Hessenberg 法）", input: {a: M2([[1, 2], [3, 4]]), mod: "998244353", attempts: "2", seed: "20261027", cutoff: "32"}},
        {name: "4×4 を Krylov 法で", input: {a: M2([[1, 2, 0, 1], [0, 3, 4, 2], [5, 6, 7, 0], [1, 0, 2, 3]]), mod: "998244353", attempts: "2", seed: "20261027", cutoff: "1"}},
        {name: "スカラー行列は失敗して Hessenberg 法へ", input: {a: M2([[2, 0, 0], [0, 2, 0], [0, 0, 2]]), mod: "97", attempts: "2", seed: "1", cutoff: "1"}},
      ],
      points: ["Krylov 行列 [v₀, Av₀, …, A^(2n−1)v₀] を「A^c を c 本まとめて掛け、A^c を二乗」で倍々に作ります（行列積は Strassen 法、O(n^2.81 log n)）。",
        "s_k = u·A^k v₀ の最短の漸化式の長さが n なら、その特性多項式が A の特性多項式です（u・v₀ が一般的な位置にあれば高い確率で成功）。",
        "最小多項式の次数が n 未満（例：スカラー行列）だと必ず失敗し、attempts 回の後で Hessenberg 法に切り替えます。n ≤ strassen_cutoff・n = 0・attempts = 0 なら初めから Hessenberg 法です。",
        "乱数は std::mt19937_64(seed) と uniform_int_distribution<int>(0, Mod − 1)。used_krylov と、成功した試行の番号（失敗なら attempts）を返します。"],
      omissions: [V_OMIT, "Strassen 法の再帰は図に描かず、積の値（通常の積と同じ）だけを示します。"],
    }),
    variant("minimal_polynomial", G_POLY, {
      title: "最小多項式 matrix_minimal_polynomial_mod", keywords: "minimal polynomial 最小多項式 krylov 消去 lcm 単位ベクトル 決定的",
      fields: [matField("a", "A（正方行列）", MAT), MOD_PRIME("matrix_minimal_polynomial_mod")],
      stageNote: "単位ベクトル e_j ごとに、Krylov 列 e_j, Ae_j, … が初めて従属になる式を求めて lcm を取る",
      resultLabels: {coefficients: "係数（昇冪、モニック）", polynomial: "多項式"},
      examples: [
        {name: "C++ の使用例（冪零 [[0, 1], [0, 0]] → x²）", input: {a: M2([[0, 1], [0, 0]]), mod: "998244353"}},
        {name: "Jordan 塊を含む（mod 97）", input: {a: M2([[2, 1, 0], [0, 2, 0], [0, 0, 3]]), mod: "97"}},
        {name: "スカラー行列（次数 1）", input: {a: M2([[5, 0, 0], [0, 5, 0], [0, 0, 5]]), mod: "17"}},
        {name: "一般の行列（特性多項式と同じ）", input: {a: M2([[1, 2], [3, 4]]), mod: "998244353"}},
      ],
      points: ["m(A) = 0 となるモニックで最小次数の多項式です。各単位ベクトル e_j を消す最小の多項式 m_j の lcm が答えです。",
        "Krylov 列 A^d e_j を順に消去（掃き出し）し、どの式で作ったかを記録しておくと、初めて 0 に消えたときの記録が m_j です。乱数を使わない決定的な方法で O(n⁴)。",
        "次数が n に達したら残りの e_j は調べません。正方でなければ invalid_argument。"],
      omissions: [V_OMIT],
    }),
    variant("frobenius_normal_form", G_POLY, {
      title: "Frobenius 標準形 frobenius_normal_form", keywords: "frobenius rational canonical form 有理標準形 不変因子 companion 同伴行列 相似",
      fields: [matField("a", "A（正方行列）", "4×4 まで。"), MOD_PRIME("frobenius_normal_form")],
      stageNote: "xI − A を多項式の Smith 標準形にして不変因子を得て、各不変因子の巡回ベクトルで基底を作る",
      resultLabels: {factors: "不変因子", form: "form（Frobenius 標準形）", basis: "basis", inverse: "inverse_basis"},
      examples: [
        {name: "C++ の使用例（[[1, 1], [0, 1]]、mod 5）", input: {a: M2([[1, 1], [0, 1]]), mod: "5"}},
        {name: "スカラー行列（不変因子が 2 つ）", input: {a: M2([[2, 0], [0, 2]]), mod: "7"}},
        {name: "Jordan 塊と固有値の重なり", input: {a: M2([[2, 1, 0], [0, 2, 0], [0, 0, 2]]), mod: "97"}},
        {name: "巡回的（不変因子 1 つ）", input: {a: M2([[0, 1, 0], [0, 0, 1], [1, 2, 3]]), mod: "17"}},
      ],
      points: ["A は不変因子 f₁ | f₂ | …（積が特性多項式、最後が最小多項式）の同伴行列を対角に並べた form と相似です：A·basis = basis·form。",
        "xI − A を多項式環の上で Smith 標準形にすると対角に不変因子が現れます。左の変形の逆行列の列を A に代入して巡回ベクトル v を作り、v, Av, … を基底にします。",
        "正方でなければ invalid_argument。基底の不変条件が崩れたら logic_error（起きないはず）。体の上なので O(n⁴) 程度の多項式演算です。"],
      omissions: [V_OMIT, "図では 4×4 までにしています。"],
    }),
    variant("smith_normal_form", G_POLY, {
      integer: true, title: "Smith 標準形 smith_normal_form / solve_integer_system", keywords: "smith normal form 不変因子 整数 連立方程式 合同式 diophantine 単模行列",
      fields: [choiceField("op", "関数", [["smith", "smith_normal_form(A)"], ["integer", "solve_integer_system(A, b)"], ["congruence", "solve_congruence_system(A, b, m)"]]),
        matField("a", "A", "整数。4×4 まで。"), strsField("b", "b（連立方程式のとき）", "A の行数と同じ個数。"), strField("modulus", "modulus（合同式のとき）", "正の整数。")],
      stageNote: "行と列の Euclid の互除法で (k, k) 以外を消し、割り切れない値が残れば pivot の行に足してやり直す",
      resultLabels: {diagonal: "対角 d_i", rank: "rank", left: "left", right: "right", solvable: "solvable", particular: "particular", kernel: "kernel_basis",
        generators: "generators", orders: "orders"},
      examples: [
        {name: "C++ の使用例（[[2, 4], [4, 14]]）", input: {op: "smith", a: M2([[2, 4], [4, 14]]), b: [], modulus: "6"}},
        {name: "C++ の使用例（整数解）", input: {op: "integer", a: M2([[2, 4], [4, 14]]), b: S([6, 18]), modulus: "6"}},
        {name: "C++ の使用例（mod 6 の解の数）", input: {op: "congruence", a: M2([[2, 4], [4, 14]]), b: S([6, 18]), modulus: "6"}},
        {name: "3×3（d₁ | d₂ | d₃）", input: {op: "smith", a: M2([[2, 4, 4], [-6, 6, 12], [10, -4, -16]]), b: [], modulus: "6"}},
        {name: "整数解なし", input: {op: "integer", a: M2([[2, 0], [0, 4]]), b: S([1, 2]), modulus: "6"}},
      ],
      points: ["整数行列 A に対し、行と列の基本変形（行列式 ±1）で left·A·right = diag(d₀, d₁, …)（d_i | d_(i+1)、正）にします。d_i が不変因子です。",
        "pivot を選んで行・列を Euclid の互除法で消し、右下に pivot で割り切れない値が残れば、その行を pivot の行に足して pivot を小さくします。",
        "solve_integer_system は A x = b の整数解（particular と整数の零空間の基底）、solve_congruence_system は mod m の解（particular・generators・orders）を対角化から読みます。",
        "b の長さが違うと invalid_argument、合同式の法が正でないと invalid_argument。値は多倍長（BigInt）で計算します。"],
      omissions: [V_OMIT, "図では 4×4 までにしています。"],
    }),
    variant("hermite_normal_form", G_POLY, {
      integer: true, title: "Hermite 標準形 hermite_normal_form", keywords: "hermite normal form HNF 整数 格子 階段形 行の形 一意",
      fields: [matField("a", "A", "整数。4×4 まで。")],
      stageNote: "列ごとに行の Euclid の互除法で pivot を作り、正にして、上の行を 0 以上 pivot 未満にする",
      resultLabels: {form: "form（= left·A）", left: "left", pivots: "pivot_columns"},
      examples: [
        {name: "C++ の使用例（[[4, 6], [2, 8]]）", input: {a: M2([[4, 6], [2, 8]])}},
        {name: "2×3", input: {a: M2([[2, 3, 6], [5, 1, 4]])}},
        {name: "従属な行（0 の行が残る）", input: {a: M2([[1, 2, 3], [2, 4, 6], [1, 0, 1]])}},
        {name: "負の pivot", input: {a: M2([[-3, 1], [6, 4]])}},
      ],
      points: ["行の基本変形だけで階段形にし、pivot は正、pivot の上の値は 0 以上 pivot 未満にします（行の形の HNF）。行が張る整数格子ごとに一意です。",
        "form = left·A（left は行列式 ±1）。0 の行は下に残り、pivot_columns は pivot のある列です。",
        "値は多倍長（BigInt）。途中の値は大きくなり得ますが、図の大きさでは問題になりません。"],
      omissions: [V_OMIT],
    }),
    variant("black_box", G_BLACK, {
      title: "ブラックボックス線形代数 black_box_*", keywords: "black box krylov sequence power apply solve kitamasa 行列を作らない apply callback",
      fields: [choiceField("op", "関数", [["power", "black_box_power_apply（A^e v）"], ["solve", "black_box_solve（A x = b）"], ["krylov", "black_box_krylov_sequence"]]),
        matField("a", "A（apply が掛ける行列）", "apply(x) = A·x。dimension は A の列数。5×5 まで。"), MOD_ANY("black_box_power_apply・krylov_sequence", "black_box_solve は素数の法が要ります。"),
        strsField("v", "v（power のとき）", "長さ dimension。"), strField("exponent", "exponent（power のとき）", "0〜2^64 − 1。"),
        strsField("annihilator", "消去多項式 m（power・solve、昇冪）", "モニック・次数 1 以上で、m(A)v = 0（solve では m(A)b = 0）となるもの。"),
        strsField("b", "b（solve のとき）", "長さ dimension。"), strsField("left", "u（krylov のとき）", "長さ dimension。"), strsField("right", "v（krylov のとき）", "長さ dimension。"),
        strField("count", "count（krylov のとき）", "0〜12。")],
      stageNote: "行列は見ず、apply（A を掛ける関数）を呼ぶだけで計算する",
      resultLabels: {y: "A^e v", x: "x（A x = b）", sequence: "s_i = u·A^i v"},
      examples: [
        {name: "C++ の使用例（apply = 恒等、m = x − 1、e = 100）", input: {op: "power", a: M2([[1, 0], [0, 1]]), mod: "998244353", v: S([2, 3]), exponent: "100", annihilator: S([-1, 1])}},
        {name: "Fibonacci 行列の冪（m = x² − x − 1）", input: {op: "power", a: M2([[1, 1], [1, 0]]), mod: "97", v: S([0, 1]), exponent: "10", annihilator: S([-1, -1, 1])}},
        {name: "m が v を消さない（domain_error）", input: {op: "power", a: M2([[1, 1], [1, 0]]), mod: "97", v: S([0, 1]), exponent: "10", annihilator: S([-1, 1])}},
        {name: "solve（m = 特性多項式、x = (1, 2)）", input: {op: "solve", a: M2([[2, 1], [1, 3]]), mod: "998244353", b: S([4, 7]), annihilator: S([5, -5, 1])}},
        {name: "Krylov 列", input: {op: "krylov", a: M2([[1, 1], [1, 0]]), mod: "998244353", left: S([1, 0]), right: S([0, 1]), count: "8"}},
      ],
      points: ["行列を作らずに「ベクトルに A を掛ける関数」apply だけを使います。疎行列や、式で作用が決まる線形写像に向きます。",
        "black_box_power_apply は m(A)v = 0 の m を使い、w = x^e mod m の係数（Kitamasa 法）で A^e v = Σ w_i A^i v。apply は deg m 回、O(d² log e + d·apply)。",
        "black_box_solve は m(A)b = 0（m(0) ≠ 0）から x = −(1/m₀) Σ m_i A^(i−1) b を作り、A x = b を確かめます（違えば nullopt）。",
        "apply の返り値の長さが dimension と違う・ベクトルの長さが違う・m がモニックで次数 1 以上でない、のどれも invalid_argument。power で m(A)v ≠ 0 なら domain_error。"],
      omissions: [V_OMIT, "C++ の apply は任意の関数です。図では行列 A を掛ける関数にしています（A が正方でないと返り値の長さが合わず invalid_argument になります）。"],
    }),
    variant("wiedemann", G_BLACK, {
      title: "Wiedemann 法 wiedemann_solve / wiedemann_polynomial", keywords: "wiedemann 疎行列 連立方程式 berlekamp massey 乱択 krylov black box",
      fields: [choiceField("op", "関数", [["solve", "wiedemann_solve（A x = b）"], ["polynomial", "wiedemann_polynomial"]]),
        matField("a", "A（apply が掛ける行列）", "dimension は A の列数。5×5 まで。"), MOD_PRIME("Wiedemann 法（Berlekamp–Massey）"),
        strsField("b", "b（solve のとき）", "長さ dimension。"), strField("attempts", "attempts（solve のとき）", "既定 8、図では 20 まで。"), strField("seed", "seed（solve のとき）", "既定 20261018。"),
        strsField("left", "u（polynomial のとき）", "長さ dimension。"), strsField("right", "v（polynomial のとき）", "長さ dimension。")],
      stageNote: "s_i = u·A^i b（2n 項）に Berlekamp–Massey を使って b を消す多項式を推定し、black_box_solve で解く",
      resultLabels: {x: "x（A x = b）", trial: "成功した試行", polynomial: "多項式（昇冪）"},
      examples: [
        {name: "C++ の使用例（apply = 恒等、b = (5, 8)）", input: {op: "solve", a: M2([[1, 0], [0, 1]]), mod: "998244353", b: S([5, 8]), attempts: "8", seed: "20261018"}},
        {name: "3×3（mod 97）", input: {op: "solve", a: M2([[2, 1, 0], [0, 3, 1], [1, 0, 4]]), mod: "97", b: S([1, 2, 3]), attempts: "8", seed: "20261018"}},
        {name: "特異な A（nullopt）", input: {op: "solve", a: M2([[1, 2], [2, 4]]), mod: "97", b: S([1, 0]), attempts: "3", seed: "20261018"}},
        {name: "wiedemann_polynomial", input: {op: "polynomial", a: M2([[1, 1], [1, 0]]), mod: "97", left: S([1, 0]), right: S([0, 1])}},
      ],
      points: ["A x = b を、A を掛ける操作だけで解きます。疎行列なら O(n·(格納項数 + n)) 程度です。",
        "乱数の u で s_i = u·A^i b を 2n 項作り、Berlekamp–Massey で最短の漸化式を求めると、b の最小多項式（の約数）m が得られます。m(0) ≠ 0 なら black_box_solve で解き、A x = b を確かめます。",
        "失敗（多項式が定数、m(0) = 0、確かめで不一致）なら u を引き直し、attempts 回で nullopt。b = 0 なら乱数を引かずに 0 を返します。",
        "乱数は std::mt19937_64(seed) と uniform_int_distribution<int>(0, Mod − 1)（C++ と同じ値を引きます）。b の長さが違うと invalid_argument。"],
      omissions: [V_OMIT, "C++ の apply は任意の関数です。図では行列 A を掛ける関数にしています。"],
    }),
    variant("gf2_polynomial", G_FIELD, {
      integer: true, title: "GF(2) の多項式 GF2Polynomial", keywords: "gf2 polynomial 二元体 多項式 xor carryless 既約 rabin gcd 逆元",
      fields: [choiceField("op", "関数", [["multiply", "a * b"], ["divmod", "divmod(a, b)"], ["gcd", "gf2_polynomial_gcd"], ["extended_gcd", "gf2_polynomial_extended_gcd"],
        ["inverse", "gf2_polynomial_inverse(a, modulus = b)"], ["power", "gf2_polynomial_power(a, e, modulus = b)"], ["is_irreducible", "gf2_polynomial_is_irreducible(a)"]]),
        strField("a", "a（ビット列）", "ビット i が x^i の係数。10 進か 0b… 。図では 2^128 未満。"), strField("b", "b（または modulus）", "同じ形。"), strField("exponent", "exponent（power のとき）", "0〜2^64 − 1。")],
      stageNote: "係数は 0 / 1、足し算・引き算は XOR、掛け算は繰り上がりの無い掛け算",
      resultLabels: {value: "結果", quotient: "商", remainder: "余り", gcd: "gcd", first: "first", second: "second", inverse: "逆元", irreducible: "既約か"},
      examples: [
        {name: "C++ の使用例（11 × 7）", input: {op: "multiply", a: "11", b: "7", exponent: "0"}},
        {name: "C++ の使用例（divmod(11, 7)）", input: {op: "divmod", a: "11", b: "7", exponent: "0"}},
        {name: "既約判定 x^4 + x + 1", input: {op: "is_irreducible", a: "0b10011", b: "0", exponent: "0"}},
        {name: "GF(2^8) の逆元（AES の法 0x11b）", input: {op: "inverse", a: "0b1010011", b: "0b100011011", exponent: "0"}},
        {name: "x^(2^4 − 1) mod (x^4 + x + 1)", input: {op: "power", a: "2", b: "0b10011", exponent: "15"}},
      ],
      points: ["GF(2) 係数の多項式を、ビット i が x^i の係数の多倍長整数で表します。加減算は XOR、積は「b のビットごとに a をずらして XOR」です。",
        "divmod は最高次をずらした b の XOR で消します（b = 0 なら domain_error）。gcd・拡張 gcd は互除法、inverse は gcd = 1 なら first mod modulus（でなければ nullopt）。",
        "is_irreducible は Rabin の判定（x^(2^n) ≡ x、n の各素因数 q で gcd(x^(2^(n/q)) − x, f) = 1）。inverse・power は modulus の次数が 1 未満なら invalid_argument。負のビット列は invalid_argument。"],
      omissions: [V_OMIT, "図では値を 2^128 未満にしています（C++ は多倍長）。"],
    }),
    variant("finite_extension_field", G_FIELD, {
      title: "有限体の拡大 FiniteExtensionField", keywords: "finite field extension GF(p^n) 拡大体 既約多項式 rabin 逆元 法多項式",
      fields: [MOD_PRIME("FiniteExtensionField"), strsField("modulus", "法の多項式 f（昇冪）", "既約で次数 1 以上（モニックにして使う）。8 係数まで。"),
        choiceField("op", "演算", [["multiply", "multiply"], ["add", "add"], ["subtract", "subtract"], ["divide", "divide"], ["inverse", "inverse(a)"], ["power", "power(a, e)"]]),
        strsField("a", "a（昇冪）", "f で割った余りにして使う。"), strsField("b", "b（昇冪）", "同じ。"), strField("exponent", "exponent（power のとき）", "0〜2^64 − 1。")],
      stageNote: "GF(p^n) = F_p[x] / (f)。元は次数 n 未満の多項式で、積は f で割った余り",
      resultLabels: {value: "結果（長さ n の係数列）", polynomial: "多項式", degree: "拡大次数 n"},
      examples: [
        {name: "C++ の使用例（GF(9) = F₃[x]/(x² + 1)、(x + 1)(x + 2)）", input: {mod: "3", modulus: S([1, 0, 1]), op: "multiply", a: S([1, 1]), b: S([2, 1]), exponent: "0"}},
        {name: "C++ の使用例（(x + 1)⁻¹）", input: {mod: "3", modulus: S([1, 0, 1]), op: "inverse", a: S([1, 1]), b: S([0]), exponent: "0"}},
        {name: "GF(8) で x^7 = 1", input: {mod: "2", modulus: S([1, 1, 0, 1]), op: "power", a: S([0, 1]), b: S([0]), exponent: "7"}},
        {name: "可約な法（invalid_argument）", input: {mod: "5", modulus: S([4, 0, 1]), op: "multiply", a: S([1, 1]), b: S([1, 2]), exponent: "0"}},
      ],
      points: ["既約な次数 n の f で F_p[x] を割った剰余環は体 GF(p^n) です。元は長さ n の係数列（昇冪）で返します。",
        "コンストラクタで f をモニックにし、Rabin の判定（x^(p^n) ≡ x、n の各素因数 q で gcd(x^(p^(n/q)) − x, f) = 1）で既約性を確かめます。既約でない・定数なら invalid_argument。",
        "inverse は拡張 Euclid（0 なら domain_error）、divide は逆元を掛けます。power は二分累乗。Mod は素数です。"],
      omissions: [V_OMIT, "図では多項式を 8 係数までにしています。"],
    }),
  ];

  const byId = Object.fromEntries([...CORE_MODES, ...CORE_SOLVE, ...(LF && LI ? VARIANT_MODES : [])].map(m => [m.id, m]));
  const order = ["matrix", "product", "power", "semiring_matrix", "sparse_matrix",
    "gauss", "inverse", "gf2_gauss", "xor", "space_intersection", "low_rank_update",
    "determinant_any_mod", "determinant_integer", "pfaffian", "permanent", "hafnian",
    "characteristic_polynomial", "characteristic_polynomial_fast", "minimal_polynomial", "frobenius_normal_form", "smith_normal_form", "hermite_normal_form",
    "black_box", "wiedemann", "gf2_polynomial", "finite_extension_field"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "linear_algebra", category: "linear_algebra", categoryName: "線形代数", groupId: "math", groupName: "数学", defaultMode: "matrix", modes});
})();
