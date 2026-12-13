/* 高度な数論（number_theory_convolution）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 7 件（約数・倍数のゼータ／メビウス変換と Dirichlet・GCD・LCM 畳み込み）は model.js（ArithmeticConvolutionModel）の場面を共通の枠に載せ、
 * 移してきた 13 件と商の表の Dirichlet 逆元は summatory_model.js（NTCSummatory）・factor_model.js（NTCFactor）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, ArithmeticConvolutionModel, NTCSummatory, NTCFactor */
(function () {
  "use strict";
  const F = Figures, M = ArithmeticConvolutionModel, LEGEND = F.LEGEND;
  const NS = typeof NTCSummatory === "object" ? NTCSummatory : null, NF = typeof NTCFactor === "object" ? NTCFactor : null;
  const docs = name => `../../docs/number_theory_convolution/${name}.md`, code = name => `../../number_theory_convolution/${name}.hpp`;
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
          // 4 桁以上の値（商の表の累積和や 64 ビットの値）でも数の途中で折り返さないよう、列の幅を一番長い値に合わせる
          const longest = Math.max(...panel.strip.map(v => String(v).length * 10), ...(panel.labels || []).map(v => String(v).length * 7.5));
          const strips = target.querySelectorAll(".strip"), row = strips[strips.length - 1];
          if (row && longest + 18 > 44) row.style.gridTemplateColumns = `repeat(var(--cols), minmax(${Math.min(220, Math.ceil(longest + 18))}px, 1fr))`;
        }
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const NT_LEGEND = [LEGEND.now, LEGEND.changed, ["mark", "答え・確定した値"]];
  const CORE_LEGEND = [["now", "読む値"], ["changed", "この手順で更新した値"], ["mark", "処理を終えた素数"], ["outside", "添字 0（触れない）"]];
  const strip = (title, values, {labels, states, hot, place, empty} = {}) => ({title, place, empty, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});

  // ---- 基本の 7 件（model.js の場面を手順にする）------------------------------------------
  const CONV = ["dirichlet", "gcd", "lcm"];
  const STAGE = {initial: "準備", transform: "変換", "a-zeta": "A のゼータ", "b-zeta": "B のゼータ", product: "要素積", "h-mobius": "逆変換", direct: "積へ集計", done: "完了"};
  function primesUpTo(n) { const out = []; for (let p = 2; p <= n; ++p) { let ok = true; for (let d = 2; d * d <= p; ++d) if (p % d === 0) { ok = false; break; } if (ok) out.push(p); } return out; }
  function corePanels(mode, f, n) {
    const op = f.operation, conv = CONV.includes(mode), panels = [];
    const row = (title, values, id) => {
      const hot = [], states = values.map((_, i) => (i === 0 ? "outside" : ""));
      if (op && (op.kind === "add" || op.kind === "subtract") && f.active === id) { hot.push(op.source, op.target); states[op.source] = "now"; states[op.target] = "changed"; }
      if (op && op.kind === "pair") { const at = id === "a" ? op.i : id === "b" ? op.j : op.target; hot.push(at); states[at] = id === "h" ? "changed" : "now"; }
      if (op && op.kind === "multiply") { hot.push(op.target); states[op.target] = id === "h" ? "changed" : "now"; }
      return strip(title, values, {labels: values.map((_, i) => i), states, hot});
    };
    if (!conv) panels.push(row(`f（作業中。添字 0 は触れない）`, f.a, "a"));
    else {
      const working = mode !== "dirichlet";
      panels.push(row(working ? "A（ゼータ変換の後は A'）" : "入力 A", f.a, "a"), row(working ? "B（ゼータ変換の後は B'）" : "入力 B", f.b, "b"),
        row(mode === "dirichlet" ? "C（添字の積 i·j へ集計）" : "C（要素積 → 逆変換 → 結果）", f.h, "h"));
    }
    if (mode !== "dirichlet") {
      const ps = primesUpTo(n), order = f.stage === "transform" ? (mode.endsWith("mobius") ? ps.slice().reverse() : ps) : f.stage === "h-mobius" ? ps.slice().reverse() : ps;
      panels.push(strip(`素数の順（${STAGE[f.stage] || f.phase}）`, order.map(String), {hot: f.p ? [order.indexOf(f.p)] : [],
        states: order.map(p => (p === f.p ? "now" : f.processed.includes(p) ? "mark" : "pending")), empty: "N 以下に素数はありません。"}));
    }
    const hist = f.history.slice(-12).map(h => [STAGE[h.stage] || h.stage, h.p ?? "—", h.kind === "pair" ? `(${h.i}, ${h.j}) → ${h.target}` : h.kind === "multiply" ? `${h.target}` : `${h.source} → ${h.target}`,
      h.kind === "add" ? `+ ${h.value}` : h.kind === "subtract" ? `− ${h.value}` : h.kind === "pair" ? `+ ${h.value}` : `= ${h.value}`, h.after]);
    panels.push(table(`更新の記録（最後の 12 件。全 ${f.history.length} 件）`, ["段", "p", "添字", "操作", "後"], hist, {hot: last(hist), place: "details", empty: "まだ更新していません。"}));
    return panels;
  }
  function coreRun(mode) {
    return input => {
      const {config, frames} = M.run({...input, mode, focus: 12});
      const end = frames[frames.length - 1], out = end.output.slice(1), conv = CONV.includes(mode);
      const steps = frames.map((f, i) => ({title: f.title, detail: f.description, line: f.line, calls: f.calls, op: i ? 0 : -1,
        state: {phase: f.phase, ...(f.p ? {p: f.p} : {}), ...(f.k ? {k: f.k} : {})}, panels: corePanels(mode, f, config.n)}));
      const result = {values: out.length ? out.join(" ") : "（空）"};
      if (!conv) result.zero = String(end.output[0]);
      return {steps, answers: {}, result};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: CORE_LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: NT_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const OPS = (args, label, query = true) => ({label, args, query});
  const G_TRANS = "約数・倍数のゼータ／メビウス変換", G_CONV = "Dirichlet・GCD・LCM 畳み込みと逆元", G_QUOT = "商 floor(N/i) の表で数える",
    G_PRIME = "素数の個数・和と乗法的関数の総和", G_FACTOR = "64 ビットの素数判定・素因数分解";
  const VALUES = "0〜12 個。法 0 のときは −2^63〜2^63 − 1 の整数（そのまま十進で書けます）。";
  const MODULUS = strField("modulus", "法（0 は long long）", "0 なら C++ の long long と同じく、途中の値が範囲を超えると overflow_error。1〜2^31 − 1 なら値を [0, 法) に直す mod 型（合成数でもよい）。");
  const ZERO = strField("zero", "f[0]（変換しない）", "添字 0 の値。変換では触れずにそのまま残ります。");

  const CORE_POINTS_TRANSFORM = "素数 p ごとに、p の冪の鎖に沿って隣どうしを足す（引く）だけで、約数（倍数）全体の和になります。更新は合計 Σ_p N/p = O(N log log N) 回です。";
  const CORE_POINTS_OVERFLOW = "法 0（long long）では、途中の和や差が −2^63〜2^63 − 1 を外れた時点で overflow_error です。端の値の例を 1 だけ大きくすると確かめられます。";
  const CORE_MODES = [
    core("divisor-zeta", G_TRANS, {
      name: "divisor_zeta_transform", title: "約数ゼータ変換 F[n] = Σ_{d|n} f[d]", keywords: "divisor zeta transform 約数 ゼータ変換 約数和 累積和 高速",
      fields: [strsField("a", "f[1], f[2], …（空白区切り）", VALUES), ZERO, MODULUS],
      stageNote: "素数 p ごとに k を小さい順に f[k·p] += f[k]（p の冪の鎖を小さい指数から大きい指数へ累積）",
      resultLabels: {values: "F[1], F[2], …", zero: "f[0]（そのまま）"},
      examples: [
        {name: "C++ の使用例（f = 1, 2, …, 6、f[0] = 99）", input: {a: ["1", "2", "3", "4", "5", "6"], zero: "99", modulus: "0"}},
        {name: "f = 1（約数の個数 τ になる）", input: {a: ["1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1"], zero: "0", modulus: "0"}},
        {name: "mod 12（合成数の法）", input: {a: ["11", "5", "8", "3", "0", "7"], zero: "0", modulus: "12"}},
        {name: "端の値（ちょうど 2^63 − 1 に届く）", input: {a: ["9223372036854775806", "-9223372036854775807", "1"], zero: "0", modulus: "0"}},
      ],
      points: [CORE_POINTS_TRANSFORM, "k を小さい順に回すので、f[k] はすでに p の小さい冪の分を含んでいて、f[k·p^e] へ順に伝わります。",
        "添字 0 は変換に使わず、値もそのまま残ります。上限 N が int に収まらない長さは length_error。", CORE_POINTS_OVERFLOW],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの ps は PrimeSieve で求めた n 以下の素数です。「素数 p の処理が完了」には対応する行がないので塗りません。"],
    }),
    core("divisor-mobius", G_TRANS, {
      name: "divisor_mobius_transform", title: "約数メビウス変換（約数ゼータ変換の逆）", keywords: "divisor mobius transform 約数 メビウス変換 逆変換 μ 包除",
      fields: [strsField("a", "F[1], F[2], …（空白区切り）", VALUES), ZERO, MODULUS],
      stageNote: "素数を大きい順、k も大きい順に f[k·p] −= f[k]（ゼータ変換の更新を逆順に取り消す）",
      resultLabels: {values: "f[1], f[2], …", zero: "f[0]（そのまま）"},
      examples: [
        {name: "C++ の使用例（id から φ = μ * id）", input: {a: ["1", "2", "3", "4", "5", "6"], zero: "0", modulus: "0"}},
        {name: "τ から 1 に戻す", input: {a: ["1", "2", "2", "3", "2", "4", "2", "4", "3", "4", "2", "6"], zero: "0", modulus: "0"}},
        {name: "mod 998244353（負の値が法で回る）", input: {a: ["2", "-1", "3", "0", "-2", "4"], zero: "5", modulus: "998244353"}},
        {name: "端の値（ちょうど −2^63 に届く）", input: {a: ["9223372036854775807", "-1", "9223372036854775807"], zero: "0", modulus: "0"}},
      ],
      points: ["ゼータ変換の各更新は「足す」だけなので、同じ更新を逆の順に「引く」と元に戻ります。素数も k も逆順にたどります。",
        "結果は f[n] = Σ_{d|n} μ(n/d)·F[d] です。μ は平方因子があれば 0、なければ素因数の個数で符号が決まります。", CORE_POINTS_TRANSFORM, CORE_POINTS_OVERFLOW],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの ps は PrimeSieve で求めた n 以下の素数です。「素数 p の処理が完了」には対応する行がないので塗りません。"],
    }),
    core("multiple-zeta", G_TRANS, {
      name: "multiple_zeta_transform", title: "倍数ゼータ変換 F[n] = Σ_{n|m} f[m]", keywords: "multiple zeta transform 倍数 ゼータ変換 倍数和 gcd",
      fields: [strsField("a", "f[1], f[2], …（空白区切り）", VALUES), ZERO, MODULUS],
      stageNote: "素数 p ごとに k を大きい順に f[k] += f[k·p]（p の冪の鎖を大きい指数から小さい指数へ累積）",
      resultLabels: {values: "F[1], F[2], …", zero: "f[0]（そのまま）"},
      examples: [
        {name: "C++ の使用例（f = 1, 2, …, 6）", input: {a: ["1", "2", "3", "4", "5", "6"], zero: "0", modulus: "0"}},
        {name: "f = 1（N 以下の倍数の個数）", input: {a: ["1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1"], zero: "0", modulus: "0"}},
        {name: "端の値でもあふれない入力", input: {a: ["9223372036854775807", "-9223372036854775808", "1"], zero: "99", modulus: "0"}},
      ],
      points: ["上限 N より大きい倍数は数えません。GCD 畳み込みの最初の段です。", "k を大きい順に回すので、f[k·p] はすでに p の大きい冪の分を含んでいます。", CORE_POINTS_TRANSFORM],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの ps は PrimeSieve で求めた n 以下の素数です。「素数 p の処理が完了」には対応する行がないので塗りません。"],
    }),
    core("multiple-mobius", G_TRANS, {
      name: "multiple_mobius_transform", title: "倍数メビウス変換（倍数ゼータ変換の逆）", keywords: "multiple mobius transform 倍数 メビウス変換 逆変換 gcd ちょうど",
      fields: [strsField("a", "F[1], F[2], …（空白区切り）", VALUES), ZERO, MODULUS],
      stageNote: "素数を大きい順、k を小さい順に f[k] −= f[k·p]（倍数ゼータ変換の更新を逆順に取り消す）",
      resultLabels: {values: "f[1], f[2], …", zero: "f[0]（そのまま）"},
      examples: [
        {name: "C++ の使用例（21, 12, 9, 4, 5, 6）", input: {a: ["21", "12", "9", "4", "5", "6"], zero: "0", modulus: "0"}},
        {name: "倍数の個数から 1 つずつに戻す", input: {a: ["12", "6", "4", "3", "2", "2", "1", "1", "1", "1", "1", "1"], zero: "0", modulus: "0"}},
        {name: "端の値（ちょうど −2^63 に届く）", input: {a: ["-1", "9223372036854775807", "0"], zero: "0", modulus: "0"}},
      ],
      points: ["「GCD が n の倍数」の集計から「GCD がちょうど n」へ戻すときに使います。", "結果は f[n] = Σ_{kn≤N} μ(k)·F[kn] です。", CORE_POINTS_TRANSFORM, CORE_POINTS_OVERFLOW],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの ps は PrimeSieve で求めた n 以下の素数です。「素数 p の処理が完了」には対応する行がないので塗りません。"],
    }),
    core("dirichlet", G_CONV, {
      name: "dirichlet_convolution", title: "Dirichlet 畳み込み c[n] = Σ_{ij=n} a[i]·b[j]", keywords: "dirichlet convolution ディリクレ畳み込み 乗法的関数 約数",
      fields: [strsField("a", "a[1], a[2], …", VALUES), strsField("b", "b[1], b[2], …", VALUES), MODULUS],
      stageNote: "すべての組 (i, j) で i·j ≤ N のものについて、c[i·j] += a[i]·b[j]（添字の和ではなく積へ集計）",
      resultLabels: {values: "c[1], c[2], …"},
      examples: [
        {name: "C++ の使用例（1 * 1 = 約数の個数 τ）", input: {a: ["1", "1", "1", "1", "1", "1"], b: ["1", "1", "1", "1", "1", "1"], modulus: "0"}},
        {name: "id * 1 = 約数の和 σ", input: {a: ["1", "2", "3", "4", "5", "6", "7", "8"], b: ["1", "1", "1", "1", "1", "1", "1", "1"], modulus: "0"}},
        {name: "長さが違う（短い方を 0 で補う）", input: {a: ["2", "-1", "3"], b: ["-1", "2", "0", "3", "1", "-2"], modulus: "0"}},
        {name: "積が上限の近く（3037000499²）", input: {a: ["3037000499", "1"], b: ["3037000499", "1"], modulus: "0"}},
      ],
      points: ["組の数は Σ_i N/i = O(N log N) です。出力の長さは長い方の入力と同じで、N を超える積は捨てます。",
        "1 * 1 = τ（約数の個数）、id * 1 = σ（約数の和）、μ * 1 = ε のように、乗法的関数の関係を表の計算で確かめられます。",
        "long long では、各積 a[i]·b[j] と足した後の値が範囲を超えると overflow_error です。"],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの a・b の添字 0 は使いません（C++ も 1 から回します）。N は結果の上限で、N を超える積は break で飛ばします。"],
    }),
    core("gcd", G_CONV, {
      name: "gcd_convolution", title: "GCD 畳み込み c[k] = Σ_{gcd(i,j)=k} a[i]·b[j]", keywords: "gcd convolution 最大公約数 畳み込み 倍数ゼータ メビウス",
      fields: [strsField("a", "a[1], a[2], …", VALUES), strsField("b", "b[1], b[2], …", VALUES), MODULUS],
      stageNote: "A と B を倍数ゼータ変換 → 同じ添字どうしを掛ける → 倍数メビウス変換で「ちょうど」に戻す",
      resultLabels: {values: "c[1], c[2], …"},
      examples: [
        {name: "C++ の使用例（1〜6 と 6〜1）", input: {a: ["1", "2", "3", "4", "5", "6"], b: ["6", "5", "4", "3", "2", "1"], modulus: "0"}},
        {name: "mod 12（合成数の法）", input: {a: ["11", "5", "8", "3", "0", "7"], b: ["5", "11", "2", "6", "9", "1"], modulus: "12"}},
        {name: "1 と 1（GCD ごとの組の数）", input: {a: ["1", "1", "1", "1", "1", "1", "1", "1"], b: ["1", "1", "1", "1", "1", "1", "1", "1"], modulus: "0"}},
      ],
      points: ["倍数ゼータ変換後の A'[k]·B'[k] は「i も j も k の倍数」の組、つまり GCD が k の倍数の組の和です。倍数メビウス変換で GCD がちょうど k に分けます。",
        "変換 3 回と要素積で O(N log log N)。逆元や除算は使わないので、合成数の法でも動きます。",
        "小さい GCD にも大きい添字の組が寄与するので、必要な出力が小さくても入力を先に切ってはいけません。"],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの「倍数ゼータ」「倍数メビウス」は、倍数ゼータ変換・倍数メビウス変換（multiple_zeta_transform などと同じ更新）です。中の手順では、呼び出しの行を塗り「呼び出し中：倍数ゼータ(f)」のように出します。"],
    }),
    core("lcm", G_CONV, {
      name: "lcm_convolution", title: "LCM 畳み込み c[k] = Σ_{lcm(i,j)=k} a[i]·b[j]", keywords: "lcm convolution 最小公倍数 畳み込み 約数ゼータ メビウス",
      fields: [strsField("a", "a[1], a[2], …", VALUES), strsField("b", "b[1], b[2], …", VALUES), MODULUS],
      stageNote: "A と B を約数ゼータ変換 → 同じ添字どうしを掛ける → 約数メビウス変換で「ちょうど」に戻す",
      resultLabels: {values: "c[1], c[2], …"},
      examples: [
        {name: "C++ の使用例（1〜6 と 6〜1）", input: {a: ["1", "2", "3", "4", "5", "6"], b: ["6", "5", "4", "3", "2", "1"], modulus: "0"}},
        {name: "1 と 1（LCM ごとの組の数）", input: {a: ["1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1"], b: ["1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1", "1"], modulus: "0"}},
        {name: "端の値（あふれずに戻る）", input: {a: ["9223372036854775806", "-9223372036854775807", "1"], b: ["1", "0", "-1"], modulus: "0"}},
      ],
      points: ["約数ゼータ変換後の A'[k]·B'[k] は「i も j も k の約数」の組、つまり LCM が k の約数の組の和です。約数メビウス変換で LCM がちょうど k に分けます。",
        "N を超える LCM は出力しません（その組は数えません）。O(N log log N) です。", CORE_POINTS_OVERFLOW],
      omissions: ["要素は 12 個までにしています。",
        "擬似コードの「約数ゼータ」「約数メビウス」は、約数ゼータ変換・約数メビウス変換（divisor_zeta_transform などと同じ更新）です。中の手順では、呼び出しの行を塗り「呼び出し中：約数ゼータ(f)」のように出します。"],
    }),
  ];

  // ---- 移してきた 13 件と、商の表の Dirichlet 逆元 ----------------------------------------------
  const PREFIX = NS ? Object.entries(NS.PREFIX).map(([k, v]) => [k, v.name]) : [];
  const MULT = NS ? Object.entries(NS.MULT).map(([k, v]) => [k, v.name]) : [];
  const WEIGHT = NS ? Object.entries(NS.WEIGHT).map(([k, v]) => [k, v.name]) : [];
  const N3000 = "0〜3000。", N1000 = "0〜1000。";
  const CONV_MODES = !NS ? [] : [
    variant(NS, "dirichlet_inverse", G_CONV, {
      title: "Dirichlet 逆元（配列）", keywords: "dirichlet inverse ディリクレ逆元 逆関数 μ mobius 単数",
      fields: [strsField("f", "f[1], f[2], …（空白区切り）", "0〜30 個。各値は −10^18〜10^18（多倍長整数として計算）。")],
      stageNote: "g(1) = 1/f(1) から始め、確定した g(i) を倍数 i·j へ −g(i)·f(j) として配る（g(i·j) は配り終わった時点で確定）",
      resultLabels: {inverse: "g[1], g[2], …"},
      examples: [
        {name: "C++ の使用例（1 の逆元は μ）", input: {f: ["1", "1", "1", "1", "1", "1", "1", "1", "1", "1"]}},
        {name: "id の逆元（μ·id）", input: {f: ["1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12"]}},
        {name: "f(1) = −1（単数 −1 で割る）", input: {f: ["-1", "2", "0", "1", "3"]}},
        {name: "f(1) = 2 は単数でない（nullopt）", input: {f: ["2", "1", "1"]}},
      ],
      points: ["f * g = ε（ε(1) = 1、ほかは 0）となる g です。Σ_{d|n} f(d)·g(n/d) = 0（n ≥ 2）を g(n) について解きます。",
        "i の小さい順に、確定した g(i) を倍数へ配るので、O(N log N) 回の掛け算で済みます。",
        "f(1) の逆元が要ります。ここでは整数（多倍長整数）なので f(1) = ±1 のときだけで、それ以外は nullopt です。mod 素数なら f(1) ≠ 0 で逆元があります。"],
      omissions: ["要素は 30 個までにしています。逆元を取る関数は、C++ の使用例と同じく「±1 だけが単数」の整数にしています。"],
    }),
    variant(NS, "multiplicative_function_sum", G_CONV, {
      title: "乗法的関数の表と累積和（SPF から）", keywords: "multiplicative function sums 乗法的関数 spf 最小素因数 累積和 tau sigma phi mu",
      fields: [numField("limit", "limit", "0〜60（C++ は int。負は invalid_argument）。"), choiceField("kind", "関数 f", MULT)],
      stageNote: "i を最小素因数 p の冪 p^e と残り m に分け、f(i) = f(m)·f(p^e) を小さい i から埋める（f(1) = 1）",
      resultLabels: {total: "prefix[limit]"},
      examples: [
        {name: "C++ の使用例（τ、limit 10）", input: {limit: 10, kind: "tau"}},
        {name: "φ（limit 30）", input: {limit: 30, kind: "phi"}},
        {name: "μ（limit 30）", input: {limit: 30, kind: "mu"}},
        {name: "σ（limit 60）", input: {limit: 60, kind: "sigma"}},
      ],
      points: ["SPF（最小素因数）の表から、i/p が p で割れるかで指数 e と p^e を 1 つ前の値から更新します。素因数分解をやり直さないので O(limit) です。",
        "f(p^e) は呼び出し側が (p, e, p^e) から返します。値の型 T と積・和のあふれ（long long なら overflow_error）は C++ の算術の規則どおりです。",
        "prefix[i] = f(1) + … + f(i) も一緒に返します。"],
      omissions: ["limit は 60 までにしています。関数は 6 種類から選びます。"],
    }),
  ];
  const QUOT_MODES = !NS ? [] : [
    variant(NS, "divisor_count_sum", G_QUOT, {
      title: "約数の個数の和 Σ τ(k) = Σ floor(n/i)", keywords: "divisor count sum 約数個数 和 tau 商 列挙 floor",
      fields: [strField("n", "n", N3000)],
      stageNote: "floor(n/i) が同じ i の区間 [l, r] ごとに、(r − l + 1) × floor(n/i) をまとめて足す",
      resultLabels: {result: "Σ_{k≤n} τ(k)"},
      examples: [
        {name: "C++ の使用例（n = 10）", input: {n: "10"}},
        {name: "n = 100", input: {n: "100"}},
        {name: "平方数（n = 36）", input: {n: "36"}},
        {name: "n = 0", input: {n: "0"}},
      ],
      points: ["Σ_{k≤n} τ(k) は「i が k を割る」組の数で、i ごとの倍数の個数 floor(n/i) の和です。floor(n/i) は 2√n 種類ほどしかないので O(√n) です。",
        "区間の右端は r = floor(n / floor(n/l)) です。C++ は 128 ビット整数で返します（n は 64 ビット全域）。"],
      omissions: ["n は 3000 までにしています（区間 1 つが 1 手順）。"],
    }),
    variant(NS, "summatory_totient", G_QUOT, {
      title: "φ の総和 Φ(n)（メモつき再帰）", keywords: "summatory totient euler phi 総和 du jiao 杜教筛 メモ 再帰",
      fields: [numField("precompute", "precompute（篩の上限）", "1〜3000（C++ の既定は 10^6）。0 以下は invalid_argument。")],
      ops: {query: OPS([["n", "n"]], "Φ(n) = Σ_{i≤n} φ(i)")},
      addHint: "query は 8 個まで。n は 0〜3000。",
      stageNote: "Φ(n) = n(n+1)/2 − Σ_{d≥2} Φ(floor(n/d))。右辺は商ごとにまとめ、小さい n は篩の表、大きい n はメモから引く",
      resultLabels: {memo_size: "memo_size()"},
      examples: [
        {name: "C++ の使用例（precompute 16、Φ(10)）", input: {precompute: 16, ops: [["query", 10]]}},
        {name: "表に無い n（precompute 4、Φ(100)）", input: {precompute: 4, ops: [["query", 100]]}},
        {name: "メモを共有する（100 → 50 → 100）", input: {precompute: 8, ops: [["query", 100], ["query", 50], ["query", 100]]}},
      ],
      points: ["Σ_{d≤n} φ(d)·floor(n/d) = n(n+1)/2（Σ_{d|k} φ(d) = k の和）から、Φ(n) を小さい商の Φ で表します（杜教筛）。",
        "篩で precompute までの Φ を前計算し、それより大きい値はメモします。前計算を n^(2/3) 程度にすると O(n^(2/3)) です。",
        "同じオブジェクトへの問い合わせはメモを共有するので、2 回目以降は速くなります。値は 128 ビット整数です。"],
      omissions: ["precompute と n は 3000 まで、問い合わせは 8 個までにしています。篩の帯は先頭 41 個です。"],
    }),
    variant(NS, "mertens", G_QUOT, {
      title: "Mertens 関数 M(n) = Σ μ(i)（メモつき再帰）", keywords: "mertens function mobius 総和 メモ 再帰 du jiao",
      fields: [numField("precompute", "precompute（篩の上限）", "1〜3000（C++ の既定は 10^6）。0 以下は invalid_argument。")],
      ops: {query: OPS([["n", "n"]], "M(n) = Σ_{i≤n} μ(i)")},
      addHint: "query は 8 個まで。n は 0〜3000。",
      stageNote: "M(n) = 1 − Σ_{d≥2} M(floor(n/d))。右辺は商ごとにまとめ、小さい n は篩の表、大きい n はメモから引く",
      resultLabels: {memo_size: "memo_size()"},
      examples: [
        {name: "C++ の使用例（precompute 4、M(10)）", input: {precompute: 4, ops: [["query", 10]]}},
        {name: "M(1000)（precompute 10）", input: {precompute: 10, ops: [["query", 1000]]}},
        {name: "メモを共有する（200 → 100 → 0）", input: {precompute: 6, ops: [["query", 200], ["query", 100], ["query", 0]]}},
      ],
      points: ["Σ_{d≤n} M(floor(n/d)) = 1（μ * 1 = ε の累積和）から M(n) を小さい商の M で表します。",
        "篩で precompute までの M を前計算し、それより大きい値はメモします。M(0) = 0。",
        "問い合わせどうしでメモを共有します。値は 128 ビット整数で返します。"],
      omissions: ["precompute と n は 3000 まで、問い合わせは 8 個までにしています。篩の帯は先頭 41 個です。"],
    }),
    variant(NS, "square_free_counting", G_QUOT, {
      title: "平方因子を持たない数の個数", keywords: "square free counting 平方因子 無平方 squarefree 包除 mobius",
      fields: [strField("n", "n", "0〜3600。")],
      stageNote: "Σ_{i≤√n} μ(i)·floor(n/i²)（i² の倍数を μ の符号で足し引きする包除原理）",
      resultLabels: {result: "square_free_count(n)"},
      examples: [
        {name: "C++ の使用例（n = 10）", input: {n: "10"}},
        {name: "n = 100", input: {n: "100"}},
        {name: "n = 3600（√n = 60）", input: {n: "3600"}},
      ],
      points: ["平方因子を持つ数は、ある素数 p について p² の倍数です。μ(i) を係数に i² の倍数の個数を包除すると、平方因子なしの数が残ります。",
        "μ は √n まで篩えば足りるので O(√n) です。√n が 5·10^6（既定の予算）を超えると length_error。"],
      omissions: ["n は 3600（√n = 60）までにしています。"],
    }),
    variant(NS, "dirichlet_prefix_product", G_QUOT, {
      title: "商の表の Dirichlet 積（双曲線法）", keywords: "dirichlet prefix product quotient prefix 双曲線法 hyperbola 累積和 商",
      fields: [strField("n", "N", N1000), choiceField("f", "f（F は累積和）", PREFIX), choiceField("g", "g（G は累積和）", PREFIX)],
      stageNote: "商 x ごとに H(x) = Σ_{i≤√x} (f(i)·G(x/i) + g(i)·F(x/i)) − F(√x)·G(√x)",
      resultLabels: {total: "H(N)"},
      examples: [
        {name: "C++ の使用例（1 * 1、N = 20）", input: {n: "20", f: "one", g: "one"}},
        {name: "μ * 1 = ε（N = 100）", input: {n: "100", f: "mobius", g: "one"}},
        {name: "id * 1 = σ の累積和（N = 60）", input: {n: "60", f: "id", g: "one"}},
      ],
      points: ["ij ≤ x の組を、i ≤ √x の部分と j ≤ √x の部分に分けて数え、両方に入る i, j ≤ √x の組を 1 回引きます（Dirichlet の双曲線法）。",
        "F・G は N の商 x = floor(N/j) だけで持つ表（QuotientPrefix）です。x/i も N の商なので、表を引くだけで済みます。全体で O(N^(3/4))。",
        "表の上限が違うと invalid_argument です。"],
      omissions: ["N は 1000 までにしています。関数は 6 種類から選びます（C++ は累積和を返す任意の関数）。"],
    }),
    variant(NS, "dirichlet_prefix_inverse", G_QUOT, {
      name: "dirichlet_inverse", title: "商の表の Dirichlet 逆元", keywords: "dirichlet prefix inverse 逆元 商 quotient prefix mertens μ",
      fields: [strField("n", "N", N1000), choiceField("f", "f（F は累積和）", PREFIX)],
      stageNote: "小さい商 x から R(x) = (1 − Σ_{i≥2} f(i)·R(floor(x/i))) / f(1)。i は floor(x/i) が同じ区間にまとめる",
      resultLabels: {total: "R(N)"},
      examples: [
        {name: "C++ の使用例（1 の逆元 μ の累積和、N = 20）", input: {n: "20", f: "one"}},
        {name: "μ の逆元は 1（N = 100）", input: {n: "100", f: "mobius"}},
        {name: "f(1) = 2 は単数でない（nullopt）", input: {n: "10", f: "double"}},
      ],
      points: ["f * g = ε の累積和は Σ_{i≤x} f(i)·R(x/i) = 1 です。i = 1 の項を分けると R(x) が小さい商の R で表せます。",
        "floor(x/i) が同じ i をまとめるので、x ごとに O(√x)、全体で O(N^(3/4)) です。",
        "f(1) の逆元が無ければ nullopt。N = 0 なら空の表を返します。"],
      omissions: ["N は 1000 までにしています。関数は 6 種類から選び、逆元は整数（±1 だけが単数）で取ります。"],
    }),
  ];
  const PRIME_MODES = !NS ? [] : [
    variant(NS, "prime_counting", G_PRIME, {
      title: "素数の個数 π(N)（Lucy DP）", keywords: "prime counting lucy dp 素数 個数 pi 商",
      fields: [strField("n", "N", N3000)],
      ops: {count_quotient: OPS([["x", "x"]], "π(x)（x は N の商）count_quotient(x)")},
      addHint: "count_quotient は 8 個まで。x は 0〜3000 で、floor(N/i) の形でなければ invalid_argument。",
      stageNote: "商 x ごとに S(x) = x − 1 から始め、素数 p ≤ √N ごとに S(x) −= S(floor(x/p)) − S(p − 1)（x ≥ p²）",
      resultLabels: {count: "count()"},
      examples: [
        {name: "C++ の使用例（N = 100、π(10)）", input: {n: "100", ops: [["count_quotient", 10]]}},
        {name: "N = 3000", input: {n: "3000", ops: [["count_quotient", 3000], ["count_quotient", 1000], ["count_quotient", 54]]}},
        {name: "商ごとの π（33・7・1）", input: {n: "100", ops: [["count_quotient", 33], ["count_quotient", 7], ["count_quotient", 1]]}},
      ],
      points: ["S(x) は「x 以下で、p 未満の素数で割れない 2 以上の数」の個数です。p で消えるのは最小素因数が p の合成数で、その数は S(x/p) − S(p − 1) です。",
        "x を大きい順に更新するので、S(x/p) はまだ前の段の値です。O(N^(3/4))。",
        "count_quotient(x) は N の商 x の π(x) を返し、商でない x は invalid_argument。√N が予算（5·10^6）を超えると length_error。"],
      omissions: ["N は 3000 まで、問い合わせは 8 個までにしています。"],
    }),
    variant(NS, "prime_sum", G_PRIME, {
      title: "素数の和（prime_sum_sieve）", keywords: "prime sum 素数 和 lucy dp 完全乗法的 prime_sum_sieve",
      fields: [strField("n", "N", N3000), choiceField("weight", "h", WEIGHT)],
      stageNote: "商 x ごとに S(x) = Σ_{2≤i≤x} h(i) から始め、素数 p ごとに S(x) −= h(p)·(S(x/p) − S(p − 1))（x ≥ p²）",
      resultLabels: {total: "S(N)"},
      examples: [
        {name: "C++ の使用例（N = 100 の素数の和）", input: {n: "100", weight: "1"}},
        {name: "素数の個数（h = 1）", input: {n: "1000", weight: "0"}},
        {name: "素数の 2 乗の和", input: {n: "3000", weight: "2"}},
      ],
      points: ["h が完全乗法的なら、最小素因数が p の合成数 p·m の h は h(p)·h(m) なので、Lucy DP の「個数」を「h の和」に置き換えられます。",
        "prime_sum(n) は h(p) = p の場合で、結果は多倍長整数です。prime_sum_sieve は prefix と weight を渡す一般形です。"],
      omissions: ["N は 3000 までにしています。h は 1・p・p² から選びます。"],
    }),
    variant(NS, "min25_sieve", G_PRIME, {
      title: "Min_25 篩（乗法的関数の総和）", keywords: "min25 sieve 乗法的関数 総和 素数 多項式 stirling",
      fields: [strField("n", "N", N3000), choiceField("kind", "関数 f", MULT)],
      stageNote: "前半：f(p) の次数ごとに Σ_{p≤x} p^d を篩う。後半：大きい素数から合成数の分を足し戻す",
      resultLabels: {total: "Σ_{i≤N} f(i)"},
      examples: [
        {name: "C++ の使用例（φ の総和、N = 100）", input: {n: "100", kind: "phi"}},
        {name: "τ の総和（N = 1000）", input: {n: "1000", kind: "tau"}},
        {name: "μ の総和（Mertens、N = 3000）", input: {n: "3000", kind: "mu"}},
      ],
      points: ["f(p) が p の多項式なら、次数 d ごとに Σ_{p≤x} p^d を prime_sum_sieve で求めて係数をかけて足せます。初期値の Σ i^d は Stirling 数と二項係数で、除算なしに求めます。",
        "後半は multiplicative_summatory と同じで、全ての商 x について Σ_{i≤x} f(i) が得られます。",
        "合成数の法の環でも動きます（逆元を使いません）。多項式の次数が 12 を超えると length_error。"],
      omissions: ["N は 3000 までにしています。関数は 6 種類から選びます。"],
    }),
    variant(NS, "multiplicative_summatory", G_PRIME, {
      title: "乗法的関数の総和（素数での和から）", keywords: "multiplicative summatory 乗法的関数 総和 逆順の篩 min25 後半",
      fields: [strField("n", "N", N3000), choiceField("kind", "関数 f", MULT)],
      stageNote: "大きい素数 p から順に、x ≥ p² の商で T(x) += f(p^e)·(T(x/p^e) − P(p)) + f(p^(e+1))。最後に f(1) = 1 を足す",
      resultLabels: {total: "Σ_{i≤N} f(i)"},
      examples: [
        {name: "C++ の使用例（τ の総和、N = 100）", input: {n: "100", kind: "tau"}},
        {name: "σ の総和（N = 1000）", input: {n: "1000", kind: "sigma"}},
        {name: "φ の総和（N = 3000）", input: {n: "3000", kind: "phi"}},
      ],
      points: ["素数での和 P(x) = Σ_{p≤x} f(p) の表を受け取り、最小素因数が p 以上の数だけの和を、p を大きい方から下げながら広げていきます。",
        "x を大きい順に見るので、T(x/p^e) はまだ「p より大きい素数だけ」の段の値です。全ての商の総和を O(√N) 個の値で持ちます。"],
      omissions: ["N は 3000 までにしています。素数での和は、min25_sieve の前半（多項式の素数和）で作ってから渡しています。"],
    }),
  ];
  const FACTOR_MODES = !NF ? [] : [
    variant(NF, "primality", G_FACTOR, {
      name: "miller_rabin", title: "64 ビットの Miller–Rabin 素数判定", keywords: "miller rabin primality 素数判定 is_prime_64 決定的 64bit",
      fields: [strField("n", "n", "0〜2^64 − 1 の整数（そのまま十進で書けます）。")],
      stageNote: "2〜37 で割る → n − 1 = 2^s·d → 7 つの基底で a^d から二乗を続け、1 か n − 1 が出るかを見る",
      resultLabels: {is_prime: "is_prime_64(n)"},
      examples: [
        {name: "C++ の使用例（2^64 − 59 は素数）", input: {n: "18446744073709551557"}},
        {name: "C++ の使用例（341550071728321 は合成数）", input: {n: "341550071728321"}},
        {name: "Carmichael 数 561（3 で割れる）", input: {n: "561"}},
        {name: "強擬素数 3215031751（底 2 は通り、底 325 で見抜く）", input: {n: "3215031751"}},
      ],
      points: ["n が素数なら、どの a でも a^d ≡ 1 か、ある r < s で a^(2^r·d) ≡ −1 です。どちらも出なければ a は合成数の証拠です。",
        "基底 2, 325, 9375, 28178, 450775, 9780504, 1795265022 は 2^64 未満のすべての合成数に証拠を持つので、判定は決定的です。",
        "掛け算は 64 ビットを超えないよう安全な mod 乗算で行います。"],
      omissions: ["図では多倍長整数で同じ値を計算しています。"],
    }),
    variant(NF, "rho", G_FACTOR, {
      name: "pollard_rho", title: "64 ビットの Pollard–Rho 素因数分解", keywords: "pollard rho brent 素因数分解 factorize_64 64bit",
      fields: [strField("n", "n", "1〜2^64 − 1（0 は invalid_argument）。"), strField("seed", "seed", "乱数の初期値（0〜2^64 − 1。C++ の既定は 0x72686f = 7497839）。")],
      stageNote: "スタックから数を取り出し、素数なら答えへ、合成数なら Rho（Brent の倍増と 128 個まとめた gcd）で約数 d を見つけて d と v/d を積む",
      resultLabels: {factors: "factorize_64(n)"},
      examples: [
        {name: "C++ の使用例（1000000007 × 1000000009）", input: {n: "1000000016000000063", seed: "7497839"}},
        {name: "小さい素因数が多い（2^4·3^2·5·7·11）", input: {n: "55440", seed: "7497839"}},
        {name: "2^64 − 1 = 3·5·17·257·641·65537·6700417", input: {n: "18446744073709551615", seed: "7497839"}},
        {name: "素数の 2 乗（4294967291²）", input: {n: "18446744030759878681", seed: "7497839"}},
      ],
      points: ["f(z) = z² + c (mod n) の列は、n の素因数 p を法として見ると √p 程度で循環します。x と y の差が p の倍数になった所で gcd(|x − y|, n) に p が出ます。",
        "Brent の方法：区間の長さ r を倍にしながら、区間の始めの x と後の y を比べます。gcd は |x − y| を 128 個掛けた積でまとめて取り、g = n になったら 1 歩ずつ戻ります。",
        "乱数（SplitMix64）は seed から始め、約数を探すたびに進みます。期待 O(n^(1/4))、最悪時間の保証はありません。"],
      omissions: ["図では多倍長整数で同じ値を計算しています。倍増の記録は最後の 14 区間です。"],
    }),
  ];

  const modes = [...CORE_MODES.slice(0, 4), ...CORE_MODES.slice(4), ...CONV_MODES, ...QUOT_MODES, ...PRIME_MODES, ...FACTOR_MODES];
  Viewer.start({folder: "number_theory_convolution", category: "number_theory_convolution", categoryName: "高度な数論", groupId: "math", groupName: "数学", defaultMode: "divisor-zeta", modes});
})();
