/* 基本数論（number_theory_basic）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 8 件（GCD・拡張 Euclid・mod 累乗・mod 逆元・篩・SPF・素因数分解・約数）は model.js（NumberTheoryModel）の場面を共通の枠に載せ、
 * 移してきた 26 件は modular_model.js（NTModular）・arithmetic_model.js（NTArithmetic）の計算モデルを使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, NumberTheoryModel, NTModular, NTArithmetic */
(function () {
  "use strict";
  const F = Figures, M = NumberTheoryModel, LEGEND = F.LEGEND;
  const NM = typeof NTModular === "object" ? NTModular : null, NA = typeof NTArithmetic === "object" ? NTArithmetic : null;
  const docs = name => `../../docs/number_theory_basic/${name}.md`, code = name => `../../number_theory_basic/${name}.hpp`;
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const last = rows => (rows.length ? [rows.length - 1] : []);

  // ---- 図の部品 -------------------------------------------------------------------------
  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "要素がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, cols: panel.cols,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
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
  const NT_LEGEND = [LEGEND.now, LEGEND.changed, ["mark", "答え・確定した値"]];
  const SIEVE_LEGEND = [LEGEND.now, LEGEND.changed, ["mark", "素数（確定）"], ["outside", "消した数（素数でない）"]];
  const strip = (title, values, {labels, states, hot, place, empty, cols} = {}) => ({title, place, empty, strip: values, labels, states, hot, cols});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});
  const vars = (title, pairs, opts) => table(title, ["変数", "値"], pairs, opts);

  // ---- 基本の 8 件（model.js の場面を手順にする）------------------------------------------
  const dash = x => (x === null || x === undefined ? "—" : x);
  function corePanels(mode, f) {
    const history = (f.history || []).map(h => [h.dividend, h.divisor, h.q, h.remainder]);
    const divisions = table("割り算の記録（割られる数 = 割る数 × 商 + 余り）", ["割られる数", "割る数", "商", "余り"], history, {hot: last(history), empty: "まだ割っていません。"});
    if (mode === "gcd") return [vars("いまの 2 つの数（r₀ を r₁ で割り、(r₁, 余り) へ進む）", [["r₀", f.r0], ["r₁", f.r1]]), divisions];
    if (mode === "extended" || mode === "inverse") {
      const yName = mode === "inverse" ? "m の係数 y" : "b の係数 y";
      return [table("余りと係数（どの行も a·x + " + (mode === "inverse" ? "m" : "b") + "·y = 余り）", ["", "余り", "a の係数 x", yName], [["r₀", f.r0, f.x0, f.y0], ["r₁", f.r1, dash(f.x1), dash(f.y1)]]), divisions];
    }
    if (mode === "pow") {
      const bits = (f.bits || []).map(b => [b.weight, b.bit, b.base, b.previous, b.acc]);
      return [vars("result・value・残りの指数（result × value^残り ≡ a^e を保つ）", [["result（積）", f.acc], ["value（底）", f.value], ["残りの指数", f.remaining]]),
        table("処理したビット（下の桁から）", ["重み", "bit", "そのときの底", "前の積", "後の積"], bits, {hot: last(bits), empty: "まだ処理していません。"})];
    }
    if (mode === "sieve") {
      const t = f.table || [], done = f.phase === "完了";
      return [strip("0〜N（強調はこの手順で消した数。印は素数）", t.map((_, n) => n), {cols: 10, hot: f.marked || [],
        states: t.map((yes, n) => (!yes ? "outside" : done ? "mark" : ""))})];
    }
    if (mode === "spf") {
      const t = f.table || [], hot = [f.i, ...(f.products || []).map(p => p.value)].filter(x => x !== null && x !== undefined);
      const panels = [strip("SPF[n]（n の最小素因数。— はまだ決まっていない。強調は今の i と、この手順で決めた i·p）", t.map((p, n) => (n >= 2 && !p ? "—" : p)),
        {cols: 10, labels: t.map((_, n) => `n=${n}`), hot, states: t.map((p, n) => (n >= 2 && p === n ? "mark" : ""))})];
      if ((f.route || []).length || f.phase === "分解") panels.push(table("factorize：SPF をたどって割る", ["割る前", "p", "指数", "割った後"], f.route.map(r => [r.before, r.p, r.exponent, r.after]), {hot: last(f.route), empty: "1 なので空です。"}));
      else panels.push(table("この手順で決めた SPF[i·p] = p", ["i·p", "p"], (f.products || []).map(p => [p.value, p.p]), {empty: "p ≤ SPF[i] かつ i·p ≤ N の素数がありません。"}));
      return panels;
    }
    if (mode === "factor") {
      const trials = (f.trials || []).map(t => [t.p, t.before, t.exponent, t.after]);
      return [vars("残りと候補", [["残り", f.remaining], ["候補 p", dash(f.p)]]), table("取り出した素数の冪", ["p", "指数"], f.factors || [], {empty: "まだありません。"}),
        table("試し割り（p ≤ 残り / p の間）", ["p", "割る前", "指数", "割った後"], trials, {hot: last(trials), place: "details", empty: "まだ試していません。"})];
    }
    const trials = (f.trials || []).map(t => [t.d, t.divides ? "はい" : "いいえ", dash(t.partner)]);
    return [strip("small（d ≤ n/d の約数 d。昇順）", f.small || [], {states: (f.small || []).map(() => "mark"), empty: "まだありません。"}),
      strip("large（対になる n/d。降順に増える。最後に逆順でつなぐ）", f.large || [], {empty: "まだありません。"}),
      ...(f.divisors ? [strip("divisors(n)（昇順）", f.divisors, {states: f.divisors.map(() => "mark")})] : []),
      table("調べた d", ["d", "割り切れる", "n/d"], trials, {hot: last(trials), place: "details", empty: "まだ調べていません。"})];
  }
  function coreState(mode, f) {
    const s = {phase: f.phase};
    if (["gcd", "extended", "inverse"].includes(mode)) Object.assign(s, {r0: f.r0, r1: f.r1}, f.q !== undefined ? {q: f.q} : {});
    else if (mode === "pow") Object.assign(s, {result: f.acc, value: f.value, exponent: f.remaining});
    else if (mode === "sieve") Object.assign(s, f.p ? {p: f.p} : {});
    else if (mode === "spf") Object.assign(s, f.i !== null ? {i: f.i} : {}, f.remaining !== null ? {n: f.remaining} : {});
    else if (mode === "factor") Object.assign(s, {n: f.remaining}, f.p !== null ? {p: f.p} : {});
    else if (f.d !== null && f.d !== undefined) s.d = f.d;
    return s;
  }
  function coreRun(mode) {
    return input => {
      const {frames} = M.run({...input, mode});
      const end = frames[frames.length - 1];
      const steps = frames.map((f, i) => ({title: f.title, detail: f.description, op: i ? 0 : -1, state: coreState(mode, f), panels: corePanels(mode, f), line: f.line}));
      const result = {result: end.result};
      if (end.extra) result.detail = end.extra;
      return {steps, answers: {}, result};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: NT_LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), run: coreRun(id), draw: drawPanels, code: M.code[id]};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: NT_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: def.source || code(def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const OPS = (args, label, query = true) => ({label, args, query});
  const G_GCD = "GCD・逆元・合同式", G_POW = "累乗・根・位数・離散対数", G_PRIME = "素数・約数・乗法的関数", G_FLOOR = "Floor Sum とその仲間", G_ALG = "二項係数・連分数・二次の整数";
  const S64 = "−2^63〜2^63 − 1 の整数（そのまま十進で書けます）。", U64 = "0〜2^64 − 1 の整数。";

  const CORE_MODES = [
    core("gcd", G_GCD, {
      name: "gcd_lcm", title: "GCD・LCM（互除法）", keywords: "gcd lcm 最大公約数 最小公倍数 ユークリッドの互除法 euclid",
      fields: [strField("a", "a", S64), strField("b", "b", S64)],
      stageNote: "gcd(a, b) = gcd(b, a mod b) を、余りが 0 になるまで繰り返す（絶対値で計算）",
      resultLabels: {result: "gcd(a, b)", detail: "lcm(a, b)"},
      examples: [
        {name: "C++ の使用例（−18, 24）", input: {a: "-18", b: "24"}},
        {name: "連続する Fibonacci 数（割る回数が最も多い）", input: {a: "89", b: "55"}},
        {name: "0 を含む（LCM は 0）", input: {a: "0", b: "12"}},
        {name: "LCM が 2^64 − 1 を超える（nullopt）", input: {a: "9223372036854775807", b: "-9223372036854775808"}},
      ],
      points: ["余りは毎回小さくなり、2 回で半分以下になるので O(log min(|a|, |b|)) 回で止まります。最後の 0 でない余りが GCD です。",
        "符号は絶対値にしてから計算するので、GCD は非負の unsigned long long です。LLONG_MIN も受け取れます。gcd(0, 0) = 0。",
        "lcm は |a| / gcd × |b| の順に計算し、unsigned long long に収まらなければ nullopt。どちらかが 0 なら 0 です。"],
      omissions: ["図では C++ の unsigned long long の計算を多倍長整数で同じ値に追っています。"],
    }),
    core("extended", G_GCD, {
      name: "extended_gcd", title: "拡張 Euclid の互除法", keywords: "extended gcd 拡張ユークリッド bezout ベズー 係数 一次不定方程式",
      fields: [strField("a", "a", S64), strField("b", "b", S64)],
      stageNote: "各余りを a·x + b·y の形で持ち、次の余り = 前 − 商 × 今 と同じ引き算を係数にもする",
      resultLabels: {result: "gcd", detail: "x, y（a·x + b·y = gcd）"},
      examples: [
        {name: "C++ の使用例（−30, 18）", input: {a: "-30", b: "18"}},
        {name: "Fibonacci 数（89, 55）", input: {a: "89", b: "55"}},
        {name: "(0, 0) は {0, 0, 0}", input: {a: "0", b: "0"}},
        {name: "−2^63 と 2^63 − 1", input: {a: "-9223372036854775808", b: "9223372036854775807"}},
      ],
      points: ["r₀ = |a|, r₁ = |b| と係数 (±1, 0), (0, ±1)（± は a, b の符号）から始め、余りと同じ式で係数を更新するので、どの段でも a·x + b·y = 余りが成り立ちます。",
        "余りが 0 になった段の係数は使わないので計算せずに止めます。こうすると |LLONG_MIN| のような long long に入らない係数を作りません。",
        "返す係数は |x| ≤ |b|/g、|y| ≤ |a|/g 程度に収まりますが、最小の解であるとは限りません。(0, 0) は {0, 0, 0}。"],
      omissions: ["図では係数を多倍長整数で表示します（C++ と同じ値です）。", "図と擬似コードは係数を最初から a, b の符号付きで持ちます。C++ は |a|, |b| の係数 (1, 0), (0, 1) で計算し、最後に a, b の符号で反転します（返す値は同じです）。"],
    }),
    core("inverse", G_GCD, {
      name: "mod_inverse", title: "mod 逆元", keywords: "mod inverse モジュラ逆元 逆数 拡張ユークリッド 合成数法",
      fields: [strField("a", "a", S64), strField("modulus", "法 m", "1〜2^63 − 1。")],
      stageNote: "extended_gcd(a, m) で a·x + m·y = g を求め、g = 1 なら x を [0, m) に直す",
      resultLabels: {result: "mod_inverse(a, m)", detail: "gcd(a, m)"},
      examples: [
        {name: "C++ の使用例（−3, 10）", input: {a: "-3", modulus: "10"}},
        {name: "逆元なし（6, 10）", input: {a: "6", modulus: "10"}},
        {name: "法 1 の代表元は 0", input: {a: "5", modulus: "1"}},
        {name: "大きい素数の法", input: {a: "123456789", modulus: "998244353"}},
      ],
      points: ["a·x ≡ 1 (mod m) ⇔ a·x + m·y = 1 なので、拡張 Euclid で gcd(a, m) = 1 のときの x が逆元です。法が素数でなくても使えます。",
        "gcd ≠ 1 なら逆元はなく nullopt。法 1 では 0 を返します（どの整数も 0 と合同）。",
        "Fermat の小定理 a^(p−2) と違い、法が素数でなくてよく、O(log m) です。"],
      omissions: ["図では係数を多倍長整数で表示します（C++ と同じ値です）。", "図と擬似コードは a の係数を最初から a の符号付きで持ちます。C++ は |a| で計算して最後に符号を反転します（返す値は同じです）。"],
    }),
    core("pow", G_POW, {
      name: "mod_pow", title: "mod 累乗（二分累乗）", keywords: "mod pow modpow 累乗 繰り返し二乗法 二分累乗 binary exponentiation",
      fields: [strField("a", "底 a", S64), strField("exponent", "指数 e", "0〜2^63 − 1。"), strField("modulus", "法 m", "1〜2^63 − 1。")],
      stageNote: "指数を下の桁から見て、1 のビットでは今の底を積に掛け、底を二乗する",
      resultLabels: {result: "mod_pow(a, e, m)", detail: "掛けた指数の合計"},
      examples: [
        {name: "C++ の使用例（−2^10 mod 1000）", input: {a: "-2", exponent: "10", modulus: "1000"}},
        {name: "0^0 = 1", input: {a: "0", exponent: "0", modulus: "7"}},
        {name: "法 1 は常に 0", input: {a: "5", exponent: "3", modulus: "1"}},
        {name: "法 2^63 − 1（積があふれる大きさ）", input: {a: "9000000000000000000", exponent: "13", modulus: "9223372036854775807"}},
      ],
      points: ["e を二進で書くと a^e は「1 のビットの重みの累乗」の積です。底を毎回二乗すれば a^1, a^2, a^4, … が順に出るので、O(log e) 回の乗算で済みます。",
        "底は先に [0, m) に直します。積の初期値は 1 % m（法 1 なら 0）、0^0 = 1。指数が 0 になったら最後の二乗はしません。",
        "C++ は積が 64 ビットに入らないとき、加算と倍増で掛け算をして（mod_multiply）あふれを避けます。"],
      omissions: ["図では多倍長整数で同じ剰余を求めます（C++ の加算・倍増による掛け算は追いません）。"],
    }),
    core("sieve", G_PRIME, {
      name: "prime_sieve", title: "エラトステネスの篩", keywords: "prime sieve エラトステネス 篩 素数 列挙 is_prime",
      fields: [numField("limit", "上限 N", "0〜100。[0, N] を篩います。")],
      stageNote: "素数 p ごとに p², p² + p, … を消し、p² > N になったら残りがすべて素数",
      legend: SIEVE_LEGEND, resultLabels: {result: "primes().size()", detail: "primes()"},
      examples: [
        {name: "C++ の使用例（N = 20）", input: {limit: 20}},
        {name: "N = 100", input: {limit: 100}},
        {name: "N = 1（素数なし）", input: {limit: 1}},
      ],
      points: ["p の倍数のうち p² 未満のものは、もっと小さい素因数ですでに消えているので、p² から消します。p ≤ N/p の間だけ続けます。",
        "残った数は √N 以下の素数で割れないので素数です。O(N log log N) 時間、vector<bool> で N + 1 ビット。",
        "is_prime(n) は表を引くだけで O(1)。範囲外は out_of_range です。"],
      omissions: ["N は 100 までにしています。"],
    }),
    core("spf", G_PRIME, {
      name: "smallest_prime_factor", title: "最小素因数（SPF）の線形篩", keywords: "spf smallest prime factor 最小素因数 線形篩 linear sieve 素因数分解",
      fields: [numField("limit", "上限 N", "0〜100。"), numField("query", "factorize する数", "0〜N。0 は分解しない（C++ の factorize(0) は invalid_argument）。")],
      stageNote: "i ごとに SPF[i] 以下の素数 p で SPF[i·p] = p を決め、各合成数をちょうど 1 回だけ作る",
      resultLabels: {result: "factorize(n)", detail: "素数の個数"},
      examples: [
        {name: "C++ の使用例（N = 100, 84）", input: {limit: 100, query: 84}},
        {name: "素数冪（N = 64, 64）", input: {limit: 64, query: 64}},
        {name: "分解しない（query = 0）", input: {limit: 30, query: 0}},
      ],
      points: ["合成数 n = SPF[n]·i（i = n / SPF[n]）はこの i の段でだけ作られるので、全体 O(N) です。p > SPF[i] で止めるのがその条件です。",
        "表の 0, 1 はそれぞれ 0, 1。素数 p は SPF[p] = p。",
        "factorize(n) は n を SPF[n] で割り続けるだけなので O(log n)。1 は空、0 以下は invalid_argument、N を超えると out_of_range です。"],
      omissions: ["N は 100 までにしています。"],
    }),
    core("factor", G_PRIME, {
      name: "prime_factorization", title: "素因数分解（試し割り）", keywords: "prime factorization 素因数分解 試し割り trial division",
      fields: [strField("n", "n", "1〜10000。")],
      stageNote: "p = 2, 3, 5, 7, … で割れるだけ割り、p² > 残り になったら残りは 1 か素数",
      resultLabels: {result: "prime_factorization(n)"},
      examples: [
        {name: "C++ の使用例（360）", input: {n: "360"}},
        {name: "素数の平方（9409 = 97²）", input: {n: "9409"}},
        {name: "大きい素数（9973）", input: {n: "9973"}},
        {name: "1 は空", input: {n: "1"}},
      ],
      points: ["2 のあとは奇数だけを候補にします。割れるだけ割るので、割れた候補は必ず素数です。",
        "候補 p は p ≤ 残り / p の間だけ試します。残りが 1 より大きければ、それが最後の素因数（指数 1）です。",
        "最悪 O(√n)。64 ビットの大きい n には Pollard–Rho（number_theory_convolution/pollard_rho.hpp）を使います。0 以下は invalid_argument です。"],
      omissions: ["n は 10000 までにしています。"],
    }),
    core("divisors", G_PRIME, {
      name: "divisors", title: "約数の列挙", keywords: "divisors 約数 列挙 平方根",
      fields: [strField("n", "n", "1〜10000。")],
      stageNote: "d ≤ n/d の d で割り切れれば d と n/d を対で集め、小さい列に大きい列の逆順をつなぐ",
      resultLabels: {result: "divisors(n).size()", detail: "divisors(n)"},
      examples: [
        {name: "C++ の使用例（36）", input: {n: "36"}},
        {name: "約数の多い数（5040）", input: {n: "5040"}},
        {name: "平方数（9409 = 97²）", input: {n: "9409"}},
        {name: "1", input: {n: "1"}},
      ],
      points: ["約数 d と n/d は √n をはさんで対になるので、d ≤ n/d だけ調べれば足ります（O(√n)）。",
        "小さい列は昇順、大きい列は降順にたまるので、大きい列を逆にしてつなげば全体が昇順です。d = n/d（平方根）は 1 回だけ入れます。",
        "0 と負の数は invalid_argument です。"],
      omissions: ["n は 10000 までにしています。"],
    }),
  ];

  // ---- 移してきた 26 件 ---------------------------------------------------------------------
  const LISTS = "空白区切り。";
  const MODULAR_MODES = !NM ? [] : [
    variant(NM, "linear_congruence", G_GCD, {
      title: "線形合同方程式 a·x ≡ b (mod m)", keywords: "linear congruence 線形合同式 一次合同方程式 ax=b mod m 全解",
      fields: [strField("a", "a", S64), strField("b", "b", S64), strField("modulus", "法 m", "1〜2^63 − 1。")],
      stageNote: "g = gcd(a, m) が b を割るときだけ解があり、(a/g)·x ≡ b/g (mod m/g) を逆元で解いて m/g おきに g 個並べる",
      resultLabels: {first: "first", step: "step", count: "count", solutions: "解（[0, m) の中）", result: "linear_congruence"},
      examples: [
        {name: "C++ の使用例（6x ≡ 8 mod 14）", input: {a: "6", b: "8", modulus: "14"}},
        {name: "解なし（6x ≡ 9 mod 14）", input: {a: "6", b: "9", modulus: "14"}},
        {name: "a ≡ 0（すべての x が解）", input: {a: "0", b: "0", modulus: "5"}},
        {name: "負の a（−4x ≡ 6 mod 10）", input: {a: "-4", b: "6", modulus: "10"}},
      ],
      points: ["a·x ≡ b (mod m) は、g = gcd(a, m) が b を割るとき、そのときだけ解を持ちます（a·x + m·y は g の倍数しか作れない）。",
        "解は (a/g)·x ≡ b/g (mod m/g) を逆元で解いた first から step = m/g おきに、[0, m) にちょうど count = g 個です。",
        "a, b は先に [0, m) に直します。解がなければ nullopt、法が正でなければ invalid_argument です。"],
      omissions: ["a·x mod m の帯は m ≤ 36 のときだけ描きます。解は先頭の 16 個まで並べます。"],
    }),
    variant(NM, "crt", G_GCD, {
      title: "中国剰余定理（法が互いに素でなくてよい）", keywords: "crt chinese remainder theorem 中国剰余定理 連立合同式 一般化",
      fields: [strsField("residues", "剰余 b（空白区切り）", `0〜8 個。${S64}`), strsField("moduli", "法 n（空白区切り）", "剰余と同じ個数の 1〜2^63 − 1。")],
      stageNote: "x ≡ r (mod m) に x ≡ b (mod n) を 1 本ずつ併合し、m を lcm(m, n) にしていく",
      resultLabels: {remainder: "remainder", modulus: "modulus（法の lcm）", result: "crt"},
      examples: [
        {name: "C++ の使用例（x ≡ 2 mod 6, x ≡ 8 mod 9）", input: {residues: ["2", "8"], moduli: ["6", "9"]}},
        {name: "両立しない（nullopt）", input: {residues: ["1", "2"], moduli: ["4", "6"]}},
        {name: "互いに素な 3 本（3, 5, 7）", input: {residues: ["2", "3", "2"], moduli: ["3", "5", "7"]}},
        {name: "空の入力は {0, 1}", input: {residues: [], moduli: []}},
      ],
      points: ["x = r + m·t と置くと m·t ≡ b − r (mod n)。g = gcd(m, n) が b − r を割らなければ矛盾（nullopt）、割れば t は mod n/g で 1 つに決まります。",
        "併合後の法は m·(n/g) = lcm(m, n)。法が互いに素でなくても使えます。lcm が long long を超えると overflow_error です。",
        "剰余と法の個数が違う、または法が正でないと invalid_argument。解の代表元 remainder は [0, modulus) です。"],
      omissions: ["合同式は 8 本までにしています。x を並べた表は、法の lcm が 40 以下のときだけ描きます。"],
    }),
    variant(NM, "garner", G_GCD, {
      title: "Garner のアルゴリズム", keywords: "garner 中国剰余定理 混合基数 crt mod 大きい積 nttの復元",
      fields: [strsField("residues", "剰余 b（空白区切り）", `0〜8 個。${S64}`), strsField("moduli", "法（空白区切り・互いに素）", "剰余と同じ個数の 1〜2^63 − 1。"), strField("target", "target_mod", "1〜2^63 − 1。")],
      stageNote: "最小の非負解 x を混合基数 t₀ + t₁·m₀ + t₂·m₀m₁ + … で表し、桁 t を前から決めながら、各法での途中の値を更新する",
      resultLabels: {result: "garner(…) = x mod target_mod"},
      examples: [
        {name: "C++ の使用例（{2, 3, 2}, {3, 5, 7}, 12）", input: {residues: ["2", "3", "2"], moduli: ["3", "5", "7"], target: "12"}},
        {name: "NTT の 3 つの素数（積は 64 ビット超）", input: {residues: ["1", "2", "3"], moduli: ["998244353", "1000000007", "1000000009"], target: "100"}},
        {name: "法 1 を含む", input: {residues: ["5", "0", "4"], moduli: ["7", "1", "9"], target: "1000"}},
      ],
      points: ["x の桁 t_i は「x ≡ b_i (mod m_i)」から 1 つずつ決まります。それより前の桁の分は constant[i] にたまっているので、t_i = (b_i − constant[i])·coefficient[i]⁻¹ mod m_i。",
        "constant[j]・coefficient[j] はすべて mod m_j（と target_mod）で持つので、法の積が 64 ビットを超えても x mod target_mod が出ます。O(k²)。",
        "法は互いに素でなければ invalid_argument。target_mod は入力の法と互いに素でなくてかまいません。"],
      omissions: ["合同式は 8 本までにしています。"],
    }),
    variant(NM, "batch_inversion", G_GCD, {
      title: "Batch Inversion（逆元の一括計算）", keywords: "batch inversion 一括逆元 montgomery trick prefix 積 逆元",
      fields: [strsField("values", "values（空白区切り）", `0〜10 個の ${U64}`), strField("modulus", "法 m", U64)],
      stageNote: "前から積を取り、全体の積の逆元を 1 回だけ求め、後ろから 1 要素ずつ逆元を取り出す",
      resultLabels: {inverses: "batch_inverse_mod(values, m)"},
      examples: [
        {name: "C++ の使用例（{3, 5, 7}, 16）", input: {values: ["3", "5", "7"], modulus: "16"}},
        {name: "逆元のない要素（nullopt）", input: {values: ["3", "4", "5"], modulus: "16"}},
        {name: "素数の法", input: {values: ["2", "3", "4", "5", "6"], modulus: "998244353"}},
        {name: "空の入力", input: {values: [], modulus: "7"}},
      ],
      points: ["prefix[i] = values[0..i) の積。current = prefix[n]⁻¹ から始め、result[i] = current·prefix[i]、current *= values[i] と後ろへ進めると、残った current が prefix[i]⁻¹ になります。",
        "逆元の計算は 1 回、掛け算は約 3n 回。どれか 1 つでも逆元を持たなければ全体の積も持たないので nullopt です。",
        "法 0 は invalid_argument。空の入力は空の列を返します。"],
      omissions: ["値は 10 個までにしています。"],
    }),
  ];
  const POWER_MODES = !NM ? [] : [
    variant(NM, "integer_kth_root", G_POW, {
      title: "整数 k 乗根 floor(n^(1/k))", keywords: "integer kth root 整数 平方根 立方根 isqrt 二分探索 floor",
      source: "../../basic_utility/integer_kth_root.hpp",
      fields: [strField("n", "n", U64), strField("k", "k", "1〜2^32 − 1（0 は invalid_argument）。")],
      stageNote: "x^k ≤ n となる最大の x を二分探索し、累乗は掛ける前に p > n / x を調べてあふれを避ける",
      resultLabels: {result: "integer_kth_root(n, k)"},
      examples: [
        {name: "C++ の使用例（125 の立方根）", input: {n: "125", k: "3"}},
        {name: "2^64 − 1 の平方根", input: {n: "18446744073709551615", k: "2"}},
        {name: "10^18 の 5 乗根", input: {n: "1000000000000000000", k: "5"}},
        {name: "k ≥ 64 は 1", input: {n: "18446744073709551615", k: "64"}},
      ],
      points: ["lo = 1, hi = n から、上側の中点 mid で「mid^k ≤ n か」を調べて範囲を半分にします。答えは lo = hi のところ。",
        "累乗は 1 回掛けるたびに p > n / mid を確かめ、超えそうなら掛けずに「大きすぎる」と判定するので、64 ビットであふれません。",
        "n < 2 と k = 1 は n、k ≥ 64 は 1（n ≥ 2 なら 2^64 > n）。浮動小数点の sqrt を使わないので誤差がありません。"],
      omissions: [],
    }),
    variant(NM, "mod_tetration", G_POW, {
      title: "mod テトレーション a↑↑h mod m", keywords: "mod tetration テトレーション 冪の塔 power tower euler phi 拡張オイラーの定理",
      fields: [strField("a", "a", U64), strField("height", "高さ h", U64), strField("modulus", "法 m", "1〜10^12。")],
      stageNote: "a↑↑h = a^(a↑↑(h−1)) の指数を mod φ(m) で求めに下の段へ降り、指数が φ 以上なら φ を足して戻る",
      resultLabels: {result: "mod_tetration(a, h, m)"},
      examples: [
        {name: "C++ の使用例（2↑↑4 mod 1000）", input: {a: "2", height: "4", modulus: "1000"}},
        {name: "高い塔（3↑↑100 mod 1000）", input: {a: "3", height: "100", modulus: "1000"}},
        {name: "0↑↑h（偶奇で 1 と 0）", input: {a: "0", height: "5", modulus: "7"}},
        {name: "大きい法（10^12）", input: {a: "12345", height: "18446744073709551615", modulus: "1000000000000"}},
      ],
      points: ["e ≥ log₂ m 程度なら a^e ≡ a^(e mod φ(m) + φ(m)) (mod m)（a と m が互いに素でなくても成り立つ形）。指数は φ(m), φ(φ(m)), … で求めればよく、φ の列は O(log m) 段で 1 になります。",
        "「指数が φ 以上か」は capped(a, h − 1, φ) = min(φ, a↑↑(h−1)) で調べます。巨大な塔の値は作らず、φ に届く最小の指数だけで比べます。",
        "高さ 0 は 1、0↑↑h は 0^0 = 1 なので高さの偶奇で決まり、a = 1 は 1。法が正でなければ invalid_argument です。"],
      omissions: ["法は 10^12 まで（φ を求める素因数分解を試し割りでするため）。C++ は 2^63 − 1 まで Pollard–Rho で分解します。"],
    }),
    variant(NM, "mod_sqrt", G_POW, {
      title: "mod 平方根（Tonelli–Shanks）", keywords: "mod sqrt 平方根 tonelli shanks 平方剰余 euler criterion",
      fields: [strField("a", "a", S64), strField("p", "素数 p", "2〜2^63 − 1 の素数（素数でなければ invalid_argument）。")],
      stageNote: "p − 1 = Q·2^M と分け、x² ≡ a·t を保ちながら t の位数を非剰余の累乗で 2 の冪ずつ下げる",
      resultLabels: {result: "mod_sqrt(a, p)"},
      examples: [
        {name: "C++ の使用例（x² ≡ 10 mod 13）", input: {a: "10", p: "13"}},
        {name: "平方非剰余（nullopt）", input: {a: "5", p: "13"}},
        {name: "p ≡ 3 (mod 4) は 1 回の累乗", input: {a: "2", p: "7"}},
        {name: "998244353（p − 1 = 119·2^23）", input: {a: "7", p: "998244353"}},
      ],
      points: ["Euler の判定 a^((p−1)/2) ≡ 1 なら根があり、−1 なら nullopt。p ≡ 3 (mod 4) なら a^((p+1)/4) がそのまま根です。",
        "それ以外は c = z^Q（z は 2 から探した最初の非剰余）、x = a^((Q+1)/2)、t = a^Q から始め、t の位数 2^i を調べて b = c^(2^(M−i−1)) を x に掛けます。t の位数は毎回下がり、O(log² p)。",
        "2 つの根 x, p − x のうち小さい方を返します。a ≡ 0 は 0、p = 2 は a mod 2。"],
      omissions: ["x² mod p の帯は p ≤ 50 のときだけ描きます。"],
    }),
    variant(NM, "mod_kth_root", G_POW, {
      title: "mod k 乗根（素数の法）", keywords: "mod kth root k乗根 離散対数 原始根 x^k = a mod p 全列挙",
      fields: [strField("a", "a", U64), strField("k", "k", U64), strField("prime", "素数 p", "2〜20000 の素数。")],
      stageNote: "原始根 g で a = g^L と書き、y·k ≡ L (mod p − 1) を解いて、根 g^y を first·ratio^j の形で全部表す",
      resultLabels: {roots: "enumerate()", first: "first", ratio: "ratio", count: "count", zero: "zero（0 も根か）"},
      examples: [
        {name: "C++ の使用例（x⁴ ≡ 4 mod 17）", input: {a: "4", k: "4", prime: "17"}},
        {name: "立方根（x³ ≡ 8 mod 19）", input: {a: "8", k: "3", prime: "19"}},
        {name: "根なし（x² ≡ 3 mod 7）", input: {a: "3", k: "2", prime: "7"}},
        {name: "k = 0（x^0 = 1 はすべての x）", input: {a: "1", k: "0", prime: "7"}},
      ],
      points: ["0 でない x は x = g^y と書けるので x^k ≡ a ⇔ y·k ≡ L (mod p − 1)（L = log_g a）。gcd(k, p − 1) が L を割るときだけ解があり、その個数は gcd 個です。",
        "根は first = g^y₀ に ratio = g^((p−1)/gcd) を掛けていく等比数列なので、列挙せずに (first, ratio, count) で持てます。enumerate() は昇順に並べます。",
        "a ≡ 0 なら根は 0 だけ。k = 0 は x^0 = 1（0 も含む）として扱います。log は DiscreteLogTable（BSGS）で求めます。"],
      omissions: ["素数は 20000 まで（BSGS の表を小さくするため）。x^k mod p の帯は p ≤ 40 のときだけ描きます。"],
    }),
    variant(NM, "primitive_root", G_POW, {
      title: "原始根", keywords: "primitive root 原始根 生成元 位数 order",
      fields: [strField("p", "素数 p", "2〜10^12 の素数（素数でなければ invalid_argument）。")],
      stageNote: "p − 1 を素因数分解し、g = 2, 3, … について各素因数 q で g^((p−1)/q) ≢ 1 かを調べる",
      resultLabels: {result: "primitive_root(p)"},
      examples: [
        {name: "C++ の使用例（17）", input: {p: "17"}},
        {name: "41（候補を 5 つ外す）", input: {p: "41"}},
        {name: "998244353", input: {p: "998244353"}},
        {name: "p = 2 は 1", input: {p: "2"}},
      ],
      points: ["g の位数は p − 1 の約数です。位数が p − 1 より小さければ、ある素因数 q について (p−1)/q の倍数なので g^((p−1)/q) ≡ 1。どの q でも 1 でなければ原始根です。",
        "最小の原始根は小さい（たいてい数十以下）ので、2 から順に試せば速く見つかります。",
        "合成数は invalid_argument。p = 2 は 1 を返します。"],
      omissions: ["p は 10^12 まで（p − 1 を試し割りで分解するため）。C++ は 64 ビット全域を Pollard–Rho で分解します。g の累乗の帯は p ≤ 40 のときだけ描きます。"],
    }),
    variant(NM, "multiplicative_order", G_POW, {
      title: "Carmichael 関数と乗法的位数", keywords: "multiplicative order 位数 carmichael lambda カーマイケル関数 order",
      fields: [strField("a", "a", U64), strField("modulus", "法 m", "1〜10^12。")],
      stageNote: "λ(m) を素数冪ごとの λ の lcm で求め、a の位数は λ から a^(order/p) ≡ 1 である素因数 p を外していく",
      resultLabels: {lambda: "carmichael_lambda(m)", order: "multiplicative_order(a, m)"},
      examples: [
        {name: "C++ の使用例（7 の mod 40 の位数）", input: {a: "7", modulus: "40"}},
        {name: "C++ の使用例（λ(360)）", input: {a: "7", modulus: "360"}},
        {name: "互いに素でない（nullopt）", input: {a: "6", modulus: "40"}},
        {name: "2 の冪（mod 64）", input: {a: "3", modulus: "64"}},
      ],
      points: ["λ(p^e) = φ(p^e) = p^(e−1)(p − 1)。ただし 2^e（e ≥ 3）は単数群が巡回群でないので半分です。λ(m) はそれらの lcm で、m と互いに素なすべての a で a^λ ≡ 1。",
        "位数は λ の約数なので、λ の素因数 p ごとに a^(order/p) ≡ 1 の間 order を p で割ります。",
        "gcd(a, m) ≠ 1 なら nullopt。法 0 は invalid_argument。λ(1) = 1。"],
      omissions: ["法は 10^12 まで（素因数分解を試し割りでするため）。C++ は 64 ビット全域を Pollard–Rho で分解します。"],
    }),
    variant(NM, "discrete_log", G_POW, {
      title: "離散対数（Baby-step Giant-step）", keywords: "discrete log 離散対数 bsgs baby step giant step a^x = b",
      fields: [strField("a", "a", S64), strField("b", "b", S64), strField("modulus", "法 m", "1〜10000。")],
      stageNote: "gcd(a, m) ≠ 1 の間は両辺を gcd で割って指数を 1 進め、残りを w = ⌈√m⌉ の baby step 表と giant step で探す",
      resultLabels: {result: "discrete_log(a, b, m)"},
      examples: [
        {name: "C++ の使用例（8^x ≡ 6 mod 10）", input: {a: "8", b: "6", modulus: "10"}},
        {name: "素数の法（3^x ≡ 13 mod 17）", input: {a: "3", b: "13", modulus: "17"}},
        {name: "解なし（2^x ≡ 3 mod 7）", input: {a: "2", b: "3", modulus: "7"}},
        {name: "大きめの法（7^x ≡ 1234 mod 9973）", input: {a: "7", b: "1234", modulus: "9973"}},
      ],
      points: ["x = i·w + j と書くと a^x ≡ b ⇔ b·(a^(−w))^i ≡ a^j。a^j（j < w）を表に入れ、i = 0, 1, … と表を引くので O(√m)。",
        "表には同じ値の最初の j だけを残し、i を小さい順に調べるので、返すのは最小の x ≥ 0 です。",
        "a と m が互いに素でないときは、x ≥ 1 として a^x = a·a^(x−1) の両辺と法を g で割ります（offset を 1 進める）。b が g で割れなければ nullopt。"],
      omissions: ["法は 10000 までにしています（giant step を 1 手順ずつ見せるため）。"],
    }),
    variant(NM, "discrete_log_table", G_POW, {
      title: "使い回せる離散対数の表", keywords: "discrete log table 離散対数 bsgs 前計算 複数クエリ query",
      fields: [strField("base", "base", U64), strField("modulus", "法 modulus", "1〜10000。")],
      ops: {query: OPS([["target", "target"]], "base^x ≡ target となる最小の x query(target)")},
      addHint: "query は 8 個までです。target は 0〜10^15。",
      stageNote: "gcd の段と baby step の表を構築時に 1 回だけ作り、query のたびに段を下りて giant step で探す",
      resultLabels: {baby_steps: "baby_steps()"},
      examples: [
        {name: "C++ の使用例（base 2, mod 12）", input: {base: "2", modulus: "12", ops: [["query", 1], ["query", 2], ["query", 4], ["query", 8], ["query", 3]]}},
        {name: "素数の法（3, 101）", input: {base: "3", modulus: "101", ops: [["query", 1], ["query", 27], ["query", 100], ["query", 50]]}},
        {name: "base 0（mod 5）", input: {base: "0", modulus: "5", ops: [["query", 1], ["query", 0], ["query", 3]]}},
      ],
      points: ["構築で base と modulus の gcd を外した段（modulus, divisor, factor）を積み、最後の法で base^j の表（⌈√法⌉ 個）と base^(−w)、factor⁻¹ を前計算します。",
        "query(target) は段を上から下り、target = factor ならその段の番号が答え、divisor で割れなければ nullopt。最後の段を超えたら giant step です。",
        "表を共有するので、Q 個の問い合わせが O(√m + Q√m) で済み、構築の重い部分は 1 回です。法 0 は invalid_argument。"],
      omissions: ["法は 10000 まで、query は 8 個までにしています。"],
    }),
  ];
  const PRIME_MODES = !NA ? [] : [
    variant(NA, "segmented_sieve", G_PRIME, {
      title: "区間篩", keywords: "segmented sieve 区間篩 区間 素数 素因数分解 大きい数",
      fields: [strField("left", "left", "0〜10^12。"), strField("right", "right（含まない）", "left〜left + 60。")],
      ops: {factorization: OPS([["x", "x"]], "x の素因数分解 factorization(x)")},
      addHint: "factorization は 8 個までです。x は [left, right) の中（外は out_of_range、0 は domain_error）。",
      stageNote: "√(right − 1) 以下の素数 p ごとに、区間の p の倍数だけを p で割り切り、残った 1 より大きい部分が最後の素因数",
      resultLabels: {primes: "primes()"},
      examples: [
        {name: "C++ の使用例（[100, 111)、108 の分解）", input: {left: "100", right: "111", ops: [["factorization", 108]]}},
        {name: "0 と 1 を含む", input: {left: "0", right: "20", ops: [["factorization", 1], ["factorization", 12]]}},
        {name: "10^12 の手前", input: {left: "999999999970", right: "1000000000000", ops: [["factorization", 999999999989]]}},
      ],
      points: ["区間の数は √(right − 1) 以下の素因数をすべて割り取ると、残りが 1 か √ を超える素数 1 つになります。小さい素数は通常の篩で列挙します。",
        "p の倍数は区間の先頭から (p − left mod p) mod p の位置に始まり p おき。O((R − L) log log R + √R) で、区間の全部の数を分解できます。",
        "factorization(x) は区間の外なら out_of_range、0 は domain_error、1 は空。left > right は invalid_argument です。"],
      omissions: ["区間の幅は 60、right は 10^12 までにしています。どの数も割れなかった素数は、まとめて説明に書きます。"],
    }),
    variant(NA, "euler_phi", G_PRIME, {
      title: "Euler の φ 関数", keywords: "euler phi totient オイラー関数 φ 線形篩 spf 乗法的関数",
      fields: [numField("limit", "篩の上限 limit", "0〜60。"), strField("n", "1 つの値 n", "1〜10^12。")],
      stageNote: "篩は i = p·q（p は最小素因数）から φ(i) を φ(q) で決め、1 つの値は素因数分解して n·Π(1 − 1/p)",
      resultLabels: {single: "euler_phi(n)", sieve: "euler_phi_sieve(limit)[limit]"},
      examples: [
        {name: "C++ の使用例（φ(36)、篩 10）", input: {limit: 10, n: "36"}},
        {name: "篩 60・素数 97", input: {limit: 60, n: "97"}},
        {name: "10^12", input: {limit: 12, n: "1000000000000"}},
      ],
      points: ["φ(n) は n 以下で n と互いに素な数の個数で、素数 p ごとに n·(1 − 1/p) を掛けて求まります。",
        "篩は SPF の表を作り、i = p·q で q が p で割れるなら φ(i) = φ(q)·p、割れなければ φ(q)·(p − 1)。全体 O(N)。φ(0) は便宜上 0、φ(1) = 1。",
        "1 つの値は素因数分解（C++ は Pollard–Rho）で 64 ビット全域。0 は invalid_argument です。"],
      omissions: ["篩は 60 まで、1 つの値は 10^12 まで（試し割りで分解）にしています。"],
    }),
    variant(NA, "mobius", G_PRIME, {
      title: "Möbius の μ 関数", keywords: "mobius möbius メビウス関数 μ 線形篩 spf 平方因子",
      fields: [numField("limit", "篩の上限 limit", "0〜60。"), strField("n", "1 つの値 n", "1〜10^12。")],
      stageNote: "篩は i = p·q から、q が p で割れれば 0、割れなければ −μ(q)。1 つの値は素因数分解して平方因子と個数を見る",
      resultLabels: {single: "mobius(n)", sieve: "mobius_sieve(limit)[limit]"},
      examples: [
        {name: "C++ の使用例（μ(30)、篩 12）", input: {limit: 12, n: "30"}},
        {name: "平方因子（μ(72) = 0）", input: {limit: 30, n: "72"}},
        {name: "相異なる素数 4 個", input: {limit: 60, n: "210"}},
      ],
      points: ["μ(n) は平方因子があれば 0、なければ素因数の個数が偶数で 1、奇数で −1。",
        "篩は i = p·q（p は最小素因数）で、p が q も割るなら p² | i なので 0、そうでなければ素因数が 1 つ増えるので −μ(q)。O(N)。",
        "1 つの値は素因数分解で 64 ビット全域。0 は invalid_argument です。"],
      omissions: ["篩は 60 まで、1 つの値は 10^12 まで（試し割りで分解）にしています。"],
    }),
    variant(NA, "prime_count", G_PRIME, {
      title: "素数の個数 π(N)（Lucy DP）", keywords: "prime count 素数計数 lucy dp meissel lehmer π(n) prime counting",
      source: "../../number_theory_convolution/prime_counting.hpp",
      fields: [strField("n", "N", "0〜3000。")],
      stageNote: "N の商 x = floor(N/i) ごとに「x 以下の候補の個数」を持ち、√N 以下の素数 p ごとに最小素因数 p の合成数を消す",
      resultLabels: {result: "prime_count(N)"},
      examples: [
        {name: "C++ の使用例（N = 100）", input: {n: "100"}},
        {name: "N = 1000", input: {n: "1000"}},
        {name: "N = 3", input: {n: "3"}},
      ],
      points: ["必要な状態は N の商 floor(N/i) の O(√N) 個だけです。counts[x] = x − 1（2〜x のすべて）から始めます。",
        "素数 p で counts[x] −= counts[x/p] − counts[p − 1]。x/p 以下の候補のうち p 以上のものに p を掛けた数が、最小素因数がちょうど p の合成数です。x < p² の商は変わりません。",
        "counts[p] = counts[p − 1] の p は合成数なので飛ばします。全体 O(N^(3/4))、領域 O(√N)。"],
      omissions: ["N は 3000 までにしています（C++ は √N ≤ 5·10^6 まで）。"],
    }),
    variant(NA, "quotient_enumeration", G_PRIME, {
      title: "商 floor(n/i) の列挙", keywords: "quotient enumeration 商列挙 floor sum 約数 ブロック 調和 sqrt decomposition",
      source: "../../basic_utility/quotient_enumeration.hpp",
      fields: [strField("n", "n", "0〜1000。")],
      stageNote: "l から始め、q = n/l、r = n/q までが同じ商。callback(l, r, q) を呼び、l = r + 1 へ進む",
      resultLabels: {count: "呼び出しの回数", blocks: "[l, r] → q"},
      examples: [
        {name: "C++ の使用例（n = 10）", input: {n: "10"}},
        {name: "n = 36", input: {n: "36"}},
        {name: "n = 1000", input: {n: "1000"}},
        {name: "n = 0（呼び出しなし）", input: {n: "0"}},
      ],
      points: ["floor(n/i) の値は O(√n) 種類しかなく、同じ値の i は区間 [l, n/(n/l)] にまとまります。",
        "i ≤ √n では i ごと、i > √n では商が √n 未満なので、区間はあわせて 2√n 個ほどです。約数の個数の和 Σ floor(n/i) などを O(√n) で求められます。",
        "r = n のとき r + 1 を計算せずに止めるので、n = 2^64 − 1 でもあふれません。n = 0 は呼び出しなしです。"],
      omissions: ["n は 1000 まで、floor(n/i) の帯は n ≤ 60 のときだけ描きます。"],
    }),
  ];
  const FLOOR_MODES = !NA ? [] : [
    variant(NA, "floor_sum", G_FLOOR, {
      title: "Floor Sum Σ floor((a·i + b)/m)", keywords: "floor sum 床関数の和 格子点 ac library euclid",
      fields: [strField("n", "n", "0〜2^32 − 1。"), strField("m", "m", "1〜2^32 − 1。"), strField("a", "a", S64), strField("b", "b", S64)],
      stageNote: "a, b を m で割った商の分を取り出し、残りの格子点の数を、縦横を入れ替えながら互除法と同じ形で数える",
      resultLabels: {result: "floor_sum(n, m, a, b)"},
      examples: [
        {name: "C++ の使用例（4, 10, 6, 3）", input: {n: "4", m: "10", a: "6", b: "3"}},
        {name: "負の a（12, 10, −6, 13）", input: {n: "12", m: "10", a: "-6", b: "13"}},
        {name: "大きい n と m", input: {n: "1000000000", m: "999999937", a: "123456789", b: "987654321"}},
      ],
      points: ["0 ≤ a, b < m に直すと、和は直線 y = (a·x + b)/m の下の格子点の数です。a·n + b < m なら 0。",
        "そうでなければ縦横を入れ替えて、n' = (a·n + b)/m、m' = a、a' = m、b' = (a·n + b) mod m の問題になります（さらに a' ≥ m' の分を取り出す）。m と a が互除法と同じく縮むので O(log m)。",
        "n, m は 2^32 未満（範囲外は invalid_argument）、a, b は符号付き 64 ビット。答えが long long を超えると overflow_error です。"],
      omissions: ["floor の値の帯は n ≤ 40 のときだけ描きます。"],
    }),
    variant(NA, "floor_sum_polynomial", G_FLOOR, {
      title: "多項式の Floor Sum（万能 Euclid）", keywords: "floor sum polynomial 万能ユークリッド universal euclid monoid i^p floor^q moments",
      fields: [strField("n", "n", "0〜10^18。"), strField("m", "m", "1〜10^18。"), strField("a", "a", "−10^18〜10^18。"), strField("b", "b", "−10^18〜10^18。"), strField("degree", "次数 degree", "0〜6（p + q ≤ degree の表を返す）。")],
      stageNote: "直線の下の格子を U（上へ 1）と R（右へ 1）の文字列にし、区間の和の表を持つモノイドで積を取る。文字列は互除法で圧縮する",
      resultLabels: {m01: "moments[0][1]", m11: "moments[1][1]", m02: "moments[0][2]"},
      examples: [
        {name: "C++ の使用例（6, 5, 3, 1、次数 2）", input: {n: "6", m: "5", a: "3", b: "1", degree: "2"}},
        {name: "負の a（10, 7, −3, 4）", input: {n: "10", m: "7", a: "-3", b: "4", degree: "2"}},
        {name: "次数 4", input: {n: "8", m: "3", a: "2", b: "1", degree: "4"}},
        {name: "n = 10^12", input: {n: "1000000000000", m: "999983", a: "123", b: "456", degree: "2"}},
      ],
      points: ["i = 0, 1, … と進むたびに、y = floor((a·i + b)/m) が増えた分だけ U、そのあと R を書くと、和は「R ごとに i^p·y^q を足す」ことになります。区間の (Δx, Δy, Σ x^p y^q) は二項展開で結合でき、モノイドになります。",
        "U と R の文字列は euclid_word で再帰的に圧縮します（a ≥ m の分を U^(a/m) にまとめ、U と R の役を入れ替えて小さい問題へ）。モノイドの積は O(log) 回、1 回 O(d⁴)。",
        "負の a, b は R の y に floor(a/m)、最初の y に floor(b/m) を入れて扱います。n < 0 か m ≤ 0 は invalid_argument、次数が 12 を超えると length_error です。"],
      omissions: ["次数は 6 までにしています（C++ は 12 まで）。各項の値の帯は n ≤ 24 のときだけ描きます。"],
    }),
    variant(NA, "mod_sum_polynomial", G_FLOOR, {
      title: "重み付きの mod の和 Σ i^p·((a·i + b) mod m)^q", keywords: "polynomial mod sum mod の和 重み付き floor sum moments 万能ユークリッド",
      fields: [strField("left", "left", "−10^18〜10^18。"), strField("right", "right（含まない）", "left〜10^18。"), strField("a", "a", "−10^18〜10^18。"), strField("b", "b", "−10^18〜10^18。"),
        strField("m", "m", "1〜10^18。"), strField("p", "p", "0〜6。"), strField("q", "q", "0〜6（p + q ≤ 6）。")],
      stageNote: "mod を (a·i + b) − m·floor(…) に直して展開し、floor の moments（万能 Euclid）の一次結合として足す",
      resultLabels: {result: "polynomial_mod_sum(left, right, a, b, m, p, q)"},
      examples: [
        {name: "C++ の使用例（[0, 10), 7, 3, 11, p = 1, q = 2）", input: {left: "0", right: "10", a: "7", b: "3", m: "11", p: "1", q: "2"}},
        {name: "余りの和（p = 0, q = 1）", input: {left: "-5", right: "15", a: "4", b: "1", m: "7", p: "0", q: "1"}},
        {name: "長い区間", input: {left: "0", right: "1000000000000", a: "12345", b: "678", m: "1000003", p: "1", q: "1"}},
      ],
      points: ["i = left + j と置くと i^p = Σ C(p, r)·left^(p−r)·j^r、(a·i + b) mod m = (a·j + c) − m·floor((a·j + c)/m)（c = a·left + b）。",
        "q 乗を二項展開すると、すべての項が Σ j^r·floor(…)^t の定数倍になり、floor_sum_moments の表 1 つで求まります。",
        "left > right か m ≤ 0 は invalid_argument、p > 12 か p + q > 12 は length_error です。"],
      omissions: ["p + q は 6 までにしています（C++ は 12 まで）。各項の表は区間の長さが 30 以下のときだけ出します。"],
    }),
    variant(NA, "min_mod_linear", G_FLOOR, {
      title: "一次式の mod の最小値", keywords: "min mod linear 最小値 (a*i+b) mod m floor sum 二分探索",
      fields: [strField("left", "left", "−10^18〜10^18。"), strField("right", "right（含まない）", "left〜10^18。"), strField("a", "a", "−10^18〜10^18。"), strField("b", "b", "−10^18〜10^18。"), strField("m", "m", "1〜10^18。")],
      stageNote: "最小値 v を二分探索し、「余りが mid より大きい i の個数」を floor_sum の差で数える。最小値を取る最初の i は拡張 Euclid で求める",
      resultLabels: {value: "value", index: "index（最初に取る i）", result: "min_mod_linear"},
      examples: [
        {name: "C++ の使用例（[0, 10), 7, 3, 11）", input: {left: "0", right: "10", a: "7", b: "3", m: "11"}},
        {name: "負の a・区間", input: {left: "-10", right: "10", a: "-7", b: "4", m: "9"}},
        {name: "長い区間（10^12 個）", input: {left: "0", right: "1000000000000", a: "123456789", b: "987654321", m: "1000000007"}},
        {name: "空の区間（nullopt）", input: {left: "5", right: "5", a: "3", b: "1", m: "7"}},
      ],
      points: ["floor((x + m − 1 − mid)/m) − floor(x/m) は「x mod m > mid」のとき 1、そうでなければ 0。i について足せば、余りが mid より大きい i の個数が floor_sum 2 回で出ます。",
        "それが区間の長さ未満なら最小値は mid 以下です。値の二分探索で O(log m) 段、各段 O(log m) で O(log² m)。",
        "最小値 v が分かれば、a·j ≡ v − offset (mod m) の最小の j ≥ 0 が最初の位置です。空の区間は nullopt、left > right か m ≤ 0 は invalid_argument。"],
      omissions: ["余りの帯は区間の長さが 40 以下のときだけ描きます。"],
    }),
  ];
  const ALG_MODES = [
    ...(!NM ? [] : [variant(NM, "lucas", G_ALG, {
      title: "Lucas の定理（素数を法とする二項係数）", keywords: "lucas 二項係数 binomial mod p 大きい n p進",
      fields: [strField("prime", "素数 p", "2〜100000 の素数。"), strField("n", "n", U64), strField("k", "k", U64)],
      stageNote: "n と k を p 進で表し、桁ごとの C(n_i, k_i) mod p を掛ける。どこかで k_i > n_i なら 0",
      resultLabels: {result: "LucasBinomial(p)(n, k)"},
      examples: [
        {name: "C++ の使用例（C(100, 50) mod 7）", input: {prime: "7", n: "100", k: "50"}},
        {name: "桁で k_i > n_i（0 になる）", input: {prime: "5", n: "27", k: "9"}},
        {name: "64 ビットの n（各桁の半分を k に）", input: {prime: "13", n: "18446744073709551615", k: "8863090373849993204"}},
        {name: "大きい素数（p = 99991）", input: {prime: "99991", n: "9999999999999", k: "1234567"}},
      ],
      points: ["素数 p について C(n, k) ≡ Π C(n_i, k_i) (mod p)（n_i, k_i は p 進の各桁）。桁は p 未満なので、0〜p − 1 の階乗と逆階乗の表で 1 つずつ O(1) です。",
        "表は O(p)、1 回の問い合わせは O(log_p n)。n, k は 64 ビット全域で使えます。",
        "k > n や、どこかの桁で k_i > n_i なら 0。p が素数でなければ invalid_argument です。"],
      omissions: ["p は 100000 まで、C(a, b) mod p の三角表は p ≤ 13 のときだけ描きます。"],
    })]),
    ...(!NA ? [] : [
      variant(NA, "continued_fraction", G_ALG, {
        title: "連分数と最良の有理数近似", keywords: "continued fraction 連分数 収束分数 convergent best rational approximation 有理数近似 stern brocot",
        fields: [strField("numerator", "分子", "−10^18〜10^18。"), strField("denominator", "分母", "−10^18〜10^18（0 は domain_error）。"), strField("bound", "分母の上限 bound", "1〜10^18。")],
        stageNote: "分子 ÷ 分母の床を取り（分母, 余り）で続ける互除法が連分数で、収束分数と半収束分数のうち分母 ≤ bound で誤差の最小を選ぶ",
        resultLabels: {coefficients: "continued_fraction(x)", best: "best_rational_approximation(x, bound)"},
        examples: [
          {name: "C++ の使用例（355/113、分母 ≤ 100）", input: {numerator: "355", denominator: "113", bound: "100"}},
          {name: "π の近似 103993/33102（分母 ≤ 1000）", input: {numerator: "103993", denominator: "33102", bound: "1000"}},
          {name: "負の数（−7/3）", input: {numerator: "-7", denominator: "3", bound: "2"}},
          {name: "整数（12/4）", input: {numerator: "12", denominator: "4", bound: "5"}},
        ],
        points: ["x = a₀ + 1/(a₁ + 1/(a₂ + …))。a は床（負の数も floor）なので、2 項目以降は正です。収束分数 p_k/q_k は p = a·p₋₁ + p₋₂、q = a·q₋₁ + q₋₂ で作れます。",
          "分母 ≤ bound の最良近似は、分母が bound を超える直前の収束分数 p₁/q₁ か、ひとつ前の収束分数に p₁/q₁ を k = (bound − q₀)/q₁ 回足した半収束分数のどちらかです。",
          "誤差が同じなら分母の小さい方、それも同じなら値の小さい方。x 自身の分母が bound 以下なら x を返します。bound < 1 は invalid_argument。"],
        omissions: [],
      }),
      variant(NA, "pell_equation", G_ALG, {
        title: "Pell 方程式 x² − D·y² = ±1", keywords: "pell equation ペル方程式 連分数 √D 基本解 fundamental solution",
        fields: [strField("D", "D", "1〜2000 の平方数でない整数。"), choiceField("sign", "右辺", [["1", "+1（x² − D·y² = 1）"], ["-1", "−1（x² − D·y² = −1）"]]), strField("exponent", "冪 exponent", "0〜30。")],
        stageNote: "√D の連分数を整数だけで展開して収束分数 x/y を作り、x² − D·y² が右辺に一致した最初のものを基本解にする",
        resultLabels: {fundamental: "pell_fundamental(D, sign)", power: "pell_solution_power(D, 基本解, exponent)"},
        examples: [
          {name: "C++ の使用例（D = 2、3 乗）", input: {D: "2", sign: "1", exponent: "3"}},
          {name: "D = 61（基本解が大きい）", input: {D: "61", sign: "1", exponent: "1"}},
          {name: "負の Pell（D = 13, −1）", input: {D: "13", sign: "-1", exponent: "2"}},
          {name: "−1 の解なし（D = 3）", input: {D: "3", sign: "-1", exponent: "1"}},
        ],
        points: ["√D の連分数は m = d·a − m、d = (D − m²)/d、a = (⌊√D⌋ + m)/d で整数だけで求まり、周期的です。x² − D·y² = ±1 の最小の正の解は、その収束分数に現れます。",
          "−1 を探していて先に +1 が出たら、−1 の解はありません（周期が偶数）。D が 0 か平方数、右辺が ±1 でなければ invalid_argument です。",
          "解は (x + y√D)^k で全部作れます。pell_solution_power は二分累乗で (x₁x₂ + D·y₁y₂, x₁y₂ + y₁x₂) を掛けます（多倍長整数）。"],
        omissions: ["D は 2000 まで、冪は 30 までにしています。"],
      }),
      variant(NA, "gaussian_integer", G_ALG, {
        title: "Gaussian 整数の割り算と GCD", keywords: "gaussian integer ガウス整数 Z[i] 複素数 互除法 gcd divmod norm",
        fields: [strsField("a", "a（実部 虚部）", "−10^9〜10^9 の 2 つ。"), strsField("b", "b（実部 虚部）", "−10^9〜10^9 の 2 つ。0 は domain_error。")],
        stageNote: "a/b = a·b̄/N(b) の実部・虚部をそれぞれ最も近い整数に丸めて商にし、余りのノルムを減らしながら互除法をする",
        resultLabels: {q: "divmod の商 q", r: "divmod の余り r", gcd: "gaussian_gcd(a, b)"},
        examples: [
          {name: "C++ の使用例（17 + 4i, 4 + i）", input: {a: ["17", "4"], b: ["4", "1"]}},
          {name: "5 と 3 + 4i", input: {a: ["5", "0"], b: ["3", "4"]}},
          {name: "ちょうど半分の丸め（1 + i を 2 で）", input: {a: ["1", "1"], b: ["2", "0"]}},
          {name: "65 と 8 + i", input: {a: ["65", "0"], b: ["8", "1"]}},
        ],
        points: ["N(x + yi) = x² + y²。各成分を最も近い整数に丸めると誤差は各 1/2 以下なので、余りのノルムは N(b)/2 以下になり、互除法が止まります。",
          "ちょうど半分は +∞ 側に丸めます（floor((2·t + N)/(2N))）。この決まりで商と余りが一意です。",
          "gcd は単数 1, i, −1, −i の分だけ決まらないので、実部 > 0・虚部 ≥ 0 になるまで i を掛けてそろえます。0 で割ると domain_error です。"],
        omissions: ["各成分は 10^9 までにしています（C++ は多倍長整数）。"],
      }),
      variant(NA, "sum_two_squares", G_ALG, {
        title: "二平方和 n = x² + y² の全表示", keywords: "sum of two squares 二平方和 ガウス整数 フェルマー 平方和 表し方",
        fields: [strField("n", "n", "0〜10^12。")],
        stageNote: "n を素因数分解し、p ≡ 1 (mod 4) を Gaussian 素数 π·π̄ に分けて e 乗を π^i·π̄^(e−i) に配り、ノルムが n の Gaussian 整数を全部作る",
        resultLabels: {pairs: "sum_two_squares(n)（x ≤ y）"},
        examples: [
          {name: "C++ の使用例（65）", input: {n: "65"}},
          {name: "5525 = 5²·13·17", input: {n: "5525"}},
          {name: "表せない（21 = 3·7）", input: {n: "21"}},
          {name: "10^12", input: {n: "1000000000000"}},
        ],
        points: ["x² + y² = N(x + yi)。p ≡ 3 (mod 4) は奇数乗なら表せません。偶数乗なら p^(e/2) を掛けるだけ。2 は (1 + i)² の単数倍です。",
          "p ≡ 1 (mod 4) は r² ≡ −1 となる r（原始根の (p−1)/4 乗）から π = gcd(p, r + i) で p = π·π̄ と分かれ、e 乗の配り方が e + 1 通りあります。",
          "最後に各 Gaussian 整数の |実部|, |虚部| を x ≤ y にそろえ、重複を除いて昇順に返します。0 は {(0, 0)}。"],
        omissions: ["n は 10^12 まで（試し割りで分解）にしています。C++ は 64 ビット全域を Pollard–Rho で分解します。状態は先頭 24 個まで表示します。"],
      }),
    ]),
  ];

  const modes = [...CORE_MODES, ...MODULAR_MODES, ...POWER_MODES, ...PRIME_MODES, ...FLOOR_MODES, ...ALG_MODES];
  // メニューは分類ごとにまとめる
  const ORDER = [G_GCD, G_POW, G_PRIME, G_FLOOR, G_ALG];
  modes.sort((a, b) => ORDER.indexOf(a.menuGroup) - ORDER.indexOf(b.menuGroup));
  Viewer.start({folder: "number_theory_basic", category: "number_theory_basic", categoryName: "基本数論", groupId: "math", groupName: "数学", defaultMode: "gcd", modes});
})();
