/* 多項式・形式的冪級数（fps）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 12 件（加減乗・微積分・inv・log・exp・pow・sqrt・除算・多点評価・補間・Taylor Shift・Bostan–Mori）は model.js（FPSModel）の場面を共通の枠に載せ、
 * polynomial_extensions・b_16_20 から移した 21 件は polynomial_model.js（FPSPolynomial：多項式としての操作 11 件）と
 * series_model.js（FPSSeries：形式的冪級数としての操作 10 件）を使う。どのモデルも C++ ドライバとの乱択の突き合わせで値が一致することを確かめている。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, FPSModel, FPSPolynomial, FPSSeries */
(function () {
  "use strict";
  const F = Figures, M = FPSModel;
  const PM = typeof FPSPolynomial === "object" ? FPSPolynomial : null, SM = typeof FPSSeries === "object" ? FPSSeries : null;
  const docs = name => `../../docs/fps/${name}.md`, code = name => `../../fps/${name}.hpp`;
  const S = xs => xs.map(String);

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
          // 998244353 の値でも数の途中で折り返さないよう、列の幅を一番長い値に合わせる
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
  const LEGEND = [["now", "この手順で決めた係数・注目する所"], ["changed", "前の手順から変わった値"]];
  const strip = (title, values, {labels, hot, empty} = {}) => ({title, empty, strip: values, labels, hot});
  const table = (title, columns, rows, {hot, empty} = {}) => ({title, empty, columns, rows, hot});

  // ---- 基本の 12 件（model.js の場面を手順にする）------------------------------------------
  const list = a => (a.length ? a.map(String).join(" ") : "（空）");
  function corePanels(f) {
    const panels = f.rows.map(row => strip(row.name, row.values.map(String),
      {labels: row.values.map((_, i) => String(i)), hot: f.active !== undefined && f.active < row.values.length ? [f.active] : [], empty: "零多項式（空の列）"}));
    if (f.tree) {
      const t = f.tree, extra = f.remainders || f.work, rows = [];
      for (let i = 1; i < t.nodes.length; ++i) {
        const leaf = i >= t.base, kind = leaf ? (i - t.base < t.count ? `葉 ${i - t.base}` : "余りの葉（1）") : `M${2 * i}·M${2 * i + 1}`;
        rows.push([`M${i}`, kind, list(t.nodes[i]), ...(extra ? [extra[i] && extra[i].length ? list(extra[i]) : "—"] : [])]);
      }
      panels.push(table("積木（各節点は担当する点の (x − x_i) の積）", ["節点", "中身", "多項式（定数項から）", ...(extra ? [f.remainders ? "f をこの節点で割った余り" : "この節点までの答え"] : [])],
        rows, {hot: f.node ? [f.node - 1] : []}));
    }
    return panels;
  }
  function coreRun(mode) {
    return input => {
      const raw = {...input, mode};
      for (const key of ["a", "b"]) if (Array.isArray(raw[key])) raw[key] = raw[key].join(" ");
      const out = M.run(raw), frames = out.frames;
      const steps = frames.map((f, i) => ({title: f.title, detail: f.formula ? `${f.description}　式：${f.formula}` : f.description, op: i ? 0 : -1,
        state: {...(f.precision !== undefined ? {precision: f.precision} : {}), ...(f.tree && f.node ? {node: `M${f.node}`} : {})}, panels: corePanels(f)}));
      const end = frames[frames.length - 1].result;
      if (mode === "division") return {steps, answers: {}, result: {q: list(out.result), r: list(out.remainder)}};
      return {steps, answers: {}, result: {values: end === null ? "なし（nullopt）" : list(end)}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), run: coreRun(id), draw: drawPanels};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: LEGEND, answerHeads: ["呼び出し", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const numsField = (key, label, hint) => ({key, label, type: "numbers", hint});
  const jsonField = (key, label, hint) => ({key, label, type: "json", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const G_BASIC = "多項式の基本演算", G_NEWTON = "FPS の Newton 法・係数の漸化式", G_COMPOSE = "係数の取り出し・合成・変数変換",
    G_TREE = "多点評価・補間・部分分数", G_FIELD = "有限体の多項式（GCD・終結式・因数分解）";

  const CAP = "fps_max_size（FPS の精度の上限）は NTT の容量の半分で、17 は 8、97 は 16、998244353 は 2^22。";
  const CORE_MOD = choiceField("modulus", "法 Mod（テンプレート引数）", [["17", "17（原始根 3）"], ["97", "97（原始根 5）"], ["998244353", "998244353（原始根 3）"]], CAP);
  const MOD = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353（原始根 3）"], ["97", "97（原始根 5）"], ["17", "17（原始根 3）"]], CAP);
  const MOD_ANY = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"]],
    "体の演算だけを使い NTT を使わないので、2〜2·10^9 のどの素数でもよい（図では 7 つから選ぶ）。");
  const INTS = (n, extra = "") => `0〜${n} 個の int（−2^31〜2^31 − 1）。定数項から順に並べ、負の値は法で割った余りに直す。${extra}`;
  const CORE_A = strsField("a", "a（定数項から）", INTS(16));
  const PREC = numField("precision", "精度 n（mod x^n）", "0〜16。fps_max_size を超えると length_error。");
  const CORE_OMIT = "各列は 16 個まで、精度は 16 までです。";
  const NEWTON_OMIT = "積はいつも添字の和で集める二重ループで求めます（C++ は短いほうが 32 項を超えると NTT）。";

  const CORE_MODES = [
    core("polynomial", G_BASIC, {
      name: "polynomial", title: "多項式の加減乗 polynomial_add / subtract / multiply", keywords: "polynomial add subtract multiply 多項式 加算 減算 乗算 積 NTT",
      fields: [choiceField("operation", "関数", [["add", "polynomial_add（和）"], ["subtract", "polynomial_subtract（差）"], ["multiply", "polynomial_multiply（積）"]]),
        CORE_A, strsField("b", "b（定数項から）", INTS(16)), CORE_MOD],
      stageNote: "係数は定数項から順に並べ、mod p で計算する（負の値は余りに直す）",
      resultLabels: {values: "結果（定数項から）"},
      examples: [
        {name: "C++ の使用例（和、1 2 3 と −1 1、mod 17）", input: {operation: "add", a: S([1, 2, 3]), b: S([-1, 1]), modulus: "17"}},
        {name: "C++ の使用例（差）", input: {operation: "subtract", a: S([1, 2, 3]), b: S([-1, 1]), modulus: "17"}},
        {name: "C++ の使用例（積）", input: {operation: "multiply", a: S([1, 2, 3]), b: S([-1, 1]), modulus: "17"}},
        {name: "998244353 で 8 項どうしの積", input: {operation: "multiply", a: S([3, 1, 4, 1, 5, 9, 2, 6]), b: S([2, 7, 1, 8, 2, 8, 1, 8]), modulus: "998244353"}},
        {name: "片方が空の積（空の列）", input: {operation: "multiply", a: [], b: S([1, 2]), modulus: "17"}},
      ],
      points: ["和と差は長いほうの長さの列を返し、末尾の 0 は消しません（消すのは polynomial_trim）。",
        "積の長さは |a| + |b| − 1 で、どちらかが空なら空の列です。短いほうが 32 項以下なら二重ループ、それより長ければ NTT の畳み込み convolution<Mod, Root> で O(N log N) です。",
        "積の長さが NTT の容量（17 は 16、97 は 32、998244353 は 2^23）を超えると length_error です。"],
      omissions: ["各列は 16 個までです。図の積はいつも添字の和で集める二重ループです（NTT の手順は畳み込みのページで追えます）。"],
    }),
    core("calculus", G_BASIC, {
      name: "polynomial", title: "微分・積分・切り詰め polynomial_derivative / integral / fps_truncate", keywords: "derivative integral truncate 微分 積分 切り詰め 逆元 mod x^n",
      fields: [choiceField("calculus", "関数", [["derivative", "polynomial_derivative（微分）"], ["integral", "polynomial_integral（積分）"], ["truncate", "fps_truncate（先頭 n 項）"]]),
        CORE_A, numField("precision", "n（fps_truncate の長さ）", "0〜16。fps_truncate だけが使う。"), CORE_MOD],
      stageNote: "係数を 1 つずつ求める（微分は次数を掛けて前へ、積分は次数 + 1 で割って後ろへ）",
      resultLabels: {values: "結果（定数項から）"},
      examples: [
        {name: "C++ の使用例（微分、1 2 3、mod 17）", input: {calculus: "derivative", a: S([1, 2, 3]), precision: 5, modulus: "17"}},
        {name: "C++ の使用例（積分）", input: {calculus: "integral", a: S([1, 2, 3]), precision: 5, modulus: "17"}},
        {name: "C++ の使用例（fps_truncate で 5 項）", input: {calculus: "truncate", a: S([1, 2, 3]), precision: 5, modulus: "17"}},
        {name: "mod 17 で 16 次の積分（逆元 1/16）", input: {calculus: "integral", a: S(Array(16).fill(1)), precision: 5, modulus: "17"}},
      ],
      points: ["微分は a[i]·i を添字 i − 1 へ置き、長さが 1 減ります（空なら空）。",
        "積分は a[i]/(i + 1) を添字 i + 1 へ置き、定数項は 0 で長さが 1 増えます。1〜|a| の逆元は i⁻¹ = −⌊p/i⌋·(p mod i)⁻¹ の漸化式でまとめて求め、|a| ≥ p なら逆元がないので domain_error です。",
        "fps_truncate(a, n) は先頭 n 項を取り、足りない分は 0 で埋めます（mod x^n）。"],
      omissions: [CORE_OMIT],
    }),
    core("inv", G_NEWTON, {
      name: "inv", title: "逆数 fps_inv（Newton 法）", keywords: "fps inv inverse 逆数 Newton ニュートン法 1/f mod x^n",
      fields: [CORE_A, PREC, CORE_MOD],
      stageNote: "g ← g·(2 − f·g) mod x^m。1 回で正しい項の数が 2 倍になる",
      resultLabels: {values: "1/f mod x^n"},
      examples: [
        {name: "C++ の使用例（1 − x、n = 6、mod 17）", input: {a: S([1, -1]), precision: 6, modulus: "17"}},
        {name: "1 + 2x + 3x²（998244353）", input: {a: S([1, 2, 3]), precision: 8, modulus: "998244353"}},
        {name: "1/(1 + x + x²)（周期 3、mod 97）", input: {a: S([1, 1, 1]), precision: 9, modulus: "97"}},
        {name: "mod 17 で上限の 8 項", input: {a: S([2, 1]), precision: 8, modulus: "17"}},
      ],
      points: ["g₀ = f₀⁻¹ から始め、g ← g·(2 − f·g) mod x^(2m) で精度を 1, 2, 4, … と倍にします。f·g ≡ 1 (mod x^m) なら新しい g は mod x^(2m) で正しくなります。",
        "毎回 f の先頭 2m 項だけを使うので、全体で O(N log N) です。",
        "n = 0 なら空の列。定数項が 0（f が空も含む）なら domain_error、n が fps_max_size を超えると length_error です。"],
      omissions: [CORE_OMIT, NEWTON_OMIT],
    }),
    core("log", G_NEWTON, {
      name: "log", title: "対数 fps_log", keywords: "fps log logarithm 対数 微分 積分 f'/f",
      fields: [CORE_A, PREC, CORE_MOD],
      stageNote: "log f = ∫ f′/f。f′ と 1/f の積を n − 1 項に切ってから積分する",
      resultLabels: {values: "log f mod x^n"},
      examples: [
        {name: "C++ の使用例（1 + x、n = 5、mod 17）", input: {a: S([1, 1]), precision: 5, modulus: "17"}},
        {name: "1/(1 − x) の log（998244353）", input: {a: S([1, 1, 1, 1, 1, 1, 1, 1]), precision: 8, modulus: "998244353"}},
        {name: "log(1 − x)（mod 97）", input: {a: S([1, -1]), precision: 8, modulus: "97"}},
      ],
      points: ["(log f)′ = f′/f なので、f の先頭 n 項の微分と fps_inv(f, n) の積を n − 1 項に切り、積分して定数項を 0 にします。",
        "定数項が 1 でないと domain_error です。積分で 1〜n − 1 の逆元を使います。"],
      omissions: [CORE_OMIT, NEWTON_OMIT],
    }),
    core("exp", G_NEWTON, {
      name: "exp", title: "指数 fps_exp（Newton 法）", keywords: "fps exp exponential 指数 Newton ニュートン法 log",
      fields: [CORE_A, PREC, CORE_MOD],
      stageNote: "g ← g·(1 + f − log g) mod x^m。1 回で正しい項の数が 2 倍になる",
      resultLabels: {values: "exp f mod x^n"},
      examples: [
        {name: "C++ の使用例（x、n = 5、mod 17）", input: {a: S([0, 1]), precision: 5, modulus: "17"}},
        {name: "x + x²（998244353）", input: {a: S([0, 1, 1]), precision: 8, modulus: "998244353"}},
        {name: "exp(x)、mod 17 で上限の 8 項", input: {a: S([0, 1]), precision: 8, modulus: "17"}},
      ],
      points: ["g₀ = 1 から始め、g ← g·(1 + f − log g) mod x^(2m) で精度を倍にします。log g の計算に fps_log（中で fps_inv）を使います。",
        "定数項が 0 でないと domain_error です。log の積分に添字の逆元を使うので、n は法以下である必要もあります（fps_max_size の範囲なら満たされます）。"],
      omissions: [CORE_OMIT, NEWTON_OMIT],
    }),
    core("pow", G_NEWTON, {
      name: "pow", title: "累乗 fps_pow（f^k mod x^n）", keywords: "fps pow power 累乗 k乗 log exp 先頭の0",
      fields: [CORE_A, strField("exponent", "指数 k（uint64_t）", "0〜2^64 − 1。"), PREC, CORE_MOD],
      stageNote: "f = x^v·c·u（u₀ = 1）と分け、u^k = exp(k·log u) を求めて c^k を掛け、x^(v·k) だけずらす",
      resultLabels: {values: "f^k mod x^n"},
      examples: [
        {name: "C++ の使用例（2x + x² の 3 乗、n = 7、mod 17）", input: {a: S([0, 2, 1]), exponent: "3", precision: 7, modulus: "17"}},
        {name: "k = 0（1 を返す）", input: {a: S([0, 0, 1]), exponent: "0", precision: 4, modulus: "17"}},
        {name: "x^(v·k) が n 以上（すべて 0）", input: {a: S([0, 0, 1]), exponent: "18446744073709551615", precision: 8, modulus: "998244353"}},
        {name: "法より大きい指数（1 + x）^(10^18)", input: {a: S([1, 1]), exponent: "1000000000000000000", precision: 6, modulus: "998244353"}},
      ],
      points: ["k = 0 なら 1。最初の 0 でない係数の添字を v とし、v·k ≥ n なら（f の先頭 n 項がすべて 0 のときも）すべて 0 です。v·k のあふれを避けて k > (n − 1)/v で判定します。",
        "それ以外は u = f/(c·x^v) とし、exp(k·log u) を n − v·k 項求めて c^k を掛け、v·k だけずらします。",
        "log に掛ける k は k mod p、c^k の指数と v·k は k そのものを使います（混同しやすい所）。"],
      omissions: [CORE_OMIT, NEWTON_OMIT],
    }),
    core("sqrt", G_NEWTON, {
      name: "sqrt", title: "平方根 fps_sqrt（Newton 法）", keywords: "fps sqrt square root 平方根 Tonelli Shanks Newton 平方剰余 nullopt",
      fields: [CORE_A, PREC, CORE_MOD],
      stageNote: "f = x^v·u と分け、u₀ の平方根から g ← (g + u/g)/2 mod x^m で精度を倍にする",
      resultLabels: {values: "√f mod x^n"},
      examples: [
        {name: "C++ の使用例（4x² + 4x³ + x⁴、n = 6、mod 17）", input: {a: S([0, 0, 4, 4, 1]), precision: 6, modulus: "17"}},
        {name: "1 + x の平方根（998244353）", input: {a: S([1, 1]), precision: 8, modulus: "998244353"}},
        {name: "先頭の次数が奇数（なし）", input: {a: S([0, 1]), precision: 4, modulus: "17"}},
        {name: "定数項が平方非剰余（mod 17 で 3、なし）", input: {a: S([3]), precision: 4, modulus: "17"}},
      ],
      points: ["最初の 0 でない係数の添字 v が奇数なら平方根はありません（nullopt）。その係数 u₀ が平方非剰余でもありません。先頭 n 項がすべて 0 なら 0 の列です。",
        "u₀ の平方根は Tonelli–Shanks（p ≡ 3 mod 4 なら u₀^((p+1)/4)）で求め、r と p − r の小さいほうを選びます。",
        "g ← (g + u/g)/2 を fps_inv で 1/g を求めながら繰り返し、最後に x^(v/2) だけずらします。法 2 は static_assert で使えません。"],
      omissions: [CORE_OMIT, NEWTON_OMIT],
    }),
    core("division", G_BASIC, {
      name: "division", title: "多項式の除算 polynomial_divmod", keywords: "polynomial divmod division quotient remainder 割り算 商 余り 剰余 筆算",
      fields: [strsField("a", "割られる式 a", INTS(16)), strsField("b", "割る式 b", INTS(16)), CORE_MOD],
      stageNote: "最高次から商の係数を 1 つずつ決め、割る式の倍を引く（筆算）",
      resultLabels: {q: "商 q", r: "余り r"},
      examples: [
        {name: "C++ の使用例（1 + 2x + 3x² + 4x³ を 1 + x で、mod 17）", input: {a: S([1, 2, 3, 4]), b: S([1, 1]), modulus: "17"}},
        {name: "割り切れる（x² − 1 を x − 1 で）", input: {a: S([-1, 0, 1]), b: S([-1, 1]), modulus: "998244353"}},
        {name: "割る式のほうが次数が高い（商は空）", input: {a: S([1, 2]), b: S([1, 0, 1]), modulus: "17"}},
      ],
      points: ["両方の末尾の 0 を消してから、a = b·q + r（deg r < deg b）となる q と r を返します。q と r の末尾の 0 も消します。b が 0 なら domain_error です。",
        "商の長さ |a| − |b| + 1 と |b| の小さいほうが 32 以下なら筆算です。それより大きいと、逆順にした a に逆順にした b の逆数（fps_inv）を掛けて商を求め、r = a − b·q とします（O(N log N)）。",
        "長いほうの長さが fps_max_size を超えると length_error です。"],
      omissions: ["各列は 16 個までなので、図はいつも筆算の道です（C++ もこの大きさでは筆算）。"],
    }),
    core("multipoint", G_TREE, {
      name: "multipoint_evaluation", title: "多点評価 multipoint_evaluation（積木）", keywords: "multipoint evaluation 多点評価 subproduct tree 積木 剰余 remainder tree",
      fields: [strsField("a", "多項式 f", INTS(16)), strsField("b", "点 x_i", "0〜16 個の int（点の数が fps_max_size 以上なら length_error）。"), CORE_MOD],
      stageNote: "(x − x_i) の積の木を作り、根から f の余りを子へ配る。葉での余りの定数が f(x_i)",
      resultLabels: {values: "f(x_0), f(x_1), …"},
      examples: [
        {name: "C++ の使用例（1 + 2x + 3x² を 0, 1, 2 で、mod 17）", input: {a: S([1, 2, 3]), b: S([0, 1, 2]), modulus: "17"}},
        {name: "5 点（葉は 8 個、余りの葉は 1）", input: {a: S([5, 0, 1, 2]), b: S([1, 2, 3, 4, 5]), modulus: "998244353"}},
        {name: "同じ点が 2 回", input: {a: S([1, 1, 1]), b: S([2, 2, 3]), modulus: "97"}},
        {name: "点なし（空）", input: {a: S([1, 2]), b: [], modulus: "17"}},
      ],
      points: ["点の数を 2 冪 base に切り上げ、葉に (x − x_i)（余りの葉は 1）を置いて、下から子の積を求めます（積木、subproduct tree）。",
        "根で f を割った余りを左右の子でさらに割り、葉まで下ろします。(x − x_i) で割った余りは定数 f(x_i) です。右の子が余りの葉（1）なら下りません。",
        "全体で O(N log² N)。同じ点があってもかまいません。点の数が fps_max_size 以上だと length_error です。"],
      omissions: ["点と係数は 16 個までです。割り算は筆算（C++ もこの大きさでは筆算）で、余りだけを表に示します。"],
    }),
    core("interpolation", G_TREE, {
      name: "interpolation", title: "補間 polynomial_interpolation（積木）", keywords: "polynomial interpolation Lagrange 補間 ラグランジュ subproduct tree 積木",
      fields: [strsField("a", "点 x_i", "0〜16 個の int（法で相異なること）。"), strsField("b", "値 y_i", "点と同じ個数の int。"), CORE_MOD],
      stageNote: "M = Π(x − x_i) の積木を作り、重み y_i / M′(x_i) を葉に置いて、下から（左の答え）·（右の積）＋（右の答え）·（左の積）で合成する",
      resultLabels: {values: "補間した多項式（定数項から、点の数の長さ）"},
      examples: [
        {name: "C++ の使用例（点 0, 1, 2 で値 1, 6, 0、mod 17）", input: {a: S([0, 1, 2]), b: S([1, 6, 0]), modulus: "17"}},
        {name: "4 点（998244353）", input: {a: S([1, 2, 3, 4]), b: S([1, 4, 9, 16]), modulus: "998244353"}},
        {name: "5 点（mod 97）", input: {a: S([3, 1, 4, 15, 9]), b: S([2, 7, 1, 8, 2]), modulus: "97"}},
        {name: "1 点（定数）", input: {a: S([5]), b: S([7]), modulus: "17"}},
      ],
      points: ["Lagrange の補間 f = Σ y_i·Π_{j≠i}(x − x_j)/Π_{j≠i}(x_i − x_j) の分母は M′(x_i) なので、M′ を同じ積木で多点評価します。",
        "葉に y_i/M′(x_i) を置き、各節点で（左の答え）×（右の積）＋（右の答え）×（左の積）を作ると、根に答えが出ます。結果は点の数と同じ長さ（末尾の 0 も残す）です。",
        "点と値の数が違うと invalid_argument、点が法で相異なっていない（M′(x_i) = 0）と domain_error です。"],
      omissions: ["点は 16 個までです。M′(x_i) の逆元は 1 つずつ求めます（C++ は全体の積の逆元 1 回から前後の積でまとめて求めます）。"],
    }),
    core("taylor", G_BASIC, {
      name: "taylor_shift", title: "Taylor Shift taylor_shift（f(x + c)）", keywords: "taylor shift 平行移動 f(x+c) 階乗 畳み込み 二項係数",
      fields: [CORE_A, strField("shift", "c（long long）", "−2^63〜2^63 − 1。法で割った余りに直す。"), CORE_MOD],
      stageNote: "b[k]·k! = Σ_i (a[i]·i!)·c^(i−k)/(i−k)! を、逆順にした a[i]·i! と c^j/j! の積 1 回で求める",
      resultLabels: {values: "f(x + c) の係数"},
      examples: [
        {name: "C++ の使用例（1 + 2x + 3x²、c = 2、mod 17）", input: {a: S([1, 2, 3]), shift: "2", modulus: "17"}},
        {name: "c = −1（998244353）", input: {a: S([0, 0, 0, 1]), shift: "-1", modulus: "998244353"}},
        {name: "大きな c（法で割った余りに直す）", input: {a: S([1, 1, 1]), shift: "9223372036854775807", modulus: "97"}},
      ],
      points: ["f(x + c) = Σ_i a[i]·(x + c)^i の k 次の係数は Σ_i a[i]·C(i, k)·c^(i−k)。両辺に k! を掛けると、a[i]·i! と c^j/j! の畳み込みになります。",
        "a[i]·i! を逆順に並べて c^j/j! と掛け、結果の n − 1 − k 番目を k! で割ったものが答えです。O(N log N)。",
        "長さが法を超えると階乗の逆元がないので domain_error、fps_max_size を超えると length_error です。"],
      omissions: ["係数は 16 個までです。積は定義どおりの和で求めます。"],
    }),
    core("bostan", G_COMPOSE, {
      name: "bostan_mori", title: "Bostan–Mori bostan_mori（[x^k] P/Q）", keywords: "bostan mori 有理式 係数 線形漸化式 第N項 Q(-x) linear recurrence",
      fields: [strsField("a", "分子 P", INTS(16)), strsField("b", "分母 Q", INTS(16, "Q[0] ≠ 0。")), strField("exponent", "添字 k（uint64_t）", "0〜2^64 − 1。"), CORE_MOD],
      stageNote: "P/Q = P(x)Q(−x)/(Q(x)Q(−x))。分母は x² の式になるので、k の偶奇に合う係数だけを残して k を半分にする",
      resultLabels: {values: "[x^k] P/Q"},
      examples: [
        {name: "C++ の使用例（x/(1 − x − x²) の 10 項目 = Fibonacci、mod 17）", input: {a: S([0, 1]), b: S([1, -1, -1]), exponent: "10", modulus: "17"}},
        {name: "Fibonacci の 10^18 項目（998244353）", input: {a: S([0, 1]), b: S([1, -1, -1]), exponent: "1000000000000000000", modulus: "998244353"}},
        {name: "k = 0（P[0]/Q[0]）", input: {a: S([3, 1]), b: S([2, 1]), exponent: "0", modulus: "17"}},
      ],
      points: ["Q(x)Q(−x) は偶数次の項だけなので V(x²) と書けます。P(x)Q(−x) = U_e(x²) + x·U_o(x²) と分けると、[x^k] P/Q は k が偶数なら [x^(k/2)] U_e/V、奇数なら [x^((k−1)/2)] U_o/V です。",
        "これを k = 0 か P = 0 になるまで続け、最後に P[0]/Q[0] を返します。1 回は長さ d の積 2 つなので O(d log d log k)。",
        "両方の末尾の 0 を消し、Q[0] = 0 なら domain_error です。linear_recurrence_nth（同じヘッダー）は初項と漸化式から P と Q を作ってこれを呼びます。"],
      omissions: ["係数は 16 個までです。積は定義どおりの和で求めます。"],
    }),
  ];

  // ---- 多項式としての操作 11 件（polynomial_model.js）-----------------------------------------
  const P_OMIT = "係数は 12 個まで（積は定義どおりの和）にしています。";
  const SEED = strField("seed", "seed（uint64_t）", "乱択の種。同じ種なら C++ と同じ乱数（SplitMix64）を引く。");
  const POLY_MODES = !PM ? [] : [
    variant(PM, "polynomial_gcd", G_FIELD, {
      title: "多項式の GCD polynomial_gcd", keywords: "polynomial gcd 最大公約式 Euclid 互除法 monic",
      fields: [strsField("a", "a", INTS(16)), strsField("b", "b", INTS(16)), MOD],
      stageNote: "(x, y) ← (y, x mod y) を y が 0 になるまで繰り返し、最後に最高次の係数で割る",
      resultLabels: {gcd: "gcd（定数項から、モニック）", formula: "式"},
      examples: [
        {name: "C++ の使用例（x² − 1 と x² − 2x + 1）", input: {a: S([-1, 0, 1]), b: S([1, -2, 1]), mod: "998244353"}},
        {name: "互いに素（gcd = 1）", input: {a: S([1, 1]), b: S([2, 1]), mod: "998244353"}},
        {name: "片方が 0（もう片方をモニックに）", input: {a: [], b: S([2, 4]), mod: "17"}},
        {name: "両方 0（空）", input: {a: [], b: [], mod: "17"}},
      ],
      points: ["両方の末尾の 0 を消し、Euclid の互除法で余りを取り、最後に残った x を最高次の係数で割ってモニックにします。gcd(0, 0) は空の列です。",
        "余りは polynomial_remainder（短ければ筆算）で求めます。互除法は最悪 O(D·M(D))（M は積の手間）です。",
        "長いほうの長さが fps_max_size を超えると length_error です。"],
      omissions: ["係数は 16 個まで（積は定義どおりの和）にしています。"],
    }),
    variant(PM, "polynomial_extended_gcd", G_FIELD, {
      title: "多項式の拡張互除法・剰余の逆元 polynomial_extended_gcd / polynomial_mod_inverse", keywords: "polynomial extended gcd bezout mod inverse 拡張互除法 逆元 ベズー",
      fields: [choiceField("op", "関数", [["extended_gcd", "polynomial_extended_gcd(a, b)"], ["mod_inverse", "polynomial_mod_inverse(a, modulus = b)"]]),
        strsField("a", "a", INTS(12)), strsField("b", "b（mod_inverse では法の多項式）", INTS(12, "mod_inverse では 1 次以上。")), MOD_ANY],
      stageNote: "互除法と同時に s·a + t·b = 余り を満たす (s, t) を更新し、最後にモニックにする",
      resultLabels: {gcd: "gcd", first: "s（a の係数）", second: "t（b の係数）", inverse: "a⁻¹ mod b", formula: "式"},
      examples: [
        {name: "C++ の使用例（x² − 3x + 2 と x − 1）", input: {op: "extended_gcd", a: S([2, -3, 1]), b: S([-1, 1]), mod: "998244353"}},
        {name: "C++ の使用例（x の逆元 mod x² + 1）", input: {op: "mod_inverse", a: S([0, 1]), b: S([1, 0, 1]), mod: "998244353"}},
        {name: "逆元がない（gcd ≠ 1、nullopt）", input: {op: "mod_inverse", a: S([-1, 1]), b: S([-1, 0, 1]), mod: "7"}},
        {name: "互いに素な 2 次式（mod 5）", input: {op: "extended_gcd", a: S([1, 0, 1]), b: S([1, 1, 1]), mod: "5"}},
      ],
      points: ["(r, s, t) を (a, 1, 0) と (b, 0, 1) から始め、商 q で (r, s, t) ← (r_old − q·r, …) と更新します。各行で s·a + t·b = r が成り立ちます。",
        "最後の 0 でない余りの最高次の係数で gcd・s・t をまとめて割り、gcd をモニックにします。(0, 0) ではすべて空です。",
        "polynomial_mod_inverse は gcd(a, modulus) = 1 のとき s を modulus で割った余りを返し、そうでなければ nullopt です。modulus が定数（0 次以下）なら invalid_argument。",
        "NTT を使わない有限体の多項式の演算（finite_polynomial_detail）なので、法は任意の素数です。"],
      omissions: [P_OMIT],
    }),
    variant(PM, "polynomial_mod_pow", G_FIELD, {
      title: "多項式の剰余つき累乗 polynomial_mod_pow", keywords: "polynomial mod pow 累乗 繰り返し二乗法 剰余 x^n mod f 漸化式 Kitamasa",
      fields: [strsField("a", "底 a", INTS(12)), strField("exponent", "指数 exponent（uint64_t）", "0〜2^64 − 1。"), strsField("modulus", "法の多項式 modulus", INTS(12, "0 なら domain_error。")), MOD],
      stageNote: "指数の 2 進数の下の桁から、1 の桁で result ← result·base、毎回 base ← base² を、いつも modulus で割った余りで持つ",
      resultLabels: {value: "a^exponent mod modulus", formula: "式"},
      examples: [
        {name: "C++ の使用例（x^5 mod x² − x − 1）", input: {a: S([0, 1]), exponent: "5", modulus: S([-1, -1, 1]), mod: "998244353"}},
        {name: "大きな指数（x^(10^18) mod x² − x − 1）", input: {a: S([0, 1]), exponent: "1000000000000000000", modulus: S([-1, -1, 1]), mod: "998244353"}},
        {name: "定数の法（空を返す）", input: {a: S([1, 2]), exponent: "3", modulus: S([5]), mod: "17"}},
      ],
      points: ["base = a mod modulus、result = 1 mod modulus から始めます（modulus が定数なら余りはいつも 0 で、空の列を返します）。",
        "x^N mod（特性多項式）は線形漸化式の N 項目を求める Kitamasa 法の中心です。1 回の積と余りで O(M(d))、全体で O(M(d) log N)。",
        "modulus が 0 なら domain_error です。"],
      omissions: [P_OMIT],
    }),
    variant(PM, "polynomial_resultant", G_FIELD, {
      title: "終結式・判別式 polynomial_resultant / polynomial_discriminant", keywords: "resultant discriminant 終結式 判別式 共通根 重根 Euclid",
      fields: [choiceField("op", "関数", [["resultant", "polynomial_resultant(a, b)"], ["discriminant", "polynomial_discriminant(a)"]]),
        strsField("a", "a", INTS(12)), strsField("b", "b（resultant だけ）", INTS(12)), MOD_ANY],
      stageNote: "Res(a, b) = (−1)^(deg a·deg b)·lc(b)^(deg a − deg r)·Res(b, a mod b) で次数を下げる",
      resultLabels: {value: "値"},
      examples: [
        {name: "C++ の使用例（Res(x² − 3x + 2, x − 3)）", input: {op: "resultant", a: S([2, -3, 1]), b: S([-3, 1]), mod: "998244353"}},
        {name: "C++ の使用例（disc(x² − 3x + 2)）", input: {op: "discriminant", a: S([2, -3, 1]), mod: "998244353"}},
        {name: "共通根がある（0）", input: {op: "resultant", a: S([2, -3, 1]), b: S([-1, 1]), mod: "998244353"}},
        {name: "重根がある（判別式 0）", input: {op: "discriminant", a: S([1, -2, 1]), mod: "7"}},
        {name: "標数が次数を割る（2x⁵ + x³ + 1、mod 5）", input: {op: "discriminant", a: S([1, 0, 0, 1, 0, 2]), mod: "5"}},
      ],
      points: ["終結式は a と b が（代数的閉包で）共通根を持つとき、そのときだけ 0 です。a = lc(a)·Π(x − α_i) なら Res(a, b) = lc(a)^(deg b)·Π b(α_i)。",
        "Euclid の互除法と同じ流れで、余りを取るたびに lc(b) の冪と符号を掛けます。片方が 0 なら 0、片方が定数 c なら c^(他方の次数) です。",
        "判別式は (−1)^(n(n−1)/2)·Res(f, f′)/lc(f) で、重根を持つとき 0 です。f′ の次数は形式的に n − 1 とみるので、標数が n を割って f′ の次数が k 下がるときは lc(f)^k を掛けます（これで根の差積 lc(f)^(2n−2)·Π(α_i − α_j)² と一致します）。0 の多項式は 0、定数と 1 次式は 1 と決めています。"],
      omissions: [P_OMIT],
    }),
    variant(PM, "polynomial_prefix_sum", G_BASIC, {
      title: "多項式の不定和分 polynomial_prefix_sum", keywords: "polynomial prefix sum 和分 累積和 Σ f(i) Faulhaber べき乗和",
      fields: [strsField("a", "f", INTS(12)), MOD_ANY],
      stageNote: "S(x + 1) − S(x) = f(x) の係数を上の次数から比べ、S の係数を 1 つずつ決める",
      resultLabels: {sum: "S（定数項から）", formula: "式"},
      examples: [
        {name: "C++ の使用例（f = x、mod 17）", input: {a: S([0, 1]), mod: "17"}},
        {name: "べき乗和 Σ i²（998244353）", input: {a: S([0, 0, 1]), mod: "998244353"}},
        {name: "定数 1（S(x) = x）", input: {a: S([1]), mod: "998244353"}},
      ],
      points: ["S(0) = 0、S(x + 1) − S(x) = f(x) を満たす多項式 S（S(n) = f(0) + … + f(n − 1)）を返します。",
        "(x + 1)^k − x^k の最高次は k·x^(k−1) なので、k = n, n − 1, … の順に S[k] = f[k − 1]/k と決め、S[k]·((x + 1)^k − x^k) を f から引きます。二項係数の表を使って O(n²)。",
        "末尾の 0 を消し、f = 0 なら空の列。次数 + 1 が法以上だと 1/k がないので domain_error です。"],
      omissions: [P_OMIT],
    }),
    variant(PM, "polynomial_factorization", G_FIELD, {
      title: "有限体上の多項式の因数分解 polynomial_factorization", keywords: "polynomial factorization 因数分解 有限体 無平方分解 distinct degree Cantor Zassenhaus Berlekamp",
      fields: [strsField("a", "f", INTS(16, "0 なら domain_error。")), SEED, MOD_ANY],
      stageNote: "無平方分解 → 次数ごとの分解（gcd(f, x^(p^d) − x)）→ 同じ次数の因子を乱択で分割（Cantor–Zassenhaus）",
      resultLabels: {leading: "最高次の係数", factors: "既約因子^重複度"},
      examples: [
        {name: "C++ の使用例（2 + x + x³ + 2x⁴、mod 3）", input: {a: S([2, 1, 0, 1, 2]), seed: "0", mod: "3"}},
        {name: "x⁴ − 1（mod 5 で 1 次式に分かれる）", input: {a: S([-1, 0, 0, 0, 1]), seed: "0", mod: "5"}},
        {name: "重複因子（(x + 1)²·(x² + 1)、mod 3）", input: {a: S([1, 2, 2, 2, 1]), seed: "1", mod: "3"}},
        {name: "p 乗の部分（(x + 1)³ = x³ + 1、mod 3）", input: {a: S([1, 0, 0, 1]), seed: "0", mod: "3"}},
        {name: "既約な 2 次式（x² + 1、mod 7）", input: {a: S([1, 0, 1]), seed: "0", mod: "7"}},
      ],
      points: ["最高次の係数で割ってモニックにし、まず gcd(f, f′) で重複度ごとに分けます（無平方分解）。f′ = 0 の部分は p 乗なので、x^p → x として p 乗根を取ります。",
        "無平方な部分を、h = x^(p^d) mod f を育てながら gcd(f, h − x) で「d 次の既約因子の積」ごとに分けます（distinct-degree）。",
        "同じ次数 d の因子の積は、乱択の多項式 r で gcd(f, r^((p^d − 1)/2) − 1) を取ると高い確率で分かれます（p = 2 ではトレース写像）。乱数は seed からの SplitMix64 で、C++ と同じ順に引きます。",
        "結果は最高次の係数と、モニックな既約因子（次数・係数の辞書順）と重複度の組です。f = 0 なら domain_error。"],
      omissions: ["係数は 16 個まで（積は定義どおりの和）にしています。"],
    }),
    variant(PM, "polynomial_roots", G_FIELD, {
      title: "有限体上の根の列挙 polynomial_roots", keywords: "polynomial roots 根 有限体 gcd x^p - x Cantor Zassenhaus 乱択",
      fields: [strsField("a", "f", INTS(16, "0 なら domain_error。")), SEED, MOD_ANY],
      stageNote: "gcd(f, x^p − x) で 1 次因子の積だけを取り出し、乱択で 1 次式に分ける",
      resultLabels: {roots: "相異なる根（昇順）"},
      examples: [
        {name: "C++ の使用例（x³ + 13x² + 5x + 15、mod 17）", input: {a: S([15, 5, 13, 1]), seed: "0", mod: "17"}},
        {name: "根のない 2 次式（x² + 1、mod 7）", input: {a: S([1, 0, 1]), seed: "0", mod: "7"}},
        {name: "重根は 1 回だけ（(x − 2)²(x − 5)、998244353）", input: {a: S([-20, 24, -9, 1]), seed: "7", mod: "998244353"}},
      ],
      points: ["x^p − x は F_p のすべての元を単根に持つので、gcd(f, x^p − x) は f の相異なる根 r についての (x − r) の積です。x^p mod f は繰り返し二乗法で O(log p) 回の積です。",
        "その積を、因数分解と同じ乱択の分割（d = 1）で 1 次式に分け、根を小さい順に返します。体の元を全部試すことはしません。",
        "f = 0 は domain_error（すべての元が根）、0 でない定数は根なしです。"],
      omissions: ["係数は 16 個まで（積は定義どおりの和）にしています。"],
    }),
    variant(PM, "subproduct_tree", G_TREE, {
      title: "積木 SubproductTree（評価と補間の使い回し）", keywords: "subproduct tree 積木 product tree multipoint evaluation interpolation 多点評価 補間",
      fields: [strsField("points", "点 points", "0〜12 個の int。"), choiceField("op", "操作", [["evaluate", "evaluate(f)"], ["interpolate", "interpolate(values)"]]),
        strsField("values", "f（evaluate）または値（interpolate）", "evaluate では多項式（0〜16 個）、interpolate では点と同じ個数の値。"), MOD],
      stageNote: "一度作った (x − x_i) の積木を、多点評価にも補間にも使う",
      resultLabels: {product: "product() = Π(x − x_i)", values: "戻り値"},
      examples: [
        {name: "C++ の使用例（点 1, 2, 3 で 1 + x² を評価）", input: {points: S([1, 2, 3]), op: "evaluate", values: S([1, 0, 1]), mod: "998244353"}},
        {name: "C++ の使用例の続き（その値 2, 5, 10 から補間）", input: {points: S([1, 2, 3]), op: "interpolate", values: S([2, 5, 10]), mod: "998244353"}},
        {name: "5 点で x³ を評価（葉は 8 個）", input: {points: S([0, 1, 2, 3, 4]), op: "evaluate", values: S([0, 0, 0, 1]), mod: "97"}},
        {name: "同じ点で評価（補間はできない）", input: {points: S([2, 2, 5]), op: "evaluate", values: S([1, 1]), mod: "17"}},
      ],
      points: ["コンストラクタで点の数を 2 冪にそろえた積木を作り、product() は根の Π(x − x_i) を返します。点の数が fps_max_size 以上なら length_error。",
        "evaluate(f) は根から余りを下ろす多点評価、interpolate(values) は M′(x_i) を多点評価して重み y_i/M′(x_i) を作り、下から合成します（multipoint_evaluation・polynomial_interpolation と同じ計算）。",
        "M′(x_i) の逆元は、全体の積の逆元 1 回から前後の積でまとめて求めます。"],
      omissions: ["点は 12 個までにしています。積は定義どおりの和で求めます。"],
    }),
    variant(PM, "partial_fraction", G_TREE, {
      title: "部分分数分解 partial_fraction_decomposition", keywords: "partial fraction decomposition 部分分数分解 主部 重根 Taylor shift",
      fields: [strsField("numerator", "分子 P", INTS(12)), strsField("roots", "分母の根 r_i", "0〜6 個の int（法で相異なること）。"), numsField("multiplicities", "重複度 m_i", "根と同じ個数の正の整数。"), MOD],
      stageNote: "P を Q で割って多項式部分を取り、各根 r で x = r + t と置き直した t の冪級数から主部の係数を読む",
      resultLabels: {polynomial: "多項式部分", parts: "主部 Σ c_ij/(x − r_i)^j"},
      examples: [
        {name: "C++ の使用例（1/(x − 1)²）", input: {numerator: S([1]), roots: S([1]), multiplicities: [2], mod: "998244353"}},
        {name: "1/((x − 1)(x − 2))", input: {numerator: S([1]), roots: S([1, 2]), multiplicities: [1, 1], mod: "998244353"}},
        {name: "分子の次数が高い（多項式部分あり）", input: {numerator: S([0, 0, 0, 1]), roots: S([1, -1]), multiplicities: [1, 1], mod: "97"}},
      ],
      points: ["分母 Q = Π(x − r_i)^m_i を根と重複度で受け取り、P/Q = 多項式部分 + Σ_i Σ_{j=1}^{m_i} c_ij/(x − r_i)^j を返します。coefficients[i][j − 1] が c_ij です。",
        "P を Q で割った商が多項式部分、余りを R とします。根 r について t = x − r とおき、R と残りの因子の積 Q_others を r だけ Taylor Shift して、R/Q_others を t の冪級数として先頭 m 項求めると、逆順に c_{r,m}, …, c_{r,1} です。",
        "根と重複度の数が違う・重複度が 0・根が法で重なると invalid_argument、分母の次数が fps_max_size に達すると length_error です。"],
      omissions: ["根は 6 個まで、分子は 12 個までにしています。"],
    }),
    variant(PM, "polynomial_matrix", G_TREE, {
      title: "多項式行列の行列式・値の積 polynomial_matrix_determinant / prefix_product", keywords: "polynomial matrix determinant 行列式 Bareiss prefix product 多項式行列 P-recursive 階乗",
      fields: [choiceField("op", "関数", [["determinant", "polynomial_matrix_determinant(a)"], ["prefix_product", "polynomial_matrix_prefix_product(a, start, count)"]]),
        jsonField("matrix", "行列 M(x)（成分は定数項からの係数の配列）", "0〜3 行の正方行列。各成分は 0〜4 個の int。"),
        strField("start", "start（uint64_t、prefix_product）", "0〜2^64 − 1。"), strField("count", "count（prefix_product）", "図では 0〜100000。"),
        numField("max_block_degree", "max_block_degree（prefix_product）", "0〜65536（既定値 65536）。"), MOD_ANY],
      stageNote: "行列式は F_p[x] 上の Bareiss 法。値の積は B 個ずつまとめた多項式行列を多点評価し、まとまりごとに掛ける",
      resultLabels: {det: "det M(x)", product: "M(start + count − 1)·…·M(start)"},
      examples: [
        {name: "C++ の使用例（行列式、[[x, 1], [1, x]]）", input: {op: "determinant", matrix: [[[0, 1], [1]], [[1], [0, 1]]], start: "0", count: "3", max_block_degree: 65536, mod: "998244353"}},
        {name: "C++ の使用例（値の積、start = 0, count = 3）", input: {op: "prefix_product", matrix: [[[0, 1], [1]], [[1], [0, 1]]], start: "0", count: "3", max_block_degree: 65536, mod: "998244353"}},
        {name: "階乗 100! を 1×1 の行列 [x + 1] の積で", input: {op: "prefix_product", matrix: [[[1, 1]]], start: "0", count: "100", max_block_degree: 65536, mod: "998244353"}},
        {name: "3×3 の行列式（mod 7）", input: {op: "determinant", matrix: [[[1, 1], [2], [0, 1]], [[0], [1, 0, 1], [3]], [[1], [1], [1, 1]]], start: "0", count: "1", max_block_degree: 65536, mod: "7"}},
      ],
      points: ["行列式は分数を作らない Bareiss 法で、k 段目の各成分を (a_ij·a_kk − a_ik·a_kj)/（前の段の軸）に置き換えます。割り算は必ず割り切れます。軸が 0 なら下の行と入れ替えて符号を反転します。",
        "prefix_product は M(start + count − 1)·…·M(start) を返します（count = 0 なら単位行列）。成分の次数を d として B = ⌊√(count/d)⌋ 個ずつ、P(x) = M(x + B − 1)·…·M(x) を作り、点 start + kB で多点評価してまとまりを掛けます。端数は 1 個ずつ評価して掛けます。",
        "値の積は NTT を使うので法 998244353・97・17、行列式は任意の素数で動きます。正方でなければ invalid_argument、B·d が予算（max_block_degree・法・fps_max_size）を超えると length_error です。"],
      omissions: ["行列は 3×3 まで、成分は 4 項まで、count は 100000 までにしています。積と多点評価の値は定義どおりの和で求めます。"],
    }),
    variant(PM, "composed_polynomial", G_FIELD, {
      title: "Composed Sum / Product polynomial_composed_sum / product", keywords: "composed sum product 根の和 根の積 冪和 Newton 恒等式 resultant",
      fields: [choiceField("op", "関数", [["sum", "polynomial_composed_sum（根の和）"], ["product", "polynomial_composed_product（根の積）"]]),
        strsField("a", "a", INTS(8, "0 なら domain_error。")), strsField("b", "b", INTS(8, "0 なら domain_error。")), MOD],
      stageNote: "根の冪和を求め、和なら指数型の畳み込み、積なら各項の積を取って、exp で多項式に戻す",
      resultLabels: {poly: "結果（モニック）"},
      examples: [
        {name: "C++ の使用例（根の和、(x − 1)(x − 2) と x − 3）", input: {op: "sum", a: S([2, -3, 1]), b: S([-3, 1]), mod: "998244353"}},
        {name: "C++ の使用例（根の積）", input: {op: "product", a: S([2, -3, 1]), b: S([-3, 1]), mod: "998244353"}},
        {name: "x² − 2 と x² − 3（√2 + √3 の最小多項式）", input: {op: "sum", a: S([-2, 0, 1]), b: S([-3, 0, 1]), mod: "998244353"}},
        {name: "定数（空の積 1）", input: {op: "product", a: S([5]), b: S([1, 1]), mod: "17"}},
      ],
      points: ["a の根 α_i と b の根 β_j について、Π(x − (α_i + β_j)) と Π(x − α_i·β_j) を求めます（重複度つき、最高次の係数は捨ててモニック）。",
        "根の冪和 p_k = Σ α^k は、逆順の多項式から −ã′/ã の係数で求まります（Newton の恒等式）。和は Σ (α + β)^k = Σ_l C(k, l)·p_l(α)·p_{k−l}(β) なので p/k! どうしの積、積は p_k(α)·p_k(β) です。",
        "Π(1 − γt) = exp(−Σ p_k t^k/k) を逆順にして多項式に戻します。どちらかが 0 なら domain_error、次数の積が法や fps_max_size を超えると length_error です。"],
      omissions: ["係数は 8 個までにしています。積と exp は定義どおりの和と係数の漸化式で求めます。"],
    }),
  ];

  // ---- 形式的冪級数としての操作 10 件（series_model.js）---------------------------------------
  const S_OMIT = "積は定義どおりの和（C++ は短いほうが 32 項を超えると NTT）で求めます。";
  const SERIES_MODES = !SM ? [] : [
    variant(SM, "composition", G_COMPOSE, {
      title: "合成 fps_compose（f(g(x)) mod x^n）", keywords: "fps compose composition 合成 baby step giant step Brent Kung",
      fields: [strsField("f", "外側 f", INTS(12)), strsField("g", "内側 g", INTS(12, "g[0] ≠ 0 でもよい。")), numField("n", "精度 n", "0〜16。"), MOD],
      stageNote: "ブロック幅 B で g^0, …, g^B を用意し（baby step）、上のブロックから result ← result·g^B + Σ f[iB + j]·g^j（giant step）",
      resultLabels: {values: "f(g(x)) mod x^n"},
      examples: [
        {name: "C++ の使用例（1 + 2y + 3y² に y = 1 + x、n = 3）", input: {f: S([1, 2, 3]), g: S([1, 1]), n: 3, mod: "998244353"}},
        {name: "exp の多項式近似に x + x²", input: {f: S([1, 1, 499122177, 166374059]), g: S([0, 1, 1]), n: 8, mod: "998244353"}},
        {name: "f が長い（ブロック 4 個）", input: {f: S([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]), g: S([2, 1]), n: 6, mod: "97"}},
      ],
      points: ["有限の多項式 f と g について f(g(x)) mod x^n を求めます。g[0] ≠ 0 でもよく、f の高次の項も捨てません（f を無限級数として扱う fast_composition とは前提が違います）。",
        "B は B ≥ |f|/B となる最小の整数（≈ √|f|）。g^0〜g^B を mod x^n で求め、f を B 項ずつのブロックに分けて Horner 法のように g^B を掛けていきます。積は O(√|f|) 回です。",
        "n が fps_max_size を超えると length_error。f が空なら 0 の列です。"],
      omissions: ["f・g は 12 個まで、n は 16 までです。" + S_OMIT],
    }),
    variant(SM, "compositional_inverse", G_NEWTON, {
      title: "合成逆関数 fps_compositional_inverse（Newton 法）", keywords: "compositional inverse 合成逆関数 逆関数 Newton Lagrange 反転",
      fields: [strsField("f", "f", INTS(12, "f[0] = 0、f[1] ≠ 0。")), numField("n", "精度 n", "0〜16。"), MOD],
      stageNote: "f(g) − x を誤差 e、f′(g) を傾きとし、g ← g − e/f′(g) で正しい項の数を倍にする",
      resultLabels: {values: "g（f(g(x)) = x mod x^n）"},
      examples: [
        {name: "C++ の使用例（f = x + x²、n = 4）", input: {f: S([0, 1, 1]), n: 4, mod: "998244353"}},
        {name: "f = x/(1 + x) の逆（x/(1 − x)）", input: {f: S([0, 1, -1, 1, -1, 1, -1, 1]), n: 8, mod: "998244353"}},
        {name: "x − x² の逆（Catalan 数）", input: {f: S([0, 1, -1]), n: 8, mod: "998244353"}},
      ],
      points: ["f(g(x)) = x mod x^n となる g（g(f(x)) = x でもある）を求めます。f[0] = 0 と f[1] ≠ 0 が要り、満たさないと domain_error です。",
        "g = 0 から、e = f(g) − x と f′(g) を合成（fps_compose）で求め、g ← g − e/f′(g) mod x^(2m) とします。Newton 法なので 1 回で正しい項の数が 2 倍になります。",
        "n = 0 なら空、n が fps_max_size を超えると length_error です。"],
      omissions: ["f は 12 個まで、n は 16 までです。" + S_OMIT],
    }),
    variant(SM, "sparse_fps", G_NEWTON, {
      title: "疎な FPS の inv / exp / log / pow sparse_fps_*", keywords: "sparse fps 疎 inv exp log pow 漸化式 O(nk) 係数比較",
      fields: [choiceField("op", "関数", [["inv", "sparse_fps_inv"], ["exp", "sparse_fps_exp"], ["log", "sparse_fps_log"], ["pow", "sparse_fps_pow"]]),
        jsonField("terms", "項 SparseFPS（[[次数, 係数], …]）", "0〜12 個。同じ次数は足し、次数 ≥ n の項は捨てる。次数は uint64_t。"),
        strField("exponent", "指数 k（pow だけ、uint64_t）", "0〜2^64 − 1。"), numField("n", "精度 n", "0〜24。"), MOD_ANY],
      stageNote: "0 でない項が k 個なら、出力の各係数を k 項の和の漸化式で決める（O(nk)、NTT なし）",
      resultLabels: {values: "結果 mod x^n"},
      examples: [
        {name: "C++ の使用例（1/(1 − x)、n = 5）", input: {op: "inv", terms: [[1, -1], [0, 1]], exponent: "0", n: 5, mod: "998244353"}},
        {name: "exp(x²)", input: {op: "exp", terms: [[2, 1]], exponent: "0", n: 10, mod: "998244353"}},
        {name: "log(1 − x³)（mod 97）", input: {op: "log", terms: [[0, 1], [3, -1]], exponent: "0", n: 10, mod: "97"}},
        {name: "(x² + x⁵)^3（先頭が x² なのでずらす）", input: {op: "pow", terms: [[2, 1], [5, 1]], exponent: "3", n: 16, mod: "998244353"}},
      ],
      points: ["inv：f·g = 1 の t 次から g[t] = −(Σ_{j≥1} f_j·g[t − d_j])/f_0。log：(log f)′ = f′/f なので 1/f を同じ漸化式で求め、t·h[t] = Σ d_j·f_j·(1/f)[t − d_j]。",
        "exp：g′ = f′·g より t·g[t] = Σ d_j·f_j·g[t − d_j]。pow：f = x^v·u と分け、h = u^k が u·h′ = k·u′·h を満たすことから t·u_0·h[t] = Σ ((k + 1)·d_j − t)·u_j·h[t − d_j]。",
        "体の演算だけなので法は任意の素数ですが、log・exp・pow は 1〜n − 1 の逆元を使うので n が法以上だと domain_error です。inv の定数項 0、log の定数項 ≠ 1、exp の定数項 ≠ 0 も domain_error。"],
      omissions: ["項は 12 個まで、n は 24 までにしています。"],
    }),
    variant(SM, "online_fps", G_NEWTON, {
      title: "オンライン FPS OnlineFPSInverse / OnlineFPSExp", keywords: "online fps relaxed 逐次 inverse exp オンライン 自己参照 append",
      fields: [choiceField("kind", "クラス", [["inv", "OnlineFPSInverse"], ["exp", "OnlineFPSExp"]]), numField("terms", "容量 terms", "0〜64。fps_max_size を超えると length_error。"),
        strsField("a", "append する係数 a[0], a[1], …", "0〜20 個の int。"), MOD],
      stageNote: "a[t] を 1 個受け取るたびに、その時点で決まる出力の t 次の係数を返す（中の積は Relaxed 畳み込み）",
      resultLabels: {values: "append の戻り値", error: "例外"},
      examples: [
        {name: "C++ の使用例（OnlineFPSExp(4) に 0, 1, 0, 0）", input: {kind: "exp", terms: 4, a: S([0, 1, 0, 0]), mod: "998244353"}},
        {name: "1/(1 − x − x²)（Fibonacci）", input: {kind: "inv", terms: 8, a: S([1, -1, -1, 0, 0, 0, 0, 0]), mod: "998244353"}},
        {name: "容量を使い切る（length_error）", input: {kind: "inv", terms: 2, a: S([1, 1, 1]), mod: "998244353"}},
        {name: "exp の定数項が 0 でない（domain_error）", input: {kind: "exp", terms: 4, a: S([1]), mod: "998244353"}},
      ],
      points: ["inv は a·g = 1 から g[s] = −(Σ_{j≥1} a_j·g[s − j])/a_0、exp は g′ = a′·g から s·g[s] = Σ_{j≥1} j·a_j·g[s − j]。どちらも和に g[s] 自身は入らないので、a[s] を受け取った時点で g[s] が決まります。",
        "この和を Relaxed 畳み込み（容量 terms − 1）が「今の時点の値」として返すので、全体で O(N log² N) です。a[s] を後の入力の計算に使うような自己参照の式にも使えます。",
        "コンストラクタで容量が fps_max_size を超えると length_error、exp で容量が法を超えると domain_error。append で容量を使い切ると length_error、inv の a_0 = 0 と exp の a_0 ≠ 0 は domain_error です。"],
      omissions: ["係数は 20 個まで、容量は 64 までにしています。Relaxed 畳み込みのブロックの組み方は図にせず、各時点の和を直接求めます（畳み込みのページの Relaxed 畳み込みで追えます）。"],
    }),
    variant(SM, "sharp_p_subset_sum", G_COMPOSE, {
      title: "部分和の数え上げ sharp_p_subset_sum", keywords: "subset sum 部分和 数え上げ #P log exp 1+x^w 調和級数",
      fields: [strsField("weights", "重み w（size_t）", "0〜20 個の 0 以上の整数。"), numField("limit", "上限 limit", "0〜64。法か fps_max_size 以上なら length_error。"), MOD],
      stageNote: "Π (1 + x^w) = exp(Σ_w log(1 + x^w))。重みごとの個数で log をまとめて足し、exp で戻す",
      resultLabels: {values: "和が s の部分集合の個数（s = 0〜limit）"},
      examples: [
        {name: "C++ の使用例（重み 0, 1, 2, 2、limit = 5）", input: {weights: S([0, 1, 2, 2]), limit: 5, mod: "998244353"}},
        {name: "重み 1〜6", input: {weights: S([1, 2, 3, 4, 5, 6]), limit: 21, mod: "998244353"}},
        {name: "limit を超える重みは使えない", input: {weights: ["3", "100", "18446744073709551615"], limit: 6, mod: "97"}},
      ],
      points: ["log(1 + x^s) = Σ_k (−1)^(k+1) x^(sk)/k を、重み s の個数倍して足します。重みの種類ごとに limit/s 項なので、全体で O(L log L)（調和級数）です。",
        "その和の exp が Π (1 + x^w) mod x^(limit+1) です。重み 0 は 1 個ごとに答え全体を 2 倍し、limit を超える重みは捨てます。",
        "limit が法以上か fps_max_size 以上なら length_error です。"],
      omissions: ["重みは 20 個まで、limit は 64 までにしています。exp は Newton 法で、" + S_OMIT],
    }),
    variant(SM, "power_projection", G_COMPOSE, {
      title: "Power Projection power_projection（Σ w_i [x^i] g^k）", keywords: "power projection 冪の射影 Bostan Mori 2変数 Kinoshita Li 合成 転置",
      fields: [strsField("weights", "重み w", INTS(12)), strsField("g", "g", INTS(12)), numField("count", "個数 count", "0〜16。"), MOD],
      stageNote: "Σ_k y^k·g(x)^k = 1/(1 − y·g(x)) の分母を Q(x, y)·Q(−x, y) で x について半分にしていき、分子にも同じ段を掛ける",
      resultLabels: {values: "out[k] = Σ_i w[i]·[x^i] g^k"},
      examples: [
        {name: "C++ の使用例（w = 1 2 3 4、g = x + x²、count = 4）", input: {weights: S([1, 2, 3, 4]), g: S([0, 1, 1]), count: 4, mod: "998244353"}},
        {name: "g の定数項が 0 でない（g = 1 + x）", input: {weights: S([0, 0, 1]), g: S([1, 1]), count: 6, mod: "998244353"}},
        {name: "重みが空（0 の列）", input: {weights: [], g: S([0, 1]), count: 3, mod: "17"}},
      ],
      points: ["out[k] = Σ_{i<n} w[i]·[x^i] g(x)^k（n = |w|）を k < count について求めます。fast_composition はこの計算の転置です。",
        "分母 Q(x, y) = 1 − y·g(x) に Q(−x, y) を掛けると x の偶数次だけになるので x² → x と置き換え、x の次数を半分にします（2 変数の Bostan–Mori）。y は count 未満の次数だけ残します。",
        "分子（重みを逆順に並べたもの）にも各段で Q(−x, y) を掛け、目標の次数の偶奇に合う x の係数を残します。最後に y だけの分母の逆数を掛けます。O(N log² N)。",
        "2 変数の積は x の幅 2n − 1 で 1 本の列に詰めて NTT で掛けるので、積の長さはおよそ 6n になります。法 17（容量 16）や 97（容量 32）では n = 3〜6 程度でも length_error です。"],
      omissions: ["重みと g は 12 個まで、count は 16 までです。2 変数の積は C++ と同じく幅 2x − 1 で 1 本の列に詰めますが、" + S_OMIT],
    }),
    variant(SM, "fast_composition", G_COMPOSE, {
      title: "高速合成 fps_compose_fast（Power Projection の転置）", keywords: "fast composition 高速合成 Kinoshita Li 転置原理 power projection O(N log^2 N)",
      fields: [strsField("f", "外側 f", INTS(12)), strsField("g", "内側 g", INTS(12, "g[0] = 0。")), numField("n", "精度 n", "0〜16。"), MOD],
      stageNote: "Power Projection の各段を逆順にたどり、積を中間積に置き換えて f(g(x)) の係数を戻す（転置原理）",
      resultLabels: {values: "f(g(x)) mod x^n"},
      examples: [
        {name: "C++ の使用例（1 + 2y + 3y² に y = x + 2x²、n = 6）", input: {f: S([1, 2, 3]), g: S([0, 1, 2]), n: 6, mod: "998244353"}},
        {name: "1/(1 − y) の先頭に y = x + x²", input: {f: S([1, 1, 1, 1, 1, 1, 1, 1]), g: S([0, 1, 1]), n: 8, mod: "998244353"}},
        {name: "1 + y + y² に y = x + x³（n = 10）", input: {f: S([1, 1, 1]), g: S([0, 1, 0, 1]), n: 10, mod: "998244353"}},
      ],
      points: ["[x^i] f(g(x)) = Σ_k f[k]·[x^i] g^k なので、f(g) mod x^n を求めることは Power Projection（重み → Σ w_i [x^i] g^k）の転置です。転置原理により同じ O(N log² N) で求まります。",
        "Power Projection の段を逆順にたどり、「掛ける」を「中間積を取る」に、「偶奇の係数を残す」を「偶奇の位置へ戻す」に置き換えます。最後に逆順に並べます。",
        "g[0] ≠ 0 なら domain_error（f を無限級数として扱うので定数項が要ります）。f の n 項目以降は使いません。有限の f と任意の g を扱う fps_compose との違いに注意。",
        "Power Projection と同じく 2 変数の積を 1 本に詰めるので、法 17・97 では n = 3〜6 程度でも NTT の容量を超えて length_error です（例は 998244353）。"],
      omissions: ["f・g は 12 個まで、n は 16 までです。中間積も定義どおりの和で求めます。"],
    }),
    variant(SM, "fractional_linear_transform", G_COMPOSE, {
      title: "一次分数変換 fps_fractional_linear_transform（f(x/(1 − cx))）", keywords: "fractional linear transform 一次分数変換 Möbius x/(1-cx) 二項係数 変数変換",
      fields: [strsField("f", "f", INTS(12)), strField("c", "c（long long）", "−2^63〜2^63 − 1。"), numField("n", "精度 n", "0〜16。"), MOD_ANY],
      stageNote: "[x^k](x/(1 − cx))^j = C(k − 1, j − 1)·c^(k − j) の表を 1 行ずつ更新しながら out[k] を足す",
      resultLabels: {values: "f(x/(1 − cx)) mod x^n"},
      examples: [
        {name: "C++ の使用例（1 + 2y + 3y² に y = x/(1 − x)、n = 5）", input: {f: S([1, 2, 3]), c: "1", n: 5, mod: "998244353"}},
        {name: "二項変換（c = −1）", input: {f: S([1, 1, 1, 1, 1, 1]), c: "-1", n: 6, mod: "998244353"}},
        {name: "法 2（体の演算だけ）", input: {f: S([1, 0, 1, 1]), c: "1", n: 8, mod: "2"}},
      ],
      points: ["y = x/(1 − cx) のとき [x^k] y^j = C(k − 1, j − 1)·c^(k − j)（j ≥ 1）。row[j − 1] にこの値を持ち、k を 1 増やすたびに row[j] ← c·row[j] + row[j − 1] で更新します（Pascal の三角形に c を掛けたもの）。",
        "out[k] = Σ_{j=1}^{k} f[j]·row[j − 1]、out[0] = f[0]。割り算を使わないので任意の素数の法で動き、O(n²) です。"],
      omissions: ["f は 12 個まで、n は 16 までです。"],
    }),
    variant(SM, "multivariate_fps", G_NEWTON, {
      title: "多変数 FPS MultivariateFPS（積・逆数・log・exp・累乗）", keywords: "multivariate fps 多変数 冪級数 全次数 Newton inverse log exp power 切り詰め",
      fields: [numsField("shape", "形 shape（各軸の長さ）", "0〜3 個の 1〜8。"), choiceField("op", "操作", [["inverse", "inverse(a)"], ["log", "logarithm(a)"], ["exp", "exponential(a)"], ["multiply", "multiply(a, b)"], ["power", "power(a, exponent)"]]),
        strsField("a", "a（最後の軸が速い順）", "形の積と同じ個数の int。"), strsField("b", "b（multiply だけ）", "形の積と同じ個数の int。"),
        strField("exponent", "指数（power だけ、uint64_t）", "0〜2^64 − 1。"), MOD],
      stageNote: "F[x_0, x_1, …]/(x_0^s_0, x_1^s_1, …) で計算する。逆数・log・exp は全次数（各軸の次数の和）で精度を倍にする Newton 法",
      resultLabels: {values: "結果（最後の軸が速い順）"},
      examples: [
        {name: "C++ の使用例（形 2×2、1/(1 − x − y)）", input: {shape: [2, 2], op: "inverse", a: S([1, -1, -1, 0]), b: [], exponent: "0", mod: "998244353"}},
        {name: "形 3×3 の exp(x + y)", input: {shape: [3, 3], op: "exp", a: S([0, 1, 0, 1, 0, 0, 0, 0, 0]), b: [], exponent: "0", mod: "998244353"}},
        {name: "形 2×3 の積", input: {shape: [2, 3], op: "multiply", a: S([1, 2, 3, 4, 5, 6]), b: S([1, 1, 0, 1, 0, 0]), exponent: "0", mod: "97"}},
      ],
      points: ["各軸 i の次数を s_i 未満に切り詰めた多変数の冪級数を、最後の軸が速い順の 1 本の配列で持ちます。積は多次元の畳み込みを切り詰めたものです。",
        "逆数は g ← g·(2 − a·g) を、全次数（各軸の次数の和）の精度で倍にしながら繰り返します。log は全次数を掛ける微分 E を使って E·log a = (E·a)/a、exp は g ← g·(1 + a − log g) です。",
        "累乗は繰り返し二乗法です。長さが形の積と違う・軸の長さが 0 だと invalid_argument、log の定数項 ≠ 1・exp の定数項 ≠ 0・全次数が法以上だと domain_error、積の体積が NTT の容量を超えると length_error です。"],
      omissions: ["軸は 3 本まで、各 8 まで、要素は 64 個までにしています。多次元の積は C++ では 1 本の列に詰めて NTT で掛けますが、図では添字の和で直接求めます。"],
    }),
    variant(SM, "differential_equation", G_NEWTON, {
      title: "微分方程式 fps_solve_linear_ode / fps_solve_polynomial_ode", keywords: "differential equation ODE 微分方程式 線形 積分因子 Newton y' = G(y)",
      fields: [choiceField("op", "関数", [["polynomial", "fps_solve_polynomial_ode（y′ = Σ c_j(x)·y^j）"], ["linear", "fps_solve_linear_ode（y′ = a·y + b）"]]),
        jsonField("coefficients", "係数 c_j(x)（polynomial だけ）", "0〜4 個の多項式の配列 [[…], […], …]。各 0〜8 個の int。"),
        strsField("a", "a(x)（linear だけ）", INTS(12)), strsField("b", "b(x)（linear だけ）", INTS(12)),
        strField("initial", "初期値 y(0)", "int。"), numField("n", "精度 n", "0〜16。"), MOD],
      stageNote: "線形は積分因子 E = exp(∫a) で y = E·(y(0) + ∫ b/E)。多項式の右辺は Newton 法で線形の方程式に直し、精度を倍にする",
      resultLabels: {values: "y mod x^n"},
      examples: [
        {name: "C++ の使用例（y′ = y²、y(0) = 1、n = 6）", input: {op: "polynomial", coefficients: [[], [], [1]], a: [], b: [], initial: "1", n: 6, mod: "998244353"}},
        {name: "y′ = y、y(0) = 1（exp x）", input: {op: "linear", coefficients: [], a: S([1]), b: [], initial: "1", n: 8, mod: "998244353"}},
        {name: "y′ = 1 + y²（tan x）", input: {op: "polynomial", coefficients: [[1], [], [1]], a: [], b: [], initial: "0", n: 10, mod: "998244353"}},
        {name: "y′ = x·y + 1（線形、mod 97）", input: {op: "linear", coefficients: [], a: S([0, 1]), b: S([1]), initial: "0", n: 8, mod: "97"}},
      ],
      points: ["線形 y′ = a(x)·y + b(x) は、E = exp(∫a) とおくと (y/E)′ = b/E なので y = E·(y(0) + ∫ b/E) です。exp・逆数・積分で O(N log N)。",
        "y′ = G(x, y) = Σ_j c_j(x)·y^j は、今の y で G(y) と ∂G/∂y を求め、誤差 δ を δ′ = (∂G/∂y)·δ + (G(y) − y′)、δ(0) = 0 の線形方程式で解いて y ← y + δ とします。1 回で正しい項の数が 2 倍になります。",
        "n が法を超えると（積分の逆元がないので）domain_error、fps_max_size を超えると length_error です。"],
      omissions: ["係数は 4 個・各 8 項まで、n は 16 までです。" + S_OMIT],
    }),
  ];

  const byId = Object.fromEntries([...CORE_MODES, ...POLY_MODES, ...SERIES_MODES].map(m => [m.id, m]));
  const order = ["polynomial", "calculus", "division", "taylor", "polynomial_prefix_sum",
    "inv", "log", "exp", "pow", "sqrt", "sparse_fps", "online_fps", "compositional_inverse", "differential_equation", "multivariate_fps",
    "bostan", "power_projection", "composition", "fast_composition", "fractional_linear_transform", "sharp_p_subset_sum",
    "multipoint", "interpolation", "subproduct_tree", "partial_fraction", "polynomial_matrix",
    "polynomial_gcd", "polynomial_extended_gcd", "polynomial_mod_pow", "polynomial_resultant", "polynomial_factorization", "polynomial_roots", "composed_polynomial"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "fps", category: "fps", categoryName: "多項式・形式的冪級数", groupId: "math", groupName: "数学", defaultMode: "polynomial", modes});
})();
