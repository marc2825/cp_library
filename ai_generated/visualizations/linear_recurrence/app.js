/* 線形漸化式・母関数（linear_recurrence）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 4 件（行列累乗・Kitamasa・Berlekamp–Massey・Bostan–Mori）は model.js（LinearRecurrenceModel）の場面を共通の枠に載せ、
 * b_16_20・polynomial_extensions から移した 10 件は variants_model.js（LinearRecurrenceVariants）を使う。
 * variants_model.js は C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめている。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, LinearRecurrenceModel, LinearRecurrenceVariants */
(function () {
  "use strict";
  const F = Figures, M = LinearRecurrenceModel, V = typeof LinearRecurrenceVariants === "object" ? LinearRecurrenceVariants : null;
  const docs = name => `../../docs/linear_recurrence/${name}.md`, code = name => `../../linear_recurrence/${name}.hpp`;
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
  const LEGEND = [["now", "この手順で決めた値・注目する所"], ["changed", "前の手順から変わった値"]];
  const list = a => (a.length ? a.map(String).join(" ") : "（空）");

  // ---- 基本の 4 件（model.js の場面を手順にする）-------------------------------------------
  function corePanels(f) {
    const panels = [];
    if (f.matrix && f.matrix.length) panels.push({title: `遷移行列 T^(2^${f.bit})`, grid: f.matrix.map(row => row.map(String)),
      rowLabels: f.matrix.map((_, i) => String(i)), colLabels: f.matrix.map((_, i) => String(i))});
    for (const row of f.rows) panels.push({title: row.name, strip: row.values.map(String), labels: row.values.map((_, i) => String(i)),
      hot: f.active !== undefined && f.active < row.values.length ? [f.active] : [], empty: "空の列"});
    if (f.terms && f.terms.length) panels.push({title: "不一致量 δ の各項", columns: ["j", "C[j]", "観測の添字 i − j", "s[i − j]", "C[j]·s[i − j]"],
      rows: f.terms.map(t => [t.j, t.c, t.index, t.sample, t.value].map(String))});
    return panels;
  }
  function coreState(f) {
    const s = {};
    for (const key of ["bit", "processed", "L", "delta", "k"]) if (f[key] !== undefined && f[key] !== null) s[key] = String(f[key]);
    return s;
  }
  function coreRun(mode) {
    return input => {
      const strs = x => (Array.isArray(x) ? x.join(" ") : String(x === undefined ? "" : x));
      const raw = {mode, a: strs(input.a), b: strs(input.b), n: String(input.n === undefined ? "0" : input.n), modulus: String(input.modulus || "998244353"),
        source: String(input.source || "recurrence"), matrix: String(input.matrix || "").split("/").map(r => r.trim()).filter(Boolean).join("\n")};
      const out = M.run(raw);
      const steps = out.frames.map((f, i) => ({title: f.title, detail: f.formula ? `${f.description}　式：${f.formula}` : f.description, line: f.line, calls: f.calls, op: i ? 0 : -1,
        state: coreState(f), panels: corePanels(f)}));
      const r = out.result.map(String);
      if (mode === "berlekamp") return {steps, answers: {}, result: {recurrence: list(r), value: String(out.target)}};
      if (mode === "matrix" && out.config.source === "custom") return {steps, answers: {}, result: {state: list(r)}};
      if (mode === "kitamasa" && out.weights) return {steps, answers: {}, result: {value: r[0], weights: list(out.weights.map(String))}};
      return {steps, answers: {}, result: {value: r[0]}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id), run: input => V.run(def.model || id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const jsonField = (key, label, hint) => ({key, label, type: "json", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const G_CONST = "定数係数の漸化式の遠い項", G_INFER = "観測から漸化式を推定", G_POLY = "多項式係数の漸化式", G_GF = "母関数";

  const INTS = (n, extra = "") => `0〜${n} 個の int（−2^31〜2^31 − 1）。負の値は法で割った余りに直す。${extra}`;
  const CAP = "fps_max_size（FPS の精度の上限）は NTT の容量の半分で、17 は 8、97 は 16、998244353 は 2^22。";
  const MOD = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353（原始根 3）"], ["97", "97（原始根 5）"], ["17", "17（原始根 3）"]], CAP);
  const MOD_ANY = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"]],
    "体の演算だけを使うので、2〜2·10^9 のどの素数でもよい（図では 7 つから選ぶ）。");
  const N64 = (key, label) => strField(key, label, "0〜2^64 − 1（uint64_t）。");
  const CORE_A = strsField("a", "初期値 a[0], a[1], …", INTS(6, "c と同じ個数にする。"));
  const CORE_B = strsField("b", "係数 c[0], c[1], …（c[0] が直前の項）", INTS(6));
  const CORE_OMIT = "漸化式は 6 次まで、任意の行列は 6×6 まで、観測は 20 項まで、直接の P/Q は各 12 項までにしています。";

  const CORE_MODES = [
    core("matrix", G_CONST, {
      name: "matrix_recurrence", title: "行列累乗 linear_recurrence_matrix / matrix_power_apply", keywords: "matrix power 行列累乗 二分累乗 状態遷移 companion 合成数",
      fields: [choiceField("source", "入力の形", [["recurrence", "初期値と漸化式（linear_recurrence_matrix）"], ["custom", "状態と遷移行列（matrix_power_apply）"]]),
        CORE_A, CORE_B, strField("matrix", "遷移行列（custom だけ。行を / で区切る）", "例：1 3 / 0 1。正方行列で、行数は状態（a）の長さと同じ。"),
        N64("n", "項番号 n（custom では遷移の回数 k）"),
        choiceField("modulus", "法 Mod", [["998244353", "998244353"], ["1000000007", "1000000007"], ["97", "97"], ["17", "17"], ["12", "12（合成数）"], ["2", "2"], ["1", "1"]],
          "加算と乗算だけなので、1〜2·10^9 のどの法でもよい（合成数や 1 も可）。")],
      stageNote: "状態の列ベクトルに T^(2^bit) を掛けるかを、n の bit ごとに決める",
      resultLabels: {value: "a[n]", state: "s(k) = T^k s(0)"},
      examples: [
        {name: "C++ の使用例（Fibonacci、n = 10）", input: {source: "recurrence", a: S([0, 1]), b: S([1, 1]), matrix: "", n: "10", modulus: "998244353"}},
        {name: "C++ の使用例（x ← x + 3 を定数 1 つきの状態で、法 12）", input: {source: "custom", a: S([2, 1]), b: [], matrix: "1 3 / 0 1", n: "5", modulus: "12"}},
        {name: "非対称な係数（3 次、mod 17）", input: {source: "recurrence", a: S([2, 5, 9]), b: S([2, -3, 4]), matrix: "", n: "10", modulus: "17"}},
        {name: "n = 2^64 − 1（mod 17）", input: {source: "recurrence", a: S([0, 1]), b: S([1, 1]), matrix: "", n: "18446744073709551615", modulus: "17"}},
        {name: "n が初期値の範囲内（そのまま返す）", input: {source: "recurrence", a: S([0, 1]), b: S([1, 1]), matrix: "", n: "1", modulus: "998244353"}},
      ],
      points: ["漸化式 a[t] = Σ c[j]·a[t − 1 − j] は、状態 (a[t], a[t − 1], …, a[t − d + 1]) を 1 歩進める d×d 行列 T（1 行目が c、その下は 1 つずれた単位行列）で書けます。",
        "n ≥ d なら、状態を (a[d − 1], …, a[0]) から n − d + 1 歩進め、先頭が a[n] です。n < d なら初期値をそのまま返します。",
        "n の bit ごとに T^(2^bit) を掛けるかを決め、T は 2 乗していきます。O(d³ log n)。加算と乗算しか使わないので、合成数の法や法 1 でも使えます。",
        "matrix_power_apply は一般の正方行列の状態遷移で、行列が正方でない・行数が状態の長さと違うと invalid_argument です。"],
      omissions: [CORE_OMIT, "最後の 2 乗は C++ では省きます（k > 1 のときだけ 2 乗）。図も同じ順で進めます。"],
    }),
    core("kitamasa", G_CONST, {
      name: "kitamasa", title: "Kitamasa 法 kitamasa / kitamasa_coefficients", keywords: "kitamasa 北正 特性多項式 剰余 X^n mod 重み 初期項",
      fields: [CORE_A, CORE_B, N64("n", "項番号 n"),
        choiceField("modulus", "法 Mod", [["998244353", "998244353"], ["1000000007", "1000000007"], ["97", "97"], ["17", "17"], ["12", "12（合成数）"], ["2", "2"], ["1", "1"]],
          "加算と乗算だけなので、1〜2·10^9 のどの法でもよい。")],
      stageNote: "X^n を特性多項式 F(X) で割った余り r(X) を二分累乗で作る。r の係数が初期項 a[0..d) への重み",
      resultLabels: {value: "a[n]", weights: "重み w（a[0] から。kitamasa_coefficients）"},
      examples: [
        {name: "C++ の使用例（Fibonacci、n = 10）", input: {a: S([0, 1]), b: S([1, 1]), n: "10", modulus: "998244353"}},
        {name: "C++ の使用例の重み（mod 17）", input: {a: S([0, 1]), b: S([1, 1]), n: "10", modulus: "17"}},
        {name: "合成数の法 12", input: {a: S([0, 1]), b: S([1, 1]), n: "10", modulus: "12"}},
        {name: "非対称な係数（3 次、mod 17）", input: {a: S([2, 5, 9]), b: S([2, -3, 4]), n: "10", modulus: "17"}},
        {name: "n = 2^64 − 1（mod 17）", input: {a: S([0, 1]), b: S([1, 1]), n: "18446744073709551615", modulus: "17"}},
      ],
      points: ["F(X) = X^d − c[0]X^(d−1) − … − c[d−1] とすると、a[n] = Σ w[i]·a[i] の重み w は X^n mod F(X) の係数です（X^d を c で書き直すことが、漸化式で 1 項戻すことに当たります）。",
        "積を作ってから上の次数から X^d ≡ c[0]X^(d−1) + … + c[d−1] で消していき、d 項に戻します（combine）。二分累乗で O(d² log n)。",
        "c の並び（c[0] が直前の項）と、重みの並び（a[0] から）が逆向きなので注意します。",
        "加算と乗算だけなので合成数の法や法 1 でも使えます。initial と c の長さが違う・空だと invalid_argument です。"],
      omissions: [CORE_OMIT, "擬似コードの X は「1 つ先の項」を表す重みです。r と b は初期項に掛ける重みの列（X^k を特性多項式で割った余り）で、a[n] = Σ r[i]·a[i] です。"],
    }),
    core("berlekamp", G_INFER, {
      name: "berlekamp_massey", title: "Berlekamp–Massey berlekamp_massey / linear_recurrence_from_prefix", keywords: "berlekamp massey BM 推定 最短 接続多項式 不一致 discrepancy",
      fields: [strsField("a", "観測 s[0], s[1], …", INTS(20)), N64("n", "延長する項番号 n（linear_recurrence_from_prefix）"),
        choiceField("modulus", "法 Mod（素数）", [["998244353", "998244353"], ["1000000007", "1000000007"], ["97", "97"], ["17", "17"], ["2", "2"]],
          "逆元を使うので素数の法が要る（合成数は reeds_sloane を使う）。")],
      stageNote: "観測を 1 つずつ読み、今の接続多項式 C で説明できなければ、前に失敗したときの式をずらして引いて直す",
      resultLabels: {recurrence: "最短の漸化式 c（直前の項から）", value: "その式で延ばした a[n]"},
      examples: [
        {name: "C++ の使用例（Fibonacci の 8 項、n = 10）", input: {a: S([0, 1, 1, 2, 3, 5, 8, 13]), n: "10", modulus: "998244353"}},
        {name: "遅い最初の非 0 項（0 0 1）", input: {a: S([0, 0, 1]), n: "10", modulus: "17"}},
        {name: "係数の末尾 0（1 0 0 0）", input: {a: S([1, 0, 0, 0]), n: "10", modulus: "17"}},
        {name: "空の観測（零列）", input: {a: [], n: "10", modulus: "17"}},
        {name: "法 2", input: {a: S([1, 0, 1, 1, 1, 0, 0, 1, 0, 1]), n: "20", modulus: "2"}},
      ],
      points: ["s[t] = Σ c[j]·s[t − 1 − j]（t ≥ L）を満たす最短の長さ L の c を返します。C(x) = 1 − Σ c[j]x^(j+1) を接続多項式として持ちます。",
        "観測 i の不一致量 δ = s[i] + Σ_{j=1..L} C[j]·s[i − j] が 0 でなければ、前回失敗したときの式 B を i − (前の失敗) だけずらし δ/δ_last 倍して引きます。2L ≤ i なら L ← i + 1 − L に伸ばします。",
        "長さ L の末尾 0（例：1 0 0 0 の c = [0]）も漸化式の一部なので残します。空・すべて 0 なら空です。",
        "得られるのは観測を説明する最短の式です。真の数列が d 次以下の漸化式に従うと分かっていれば、先頭 2d 項で将来も決まります。延長（linear_recurrence_from_prefix）は Kitamasa で、n が観測の範囲内なら観測値を返します。"],
      omissions: [CORE_OMIT, "擬似コードの C は接続多項式（C[0] = 1）、B は最後に次数を増やした時の C、b はその時の不一致量、m はそこからの距離です。図の「計算の完了」は、求めた漸化式で n 番目の項を Kitamasa 法で出す手順で、擬似コードの外です。"],
    }),
    core("bostan", G_CONST, {
      name: "bostan_mori", title: "Bostan–Mori bostan_mori / linear_recurrence_nth", keywords: "bostan mori 有理母関数 P/Q 偶奇 第n項 遠い係数 NTT",
      fields: [choiceField("source", "入力の形", [["recurrence", "初期値と漸化式（linear_recurrence_nth）"], ["rational", "分子 P と分母 Q（bostan_mori）"]]),
        strsField("a", "初期値 a[0], …（rational では分子 P）", INTS(12)), strsField("b", "係数 c[0], …（rational では分母 Q）", INTS(12)),
        N64("n", "項番号 n（[x^n] P/Q）"), choiceField("modulus", "法 Mod", [["998244353", "998244353（原始根 3）"], ["97", "97（原始根 5）"], ["17", "17（原始根 3）"]], CAP)],
      stageNote: "P(x)Q(−x) / Q(x)Q(−x) の分母は偶数次だけ。n の偶奇で分子の偶数次か奇数次を選び、n を半分にする",
      resultLabels: {value: "[x^n] P/Q"},
      examples: [
        {name: "C++ の使用例（x/(1 − x − x²)、n = 10）", input: {source: "rational", a: S([0, 1]), b: S([1, -1, -1]), n: "10", modulus: "998244353"}},
        {name: "C++ の使用例（Fibonacci の漸化式から）", input: {source: "recurrence", a: S([0, 1]), b: S([1, 1]), n: "10", modulus: "998244353"}},
        {name: "分子の次数が大きい P/Q（mod 17）", input: {source: "rational", a: S([1, 2, 3, 4]), b: S([2]), n: "3", modulus: "17"}},
        {name: "n = 2^64 − 1（mod 17）", input: {source: "recurrence", a: S([0, 1]), b: S([1, 1]), n: "18446744073709551615", modulus: "17"}},
      ],
      points: ["漸化式からは Q = 1 − c[0]x − … − c[d−1]x^d、P = (初期値·Q) mod x^d として A = P/Q にします（Q·A の d 次以上は漸化式で 0）。",
        "Q(x)Q(−x) は偶数次だけなので V(x²) と書けます。P(x)Q(−x) の偶数次（n が偶数）か奇数次（n が奇数）を U(x²) とすると [x^n] P/Q = [x^⌊n/2⌋] U/V。積は NTT で O(M(d) log n) です。",
        "Q(0) = 0（Q が空も含む）は domain_error、P・Q の有効長が fps_max_size を超える・漸化式の次数が fps_max_size 以上だと length_error です。deg P ≥ deg Q でも構いません。"],
      omissions: [CORE_OMIT, "積は図では定義どおりの和で求めます（C++ は NTT。法 17・97・998244353 の容量の検査は同じ）。"],
    }),
  ];

  // ---- 移した 10 件（variants_model.js）--------------------------------------------------------
  const V_OMIT = "積・逆数・log・exp は図では定義どおりの和と係数の漸化式で求めます（C++ は NTT と Newton 法。値と容量の検査は同じ）。";
  const VARIANT_MODES = [
    variant("recurrence_slice", G_CONST, {
      title: "連続する項 linear_recurrence_slice", keywords: "recurrence slice 連続 大量 項 Kitamasa 有理式 展開 a[start..start+count)",
      fields: [strsField("initial", "初期値 a[0], …", INTS(6)), strsField("coefficients", "係数 c[0], …（c[0] が直前の項）", INTS(6)),
        N64("start", "最初の添字 start"), numField("count", "項数 count", "0〜16。"), MOD],
      stageNote: "Kitamasa で a[start] への重みを 1 回だけ求め、重みをずらして d 項、残りは P/Q の展開で並べる",
      resultLabels: {values: "a[start], …, a[start + count − 1]"},
      examples: [
        {name: "C++ の使用例（Fibonacci の a[10..16)）", input: {initial: S([0, 1]), coefficients: S([1, 1]), start: "10", count: 6, mod: "998244353"}},
        {name: "count ≤ d（重みをずらすだけ）", input: {initial: S([1, 2, 3]), coefficients: S([1, 0, 1]), start: "100", count: 3, mod: "97"}},
        {name: "uint64 の最後の 4 項", input: {initial: S([0, 1]), coefficients: S([1, 1]), start: "18446744073709551612", count: 4, mod: "998244353"}},
        {name: "1 次の漸化式（2 の冪）", input: {initial: S([1]), coefficients: S([2]), start: "60", count: 8, mod: "998244353"}},
      ],
      points: ["kitamasa_coefficients(c, start) で a[start] = Σ w[i]·a[i] の重みを求めます（O(d² log start)）。",
        "重みに X を掛けて X^d を c で書き直すと次の項の重みになるので、先頭 min(d, count) 項はそれで求めます。",
        "a[start + k] も同じ漸化式に従うので、その母関数は P/Q（Q = 1 − Σ c[j]x^(j+1)、P = 先頭 d 項·Q mod x^d）。fps_inv(Q, count) を掛けて残りを並べます。c の末尾が 0 でも使えます。",
        "initial と c の長さが違う・空だと invalid_argument、start + count − 1 が uint64 を超える・max(count, d + 1) が fps_max_size を超えると length_error です。count = 0 ならこれらの検査より先に空を返します。"],
      omissions: ["初期値と係数は 6 個まで、count は 16 までにしています。" + V_OMIT],
    }),
    variant("infer_nth", G_INFER, {
      title: "漸化式の推定と第 N 項 linear_recurrence_from_prefix", keywords: "infer nth 推定 第N項 berlekamp massey kitamasa 観測 延長",
      fields: [strsField("samples", "観測 s[0], s[1], …", INTS(16)), N64("n", "項番号 n"), MOD_ANY],
      stageNote: "Berlekamp–Massey で最短の漸化式を推定し、Kitamasa の重みで第 n 項まで跳ぶ",
      resultLabels: {recurrence: "推定した漸化式 c（直前の項から）", value: "a[n]"},
      examples: [
        {name: "C++ の使用例（Fibonacci の 8 項から第 20 項）", input: {samples: S([0, 1, 1, 2, 3, 5, 8, 13]), n: "20", mod: "998244353"}},
        {name: "等比数列（1 2 4 8 から第 30 項）", input: {samples: S([1, 2, 4, 8]), n: "30", mod: "998244353"}},
        {name: "n が観測の範囲内（推定しない）", input: {samples: S([3, 1, 4, 1, 5]), n: "2", mod: "97"}},
        {name: "観測がすべて 0", input: {samples: S([0, 0, 0]), n: "100", mod: "17"}},
        {name: "法 2 で uint64 の最大値", input: {samples: S([1, 0, 0, 1, 0, 1, 1, 1, 0, 0]), n: "18446744073709551615", mod: "2"}},
      ],
      points: ["n が観測の範囲内なら、推定をせずに s[n] を返します。",
        "それ以外は berlekamp_massey(samples) の最短の c を使い、先頭 |c| 項を初期値にして kitamasa で a[n] を求めます。c が空（観測が空かすべて 0）なら 0 です。",
        "推定は「観測を説明する最短の式」です。真の数列が d 次以下の漸化式に従うと分かっているときだけ、先頭 2d 項から将来が正しく決まります。",
        "素数の法が要ります（合成数の法は static_assert でコンパイルエラー。合成数なら reeds_sloane）。"],
      omissions: ["観測は 16 個までにしています。"],
    }),
    variant("reeds_sloane", G_INFER, {
      title: "Reeds–Sloane（合成数の法）reeds_sloane", keywords: "reeds sloane 合成数 素数冪 最短 漸化式 推定 中国剰余定理 CRT 付値",
      fields: [strsField("samples", "観測 s[0], s[1], …", INTS(12)), strField("modulus", "法 modulus（実行時の int）", "1〜2·10^9。合成数でもよい。")],
      stageNote: "法を素数冪に分け、それぞれで不一致量を p の冪と単元に分けながら組 (a, b) を直し、CRT でまとめる",
      resultLabels: {recurrence: "最短の漸化式 c（直前の項から）"},
      examples: [
        {name: "C++ の使用例（Fibonacci mod 9）", input: {samples: S([1, 1, 2, 3, 5, 8, 4, 3]), modulus: "9"}},
        {name: "法 12（4 と 3 に分ける）", input: {samples: S([1, 2, 5, 0, 7, 2, 1, 4, 9]), modulus: "12"}},
        {name: "単元でない不一致（2 の冪、法 8）", input: {samples: S([2, 4, 0, 6, 2, 4]), modulus: "8"}},
        {name: "素数の法（BM と同じ長さ）", input: {samples: S([0, 1, 1, 2, 3, 5, 8, 13]), modulus: "97"}},
        {name: "法 1（空を返す）", input: {samples: S([1, 2, 3]), modulus: "1"}},
      ],
      points: ["合成数の法では割り算ができないので BM はそのまま使えません。法を素数冪 p^e に分け、それぞれで最短の式を求めてから中国剰余定理でまとめます。長さは各成分の最大です。",
        "素数冪では、p^h·a(x)·s(x) ≡ b(x)（h = 0..e − 1）の組を並べて持ちます。不一致量を p^v·u（u は単元）に分け、付値の合う過去の組を u/u′·p^(v−v′) 倍してずらして引けば、割れない数で割らずに直せます。",
        "法が 1 か観測が空なら空、法が 1〜2·10^9 の外なら invalid_argument です。時間は O(N² Σe + √modulus)。"],
      omissions: ["観測は 12 個までにしています。表は各素数冪で h = 0 の組 (a(x), b(x)) だけを示します。"],
    }),
    variant("p_recursive", G_POLY, {
      title: "P-recursive 数列 p_recursive_prefix", keywords: "p-recursive 多項式係数 漸化式 階乗 カタラン Motzkin holonomic 先頭",
      fields: [strsField("initial", "初期値 a[0..r)", INTS(6)), jsonField("p", "係数の多項式 p[0], …, p[r]", "[[…], …, […]]。r + 1 個（2〜7 個）、各 0〜6 個の int（定数項から）。"),
        numField("count", "項数 count", "0〜40。"), MOD_ANY],
      stageNote: "Σ_j p[j](t)·a[t + j] = 0 から a[t + r] = −Σ_{j<r} p[j](t)·a[t + j] / p[r](t) を順に求める",
      resultLabels: {values: "a[0], …, a[count − 1]"},
      examples: [
        {name: "C++ の使用例（階乗：a[t+1] = (t + 1)·a[t]）", input: {initial: S([1]), p: [[-1, -1], [1]], count: 6, mod: "998244353"}},
        {name: "Catalan 数：(t + 2)·C[t+1] = (4t + 2)·C[t]", input: {initial: S([1]), p: [[-2, -4], [2, 1]], count: 12, mod: "998244353"}},
        {name: "Motzkin 数：(t + 4)·M[t+2] = (2t + 5)·M[t+1] + (3t + 3)·M[t]", input: {initial: S([1, 1]), p: [[-3, -3], [-5, -2], [4, 1]], count: 12, mod: "998244353"}},
        {name: "mod 7 で添字が法を超える", input: {initial: S([1]), p: [[-1], [1, 1]], count: 7, mod: "7"}},
      ],
      points: ["p[j](t) は t の多項式（定数項から）。t を法で割った余りで代入し、a[t + r] を割り出します。O(count·Σ deg p[j])。",
        "p の個数は 2 以上で initial の個数 + 1 にします（違えば invalid_argument）。count ≤ r なら初期値の先頭 count 項を返します。",
        "作る途中で p[r](t) = 0 になると割れないので domain_error です（法より大きい添字では t mod p で 0 になりうる）。素数の法が要ります（static_assert）。"],
      omissions: ["初期値は 6 個・多項式は 7 個（各 6 項）まで、count は 40 までにしています。"],
    }),
    variant("holonomic", G_POLY, {
      title: "Holonomic 数列 infer_holonomic / holonomic_nth", keywords: "holonomic P-recursive 推定 大きな添字 多項式行列 零空間 Gauss-Jordan 階乗",
      fields: [choiceField("operation", "関数", [["nth", "holonomic_nth（大きな添字）"], ["infer", "infer_holonomic（観測から推定）"]]),
        strsField("initial", "初期値（nth）", INTS(4)), jsonField("p", "係数の多項式 p[0], …, p[r]（nth）", "r + 1 個、各 0〜6 個の int。"),
        strField("index", "添字 index（nth）", "0〜5000（図の上限。C++ は uint64）。"), numField("budget", "budget（nth）", "0〜65536。既定 65536。"),
        strsField("samples", "観測（infer）", INTS(24)), numField("order", "order（infer）", "0〜4。"), numField("degree", "degree（infer）", "0〜4。"),
        choiceField("mod", "法 Mod", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7（infer だけ）"], ["5", "5（infer だけ）"], ["3", "3（infer だけ）"], ["2", "2（infer だけ）"]],
          "nth は NTT を使うので 17・97・998244353。infer は任意の素数。")],
      stageNote: "nth：M(t)·v_t = p[r](t)·v_{t+1} の行列 M を掛け合わせる。infer：p の係数を未知数とする連立方程式の零空間",
      resultLabels: {value: "a[index]", relation: "推定した関係式"},
      examples: [
        {name: "C++ の使用例（10! = holonomic_nth の階乗）", input: {operation: "nth", initial: S([1]), p: [[-1, -1], [1]], index: "10", budget: 65536, samples: [], order: 1, degree: 1, mod: "998244353"}},
        {name: "階乗の観測から関係式を推定", input: {operation: "infer", initial: [], p: [], index: "0", budget: 65536, samples: S([1, 1, 2, 6, 24, 120, 720, 5040]), order: 1, degree: 1, mod: "998244353"}},
        {name: "Catalan 数の第 1000 項", input: {operation: "nth", initial: S([1]), p: [[-2, -4], [2, 1]], index: "1000", budget: 65536, samples: [], order: 1, degree: 1, mod: "998244353"}},
        {name: "Fibonacci から定数係数の式を推定", input: {operation: "infer", initial: [], p: [], index: "0", budget: 65536, samples: S([0, 1, 1, 2, 3, 5, 8, 13, 21]), order: 2, degree: 0, mod: "97"}},
        {name: "関係式が見つからない（nullopt）", input: {operation: "infer", initial: [], p: [], index: "0", budget: 65536, samples: S([3, 1, 4, 1, 5, 9, 2, 6]), order: 1, degree: 1, mod: "97"}},
      ],
      points: ["infer：行 t が Σ_j Σ_k p[j][k]·t^k·s[t + j] = 0 の行列を作り、Gauss–Jordan の零空間の基底のうち p[order] が 0 でない最初のものを返します。なければ nullopt です。order = 0・観測が order 未満・式の数（観測 − order）が未知数 − 1 より少ないと invalid_argument です。",
        "推定は有限の観測に合う候補で、数列全体で成り立つ証明ではありません。",
        "nth：v_t = (a[t], …, a[t + r − 1]) とすると p[r](t)·v_{t+1} = M(t)·v_t。M(count − 1)…M(0) と Π p[r](t) を polynomial_matrix_prefix_product（block 個ずつ多項式行列として掛け、多点評価）で求めます。積が 0 なら domain_error です。",
        "block = ⌊√(count/次数)⌋ について、block·次数 が budget/… や法・fps_max_size の範囲を超える、ブロック数が budget を超える・fps_max_size 以上だと length_error です（法 17・97 では大きな添字で起きます）。"],
      omissions: ["nth の添字は 5000 までにしています。図では M(t) を 1 つずつ評価して掛けます（C++ は block 個ずつの多項式行列と多点評価。値と容量・予算の検査は同じ）。"],
    }),
    variant("rational_generating_function", G_GF, {
      title: "有理母関数 RationalGeneratingFunction", keywords: "rational generating function 有理母関数 P/Q 約分 gcd 和 積 係数 bostan mori",
      fields: [choiceField("operation", "操作", [["coefficient", "coefficient(index)（Bostan–Mori）"], ["prefix", "prefix(count)"], ["add", "f + g"], ["multiply", "f·g"]]),
        strsField("p", "f の分子 P", INTS(8)), strsField("q", "f の分母 Q", INTS(8, "Q(0) ≠ 0。")), N64("index", "添字 index（coefficient）"),
        numField("count", "項数 count（prefix）", "0〜16。"), strsField("p2", "g の分子（add・multiply）", INTS(8)), strsField("q2", "g の分母（add・multiply）", INTS(8)), MOD],
      stageNote: "コンストラクタで gcd(P, Q) で約分し、分母の定数項を 1 にそろえる。和・積も同じ正規化をする",
      resultLabels: {numerator: "f の numerator()", denominator: "f の denominator()", value: "結果"},
      examples: [
        {name: "C++ の使用例（1/(1 − x − x²) の x^6）", input: {operation: "coefficient", p: S([1]), q: S([1, -1, -1]), index: "6", count: 0, p2: [], q2: [], mod: "998244353"}},
        {name: "約分（(1 − x²)/(1 − x) = 1 + x）", input: {operation: "prefix", p: S([1, 0, -1]), q: S([1, -1]), index: "0", count: 5, p2: [], q2: [], mod: "998244353"}},
        {name: "和 1/(1 − x) + 1/(1 + x)", input: {operation: "add", p: S([1]), q: S([1, -1]), index: "0", count: 0, p2: S([1]), q2: S([1, 1]), mod: "998244353"}},
        {name: "積と分母の定数項の正規化（mod 17）", input: {operation: "multiply", p: S([2]), q: S([2, -1]), index: "0", count: 0, p2: S([1, 1]), q2: S([3]), mod: "17"}},
      ],
      points: ["コンストラクタは P・Q の末尾 0 を除き、Q(0) = 0（Q が空も含む）なら domain_error。gcd(P, Q) で割ってから、分母の定数項が 1 になるように両方を定数倍します。",
        "coefficient(index) は bostan_mori で uint64 の添字、prefix(count) は 1/Q を Newton 法で求めて P を掛けます。",
        "f + g は P_f·Q_g + P_g·Q_f と Q_f·Q_g、f·g は P_f·P_g と Q_f·Q_g を作り、同じ正規化をします。長さが fps_max_size を超えると length_error です。"],
      omissions: ["分子・分母は 8 項まで、count は 16 までにしています。gcd は互除法で求めます。" + V_OMIT],
    }),
    variant("coefficient_extraction", G_GF, {
      title: "係数抽出 generating_function_coefficients / product_coefficient", keywords: "coefficient extraction 係数抽出 P/Q 先頭 積 係数 二分木 product",
      fields: [choiceField("operation", "関数", [["coefficients", "generating_function_coefficients(P, Q, n)"], ["product", "product_coefficient(factors, degree)"]]),
        strsField("p", "分子 P（coefficients）", INTS(12)), strsField("q", "分母 Q（coefficients）", INTS(12)), numField("n", "項数 n（coefficients）", "0〜16。"),
        jsonField("factors", "因子（product）", "0〜6 個の多項式 [[…], …]。各 0〜8 個の int。"), numField("degree", "次数 degree（product）", "0〜16。"), MOD],
      stageNote: "P/Q mod x^n は 1/Q を掛ける。多項式の積の 1 係数は、隣どうしを掛けて degree + 1 項に切る二分木で求める",
      resultLabels: {values: "P/Q の先頭 n 項", value: "積の [x^degree]"},
      examples: [
        {name: "C++ の使用例（(1 + x)^3 の x^2）", input: {operation: "product", p: [], q: [], n: 0, factors: [[1, 1], [1, 1], [1, 1]], degree: 2, mod: "998244353"}},
        {name: "1/(1 − x − x²) の先頭 10 項", input: {operation: "coefficients", p: S([1]), q: S([1, -1, -1]), n: 10, factors: [], degree: 0, mod: "998244353"}},
        {name: "硬貨 1・2・5 で 10 を払う方法の数", input: {operation: "product", p: [], q: [], n: 0,
          factors: [[1, 1, 1, 1, 1, 1, 1, 1], [1, 0, 1, 0, 1, 0, 1, 0], [1, 0, 0, 0, 0, 1, 0, 0], [1, 0, 0, 0, 0, 0, 0, 0]], degree: 10, mod: "998244353"}},
        {name: "n = 0（分母を調べずに空）", input: {operation: "coefficients", p: S([1]), q: S([0, 1]), n: 0, factors: [], degree: 0, mod: "17"}},
      ],
      points: ["generating_function_coefficients(P, Q, n) は fps_inv(Q, n) と P の積の先頭 n 項です。n = 0 は分母を調べずに空、Q(0) = 0 は domain_error、n が fps_max_size を超えると length_error です。",
        "product_coefficient は各因子を先頭 degree + 1 項に切り、隣どうしを掛けて degree + 1 項に切ることを 1 つになるまで繰り返します。因子がなければ空の積 1 です。",
        "degree が fps_max_size 以上なら length_error です。"],
      omissions: ["P・Q は 12 項まで、因子は 6 個（各 8 項）まで、n と degree は 16 までにしています。" + V_OMIT],
    }),
    variant("polynomial_geometric_sum", G_GF, {
      title: "多項式重みの等比和 polynomial_geometric_sum", keywords: "polynomial geometric sum 等比 和 多項式 重み Σ k^d r^k bostan mori uint64",
      fields: [strsField("polynomial", "多項式 P（定数項から）", INTS(8)), strField("ratio", "公比 r（int）", "−2^31〜2^31 − 1。"), N64("count", "項数 count"), MOD],
      stageNote: "s_k = P(k)·r^k の母関数は N(x)/(1 − rx)^(d+1)。さらに (1 − x) で割った x^(count−1) の係数が和",
      resultLabels: {value: "Σ_{k<count} P(k)·r^k"},
      examples: [
        {name: "C++ の使用例（Σ k·2^k、count = 4）", input: {polynomial: S([0, 1]), ratio: "2", count: "4", mod: "998244353"}},
        {name: "r = 1 で Σ k²（k < 100）", input: {polynomial: S([0, 0, 1]), ratio: "1", count: "100", mod: "998244353"}},
        {name: "count = 2^64 − 1", input: {polynomial: S([1, 1]), ratio: "3", count: "18446744073709551615", mod: "998244353"}},
        {name: "r = 0（P(0) だけ）", input: {polynomial: S([5, 1]), ratio: "0", count: "10", mod: "97"}},
      ],
      points: ["d = deg P とすると、s_k = P(k)·r^k は (1 − rx)^(d+1) で消える数列なので、その母関数は N(x)/(1 − rx)^(d+1)（N は s の先頭 d + 1 項との積を x^(d+1) で切ったもの）です。",
        "累積和は (1 − x) で割ることなので、x^(count−1) の係数を Bostan–Mori で求めます。count は uint64 全域です。",
        "count = 0 か P が零多項式なら 0。P の長さが fps_max_size − 1 以上（分母が fps_max_size に収まらない）なら length_error です。"],
      omissions: ["P は 8 項までにしています。" + V_OMIT],
    }),
    variant("egf", G_GF, {
      title: "指数型母関数 egf_multiply / egf_inv / egf_log / egf_exp", keywords: "egf exponential generating function 指数型母関数 ラベル 二項係数 Bell 階乗",
      fields: [choiceField("operation", "関数", [["multiply", "egf_multiply"], ["inv", "egf_inv"], ["log", "egf_log"], ["exp", "egf_exp"], ["to_ordinary", "egf_to_ordinary（÷k!）"], ["from_ordinary", "egf_from_ordinary（×k!）"]]),
        strsField("a", "a（EGF の配列：a[k] は大きさ k の数）", INTS(20)), strsField("b", "b（multiply だけ）", INTS(20)), numField("n", "精度 n（変換以外）", "0〜16。"),
        choiceField("mod", "法 Mod", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7（変換だけ）"], ["5", "5（変換だけ）"], ["3", "3（変換だけ）"], ["2", "2（変換だけ）"]],
          "積・inv・log・exp は NTT を使うので 17・97・998244353。変換は任意の素数。")],
      stageNote: "a[k]/k! に直して FPS として計算し、k! を掛けて戻す",
      resultLabels: {values: "結果（EGF の配列）"},
      examples: [
        {name: "C++ の使用例（e^x·e^x = e^(2x)、n = 5）", input: {operation: "multiply", a: S([1, 1, 1, 1, 1]), b: S([1, 1, 1, 1, 1]), n: 5, mod: "998244353"}},
        {name: "Bell 数 = exp(e^x − 1)", input: {operation: "exp", a: S([0, 1, 1, 1, 1, 1, 1, 1]), b: [], n: 8, mod: "998244353"}},
        {name: "順序つき分割 1/(2 − e^x)", input: {operation: "inv", a: S([1, -1, -1, -1, -1, -1, -1]), b: [], n: 7, mod: "998244353"}},
        {name: "連結なグラフ = log（全グラフ）", input: {operation: "log", a: S([1, 1, 2, 8, 64, 1024]), b: [], n: 6, mod: "998244353"}},
        {name: "k! で割る（mod 7 で 7 項）", input: {operation: "to_ordinary", a: S([1, 1, 1, 1, 1, 1, 1]), b: [], n: 0, mod: "7"}},
      ],
      points: ["EGF の配列 a は Σ a[k]·x^k/k! を表します。a[k] をラベルつきの大きさ k の構造の数と読むと、積は「ラベルを 2 組に分けて両方を作る」数 Σ C(k, i)·a[i]·b[k − i] です。",
        "積・inv・log・exp は a[k]/k! に直して fps_* を呼び、k! を掛けて戻します。log は連結なものを取り出し、exp は連結なものの集まりを作ります。",
        "精度 n が fps_max_size を超えると length_error、法を超えると（n! の逆元がないので）domain_error。inv は a[0] ≠ 0、log は a[0] = 1、exp は a[0] = 0 が要ります（違えば domain_error）。変換は長さが法を超えると domain_error です。"],
      omissions: ["配列は 20 個まで、n は 16 までにしています。" + V_OMIT],
    }),
    variant("combinatorial_composition", G_GF, {
      name: "combinatorial_composition", model: "labelled", title: "SET・SEQ・CYC labelled_generating_function_compose",
      keywords: "labelled construction SET SEQ CYC ラベルつき 構成 exp 1/(1-f) log 置換 巡回 集合",
      fields: [choiceField("operation", "構成", [["set", "SET（exp f）"], ["sequence", "SEQ（1/(1 − f)）"], ["cycle", "CYC（−log(1 − f)）"]]),
        strsField("f", "f（成分の EGF を x^k の係数で）", INTS(12, "f[0] = 0。")), numField("n", "精度 n", "0〜16。"), MOD],
      stageNote: "成分の EGF f から、集まり exp(f)・列 1/(1 − f)・巡回列 −log(1 − f) を作る",
      resultLabels: {values: "x^k の係数（×k! で構造の数）"},
      examples: [
        {name: "C++ の使用例（SEQ(x)：順列）", input: {operation: "sequence", f: S([0, 1]), n: 5, mod: "998244353"}},
        {name: "CYC(x)：巡回置換（(k − 1)!/k! = 1/k）", input: {operation: "cycle", f: S([0, 1]), n: 6, mod: "998244353"}},
        {name: "SET(e^x − 1)：集合の分割（Bell 数）", input: {operation: "set", f: ["0", "1", "499122177", "166374059", "291154603", "856826403", "641926577", "376916469"], n: 8, mod: "998244353"}},
        {name: "SET(x + x²/2)：対合（involution）", input: {operation: "set", f: S([0, 1, 499122177]), n: 8, mod: "998244353"}},
      ],
      points: ["f はラベルつきの成分の EGF を、すでに k! で割った x^k の係数で持ちます。成分は空でない（f[0] = 0）必要があり、違えば domain_error です（n = 0 でも先に調べます）。",
        "SET(f) = exp(f)、SEQ(f) = 1/(1 − f)、CYC(f) = −log(1 − f)。結果の x^k の係数に k! を掛けると、大きさ k の構造の数です。",
        "n が fps_max_size を超えると length_error です（f の先頭 n 項を取り出す前に調べます）。"],
      omissions: ["f は 12 項まで、n は 16 までにしています。" + V_OMIT],
    }),
  ];

  const byId = Object.fromEntries([...CORE_MODES, ...(V ? VARIANT_MODES : [])].map(m => [m.id, m]));
  const order = ["matrix", "kitamasa", "bostan", "recurrence_slice", "berlekamp", "infer_nth", "reeds_sloane", "p_recursive", "holonomic",
    "rational_generating_function", "coefficient_extraction", "polynomial_geometric_sum", "egf", "combinatorial_composition"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "linear_recurrence", category: "linear_recurrence", categoryName: "線形漸化式・母関数", groupId: "math", groupName: "数学", defaultMode: "matrix", modes});
})();
