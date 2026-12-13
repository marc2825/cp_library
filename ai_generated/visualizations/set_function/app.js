/* 集合関数（set_function）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 7 件（Submask・Supermask の列挙、SOS DP、部分集合・上位集合のゼータ・メビウス変換）は model.js（SetFunctionModel）の場面を
 * 共通の枠に載せ、b_16_20・polynomial_extensions・transform_a・advanced から移した 9 件は variants_model.js（SetFunctionVariants）を使う。
 * variants_model.js は C++ ドライバとの乱択の突き合わせで、値と例外の種類が一致することを確かめている。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, SetFunctionModel, SetFunctionVariants */
(function () {
  "use strict";
  const F = Figures, M = SetFunctionModel, V = typeof SetFunctionVariants === "object" ? SetFunctionVariants : null;
  const docs = name => `../../docs/set_function/${name}.md`, code = name => `../../set_function/${name}.hpp`;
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
          // 998244353 の値や long long の値でも数の途中で折り返さないよう、列の幅を一番長い値に合わせる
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
  const binary = (x, n) => (n ? BigInt(x).toString(2).padStart(n, "0") : "∅");

  // ---- 基本の 7 件（model.js の場面を手順にする）-------------------------------------------
  const ENUM = new Set(["submask", "supermask"]);
  function enumPanels(f, c, mode) {
    const rows = [["基準の mask", c.mask], ["全体集合", f.full], ["現在の集合", f.current]];
    if (f.stage === "next") rows.push([mode === "submask" ? "current − 1" : "current + 1", f.intermediate], ["次の集合", f.next]);
    return [
      {title: "ビット表現（上位ビットから）", columns: ["", "二進表現", "整数"], rows: rows.map(([name, v]) => [name, binary(v, c.bits), String(v)]),
        hot: f.stage === "next" ? [rows.length - 1] : [2]},
      {title: "列挙した集合", columns: ["順番", "整数", "二進表現"], rows: f.visited.map((v, i) => [String(i), String(v), binary(v, c.bits)]),
        hot: f.visited.length ? [f.visited.length - 1] : [], empty: "まだ列挙していません。"},
    ];
  }
  function transformPanels(f, c, mode) {
    const n = c.values.length, cols = f.columns, labels = Array.from({length: n}, (_, s) => binary(s, c.bits));
    const panels = [];
    const hot = f.stage === "update" ? [[f.target, cols.length - 1], [f.source, cols.length - 2]] : [];
    panels.push({title: "段階ごとの値（列：入力と各ビットの段階）", grid: Array.from({length: n}, (_, s) => cols.map(col => String(col.values[s]))),
      rowLabels: labels, colLabels: cols.map(col => col.label), hot});
    panels.push({title: "現在の値", strip: f.values.map(String), labels, hot: f.stage === "update" ? [f.target] : []});
    // 注目する集合 S への寄与：処理済みのビットだけを変えられる集合 T（model.js と同じ条件）
    const subset = !mode.startsWith("superset"), inverse = mode.endsWith("mobius"), focus = c.focus;
    const processed = f.completed | ((f.updated || []).includes(focus) ? 1 << (f.bit || 0) : 0), rows = [];
    for (let t = 0; t < n; ++t) if ((subset ? (focus & t) === t : (focus & t) === focus) && ((focus ^ t) & ~processed) === 0) {
      let parity = 0;
      for (let x = focus ^ t; x; x &= x - 1) parity ^= 1;
      rows.push([binary(t, c.bits), String(c.values[t]), mode === "sos" && c.operation !== "sum" ? c.operation : inverse && parity ? "−" : "＋"]);
    }
    panels.push({title: `注目する集合 S = ${binary(focus, c.bits)} への寄与（今の値 ${f.values[focus]}）`, columns: ["集合 T", "元の f[T]", "符号・演算"], rows, place: "details"});
    return panels;
  }
  function coreRun(mode) {
    return input => {
      const raw = {mode, bits: String(input.bits === undefined ? "0" : input.bits), mask: String(input.mask === undefined ? "0" : input.mask),
        includeEmpty: String(input.includeEmpty) !== "false", modulus: String(input.modulus || "integer"), operation: String(input.operation || "sum"),
        focus: String(input.focus === undefined ? "0" : input.focus), values: (input.values || []).join(" ")};
      if (!ENUM.has(mode)) {
        const n = (input.values || []).length;
        if (!n || (n & (n - 1))) throw new Error(`係数列の長さ ${n} が正の 2 冪ではありません（C++ は invalid_argument を投げます）。`);
        if (n > 16) throw new Error("図の集合変換は 16 項（4 ビット）までです。");
        raw.bits = String(Math.log2(n));
      }
      const out = M.run(raw), c = out.config;
      const steps = out.frames.map((f, i) => ({title: f.title, detail: f.formula ? `${f.description}　式：${f.formula}` : f.description, op: i ? 0 : -1,
        state: ENUM.has(mode) ? {current: String(f.current), 列挙した個数: String(f.visited.length)}
          : {...(f.bit !== undefined ? {bit: String(f.bit)} : {}), 処理済みのビット: binary(f.completed, c.bits)},
        panels: ENUM.has(mode) ? enumPanels(f, c, mode) : transformPanels(f, c, mode), line: f.line}));
      if (ENUM.has(mode)) return {steps, answers: {}, result: {sets: list(out.result), count: String(out.result.length)}};
      return {steps, answers: {}, result: {values: list(out.result)}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(id, menuGroup, def) {
    return {legend: LEGEND, ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id), run: input => V.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const G_ENUM = "部分集合・上位集合の列挙", G_TRANS = "ゼータ・メビウス変換", G_CONV = "部分集合畳み込み", G_SPS = "集合冪級数（SPS）";

  const TABLE = "添字 S のビット i が 1 なら要素 i を含む。長さは正の 2 冪（図では 16 項まで）。";
  const LLS = (key, label) => strsField(key, label, `long long の値。${TABLE}`);
  const INTS = (key, label) => strsField(key, label, `int の値（負の値は法で割った余りに直す）。${TABLE}`);
  const MOD_PRIME = choiceField("mod", "法 Mod（テンプレート引数、素数）", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"]],
    "逆元や PrimeField を使うので素数の法が要る（合成数は static_assert でコンパイルエラー）。NTT は使わないので 998244353 以外の素数でもよい。");
  const MOD_ANY = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353"], ["97", "97"], ["17", "17"], ["7", "7"], ["5", "5"], ["3", "3"], ["2", "2"],
    ["12", "12（合成数）"], ["1", "1"]], "加算と乗算だけなので、1〜2·10^9 のどの法でもよい（合成数や 1 も可）。");
  const MODULUS = choiceField("modulus", "係数の型", [["integer", "long long（超過を調べる）"], ["998244353", "mod 998244353 の型"], ["12", "mod 12 の型（合成数）"], ["1", "mod 1 の型"]],
    "ゼータは加算、メビウスは減算だけを使うので、可換な加法群ならどの型でもよい（独自の mod 型なら合成数や法 1 も可）。");
  const FOCUS = numField("focus", "寄与を調べる集合の添字 S", "0〜長さ − 1。図の下に、その時点で S の値に入っている集合 T を並べる。");
  const VALUES = strsField("values", "係数 f[0], f[1], …", `long long の範囲の整数。${TABLE}`);
  const CORE_OMIT = "変換は 16 項（4 ビット）まで、列挙は自由なビット（列挙で動くビット）8 個までにしています。C++ にこの上限はありません。";
  const TRANSFORM_POINTS = ["長さ N = 2^n の配列の添字を n 要素の集合とみなします（添字 0 が空集合、N − 1 が全体集合）。",
    "ビット 0, 1, … の段階ごとに、そのビットだけが違う 2 つの集合の間で値を渡します。段階 b の後、S の値には「S と処理済みのビットだけで違う」集合の寄与が入っています。",
    "長さが 0 や 2 冪でないと invalid_argument です（配列を変える前に調べます）。long long などの標準整数は途中の加減算の超過を調べ、超えれば overflow_error（それまでの更新は残ります）。"];

  const CORE_MODES = [
    core("submask", G_ENUM, {
      name: "submask_enumeration", title: "Submask の列挙 for_each_submask", keywords: "submask 部分集合 列挙 (s-1)&mask 降順 bit",
      fields: [strField("mask", "mask（uint64_t）", "0〜2^64 − 1。0b101 の形も可。"), numField("bits", "図の全体集合の幅（ビット数）", "表示だけに使う。0〜64、mask が収まる幅にする。"),
        choiceField("includeEmpty", "include_empty（空集合も渡すか）", [["true", "true（既定）"], ["false", "false"]])],
      stageNote: "1 を引いてから mask と AND を取ると、mask の外のビットが落ちて次に小さい部分集合になる",
      resultLabels: {sets: "callback に渡した集合（順に）", count: "個数"},
      examples: [
        {name: "C++ の使用例（mask = 10）", input: {mask: "10", bits: 4, includeEmpty: "true"}},
        {name: "C++ の使用例（空集合を除く）", input: {mask: "10", bits: 4, includeEmpty: "false"}},
        {name: "mask = 0（空集合だけ）", input: {mask: "0", bits: 3, includeEmpty: "true"}},
        {name: "全体集合 7", input: {mask: "7", bits: 3, includeEmpty: "true"}},
        {name: "uint64 の最上位ビット", input: {mask: "9223372036854775809", bits: 64, includeEmpty: "true"}},
      ],
      points: ["sub = mask から始め、sub = (sub − 1) & mask で次へ進みます。部分集合を数値の大きい順にすべて 1 回ずつたどります。",
        "sub = 0 を渡した（または include_empty = false で飛ばした）ところで終わります。0 − 1 で折り返す前に止まるので、最上位ビットを含む mask でも使えます。",
        "1 回の列挙は O(2^popcount(mask))。すべての mask について列挙すると合計 3^n 回です。"],
      omissions: [CORE_OMIT],
    }),
    core("supermask", G_ENUM, {
      name: "supermask_enumeration", title: "Supermask の列挙 for_each_supermask", keywords: "supermask 上位集合 列挙 (s+1)|mask 昇順 全体集合",
      fields: [strField("mask", "mask（uint64_t）", "0〜2^64 − 1。0b101 の形も可。"), numField("bits", "全体集合のビット数 bits", "0〜64。mask は下位 bits ビットに収まること。")],
      stageNote: "1 を足してから mask と OR を取ると、必須の 1 が戻って次に大きい上位集合になる",
      resultLabels: {sets: "callback に渡した集合（順に）", count: "個数"},
      examples: [
        {name: "C++ の使用例（mask = 2、4 ビット）", input: {mask: "2", bits: 4}},
        {name: "mask = 全体集合（1 つだけ）", input: {mask: "7", bits: 3}},
        {name: "0 ビット（空集合だけ）", input: {mask: "0", bits: 0}},
        {name: "64 ビットの全体集合", input: {mask: "18446744073709551612", bits: 64}},
      ],
      points: ["super = mask から始め、super = (super + 1) | mask で次へ進みます。全体集合（下位 bits ビットがすべて 1）の中の上位集合を、数値の小さい順にたどります。",
        "全体集合を渡したところで終わるので、bits = 64 でも 2^64 へ折り返しません。",
        "bits が 0〜64 の外、または mask が全体集合からはみ出すと、callback を呼ぶ前に invalid_argument です。"],
      omissions: [CORE_OMIT],
    }),
    core("sos", G_TRANS, {
      name: "sos_dp", title: "SOS DP sos_dp", keywords: "sos dp sum over subsets 部分集合の和 max min or merge",
      fields: [VALUES, choiceField("operation", "merge（集約の演算）", [["sum", "和（引数 1 個の版）"], ["min", "min"], ["max", "max"], ["or", "bitwise OR"]]), MODULUS, FOCUS],
      stageNote: "ビットごとに、そのビットを含まない集合の値を含む集合へ merge する",
      resultLabels: {values: "F[S]（S の部分集合すべての集約）"},
      examples: [
        {name: "C++ の使用例（和）", input: {values: S([3, 1, 4, 2]), operation: "sum", modulus: "integer", focus: 3}},
        {name: "C++ の使用例（max）", input: {values: S([3, 1, 4, 2]), operation: "max", modulus: "integer", focus: 3}},
        {name: "min（3 ビット）", input: {values: S([5, 3, 8, 1, 7, 2, 6, 4]), operation: "min", modulus: "integer", focus: 7}},
        {name: "bitwise OR", input: {values: S([1, 2, 4, 8]), operation: "or", modulus: "integer", focus: 3}},
      ],
      points: ["引数 1 個の sos_dp(f) は部分集合ゼータ変換と同じ和です（標準整数の超過を調べます）。",
        "sos_dp(f, merge) は可換で結合的な merge なら何でもよく、min・max・OR にも使えます。単位元は要りません。各 S 自身の値も含みます。",
        "merge 版は merge の中の演算や例外を利用者が管理します。逆変換はありません。"],
      omissions: [CORE_OMIT],
    }),
    core("subset-zeta", G_TRANS, {
      name: "subset_zeta_transform", title: "部分集合ゼータ変換 subset_zeta_transform", keywords: "subset zeta 部分集合 和 高速ゼータ 累積和",
      fields: [VALUES, MODULUS, FOCUS],
      stageNote: "ビット b を含まない集合 S から、S にビット b を足した集合へ値を足す",
      resultLabels: {values: "F[S] = Σ_{T ⊆ S} f[T]"},
      examples: [
        {name: "C++ の使用例", input: {values: S([1, 2, 3, 4]), modulus: "integer", focus: 3}},
        {name: "3 ビット", input: {values: S([1, 2, 3, 4, 5, 6, 7, 8]), modulus: "integer", focus: 5}},
        {name: "負の係数", input: {values: S([-1, 2, -3, 4, -5, 6, -7, 8]), modulus: "integer", focus: 7}},
        {name: "mod 12 の型", input: {values: S([5, 7, 9, 11]), modulus: "12", focus: 3}},
        {name: "長さ 1（0 ビット）", input: {values: S([7]), modulus: "integer", focus: 0}},
      ],
      points: [...TRANSFORM_POINTS, "部分集合ゼータは F[S] = Σ_{T ⊆ S} f[T]。ビット 0 から順に、ビットを持たない集合から持つ集合へ足します。O(n 2^n)。"],
      omissions: [CORE_OMIT],
    }),
    core("subset-mobius", G_TRANS, {
      name: "subset_mobius_transform", title: "部分集合メビウス変換 subset_mobius_transform", keywords: "subset mobius メビウス 逆変換 包除 交互和",
      fields: [VALUES, MODULUS, FOCUS],
      stageNote: "ビットの段階を逆順（上位ビットから）にして、ゼータで足した分を引く",
      resultLabels: {values: "f[S] = Σ_{T ⊆ S} (−1)^|S \\ T| F[T]"},
      examples: [
        {name: "C++ の使用例", input: {values: S([1, 3, 4, 10]), modulus: "integer", focus: 3}},
        {name: "ゼータ変換の結果を戻す（3 ビット）", input: {values: S([1, 3, 4, 10, 6, 14, 16, 36]), modulus: "integer", focus: 7}},
        {name: "mod 998244353 の型（負になる値）", input: {values: S([5, 1, 2, 3]), modulus: "998244353", focus: 3}},
      ],
      points: [...TRANSFORM_POINTS, "部分集合メビウスはゼータの逆で、交互和 f[S] = Σ (−1)^|S \\ T| F[T] です。C++ はビットを上位から処理します（どの順でも結果は同じですが、ゼータを逆にたどる順です）。"],
      omissions: [CORE_OMIT],
    }),
    core("superset-zeta", G_TRANS, {
      name: "superset_zeta_transform", title: "上位集合ゼータ変換 superset_zeta_transform", keywords: "superset zeta 上位集合 和 高速ゼータ",
      fields: [VALUES, MODULUS, FOCUS],
      stageNote: "ビット b を含む集合から、ビット b を除いた集合へ値を足す",
      resultLabels: {values: "F[S] = Σ_{T ⊇ S} f[T]"},
      examples: [
        {name: "C++ の使用例", input: {values: S([1, 2, 3, 4]), modulus: "integer", focus: 0}},
        {name: "3 ビット", input: {values: S([1, 2, 3, 4, 5, 6, 7, 8]), modulus: "integer", focus: 2}},
        {name: "mod 1 の型（すべて 0）", input: {values: S([1, 2, 3, 4]), modulus: "1", focus: 0}},
      ],
      points: [...TRANSFORM_POINTS, "上位集合ゼータは F[S] = Σ_{T ⊇ S} f[T]。ビットを持つ集合から持たない集合へ足します。"],
      omissions: [CORE_OMIT],
    }),
    core("superset-mobius", G_TRANS, {
      name: "superset_mobius_transform", title: "上位集合メビウス変換 superset_mobius_transform", keywords: "superset mobius 上位集合 メビウス 逆変換 包除",
      fields: [VALUES, MODULUS, FOCUS],
      stageNote: "ビットの段階を逆順にして、上位集合から足した分を引く",
      resultLabels: {values: "f[S] = Σ_{T ⊇ S} (−1)^|T \\ S| F[T]"},
      examples: [
        {name: "C++ の使用例", input: {values: S([10, 6, 7, 4]), modulus: "integer", focus: 0}},
        {name: "ゼータ変換の結果を戻す（3 ビット）", input: {values: S([36, 20, 22, 12, 26, 14, 15, 8]), modulus: "integer", focus: 0}},
      ],
      points: [...TRANSFORM_POINTS, "上位集合メビウスは上位集合ゼータの逆で、f[S] = Σ_{T ⊇ S} (−1)^|T \\ S| F[T] です。"],
      omissions: [CORE_OMIT],
    }),
  ];

  // ---- 移した 9 件（variants_model.js）--------------------------------------------------------
  const V_OMIT = "図では表を 16 項（4 ビット）までにしています。C++ にこの上限はありません。";
  const CONV_NOTE = "部分集合畳み込みは、rank（集合の大きさ）ごとのゼータ変換・各点の積・メビウス変換で O(n² 2^n) です。";
  const VARIANT_MODES = [
    variant("ranked_zeta_transform", G_TRANS, {
      title: "Ranked Zeta Transform ranked_zeta_transform / ranked_mobius_transform", keywords: "ranked zeta rank popcount 層 部分集合 大きさ別",
      fields: [LLS("f", "f[0], f[1], …"), choiceField("mobius", "ranked_mobius_transform で戻す", [["yes", "戻す"], ["no", "戻さない"]])],
      stageNote: "f[S] を rank = |S| の行に置き、行ごとに部分集合ゼータ変換する",
      resultLabels: {table: "[rank][mask]（行を / で区切る）", restored: "戻した [|S|][S]"},
      examples: [
        {name: "C++ の使用例（f[1][3] と戻した f[2][3]）", input: {f: S([1, 2, 3, 4]), mobius: "yes"}},
        {name: "3 ビット", input: {f: S([1, 2, 3, 4, 5, 6, 7, 8]), mobius: "yes"}},
        {name: "負の係数（戻さない）", input: {f: S([3, -1, 4, -1, 5, -9, 2, -6]), mobius: "no"}},
        {name: "長さ 1", input: {f: S([5]), mobius: "yes"}},
      ],
      points: ["戻り値 z[r][S] = Σ_{T ⊆ S, |T| = r} f[T]。rank の行は n + 1 本で、各行を部分集合ゼータ変換します。O(n² 2^n) 時間・O(n 2^n) 領域。",
        "部分集合畳み込みの部品です。rank の和が |S| になる積だけを取り出すと、交わらない組だけが残ります。",
        "ranked_mobius_transform は各行をメビウス変換し、[|S|][S] に元の f[S] が戻ります。表の行数が n + 1 でない・行の長さがそろわない・空なら invalid_argument です。",
        "標準整数は加減算の超過を調べ、超えれば overflow_error です。"],
      omissions: [V_OMIT, "ranked_mobius_transform は図では ranked_zeta_transform の結果だけに使います（任意の表を入れたときの invalid_argument は図では起きません）。"],
    }),
    variant("subset_convolution", G_CONV, {
      title: "部分集合畳み込み subset_convolution", keywords: "subset convolution 部分集合畳み込み disjoint ranked zeta mobius 交わらない",
      fields: [LLS("a", "a[0], a[1], …"), LLS("b", "b[0], b[1], …")],
      stageNote: "rank ごとのゼータ変換の積を、次数（大きさの和）ごとにメビウス変換し、|S| と同じ次数から取り出す",
      resultLabels: {values: "h[S] = Σ_{T ⊆ S} a[T]·b[S \\ T]"},
      examples: [
        {name: "C++ の使用例", input: {a: S([1, 2, 3, 4]), b: S([5, 6, 7, 8])}},
        {name: "3 ビット", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8]), b: S([1, 1, 1, 1, 1, 1, 1, 1])}},
        {name: "負の係数", input: {a: S([2, -1, 3, 0, -2, 1, 0, 4]), b: S([1, 2, -1, 1, 0, -3, 2, 1])}},
        {name: "大きな値（途中の値が long long に収まる）", input: {a: S(["1000000000", "1000000000"]), b: S(["1000000000", "1000000000"])}},
      ],
      points: ["h[S] = Σ_{T ⊆ S} a[T]·b[S \\ T]：S を交わらない 2 つに分ける組すべての和です。",
        "x = ranked_zeta(a)、y = ranked_zeta(b) とし、次数 d ごとに Σ_i x[i]·y[d − i] をメビウス変換します。|T| + |U| = d で T ∪ U = S の組の和になり、|S| = d なら T と U は交わりません。",
        CONV_NOTE + "係数は環ならよく、割り算を使いません。",
        "a の長さが 0 や 2 冪でない・a と b の長さが違うと invalid_argument。標準整数は加算・乗算・減算の超過を調べ、超えれば overflow_error です（答えに使わない値の計算でも超えれば止まります）。"],
      omissions: [V_OMIT],
    }),
    variant("fast_subset_convolution", G_CONV, {
      title: "部分集合畳み込み（素数 mod）subset_convolution_mod", keywords: "fast subset convolution mod 素数 PrimeField 部分集合畳み込み int",
      fields: [INTS("a", "a[0], a[1], …"), INTS("b", "b[0], b[1], …"), MOD_PRIME],
      stageNote: "int の列を PrimeField<Mod> に直して subset_convolution を呼び、int に戻す",
      resultLabels: {values: "h[S] mod Mod"},
      examples: [
        {name: "C++ の使用例（c[3] = 10）", input: {a: S([1, 2, 3, 4]), b: S([1, 1, 1, 1]), mod: "998244353"}},
        {name: "3 ビット（mod 97）", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8]), b: S([8, 7, 6, 5, 4, 3, 2, 1]), mod: "97"}},
        {name: "負の値は法で直す（mod 7）", input: {a: S([-1, 3, -2, 5]), b: S([2, -4, 1, 6]), mod: "7"}},
        {name: "法 2", input: {a: S([1, 1, 1, 1, 1, 1, 1, 1]), b: S([1, 1, 1, 1, 1, 1, 1, 1]), mod: "2"}},
      ],
      points: ["subset_convolution_mod<Mod>(a, b) は int の列を PrimeField<Mod> に直して subset_convolution を呼ぶ入口です。値は [0, Mod) で返ります。",
        CONV_NOTE + "NTT は使いません。", "Mod は素数（PrimeField の static_assert）。長さの条件は long long 版と同じで、違えば invalid_argument です。"],
      omissions: [V_OMIT],
    }),
    variant("intersection_convolution", G_CONV, {
      title: "交差の大きさ別の畳み込み intersection_size_convolution", keywords: "intersection size convolution 交差 和集合 union rank",
      fields: [INTS("f", "f[0], f[1], …"), INTS("g", "g[0], g[1], …"), MOD_ANY],
      stageNote: "大きさの和 |A| + |B| ごとに積をメビウス変換し、|A ∩ B| = |A| + |B| − |S| の行に入れる",
      resultLabels: {table: "result[k][S]（k = |A ∩ B|、行を / で区切る）"},
      examples: [
        {name: "C++ の使用例", input: {f: S([1, 2, 3, 4]), g: S([1, 1, 1, 1]), mod: "998244353"}},
        {name: "3 ビット（mod 97）", input: {f: S([1, 2, 3, 4, 5, 6, 7, 8]), g: S([1, 0, 2, 0, 3, 0, 4, 0]), mod: "97"}},
        {name: "合成数の法 12", input: {f: S([5, 7, 9, 11]), g: S([3, 4, 5, 6]), mod: "12"}},
      ],
      points: ["result[k][S] = Σ f[A]·g[B]（A ∪ B = S かつ |A ∩ B| = k）。k = 0 の行は部分集合畳み込みです。",
        "rank ごとのゼータ変換の積 Σ_i a[i]·b[k − i] をメビウス変換すると、|A| + |B| = k で A ∪ B = S の組の和になります。|A ∩ B| = k − |S| なので、その行に入れます。O(n² 2^n) 時間・O(n 2^n) 領域。",
        "加算・減算・乗算だけなので、合成数の法や法 1 でも使えます。f の長さが 0 や 2 冪でない・f と g の長さが違うと invalid_argument です。"],
      omissions: [V_OMIT],
    }),
    variant("online_subset_convolution", G_CONV, {
      title: "オンライン部分集合畳み込み OnlineSubsetConvolution", keywords: "online subset convolution オンライン relaxed push 逐次 自己依存",
      fields: [strField("bits", "bits（容量 2^bits）", "0〜24（C++ の上限）。25 以上は length_error。"), INTS("a", "push する a[0], a[1], …"), INTS("b", "push する b[0], b[1], …"), MOD_PRIME],
      stageNote: "mask 0, 1, 2, … の順に push し、前半がそろったら後半で使う畳み込みをまとめて作る",
      resultLabels: {values: "push が返した h[0], h[1], …"},
      examples: [
        {name: "C++ の使用例（bits = 2）", input: {bits: "2", a: S([1, 2, 3, 4]), b: S([1, 1, 1, 1]), mod: "998244353"}},
        {name: "3 ビットすべて（mod 97）", input: {bits: "3", a: S([1, 2, 3, 4, 5, 6, 7, 8]), b: S([2, 1, 0, 3, 1, 4, 1, 5]), mod: "97"}},
        {name: "途中まで push", input: {bits: "4", a: S([1, 1, 2, 3, 5]), b: S([1, 2, 3, 4, 5]), mod: "998244353"}},
        {name: "0 ビット（1 回だけ）", input: {bits: "0", a: S([6]), b: S([7]), mod: "17"}},
      ],
      points: ["push(a[mask], b[mask]) を mask の小さい順に呼ぶと、その mask の h[mask] = Σ_{T ⊆ mask} a[T]·b[mask \\ T] を返します。後の入力を前の出力から決める（自己依存する）DP に使えます。",
        "大きさ 2^k のブロックで、前半（最上位ビットが 0）は再帰で、後半は (前半の a の核)·b と (前半の b の核)·a を Fixed で受け取ります。Fixed も前半がそろったところで、後半の核と前半の値の部分集合畳み込みをまとめて作ります。",
        "全部 push して O(b³ 2^b) 時間・O(b 2^b) 領域。bits > 24 は構築で length_error、容量を超えて push すると length_error です。Mod は素数です。"],
      omissions: ["図では push を 17 回まで、a・b は同じ個数にしています（C++ は push(a, b) を組で呼びます）。", "表示する mask の幅は bits です。"],
    }),
    variant("set_power_series", G_SPS, {
      title: "集合冪級数の inv・exp・log sps_inv / sps_exp / sps_log", keywords: "set power series SPS exp log inv 集合冪級数 部分集合畳み込み 逆元",
      fields: [INTS("f", "f[0], f[1], …"), choiceField("operation", "演算", [["exp", "sps_exp（f[∅] = 0）"], ["log", "sps_log（f[∅] = 1）"], ["inv", "sps_inv（f[∅] ≠ 0）"]]), MOD_PRIME],
      stageNote: "要素を 1 つずつ足す：最上位の要素を含まない下半分の結果から、含む上半分を部分集合畳み込みで作る",
      resultLabels: {values: "結果の SPS"},
      examples: [
        {name: "C++ の使用例（sps_exp）", input: {f: S([0, 2, 3, 5]), operation: "exp", mod: "998244353"}},
        {name: "exp で集合分割を数える（3 ビット、すべて 1）", input: {f: S([0, 1, 1, 1, 1, 1, 1, 1]), operation: "exp", mod: "998244353"}},
        {name: "log（exp の逆）", input: {f: S([1, 2, 3, 11]), operation: "log", mod: "998244353"}},
        {name: "inv（mod 97）", input: {f: S([2, 1, 3, 4, 1, 5, 9, 2]), operation: "inv", mod: "97"}},
      ],
      points: ["SPS の積は「交わらない部分集合の畳み込み」で、集合の要素ごとに x_i² = 0 の多変数多項式とみなせます。",
        "最上位の要素 i について f = L + x_i·H と分けると、exp(f) = exp(L)·(1 + x_i·H)、inv(f) = inv(L) − x_i·inv(L)²·H、log(f) = log(L) + x_i·inv(L)·H です。下半分を再帰で求め、上半分を部分集合畳み込みで作ります。",
        "inv は f[∅] ≠ 0、exp は f[∅] = 0、log は f[∅] = 1 が要り、違えば domain_error。長さが 0 や 2 冪でないと invalid_argument です。O(n² 2^n)。Mod は素数です。"],
      omissions: [V_OMIT, "log の上半分で使う inv(L) は、図では計算の手順を省いています（同じ再帰で求めます）。"],
    }),
    variant("sps_composition", G_SPS, {
      title: "SPS の合成 sps_compose", keywords: "sps composition compose 合成 多項式 代入 集合冪級数 Horner",
      fields: [INTS("outer", "outer（1 変数多項式、定数項から）"), INTS("inner", "inner[0], inner[1], …"), MOD_PRIME],
      stageNote: "inner = c + g と分け、outer(c + y) を y^n まで展開してから、g の冪を Horner 法で足していく",
      resultLabels: {values: "outer(inner)"},
      examples: [
        {name: "C++ の使用例（(1 + inner)² の形）", input: {outer: S([1, 2, 1]), inner: S([0, 1, 1, 0]), mod: "998244353"}},
        {name: "inner の定数項が 0 でない", input: {outer: S([1, 1, 1, 1]), inner: S([2, 1, 3, 1, 1, 0, 2, 1]), mod: "97"}},
        {name: "outer の次数がビット数より大きい", input: {outer: S([0, 1, 1, 1, 1, 1]), inner: S([0, 1, 1, 1]), mod: "998244353"}},
        {name: "outer が空（0）", input: {outer: [], inner: S([1, 2, 3, 4]), mod: "17"}},
      ],
      points: ["outer の全係数を使い、inner に代入した SPS を返します。inner[∅] ≠ 0 でも構いません。",
        "inner = c + g（g[∅] = 0）とすると、g は n + 1 回掛けると 0 です。outer(c + y) の y^0〜y^n の係数を Horner 法（割り算なし）で求め、Σ_j shifted[j]·g^j を Horner 法で組み立てます。",
        "部分集合畳み込みを最大 n + 1 回使うので O(n³ 2^n + |outer|·n)。inner の長さが 0 や 2 冪でないと invalid_argument です。Mod は素数です。"],
      omissions: [V_OMIT, "outer は図では 8 項までにしています。"],
    }),
    variant("set_partition", G_SPS, {
      title: "集合分割 set_partition_by_blocks / set_partition_sum", keywords: "set partition 集合分割 ブロック Bell ベル数 スターリング exp",
      fields: [choiceField("api", "API", [["by_blocks", "set_partition_by_blocks（ブロック数ごと）"], ["sum", "set_partition_sum（合計、sps_exp）"]]),
        INTS("weights", "weights[0], weights[1], …（weights[∅] は使わない）"), MOD_ANY],
      stageNote: "集合の最小の要素を含むブロックを選び、残りを 1 つ少ないブロック数で分ける",
      resultLabels: {table: "result[ブロック数][集合]（行を / で区切る）", values: "set_partition_sum（全ブロック数の和）"},
      examples: [
        {name: "C++ の使用例（3 要素を 2 ブロックに：a[2][7] = 3）", input: {api: "by_blocks", weights: S([1, 1, 1, 1, 1, 1, 1, 1]), mod: "998244353"}},
        {name: "合計（Bell 数）", input: {api: "sum", weights: S([1, 1, 1, 1, 1, 1, 1, 1]), mod: "998244353"}},
        {name: "ブロックの大きさで重み（mod 97）", input: {api: "by_blocks", weights: S([0, 1, 1, 2, 1, 2, 2, 3]), mod: "97"}},
        {name: "合成数の法 12（by_blocks だけ）", input: {api: "by_blocks", weights: S([0, 5, 7, 3]), mod: "12"}},
      ],
      points: ["各ブロック B（空でない集合）の重み weights[B] の積を、全体集合の分割すべてについて足します。weights がすべて 1 ならブロック数ごとの個数（第 2 種 Stirling 数）です。",
        "set_partition_by_blocks は最小の要素を含むブロックを選ぶ DP で O(n 3^n) 時間・O(n 2^n) 領域。加算と乗算だけなので合成数の法でも使えます。",
        "set_partition_sum は weights[∅] を 0 にした sps_exp で、ブロック数をまとめた合計を O(n² 2^n) で求めます（素数の法が要ります）。",
        "長さが 0 や 2 冪でないと invalid_argument です。空集合の分割は 1 通り（result[0][∅] = 1）です。"],
      omissions: [V_OMIT],
    }),
    variant("sps_power_projection", G_SPS, {
      title: "SPS Power Projection sps_power_projection", keywords: "sps power projection 冪 射影 モーメント 集合冪級数 二項",
      fields: [INTS("weights", "weights[0], weights[1], …"), INTS("f", "f[0], f[1], …"), strField("count", "count（求める冪の個数）", "0〜32（図の上限。C++ は size_t）。"), MOD_PRIME],
      stageNote: "f = c + g と分け、g の冪のモーメント Σ weights·g^j（j ≤ n）だけ求めて、二項展開で out[k] を組み立てる",
      resultLabels: {values: "out[k] = Σ_S weights[S]·(f^k)[S]"},
      examples: [
        {name: "C++ の使用例", input: {weights: S([1, 1, 1, 1]), f: S([0, 2, 3, 4]), count: "5", mod: "998244353"}},
        {name: "定数項が 0 でない f", input: {weights: S([1, 2, 3, 4, 5, 6, 7, 8]), f: S([2, 1, 1, 0, 1, 0, 0, 0]), count: "6", mod: "97"}},
        {name: "count = 0（空）", input: {weights: S([1, 1]), f: S([3, 1]), count: "0", mod: "17"}},
      ],
      points: ["out[k] = Σ_S weights[S]·(f^k)[S]（f^k は SPS の積で k 回掛けたもの）を k = 0, …, count − 1 について求めます。",
        "f = c + g（g[∅] = 0）なら g^(n+1) = 0 なので、(c + g)^k = Σ_{j ≤ n} C(k, j)·c^(k−j)·g^j。モーメント Σ weights·g^j を部分集合畳み込みで n 回まで求め、C(k, j)·c^(k−j) は割り算なしで更新します。",
        "O(n³ 2^n + n·count)。f の長さが 0 や 2 冪でない・weights と f の長さが違うと invalid_argument です。小さい素数（標数 2 など）でも使えます。Mod は素数です。"],
      omissions: [V_OMIT, "count は図では 32 までにしています。"],
    }),
  ];

  const byId = Object.fromEntries([...CORE_MODES, ...(V ? VARIANT_MODES : [])].map(m => [m.id, m]));
  const order = ["submask", "supermask", "sos", "subset-zeta", "subset-mobius", "superset-zeta", "superset-mobius", "ranked_zeta_transform",
    "subset_convolution", "fast_subset_convolution", "intersection_convolution", "online_subset_convolution",
    "set_power_series", "sps_composition", "set_partition", "sps_power_projection"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "set_function", category: "set_function", categoryName: "集合関数", groupId: "math", groupName: "数学", defaultMode: "submask", modes});
})();
