/* 畳み込み（convolution）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 基本の 6 件（NTT・mod 畳み込み・整数の畳み込み・実数 FFT・複素 FFT・FFT 畳み込み）は model.js（ConvolutionModel）の場面を共通の枠に載せ、
 * 移してきた 22 件のうち 20 件は product_model.js（ConvProduct：積の作り方を変えたもの）・transform_model.js（ConvTransform：変換そのもの）、
 * 共通の入口の 2 件は他のページの計算モデル（GCD・LCM は ../number_theory_convolution/model.js、Min-Plus は ../dp_optimization/variants_model.js）を使う。
 * 各図解の「押さえること」「図で省略していること」は C++ 実装と突き合わせて書いている。
 */
/* global Viewer, Figures, ConvolutionModel, ConvProduct, ConvTransform, ArithmeticConvolutionModel, DPVariants */
(function () {
  "use strict";
  const F = Figures, M = ConvolutionModel, LEGEND = F.LEGEND;
  const CP = typeof ConvProduct === "object" ? ConvProduct : null, CT = typeof ConvTransform === "object" ? ConvTransform : null;
  const AC = typeof ArithmeticConvolutionModel === "object" ? ArithmeticConvolutionModel : null, VM = typeof DPVariants === "object" ? DPVariants : null;
  const docs = name => `../../docs/convolution/${name}.md`, code = name => `../../convolution/${name}.hpp`;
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
          // 64 ビットの値や複素数でも数の途中で折り返さないよう、列の幅を一番長い値に合わせる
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
  const CV_LEGEND = [LEGEND.now, LEGEND.changed, ["outside", "使わない所（回り込み・0 埋め）"]];
  const CORE_LEGEND = [["now", "この手順で読む・書く値"], ["changed", "前の手順から変わった値"]];
  const strip = (title, values, {labels, states, hot, place, empty} = {}) => ({title, place, empty, strip: values, labels, states, hot});
  const table = (title, columns, rows, {hot, place, empty} = {}) => ({title, place, empty, columns, rows, hot});

  // ---- 基本の 6 件（model.js の場面を手順にする）------------------------------------------
  const round6 = v => { const r = Math.round(Number(v) * 1e6) / 1e6; return Math.abs(r) < 5e-7 ? 0 : r; };
  const cshow = x => {
    if (typeof x === "number" && !Number.isInteger(x)) return String(round6(x)); // FFT 畳み込み（実数）の値
    if (!Array.isArray(x)) return x === null || x === undefined ? "—" : String(x);
    const re = round6(x[0]), im = round6(x[1]);
    return im === 0 ? String(re) : re === 0 ? `${im}i` : `${re}${im < 0 ? " − " : " + "}${Math.abs(im)}i`;
  };
  const BANK = {A: "a（変換中の列）", B: "b（変換中の列）", C: "c（各点積 → 逆変換）"};
  function corePanels(mode, f, c) {
    const panels = [], single = c.single;
    for (const bank of single ? ["A"] : ["A", "B", "C"]) {
      const values = f.arrays[bank] || [];
      if (!values.length && bank === "C") continue;
      const hot = f.stage === "pointwise" ? [f.j] : bank === f.bank ? f.pair : [];
      panels.push(strip(single ? "a（その場で変換する列）" : BANK[bank], values.map(cshow), {labels: values.map((_, i) => String(i)), hot, empty: "空です。"}));
    }
    if (f.stage === "butterfly") {
      const rows = [["上 u", cshow(f.u)], ["回転因子 w", cshow(f.twiddle)], ["w·v（v は下）", cshow(f.v)], ["上 ← u + w·v", cshow(f.left)], ["下 ← u − w·v", cshow(f.right)]];
      panels.push(table(`バタフライ（長さ ${f.length} のブロック）`, ["", "値"], rows, {hot: [3, 4]}));
    }
    if (mode === "integer" && f.residues.length) panels.push(table("3 つの素数での畳み込み", ["素数", "c mod p"], f.residues.map(r => [String(r.modulus), r.values.map(String).join(" ")])));
    if (mode === "integer" && f.crt.length) {
      const rows = f.crt.map(t => [String(t.i), String(t.r0), String(t.t1), String(t.t2), String(t.value)]);
      panels.push(table("CRT で復元（P/2 を超えたら P を引いて負に）", ["i", "mod p0", "t1", "t2", "値"], rows, {hot: last(rows)}));
    }
    return panels;
  }
  function coreRun(mode) {
    return input => {
      const raw = {...input, mode};
      for (const key of ["a", "b"]) if (Array.isArray(raw[key])) raw[key] = raw[key].join(" ");
      const {config, frames} = M.run(raw);
      const keep = mode === "integer" ? frames.filter(f => f.checkpoint || f.stage === "crt") : frames;
      const steps = keep.map((f, i) => ({title: f.title, detail: f.description, line: f.line, calls: f.calls, op: i ? 0 : -1,
        state: {phase: f.phase, ...(f.length ? {len: f.length} : {})}, panels: corePanels(mode, f, config)}));
      const end = frames[frames.length - 1];
      return {steps, answers: {}, result: {values: end.result.length ? end.result.map(cshow).join(config.integer ? " " : "  ") : "（空）"}};
    };
  }
  function core(id, menuGroup, def) {
    return {legend: CORE_LEGEND, ...def, id, menuGroup, doc: docs(def.name), source: code(def.name), code: M.code[id], run: coreRun(id), draw: drawPanels};
  }
  function variant(model, id, menuGroup, def) {
    return {legend: CV_LEGEND, answerHeads: ["操作", "戻り値"], ...def, id, menuGroup, doc: docs(def.name || id), source: code(def.name || id),
      run: input => model.run(id, input), draw: drawPanels};
  }
  const numField = (key, label, hint) => ({key, label, type: "number", hint});
  const strField = (key, label, hint) => ({key, label, type: "string", hint});
  const strsField = (key, label, hint) => ({key, label, type: "strings", hint});
  const numsField = (key, label, hint) => ({key, label, type: "numbers", hint});
  const choiceField = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const OPS = (args, label, query = true) => ({label, args, query});
  const S = xs => xs.map(String);
  const G_NTT = "NTT と mod の畳み込み", G_FFT = "FFT（浮動小数点）", G_MID = "中間積・転置・オンライン・等比点", G_RING = "係数の環・添字を変えた畳み込み", G_SET = "ビット演算の添字（集合関数）";

  const MOD = choiceField("mod", "法 Mod（テンプレート引数）", [["998244353", "998244353（原始根 3）"], ["97", "97（原始根 5）"], ["17", "17（原始根 3）"]],
    "NTT で扱える長さは p − 1 を割る最大の 2 冪（17 は 16、97 は 32、998244353 は 2^23）。");
  const CORE_MOD = choiceField("modulus", "法", [["17", "17（原始根 3）"], ["97", "97（原始根 5）"], ["998244353", "998244353（原始根 3）"]]);
  const DIRECTION = choiceField("direction", "向き", [["forward", "順変換"], ["inverse", "逆変換（÷n）"]]);
  const INVERSE = choiceField("inverse", "向き", [["0", "順変換"], ["1", "逆変換"]]);
  const I32 = "int（−2^31〜2^31 − 1）";
  const NTT_POINT = "順変換は A[k] = Σ_j a[j]·w^(jk)（w は 1 の原始 n 乗根）で、自然順の入力から自然順の出力を作ります。ビット反転で並べ替え、長さ 2, 4, 8, … のブロックをバタフライ (u + w·v, u − w·v) で合成します。";
  const CORE_OMIT_T = ["変換は 16 要素まで、畳み込みの各列は 8 要素までにしています。"];

  const CORE_MODES = [
    core("ntt", G_NTT, {
      name: "ntt", title: "数論変換 NTT（mod p の FFT）", keywords: "NTT number theoretic transform 数論変換 バタフライ ビット反転 原始根 998244353",
      fields: [strsField("a", "a（長さは 2 冪）", "1〜16 個の整数（2 冪でない長さは invalid_argument）。負の値は法で割った余りに直す。"), CORE_MOD, DIRECTION],
      stageNote: "ビット反転の順に並べ、長さ 2, 4, 8, … のブロックをバタフライで合成する（逆変換は w の逆数を使い、最後に 1/n を掛ける）",
      resultLabels: {values: "変換後の列"},
      examples: [
        {name: "C++ の使用例（ntt<17, 3>、1 2 3 4）", input: {a: S([1, 2, 3, 4]), modulus: "17", direction: "forward"}},
        {name: "逆変換で元に戻る（10 6 15 7）", input: {a: S([10, 6, 15, 7]), modulus: "17", direction: "inverse"}},
        {name: "998244353 で長さ 8", input: {a: S([3, 1, 4, 1, 5, 9, 2, 6]), modulus: "998244353", direction: "forward"}},
        {name: "負の値と法 97", input: {a: S([-1, 2, -3, 4]), modulus: "97", direction: "forward"}},
      ],
      points: [NTT_POINT, "w = g^((p − 1)/n) は p − 1 が n で割り切れるときだけ作れます。998244353 = 119·2^23 + 1 なので長さ 2^23 まで使えます。",
        "整数の世界で計算するので丸め誤差がありません。逆変換は w を w⁻¹ に替えて同じ計算をし、最後に n⁻¹ を掛けます。"],
      omissions: [...CORE_OMIT_T, "擬似コードの j ← i のビット反転は、C++ では j を 1 つずつ進めて作ります。逆変換では r に逆元を使います。"],
    }),
    core("convolution", G_NTT, {
      name: "convolution", title: "mod p の畳み込み convolution<Mod>", keywords: "convolution NTT 畳み込み 多項式の積 mod 998244353 0埋め",
      fields: [strsField("a", "a", "0〜8 個の整数（−2^63〜2^63 − 1）。"), strsField("b", "b", "0〜8 個。"), CORE_MOD],
      stageNote: "結果の長さ以上の 2 冪へ 0 埋めし、a と b を NTT → 各点積 → 逆 NTT → 結果の長さに切る",
      resultLabels: {values: "c[k] = Σ_{i+j=k} a[i]·b[j] mod p"},
      examples: [
        {name: "C++ の使用例（1 −2 3 と 4 5、mod 998244353）", input: {a: S([1, -2, 3]), b: S([4, 5]), modulus: "998244353"}},
        {name: "C++ の使用例（同じ列を convolution<17, 3>）", input: {a: S([1, -2, 3]), b: S([4, 5]), modulus: "17"}},
        {name: "長さ 8 どうし（結果 15 → 変換長 16）", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8]), b: S([8, 7, 6, 5, 4, 3, 2, 1]), modulus: "998244353"}},
        {name: "片方が空", input: {a: [], b: S([1, 2]), modulus: "998244353"}},
      ],
      points: ["巡回畳み込みにならないよう、結果の長さ |a| + |b| − 1 以上の 2 冪まで 0 で埋めてから変換します。",
        "NTT は「多項式を 1 の n 乗根で評価する」操作なので、評価値どうしの積は多項式の積の評価値になり、逆変換で係数に戻ります。O(N log N)。",
        "係数は 64 ビット以下の整数型なら何でもよく、法で割った余りに直してから掛けます。どちらかが空なら空です。"],
      omissions: [...CORE_OMIT_T, "擬似コードの A・B は a・b を mod p に直して 0 埋めしたものです。C++ は積を A に上書きし、C という別の列は作りません。"],
    }),
    core("integer", G_NTT, {
      name: "convolution_ll", title: "整数の畳み込み convolution_ll（3 素数の CRT）", keywords: "convolution_ll integer convolution CRT 3 mod long long 整数 畳み込み 中国剰余",
      fields: [strsField("a", "a", "0〜8 個の long long。"), strsField("b", "b", "0〜8 個の long long。")],
      stageNote: "3 つの NTT 素数でそれぞれ畳み込み、混合基数の CRT で符号付きの値に戻す（P/2 を超えたら負）",
      resultLabels: {values: "c（正確な整数）"},
      examples: [
        {name: "C++ の使用例（10^9 −2 3 と 4 5）", input: {a: S([1000000000, -2, 3]), b: S([4, 5])}},
        {name: "負の値と打ち消し", input: {a: S([1, -2, 3, -4]), b: S([-2, 3, -1])}},
        {name: "LLONG_MIN をちょうど作る", input: {a: S(["-4611686018427387904"]), b: S([2])}},
        {name: "片方が全部 0（NTT をしない）", input: {a: S([0, 0]), b: S([5, 6])}},
      ],
      points: ["167772161・469762049・1224736769 の 3 素数で畳み込み、CRT で P = p0·p1·p2 ≈ 2^87 未満の値を復元します。|c[k]| ≤ 2^63 なら一意です。",
        "C++ は min(Σ|a|·max|b|, Σ|b|·max|a|) ≤ 2^63 を先に確かめ、超えれば（打ち消して答えが小さくても）overflow_error です。",
        "P は 64 ビットに入らないので、t2・t1・r0 の混合基数の桁で P/2 と比べて符号を決めます。"],
      omissions: ["各列は 8 要素までにしています。3 つの素数の各変換は、要所（各段の終わり）だけを手順にしています。"],
    }),
    core("fft-real", G_FFT, {
      name: "fft", title: "実数の FFT fft_real", keywords: "FFT fast fourier transform 実数 高速フーリエ変換 バタフライ 複素数",
      fields: [strField("a", "a（実数、長さは 2 冪）", "空白区切りで 1〜16 個、各 −10^6〜10^6（2 冪でない長さは invalid_argument）。")],
      stageNote: "実数を複素数として、ビット反転と長さ 2, 4, … のバタフライで A[k] = Σ a[j]·exp(+2πijk/n) を作る",
      resultLabels: {values: "A[0], A[1], …（全スペクトル）"},
      examples: [
        {name: "C++ の使用例（1 2 3 4）", input: {a: "1 2 3 4"}},
        {name: "インパルス（全部 1 になる）", input: {a: "1 0 0 0 0 0 0 0"}},
        {name: "交互の符号（最高周波数だけ）", input: {a: "1 -1 1 -1"}},
      ],
      points: ["C++ の fft は正の指数 exp(+2πijk/n) を使い、逆変換は負の指数と 1/n です。fft_real は実数の入力を複素数に直して全 n 成分を返します（半分への圧縮はしない）。",
        "実数の入力では A[n − k] = conj(A[k]) になります。",
        "浮動小数点なので丸め誤差があります。図は小数第 6 位で丸めて表示します。"],
      omissions: ["16 要素まで、各値は ±10^6 までにしています。図の三角関数は JS の Math を使います（C++ と最後の桁が違うことがあります）。",
        "fft_real は実数を複素数の列に直して fft を呼ぶだけなので、擬似コードは fft のものです。途中の値が有限でなくなると C++ は overflow_error を投げます。"],
    }),
    core("fft-complex", G_FFT, {
      name: "fft", title: "複素数の FFT fft（順・逆）", keywords: "FFT complex fourier inverse 逆変換 複素数 高速フーリエ変換",
      fields: [strField("a", "a（実部,虚部 を空白区切り）", "1〜16 個（2 冪の長さ）。例：1,1 2,-1。各成分 −10^6〜10^6。"), DIRECTION],
      stageNote: "ビット反転と長さ 2, 4, … のバタフライ（逆変換は負の角を使い、最後に n で割る）",
      resultLabels: {values: "変換後の列"},
      examples: [
        {name: "C++ の使用例（1+i, 2−i）", input: {a: "1,1 2,-1", direction: "forward"}},
        {name: "逆変換（10, −2−2i, −2, −2+2i）", input: {a: "10,0 -2,-2 -2,0 -2,2", direction: "inverse"}},
        {name: "長さ 8", input: {a: "1,0 0,1 -1,0 0,-1 1,0 0,1 -1,0 0,-1", direction: "forward"}},
      ],
      points: ["回転因子は w = exp(±2πi/len) を順に掛けて作ります（C++ と同じ）。逆変換は w を共役にして最後に n で割ります。",
        "C++ は入力と途中の値が有限であることを確かめ、NaN・無限大は invalid_argument / overflow_error です。"],
      omissions: ["16 要素まで、各成分は ±10^6 までにしています。",
        "擬似コードの ± は、順変換が +、逆変換が − です。途中の値が有限でなくなると C++ は overflow_error を投げます。"],
    }),
    core("convolution-fft", G_FFT, {
      name: "convolution_fft", title: "FFT による畳み込み convolution_fft（実数・複素数）", keywords: "convolution_fft FFT 畳み込み 実数 複素数 浮動小数点",
      fields: [strField("a", "a", "0〜8 個。実数なら空白区切り、複素数なら 実部,虚部。"), strField("b", "b", "0〜8 個。"),
        choiceField("kind", "係数", [["real", "実数（vector<double>）"], ["complex", "複素数（vector<complex<double>>）"]])],
      stageNote: "0 埋め → a と b を FFT → 各点積 → 逆 FFT → 結果の長さに切る（実数版は最後に実部を取る）",
      resultLabels: {values: "c（近似値）"},
      examples: [
        {name: "C++ の使用例（実数 0.5 −1 と 2 3）", input: {a: "0.5 -1", b: "2 3", kind: "real"}},
        {name: "C++ の使用例（複素数 1+i 2 と i）", input: {a: "1,1 2,0", b: "0,1", kind: "complex"}},
        {name: "長さ 4 どうし", input: {a: "1 2 3 4", b: "4 3 2 1", kind: "real"}},
      ],
      points: ["NTT と同じ流れを複素数の 1 の冪根で行います。係数が大きいと丸め誤差が答えに影響するので、整数の答えが欲しいなら NTT か convolution_ll を使います。",
        "実数版は複素数として畳み込み、最後に実部だけを返します（虚部は誤差）。"],
      omissions: ["各列は 8 要素まで、各値は ±10^6 までにしています。"],
    }),
  ];

  const VALUES_LL = "0〜16 個の long long（−2^63〜2^63 − 1）。";
  const VALUES_U = "uint64_t（0〜2^64 − 1）。";
  const PRODUCT_MODES = !CP ? [] : [
    variant(CP, "convolution_mod", G_NTT, {
      title: "任意の法の畳み込み convolution_mod（3 素数の CRT）", keywords: "convolution_mod arbitrary mod 任意mod 畳み込み 1000000007 CRT 3 NTT",
      fields: [strsField("a", "a", VALUES_LL), strsField("b", "b", VALUES_LL), strField("modulus", "法 modulus（実行時の int）", "1〜2·10^9（範囲外は invalid_argument）。素数でなくてよい。")],
      stageNote: "係数を法で割った余りにし、3 つの NTT 素数で畳み込んで、混合基数の CRT で正確な値を作ってから法で割る",
      resultLabels: {c: "c mod modulus"},
      examples: [
        {name: "C++ の使用例（−1 2 と 3 4、mod 10^9 + 7）", input: {a: S([-1, 2]), b: S([3, 4]), modulus: "1000000007"}},
        {name: "合成数の法 12", input: {a: S([5, 7, 11]), b: S([3, 9, 2, 8]), modulus: "12"}},
        {name: "法 1（全部 0）", input: {a: S([1, 2]), b: S([3]), modulus: "1"}},
        {name: "上限の法 2·10^9 と大きな係数", input: {a: S(["9223372036854775807", "-9223372036854775808", "1999999999"]), b: S(["1999999999", "1999999998"]), modulus: "2000000000"}},
      ],
      points: ["余りどうしの積の和は 16 項でも 2^66 程度で、3 素数の積 P ≈ 2^87 より小さいので CRT で正確に復元できます。その値を modulus で割ります。",
        "t1 = (c1 − c0)·p0⁻¹ mod p1、t2 = (c2 − (c0 + p0·t1))·(p0p1)⁻¹ mod p2 の混合基数で、64 ビットを超えずに組み立てます。",
        "NTT 向きでない法（10^9 + 7 など）や合成数の法でも使えます。NTT 3 回分の時間がかかります。"],
      omissions: ["各列は 16 個までにしています。3 回の畳み込みの値は定義どおりの和で求めます（NTT の各段は NTT の図解で追えます）。"],
    }),
    variant(CP, "convolution_u64", G_NTT, {
      title: "mod 2^64 の畳み込み convolution_u64", keywords: "convolution_u64 mod 2^64 uint64 wrap 畳み込み 16bit limb 桁分け",
      fields: [strsField("a", "a", `0〜40 個の ${VALUES_U}`), strsField("b", "b", `0〜40 個の ${VALUES_U}`)],
      stageNote: "短いほうが 32 項以下なら素朴な二重ループ。それより長ければ 16 ビットずつ 4 桁に分け、桁の和ごとに 2 素数の NTT と CRT で正確に求めて 2^(16k) ずらして足す",
      resultLabels: {c: "c mod 2^64"},
      examples: [
        {name: "C++ の使用例（2^64 − 1, 2 と 2, 3）", input: {a: S(["18446744073709551615", "2"]), b: S([2, 3])}},
        {name: "33 項どうし（桁に分けて NTT）", input: {a: range(0, 33).map(i => String((i * 7919 + 1) % 65536 + 65536 * (i % 3))), b: range(0, 33).map(i => String(i % 5 === 0 ? "18446744073709551615" : (i * 104729) % 65536))}},
        {name: "あふれて 0 に戻る（2^32 · 2^32）", input: {a: S(["4294967296"]), b: S(["4294967296", "1"])}},
      ],
      points: ["uint64_t の足し算・掛け算はもともと 2^64 で割った余りなので、短い列ではそのまま二重ループで計算します（C++ も 32 項以下は素朴な積）。",
        "長い列は a[i] = Σ A_k[i]·2^(16k) と 16 ビットの 4 桁に分けます。k + j ≤ 3 の桁の組だけが 2^64 未満に効き、各桁の畳み込みは 4·2^23·65535² < p·q なので 2 素数の CRT で正確です。",
        "1 つの桁の組に NTT を 2 つの素数で行うので、全体で 16 回の順変換と 8 回の逆変換です。"],
      omissions: ["各列は 40 個までにしています。桁の畳み込みの値は定義どおりの和で求めます。"],
    }),
    variant(CP, "karatsuba", G_RING, {
      title: "Karatsuba 法の畳み込み convolution_karatsuba", keywords: "karatsuba 分割統治 畳み込み 3回の積 環 long long",
      fields: [strsField("a", "a", "0〜64 個の long long。"), strsField("b", "b", "0〜64 個の long long。")],
      stageNote: "短いほうが 32 項以下なら素朴な積。両方長ければ 2 冪 n へ 0 埋めし、前半・後半の積 low・high と和の積 middle の 3 回で組み立てる",
      resultLabels: {c: "c（long long）"},
      examples: [
        {name: "C++ の使用例（1 2 3 と 4 5）", input: {a: S([1, 2, 3]), b: S([4, 5])}},
        {name: "33 項どうし（Karatsuba の 1 段）", input: {a: range(0, 33).map(i => String((i % 7) - 3)), b: range(0, 33).map(i => String((i * 5) % 11 - 5))}},
        {name: "途中であふれない端の値", input: {a: S(["3037000499", "-3037000499"]), b: S(["3037000499", "1"])}},
      ],
      points: ["(x_lo + x_hi·X)(y_lo + y_hi·X) の交差項は (x_lo + x_hi)(y_lo + y_hi) − low − high なので、4 回ではなく 3 回の積で済み O(N^1.585) です。",
        "C++ は 32 項以下で再帰をやめて素朴な積に切り替えます（小さい所は単純なループのほうが速い）。この図も同じしきい値です。",
        "係数は環なら何でもよく（nimber など）、整数型では途中の和・差・積が型の範囲を超えたら overflow_error です。答えが範囲内でも、前半と後半の和があふれれば例外です。"],
      omissions: ["各列は 64 個まで（再帰は 1 段）にしています。"],
    }),
    variant(CP, "convolution_nimber", G_RING, {
      title: "nimber（GF(2^64)）の畳み込み convolution_nimber", keywords: "nimber nim product GF(2^64) 畳み込み karatsuba xor ニム積",
      fields: [strsField("a", "a", `0〜64 個の ${VALUES_U}`), strsField("b", "b", `0〜64 個の ${VALUES_U}`)],
      stageNote: "Karatsuba 法を nimber の体で行う（足し算は xor、掛け算は nim 積）。短いほうが 32 項以下なら素朴な積",
      resultLabels: {c: "c（nimber）"},
      examples: [
        {name: "C++ の使用例（1 2 3 と 2 1）", input: {a: S([1, 2, 3]), b: S([2, 1])}},
        {name: "大きな nimber", input: {a: S(["18446744073709551615", "9223372036854775808"]), b: S(["4294967296", "3"])}},
        {name: "33 項どうし（Karatsuba の 1 段）", input: {a: range(0, 33).map(i => String(i * 37 + 1)), b: range(0, 33).map(i => String(1000 - i * 29))}},
      ],
      points: ["nimber は足し算が xor、掛け算が nim 積の体 GF(2^64) です。引き算も xor なので、Karatsuba の middle − low − high は xor になります。",
        "nim 積は 64 ビットを半分ずつに分け、(a1·D + a0)(b1·D + b0) を D² = D + D/2 で組み立てる再帰で、8 ビット以下は表を引きます。",
        "整数ではないのであふれはありません。"],
      omissions: ["各列は 64 個まで（再帰は 1 段）にしています。"],
    }),
    variant(CP, "middle_product", G_MID, {
      title: "中間積 middle_product", keywords: "middle product 中間積 窓 内積 反転 transposed",
      fields: [strsField("a", "a", `0〜48 個の ${I32}。`), strsField("b", "b（窓）", "1〜|a| 個（空や |a| より長いと invalid_argument）。"), MOD],
      stageNote: "b を反転して a と通常の積を取り、添字 |b| − 1〜|a| − 1 を取り出す",
      resultLabels: {h: "h[k] = Σ_i a[k + i]·b[i]"},
      examples: [
        {name: "C++ の使用例（1 2 3 4 と 2 1）", input: {a: S([1, 2, 3, 4]), b: S([2, 1]), mod: "998244353"}},
        {name: "窓が a と同じ長さ（内積 1 個）", input: {a: S([1, 2, 3]), b: S([4, 5, 6]), mod: "998244353"}},
        {name: "mod 17 の長さの上限（length_error の手前）", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8, 9]), b: S([1, 1, 1, 1, 1, 1, 1, 1]), mod: "17"}},
      ],
      points: ["h[k] = Σ_i a[k + i]·b[i] は、b を反転した列との積の添字 |b| − 1 + k の係数です。",
        "全長の積を作ってから両端を捨てるので、無駄はあっても既存の積（短ければ素朴、長ければ NTT）だけで書けます。",
        "転置原理では、多項式の積の転置が中間積になります（多点評価などで使う）。"],
      omissions: ["列は 48 個までにしています。"],
    }),
    variant(CP, "fast_middle_product", G_MID, {
      title: "長さ |a| の巡回積で求める中間積 fast_middle_product", keywords: "fast middle product 中間積 巡回 cyclic NTT 回り込み",
      fields: [strsField("a", "a", `0〜48 個の ${I32}。`), strsField("b", "b（窓）", "1〜|a| 個。"), MOD],
      stageNote: "出力の個数か |b| が 16 以下なら直接内積。そうでなければ |a| 以上の 2 冪の長さで巡回積を取り、回り込みの影響がない部分を写す",
      resultLabels: {h: "h[k]"},
      examples: [
        {name: "C++ の使用例（1 2 3 4 5 と 2 1）", input: {a: S([1, 2, 3, 4, 5]), b: S([2, 1]), mod: "998244353"}},
        {name: "40 項と 20 項（巡回積を使う）", input: {a: range(0, 40).map(i => String((i * 7) % 23)), b: range(0, 20).map(i => String((i * 3) % 5 + 1)), mod: "998244353"}},
        {name: "mod 97 の上限 |a| = 32（出力 16 個なので直接）", input: {a: range(0, 32).map(i => String(i)), b: range(0, 17).map(() => "1"), mod: "97"}},
      ],
      points: ["長さ L ≥ |a| の巡回積では、添字 t の値に t + L の値が回り込みます。全長は |a| + |b| − 1 < L + |b| なので、回り込むのは添字 |b| − 2 以下だけです。",
        "欲しいのは添字 |b| − 1〜|a| − 1 なので、長さ |a| 程度の NTT 1 組で済み、全長の積（middle_product）より短い変換で求まります。",
        "|a| が NTT の上限を超えると length_error です。"],
      omissions: ["列は 48 個までにしています。巡回積の値は定義どおりの和で求めます。"],
    }),
    variant(CP, "convolution_large", G_NTT, {
      title: "NTT の上限を超える畳み込み convolution_large", keywords: "convolution large ブロック 分割 巨大 NTT 上限 block_size",
      fields: [strsField("a", "a", `0〜40 個の ${I32}。`), strsField("b", "b", "0〜40 個。"), strField("block", "block_size", "正の 2 冪で fps_max_size 以下（17 なら 8、97 なら 16）。違えば invalid_argument。"), MOD],
      stageNote: "a と b を block_size ごとに区切り、ブロック対ごとの積を結果の対応する位置へ足す",
      resultLabels: {c: "c mod p"},
      examples: [
        {name: "C++ の使用例（1 が 20 個どうし、mod 17、block 8）", input: {a: Array(20).fill("1"), b: Array(20).fill("1"), block: "8", mod: "17"}},
        {name: "block 4 で 10 項と 6 項", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8, 9, 10]), b: S([1, -1, 2, -2, 3, -3]), block: "4", mod: "998244353"}},
        {name: "block が列より長い（1 回の積）", input: {a: S([1, 2, 3]), b: S([4, 5]), block: "16", mod: "998244353"}},
      ],
      points: ["(Σ_i A_i·X^(iB))(Σ_j B_j·X^(jB)) = Σ_{i,j} A_i·B_j·X^((i+j)B) なので、ブロック対の積を (i + j)·B の位置に足せば全体の積です。",
        "各ブロック対の積は NTT の上限に収まるので、結果が上限を超える長さでも計算できます。時間は (N/B)(M/B)·B log B です。",
        "既定の block_size は fps_max_size（998244353 なら 2^22）です。"],
      omissions: ["列は 40 個までにしています。"],
    }),
    variant(CP, "multidimensional_convolution", G_RING, {
      title: "多次元の畳み込み multidimensional_convolution", keywords: "multidimensional convolution 多次元 テンソル Kronecker 埋め込み 2次元 畳み込み",
      fields: [strsField("ashape", "a の形（各次元の長さ）", "0〜3 次元、各 0〜6（0 は invalid_argument）。空なら 0 次元。"), strsField("a", "a（行優先）", `形の積の個数の ${I32}（36 個まで）。`),
        strsField("bshape", "b の形", "a と同じ次元数（違えば invalid_argument）。"), strsField("b", "b（行優先）", "形の積の個数。"), MOD],
      stageNote: "結果の形 a + b − 1 の行優先の歩幅で a・b を 1 次元へ置き、1 次元の畳み込みで多次元の積を作る（Kronecker 置換）",
      resultLabels: {shape: "結果の形", coefficients: "係数（行優先）"},
      examples: [
        {name: "C++ の使用例（2×2 と 1×2）", input: {ashape: S([2, 2]), a: S([1, 2, 3, 4]), bshape: S([1, 2]), b: S([1, 1]), mod: "998244353"}},
        {name: "2×3 と 2×2", input: {ashape: S([2, 3]), a: S([1, 2, 3, 4, 5, 6]), bshape: S([2, 2]), b: S([1, 0, 0, 1]), mod: "998244353"}},
        {name: "3 次元 2×2×2 どうし", input: {ashape: S([2, 2, 2]), a: S([1, 1, 1, 1, 1, 1, 1, 1]), bshape: S([2, 2, 2]), b: S([1, 2, 3, 4, 5, 6, 7, 8]), mod: "998244353"}},
        {name: "0 次元（スカラー）", input: {ashape: [], a: S([6]), bshape: [], b: S([7]), mod: "998244353"}},
      ],
      points: ["結果の形 s_d = a_d + b_d − 1 の行優先の歩幅で置くと、添字の和が各次元で s_d 未満なので繰り上がりが起きず、1 次元の積の係数がそのまま多次元の積の係数になります。",
        "結果の要素数（形の積）が NTT の上限を超えると length_error です。巡回の積が欲しいときは multidimensional_cyclic_convolution を使います。"],
      omissions: ["3 次元まで、各軸 6 まで、各テンソル 36 個までにしています。"],
    }),
    variant(CP, "multidimensional_cyclic_convolution", G_RING, {
      title: "多次元の巡回畳み込み multidimensional_cyclic_convolution", keywords: "multidimensional cyclic convolution 巡回 テンソル Z/s 多次元",
      fields: [strsField("shape", "形（各軸の長さ）", "0〜3 次元、各 0〜6。"), strsField("a", "a（行優先）", "形の積の個数。"), strsField("b", "b（行優先）", "形の積の個数。"), MOD],
      stageNote: "通常の多次元の積を作り、各軸の添字を軸の長さで割った余りの位置へ足し込む",
      resultLabels: {c: "c（行優先）"},
      examples: [
        {name: "C++ の使用例（2×2、b は 1 0 0 1）", input: {shape: S([2, 2]), a: S([1, 2, 3, 4]), b: S([1, 0, 0, 1]), mod: "998244353"}},
        {name: "1 次元の巡回（長さ 5）", input: {shape: S([5]), a: S([1, 2, 3, 4, 5]), b: S([0, 1, 0, 0, 0]), mod: "998244353"}},
        {name: "2×3", input: {shape: S([2, 3]), a: S([1, 2, 3, 4, 5, 6]), b: S([1, 1, 0, 0, 0, 1]), mod: "998244353"}},
      ],
      points: ["Z/s_0 × … × Z/s_(d−1) の上の畳み込みです。通常の積（形 2s − 1）を各軸で s で割った余りの位置へ足すと巡回の積になります。",
        "軸の長さは任意の正の数でよく、2 冪である必要はありません。"],
      omissions: ["3 次元まで、各軸 6 まで、36 個までにしています。"],
    }),
    variant(CP, "multiplicative_convolution", G_RING, {
      title: "添字の積の畳み込み multiplicative_convolution（mod 素数 p）", keywords: "multiplicative convolution 乗法 添字の積 原始根 離散対数 mod p",
      fields: [strsField("a", "a（長さは素数 p）", `1〜41 個の ${I32}。`), strsField("b", "b（a と同じ長さ）", "長さが違うか素数でなければ invalid_argument。"), MOD],
      stageNote: "添字 0 を先に処理し、残りの添字を原始根 g の指数に並べ替えて、指数の和の畳み込み（mod p − 1 で折り返す）にする",
      resultLabels: {c: "c[k] = Σ_{i·j ≡ k} a[i]·b[j]"},
      examples: [
        {name: "C++ の使用例（p = 5、b は添字 1 だけ 1）", input: {a: S([1, 2, 3, 4, 5]), b: S([0, 1, 0, 0, 0]), mod: "998244353"}},
        {name: "p = 7", input: {a: S([1, 1, 1, 1, 1, 1, 1]), b: S([0, 1, 2, 3, 4, 5, 6]), mod: "998244353"}},
        {name: "p = 37（指数の積を NTT で）", input: {a: range(0, 37).map(i => String(i % 4)), b: range(0, 37).map(i => String(i % 3)), mod: "998244353"}},
      ],
      points: ["i·j ≡ 0 になるのは i = 0 か j = 0 のときだけなので、c[0] = a[0]·Σb + b[0]·Σa − a[0]·b[0] と先に求めます。",
        "残りは i = g^e と書けば i·j = g^(e + e') なので、指数についての長さ p − 1 の巡回畳み込みです（離散対数で積を和に変える）。",
        "指数の畳み込みは長さ p − 1 の通常の積（短ければ素朴、長ければ NTT）を mod p − 1 で折り返します。NTT の長さを超えると length_error です（mod 17 では p − 1 ≤ 8 程度まで）。"],
      omissions: ["p は 41 までにしています。"],
    }),
    variant(CP, "relaxed_convolution", G_MID, {
      title: "オンライン（Relaxed）畳み込み RelaxedConvolution", keywords: "relaxed online convolution オンライン 畳み込み 自己依存 半オンライン append",
      fields: [strField("terms", "項数 terms", "0〜40（fps_max_size を超えると length_error。17 なら 8、97 なら 16）。"), MOD],
      ops: {append: OPS([["a", "a_t"], ["b", "b_t"]], "append(a_t, b_t) → c_t")},
      addHint: "append a b を 1 行ずつ。terms 回を超えると length_error。",
      stageNote: "c_t を予約済みの和 + a_t·b_0 + a_0·b_t で返し、t + 1 を割り切る 2 冪の大きさのブロックの積を後の項へ予約する",
      resultLabels: {c: "c_0, c_1, …"},
      examples: [
        {name: "C++ の使用例（(1,4), (2,5), (3,6)）", input: {terms: "3", mod: "998244353", ops: [["append", 1, 4], ["append", 2, 5], ["append", 3, 6]]}},
        {name: "8 項（ブロックの予約が見える）", input: {terms: "8", mod: "998244353", ops: range(0, 8).map(i => ["append", i + 1, 1])}},
        {name: "満杯の後の append（mod 17、2 項）", input: {terms: "2", mod: "17", ops: [["append", 1, 1], ["append", 2, 3], ["append", 5, 5]]}},
      ],
      points: ["c_t には a_t と b_t が必要ですが、それ以外の項 a_i·b_j（i, j ≥ 1）は前もって計算して sums に予約しておけます。前の出力を次の入力に使う自己依存の級数（例：f = 1 + x·f²）で使います。",
        "t + 1 が 2^k で割り切れるたびに、大きさ 2^k のブロックどうしの積をまとめて予約します。各添字対はちょうど 1 回だけ数えられ、全体で O(N log² N) です。"],
      omissions: ["項数は 40 まで、append は 40 回までにしています。ブロックの積の値は定義どおりの和で求めます。"],
      answerHeads: ["append", "c_t"],
    }),
    variant(CP, "transposed_convolution", G_MID, {
      title: "転置原理：固定した核の畳み込みとその転置 TransposedConvolutionPlan", keywords: "transposed convolution 転置原理 transpose 固定 核 kernel 前計算 スペクトル",
      fields: [strsField("kernel", "核 kernel", `1〜16 個の ${I32}（空は invalid_argument）。`), strField("inputSize", "input_size", "1〜16（0 は invalid_argument）。"),
        strField("outputSize", "output_size", "0〜|kernel| + input_size − 1（超えると invalid_argument）。"),
        choiceField("op", "呼ぶ関数", [["apply", "apply(x)：M·x"], ["transpose", "transpose(weights)：M^T·weights"]]), strsField("vector", "x または weights", "apply なら input_size 個、transpose なら output_size 個。"), MOD],
      stageNote: "核を 0 埋めして NTT したスペクトルを前計算し、apply は各点積、transpose は添字を反転したスペクトルとの各点積をとって逆変換する",
      resultLabels: {c: "戻り値"},
      examples: [
        {name: "C++ の使用例（核 1 2、3×3、apply(3 4 5)）", input: {kernel: S([1, 2]), inputSize: "3", outputSize: "3", op: "apply", vector: S([3, 4, 5]), mod: "998244353"}},
        {name: "C++ の使用例（同じ plan の transpose(7 8 9)）", input: {kernel: S([1, 2]), inputSize: "3", outputSize: "3", op: "transpose", vector: S([7, 8, 9]), mod: "998244353"}},
        {name: "核 3 項、input 4、output 6（全長）", input: {kernel: S([1, -1, 2]), inputSize: "4", outputSize: "6", op: "transpose", vector: S([1, 0, 0, 0, 0, 1]), mod: "998244353"}},
      ],
      points: ["apply は M[r][c] = kernel[r − c] の行列（Toeplitz）を掛けることで、通常の積の先頭 output_size 個です。",
        "転置 M^T·w は (M^T w)[c] = Σ_r kernel[r − c]·w[r] で、相関（片方を反転した積）になります。スペクトルの添字を i → −i にするのは、核を反転して読むことに当たります。",
        "転置原理：線形写像を計算する手順を逆にたどると、同じ計算量で転置写像が計算できます。多点評価の高速化などで使います。"],
      omissions: ["核とベクトルは 16 個までにしています。変換の値は定義どおりの和で求めます。"],
    }),
    variant(CP, "chirp_z", G_MID, {
      title: "Chirp-Z 変換（等比数列の点での多点評価）chirp_z", keywords: "chirp z transform 等比数列 多点評価 bluestein 二項 triangle",
      fields: [strsField("f", "f の係数（昇冪）", `0〜16 個の ${I32}。`), strField("start", "start", I32), strField("ratio", "ratio", `${I32}。法で 0 なら特別扱い。`),
        strField("count", "count（点の個数）", "0〜24。"), MOD],
      stageNote: "ik = C(i+k, 2) − C(i, 2) − C(k, 2) で r^(ik) を分解し、f(s·r^k) を 1 回の畳み込みにする",
      resultLabels: {c: "f(start·ratio^k)"},
      examples: [
        {name: "C++ の使用例（1 + 2x + x²、start 1、ratio 2、3 点）", input: {f: S([1, 2, 1]), start: "1", ratio: "2", count: "3", mod: "998244353"}},
        {name: "ratio = 0（2 点目以降は f(0)）", input: {f: S([5, 1, 1]), start: "3", ratio: "0", count: "4", mod: "998244353"}},
        {name: "mod 17 で 1 の 4 乗根の点（DFT）", input: {f: S([1, 2, 3, 4]), start: "1", ratio: "13", count: "4", mod: "17"}},
      ],
      points: ["f(s·r^k) = Σ_i f_i s^i r^(ik) で、ik = C(i + k, 2) − C(i, 2) − C(k, 2) を使うと r^(ik) = r^C(i+k,2) / (r^C(i,2)·r^C(k,2)) です。",
        "係数を f_i s^i / r^C(i,2) にして反転し、r^C(t,2) の列と掛けると、添字 |f| − 1 + k が k 番目の点の和になります。count 点を 1 回の畳み込みで O((N + M) log) です。",
        "ratio ≡ 0 なら 2 点目以降はすべて 0 なので f(0)、最初の点だけ Horner 法で f(start) を求めます。"],
      omissions: ["係数は 16 個、点は 24 個までにしています。"],
    }),
  ];

  const TRANSFORM_MODES = !CT ? [] : [
    variant(CT, "ntt64", G_NTT, {
      title: "64 ビットの NTT（Goldilocks 素数 2^64 − 2^32 + 1）ntt64", keywords: "ntt64 goldilocks 64bit NTT 2^64-2^32+1 128bit 剰余",
      fields: [choiceField("op", "呼ぶ関数", [["transform", "ntt64(a, inverse)：変換"], ["convolution", "convolution_ntt64(a, b)：畳み込み"]]),
        strsField("a", "a", `0〜16 個の ${VALUES_U}（変換は 2 冪の長さ）。`), strsField("b", "b（畳み込みのとき）", "0〜16 個。"), INVERSE],
      stageNote: "法 p = 2^64 − 2^32 + 1、原始根 7 で、ビット反転と長さ 2, 4, … のバタフライ。128 ビットの積は 2^64 ≡ 2^32 − 1 を使って割り算なしで縮める",
      resultLabels: {a: "変換後の列", c: "c mod p"},
      examples: [
        {name: "C++ の使用例（convolution_ntt64(p − 1, 2 と 2, 3)）", input: {op: "convolution", a: S(["18446744069414584320", "2"]), b: S([2, 3]), inverse: "0"}},
        {name: "変換（1 2 3 4）", input: {op: "transform", a: S([1, 2, 3, 4]), b: [], inverse: "0"}},
        {name: "逆変換で元に戻る", input: {op: "transform", a: S(["10", "18446181119461163007", "18446744069414584319", "562949953421310"]), b: [], inverse: "1"}},
      ],
      points: ["p − 1 = 2^32·(2^32 − 1) なので長さ 2^32 までの NTT ができ、係数が 2^64 近くまでの値を 1 つの素数で扱えます。",
        "2^64 ≡ 2^32 − 1、2^96 ≡ −1（mod p）を使うと、128 ビットの積を足し算・引き算だけで縮められます（GCC/Clang の unsigned __int128）。",
        "法以上の uint64_t（p〜2^64 − 1）は最初に p を引いてから変換します。"],
      omissions: ["16 個までにしています。値は BigInt で直接 mod p を計算します（縮め方の途中の値は表示しない）。"],
    }),
    variant(CT, "ntt_avx2", G_NTT, {
      title: "AVX2 の NTT ntt_avx2（8 個ずつまとめる）", keywords: "ntt avx2 simd montgomery モンゴメリ 8 lanes ベクトル化",
      fields: [strsField("a", "a（2 冪の長さ）", `0〜32 個の ${I32}。`), MOD, INVERSE,
        choiceField("force", "force_scalar", [["0", "false（AVX2 が使えれば使う）"], ["1", "true（いつもスカラー版の ntt）"]])],
      stageNote: "値を Montgomery 形（x·2^32 mod p）にしてビット反転し、半分の長さが 8 以上の段は 8 組のバタフライを 1 回の AVX2 命令列で計算する",
      resultLabels: {a: "変換後の列（ntt と同じ）"},
      examples: [
        {name: "C++ の使用例（ntt_avx2<17, 3>、1 2 3 4）", input: {a: S([1, 2, 3, 4]), mod: "17", inverse: "0", force: "0"}},
        {name: "長さ 32（8 個ずつの段がある）", input: {a: range(0, 32).map(i => String(i)), mod: "998244353", inverse: "0", force: "0"}},
        {name: "force_scalar = true", input: {a: S([1, 2, 3, 4]), mod: "17", inverse: "0", force: "1"}},
      ],
      points: ["Montgomery 乗算は a·b·2^(−32) mod p を、32 ビットの積と足し算・シフトだけで（割り算なしに）計算します。値を x·2^32 で持てば積も同じ形のままです。",
        "8 個の 32 ビット整数を 1 つの 256 ビットのレジスタに入れ、8 組のバタフライを同時に計算します。半分の長さが 8 未満の初めの段はスカラーのループです。",
        "結果は ntt と同じです。AVX2 は実行時に CPU を調べて使い（法は 2^30 未満）、使えない CPU や force_scalar = true では通常の ntt を呼びます。"],
      omissions: ["32 個までにしています。図はいつも AVX2 が使える CPU として描きます。値は BigInt で計算し、レジスタの中の並びは表示しません。"],
    }),
    variant(CT, "ntt_doubling", G_NTT, {
      title: "NTT の長さの倍化 ntt_doubling", keywords: "ntt doubling 倍化 長さ 2 倍 変換 再利用 0埋め",
      fields: [strsField("a", "ntt(f) の値（長さ n は 2 冪）", `0〜16 個の ${I32}（2n が法の上限を超えると length_error）。`), MOD],
      stageNote: "逆変換で係数に戻し、ζ^i（ζ は 1 の原始 2n 乗根）を掛けて順変換したものを奇数番目として、入力と交互に並べる",
      resultLabels: {a: "長さ 2n の変換"},
      examples: [
        {name: "C++ の使用例（ntt<17>({1, 2}) = 3 16 を倍化）", input: {a: S([3, 16]), mod: "17"}},
        {name: "長さ 4 → 8", input: {a: S([10, 6, 15, 7]), mod: "17"}},
        {name: "998244353 で長さ 8 → 16", input: {a: S([1, 2, 3, 4, 5, 6, 7, 8]), mod: "998244353"}},
      ],
      points: ["長さ 2n の変換の偶数番目 f(ω^(2k)) は長さ n の変換そのもの、奇数番目は f(ζ·ω^(2k)) = (f_i·ζ^i の長さ n の変換) です。",
        "Newton 法などで長さを倍々にするとき、前の変換を再利用して長さ n の変換 2 回で済ませられます。"],
      omissions: ["16 個までにしています。変換の値は定義どおりの和で求めます。"],
    }),
    variant(CT, "rader_fft", G_FFT, {
      title: "素数の長さの FFT（Rader 法）rader_fft", keywords: "rader fft 素数長 原始根 巡回畳み込み DFT",
      fields: [strField("a", "a（実部,虚部 を空白区切り）", "長さは素数（2, 3, 5, 7, 11, 13）。素数でなければ invalid_argument。"), INVERSE],
      stageNote: "添字 1〜n − 1 を原始根 g の冪に並べると DFT が長さ n − 1 の巡回畳み込みになるので、それを 2 冪の FFT で計算する",
      resultLabels: {a: "A[k]（近似値）"},
      examples: [
        {name: "C++ の使用例（1 2 3）", input: {a: "1 2 3", inverse: "0"}},
        {name: "長さ 5 の逆変換", input: {a: "15 -2.5,-3.440955 -2.5,-0.812299 -2.5,0.812299 -2.5,3.440955", inverse: "1"}},
        {name: "長さ 7 の複素数", input: {a: "1,1 0,2 -1,0 3,-1 2,2 0,0 -2,1", inverse: "0"}},
      ],
      points: ["n が素数なら 1〜n − 1 は原始根 g の冪 g^e で表せ、jk = g^(e + e') です。A[g^e] − a[0] = Σ_e' a[g^(−e')]·w^(g^(e − e')) は e の巡回畳み込みになります。",
        "長さ n − 1 の巡回畳み込みを、長さ 2(n − 1) − 1 以上の 2 冪の FFT で通常の積として計算し、後半を前に折り返します。O(n log n)。"],
      omissions: ["長さは 13 まで、各成分は ±10^6 までにしています。図の三角関数は JS の Math を使います。"],
    }),
    variant(CT, "bluestein_fft", G_FFT, {
      title: "任意の長さの FFT（Bluestein 法）bluestein_fft", keywords: "bluestein fft chirp z 任意長 畳み込み DFT",
      fields: [strField("a", "a（実部,虚部 を空白区切り）", "0〜12 個。どの長さでもよい。"), INVERSE],
      stageNote: "jk = (j² + k² − (k − j)²)/2 で DFT を chirp exp(πij²/n) との畳み込みに変え、2 冪の FFT で計算する",
      resultLabels: {a: "A[k]（近似値）"},
      examples: [
        {name: "C++ の使用例（1 2 3）", input: {a: "1 2 3", inverse: "0"}},
        {name: "長さ 6", input: {a: "1 2 3 4 5 6", inverse: "0"}},
        {name: "長さ 5 の逆変換", input: {a: "1,0 0,1 -1,0 0,-1 2,2", inverse: "1"}},
      ],
      points: ["w^(jk) = w^(j²/2)·w^(k²/2)·w^(−(k−j)²/2) なので、A[k] = chirp[k]·Σ_j (a[j]·chirp[j])·conj(chirp[k − j]) という畳み込みです。",
        "j² は 2n で割った余りを使うので、角度が大きくなりすぎず精度が落ちません。2n − 1 以上の 2 冪の FFT 3 回で O(n log n) です。"],
      omissions: ["長さは 12 まで、各成分は ±10^6 までにしています。図の三角関数は JS の Math を使います。"],
    }),
    variant(CT, "fwht", G_SET, {
      name: "fwht", title: "Walsh–Hadamard 変換 fwht", keywords: "fwht walsh hadamard transform xor 変換 アダマール",
      fields: [strsField("a", "f（長さは正の 2 冪）", "1〜16 個の long long（0 や 2 冪でない長さは invalid_argument）。"), INVERSE],
      stageNote: "ビットごとに、そのビットだけ違う組 (low, high) を (low + high, low − high) に置き換える（逆変換は各段で 2 で割る）",
      resultLabels: {a: "変換後の列"},
      examples: [
        {name: "C++ の使用例（1 2 3 4）", input: {a: S([1, 2, 3, 4]), inverse: "0"}},
        {name: "C++ の使用例の逆変換（10 −2 −4 0）", input: {a: S([10, -2, -4, 0]), inverse: "1"}},
        {name: "長さ 8", input: {a: S([1, 0, 0, 0, 0, 0, 0, 1]), inverse: "0"}},
      ],
      points: ["F[k] = Σ_j (−1)^popcount(j & k)·f[j]。各ビットの段で 2 点の和と差を取るだけで O(N log N) です。",
        "2 回変換すると N 倍になるので、逆変換は各段で 2 で割ります。整数型では割り切れなければ domain_error、和・差が範囲を超えれば overflow_error です。"],
      omissions: ["16 個までにしています。"],
    }),
    variant(CT, "bitwise_convolution", G_SET, {
      title: "AND・OR・XOR の畳み込み bitwise_*_convolution", keywords: "bitwise convolution and or xor 畳み込み ゼータ メビウス アダマール 集合",
      fields: [choiceField("op", "演算", [["and", "bitwise_and_convolution"], ["or", "bitwise_or_convolution"], ["xor", "bitwise_xor_convolution"]]),
        strsField("a", "a（長さは正の 2 冪）", "1〜16 個の long long。"), strsField("b", "b（a と同じ長さ）", "長さが違えば invalid_argument。")],
      stageNote: "AND は上位集合のゼータ変換、OR は部分集合のゼータ変換、XOR は Walsh–Hadamard 変換で各点積にし、逆変換で戻す",
      resultLabels: {h: "h[k] = Σ_{i op j = k} a[i]·b[j]"},
      examples: [
        {name: "C++ の使用例（XOR、1 2 と 3 4）", input: {op: "xor", a: S([1, 2]), b: S([3, 4])}},
        {name: "C++ の使用例（AND、1 2 と 3 4）", input: {op: "and", a: S([1, 2]), b: S([3, 4])}},
        {name: "OR、長さ 8", input: {op: "or", a: S([1, 1, 0, 0, 1, 0, 0, 0]), b: S([0, 1, 1, 0, 0, 0, 0, 1])}},
      ],
      points: ["上位集合の和 F[S] = Σ_{T ⊇ S} f[T] では、i & j ⊇ S ⟺ i ⊇ S かつ j ⊇ S なので、AND 畳み込みが各点積になります（OR は部分集合の和で同様）。",
        "XOR は Walsh–Hadamard 変換で (−1)^popcount の符号が i ^ j で掛け算になることを使います。どれも O(N log N)。",
        "整数型では途中の値が範囲を超えると overflow_error、XOR の逆変換が割り切れなければ domain_error です。"],
      omissions: ["16 個までにしています。"],
    }),
  ];

  // ---- 共通の入口の 2 件（他のページの計算モデルを使う）--------------------------------------
  const STAGE = {initial: "準備", "a-zeta": "A のゼータ", "b-zeta": "B のゼータ", product: "要素積", "h-mobius": "逆変換", done: "完了"};
  function gcdLcmPanels(f) {
    const op = f.operation, panels = [];
    const row = (title, values, id) => {
      const hot = [], states = values.map((_, i) => (i === 0 ? "outside" : ""));
      if (op && (op.kind === "add" || op.kind === "subtract") && f.active === id) { hot.push(op.source, op.target); states[op.source] = "now"; states[op.target] = "changed"; }
      if (op && op.kind === "multiply") { hot.push(op.target); states[op.target] = id === "h" ? "changed" : "now"; }
      return strip(title, values.map(String), {labels: values.map((_, i) => String(i)), states, hot});
    };
    panels.push(row("A（ゼータ変換の後は A'）", f.a, "a"), row("B（ゼータ変換の後は B'）", f.b, "b"), row("C（要素積 → 逆変換 → 結果）", f.h, "h"));
    const hist = f.history.slice(-12).map(h => [STAGE[h.stage] || h.stage, h.p ?? "—", h.kind === "multiply" ? `${h.target}` : `${h.source} → ${h.target}`,
      h.kind === "add" ? `+ ${h.value}` : h.kind === "subtract" ? `− ${h.value}` : `= ${h.value}`, String(h.after)]);
    panels.push(table(`更新の記録（最後の 12 件。全 ${f.history.length} 件）`, ["段", "p", "添字", "操作", "後"], hist, {hot: last(hist), place: "details", empty: "まだ更新していません。"}));
    return panels;
  }
  const SHARED_MODES = [];
  if (AC) SHARED_MODES.push({
    id: "gcd_lcm_convolution", menuGroup: G_RING, legend: [["now", "読む値"], ["changed", "この手順で更新した値"], ["outside", "添字 0（触れない）"]],
    title: "GCD・LCM 畳み込み（共通の入口）gcd_convolution / lcm_convolution", keywords: "gcd lcm convolution 最大公約数 最小公倍数 畳み込み ゼータ メビウス 共通入口",
    doc: docs("gcd_lcm_convolution"), source: code("gcd_lcm_convolution"),
    fields: [choiceField("kind", "関数", [["gcd", "gcd_convolution（倍数のゼータ・メビウス）"], ["lcm", "lcm_convolution（約数のゼータ・メビウス）"]]),
      strsField("a", "a[1], a[2], …", "0〜12 個の long long（添字 0 は使わない）。"), strsField("b", "b[1], b[2], …", "0〜12 個。")],
    stageNote: "A と B をゼータ変換（GCD は倍数、LCM は約数）→ 同じ添字どうしを掛ける → メビウス変換で「ちょうど」に戻す",
    resultLabels: {values: "c[1], c[2], …"},
    examples: [
      {name: "C++ の使用例（GCD、a[1..2] = 1 2、b[1..2] = 3 4）", input: {kind: "gcd", a: S([1, 2]), b: S([3, 4])}},
      {name: "GCD（1〜6 と 6〜1）", input: {kind: "gcd", a: S([1, 2, 3, 4, 5, 6]), b: S([6, 5, 4, 3, 2, 1])}},
      {name: "LCM（1〜6 と 6〜1）", input: {kind: "lcm", a: S([1, 2, 3, 4, 5, 6]), b: S([6, 5, 4, 3, 2, 1])}},
    ],
    points: ["convolution/gcd_lcm_convolution.hpp は高度な数論（3.14）の gcd_convolution・lcm_convolution をそのまま読み込む共通の入口です。添字は 1 始まりで、0 は使いません。",
      "倍数（約数）ゼータ変換で「GCD が k の倍数（LCM が k の約数）」の組の和になり、各点積の後のメビウス変換で「ちょうど k」に分けます。O(N log log N)。",
      "同じ図解は高度な数論のページにもあり、そちらでは法（mod 型）も選べます。"],
    omissions: ["要素は 12 個まで、係数は long long（法なし）にしています。"],
    run(input) {
      const kind = input.kind === "lcm" ? "lcm" : "gcd", raw = {mode: kind, modulus: "0", focus: 12};
      for (const key of ["a", "b"]) raw[key] = (Array.isArray(input[key]) ? input[key] : []).join(" ");
      const {config, frames} = AC.run(raw);
      const end = frames[frames.length - 1], out = end.output.slice(1);
      const steps = frames.map((f, i) => ({title: f.title, detail: f.description, op: i ? 0 : -1, state: {phase: f.phase, ...(f.p ? {p: f.p} : {})}, panels: gcdLcmPanels(f, config)}));
      return {steps, answers: {}, result: {values: out.length ? out.join(" ") : "（空）"}};
    },
    draw: drawPanels,
  });
  if (VM) SHARED_MODES.push({
    id: "min_plus_convolution", menuGroup: G_RING, legend: CV_LEGEND, answerHeads: ["操作", "戻り値"],
    title: "Min-Plus 畳み込み（共通の入口）min_plus_convolution_*", keywords: "min plus convolution 凸 凹 convex concave max plus 共通入口 tropical",
    doc: docs("min_plus_convolution"), source: code("min_plus_convolution"),
    fields: [choiceField("kind", "関数", [["arbitrary_convex", "min_plus_convolution_arbitrary_convex"], ["convex_arbitrary", "min_plus_convolution_convex_arbitrary"], ["convex_convex", "min_plus_convolution_convex_convex"],
      ["arbitrary_concave", "min_plus_convolution_arbitrary_concave"], ["concave_arbitrary", "min_plus_convolution_concave_arbitrary"], ["concave_concave", "min_plus_convolution_concave_concave"], ["max_plus_concave_concave", "max_plus_convolution_concave_concave"]]),
      numsField("a", "列 a", "1〜7 個の −99〜99。"), numsField("b", "列 b", "1〜7 個の −99〜99。")],
    stageNote: "c[k] = min_{i + j = k} a[i] + b[j]。片方が凸なら行列 a[i] + b[k − i] が単調で、凸どうしなら差分を併合するだけになる",
    resultLabels: {c: "戻り値 c"},
    examples: [
      {name: "C++ の使用例（凸 × 凸、0 1 4 と 0 2 7）", input: {kind: "convex_convex", a: [0, 1, 4], b: [0, 2, 7]}},
      {name: "任意 × 凸", input: {kind: "arbitrary_convex", a: [3, 0, 4], b: [0, 1, 4]}},
      {name: "凹 × 凹の max-plus", input: {kind: "max_plus_concave_concave", a: [0, 4, 6, 7], b: [1, 3, 4]}},
    ],
    points: ["convolution/min_plus_convolution.hpp は DP 最適化（3.12）の Min-Plus 畳み込みをそのまま読み込む共通の入口です。",
      "(min, +) では引き算ができないので FFT は使えません。代わりに凸・凹の形を使って、凸 × 凸は差分の併合で O(n + m)、任意 × 凸は単調性の分割統治で O((n + m) log) にします。",
      "同じ図解は DP 最適化のページにもあります。"],
    omissions: ["列は 7 個までにしています。凸・凹かは C++ は確かめず、図では前提を破ると注意を出します。"],
    run: input => VM.run("min_plus_convolution", input),
    draw: drawPanels,
  });

  const byId = Object.fromEntries([...CORE_MODES, ...PRODUCT_MODES, ...TRANSFORM_MODES, ...SHARED_MODES].map(m => [m.id, m]));
  const order = ["ntt", "convolution", "integer", "convolution_mod", "convolution_u64", "ntt64", "ntt_avx2", "ntt_doubling", "convolution_large",
    "fft-real", "fft-complex", "convolution-fft", "rader_fft", "bluestein_fft",
    "middle_product", "fast_middle_product", "transposed_convolution", "relaxed_convolution", "chirp_z",
    "karatsuba", "convolution_nimber", "multiplicative_convolution", "multidimensional_convolution", "multidimensional_cyclic_convolution", "gcd_lcm_convolution", "min_plus_convolution",
    "fwht", "bitwise_convolution"];
  const modes = order.map(id => byId[id]).filter(Boolean);
  Viewer.start({folder: "convolution", category: "convolution", categoryName: "畳み込み", groupId: "math", groupName: "数学", defaultMode: "ntt", modes});
})();
