// 線形漸化式・母関数（linear_recurrence）のうち、b_16_20・polynomial_extensions から移した 10 件の教材用モデル
// （漸化式の推定と第 N 項・P-recursive・EGF・係数抽出・有理母関数・多項式重みの等比和・Holonomic・Reeds–Sloane・
// SET/SEQ/CYC・連続する項）。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ linear_recurrence/*.hpp の C++ と同じ式・同じ順序・同じ分岐・同じ例外の条件で動かす（値は BigInt で持つ）。
// NTT で求める積の値は、同じ値を定義どおりの和で求める。部品は ../fps/polynomial_model.js の helpers。
//
//   LinearRecurrenceVariants.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const PM = typeof module !== "undefined" && module.exports ? require("../fps/polynomial_model.js") : root.FPSPolynomial;
  const {fail, thrown, S, join, range, field, nm, minus, inv, polyText, poly, prefix, trim, polyTrim, checkPrecision, inverses, multiply, productPrefix,
    polyAdd, evaluate, fpsInv, fpsLog, fpsExp, divmod, A, ints, sizeArg, choose, modVars, recorder, table, vars, big, toBig, I32_MIN, I32_MAX, U64_MAX} = PM.helpers;
  const show = (a, F) => (a.length ? polyText(a, F) : "0");
  const list = a => (a.length ? join(a) : "（空）");

  // ---- 共通の部品 ---------------------------------------------------------------------------
  // berlekamp_massey.hpp（emit があれば観測ごとの表を残す）
  function berlekampMassey(samples, F, emit) {
    const s = samples.map(x => nm(x, F));
    let connection = [1n], previous = [1n], length = 0, shift = 1, last = 1n;
    const rows = [];
    for (let index = 0; index < s.length; ++index) {
      let d = s[index];
      for (let j = 1; j <= length; ++j) d = (d + connection[j] * s[index - j]) % F.p;
      if (!d) { ++shift; rows.push([S(index), S(s[index]), "0", "そのまま", list(connection), S(length)]); continue; }
      const saved = connection.slice(), scale = d * inv(last, F) % F.p;
      while (connection.length < shift + previous.length) connection.push(0n);
      for (let j = 0; j < previous.length; ++j) connection[j + shift] = (connection[j + shift] - scale * previous[j] % F.p + F.p) % F.p;
      let how;
      if (length <= Math.floor(index / 2)) { length = index + 1 - length; previous = saved; last = d; shift = 1; how = "次数を増やして補正"; }
      else { ++shift; how = "同じ次数で補正"; }
      rows.push([S(index), S(s[index]), S(d), how, list(connection), S(length)]);
    }
    const c = range(0, length).map(j => minus(connection[j + 1], F));
    if (emit) emit("Berlekamp–Massey", "観測を 1 つずつ読み、今の接続多項式 C(x) で説明できるか（不一致量 δ）を調べます。δ ≠ 0 なら、前に失敗したときの式をずらして引いて直します。",
      {L: length}, [table("観測ごとの処理", ["i", "s[i]", "δ", "処理", "C（定数項から）", "L"], rows, {hot: rows.length ? [rows.length - 1] : []}),
        poly("c[j] = −C[j + 1]（直前の項から）", c)]);
    return c;
  }
  // kitamasa.hpp（X^n mod (X^d − c[0]X^(d−1) − … − c[d−1]) の係数 = 初期項への重み）
  function combine(a, b, c, F) {
    const d = c.length, product = Array(2 * d - 1).fill(0n);
    for (let i = 0; i < d; ++i) for (let j = 0; j < d; ++j) product[i + j] = (product[i + j] + a[i] * b[j]) % F.p;
    for (let i = product.length - 1; i >= d; --i) for (let j = 0; j < d; ++j) product[i - 1 - j] = (product[i - 1 - j] + product[i] * c[j]) % F.p;
    return product.slice(0, d);
  }
  function kitamasaCoefficients(c0, n, F, emit) {
    const c = c0.map(x => nm(x, F)), d = c.length;
    let result = Array(d).fill(0n), base = Array(d).fill(0n);
    result[0] = 1n % F.p;
    if (d === 1) base[0] = c[0]; else base[1] = 1n % F.p;
    const rows = [];
    let k = n, bit = 0, done = 0n;
    for (; k; k >>= 1n, ++bit) {
      if (k & 1n) { result = combine(result, base, c, F); done += 1n << BigInt(bit); }
      rows.push([S(bit), k & 1n ? "掛ける" : "—", S(done), list(result)]);
      if (k > 1n) base = combine(base, base, c, F);
    }
    if (emit) emit("Kitamasa：X^n の剰余", `X^${n} を特性多項式 X^d − c[0]X^(d−1) − … − c[d−1] で割った余りを二分累乗で求めます。余りの係数が初期項 a[0], …, a[d−1] への重みです。`,
      {n: S(n)}, [table("二分累乗", ["bit", "この bit", "進めた回数", "重み（a[0] から）"], rows, {hot: rows.length ? [rows.length - 1] : []}), poly("重み w", result)]);
    return result;
  }
  // fps/bostan_mori.hpp（emit があれば 1 回ごとの P・Q を表に残す）
  function bostanMori(numerator, denominator, k0, F, emit) {
    let p = polyTrim(numerator, F), q = polyTrim(denominator, F), k = k0;
    if (!q.length || !q[0]) thrown("domain_error", "Bostan–Mori には定数項が 0 でない分母が要ります");
    checkPrecision(Math.max(p.length, q.length), F, "P・Q の長さ");
    const rows = [[S(k), show(p, F), show(q, F)]];
    while (k && p.length) {
      const negative = q.map((x, i) => (i % 2 ? minus(x, F) : x)), s = multiply(p, negative, F), t = multiply(q, negative, F);
      const parity = Number(k & 1n);
      p = trim(s.filter((_, i) => i % 2 === parity)); q = trim(t.filter((_, i) => i % 2 === 0)); k >>= 1n;
      rows.push([S(k), show(p, F), show(q, F)]);
    }
    const value = p.length ? p[0] * inv(q[0], F) % F.p : 0n;
    if (emit) emit("Bostan–Mori", "P(x)Q(−x) / Q(x)Q(−x) の分母は偶数次だけになります。k の偶奇に合わせて分子の偶数次か奇数次を取り、k を半分にします。k = 0 で P(0)/Q(0) が答えです。",
      {k: S(k0)}, [table("k を半分にしていく", ["k", "P", "Q"], rows, {hot: [rows.length - 1]}), vars("答え", [[`[x^${k0}] P/Q`, S(value)]])]);
    return value;
  }
  // 入力：多項式のリスト（json の配列の配列）
  function polys(input, key, maxCount, maxLen, name, minCount = 0) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length < minCount || xs.length > maxCount) fail(`${name}は ${minCount}〜${maxCount} 個の多項式（整数の配列）の配列にしてください。`);
    return xs.map((p, i) => ints({p}, "p", maxLen, `${name}の ${i + 1} 番目`));
  }
  const u64 = (input, key, name) => big(input, key, 0n, U64_MAX, name);
  const ok = (raw, result, steps) => ({steps, answers: {}, result, raw});

  // ======== 1. 漸化式の推定と第 N 項（infer_nth.hpp = berlekamp_massey.hpp の linear_recurrence_from_prefix）=========
  function inferNth(input) {
    const F = field(input, true), s = ints(input, "samples", 16, "観測 samples"), n = u64(input, "n", "項番号 n");
    const {steps, emit} = recorder();
    const sn = s.map(x => nm(x, F));
    emit("入力", "先頭の観測 s[0], s[1], … から、それを満たす最短の線形漸化式を推定し、その式で第 n 項まで延ばします。素数の法が要ります。", {n: S(n)},
      [poly("観測 s（法で直した値）", sn), modVars(F)]);
    const raw = c => `${join(c)} | `;
    if (n < BigInt(s.length)) {
      const v = sn[Number(n)];
      emit("観測の範囲内", `n = ${n} は観測の範囲内なので、推定をせずに s[${n}] = ${v} を返します。`, {}, [poly("観測 s", sn, {hot: [Number(n)]})]);
      return ok(raw(berlekampMassey(s, F)) + S(v), {recurrence: "（推定しません）", value: S(v)}, steps);
    }
    const c = berlekampMassey(s, F, emit);
    if (!c.length) {
      emit("零列", "観測が空かすべて 0 なので漸化式は空で、0 を返します（零列として延ばします）。", {}, [poly("c", c)]);
      return ok(raw(c) + "0", {recurrence: "（空）", value: "0"}, steps);
    }
    const w = kitamasaCoefficients(c, n, F, emit);
    const initial = sn.slice(0, c.length);
    let value = 0n;
    for (let i = 0; i < c.length; ++i) value = (value + w[i] * initial[i]) % F.p;
    emit("重みと初期項の内積", `a[n] = Σ w[i]·s[i]（先頭 ${c.length} 項だけを初期値に使います）。`, {},
      [table("内積", ["i", "w[i]", "s[i]", "w[i]·s[i]"], range(0, c.length).map(i => [S(i), S(w[i]), S(initial[i]), S(w[i] * initial[i] % F.p)])), vars("答え", [[`a[${n}]`, S(value)]])]);
    return ok(raw(c) + S(value), {recurrence: join(c), value: S(value)}, steps);
  }

  // ======== 2. P-recursive 数列（p_recursive.hpp）==================================================================
  function pRecursive(input) {
    const F = field(input, true), initial = ints(input, "initial", 6, "初期値 initial"), p = polys(input, "p", 7, 6, "係数の多項式 p"), count = sizeArg(input, "count", 40, "項数 count");
    const {steps, emit} = recorder();
    emit("入力", "Σ_j p[j](t)·a[t + j] = 0（j = 0..r）から、a[t + r] = −Σ_{j<r} p[j](t)·a[t + j] / p[r](t) で先頭 count 項を順に作ります。", {count},
      [poly("initial", initial.map(x => nm(x, F))), table("p[j](t)（定数項から）", ["j", "p[j]", "式"], p.map((q, j) => [S(j), list(q.map(x => nm(x, F))), show(q.map(x => nm(x, F)), F)])), modVars(F)]);
    if (p.length < 2 || initial.length !== p.length - 1) thrown("invalid_argument", `p は 2 個以上で、initial の個数は p の個数 − 1 = ${Math.max(0, p.length - 1)} にします（今は ${initial.length} 個）`);
    const order = initial.length, result = Array(count).fill(0n);
    for (let i = 0; i < Math.min(count, order); ++i) result[i] = nm(initial[i], F);
    const ev = (q, index) => evaluate(q, BigInt(index) % F.p, F);
    const rows = [];
    for (let i = order; i < count; ++i) {
      const t = i - order;
      let sum = 0n;
      const parts = [];
      for (let j = 0; j < order; ++j) { const v = ev(p[j], t); sum = (sum + v * result[t + j]) % F.p; parts.push(`${v}·${result[t + j]}`); }
      const leading = ev(p[order], t);
      if (!leading) {
        emit(`t = ${t}：p[r](t) = 0`, `a[${i}] を求める割る数 p[${order}](${t}) が 0 になりました。`, {t}, [poly("a", result.slice(0, i))]);
        thrown("domain_error", `p[r](${t}) が 0 になり a[${i}] を割り出せません`);
      }
      result[i] = minus(sum, F) * inv(leading, F) % F.p;
      rows.push([S(t), parts.join(" + ") || "0", S(leading), S(result[i])]);
      emit(`t = ${t}：a[${i}] を求める`, `Σ_{j<r} p[j](${t})·a[${t} + j] = ${sum}、p[${order}](${t}) = ${leading} なので a[${i}] = −${sum}/${leading} = ${result[i]}。t は法 ${F.p} で割った余りで多項式に代入します。`,
        {t}, [poly("a", result.slice(0, i + 1), {hot: [i]}), table("作った項", ["t", "Σ p[j](t)·a[t+j]（j < r）", "p[r](t)", "a[t + r]"], rows, {hot: [rows.length - 1]})]);
    }
    if (count <= order) emit("初期値だけ", "count が r 以下なので、初期値の先頭 count 項を返します。", {}, [poly("a", result)]);
    return ok(join(result), {values: list(result)}, steps);
  }

  // ======== 3. 指数型母関数 EGF（egf.hpp）=========================================================================
  function egf(input) {
    const op = choose(input, "operation", ["multiply", "inv", "log", "exp", "to_ordinary", "from_ordinary"], "multiply", "関数");
    const F = field(input, op === "to_ordinary" || op === "from_ordinary");
    const a = ints(input, "a", 20, "a"), b = op === "multiply" ? ints(input, "b", 20, "b") : [];
    const {steps, emit} = recorder();
    const fact = m => { const v = [1n]; for (let i = 1; i < m; ++i) v.push(v[i - 1] * BigInt(i) % F.p); return v; };
    const toOrd = x => {
      if (BigInt(x.length) > F.p) thrown("domain_error", `長さ ${x.length} が法 ${F.p} を超え、${F.p}! の逆元がありません`);
      if (!x.length) return [];
      const iv = inverses(x.length - 1, F);
      let scale = 1n;
      return x.map((v, i) => { if (i) scale = scale * iv[i] % F.p; return nm(v, F) * scale % F.p; });
    };
    const fromOrd = x => {
      if (BigInt(x.length) > F.p) thrown("domain_error", `長さ ${x.length} が法 ${F.p} を超えます`);
      const f = fact(x.length);
      return x.map((v, i) => nm(v, F) * f[i] % F.p);
    };
    const conv = (title, from, to, label) => table(title, ["k", "k!", label[0], label[1]], from.map((v, k) => [S(k), S(fact(from.length)[k]), S(nm(v, F)), S(to[k])]));
    emit("入力", "EGF の配列 a は Σ a[k]·x^k/k! を表します（a[k] はラベルつきの大きさ k の数）。積・inv・log・exp は x^k の係数（a[k]/k!）に直してから FPS として計算し、最後に k! を掛けて EGF の配列に戻します。",
      {}, [poly("a", a.map(x => nm(x, F))), ...(op === "multiply" ? [poly("b", b.map(x => nm(x, F)))] : []), modVars(F)]);
    if (op === "to_ordinary" || op === "from_ordinary") {
      const r = op === "to_ordinary" ? toOrd(a) : fromOrd(a);
      emit(op === "to_ordinary" ? "k! で割る" : "k! を掛ける", op === "to_ordinary" ? "x^k の係数 a[k]/k! にします。1/k! は 1/1, 1/2, … の逆元を順に掛けて作ります。"
        : "x^k の係数に k! を掛けて EGF の配列にします。", {}, [conv("変換", a, r, op === "to_ordinary" ? ["a[k]", "a[k]/k!"] : ["x^k の係数", "×k!"]), poly("結果", r)]);
      return ok(join(r), {values: list(r)}, steps);
    }
    const n = sizeArg(input, "n", 16, "精度 n");
    checkPrecision(n, F);
    if (BigInt(n) > F.p) thrown("domain_error", `精度 ${n} が法 ${F.p} を超え、階乗の逆元がありません`);
    const pad = x => range(0, n).map(i => (i < x.length ? nm(x[i], F) : 0n));
    const oa = toOrd(pad(a)), ob = op === "multiply" ? toOrd(pad(b)) : [];
    emit("x^k の係数へ", `先頭 ${n} 項に切り（足りない分は 0）、a[k]/k! にします。`, {n},
      [conv("a の変換", pad(a), oa, ["a[k]", "a[k]/k!"]), ...(op === "multiply" ? [conv("b の変換", pad(b), ob, ["b[k]", "b[k]/k!"])] : [])]);
    let r;
    if (op === "multiply") r = productPrefix(oa, ob, n, F);
    else if (op === "inv") r = fpsInv(oa, n, F);
    else if (op === "log") r = fpsLog(oa, n, F);
    else r = fpsExp(oa, n, F);
    const name = {multiply: "積 A·B", inv: "1/A（fps_inv）", log: "log A（fps_log）", exp: "exp A（fps_exp）"}[op];
    emit(`FPS として ${name}`, op === "multiply" ? "x^k の係数どうしの積は、EGF では Σ C(k, i)·a[i]·b[k − i]（ラベルを 2 つの組に分ける数）に当たります。"
      : op === "inv" ? "定数項 a[0] ≠ 0 が要ります。" : op === "log" ? "定数項 a[0] = 1 が要ります。連結な構造の EGF を取り出す操作です。" : "定数項 a[0] = 0 が要ります。連結な成分を集めた構造（SET）の EGF です。",
      {}, [poly(name + " mod x^n", r)]);
    const back = fromOrd(r);
    emit("EGF の配列へ戻す", "x^k の係数に k! を掛けます。", {}, [conv("戻す", r, back, ["x^k の係数", "×k!"]), poly("結果", back)]);
    return ok(join(back), {values: list(back)}, steps);
  }

  // ======== 4. 係数抽出（coefficient_extraction.hpp）==============================================================
  function gfCoefficients(p, q, n, F) {
    checkPrecision(n, F);
    if (!n) return [];
    return productPrefix(p, fpsInv(q, n, F), n, F);
  }
  function coefficientExtraction(input) {
    const F = field(input), op = choose(input, "operation", ["coefficients", "product"], "coefficients", "関数");
    const {steps, emit} = recorder();
    if (op === "coefficients") {
      const p = ints(input, "p", 12, "分子 P"), q = ints(input, "q", 12, "分母 Q"), n = sizeArg(input, "n", 16, "項数 n");
      emit("入力", "P/Q を x^n で切った先頭 n 項を求めます（generating_function_coefficients）。Q[0] ≠ 0 が要ります。", {n},
        [poly("P", p.map(x => nm(x, F))), poly("Q", q.map(x => nm(x, F))), modVars(F)]);
      checkPrecision(n, F);
      if (!n) { emit("n = 0", "分母の条件を調べずに空の列を返します。", {}, [poly("結果", [])]); return ok("", {values: "（空）"}, steps); }
      const iq = fpsInv(q, n, F);
      emit("1/Q", `fps_inv(Q, ${n}) で 1/Q の先頭 ${n} 項を求めます。`, {}, [poly("1/Q mod x^n", iq)]);
      const r = productPrefix(p, iq, n, F);
      emit("P·(1/Q)", "P と 1/Q の積の先頭 n 項が答えです。Q·A = P の係数を比べる漸化式 A[t] = (P[t] − Σ Q[i]·A[t − i])/Q[0] と同じ値です。", {},
        [poly("P/Q mod x^n", r)]);
      return ok(join(r), {values: list(r)}, steps);
    }
    const factors = polys(input, "factors", 6, 8, "因子 factors"), degree = sizeArg(input, "degree", 16, "次数 degree");
    emit("入力", `有限個の多項式の積の x^${degree} の係数を求めます（product_coefficient）。各因子は先頭 degree + 1 項だけを使い、2 つずつ掛けて途中も degree + 1 項に切ります。`, {degree},
      [table("因子", ["i", "多項式"], factors.map((f, i) => [S(i), show(f.map(x => nm(x, F)), F)])), modVars(F)]);
    if (BigInt(degree) >= BigInt(F.fpsMax)) thrown("length_error", `degree ${degree} が fps_max_size = ${F.fpsMax} 以上です`);
    let level = factors.map(f => prefix(f, Math.min(f.length, degree + 1), F));
    if (!level.length) {
      const v = degree ? 0n : 1n;
      emit("因子がない", "空の積は 1 なので、x^0 の係数だけ 1 です。", {}, [vars("答え", [[`[x^${degree}]`, S(v)]])]);
      return ok(S(v), {value: S(v)}, steps);
    }
    let round = 0;
    while (level.length > 1) {
      const next = [];
      for (let i = 0; i < level.length; i += 2) {
        if (i + 1 === level.length) next.push(level[i]);
        else { const v = multiply(level[i], level[i + 1], F); next.push(v.length > degree + 1 ? v.slice(0, degree + 1) : v); }
      }
      level = next; ++round;
      emit(`${round} 段目：隣どうしを掛ける`, "隣り合う 2 つを掛けて degree + 1 項に切ります。余った 1 つはそのまま次の段へ送ります。", {round},
        [table("この段の多項式", ["i", "多項式"], level.map((f, i) => [S(i), show(f, F)]))]);
    }
    const v = degree < level[0].length ? level[0][degree] : 0n;
    emit("係数を読む", `残った 1 つの x^${degree} の係数が答えです。`, {}, [poly("積（先頭 degree + 1 項）", level[0], {hot: [degree]}), vars("答え", [[`[x^${degree}]`, S(v)]])]);
    return ok(S(v), {value: S(v)}, steps);
  }

  // ======== 5. 有理母関数（rational_generating_function.hpp）======================================================
  function normalizeRational(p0, q0, F, emit, label) {
    let p = polyTrim(p0, F), q = polyTrim(q0, F);
    if (!q.length || !q[0]) thrown("domain_error", `${label}の分母の定数項が 0 です`);
    checkPrecision(Math.max(p.length, q.length), F, "多項式の長さ（polynomial_gcd）");
    const common = A.gcd(p, q, F);
    // polynomial_quotient（division.hpp）
    const quotient = (x, y) => { checkPrecision(Math.max(x.length, y.length), F, "多項式の長さ（polynomial_quotient）"); return divmod(x, y, F)[0]; };
    const p1 = quotient(p, common), q1 = quotient(q, common), scale = inv(q1[0], F);
    const p2 = p1.map(x => x * scale % F.p), q2 = q1.map(x => x * scale % F.p);
    if (emit) emit(`${label}を約分する`, "P と Q の gcd（モニック）で割り、分母の定数項が 1 になるように両方に同じ数を掛けます。", {},
      [vars("約分", [["P", show(p, F)], ["Q", show(q, F)], ["gcd(P, Q)", show(common, F)], ["P/gcd", show(p1, F)], ["Q/gcd", show(q1, F)], [`×${scale}`, "分母の定数項を 1 に"]]),
        poly("numerator()", p2), poly("denominator()", q2)]);
    return {p: p2, q: q2};
  }
  // polynomial_multiply（末尾の 0 も残す。容量は fps_detail::multiply と同じ検査）
  const polynomialMultiply = (a, b, F) => multiply(a, b, F);
  function rational(input) {
    const F = field(input), op = choose(input, "operation", ["coefficient", "prefix", "add", "multiply"], "coefficient", "操作");
    const p = ints(input, "p", 8, "分子 P"), q = ints(input, "q", 8, "分母 Q");
    const {steps, emit} = recorder();
    emit("入力", "P/Q（Q(0) ≠ 0）を、約分して分母の定数項を 1 にした形で持ちます。", {}, [poly("P", p.map(x => nm(x, F))), poly("Q", q.map(x => nm(x, F))), modVars(F)]);
    const f = normalizeRational(p, q, F, emit, "f");
    const head = `${join(f.p)} | ${join(f.q)} | `;
    if (op === "coefficient") {
      const k = u64(input, "index", "添字 index");
      const v = bostanMori(f.p, f.q, k, F, emit);
      return ok(head + S(v), {numerator: list(f.p), denominator: list(f.q), value: S(v)}, steps);
    }
    if (op === "prefix") {
      const count = sizeArg(input, "count", 16, "項数 count");
      const r = gfCoefficients(f.p, f.q, count, F);
      emit("先頭 count 項", "generating_function_coefficients(P, Q, count)：1/Q を Newton 法で求めて P を掛けます。", {count}, [poly("係数", r)]);
      return ok(head + join(r), {numerator: list(f.p), denominator: list(f.q), value: list(r)}, steps);
    }
    const p2 = ints(input, "p2", 8, "g の分子"), q2 = ints(input, "q2", 8, "g の分母");
    const g = normalizeRational(p2, q2, F, emit, "g");
    let num, den;
    if (op === "add") { num = polyAdd(polynomialMultiply(f.p, g.q, F), polynomialMultiply(g.p, f.q, F), F); den = polynomialMultiply(f.q, g.q, F); }
    else { num = polynomialMultiply(f.p, g.p, F); den = polynomialMultiply(f.q, g.q, F); }
    emit(op === "add" ? "f + g の分子と分母" : "f·g の分子と分母", op === "add" ? "P_f·Q_g + P_g·Q_f と Q_f·Q_g を作ります（polynomial_multiply、末尾の 0 も残します）。"
      : "P_f·P_g と Q_f·Q_g を作ります。", {}, [poly("分子", num), poly("分母", den)]);
    const h = normalizeRational(num, den, F, emit, op === "add" ? "f + g" : "f·g");
    return ok(head + `${join(h.p)} | ${join(h.q)}`, {numerator: list(f.p), denominator: list(f.q), value: `(${show(h.p, F)}) / (${show(h.q, F)})`}, steps);
  }

  // ======== 6. 多項式重みの等比和（polynomial_geometric_sum.hpp）==================================================
  function geometricSum(input) {
    const F = field(input), poly0 = ints(input, "polynomial", 8, "多項式 polynomial"), ratio = ints({r: [input.ratio === undefined ? "" : input.ratio]}, "r", 1, "公比 ratio")[0];
    const count = u64(input, "count", "項数 count");
    const {steps, emit} = recorder();
    emit("入力", `Σ_{k=0}^{count−1} P(k)·r^k を求めます。count は uint64 の全域を受け取ります。`, {count: S(count)},
      [poly("P", poly0.map(x => nm(x, F))), vars("値", [["r", S(nm(ratio, F))], ["count", S(count)]]), modVars(F)]);
    if (!count || !poly0.length) { emit("和は 0", "count = 0 か P が空なので 0 を返します。", {}, [vars("答え", [["Σ", "0"]])]); return ok("0", {value: "0"}, steps); }
    const p = polyTrim(poly0, F);
    if (!p.length) { emit("和は 0", "P が零多項式なので 0 を返します。", {}, [vars("答え", [["Σ", "0"]])]); return ok("0", {value: "0"}, steps); }
    if (p.length >= F.fpsMax - 1) thrown("length_error", `P の長さ ${p.length} が fps_max_size − 1 = ${F.fpsMax - 1} 以上です（分母 (1 − rx)^(d+1)(1 − x) が fps_max_size に収まりません）`);
    const r = nm(ratio, F), seq = [], powers = [];
    let q = [1n], weight = 1n;
    for (let i = 0; i < p.length; ++i) {
      powers.push(weight);
      seq.push(evaluate(p, BigInt(i) % F.p, F) * weight % F.p);
      weight = weight * r % F.p;
      q = multiply(q, [1n, minus(r, F)], F);
    }
    const numerator = productPrefix(seq, q, seq.length, F);
    emit("項の列を有理式にする", `d = deg P = ${p.length - 1}。s_k = P(k)·r^k の母関数は N(x)/(1 − rx)^(d+1) で、N は s の先頭 d + 1 項と (1 − rx)^(d+1) の積を x^(d+1) で切ったものです。`, {},
      [table("先頭 d + 1 項", ["k", "P(k)", "r^k", "s_k = P(k)·r^k"], seq.map((v, k) => [S(k), S(evaluate(p, BigInt(k) % F.p, F)), S(powers[k]), S(v)])),
        poly("(1 − rx)^(d+1)", q), poly("N", numerator)]);
    q = multiply(q, [1n, minus(1n, F)], F);
    emit("(1 − x) で割って累積和に", "N/((1 − rx)^(d+1)(1 − x)) の x^(count−1) の係数が、s_0 + … + s_(count−1) です。", {}, [poly("分子 N", numerator), poly("分母", q)]);
    const v = bostanMori(numerator, q, count - 1n, F, emit);
    return ok(S(v), {value: S(v)}, steps);
  }

  // ======== 7. Holonomic 数列の推定と大きな添字（holonomic.hpp）===================================================
  function rref(rows0, cols, F) {
    const r = rows0.map(row => row.slice()), m = r.length, pivots = [];
    let rank = 0;
    for (let col = 0; col < cols && rank < m; ++col) {
      let pivot = rank;
      while (pivot < m && !r[pivot][col]) ++pivot;
      if (pivot === m) continue;
      [r[rank], r[pivot]] = [r[pivot], r[rank]];
      const iv = inv(r[rank][col], F);
      r[rank] = r[rank].map(x => x * iv % F.p);
      for (let i = 0; i < m; ++i) if (i !== rank && r[i][col]) { const f = r[i][col]; r[i] = r[i].map((x, j) => (x - f * r[rank][j] % F.p + F.p) % F.p); }
      pivots.push(col); ++rank;
    }
    const basis = [];
    for (let col = 0, k = 0; col < cols; ++col) {
      if (k < rank && pivots[k] === col) { ++k; continue; }
      const v = Array(cols).fill(0n);
      v[col] = 1n;
      for (let i = 0; i < rank; ++i) v[pivots[i]] = minus(r[i][col], F);
      basis.push(v);
    }
    return {r, pivots, basis};
  }
  function holonomicInfer(input, F, steps, emit) {
    const s = ints(input, "samples", 24, "観測 samples"), order = sizeArg(input, "order", 4, "order"), degree = sizeArg(input, "degree", 4, "degree");
    emit("入力", "Σ_{j=0}^{order} p[j](t)·s[t + j] = 0（deg p[j] ≤ degree）を満たす p を、観測から連立一次方程式の零空間として探します。", {order, degree},
      [poly("観測 s", s.map(x => nm(x, F))), modVars(F)]);
    if (!order || s.length < order) thrown("invalid_argument", "order は 1 以上で、観測は order 個以上要ります");
    const cols = (order + 1) * (degree + 1), rows = s.length - order;
    if (rows < cols - 1) thrown("invalid_argument", `式の数 ${rows}（観測の数 − order）が未知数の数 − 1 = ${cols - 1} より少ないです`);
    const matrix = range(0, rows).map(t => {
      const row = [];
      for (let j = 0; j <= order; ++j) { let power = 1n; for (let k = 0; k <= degree; ++k) { row.push(nm(s[t + j], F) * power % F.p); power = power * (BigInt(t) % F.p) % F.p; } }
      return row;
    });
    const colLabels = [];
    for (let j = 0; j <= order; ++j) for (let k = 0; k <= degree; ++k) colLabels.push(`p${j}[${k}]`);
    emit("連立方程式を作る", `行 t は Σ_j Σ_k p[j][k]·t^k·s[t + j] = 0。未知数は p[j] の係数 ${cols} 個、式は ${rows} 本です。`, {rows, cols},
      [{title: "係数行列（列 = p[j] の x^k の係数）", grid: matrix.map(r => r.map(S)), rowLabels: range(0, rows).map(t => `t=${t}`), colLabels}]);
    const {r, pivots, basis} = rref(matrix, cols, F);
    emit("簡約階段形（Gauss–Jordan）", `階数 ${pivots.length}。ピボットのない列ごとに、その列を 1 にした零空間の基底ベクトルを作ります（${basis.length} 本）。`, {rank: pivots.length},
      [{title: "簡約階段形", grid: r.map(row => row.map(S)), rowLabels: range(0, r.length).map(S), colLabels},
        table("零空間の基底", ["自由な列", "ベクトル"], basis.map(v => [colLabels[v.findIndex((x, i) => x === 1n && !pivots.includes(i))], list(v)]))]);
    for (const v of basis) {
      const p = range(0, order + 1).map(j => trim(v.slice(j * (degree + 1), (j + 1) * (degree + 1))));
      if (p[order].length) {
        emit("関係式", "最高次の項 p[order] が 0 でない最初の基底ベクトルを返します（有限の観測に合う候補で、数列全体で成り立つ証明ではありません）。", {},
          [table("p[j](t)", ["j", "係数（定数項から）", "式"], p.map((x, j) => [S(j), list(x), show(x, F).replace(/x/g, "t")]))]);
        return ok(p.map(join).join(" / "), {relation: p.map((x, j) => `p${j} = ${show(x, F).replace(/x/g, "t")}`).join("、")}, steps);
      }
    }
    emit("関係式なし", "どの基底ベクトルも p[order] = 0 なので、nullopt を返します。", {}, [vars("答え", [["関係式", "なし（nullopt）"], ["零空間の次元", S(basis.length)]])]);
    return ok("none", {relation: "なし（nullopt）"}, steps);
  }
  // polynomial_matrix_prefix_product の容量・予算の検査（値は 1 つずつの積と同じ）
  function blockCheck(count, degree, budget, F, label) {
    if (!degree) return {block: 0, blocks: 0, how: `${label}：定数の行列なので二分累乗`};
    const block = Math.max(1, Math.floor(Math.sqrt(count / degree)));
    const why = block > Math.floor(budget / degree) ? `block·deg = ${block}·${degree} が budget = ${budget} を超えます`
      : block * degree >= Number(F.p) ? `block·deg = ${block * degree} が法 ${F.p} 以上です`
      : block * degree + 1 > F.fpsMax ? `block·deg + 1 = ${block * degree + 1} が fps_max_size = ${F.fpsMax} を超えます`
      : Math.floor(count / block) > budget ? `ブロックの数 ${Math.floor(count / block)} が budget = ${budget} を超えます` : null;
    if (why) thrown("length_error", `${label}：${why}`);
    const blocks = Math.floor(count / block);
    if (blocks >= F.fpsMax) thrown("length_error", `${label}：評価する点の数 ${blocks}（ブロックの数）が fps_max_size = ${F.fpsMax} 以上です`);
    return {block, blocks, how: `${label}：block = ⌊√(${count}/${degree})⌋ = ${block}、ブロック ${blocks} 個と端数 ${count % block} 個`};
  }
  function holonomicNth(input, F, steps, emit) {
    const initial = ints(input, "initial", 4, "初期値 initial"), p = polys(input, "p", 5, 6, "係数の多項式 p"), index = Number(big(input, "index", 0n, 5000n, "添字 index"));
    const budget = sizeArg(input, "budget", 65536, "budget");
    emit("入力", "Σ_{j=0}^{r} p[j](t)·a[t + j] = 0 の a[index] を、多項式行列の積でまとめて求めます。", {index},
      [poly("initial", initial.map(x => nm(x, F))), table("p[j](t)", ["j", "式"], p.map((q, j) => [S(j), show(q.map(x => nm(x, F)), F).replace(/x/g, "t")])), modVars(F, [["budget", S(budget)]])]);
    if (!initial.length || p.length !== initial.length + 1) thrown("invalid_argument", "initial は空でなく、p の個数は initial の個数 + 1 にします");
    if (index < initial.length) {
      const v = nm(initial[index], F);
      emit("初期値の範囲内", `index < r なので initial[${index}] を返します。`, {}, [vars("答え", [[`a[${index}]`, S(v)]])]);
      return ok(S(v), {value: S(v)}, steps);
    }
    const r = initial.length, count = index - r + 1;
    const lead = p[r].map(x => nm(x, F)), neg = p.slice(0, r).map(q => q.map(x => minus(nm(x, F), F)));
    // 行列 M(t)：上の行は p[r](t) を対角の 1 つ右に、最後の行は −p[j](t)。M(t)·v_t = p[r](t)·v_{t+1}
    const entry = (i, j) => (i + 1 < r ? (j === i + 1 ? lead : []) : neg[j]);
    const deg = x => { const t = trim(x); return t.length ? t.length - 1 : 0; };
    let degree = 0;
    for (let i = 0; i < r; ++i) for (let j = 0; j < r; ++j) degree = Math.max(degree, deg(entry(i, j)));
    emit("行列 M(t) を作る", "v_t = (a[t], …, a[t + r − 1]) とすると p[r](t)·v_{t+1} = M(t)·v_t。M(count − 1)…M(0)·v_0 = (Π p[r](t))·v_count なので、最後の成分を Π p[r](t) で割れば a[index] です。",
      {count}, [table("M(t)（行ごと）", ["行", ...range(0, r).map(j => `列 ${j}`)], range(0, r).map(i => [S(i), ...range(0, r).map(j => show(entry(i, j), F).replace(/x/g, "t"))]))]);
    const c1 = blockCheck(count, degree, budget, F, "分子 M の積"), c2 = blockCheck(count, deg(lead), budget, F, "分母 p[r] の積");
    emit("ブロックの大きさと予算", "C++ は block 個ずつの積を多項式行列として作り、各ブロックの始まりで多点評価してから掛けます。block·次数 は法未満・fps_max_size 未満、ブロック数は fps_max_size 未満・budget 以下が必要です。",
      {}, [vars("検査", [["分子", c1.how], ["分母", c2.how]])]);
    let m = range(0, r).map(i => range(0, r).map(j => (i === j ? 1n : 0n))), den = 1n;
    const rows = [];
    for (let t = 0; t < count; ++t) {
      const x = BigInt(t) % F.p, mt = range(0, r).map(i => range(0, r).map(j => evaluate(entry(i, j), x, F)));
      m = mt.map(row => range(0, r).map(j => row.reduce((acc, v, k) => (acc + v * m[k][j]) % F.p, 0n)));
      den = den * evaluate(lead, x, F) % F.p;
      if (t < 6 || t === count - 1) rows.push([S(t), S(evaluate(lead, x, F)), S(den), list(m[r - 1])]);
      else if (t === 6) rows.push(["…", "", "", ""]);
    }
    emit("積を求める", `t = 0..${count - 1} の M(t) を掛け合わせ、分母 Π p[r](t) も求めます。`, {}, [table("積（最後の行）", ["t", "p[r](t)", "Π p[r]", "積の最後の行"], rows, {hot: [rows.length - 1]})]);
    if (!den) thrown("domain_error", "Π p[r](t) が 0 になりました（作る途中で p[r](t) = 0 になる t があります）");
    let value = 0n;
    for (let j = 0; j < r; ++j) value = (value + m[r - 1][j] * nm(initial[j], F)) % F.p;
    value = value * inv(den, F) % F.p;
    emit("答え", "積の最後の行と初期値の内積を、分母の積で割ります。", {}, [vars("答え", [[`a[${index}]`, S(value)]])]);
    return ok(S(value), {value: S(value)}, steps);
  }
  function holonomic(input) {
    const op = choose(input, "operation", ["nth", "infer"], "nth", "関数");
    const F = field(input, op === "infer");
    const {steps, emit} = recorder();
    return op === "infer" ? holonomicInfer(input, F, steps, emit) : holonomicNth(input, F, steps, emit);
  }

  // ======== 8. Reeds–Sloane（reeds_sloane.hpp、合成数の法）========================================================
  function reedsSloane(input) {
    const s = ints(input, "samples", 12, "観測 samples"), modulus = big(input, "modulus", -(1n << 31n), (1n << 31n) - 1n, "法 modulus");
    const {steps, emit} = recorder();
    emit("入力", "合成数の法でも、観測を説明する最短の線形漸化式を求めます。法を素数冪に分け、それぞれで Reeds–Sloane 法を行い、中国剰余定理でまとめます。", {modulus: S(modulus)},
      [strip0("観測 samples", s)]);
    if (modulus < 1n || modulus > 2000000000n) thrown("invalid_argument", "法は 1 以上 2·10^9 以下にします");
    if (modulus === 1n || !s.length) { emit("空", "法が 1 か観測が空なので、空の漸化式を返します。", {}, [strip0("c", [])]); return ok("", {recurrence: "（空）"}, steps); }
    const md = (x, m) => ((x % m) + m) % m;
    const inverseMod = (a, m) => {
      let r = a, t = m, x = 1n, y = 0n;
      while (t) { const q = r / t; [r, t] = [t, r - q * t]; [x, y] = [y, x - q * y]; }
      if (r !== 1n) thrown("logic_error", "単元でない数で割ろうとしました");
      return md(x, m);
    };
    const pairLength = pr => Math.max(pr.den.length ? pr.den.length - 1 : 0, pr.num.length);
    const trimN = a => { while (a.length && !a[a.length - 1]) a.pop(); };
    const subtractShift = (a, b, shift, c, m) => {
      while (a.length < b.length + shift) a.push(0n);
      for (let i = 0; i < b.length; ++i) a[i + shift] = md(a[i + shift] - c * b[i], m);
      trimN(a);
    };
    const clonePair = pr => ({den: pr.den.slice(), num: pr.num.slice()});
    function primePower(seq, prime, e, m, label) {
      const split = d => { if (!d) return {unit: 1n, val: e}; let unit = d, val = 0; while (unit % prime === 0n) { unit /= prime; ++val; } return {unit, val}; };
      const powers = [1n];
      for (let i = 1; i <= e; ++i) powers.push(powers[i - 1] * prime);
      let previous = range(0, e).map(h => ({den: [powers[h]], num: []})), current = previous.map(clonePair);
      // C++ の Archive{} は空の組・単元 1・付値 0・時刻 0 で始まる
      const disc = Array(e), archive = range(0, e).map(() => ({pair: {den: [], num: []}, disc: {unit: 1n, val: 0}, time: 0}));
      for (let h = 0; h < e; ++h) {
        const d = md(seq[0] * powers[h], m);
        if (d) current[h].num = [d];
        disc[h] = split(d);
      }
      const rows = [[ "0", S(seq[0]), S(md(seq[0], m)), show2(current[0])]];
      for (let k = 1; k < seq.length; ++k) {
        for (let g = 0; g < e; ++g) if (pairLength(current[g]) > pairLength(previous[g])) {
          const h = e - 1 - disc[g].val;
          if (h < 0) thrown("logic_error", "Reeds–Sloane の不変条件（archive）が崩れました");
          archive[g] = {pair: clonePair(previous[h]), disc: {...disc[h]}, time: k - 1};
        }
        previous = current.map(clonePair);
        let delta0 = null;
        for (let h = 0; h < e; ++h) {
          const pv = previous[h];
          let delta = k < pv.num.length ? md(-pv.num[k], m) : 0n;
          for (let i = 0; i < pv.den.length && i <= k; ++i) delta = md(delta + pv.den[i] * seq[k - i], m);
          if (h === 0) delta0 = delta;
          disc[h] = split(delta);
          if (!delta) continue;
          const g = e - 1 - disc[h].val;
          if (!pairLength(previous[g])) {
            const num = current[h].num;
            while (num.length < k + 1) num.push(0n);
            num.length = k + 1;
            num[k] = md(num[k] + delta, m);
            trimN(num);
          } else {
            const old = archive[g], diff = disc[h].val - old.disc.val;
            if (diff < 0) thrown("logic_error", "Reeds–Sloane の付値の不変条件が崩れました");
            let scale = md(disc[h].unit * inverseMod(old.disc.unit, m), m);
            scale = md(scale * powers[diff], m);
            subtractShift(current[h].den, old.pair.den, k - old.time, scale, m);
            subtractShift(current[h].num, old.pair.num, k - old.time, scale, m);
          }
        }
        rows.push([S(k), S(seq[k]), S(delta0), show2(current[0])]);
      }
      emit(`法 ${m} = ${prime}^${e} での Reeds–Sloane`, `p^h·a(x)·s(x) ≡ b(x) の組 (a, b) を h = 0..${e - 1} の ${e} 本並べて持ち、不一致量を p の冪（付値）と単元に分けます。単元は割れるので、付値の合う過去の組をずらして引けば不一致を消せます（体での BM の拡張）。表は h = 0 の組です。`,
        {modulus: S(m)}, [table(`h = 0 の組（${label}）`, ["k", "s[k]", "不一致量", "a(x) / b(x)"], rows, {hot: [rows.length - 1]})]);
      return current[0];
    }
    const show2 = pr => `${pr.den.length ? pr.den.map(S).join(" ") : "0"} / ${pr.num.length ? pr.num.map(S).join(" ") : "0"}`;
    const components = [];
    let remaining = modulus, length = 0;
    const add = (prime, e, power) => {
      const seq = s.map(x => md(x, power)), pair = primePower(seq, prime, e, power, `${power}`);
      length = Math.max(length, pairLength(pair));
      components.push({modulus: power, pair});
    };
    for (let p = 2n; p <= remaining / p; ++p) if (remaining % p === 0n) {
      let e = 0, power = 1n;
      do { remaining /= p; power *= p; ++e; } while (remaining % p === 0n);
      add(p, e, power);
    }
    if (remaining > 1n) add(remaining, 1, remaining);
    const result = Array(length).fill(0n), rows = [];
    for (const c of components) {
      const other = modulus / c.modulus, scale = md(other * inverseMod(other % c.modulus, c.modulus), modulus);
      const part = range(0, length).map(j => (j + 1 < c.pair.den.length ? c.pair.den[j + 1] : 0n));
      for (let j = 0; j < length; ++j) result[j] = md(result[j] - scale * part[j], modulus);
      rows.push([S(c.modulus), S(scale), list(part), S(pairLength(c.pair))]);
    }
    emit("中国剰余定理でまとめる", `各素数冪での a(x) の係数を、その法で 1・ほかの法で 0 になる数 scale を掛けて足し、c[j] = −a[j + 1] にします。長さは各成分の最大 L = ${length}（短い成分は 0 で埋めます）。`, {L: length},
      [table("成分", ["法", "scale", "a[1..L]", "長さ"], rows), strip0("c（直前の項から）", result)]);
    return ok(join(result), {recurrence: list(result)}, steps);
  }
  const strip0 = (title, xs) => poly(title, xs.map(x => BigInt(x)));

  // ======== 9. SET・SEQ・CYC（combinatorial_composition.hpp）======================================================
  function labelled(input) {
    const F = field(input), op = choose(input, "operation", ["set", "sequence", "cycle"], "sequence", "構成"), f = ints(input, "f", 12, "f"), n = sizeArg(input, "n", 16, "精度 n");
    const {steps, emit} = recorder();
    const meaning = {set: "SET(f) = exp(f)：成分の集まり（順序なし）", sequence: "SEQ(f) = 1/(1 − f)：成分の列（順序つき）", cycle: "CYC(f) = −log(1 − f)：成分の巡回列"}[op];
    emit("入力", `f はラベルつきの成分の EGF を x^k の係数（数/k!）で持ったものです。${meaning}。成分は空でない（f[0] = 0）必要があります。`, {n},
      [poly("f", f.map(x => nm(x, F))), modVars(F)]);
    if (f.length && nm(f[0], F)) thrown("domain_error", "f[0] ≠ 0（空の成分がある）ので構成できません");
    checkPrecision(n, F);  // C++ も f[0] の次に精度を確かめてから、先頭 n 項を取り出す
    let r;
    if (op === "set") r = fpsExp(f, n, F);
    else {
      const g = prefix(f, n, F);
      if (!n) { emit("n = 0", "空の列を返します。", {}, [poly("結果", [])]); return ok("", {values: "（空）"}, steps); }
      for (let i = 0; i < n; ++i) g[i] = minus(g[i], F);
      g[0] = 1n;
      emit("1 − f を作る", "f の先頭 n 項の符号を変え、定数項を 1 にします。", {}, [poly("1 − f", g)]);
      if (op === "sequence") r = fpsInv(g, n, F);
      else r = fpsLog(g, n, F).map(x => minus(x, F));
    }
    const fact = [1n];
    for (let i = 1; i < r.length; ++i) fact.push(fact[i - 1] * BigInt(i) % F.p);
    emit(op === "set" ? "exp(f)" : op === "sequence" ? "1/(1 − f)" : "−log(1 − f)", "x^k の係数に k! を掛けると、大きさ k のラベルつき構造の数（法で割った余り）になります。", {},
      [poly("結果（x^k の係数）", r), table("大きさごとの数", ["k", "x^k の係数", "×k!"], r.map((v, k) => [S(k), S(v), S(v * fact[k] % F.p)]))]);
    return ok(join(r), {values: list(r)}, steps);
  }

  // ======== 10. 連続する項 a[start..start+count)（recurrence_slice.hpp）===========================================
  function slice(input) {
    const F = field(input), initial = ints(input, "initial", 6, "初期値 initial"), c0 = ints(input, "coefficients", 6, "係数 coefficients");
    const start = u64(input, "start", "start"), count = sizeArg(input, "count", 16, "項数 count");
    const {steps, emit} = recorder();
    emit("入力", "a[t] = Σ c[j]·a[t − 1 − j] の a[start], …, a[start + count − 1] を、Kitamasa で 1 回だけ跳んでから有理式の展開で並べて求めます。", {start: S(start), count},
      [poly("initial", initial.map(x => nm(x, F))), poly("c", c0.map(x => nm(x, F))), modVars(F)]);
    if (!initial.length || initial.length !== c0.length) thrown("invalid_argument", "initial と coefficients は同じ長さで空でない必要があります");
    if (!count) { emit("count = 0", "空の列を返します（容量の検査より先）。", {}, [poly("a[start..start+count)", [])]); return ok("", {values: "（空）"}, steps); }
    if (BigInt(count - 1) > U64_MAX - start) thrown("length_error", "start + count − 1 が uint64 を超えます");
    const d = c0.length;
    checkPrecision(Math.max(count, d + 1), F, "max(count, d + 1)");
    const c = c0.map(x => nm(x, F));
    let weights = kitamasaCoefficients(c, start, F, emit);
    const pre = [], rows = [];
    for (let k = 0; k < Math.min(d, count); ++k) {
      let v = 0n;
      for (let i = 0; i < d; ++i) v = (v + weights[i] * nm(initial[i], F)) % F.p;
      pre.push(v);
      rows.push([S(start + BigInt(k)), list(weights), S(v)]);
      const high = weights[d - 1];
      for (let i = d - 1; i > 0; --i) weights[i] = (weights[i - 1] + high * c[d - 1 - i]) % F.p;
      weights[0] = high * c[d - 1] % F.p;
    }
    emit("先頭 min(d, count) 項", "重みに X を掛けて特性多項式で余りを取ると、次の項の重みになります（X^d を c で書き直す）。", {},
      [table("重みをずらす", ["添字", "重み w", "a[添字]"], rows, {hot: [rows.length - 1]}), poly("a[start..]", pre)]);
    if (count <= d) return ok(join(pre), {values: list(pre)}, steps);
    const q = [1n, ...c.map(x => minus(x, F))], p = productPrefix(pre, q, d, F);
    const r = productPrefix(p, fpsInv(q, count, F), count, F);
    emit("有理式で残りを展開", `a[start + k] も同じ漸化式に従うので、その母関数は P/Q（Q = 1 − c[0]x − … − c[d−1]x^d、P = 先頭 d 項·Q mod x^d）です。fps_inv(Q, ${count}) を掛けて ${count} 項を並べます。`, {},
      [poly("Q", q), poly("P", p), poly("a[start..start+count)", r, {hot: range(d, count)})]);
    return ok(join(r), {values: list(r)}, steps);
  }

  const MODELS = {
    infer_nth: inferNth, p_recursive: pRecursive, egf, coefficient_extraction: coefficientExtraction, rational_generating_function: rational,
    polynomial_geometric_sum: geometricSum, holonomic, reeds_sloane: reedsSloane, labelled, recurrence_slice: slice,
  };
  const api = {MODES: Object.keys(MODELS), helpers: {berlekampMassey, kitamasaCoefficients, bostanMori}, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.LinearRecurrenceVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
