// 畳み込み（convolution）のうち、polynomial_extensions・b_16_20・transform_a・advanced から移した「積の作り方を変えた」13 件の教材用モデル
// （任意の法・mod 2^64・nimber・Karatsuba・中間積 2 件・ブロック分割・多次元 2 件・乗法添字・Relaxed・転置・Chirp-Z）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ convolution/*.hpp の C++ と同じ式・同じ順序・同じ分岐
// （小さい入力の素朴な積と NTT の切り替え、Karatsuba の 32 項のしきい値など）・同じ例外の条件で動かす（値は BigInt で持つ）。
// NTT で求める積の値は、同じ値を定義どおりの和で求める（NTT の各段は NTT の図解で追える）。部品は number_theory_basic/modular_model.js を使う。
//
//   ConvProduct.run(id, input) → {steps, answers, result, raw}（形は NTModular と同じ）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, big, bigs, recorder, strip, table, grid, vars, last, nmod, powmod, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const min = (a, b) => (a < b ? a : b), max = (a, b) => (a > b ? a : b);
  // 選択肢の入力（画面では選ぶだけだが、JSON から直接渡されたときにも確かめる）
  const choose = (input, key, allowed, fallback, name) => {
    const v = input[key] === undefined ? fallback : String(input[key]);
    if (!allowed.includes(v)) fail(`${name}は ${allowed.join(" / ")} のどれかにしてください。`);
    return v;
  };

  // 長い列は先頭 16 個と末尾 4 個だけ見せる（hot は元の添字）
  function clipped(title, values, {hot = [], prefix = "", labels} = {}) {
    const lab = i => (labels ? labels[i] : `${prefix}${i}`);
    if (values.length <= 24) return strip(title, values.map(S), {labels: values.map((_, i) => lab(i)), hot: hot.filter(h => h >= 0 && h < values.length)});
    const idx = [...range(0, 16), -1, ...range(values.length - 4, values.length)];
    return strip(`${title}（全 ${values.length} 個のうち先頭と末尾）`, idx.map(i => (i < 0 ? "…" : S(values[i]))),
      {labels: idx.map(i => (i < 0 ? "" : lab(i))), hot: idx.map((i, k) => (hot.includes(i) && i >= 0 ? k : -1)).filter(k => k >= 0)});
  }

  // ---- NTT の法（テンプレート引数 Mod, Root）と共通の検査 ------------------------------------
  const MODS = {"17": [17n, 3n], "97": [97n, 5n], "998244353": [998244353n, 3n]};
  function field(input) {
    const key = String(input.mod === undefined ? "998244353" : input.mod);
    if (!Object.prototype.hasOwnProperty.call(MODS, key)) fail("法 Mod は 17・97・998244353 から選んでください。");
    const [p, g] = MODS[key];
    let rank = 0, n = p - 1n;
    while (n % 2n === 0n) { n /= 2n; ++rank; }
    const cap = 2 ** rank;
    return {p, g, cap, fpsMax: cap === 1 ? 1 : cap / 2};
  }
  // convolution_detail::shape(a, b, limit)。空なら [0, 0]
  function shape(a, b, limit) {
    if (!a || !b) return [0, 0];
    if (a > limit || b > limit || a > limit - b + 1) thrown("length_error", `結果の長さ ${a} + ${b} − 1 が NTT で扱える ${limit} を超えます`);
    const size = a + b - 1;
    let padded = 1;
    while (padded < size) { if (padded > Math.floor(limit / 2)) thrown("length_error", `2 冪へ広げた長さが ${limit} を超えます`); padded *= 2; }
    return [size, padded];
  }
  const exact = (a, b) => { const c = Array(a.length + b.length - 1).fill(0n); a.forEach((x, i) => b.forEach((y, j) => { c[i + j] += x * y; })); return c; };
  // fps_detail::multiply：長さを検査し、短いほうが 32 項以下なら素朴な積、そうでなければ convolution（NTT）
  function fpsMultiply(a, b, F) {
    const [size] = shape(a.length, b.length, F.cap);
    if (!size) return {product: [], ntt: false};
    return {product: exact(a.map(x => nmod(x, F.p)), b.map(x => nmod(x, F.p))).map(x => x % F.p), ntt: Math.min(a.length, b.length) > 32};
  }
  const pathText = ntt => (ntt ? "短いほうが 32 項を超えるので convolution（NTT）で掛けます" : "短いほうが 32 項以下なので素朴な二重ループで掛けます");
  function nttTransform(values, inverse, F) { // ntt<Mod, Root> と同じ値（自然順）
    const n = values.length, a = values.map(x => nmod(x, F.p));
    if (!n) return [];
    let w = powmod(F.g, (F.p - 1n) / BigInt(n), F.p);
    if (inverse) w = powmod(w, F.p - 2n, F.p);
    const out = range(0, n).map(k => a.reduce((s, x, j) => (s + x * powmod(w, BigInt(j * k), F.p)) % F.p, 0n));
    if (!inverse) return out;
    const scale = powmod(BigInt(n), F.p - 2n, F.p);
    return out.map(x => x * scale % F.p);
  }
  const ints = (input, key, maxLen, name, minLen = 0) => bigs(input, key, maxLen, I32_MIN, I32_MAX, name, minLen);

  // ---- 任意の法の畳み込み（convolution_mod.hpp）------------------------------------------------
  const CRT_P = [167772161n, 469762049n, 1224736769n];
  function convolutionMod(input) {
    const a = bigs(input, "a", 16, I64_MIN, I64_MAX, "a"), b = bigs(input, "b", 16, I64_MIN, I64_MAX, "b");
    const m = big(input, "modulus", I32_MIN, I32_MAX, "法 modulus");
    const {steps, emit} = recorder();
    emit("入力", "係数は定数項から昇冪順。法 modulus は実行時に渡す int です。", {modulus: S(m)}, [clipped("a", a), clipped("b", b)]);
    if (m < 1n || m > 2000000000n) thrown("invalid_argument", "法 modulus は 1〜2·10^9 にしてください");
    if (!a.length || !b.length) {
      emit("空の結果", "どちらかが空なので空の列を返します。", {size: 0}, [vars("結果", [["長さ", "0"]])]);
      return {steps, answers: {}, result: {c: "（空）"}, raw: ""};
    }
    const x = a.map(v => nmod(v, m)), y = b.map(v => nmod(v, m)), size = a.length + b.length - 1;
    emit("係数を法で割った余りにする", "負の係数も 0〜modulus − 1 に直します。以後の 3 回の NTT はこの値を掛けます。", {},
      [clipped("x = a mod modulus", x), clipped("y = b mod modulus", y)]);
    if (m === 1n) {
      const zero = Array(size).fill(0n);
      emit("法 1 なので全部 0", "法 1 では値はすべて 0 です。NTT はしません。", {}, [clipped("結果", zero)]);
      return {steps, answers: {}, result: {c: join(zero)}, raw: join(zero)};
    }
    const whole = exact(x, y), residues = CRT_P.map(p => whole.map(v => v % p));
    CRT_P.forEach((p, k) => emit(`mod ${p} で畳み込む（${k + 1} 回目）`,
      `NTT 向きの素数 ${p}（= ${["5·2^25", "7·2^26", "73·2^24"][k]} + 1）で convolution<${p}> を計算します。正確な値 Σ x_i·y_j を ${p} で割った余りです。`,
      {p: S(p)}, [clipped(`c${k} = x * y mod ${p}`, residues[k])]));
    const [p0, p1, p2] = CRT_P, p01 = p0 * p1, inv0 = powmod(p0, p1 - 2n, p1), inv01 = powmod(p01 % p2, p2 - 2n, p2);
    const out = [], rows = [];
    for (let i = 0; i < size; ++i) {
      const [c0, c1, c2] = residues.map(r => r[i]);
      const t1 = (c1 - c0 + p1) % p1 * inv0 % p1, low = c0 + p0 * t1, t2 = (c2 - low % p2 + p2) % p2 * inv01 % p2;
      const value = (low % m + (p01 % m) * t2) % m;
      out.push(value);
      rows.push([S(i), S(whole[i]), S(t1), S(t2), S(value)]);
      emit(`係数 ${i} を復元：${value}`, `t1 = (c1 − c0)·p0⁻¹ mod p1、t2 = (c2 − (c0 + p0·t1))·(p0·p1)⁻¹ mod p2。正確な値は c0 + p0·t1 + p0·p1·t2 で、それを modulus で割ります（64 ビットに収まる順に計算）。`,
        {i}, [table("混合基数の CRT", ["i", "正確な値 Σx·y", "t1", "t2", "mod modulus"], rows, {hot: last(rows)}), clipped("結果", out, {hot: [i]})]);
    }
    return {steps, answers: {}, result: {c: join(out)}, raw: join(out)};
  }

  // ---- mod 2^64 の畳み込み（convolution_u64.hpp）---------------------------------------------
  const MASK64 = (1n << 64n) - 1n;
  function convolutionU64(input) {
    const a = bigs(input, "a", 40, 0n, U64_MAX, "a"), b = bigs(input, "b", 40, 0n, U64_MAX, "b");
    const {steps, emit} = recorder();
    emit("入力", "係数は uint64_t。積も和も 2^64 で割った余り（符号なし整数の桁あふれ）です。", {}, [clipped("a", a), clipped("b", b)]);
    if (!a.length || !b.length) {
      emit("空の結果", "どちらかが空なので空の列を返します。", {}, [vars("結果", [["長さ", "0"]])]);
      return {steps, answers: {}, result: {c: "（空）"}, raw: ""};
    }
    const size = a.length + b.length - 1, c = Array(size).fill(0n);
    if (Math.min(a.length, b.length) <= 32) {
      a.forEach((x, i) => {
        b.forEach((y, j) => { c[i + j] = (c[i + j] + x * y) & MASK64; });
        emit(`a[${i}] = ${x} を掛けて足す`, `短いほうが 32 項以下なので素朴な二重ループです。c[${i} + j] += a[${i}]·b[j]（mod 2^64）。`, {i},
          [clipped("c", c, {hot: range(i, i + b.length)})]);
      });
      return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
    }
    const limbs = v => range(0, 4).map(k => (v >> BigInt(16 * k)) & 65535n);
    const A = range(0, 4).map(k => a.map(v => limbs(v)[k])), B = range(0, 4).map(k => b.map(v => limbs(v)[k]));
    emit("16 ビットずつ 4 桁に分ける", "a[i] = Σ_k A_k[i]·2^(16k)。各桁は 0〜65535 なので、桁どうしの畳み込みは 2 つの NTT 素数の積より小さく、正確に復元できます。", {},
      [grid("a の桁 A_k", A.map(r => r.slice(0, 12).map(S)), {rowLabels: ["A0", "A1", "A2", "A3"], colLabels: range(0, Math.min(12, a.length)).map(S)}),
        grid("b の桁 B_k", B.map(r => r.slice(0, 12).map(S)), {rowLabels: ["B0", "B1", "B2", "B3"], colLabels: range(0, Math.min(12, b.length)).map(S)})]);
    const p = 469762049n, q = 754974721n, inv = powmod(p, q - 2n, q);
    for (let k = 0; k < 4; ++k) {
      const diag = Array(size).fill(0n);
      for (let j = 0; j <= k; ++j) exact(A[j], B[k - j]).forEach((v, i) => { diag[i] += v; });
      const rows = [];
      diag.forEach((d, i) => {
        const x = d % p, y = d % q, t = (y - x + q) % q * inv % q, value = x + p * t;
        c[i] = (c[i] + (value << BigInt(16 * k))) & MASK64;
        if (i < 8) rows.push([S(i), S(x), S(y), S(value)]);
      });
      emit(`2^${16 * k} の桁：Σ_{j≤${k}} A_j * B_${k}−j`, `桁の和が ${k} になる組を NTT（mod ${p} と mod ${q}）で掛けて足し、2 つの余りから CRT で正確な値 v を作り、c += v·2^${16 * k}（mod 2^64）。k ≥ 4 の桁は 2^64 以上なので捨てます。`,
        {k}, [table(`正確な値の復元（先頭 ${rows.length} 個）`, ["i", "mod p", "mod q", "v"], rows), clipped("c", c)]);
    }
    return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
  }

  // ---- 環の上の Karatsuba（karatsuba.hpp）と nimber 畳み込み（convolution_nimber.hpp）----------------
  // nimber の積（game_theory/nim_product.hpp と同じ値。8 ビットの表から半分ずつ組み立てる）
  let NIM8 = null;
  function nimTable() {
    if (NIM8) return NIM8;
    const small = range(0, 16).map(() => Array(16).fill(0));
    for (let a = 0; a < 16; ++a) for (let b = 0; b < 16; ++b) {
      const seen = Array(16).fill(false);
      for (let x = 0; x < a; ++x) for (let y = 0; y < b; ++y) seen[small[x][b] ^ small[a][y] ^ small[x][y]] = true;
      let v = 0; while (v < 16 && seen[v]) ++v;
      small[a][b] = v;
    }
    NIM8 = range(0, 256).map(a => range(0, 256).map(b => {
      const low = small[a & 15][b & 15], high = small[a >> 4][b >> 4], upper = small[(a & 15) ^ (a >> 4)][(b & 15) ^ (b >> 4)] ^ low;
      return low ^ small[high][8] ^ (upper << 4);
    }));
    return NIM8;
  }
  function nim32(a, b, bits) { // a, b < 2^bits（bits = 8, 16, 32）、Number で計算
    if (!a || !b) return 0;
    if (a < 256 && b < 256) return nimTable()[a][b];
    const half = bits / 2, mask = half === 16 ? 0xffff : 0xff;
    const a0 = a & mask, a1 = a >>> half, b0 = b & mask, b1 = b >>> half;
    const low = nim32(a0, b0, half), high = nim32(a1, b1, half), mid = nim32(a0 ^ a1, b0 ^ b1, half);
    return ((((mid ^ low) << half) >>> 0) ^ low ^ nim32(high, 1 << (half - 1), half)) >>> 0;
  }
  function nimProduct(a, b) {
    if (!a || !b) return 0n;
    const m = 0xffffffffn, a0 = Number(a & m), a1 = Number(a >> 32n), b0 = Number(b & m), b1 = Number(b >> 32n);
    const low = BigInt(nim32(a0, b0, 32)), high = BigInt(nim32(a1, b1, 32)), mid = BigInt(nim32((a0 ^ a1) >>> 0, (b0 ^ b1) >>> 0, 32));
    return ((mid ^ low) << 32n) ^ low ^ BigInt(nim32(Number(high), 0x80000000, 32));
  }
  const NIMBER = {zero: 0n, add: (x, y) => x ^ y, sub: (x, y) => x ^ y, mul: nimProduct, addName: "xor", mulName: "nim 積 ⊗"};
  const overflow = (what, x, y) => thrown("overflow_error", `${what} ${x} と ${y} が long long の範囲を超えます`);
  const LONG = {zero: 0n, addName: "+", mulName: "×",
    add: (x, y) => { const r = x + y; if (r < I64_MIN || r > I64_MAX) overflow("和", x, y); return r; },
    sub: (x, y) => { const r = x - y; if (r < I64_MIN || r > I64_MAX) overflow("差", x, y); return r; },
    mul: (x, y) => { const r = x * y; if (r < I64_MIN || r > I64_MAX) overflow("積", x, y); return r; }};
  function naiveProduct(R, a, b, n) { // karatsuba_detail::product の n ≤ 32 の場合
    const r = Array(2 * n).fill(R.zero);
    for (let i = 0; i < n; ++i) for (let j = 0; j < n; ++j) r[i + j] = R.add(r[i + j], R.mul(a[i], b[j]));
    return r;
  }
  function karatsubaRun(R, a, b, emit) {
    const length = a.length + b.length - 1, rName = R === NIMBER ? "nimber（足し算は xor、掛け算は nim 積）" : "long long（途中の和・差・積があふれたら overflow_error）";
    if (Math.min(a.length, b.length) <= 32) {
      const c = Array(length).fill(R.zero);
      a.forEach((x, i) => {
        b.forEach((y, j) => { c[i + j] = R.add(c[i + j], R.mul(x, y)); });
        emit(`a[${i}] = ${x} を掛けて足す`, `短いほうが 32 項以下なので、再帰せず素朴な二重ループです。c[${i} + j] ${R.addName}= a[${i}] ${R.mulName} b[j]。係数の環は ${rName}。`, {i},
          [clipped("c", c, {hot: range(i, i + b.length)})]);
      });
      return c;
    }
    let n = 1;
    while (n < Math.max(a.length, b.length)) n *= 2;
    const x = [...a, ...Array(n - a.length).fill(R.zero)], y = [...b, ...Array(n - b.length).fill(R.zero)], half = n / 2;
    emit(`長さ ${n} へ 0 埋め`, `両方 32 項を超えるので Karatsuba です。長いほうに合わせた 2 冪 n = ${n} へ 0 で埋め、前半・後半に分けます。`, {n},
      [clipped("x（a を 0 埋め）", x, {hot: range(half, n)}), clipped("y（b を 0 埋め）", y, {hot: range(half, n)})]);
    const sx = range(0, half).map(i => R.add(x[i], x[i + half])), sy = range(0, half).map(i => R.add(y[i], y[i + half]));
    emit("前半と後半の和", `x_lo ${R.addName} x_hi と y_lo ${R.addName} y_hi（長さ ${half}）。真ん中の積を 1 回の掛け算で作るための列です。`, {},
      [clipped("x_lo + x_hi", sx), clipped("y_lo + y_hi", sy)]);
    const low = naiveProduct(R, x.slice(0, half), y.slice(0, half), half);
    emit("low = x_lo · y_lo", `長さ ${half} ≤ 32 なので素朴な積です。`, {}, [clipped("low", low)]);
    const high = naiveProduct(R, x.slice(half), y.slice(half), half);
    emit("high = x_hi · y_hi", `長さ ${half} ≤ 32 なので素朴な積です。`, {}, [clipped("high", high)]);
    const middle = naiveProduct(R, sx, sy, half);
    emit("(x_lo + x_hi)(y_lo + y_hi)", "3 回目の積。ここから low と high を引くと、交差項 x_lo·y_hi + x_hi·y_lo になります。", {}, [clipped("middle", middle)]);
    const result = Array(2 * n).fill(R.zero);
    for (let i = 0; i < n; ++i) {
      middle[i] = R.sub(middle[i], low[i]); middle[i] = R.sub(middle[i], high[i]);
      result[i] = R.add(result[i], low[i]); result[i + half] = R.add(result[i + half], middle[i]); result[i + n] = R.add(result[i + n], high[i]);
    }
    emit("組み立てる", `middle −= low、middle −= high を添字ごとに行い、result[i] += low[i]、result[i + ${half}] += middle[i]、result[i + ${n}] += high[i]。4 回ではなく 3 回の積で済みます。`, {},
      [clipped("middle − low − high", middle), clipped("result（長さ 2n）", result)]);
    const c = result.slice(0, length);
    emit(`長さ ${length} に切る`, "0 埋めした分の末尾を捨てます。", {}, [clipped("c", c)]);
    return c;
  }
  function karatsuba(input) {
    const a = bigs(input, "a", 64, I64_MIN, I64_MAX, "a"), b = bigs(input, "b", 64, I64_MIN, I64_MAX, "b");
    const {steps, emit} = recorder();
    emit("入力", "long long の係数。convolution_karatsuba は環の上の通常の畳み込みで、どちらかが空なら空です。", {}, [clipped("a", a), clipped("b", b)]);
    if (!a.length || !b.length) { emit("空の結果", "どちらかが空なので空の列を返します。", {}, [vars("結果", [["長さ", "0"]])]); return {steps, answers: {}, result: {c: "（空）"}, raw: ""}; }
    const c = karatsubaRun(LONG, a, b, emit);
    return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
  }
  function convolutionNimber(input) {
    const a = bigs(input, "a", 64, 0n, U64_MAX, "a"), b = bigs(input, "b", 64, 0n, U64_MAX, "b");
    const {steps, emit} = recorder();
    emit("入力", "係数は 64 ビットの nimber（GF(2^64)）。足し算は xor、掛け算は nim 積です。", {}, [clipped("a", a), clipped("b", b)]);
    if (!a.length || !b.length) { emit("空の結果", "どちらかが空なので空の列を返します。", {}, [vars("結果", [["長さ", "0"]])]); return {steps, answers: {}, result: {c: "（空）"}, raw: ""}; }
    const c = karatsubaRun(NIMBER, a, b, emit);
    return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
  }

  // ---- 中間積（middle_product.hpp・fast_middle_product.hpp）------------------------------------
  function middleProduct(input) {
    const F = field(input), a = ints(input, "a", 48, "a"), b = ints(input, "b", 48, "b");
    const {steps, emit} = recorder();
    emit("入力", "h[k] = Σ_i a[k + i]·b[i]（k = 0〜|a| − |b|）。b を窓としてずらしながら内積を取ります。", {}, [clipped("a", a), clipped("b", b)]);
    if (!b.length || a.length < b.length) thrown("invalid_argument", "0 < |b| ≤ |a| にしてください");
    const rb = [...b].reverse(), {product, ntt} = fpsMultiply(a, rb, F);
    emit("b を反転して a と掛ける", `(a · rev(b))[|b| − 1 + k] = h[k] です。${pathText(ntt)}。`, {}, [clipped("rev(b)", rb), clipped("a · rev(b)", product, {hot: range(b.length - 1, a.length)})]);
    const h = product.slice(b.length - 1, a.length);
    emit(`中央の ${h.length} 個を取り出す`, `添字 ${b.length - 1}〜${a.length - 1} が中間積です。全長の積を作るので、両端の ${2 * (b.length - 1)} 個は捨てる分です。`, {}, [clipped("h", h)]);
    return {steps, answers: {}, result: {h: join(h)}, raw: join(h)};
  }
  function fastMiddleProduct(input) {
    const F = field(input), a = ints(input, "a", 48, "a"), b = ints(input, "b", 48, "b");
    const {steps, emit} = recorder();
    emit("入力", "h[k] = Σ_i a[k + i]·b[i]（k = 0〜|a| − |b|）。", {}, [clipped("a", a), clipped("b", b)]);
    if (!b.length || a.length < b.length) thrown("invalid_argument", "0 < |b| ≤ |a| にしてください");
    if (a.length > F.cap) thrown("length_error", `|a| が NTT の上限 ${F.cap} を超えます`);
    const count = a.length - b.length + 1, x = a.map(v => nmod(v, F.p)), y = b.map(v => nmod(v, F.p));
    if (Math.min(count, b.length) <= 16) {
      const h = Array(count).fill(0n);
      for (let i = 0; i < count; ++i) {
        for (let j = 0; j < b.length; ++j) h[i] = (h[i] + x[i + j] * y[j]) % F.p;
        emit(`h[${i}] = Σ_j a[${i} + j]·b[j]`, `出力の個数 ${count} か |b| = ${b.length} が 16 以下なので、窓をずらして直接内積を取ります。`, {i},
          [clipped("a", x, {hot: range(i, i + b.length)}), clipped("h", h, {hot: [i]})]);
      }
      return {steps, answers: {}, result: {h: join(h)}, raw: join(h)};
    }
    let size = 1;
    while (size < a.length) size *= 2;
    const xs = [...x, ...Array(size - a.length).fill(0n)], ys = Array(size).fill(0n);
    for (let i = 0; i < b.length; ++i) ys[i] = y[b.length - 1 - i];
    emit(`長さ ${size} の巡回積を使う`, `全長 ${a.length + b.length - 1} ではなく |a| 以上の 2 冪 ${size} で巡回させます。回り込んで混ざるのは添字 |b| − 2 = ${b.length - 2} 以下だけで、欲しい添字 ${b.length - 1}〜${a.length - 1} は正しいままです。`,
      {size}, [clipped("x（a を 0 埋め）", xs), clipped("y（b を反転して 0 埋め）", ys)]);
    const cyc = Array(size).fill(0n);
    for (let i = 0; i < size; ++i) for (let j = 0; j < size; ++j) cyc[(i + j) % size] = (cyc[(i + j) % size] + xs[i] * ys[j]) % F.p;
    const states = cyc.map((_, i) => (i < b.length - 1 ? "outside" : i < a.length ? "" : "outside"));
    emit("NTT で巡回積", `x と y を長さ ${size} で NTT し、各点積を逆変換します（添字は mod ${size} で回り込む）。`, {},
      [{...clipped("巡回積（灰色は回り込みや 0 埋めで使わない所）", cyc), states: cyc.length <= 24 ? states : undefined}]);
    const h = cyc.slice(b.length - 1, a.length);
    emit(`添字 ${b.length - 1} から ${count} 個を写す`, "回り込みの影響を受けない部分が中間積です。", {}, [clipped("h", h)]);
    return {steps, answers: {}, result: {h: join(h)}, raw: join(h)};
  }

  // ---- 巨大配列の畳み込み（convolution_large.hpp）--------------------------------------------------
  function convolutionLarge(input) {
    const F = field(input), a = ints(input, "a", 40, "a"), b = ints(input, "b", 40, "b");
    const block = big(input, "block", 0n, 1n << 40n, "block_size");
    const {steps, emit} = recorder();
    emit("入力", `block_size = ${block}。各列をこの長さのブロックに分け、ブロック対の積を足し合わせます。`, {}, [clipped("a", a), clipped("b", b)]);
    const nb = Number(block);
    if (!block || (block & (block - 1n)) || nb > F.fpsMax) thrown("invalid_argument", `block_size は ${F.fpsMax}（fps_max_size）以下の正の 2 冪にしてください`);
    if (!a.length || !b.length) { emit("空の結果", "どちらかが空なので空の列を返します。", {}, [vars("結果", [["長さ", "0"]])]); return {steps, answers: {}, result: {c: "（空）"}, raw: ""}; }
    const c = Array(a.length + b.length - 1).fill(0n), rows = [];
    for (let i = 0; i < a.length;) {
      const alen = Math.min(nb, a.length - i);
      for (let j = 0; j < b.length;) {
        const blen = Math.min(nb, b.length - j), {product, ntt} = fpsMultiply(a.slice(i, i + alen), b.slice(j, j + blen), F);
        product.forEach((v, k) => { c[i + j + k] = (c[i + j + k] + v) % F.p; });
        rows.push([`a[${i}..${i + alen - 1}]`, `b[${j}..${j + blen - 1}]`, `${i + j}〜${i + j + product.length - 1}`, ntt ? "NTT" : "素朴"]);
        emit(`a[${i}..${i + alen - 1}] と b[${j}..${j + blen - 1}] の積`, `長さ ${alen} と ${blen} のブロック対を掛け（${pathText(ntt)}）、結果の添字 ${i + j} から足します。各積は NTT の上限に収まります。`, {i, j},
          [table("ブロック対", ["a のブロック", "b のブロック", "足す添字", "掛け方"], rows, {hot: last(rows)}), clipped("c", c, {hot: range(i + j, i + j + product.length)})]);
        j += blen;
      }
      i += alen;
    }
    return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
  }

  // ---- 多次元の畳み込み（multidimensional_convolution.hpp・multidimensional_cyclic_convolution.hpp）------
  const sizes = (input, key, name) => bigs(input, key, 3, 0n, 6n, name).map(Number);
  const tensorPanel = (title, values, dims, opts = {}) => {
    if (dims.length === 2) return grid(title, range(0, dims[0]).map(r => range(0, dims[1]).map(c => S(values[r * dims[1] + c]))),
      {rowLabels: range(0, dims[0]).map(r => `[${r}]`), colLabels: range(0, dims[1]).map(c => `[${c}]`), hot: (opts.hot || []).map(i => [Math.floor(i / dims[1]), i % dims[1]])});
    return clipped(title, values, {hot: opts.hot, labels: values.map((_, i) => digits(i, dims))});
  };
  function digits(index, dims) { // 行優先の添字 → 多重添字
    const out = [];
    for (let d = dims.length - 1; d >= 0; --d) { out.unshift(index % dims[d]); index = Math.floor(index / dims[d]); }
    return `(${out.join(",")})`;
  }
  function multiConv(F, a, as, b, bs, emit) {
    if (as.length !== bs.length) thrown("invalid_argument", "a と b の次元数が違います");
    const volume = dims => { let v = 1; for (const len of dims) { if (!len) thrown("invalid_argument", "各次元の長さは正にしてください"); v *= len; } return v; };
    if (volume(as) !== a.length || volume(bs) !== b.length) thrown("invalid_argument", "係数の個数が形の積と違います");
    const dims = as.map((x, i) => x + bs[i] - 1), count = dims.reduce((x, y) => x * y, 1);
    if (count > F.cap) thrown("length_error", `結果の要素数 ${count} が NTT の上限 ${F.cap} を超えます`);
    const strides = Array(dims.length).fill(0);
    for (let i = dims.length - 1, s = 1; i >= 0; --i) { strides[i] = s; s *= dims[i]; }
    const encode = (f, shapeOf) => {
      const maximum = shapeOf.reduce((s, len, i) => s + (len - 1) * strides[i], 0), out = Array(maximum + 1).fill(0n), rows = [];
      f.forEach((v, i) => {
        let index = i, target = 0;
        for (let d = shapeOf.length - 1; d >= 0; --d) { target += (index % shapeOf[d]) * strides[d]; index = Math.floor(index / shapeOf[d]); }
        out[target] = v; rows.push([S(i), digits(i, shapeOf), S(target)]);
      });
      return {out, rows};
    };
    const ea = encode(a, as), eb = encode(b, bs);
    emit("結果の形と 1 次元への埋め込み", `結果の形は各次元 a + b − 1 = (${dims.join(", ")})。この形の行優先の歩幅 (${strides.join(", ")}) で a・b の各要素を 1 次元の位置へ置きます（Kronecker 置換）。和の添字が繰り上がらないので、1 次元の積がそのまま多次元の積になります。`,
      {count}, [table("a の置き場所", ["a の番号", "多重添字", "1 次元の位置"], ea.rows), table("b の置き場所", ["b の番号", "多重添字", "1 次元の位置"], eb.rows)]);
    const whole = exact(ea.out.map(x => nmod(x, F.p)), eb.out.map(x => nmod(x, F.p))).map(x => x % F.p);
    const coefficients = [...whole, ...Array(Math.max(0, count - whole.length)).fill(0n)].slice(0, count);
    emit("1 次元で畳み込む", `長さ ${ea.out.length} と ${eb.out.length} の列を convolution（NTT）で掛け、長さ ${count} にそろえます。`, {},
      [clipped("埋め込んだ a", ea.out), clipped("埋め込んだ b", eb.out), tensorPanel(`結果（形 ${dims.join("×") || "スカラー"}）`, coefficients, dims)]);
    return {dims, coefficients};
  }
  function multidimensionalConvolution(input) {
    const F = field(input), as = sizes(input, "ashape", "a の形"), a = ints(input, "a", 36, "a"), bs = sizes(input, "bshape", "b の形"), b = ints(input, "b", 36, "b");
    const {steps, emit} = recorder();
    emit("入力", "テンソルは行優先（最後の次元が最速）で並べた列です。0 次元は要素 1 個のスカラー。結果は巡回させない通常の多次元の積です。", {},
      [clipped(`a（形 ${as.join("×") || "スカラー"}）`, a), clipped(`b（形 ${bs.join("×") || "スカラー"}）`, b)]);
    const {dims, coefficients} = multiConv(F, a, as, b, bs, emit);
    const raw = `${join(dims)} | ${join(coefficients)}`;
    return {steps, answers: {}, result: {shape: dims.join(" × ") || "（0 次元）", coefficients: join(coefficients)}, raw};
  }
  function multidimensionalCyclic(input) {
    const F = field(input), dims = sizes(input, "shape", "形"), a = ints(input, "a", 36, "a"), b = ints(input, "b", 36, "b");
    const {steps, emit} = recorder();
    emit("入力", `形 (${dims.join(", ")}) の各軸を Z/s で回り込む巡回の積です。テンソルは行優先の列。`, {}, [tensorPanel("a", a.length === dims.reduce((x, y) => x * y, 1) ? a : [], dims), tensorPanel("b", b.length === dims.reduce((x, y) => x * y, 1) ? b : [], dims)]);
    const full = multiConv(F, a, dims, b, dims, emit), out = Array(a.length).fill(0n), rows = [];
    full.coefficients.forEach((v, i) => {
      let index = i, dest = 0, stride = 1;
      for (let j = dims.length - 1; j >= 0; --j) { dest += (index % full.dims[j] % dims[j]) * stride; index = Math.floor(index / full.dims[j]); stride *= dims[j]; }
      out[dest] = (out[dest] + v) % F.p;
      rows.push([digits(i, full.dims), digits(dest, dims), S(v), S(out[dest])]);
    });
    emit("各軸で回り込ませて足す", `通常の積の添字 (i_0, …) を各軸の長さで割った余り (i_0 mod s_0, …) の位置へ足します。`, {},
      [table("回り込み", ["通常の積の添字", "行き先", "値", "行き先の和"], rows.slice(-16), {hot: last(rows.slice(-16))}), tensorPanel("結果", out, dims)]);
    return {steps, answers: {}, result: {c: join(out)}, raw: join(out)};
  }

  // ---- 乗法剰余添字の畳み込み（multiplicative_convolution.hpp）---------------------------------------
  const isPrimeSmall = n => { if (n < 2) return false; for (let d = 2; d * d <= n; ++d) if (n % d === 0) return false; return true; };
  function primitiveRoot(p) {
    const factors = []; let r = p - 1;
    for (let d = 2; d <= Math.floor(r / d); ++d) if (r % d === 0) { factors.push(d); while (r % d === 0) r /= d; }
    if (r > 1) factors.push(r);
    let root = 1;
    for (;; ++root) if (factors.every(d => powmod(BigInt(root), BigInt((p - 1) / d), BigInt(p)) !== 1n)) break;
    return {root, factors};
  }
  function multiplicativeConvolution(input) {
    const F = field(input), a = ints(input, "a", 41, "a"), b = ints(input, "b", 41, "b");
    const {steps, emit} = recorder(), p = a.length;
    emit("入力", "c[k] = Σ_{i·j mod p = k} a[i]·b[j]。添字の法 p は列の長さです。", {}, [clipped("a", a), clipped("b", b)]);
    if (p !== b.length || !isPrimeSmall(p)) thrown("invalid_argument", "a と b の長さは同じ素数 p にしてください");
    const {root, factors} = primitiveRoot(p), x = a.map(v => nmod(v, F.p)), y = b.map(v => nmod(v, F.p));
    const sa = x.reduce((s, v) => (s + v) % F.p, 0n), sb = y.reduce((s, v) => (s + v) % F.p, 0n);
    const out = Array(p).fill(0n);
    out[0] = ((x[0] * sb + y[0] * sa) % F.p - x[0] * y[0] % F.p + F.p) % F.p;
    emit("添字 0 を先に決める", `i = 0 か j = 0 なら積は 0。c[0] = a[0]·Σb + b[0]·Σa − a[0]·b[0] = ${out[0]}。p − 1 = ${p - 1} の素因数 (${factors.join(", ") || "なし"}) を使って、最小の原始根 g = ${root} を探します。`,
      {root}, [vars("和", [["Σa", S(sa)], ["Σb", S(sb)], ["c[0]", S(out[0])]])]);
    const index = [], xs = [], ys = [];
    for (let i = 0, v = 1; i < p - 1; ++i) { index.push(v); xs.push(a[v]); ys.push(b[v]); v = v * root % p; }
    emit("添字を g の指数に並べ替える", `1〜p − 1 は g^e と書けるので、i·j は指数の和 e_i + e_j（mod p − 1）になります。x[e] = a[g^e]、y[e] = b[g^e]。`, {},
      [strip("g^e（e = 0〜p − 2）", index.map(S), {labels: index.map((_, e) => `e=${e}`)}), clipped("x[e] = a[g^e]", xs), clipped("y[e] = b[g^e]", ys)]);
    const {product, ntt} = fpsMultiply(xs, ys, F);
    emit("指数で畳み込む", `${pathText(ntt)}。長さ ${product.length} の積を mod p − 1 で折り返して、元の添字 g^e へ足します。`, {}, [clipped("x · y", product)]);
    product.forEach((v, i) => { const k = index[i % (p - 1)]; out[k] = (out[k] + v) % F.p; });
    emit("元の添字へ戻す", "c[g^(e mod (p − 1))] += (x · y)[e]。", {}, [clipped("c", out)]);
    return {steps, answers: {}, result: {c: join(out)}, raw: join(out)};
  }

  // ---- Relaxed（オンライン）畳み込み（relaxed_convolution.hpp）----------------------------------------
  function relaxedConvolution(input) {
    const F = field(input), terms = Number(big(input, "terms", 0n, 1n << 30n, "項数 terms"));
    const ops = (input.ops || []).map((op, k) => {
      if (!Array.isArray(op) || op[0] !== "append" || op.length !== 3) fail(`${k + 1} 番目の操作は append a b にしてください。`);
      return op.slice(1).map((x, i) => { const v = big({x}, "x", I32_MIN, I32_MAX, `${k + 1} 番目の append の${i ? "b" : "a"}`); return v; });
    });
    if (ops.length > 40) fail("append は 40 回までにしてください。");
    const {steps, emit} = recorder();
    if (terms > F.fpsMax) thrown("length_error", `項数 ${terms} が fps_max_size ${F.fpsMax} を超えます`);
    if (terms > 40) fail("図では項数 terms を 40 までにしています。");
    const A = [], B = [], sums = Array(terms).fill(0n), answers = {}, outs = [];
    const panels = (hotSums = [], hotA = [], hotB = []) => [clipped("受け取った a", A, {hot: hotA}), clipped("受け取った b", B, {hot: hotB}), clipped("予約した和 sums（後の出力へ先に足した分）", sums, {hot: hotSums})];
    emit(`RelaxedConvolution(${terms})`, `最大 ${terms} 項。append(a_t, b_t) を呼ぶたびに c_t = Σ_{i+j=t} a_i·b_j を返します。後の項は前の出力に依存してよい（オンライン）。`, {terms}, panels(), -1);
    let failed = false;
    ops.forEach(([x, y], k) => {
      if (A.length === terms) {
        answers[k] = "length_error（満杯）"; failed = true;
        emit(`append(${x}, ${y})：満杯`, `すでに ${terms} 項受け取ったので length_error です（状態は変わりません）。`, {t: A.length}, panels(), k);
        return;
      }
      const t = A.length;
      A.push(nmod(x, F.p)); B.push(nmod(y, F.p));
      let value = (sums[t] + A[t] * B[0]) % F.p;
      if (t) value = (value + A[0] * B[t]) % F.p;
      const rows = [["予約済み sums[" + t + "]", S(sums[t])], [`a_${t}·b_0`, S(A[t] * B[0] % F.p)]];
      if (t) rows.push([`a_0·b_${t}`, S(A[0] * B[t] % F.p)]);
      rows.push(["c_" + t, S(value)]);
      const count = t + 1, moves = [];
      for (let block = 1; block <= Math.floor(count / 2) && count % block === 0; block *= 2) {
        if (count === terms) break;
        const transfer = (xs, ys, label) => {
          const {product} = fpsMultiply(xs, ys, F);
          for (let j = 0; j < product.length && j < terms - count; ++j) sums[count + j] = (sums[count + j] + product[j]) % F.p;
          moves.push([label, `${count}〜${Math.min(terms, count + product.length) - 1}`]);
        };
        transfer(A.slice(count - block, count), B.slice(block, 2 * block), `a[${count - block}..${count - 1}] · b[${block}..${2 * block - 1}]`);
        if (count !== 2 * block) transfer(A.slice(block, 2 * block), B.slice(count - block, count), `a[${block}..${2 * block - 1}] · b[${count - block}..${count - 1}]`);
      }
      answers[k] = S(value); outs.push(S(value));
      emit(`append(${x}, ${y}) → c_${t} = ${value}`, moves.length
        ? `c_${t} は予約済みの和に、まだ誰も足していない a_${t}·b_0 と a_0·b_${t} を足したもの。続けて、t + 1 = ${count} を割り切る 2 冪の大きさのブロックの積を後の項へ予約します（各添字対 (i, j) はちょうど 1 回だけ数える）。`
        : `c_${t} は予約済みの和に a_${t}·b_0${t ? ` と a_0·b_${t}` : ""} を足したもの。この回は予約するブロックがありません。`,
        {t}, [table("c_t の内訳", ["項", "値"], rows, {hot: last(rows)}), table("予約したブロックの積", ["積", "足す添字"], moves, {empty: "なし"}), ...panels(moves.length ? range(count, terms) : [], [t], [t])], k);
    });
    const raw = [...outs, ...(failed ? ["EXC length_error"] : [])].join(" ");
    return {steps, answers, result: {c: outs.join(" ") || "（なし）"}, raw};
  }

  // ---- 転置原理・固定した核の畳み込み（transposed_convolution.hpp）-----------------------------------
  function transposedConvolution(input) {
    const F = field(input), kernel = ints(input, "kernel", 16, "核 kernel");
    const n = Number(big(input, "inputSize", 0n, 16n, "input_size")), out = Number(big(input, "outputSize", 0n, 40n, "output_size"));
    const op = choose(input, "op", ["apply", "transpose"], "apply", "操作"), vec = ints(input, "vector", 40, op === "apply" ? "x" : "weights");
    const {steps, emit} = recorder();
    emit("入力", `x ↦ (kernel * x) の先頭 output_size 個という線形写像（行列 M[r][c] = kernel[r − c]）と、その転置 M^T を、同じ核のスペクトルで計算します。`, {},
      [clipped("kernel", kernel), vars("大きさ", [["input_size", S(n)], ["output_size", S(out)]])]);
    if (!kernel.length || !n) thrown("invalid_argument", "核は空でなく、input_size は正にしてください");
    const [full, size] = shape(kernel.length, n, F.cap);
    if (out > full) thrown("invalid_argument", `output_size は通常の積の長さ ${full} 以下にしてください`);
    const kp = [...kernel.map(v => nmod(v, F.p)), ...Array(size - kernel.length).fill(0n)], spectrum = nttTransform(kp, false, F);
    const matrix = range(0, out).map(r => range(0, n).map(c => (r - c >= 0 && r - c < kernel.length ? S(kp[r - c]) : "0")));
    emit("前計算：核のスペクトル", `長さ ${size}（通常の積の長さ ${full} 以上の 2 冪）へ 0 埋めした核を NTT しておきます。apply も transpose もこれを使い回します。`, {size},
      [grid("写像の行列 M（行 = 出力、列 = 入力）", matrix, {rowLabels: range(0, out).map(r => `y${r}`), colLabels: range(0, n).map(c => `x${c}`), empty: "output_size = 0"}), clipped("核のスペクトル K", spectrum)]);
    const need = op === "apply" ? n : out;
    if (vec.length !== need) thrown("invalid_argument", `${op === "apply" ? "apply の x" : "transpose の weights"} の長さは ${need} にしてください`);
    const v = [...vec.map(x => nmod(x, F.p)), ...Array(size - vec.length).fill(0n)].slice(0, size), V = nttTransform(v, false, F);
    emit(`${op === "apply" ? "x" : "weights"} を NTT`, `長さ ${size} へ 0 埋めして変換します。`, {}, [clipped("入力を 0 埋め", v), clipped("そのスペクトル", V)]);
    const prod = V.map((x, i) => x * (op === "apply" ? spectrum[i] : spectrum[(size - i) % size]) % F.p);
    emit(op === "apply" ? "K と各点積" : "K を反転して各点積",
      op === "apply" ? "通常の積 kernel * x のスペクトルです。" : `転置は y[i]·K[(size − i) mod size]。K の添字を反転するのは、核を逆向きに読む（相関を取る）ことに当たります。`, {},
      [clipped("各点積", prod, {})]);
    const back = nttTransform(prod, true, F), res = back.slice(0, op === "apply" ? out : n);
    emit(`逆 NTT して先頭 ${res.length} 個`, op === "apply" ? "y = M·x です。" : "M^T·weights です（M の転置を、行列を作らずに掛けた）。", {}, [clipped("逆変換", back, {hot: range(0, res.length)}), clipped("結果", res)]);
    return {steps, answers: {}, result: {c: join(res)}, raw: join(res)};
  }

  // ---- Chirp-Z 変換（chirp_z.hpp）--------------------------------------------------------------------
  function chirpZ(input) {
    const F = field(input), f = ints(input, "f", 16, "f");
    const start = big(input, "start", I32_MIN, I32_MAX, "start"), ratio = big(input, "ratio", I32_MIN, I32_MAX, "ratio"), count = Number(big(input, "count", 0n, 24n, "count"));
    const {steps, emit} = recorder();
    emit("入力", `f(start·ratio^k)（k = 0〜count − 1）を求めます。等比数列の点での多点評価です。`, {}, [clipped("f の係数", f), vars("点", [["start", S(start)], ["ratio", S(ratio)], ["count", S(count)]])]);
    if (!count) { emit("count = 0", "空の列を返します。", {}, []); return {steps, answers: {}, result: {c: "（空）"}, raw: ""}; }
    if (!f.length) { const z = Array(count).fill(0n); emit("f が空", "零多項式なので値はすべて 0 です。", {}, [clipped("結果", z)]); return {steps, answers: {}, result: {c: join(z)}, raw: join(z)}; }
    const s = nmod(start, F.p), r = nmod(ratio, F.p), fp = f.map(v => nmod(v, F.p));
    if (!r) {
      const res = Array(count).fill(fp[0]);
      res[0] = fp.reduceRight((v, c) => (v * s + c) % F.p, 0n);
      emit("ratio ≡ 0", `2 番目以降の点はすべて 0 なので値は f(0) = ${fp[0]}。最初の点だけ Horner 法で f(start) = ${res[0]} を求めます。`, {}, [clipped("結果", res)]);
      return {steps, answers: {}, result: {c: join(res)}, raw: join(res)};
    }
    const [len] = shape(f.length, count, F.cap);
    shape(f.length, len, F.cap);
    const tri = [1n], itri = [1n], inv = powmod(r, F.p - 2n, F.p);
    for (let i = 1, pw = 1n, ipw = 1n; i < len; ++i) { tri.push(tri[i - 1] * pw % F.p); itri.push(itri[i - 1] * ipw % F.p); pw = pw * r % F.p; ipw = ipw * inv % F.p; }
    emit("r^(i(i−1)/2) の表", `i·k = C(i + k, 2) − C(i, 2) − C(k, 2) を使うと r^(ik) = r^C(i+k,2) / (r^C(i,2)·r^C(k,2)) です。triangle[i] = r^C(i,2) とその逆数を長さ ${len} まで作ります。`, {},
      [clipped("triangle[i] = r^(i(i−1)/2)", tri), clipped("その逆数", itri)]);
    const A = Array(f.length).fill(0n);
    for (let i = 0, pw = 1n; i < f.length; ++i) { A[f.length - 1 - i] = fp[i] * pw % F.p * itri[i] % F.p; pw = pw * s % F.p; }
    emit("係数に start^i / r^C(i,2) を掛けて反転", "f(s·r^k) = Σ_i f_i s^i r^(ik) = (1/r^C(k,2)) Σ_i (f_i s^i / r^C(i,2))·r^C(i+k,2)。和を畳み込みにするため反転します。", {}, [clipped("反転した係数", A)]);
    const {product, ntt} = fpsMultiply(A, tri, F);
    emit("triangle と掛ける", `${pathText(ntt)}。添字 |f| − 1 + k が k 番目の点の和です。`, {}, [clipped("積", product, {hot: range(f.length - 1, f.length - 1 + count)})]);
    const res = range(0, count).map(k => product[f.length - 1 + k] * itri[k] % F.p);
    emit("1/r^C(k,2) を掛けて完成", "count 個の値が求まりました。", {}, [clipped("f(start·ratio^k)", res)]);
    return {steps, answers: {}, result: {c: join(res)}, raw: join(res)};
  }

  const MODELS = {
    convolution_mod: convolutionMod, convolution_u64: convolutionU64, convolution_nimber: convolutionNimber, karatsuba,
    middle_product: middleProduct, fast_middle_product: fastMiddleProduct, convolution_large: convolutionLarge,
    multidimensional_convolution: multidimensionalConvolution, multidimensional_cyclic_convolution: multidimensionalCyclic,
    multiplicative_convolution: multiplicativeConvolution, relaxed_convolution: relaxedConvolution, transposed_convolution: transposedConvolution, chirp_z: chirpZ,
  };
  const api = {MODES: Object.keys(MODELS), helpers: {field, shape, clipped, nttTransform, fpsMultiply, nimProduct, choose}, run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    return {...out, steps: clone(out.steps), result: clone(out.result), answers: clone(out.answers)};
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.ConvProduct = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
