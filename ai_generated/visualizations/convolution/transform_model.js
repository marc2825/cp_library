// 畳み込み（convolution）のうち、polynomial_extensions・transform_a から移した「変換そのもの」の 7 件の教材用モデル
// （Goldilocks 素数の 64 ビット NTT・AVX2 NTT・NTT の長さの倍化・Rader FFT・Bluestein FFT・FWHT・AND/OR/XOR 畳み込み）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ convolution/*.hpp（FWHT と AND/OR/XOR は set_function/*.hpp）の C++ と
// 同じ式・同じ順序・同じ例外の条件で動かす。整数は BigInt、浮動小数点は C++ と同じ順の double 演算（三角関数だけは JS の Math を使う）。
//
//   ConvTransform.run(id, input) → {steps, answers, result, raw}（形は NTModular と同じ）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const CP = typeof module !== "undefined" && module.exports ? require("./product_model.js") : root.ConvProduct;
  const {clone, fail, thrown, bigs, recorder, strip, table, vars, last, nmod, powmod, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const {field, shape, clipped, nttTransform, choose} = CP.helpers;
  const flag = (input, key, name) => choose(input, key, ["0", "1"], "0", name) === "1";
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const pow2 = n => n > 0 && (n & (n - 1)) === 0;
  function bitReverse(a) {
    const n = a.length, swaps = [];
    for (let i = 1, j = 0; i < n; ++i) {
      let bit = n >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) { [a[i], a[j]] = [a[j], a[i]]; swaps.push(`${i}↔${j}`); }
    }
    return swaps;
  }

  // ---- 64 ビット NTT（ntt64.hpp、法 2^64 − 2^32 + 1）------------------------------------------------
  const G64 = 18446744069414584321n;
  function ntt64Trace(values, inverse, emit, label) {
    const n = values.length, a = values.map(x => (x >= G64 ? x - G64 : x));
    if (!n) return a;
    if (!pow2(n)) thrown("invalid_argument", "NTT64 の長さは 2 冪にしてください");
    if (emit) emit(`${label}：法の範囲へ`, "2^64 − 2^32 + 1 以上の値（uint64_t ではたかだか 1 回）から法を引きます。", {}, [clipped(label, a)]);
    const swaps = bitReverse(a);
    if (emit) emit(`${label}：ビット反転の順へ`, swaps.length ? `添字のビットを反転した位置と入れ替えます（${swaps.join("、")}）。` : "入れ替えはありません。", {}, [clipped(label, a)]);
    for (let len = 2, stage = 1; len <= n; len *= 2, ++stage) {
      let r = powmod(7n, G64 - 1n >> BigInt(stage), G64);
      if (inverse) r = powmod(r, G64 - 2n, G64);
      const rows = [];
      for (let i = 0; i < n; i += len) {
        let w = 1n;
        for (let j = 0; j < len / 2; ++j) {
          const u = a[i + j], v = a[i + j + len / 2] * w % G64;
          a[i + j] = (u + v) % G64; a[i + j + len / 2] = (u - v + G64) % G64;
          if (rows.length < 8) rows.push([`(${i + j}, ${i + j + len / 2})`, S(w), S(a[i + j]), S(a[i + j + len / 2])]);
          w = w * r % G64;
        }
      }
      if (emit) emit(`${label}：長さ ${len} の段`, `1 の原始 ${len} 乗根 r = 7^((p−1)/${len})${inverse ? " の逆数" : ""} = ${r} で、各ブロックの前半 u と後半 v を (u + w·v, u − w·v) に置き換えます。剰余は 128 ビット積を割り算なしで縮める（2^64 ≡ 2^32 − 1）。`,
        {len}, [table(`バタフライ（最初の ${rows.length} 組）`, ["組", "w", "上 u + w·v", "下 u − w·v"], rows), clipped(label, a)]);
      if (len === n) break;
    }
    if (inverse) {
      const c = powmod(BigInt(n), G64 - 2n, G64);
      for (let i = 0; i < n; ++i) a[i] = a[i] * c % G64;
      if (emit) emit(`${label}：1/n を掛ける`, `逆変換の最後に n = ${n} の逆数を掛けます。`, {}, [clipped(label, a)]);
    }
    return a;
  }
  function ntt64(input) {
    const op = choose(input, "op", ["transform", "convolution"], "transform", "操作"), inverse = op === "transform" && flag(input, "inverse", "inverse");
    const a = bigs(input, "a", 16, 0n, U64_MAX, "a"), b = op === "convolution" ? bigs(input, "b", 16, 0n, U64_MAX, "b") : [];
    const {steps, emit} = recorder();
    if (op === "transform") {
      emit("入力", `法 p = 2^64 − 2^32 + 1（Goldilocks 素数）、原始根 7。${inverse ? "逆" : "順"}変換 ntt64(a, ${inverse}) です。`, {}, [clipped("a", a)]);
      const out = ntt64Trace(a, inverse, emit, "a");
      if (!a.length) emit("空", "空の列は何もしません。", {}, []);
      return {steps, answers: {}, result: {a: join(out) || "（空）"}, raw: join(out)};
    }
    emit("入力", "convolution_ntt64(a, b)：Goldilocks 素数で畳み込みます。係数は法より小さい値として正確に求まります。", {}, [clipped("a", a), clipped("b", b)]);
    const [size, padded] = shape(a.length, b.length, 2 ** 32);
    if (!size) { emit("空の結果", "どちらかが空なので空の列を返します。", {}, []); return {steps, answers: {}, result: {c: "（空）"}, raw: ""}; }
    const x = ntt64Trace([...a, ...Array(padded - a.length).fill(0n)], false, null), y = ntt64Trace([...b, ...Array(padded - b.length).fill(0n)], false, null);
    emit(`長さ ${padded} へ 0 埋めして順変換`, "a と b をそれぞれ ntt64 します（各段は「変換」を選ぶと追えます）。", {padded}, [clipped("A = ntt64(a)", x), clipped("B = ntt64(b)", y)]);
    const prod = x.map((v, i) => v * y[i] % G64);
    emit("各点積", "C[i] = A[i]·B[i] mod p。", {}, [clipped("C", prod)]);
    const c = ntt64Trace(prod, true, null).slice(0, size);
    emit(`逆変換して長さ ${size} に切る`, "逆変換で畳み込みの係数に戻します。", {}, [clipped("c", c)]);
    return {steps, answers: {}, result: {c: join(c)}, raw: join(c)};
  }

  // ---- AVX2 の NTT（ntt_avx2.hpp）------------------------------------------------------------------
  function nttAvx2(input) {
    const F = field(input), inverse = flag(input, "inverse", "inverse"), force = flag(input, "force", "force_scalar");
    const a = bigs(input, "a", 32, I32_MIN, I32_MAX, "a");
    const {steps, emit} = recorder();
    emit("入力", `ntt_avx2<${F.p}>(a, ${inverse}, ${force})。値は ntt と同じで、AVX2 が使える CPU では 8 個ずつまとめて計算します。`, {}, [clipped("a", a)]);
    const n = a.length;
    if (!n) { emit("空", "空の列は何もしません。", {}, []); return {steps, answers: {}, result: {a: "（空）"}, raw: ""}; }
    if (!pow2(n)) thrown("invalid_argument", "NTT の長さは 2 冪にしてください");
    if (n > F.cap) thrown("length_error", `長さが法の上限 ${F.cap} を超えます`);
    if (force) {
      const out = nttTransform(a, inverse, F);
      emit("スカラー版 ntt を呼ぶ", "force_scalar = true なので AVX2 を使わず、通常の ntt<Mod, Root> と同じ計算です（各段は NTT の図解で追える）。", {}, [clipped("結果", out)]);
      return {steps, answers: {}, result: {a: join(out)}, raw: join(out)};
    }
    const p = F.p, R = (1n << 32n) % p, Rinv = powmod(R, p - 2n, p), mont = x => x * R % p, back = x => x * Rinv % p;
    const m = a.map(x => mont(nmod(x, p)));
    const view = title => [clipped(`${title}（Montgomery 形 x·2^32 mod p）`, m), clipped("通常の値に直すと", m.map(back))];
    emit("Montgomery 形にする", `各値を x·R mod p（R = 2^32 mod p = ${R}）で持ちます。2 つの Montgomery 形の積を R で割る操作が、32 ビット整数の積と足し算だけでできるからです（割り算なし）。`, {R: S(R)}, view("a"));
    const swaps = bitReverse(m);
    emit("ビット反転の順へ", swaps.length ? `入れ替え：${swaps.join("、")}。` : "入れ替えはありません。", {}, view("a"));
    for (let len = 2; len <= n; len *= 2) {
      let r = powmod(F.g, (p - 1n) / BigInt(len), p);
      if (inverse) r = powmod(r, p - 2n, p);
      const plain = [], w = [];
      for (let j = 0, c = 1n; j < len / 2; ++j) { plain.push(c); w.push(mont(c)); c = c * r % p; }
      let vec = 0, scalar = 0;
      for (let i = 0; i < n; i += len) {
        let j = 0;
        for (; j + 8 <= len / 2; j += 8, ++vec) for (let l = 0; l < 8; ++l) {
          const u = m[i + j + l], v = m[i + j + l + len / 2] * w[j + l] % p * Rinv % p;
          m[i + j + l] = (u + v) % p; m[i + j + l + len / 2] = (u - v + p) % p;
        }
        for (; j < len / 2; ++j, ++scalar) {
          const u = m[i + j], v = m[i + j + len / 2] * plain[j] % p;
          m[i + j] = (u + v) % p; m[i + j + len / 2] = (u - v + p) % p;
        }
      }
      emit(`長さ ${len} の段`, len / 2 >= 8
        ? `半分の長さ ${len / 2} ≥ 8 なので、8 組のバタフライを 1 回の AVX2 命令列で計算します（${vec} 回）。w も Montgomery 形で持ち、積は Montgomery 乗算です。`
        : `半分の長さ ${len / 2} < 8 なので AVX2 にまとめられず、通常の w（Montgomery 形でない）を掛けるスカラーのループです（${scalar} 組）。Montgomery 形 × 通常の値は Montgomery 形のままです。`,
        {len}, [strip("この段の w（通常の値）", plain.map(S)), ...view("a")]);
      if (len === n) break;
    }
    let scale = Rinv;
    if (inverse) scale = scale * powmod(BigInt(n), p - 2n, p) % p;
    const out = m.map(x => x * scale % p);
    emit(inverse ? "R⁻¹ と 1/n を掛けて戻す" : "R⁻¹ を掛けて戻す", `Montgomery 形から通常の値へ戻します${inverse ? "（逆変換の 1/n もまとめて掛ける）" : ""}。結果は ntt<${F.p}> と同じです。`, {}, [clipped("結果", out)]);
    return {steps, answers: {}, result: {a: join(out)}, raw: join(out)};
  }

  // ---- NTT の長さの倍化（ntt_doubling.hpp）-------------------------------------------------------------
  function nttDoubling(input) {
    const F = field(input), t = bigs(input, "a", 16, I32_MIN, I32_MAX, "変換済みの列");
    const {steps, emit} = recorder(), n = t.length;
    emit("入力", `長さ n の係数列 f の変換（ntt の結果）から、0 埋めして長さ 2n にした f の変換を作ります。`, {}, [clipped("ntt(f)（長さ n）", t)]);
    if (!n) { emit("空", "空の列は何もしません。", {}, []); return {steps, answers: {}, result: {a: "（空）"}, raw: ""}; }
    if (!pow2(n)) thrown("invalid_argument", "長さは 2 冪にしてください");
    if (n > F.cap / 2) thrown("length_error", `2n が法の上限 ${F.cap} を超えます`);
    const coeffs = nttTransform(t, true, F);
    emit("逆変換で係数へ戻す", "f の係数 f_0〜f_(n−1) です。", {}, [clipped("f", coeffs)]);
    const r = powmod(F.g, (F.p - 1n) / BigInt(2 * n), F.p), twisted = [];
    for (let i = 0, w = 1n; i < n; ++i) { twisted.push(coeffs[i] * w % F.p); w = w * r % F.p; }
    emit(`ζ^i を掛ける（ζ は 1 の原始 ${2 * n} 乗根 ${r}）`, `長さ 2n の変換の奇数番目は f(ζ·ω^k)（ω = ζ²）なので、f_i·ζ^i の長さ n の変換で求まります。`, {}, [clipped("f_i·ζ^i", twisted)]);
    const odd = nttTransform(twisted, false, F);
    emit("順変換：奇数番目の値", "これが長さ 2n の変換の添字 1, 3, 5, … です。", {}, [clipped("奇数番目", odd)]);
    const result = [];
    for (let i = 0; i < n; ++i) result.push(nmod(t[i], F.p), odd[i]);
    emit("偶数番目と交互に並べる", "偶数番目は ω^(2k) = 元の長さ n の単位根での値なので、入力そのものです。", {}, [clipped("長さ 2n の変換", result, {hot: range(0, n).map(i => 2 * i + 1)})]);
    return {steps, answers: {}, result: {a: join(result)}, raw: join(result)};
  }

  // ---- 複素 FFT（fft.hpp と同じ double の演算順）--------------------------------------------------------
  const cadd = (x, y) => [x[0] + y[0], x[1] + y[1]], csub = (x, y) => [x[0] - y[0], x[1] - y[1]];
  const cmul = (x, y) => [x[0] * y[0] - x[1] * y[1], x[0] * y[1] + x[1] * y[0]];
  const finite = x => Number.isFinite(x[0]) && Number.isFinite(x[1]);
  function fft(a, inverse) {
    const n = a.length;
    if (!n) return;
    if (!pow2(n)) thrown("invalid_argument", "FFT の長さは 2 冪にしてください");
    bitReverse(a);
    const pi = Math.acos(-1);
    for (let len = 2; len <= n; len *= 2) {
      const ang = (inverse ? -2 : 2) * pi / len, r = [Math.cos(ang), Math.sin(ang)];
      for (let first = 0; first < n; first += len) {
        let w = [1, 0];
        for (let j = 0; j < len / 2; ++j) {
          const u = a[first + j], v = cmul(a[first + j + len / 2], w), left = cadd(u, v), right = csub(u, v);
          if (!finite(left) || !finite(right)) thrown("overflow_error", "FFT の途中の値が有限でなくなりました");
          a[first + j] = left; a[first + j + len / 2] = right;
          w = cmul(w, r);
        }
      }
      if (len === n) break;
    }
    if (inverse) for (let i = 0; i < n; ++i) a[i] = [a[i][0] / n, a[i][1] / n];
  }
  const round6 = v => { const r = Math.round(v * 1e6) / 1e6; return Object.is(r, -0) || Math.abs(r) < 5e-7 ? 0 : r; };
  const cshow = x => { const re = round6(x[0]), im = round6(x[1]); return im === 0 ? S(re) : re === 0 ? `${im}i` : `${re}${im < 0 ? " − " : " + "}${Math.abs(im)}i`; };
  const craw = x => `${Math.round(x[0] * 1e6)},${Math.round(x[1] * 1e6)}`;
  const cstrip = (title, values, opts = {}) => clipped(title, values.map(cshow), opts);
  function complexes(input, key, maxLen) {
    const raw = input[key] === undefined ? [] : input[key], xs = typeof raw === "string" ? raw.trim().split(/\s+/).filter(Boolean) : raw;
    if (!Array.isArray(xs) || xs.length > maxLen) fail(`${key} は 0〜${maxLen} 個の複素数（実部,虚部）にしてください。`);
    return xs.map((t, i) => {
      const parts = String(t).split(","), nums = parts.map(Number);
      if (parts.length > 2 || parts.some(x => !x.trim()) || nums.some(x => !Number.isFinite(x) || Math.abs(x) > 1e6))
        fail(`${key} の ${i + 1} 番目は「実部」か「実部,虚部」で、各成分を −10^6〜10^6 にしてください。`);
      return [nums[0], parts.length > 1 ? nums[1] : 0];
    });
  }
  const isPrimeSmall = n => { if (n < 2) return false; for (let d = 2; d * d <= n; ++d) if (n % d === 0) return false; return true; };

  // ---- Rader FFT（rader_fft.hpp）--------------------------------------------------------------------
  function raderFft(input) {
    const a = complexes(input, "a", 13), inverse = flag(input, "inverse", "inverse"), n = a.length;
    const {steps, emit} = recorder();
    emit("入力", `長さ n の DFT A[k] = Σ_j a[j]·exp(${inverse ? "−" : "+"}2πi·jk/n)${inverse ? " / n" : ""} を、n が素数のとき長さ n − 1 の巡回畳み込みに直して求めます。`, {}, [cstrip("a", a)]);
    if (!isPrimeSmall(n)) thrown("invalid_argument", "Rader FFT の長さは素数にしてください");
    const factors = []; let rem = n - 1;
    for (let p = 2; p <= Math.floor(rem / p); ++p) if (rem % p === 0) { factors.push(p); while (rem % p === 0) rem /= p; }
    if (rem > 1) factors.push(rem);
    let g = 1;
    for (;; ++g) if (factors.every(p => powmod(BigInt(g), BigInt((n - 1) / p), BigInt(n)) !== 1n)) break;
    const [size, padded] = shape(n - 1, n - 1, 2 ** 52);
    const index = [1];
    for (let i = 1; i < n - 1; ++i) index.push(index[i - 1] * g % n);
    emit(`原始根 g = ${g} で添字を並べる`, `1〜n − 1 は g^e（e = 0〜n − 2）と書けます。j = g^(−e')、k = g^e と置くと jk = g^(e − e') なので、A[g^e] − a[0] は e について巡回畳み込みになります。`, {g},
      [strip("g^e", index.map(S), {labels: index.map((_, e) => `e=${e}`)})]);
    const x = Array(padded).fill(null).map(() => [0, 0]), y = Array(padded).fill(null).map(() => [0, 0]), result = Array(n).fill(null).map(() => [0, 0]);
    result[0] = a[0];
    const angle = (inverse ? -2 : 2) * Math.acos(-1) / n;
    for (let i = 0; i < n - 1; ++i) {
      x[i] = a[index[(n - 1 - i) % (n - 1)]];
      y[i] = [Math.cos(angle * index[i]), Math.sin(angle * index[i])];
      result[0] = cadd(result[0], a[index[i]]);
    }
    emit("2 つの列を作る", `x[e] = a[g^(−e)]、y[e] = exp(${inverse ? "−" : ""}2πi·g^e/n)。A[0] は全部の和 ${cshow(result[0])} です。長さ ${size} の通常の積を長さ ${padded} の FFT で求めます。`, {},
      [cstrip("x", x.slice(0, n - 1)), cstrip("y", y.slice(0, n - 1))]);
    fft(x, false); fft(y, false);
    for (let i = 0; i < padded; ++i) x[i] = cmul(x[i], y[i]);
    fft(x, true);
    emit("FFT で掛ける", "x と y を FFT し、各点積を逆 FFT します。", {}, [cstrip("x * y（通常の積）", x.slice(0, size))]);
    for (let i = 0; i < n - 1; ++i) {
      result[index[i]] = cadd(a[0], x[i]);
      if (i + n - 1 < size) result[index[i]] = cadd(result[index[i]], x[i + n - 1]);
    }
    emit("巡回に折り返して A[g^e] へ", "A[g^e] = a[0] + (x * y)[e] + (x * y)[e + n − 1]。通常の積の後半を前へ足すと巡回畳み込みです。", {}, [cstrip("A", result)]);
    for (let i = 0; i < n; ++i) {
      if (inverse) result[i] = [result[i][0] / n, result[i][1] / n];
      if (!finite(result[i])) thrown("overflow_error", "FFT の結果が有限でなくなりました");
    }
    if (inverse) emit("n で割る", "逆変換の正規化です。", {}, [cstrip("A", result)]);
    return {steps, answers: {}, result: {a: result.map(cshow).join("  ")}, raw: result.map(craw).join(" ")};
  }

  // ---- Bluestein FFT（bluestein_fft.hpp）--------------------------------------------------------------
  function bluesteinFft(input) {
    const a = complexes(input, "a", 12), inverse = flag(input, "inverse", "inverse"), n = a.length;
    const {steps, emit} = recorder();
    emit("入力", `任意の長さ n の DFT を、jk = (j² + k² − (k − j)²)/2 を使って畳み込みに直します（chirp-z）。`, {}, [cstrip("a", a)]);
    if (!n) { emit("空", "空の列は何もしません。", {}, []); return {steps, answers: {}, result: {a: "（空）"}, raw: ""}; }
    const [size, padded] = shape(n, n, 2 ** 52);
    const x = Array(padded).fill(null).map(() => [0, 0]), y = Array(padded).fill(null).map(() => [0, 0]), chirp = [];
    const angle = (inverse ? -1 : 1) * Math.acos(-1) / n;
    for (let j = 0; j < n; ++j) {
      const square = (j * j) % (2 * n);
      chirp.push([Math.cos(angle * square), Math.sin(angle * square)]);
      x[j] = cmul(a[j], chirp[j]);
      y[j] = [chirp[j][0], -chirp[j][1]];
      if (j) y[padded - j] = y[j];
    }
    emit("chirp を掛ける", `chirp[j] = exp(${inverse ? "−" : ""}πi·j²/n)（j² は 2n で割った余りを使う）。x[j] = a[j]·chirp[j]、y は chirp の共役を ±j の両側に置きます（巡回の負の添字）。`, {},
      [cstrip("chirp", chirp), cstrip("x", x), cstrip("y", y)]);
    fft(x, false); fft(y, false);
    for (let i = 0; i < padded; ++i) x[i] = cmul(x[i], y[i]);
    fft(x, true);
    emit(`長さ ${padded} の FFT で畳み込む`, `必要な長さ ${size} 以上の 2 冪で、x と y の巡回畳み込みを作ります。`, {}, [cstrip("x * y", x.slice(0, n))]);
    const result = range(0, n).map(i => {
      let v = cmul(x[i], chirp[i]);
      if (inverse) v = [v[0] / n, v[1] / n];
      if (!finite(v)) thrown("overflow_error", "FFT の結果が有限でなくなりました");
      return v;
    });
    emit("もう一度 chirp を掛ける", `A[k] = chirp[k]·(x * y)[k]${inverse ? " / n" : ""}。`, {}, [cstrip("A", result)]);
    return {steps, answers: {}, result: {a: result.map(cshow).join("  ")}, raw: result.map(craw).join(" ")};
  }

  // ---- 集合関数の変換（set_function/fwht.hpp・bitwise_convolution.hpp）------------------------------------
  const overflow = what => thrown("overflow_error", `${what}が long long の範囲を超えます`);
  const chk = (v, what) => (v < I64_MIN || v > I64_MAX ? overflow(what) : v);
  function validateSize(n) { if (!pow2(n)) thrown("invalid_argument", "表の長さは正の 2 冪にしてください"); }
  // FWHT の 1 段。inverse なら 2 で割る（割り切れなければ domain_error）
  function fwhtStage(f, bit, inverse) {
    const rows = [];
    for (let first = 0; first < f.length; first += 2 * bit) for (let off = 0; off < bit; ++off) {
      const low = first + off, high = low + bit;
      let x = chk(f[low] + f[high], "和"), y = chk(f[low] - f[high], "差");
      if (inverse) {
        if (x % 2n || y % 2n) thrown("domain_error", "整数の逆 FWHT が割り切れません");
        x /= 2n; y /= 2n;
      }
      f[low] = x; f[high] = y;
      rows.push([`(${low}, ${high})`, S(x), S(y)]);
    }
    return rows;
  }
  function zetaStage(f, bit, subset, inverse) {
    const rows = [];
    for (let first = 0; first < f.length; first += 2 * bit) for (let off = 0; off < bit; ++off) {
      const low = first + off, high = low + bit, target = subset ? high : low, source = subset ? low : high;
      f[target] = chk(inverse ? f[target] - f[source] : f[target] + f[source], inverse ? "差" : "和");
      rows.push([`${source} → ${target}`, S(f[target])]);
    }
    return rows;
  }
  const bitsOf = n => { const out = []; for (let b = 1; b < n; b <<= 1) out.push(b); return out; };
  function fwht(input) {
    const f = bigs(input, "a", 16, I64_MIN, I64_MAX, "a"), inverse = flag(input, "inverse", "inverse");
    const {steps, emit} = recorder();
    emit("入力", `Walsh–Hadamard 変換 F[k] = Σ_j (−1)^popcount(j & k) f[j]${inverse ? " の逆（各段で 2 で割る）" : ""}。長さは 2 冪です。`, {}, [clipped("f", f)]);
    validateSize(f.length);
    const order = inverse ? bitsOf(f.length).reverse() : bitsOf(f.length);
    for (const bit of order) {
      const rows = fwhtStage(f, bit, inverse);
      emit(`ビット ${bit} の段`, `ビット ${bit} だけ違う組 (low, high) を (low + high, low − high)${inverse ? " / 2" : ""} に置き換えます${inverse ? "（逆変換は段を大きいビットから行い、整数で割り切れなければ domain_error）" : ""}。`,
        {bit}, [table("組の更新", ["組", "low", "high"], rows), clipped("f", f, {})]);
    }
    if (f.length === 1) emit("長さ 1", "段はありません（そのまま）。", {}, [clipped("f", f)]);
    return {steps, answers: {}, result: {a: join(f)}, raw: join(f)};
  }
  function bitwiseConvolution(input) {
    const op = choose(input, "op", ["and", "or", "xor"], "and", "演算");
    const a = bigs(input, "a", 16, I64_MIN, I64_MAX, "a"), b = bigs(input, "b", 16, I64_MIN, I64_MAX, "b");
    const {steps, emit} = recorder(), sym = {and: "&", or: "|", xor: "^"}[op];
    emit("入力", `h[k] = Σ_{i ${sym} j = k} a[i]·b[j]。${op === "and" ? "上位集合のゼータ変換" : op === "or" ? "部分集合のゼータ変換" : "Walsh–Hadamard 変換"}で各点積にします。`, {}, [clipped("a", a), clipped("b", b)]);
    validateSize(a.length);
    if (a.length !== b.length) thrown("invalid_argument", "a と b の長さを同じにしてください");
    const x = [...a], y = [...b], n = a.length;
    const forward = (f, name) => {
      for (const bit of bitsOf(n)) {
        if (op === "xor") fwhtStage(f, bit, false); else zetaStage(f, bit, op === "or", false);
      }
      emit(`${name} を変換`, op === "and" ? "F[S] = Σ_{T ⊇ S} f[T]（上位集合の和）。ビットごとに high から low へ足します。"
        : op === "or" ? "F[S] = Σ_{T ⊆ S} f[T]（部分集合の和）。ビットごとに low から high へ足します。" : "F[k] = Σ_j (−1)^popcount(j & k) f[j]。", {}, [clipped(name, f)]);
    };
    forward(x, "x"); forward(y, "y");
    for (let i = 0; i < n; ++i) x[i] = chk(x[i] * y[i], "積");
    emit("各点積", `変換した世界では ${sym} 畳み込みが各点の積になります。`, {}, [clipped("x·y", x)]);
    for (const bit of bitsOf(n).reverse()) { if (op === "xor") fwhtStage(x, bit, true); else zetaStage(x, bit, op === "or", true); }
    emit("逆変換", op === "xor" ? "逆 FWHT（各段で 2 で割る）。" : "メビウス変換（足した分を大きいビットから引く）。", {}, [clipped("h", x)]);
    return {steps, answers: {}, result: {h: join(x)}, raw: join(x)};
  }

  const MODELS = {ntt64, ntt_avx2: nttAvx2, ntt_doubling: nttDoubling, rader_fft: raderFft, bluestein_fft: bluesteinFft, fwht, bitwise_convolution: bitwiseConvolution};
  const api = {MODES: Object.keys(MODELS), helpers: {fft, cshow, craw}, run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    return {...out, steps: clone(out.steps), result: clone(out.result), answers: clone(out.answers)};
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.ConvTransform = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
