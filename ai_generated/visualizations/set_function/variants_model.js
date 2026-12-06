// 集合関数（set_function）のうち、b_16_20・polynomial_extensions・transform_a・advanced から移した 9 件の教材用モデル
// （Ranked Zeta・部分集合畳み込み（long long と素数 mod）・交差サイズ別の畳み込み・オンライン部分集合畳み込み・
// SPS の inv/exp/log・SPS の合成・集合分割・SPS Power Projection）。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ set_function/*.hpp の C++ と同じ式・同じ順序・同じ分岐・同じ例外の条件で動かす（値は BigInt で持つ）。
// long long の API は C++ と同じ順に加算・乗算の超過を調べる（detail/arithmetic.hpp と同じ overflow_error）。
//
//   SetFunctionVariants.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, range, toBig, big, recorder, strip, table, grid, vars, nmod, powmod, I32_MIN, I32_MAX, I64_MIN, I64_MAX} = NTM.helpers;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const list = xs => (xs.length ? join(xs) : "（空）");
  const MAX_BITS = 4, MAX_LEN = 1 << MAX_BITS;

  // ---- 法（テンプレート引数 Mod）----------------------------------------------------------------
  // PrimeField（subset_convolution_mod 経由）と inverse を使う API は素数だけ。Arithmetic だけの API は 1〜2·10^9 のどれでもよい
  const PRIMES = ["998244353", "97", "17", "7", "5", "3", "2"], ANY = [...PRIMES, "12", "1"];
  function modulus(input, allowed = PRIMES) {
    const key = String(input.mod === undefined ? "998244353" : input.mod);
    if (!ANY.includes(key)) fail(`法 Mod は ${ANY.join("・")} から選んでください。`);
    if (!allowed.includes(key)) fail(`法 ${key} は素数ではないので、この API はコンパイルできません（C++ の static_assert で止まります）。`);
    const p = BigInt(key);
    return {p, key, add: (a, b) => (a + b) % p, sub: (a, b) => nmod(a - b, p), mul: (a, b) => a * b % p, norm: x => nmod(x, p), zero: 0n};
  }
  // long long（std::is_integral の型）：detail/arithmetic.hpp と同じ条件で超過を調べる
  const overflow = what => thrown("overflow_error", `途中の${what}が long long の範囲（−2^63〜2^63 − 1）を超えます`);
  const LL = {
    key: "long long", norm: x => x, zero: 0n,
    add(a, b) { const x = a + b; if (x < I64_MIN || x > I64_MAX) overflow("加算"); return x; },
    sub(a, b) { const x = a - b; if (x < I64_MIN || x > I64_MAX) overflow("減算"); return x; },
    mul(a, b) { const x = a * b; if (x < I64_MIN || x > I64_MAX) overflow("乗算"); return x; },
  };
  const inverse = (a, F) => (a === 1n ? 1n : powmod(a, F.p - 2n, F.p));

  // ---- 入力 -------------------------------------------------------------------------------------
  // 集合関数の表。長さが正の 2 冪でなければ validate_size の invalid_argument（図は 16 項まで）
  function values(input, key, name, lo = I32_MIN, hi = I32_MAX, typeName = "int（−2^31〜2^31 − 1）", maxLen = MAX_LEN) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs)) fail(`${name}は整数の列にしてください。`);
    if (xs.length > maxLen) fail(maxLen === MAX_LEN ? `図では${name}を ${MAX_LEN} 項（4 ビット）までにしています。` : `図では${name}を ${maxLen} 個までにしています。`);
    return xs.map((x, i) => {
      const v = toBig(x, `${name}の ${i + 1} 番目`);
      if (v < lo || v > hi) fail(`${name}の ${i + 1} 番目は ${typeName}にしてください。`);
      return v;
    });
  }
  const ll = (input, key, name) => values(input, key, name, I64_MIN, I64_MAX, "long long（−2^63〜2^63 − 1）");
  function validateSize(n, name) {
    if (!n || (n & (n - 1))) thrown("invalid_argument", `${name} の長さ ${n} が正の 2 冪ではありません`);
  }
  const bitsOf = n => { let b = 0; while ((1 << b) < n) ++b; return b; };
  const popcount = s => { let c = 0; for (; s; s &= s - 1) ++c; return c; };
  const maskText = (s, bits) => (bits ? s.toString(2).padStart(bits, "0") : "∅");
  const labels = (n, bits) => range(0, n).map(s => maskText(s, bits));
  const setStrip = (title, a, bits, opts = {}) => strip(title, a.map(S), {labels: labels(a.length, bits), ...opts});
  const rankGrid = (title, rows, bits, opts = {}) => grid(title, rows.map(r => r.map(S)), {rowLabels: rows.map((_, i) => opts.rowName ? `${opts.rowName}${i}` : `rank ${i}`),
    colLabels: labels(rows.length ? rows[0].length : 0, bits), hot: opts.hot});
  const rowsText = rows => rows.map(join).join(" / ");

  // ---- 共通の部品 -------------------------------------------------------------------------------
  // detail/transform.hpp：部分集合ゼータ（Inverse でメビウス）。更新の順も C++ と同じ
  function subsetTransform(f, A, inverse) {
    const n = f.length;
    const stage = bit => {
      for (let first = 0; first < n; first += 2 * bit) for (let offset = 0; offset < bit; ++offset) {
        const low = first + offset, high = low + bit;
        f[high] = inverse ? A.sub(f[high], f[low]) : A.add(f[high], f[low]);
      }
    };
    if (inverse) for (let bit = n >> 1; bit; bit >>= 1) stage(bit);
    else for (let bit = 1; bit < n; bit <<= 1) stage(bit);
    return f;
  }
  // ranked_zeta_transform.hpp：[rank][mask]
  function rankedZeta(f, A) {
    const n = f.length, bits = bitsOf(n), out = range(0, bits + 1).map(() => Array(n).fill(A.zero));
    for (let s = 0; s < n; ++s) out[popcount(s)][s] = f[s];
    for (const row of out) subsetTransform(row, A, false);
    return out;
  }
  // subset_convolution.hpp（emit があれば次数ごとに残す）
  function subsetConvolution(a, b, A, emit) {
    validateSize(a.length, "a");
    if (a.length !== b.length) thrown("invalid_argument", `a と b の長さ（${a.length}・${b.length}）が違います`);
    const n = a.length, bits = bitsOf(n);
    const x = rankedZeta(a, A), y = rankedZeta(b, A), result = Array(n).fill(A.zero);
    if (emit) emit("rank ごとのゼータ変換", "a・b を集合の大きさ（rank = popcount）ごとの層に分け、各層を部分集合ゼータ変換します。x[i][S] は S の部分集合のうち大きさ i のものの和です。",
      {k: bits}, [rankGrid("x = ranked_zeta(a)", x, bits), rankGrid("y = ranked_zeta(b)", y, bits)]);
    for (let degree = 0; degree <= bits; ++degree) {
      const h = Array(n).fill(A.zero);
      for (let i = 0; i <= degree; ++i) for (let s = 0; s < n; ++s) h[s] = A.add(h[s], A.mul(x[i][s], y[degree - i][s]));
      const before = h.slice();
      subsetTransform(h, A, true);
      const hot = [];
      for (let s = 0; s < n; ++s) if (popcount(s) === degree) { result[s] = h[s]; hot.push(s); }
      if (emit) emit(`次数 ${degree}：Σ x[i]·y[${degree} − i] をメビウス変換`,
        `大きさの和が ${degree} の組 (T, U) だけを集めてから部分集合メビウス変換すると、T ∪ U = S の組の和になります。|S| = ${degree} の S では T と U が交わらないので、その値が答えです。`,
        {degree}, [setStrip(`Σ_i x[i]·y[${degree} − i]`, before, bits), setStrip("メビウス変換後 h", h, bits, {hot}), setStrip("答え（ここまで）", result, bits, {hot})]);
    }
    return result;
  }

  // ======== 1. Ranked Zeta Transform（ranked_zeta_transform.hpp）=================================
  function ranked(input) {
    const f = ll(input, "f", "f"), mobius = String(input.mobius === undefined ? "yes" : input.mobius);
    if (!["yes", "no"].includes(mobius)) fail("メビウス変換で戻すかは yes / no にしてください。");
    const {steps, emit} = recorder();
    validateSize(f.length, "f");
    const n = f.length, bits = bitsOf(n);
    emit("入力", "添字 S のビット i が 1 なら要素 i を含む集合です。long long の表として受け取ります。", {N: n, bits}, [setStrip("f", f, bits)]);
    const table0 = range(0, bits + 1).map(() => Array(n).fill(0n));
    for (let s = 0; s < n; ++s) table0[popcount(s)][s] = f[s];
    emit("rank の層に置く", "f[S] を rank = |S|（popcount）の行だけに置き、ほかの行は 0 にします。", {}, [rankGrid("[rank][mask]", table0, bits,
      {hot: range(0, n).map(s => [popcount(s), s])})]);
    const z = table0.map(r => r.slice());
    for (let r = 0; r <= bits; ++r) {
      subsetTransform(z[r], LL, false);
      emit(`rank ${r} の行をゼータ変換`, `行ごとに部分集合ゼータ変換します。z[${r}][S] = Σ_{T ⊆ S, |T| = ${r}} f[T]。加算は long long の超過を調べます。`, {rank: r},
        [rankGrid("[rank][mask]", z, bits, {hot: range(0, n).map(s => [r, s])})]);
    }
    const raw = [rowsText(z)];
    const result = {table: rowsText(z)};
    if (mobius === "yes") {
      const back = z.map(r => r.slice());
      for (let r = 0; r <= bits; ++r) subsetTransform(back[r], LL, true);
      emit("ranked_mobius_transform で戻す", "各行を部分集合メビウス変換すると、行 r には大きさ r の集合の f だけが戻ります。[|S|][S] が元の f[S] です。",
        {}, [rankGrid("[rank][mask]（戻した後）", back, bits, {hot: range(0, n).map(s => [popcount(s), s])}),
          setStrip("[|S|][S]", range(0, n).map(s => back[popcount(s)][s]), bits)]);
      raw.push(rowsText(back));
      result.restored = join(range(0, n).map(s => back[popcount(s)][s]));
    }
    return {steps, answers: {}, result, raw: raw.join(" | ")};
  }

  // ======== 2. 部分集合畳み込み（subset_convolution.hpp、long long）==============================
  function subsetLL(input) {
    const a = ll(input, "a", "a"), b = ll(input, "b", "b");
    const {steps, emit} = recorder();
    validateSize(a.length, "a");
    if (a.length !== b.length) thrown("invalid_argument", `a と b の長さ（${a.length}・${b.length}）が違います`);
    const bits = bitsOf(a.length);
    emit("入力", "h[S] = Σ_{T ⊆ S} a[T]·b[S \\ T]（T と S \\ T は交わらない）を求めます。係数は long long で、加算・乗算の超過を調べます。", {N: a.length},
      [setStrip("a", a, bits), setStrip("b", b, bits)]);
    const h = subsetConvolution(a, b, LL, emit);
    emit("答え", "各 S の値は、|S| と同じ次数のメビウス変換から取り出したものです。", {}, [setStrip("h = subset_convolution(a, b)", h, bits)]);
    return {steps, answers: {}, result: {values: join(h)}, raw: join(h)};
  }

  // ======== 3. 部分集合畳み込み（fast_subset_convolution.hpp、素数 mod）=========================
  function subsetMod(input) {
    const F = modulus(input), a = values(input, "a", "a"), b = values(input, "b", "b");
    const {steps, emit} = recorder();
    const x = a.map(F.norm), y = b.map(F.norm);
    validateSize(a.length, "a");
    if (a.length !== b.length) thrown("invalid_argument", `a と b の長さ（${a.length}・${b.length}）が違います`);
    const bits = bitsOf(a.length);
    emit("入力（PrimeField に直す）", `int の列を法 ${F.p} の PrimeField に直してから、long long 版と同じ subset_convolution を呼びます。`, {Mod: S(F.p)},
      [setStrip("a mod p", x, bits), setStrip("b mod p", y, bits)]);
    const h = subsetConvolution(x, y, F, emit);
    emit("答え", "PrimeField の値を int に戻して返します。", {}, [setStrip("subset_convolution_mod(a, b)", h, bits)]);
    return {steps, answers: {}, result: {values: join(h)}, raw: join(h)};
  }

  // ======== 4. 交差サイズ別の畳み込み（intersection_convolution.hpp）=============================
  function intersection(input) {
    const F = modulus(input, ANY), f = values(input, "f", "f"), g = values(input, "g", "g");
    const {steps, emit} = recorder();
    validateSize(f.length, "f");
    if (f.length !== g.length) thrown("invalid_argument", `f と g の長さ（${f.length}・${g.length}）が違います`);
    const n = f.length, bits = bitsOf(n);
    const a = range(0, bits + 1).map(() => Array(n).fill(0n)), b = a.map(r => r.slice()), result = a.map(r => r.slice());
    for (let s = 0; s < n; ++s) { a[popcount(s)][s] = F.norm(f[s]); b[popcount(s)][s] = F.norm(g[s]); }
    emit("入力を rank の層に置く", `result[k][S] = Σ_{A ∪ B = S, |A ∩ B| = k} f[A]·g[B] を求めます。f[A] を rank |A| の行に置きます（法 ${F.p}）。`, {Mod: S(F.p)},
      [rankGrid("a（f の層）", a, bits), rankGrid("b（g の層）", b, bits)]);
    for (let bit = 1; bit < n; bit *= 2) for (let s = 0; s < n; ++s) if (s & bit) for (let k = 0; k <= bits; ++k) {
      a[k][s] = F.add(a[k][s], a[k][s ^ bit]);
      b[k][s] = F.add(b[k][s], b[k][s ^ bit]);
    }
    emit("層ごとのゼータ変換", "各行を部分集合ゼータ変換します。a[i][S] は S の部分集合のうち大きさ i のものの f の和です。", {}, [rankGrid("a", a, bits), rankGrid("b", b, bits)]);
    for (let k = 0; k <= 2 * bits; ++k) {
      const row = Array(n).fill(0n);
      for (let i = Math.max(0, k - bits); i <= Math.min(k, bits); ++i) for (let s = 0; s < n; ++s) row[s] = F.add(row[s], F.mul(a[i][s], b[k - i][s]));
      for (let bit = 1; bit < n; bit *= 2) for (let s = 0; s < n; ++s) if (s & bit) row[s] = F.sub(row[s], row[s ^ bit]);
      const hot = [];
      for (let s = 0; s < n; ++s) if (k >= popcount(s) && k - popcount(s) <= bits) { result[k - popcount(s)][s] = row[s]; hot.push([k - popcount(s), s]); }
      emit(`|A| + |B| = ${k}`, `大きさの和が ${k} の組を集めてメビウス変換すると、A ∪ B = S の組の和です。|A ∩ B| = ${k} − |S| なので、その行に入れます。`, {k},
        [setStrip("メビウス変換後", row, bits), rankGrid("result[|A ∩ B|][S]", result, bits, {hot, rowName: "k="})]);
    }
    return {steps, answers: {}, result: {table: rowsText(result)}, raw: rowsText(result)};
  }

  // ======== 5. オンライン部分集合畳み込み（online_subset_convolution.hpp）=========================
  // Fixed：核 kernel を固定し、相手の値を添字順に 1 つずつ受け取る。Both：両方を 1 つずつ受け取る。
  function onlineEngine(F, log) {
    function Fixed(kernel, path) {
      this.kernel = kernel; this.low = []; this.cross = null; this.used = 0; this.child = null; this.path = path;
    }
    Fixed.prototype.push = function (value) {
      const n = this.kernel.length;
      if (n === 1) { ++this.used; return F.mul(this.kernel[0], value); }
      const half = n / 2;
      if (!this.child) this.child = new Fixed(this.kernel.slice(0, half), `${this.path}・前半`);
      let answer = this.child.push(value);
      if (this.used < half) this.low.push(value);
      else answer = F.add(answer, this.cross[this.used - half]);
      ++this.used;
      if (this.used === half) {
        this.cross = subsetConvolution(this.kernel.slice(half), this.low, F);
        log.push([this.path, `長さ ${n}`, `前半 ${half} 個がそろった：後半の核と前半の値の畳み込み（${list(this.cross)}）を作る`]);
        this.child = null; this.low = [];
      }
      return answer;
    };
    function Both(size, path) {
      this.size = size; this.used = 0; this.a = []; this.b = []; this.lowNode = null; this.left = null; this.right = null; this.path = path;
    }
    Both.prototype.push = function (a, b) {
      if (this.size === 1) { ++this.used; return F.mul(a, b); }
      let result;
      if (this.used < this.size / 2) {
        if (!this.lowNode) this.lowNode = new Both(this.size / 2, `${this.path}・前半`);
        result = this.lowNode.push(a, b);
        this.a.push(a); this.b.push(b);
      } else result = F.add(this.left.push(b), this.right.push(a));
      ++this.used;
      if (this.used === this.size / 2) {
        this.left = new Fixed(this.a, `${this.path}・a 核`); this.right = new Fixed(this.b, `${this.path}・b 核`);
        log.push([this.path, `長さ ${this.size}`, `前半 ${this.size / 2} 個がそろった：a の前半と b の前半を核にした Fixed を 2 つ作る`]);
        this.a = []; this.b = []; this.lowNode = null;
      }
      return result;
    };
    return {Both};
  }
  function online(input) {
    const F = modulus(input), bits = Number(big(input, "bits", 0n, 64n, "bits"));
    const a = values(input, "a", "a", I32_MIN, I32_MAX, "int（−2^31〜2^31 − 1）", 17), b = values(input, "b", "b", I32_MIN, I32_MAX, "int（−2^31〜2^31 − 1）", 17);
    if (a.length !== b.length) fail("図では a と b を同じ個数にしてください（push(a, b) を組で呼びます）。");
    const {steps, emit} = recorder();
    if (bits > 24) thrown("length_error", `bits = ${bits} は 24 を超えます`);
    const capacity = 2 ** bits, log = [], {Both} = onlineEngine(F, log), engine = new Both(capacity, "全体");
    const outs = [], an = [], bn = [];
    emit("OnlineSubsetConvolution(bits)", `容量 2^${bits} = ${capacity}。mask 0, 1, 2, … の順に a[mask]・b[mask] を push すると、その mask の h[mask] = Σ_{T ⊆ mask} a[T]·b[mask \\ T] が返ります。`,
      {capacity, size: 0}, [vars("状態", [["Mod", S(F.p)], ["max_size()", S(capacity)], ["size()", "0"]])]);
    for (let i = 0; i < a.length; ++i) {
      if (i === capacity) thrown("length_error", `${i + 1} 回目の push は容量 ${capacity} を超えます（stream is full）`);
      const x = F.norm(a[i]), y = F.norm(b[i]);
      an.push(x); bn.push(y);
      log.length = 0;
      const value = engine.push(x, y);
      outs.push(value);
      const terms = [];
      for (let t = i; ; t = (t - 1) & i) { terms.push([maskText(t, bits), maskText(i ^ t, bits), S(an[t]), S(bn[i ^ t])]); if (!t) break; }
      emit(`push(${a[i]}, ${b[i]})：mask ${maskText(i, bits)}`, "前半の結果は再帰で、後半は前半がそろったときに作った畳み込みを足して答えます。表は定義どおりの和の項です。",
        {size: i + 1, "h[mask]": S(value)},
        [setStrip("返した値 h", outs, bits, {hot: [i]}), table("この push で起きたこと", ["ノード", "大きさ", "処理"], log.slice(), {empty: "畳み込みは作らない"}),
          table(`h[${maskText(i, bits)}] の項 a[T]·b[mask \\ T]`, ["T", "mask \\ T", "a[T]", "b[mask \\ T]"], terms)]);
    }
    return {steps, answers: {}, result: {values: list(outs)}, raw: join(outs)};
  }

  // ======== 6. SPS の inv / exp / log（set_power_series.hpp）====================================
  // sps_function：下半分を再帰で求め、上半分を部分集合畳み込みで作る（op 0 = inv、1 = exp、2 = log）
  function spsFunction(f, op, F, emit, bitsAll) {
    if (f.length === 1) {
      const g = op === 0 ? [inverse(f[0], F)] : [op === 1 ? 1n % F.p : 0n];
      if (emit) emit("長さ 1（空集合だけ）", op === 0 ? "inv の定数項は f[∅] の逆元です。" : op === 1 ? "exp の定数項は 1 です（f[∅] = 0）。" : "log の定数項は 0 です（f[∅] = 1）。",
        {length: 1}, [setStrip("結果", g, bitsAll)]);
      return g;
    }
    const half = f.length / 2, low = f.slice(0, half), high = f.slice(half);
    const g = spsFunction(low, op, F, emit, bitsAll);
    let upper, how;
    if (op === 1) { upper = subsetConvolution(g, high, F); how = "上半分 = exp(下半分) * 上半分（* は部分集合畳み込み）"; }
    else {
      const inv = op === 0 ? g : spsFunction(low, 0, F, null, bitsAll);
      upper = subsetConvolution(inv, high, F);
      if (op === 0) { upper = subsetConvolution(inv, upper, F).map(v => F.sub(0n, v)); how = "上半分 = −inv(下半分) * 上半分 * inv(下半分)"; }
      else how = "上半分 = inv(下半分) * 上半分（log の微分が f'/f になることから）";
    }
    const out = g.concat(upper), top = bitsOf(f.length) - 1;
    if (emit) emit(`長さ ${f.length}：要素 ${top} を足す`, `要素 ${top} を含まない集合（下半分）の結果はすでに求めました。${how}。`, {length: f.length},
      [setStrip("下半分の f", low, bitsAll), setStrip("上半分の f（要素 " + top + " を含む）", high, bitsAll, {labels: labels(f.length, bitsAll).slice(half)}),
        setStrip("結果（ここまで）", out, bitsAll, {hot: range(half, f.length)})]);
    return out;
  }
  function sps(input) {
    const F = modulus(input), f = values(input, "f", "f"), op = String(input.operation === undefined ? "exp" : input.operation);
    if (!["inv", "exp", "log"].includes(op)) fail("演算は inv / exp / log のどれかにしてください。");
    const {steps, emit} = recorder();
    validateSize(f.length, "f");
    const x = f.map(F.norm), bits = bitsOf(f.length);
    emit("入力", `集合冪級数（SPS）の積は「交わらない部分集合の畳み込み」です。sps_${op}(f) を法 ${F.p} で求めます。`, {Mod: S(F.p)}, [setStrip("f mod p", x, bits)]);
    if (op === "inv" && !x[0]) thrown("domain_error", "sps_inv には f[∅] ≠ 0 が要ります");
    if (op === "exp" && x[0]) thrown("domain_error", "sps_exp には f[∅] = 0 が要ります");
    if (op === "log" && x[0] !== 1n % F.p) thrown("domain_error", "sps_log には f[∅] = 1 が要ります");
    const out = spsFunction(x, {inv: 0, exp: 1, log: 2}[op], F, emit, bits);
    return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
  }

  // ======== 7. SPS の合成（sps_composition.hpp）================================================
  function compose(input) {
    const F = modulus(input), outer = values(input, "outer", "outer"), inner = values(input, "inner", "inner");
    if (outer.length > 8) fail("図では outer を 8 項までにしています。");
    const {steps, emit} = recorder();
    validateSize(inner.length, "inner");
    const n = inner.length, bits = bitsOf(n), c = F.norm(inner[0]);
    const shifted = Array(bits + 1).fill(0n), rows = [];
    for (let i = outer.length - 1; i >= 0; --i) {
      for (let j = bits; j > 0; --j) shifted[j] = F.add(F.mul(shifted[j], c), shifted[j - 1]);
      shifted[0] = F.add(F.mul(shifted[0], c), F.norm(outer[i]));
      rows.push([S(i), S(F.norm(outer[i])), list(shifted)]);
    }
    emit("outer(c + y) を y^(n+1) まで展開", `c = inner[∅] = ${c}。inner = c + g（g[∅] = 0）と分けると、g は n + 1 回掛けると 0 になるので、outer(c + y) の y^0〜y^${bits} の係数だけ要ります。Horner 法で求めます（割り算なし）。`,
      {c: S(c)}, [table("Horner 法（outer の高次から）", ["i", "outer[i]", "shifted（y^0 から）"], rows, {empty: "outer が空：0 多項式"}), strip("shifted", shifted.map(S), {labels: range(0, bits + 1).map(j => `y^${j}`)})]);
    const g = inner.map(F.norm);
    g[0] = 0n;
    let result = Array(n).fill(0n);
    for (let j = Math.min(bits + 1, outer.length) - 1; j >= 0; --j) {
      result = subsetConvolution(result, g, F);
      result[0] = F.add(result[0], shifted[j]);
      emit(`Horner：result ← result * g + shifted[${j}]`, "g との部分集合畳み込み（SPS の積）を掛けて、定数項に shifted[j] を足します。", {j},
        [setStrip("g（inner の定数項を 0 に）", g, bits), setStrip("result", result, bits)]);
    }
    if (!Math.min(bits + 1, outer.length)) emit("outer が空", "outer が空（零多項式）なので結果は 0 です。", {}, [setStrip("result", result, bits)]);
    return {steps, answers: {}, result: {values: join(result)}, raw: join(result)};
  }

  // ======== 8. 集合分割（set_partition.hpp）=====================================================
  function partition(input) {
    const api = String(input.api === undefined ? "by_blocks" : input.api);
    if (!["by_blocks", "sum"].includes(api)) fail("API は by_blocks / sum のどちらかにしてください。");
    const F = modulus(input, api === "by_blocks" ? ANY : PRIMES), w = values(input, "weights", "weights");
    const {steps, emit} = recorder();
    validateSize(w.length, "weights");
    const n = w.length, bits = bitsOf(n);
    emit("入力", `各ブロック B（空でない集合）の重み weights[B] の積を、全体集合の分割すべてについて足します（法 ${F.p}）。weights[∅] は使いません。`, {Mod: S(F.p)},
      [setStrip("weights", w.map(F.norm), bits)]);
    if (api === "sum") {
      const f = w.map(F.norm);
      f[0] = 0n;
      const out = spsFunction(f, 1, F, emit, bits);
      emit("答え：sps_exp(weights)", "ブロックの集まりは交わらない集合の積なので、ブロック数ごとの和は exp(f) = Σ f^k / k! です（順序の重複を k! で割る）。", {},
        [setStrip("set_partition_sum", out, bits)]);
      return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
    }
    const dp = range(0, bits + 1).map(() => Array(n).fill(0n));
    dp[0][0] = F.norm(1n); // 空集合の分割は 0 ブロックの 1 通り（法 1 では 0）
    for (let mask = 1; mask < n; ++mask) {
      const bit = mask & -mask, rest = mask ^ bit, rows = [];
      for (let sub = rest; ; sub = (sub - 1) & rest) {
        const block = sub | bit;
        for (let k = 1; k <= bits; ++k) dp[k][mask] = F.add(dp[k][mask], F.mul(F.norm(w[block]), dp[k - 1][mask ^ block]));
        rows.push([maskText(block, bits), maskText(mask ^ block, bits), S(F.norm(w[block]))]);
        if (!sub) break;
      }
      emit(`集合 ${maskText(mask, bits)} の分割`, `最小の要素（ビット ${bitsOf(bit + 1) - 1}）を含むブロックを選び、残りをブロック数 1 つ少なく分割します。こうすると同じ分割を 2 回数えません。`, {mask},
        [table("選ぶブロック", ["ブロック", "残り", "weights"], rows), rankGrid("result[ブロック数][集合]", dp, bits, {hot: range(1, bits + 1).map(k => [k, mask]), rowName: "k="})]);
    }
    return {steps, answers: {}, result: {table: rowsText(dp)}, raw: rowsText(dp)};
  }

  // ======== 9. SPS Power Projection（sps_power_projection.hpp）=================================
  function projection(input) {
    const F = modulus(input), weights = values(input, "weights", "weights"), f = values(input, "f", "f");
    const count = Number(big(input, "count", 0n, 32n, "count"));
    const {steps, emit} = recorder();
    validateSize(f.length, "f");
    if (weights.length !== f.length) thrown("invalid_argument", `weights と f の長さ（${weights.length}・${f.length}）が違います`);
    const n = f.length, bits = bitsOf(n), nil = f.map(F.norm), c = nil[0];
    nil[0] = 0n;
    const degree = Math.min(bits, count ? count - 1 : 0), moments = Array(degree + 1).fill(0n);
    let power = Array(n).fill(0n);
    power[0] = 1n % F.p;
    emit("f = c + g に分ける", `out[k] = Σ_S weights[S]·(f^k)[S]（積は SPS の積）を求めます。c = f[∅] = ${c}、g = f − c は ${bits} + 1 回掛けると 0 です。` +
      `(c + g)^k = Σ_j C(k, j)·c^(k−j)·g^j なので、j ≤ ${degree} のモーメント Σ weights·g^j だけ求めます。`, {c: S(c), degree},
      [setStrip("weights", weights.map(F.norm), bits), setStrip("g（f の定数項を 0 に）", nil, bits)]);
    for (let j = 0; j <= degree; ++j) {
      for (let s = 0; s < n; ++s) moments[j] = F.add(moments[j], F.mul(F.norm(weights[s]), power[s]));
      emit(`モーメント ${j}：Σ weights[S]·(g^${j})[S]`, j < degree ? "次の g の冪は部分集合畳み込みで掛けて作ります。" : "必要なモーメントがそろいました。", {j, [`moments[${j}]`]: S(moments[j])},
        [setStrip(`g^${j}`, power, bits), strip("moments", moments.slice(0, j + 1).map(S), {labels: range(0, j + 1).map(i => `j=${i}`)})]);
      if (j < degree) power = subsetConvolution(power, nil, F);
    }
    const out = Array(count).fill(0n), row = Array(degree + 1).fill(0n), rows = [];
    row[0] = 1n % F.p;
    for (let k = 0; k < count; ++k) {
      for (let j = 0; j <= Math.min(k, degree); ++j) out[k] = F.add(out[k], F.mul(row[j], moments[j]));
      rows.push([S(k), list(row), S(out[k])]);
      for (let j = degree; j > 0; --j) row[j] = F.add(F.mul(c, row[j]), row[j - 1]);
      row[0] = F.mul(c, row[0]);
    }
    emit("out[k] = Σ_j C(k, j)·c^(k−j)·moments[j]", "row は (c + y)^k の係数で、k ごとに c + y を掛けて更新します（割り算なし）。", {count},
      [table("k ごとの計算", ["k", "row（C(k, j)·c^(k−j)）", "out[k]"], rows, {empty: "count = 0：空の列"}), strip("out", out.map(S), {labels: range(0, count).map(S)})]);
    return {steps, answers: {}, result: {values: list(out)}, raw: join(out)};
  }

  const MODELS = {
    ranked_zeta_transform: ranked, subset_convolution: subsetLL, fast_subset_convolution: subsetMod, intersection_convolution: intersection,
    online_subset_convolution: online, set_power_series: sps, sps_composition: compose, set_partition: partition, sps_power_projection: projection,
  };
  const helpers = {subsetTransform, rankedZeta, subsetConvolution, spsFunction, modulus, LL, popcount, bitsOf, maskText, PRIMES, ANY};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    const out = MODELS[id](input || {});
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.SetFunctionVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
