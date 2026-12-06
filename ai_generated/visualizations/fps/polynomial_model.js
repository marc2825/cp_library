// 多項式・形式的冪級数（fps）のうち、polynomial_extensions・b_16_20 から移した「多項式の代数」11 件の教材用モデル
// （GCD・拡張 GCD・剰余つき累乗・終結式・不定和分・因数分解・根・積木・部分分数・多項式行列・Composed Sum/Product）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ fps/*.hpp の C++ と同じ式・同じ順序・同じ分岐・
// 同じ例外の条件で動かす（値は BigInt で持つ）。NTT で求める積の値は、同じ値を定義どおりの和で求める。
// 共通の部品（fps/detail/common.hpp・finite_field_polynomial.hpp・product_tree.hpp と inv・exp・除算・Taylor Shift）は
// helpers として series_model.js からも使う。乱択（Cantor–Zassenhaus）は C++ と同じ SplitMix64 で同じ乱数を引く。
//
//   FPSPolynomial.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, toBig, big, recorder, strip, table, vars, nmod, powmod, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);

  // ---- 法（テンプレート引数 Mod, Root）------------------------------------------------------
  // NTT を使う API は 17・97・998244353、体の演算だけの API は小さい素数 2・3・5・7 も選べる
  const NTT_MODS = ["998244353", "97", "17"], ANY_MODS = ["998244353", "97", "17", "7", "5", "3", "2"];
  const ROOTS = {"998244353": 3n, "97": 5n, "17": 3n};
  function field(input, any = false) {
    const key = String(input.mod === undefined ? "998244353" : input.mod);
    const allowed = any ? ANY_MODS : NTT_MODS;
    if (!allowed.includes(key)) fail(`法 Mod は ${allowed.join("・")} から選んでください。`);
    const p = BigInt(key);
    let rank = 0, n = p - 1n;
    while (n % 2n === 0n) { n /= 2n; ++rank; }
    const cap = ROOTS[key] ? 2 ** rank : null;
    return {p, key, g: ROOTS[key] || null, cap, fpsMax: cap === null ? null : cap === 1 ? 1 : cap / 2};
  }
  const nm = (x, F) => nmod(BigInt(x), F.p);
  const minus = (x, F) => (x === 0n ? 0n : F.p - x);
  function inv(a, F) {
    if (a === 0n) thrown("domain_error", "0 に逆元はありません");
    return a === 1n ? 1n : powmod(a, F.p - 2n, F.p);
  }
  // 係数の表示：C++ が返す [0, p) の値と、読みやすい符号つきの式
  const signed = (x, F) => (x > F.p / 2n ? x - F.p : x);
  function polyText(a, F, v = "x") {
    const terms = [];
    for (let i = a.length - 1; i >= 0; --i) {
      const c = signed(a[i], F);
      if (c === 0n) continue;
      const abs = c < 0n ? -c : c, mono = i === 0 ? "" : i === 1 ? v : `${v}^${i}`;
      const body = i && abs === 1n ? mono : `${abs}${mono}`;
      terms.push(terms.length ? `${c < 0n ? " − " : " + "}${body}` : `${c < 0n ? "−" : ""}${body}`);
    }
    return terms.length ? terms.join("") : "0";
  }
  const poly = (title, a, {hot = [], empty = "零多項式（空の列）", place} = {}) =>
    strip(title, a.map(S), {labels: a.map((_, i) => S(i)), hot: hot.filter(h => h >= 0 && h < a.length), empty, place});

  // ---- fps/detail/common.hpp ---------------------------------------------------------------
  const prefix = (a, n, F) => range(0, n).map(i => (i < a.length ? nm(a[i], F) : 0n));
  const trim = a => { const b = a.slice(); while (b.length && b[b.length - 1] === 0n) b.pop(); return b; };
  const polyTrim = (a, F) => trim(prefix(a, a.length, F));
  function checkPrecision(n, F, what = "精度") {
    if (n > F.fpsMax) thrown("length_error", `${what} ${n} が FPS の上限 fps_max_size = ${F.fpsMax}（NTT の容量 ${F.cap} の半分）を超えます`);
  }
  function inverses(n, F) {
    if (BigInt(n) >= F.p) thrown("domain_error", `1〜${n} の逆元（fps_detail::inverses）が要りますが、${n} が法 ${F.p} 以上です`);
    const v = Array(n + 1).fill(0n);
    if (n) v[1] = 1n;
    for (let i = 2; i <= n; ++i) v[i] = (F.p - (F.p / BigInt(i)) * v[Number(F.p % BigInt(i))] % F.p) % F.p;
    return v;
  }
  // convolution_detail::shape（NTT の容量で長さを検査）
  function shape(a, b, limit) {
    if (!a || !b) return [0, 0];
    if (a > limit || b > limit || a > limit - b + 1) thrown("length_error", `積の長さ ${a} + ${b} − 1 が NTT で扱える ${limit} を超えます`);
    let padded = 1;
    while (padded < a + b - 1) { if (padded > Math.floor(limit / 2)) thrown("length_error", `2 冪へ広げた長さが ${limit} を超えます`); padded *= 2; }
    return [a + b - 1, padded];
  }
  const naive = (a, b, F) => {
    if (!a.length || !b.length) return [];
    const c = Array(a.length + b.length - 1).fill(0n);
    a.forEach((x, i) => { if (x) b.forEach((y, j) => { c[i + j] = (c[i + j] + x * y) % F.p; }); });
    return c;
  };
  // fps_detail::multiply：長さを NTT の容量で検査し、短いほうが 32 項以下なら素朴な積、そうでなければ NTT（値は同じ）
  function multiply(a, b, F) {
    const [size] = shape(a.length, b.length, F.cap);
    if (!size) return [];
    return naive(a.map(x => nm(x, F)), b.map(x => nm(x, F)), F);
  }
  const productPrefix = (a, b, n, F) => {
    const c = multiply(prefix(a, Math.min(a.length, n), F), prefix(b, Math.min(b.length, n), F), F);
    return range(0, n).map(i => (i < c.length ? c[i] : 0n));
  };
  // polynomial.hpp
  const polyAdd = (a, b, F) => range(0, Math.max(a.length, b.length)).map(i => ((i < a.length ? nm(a[i], F) : 0n) + (i < b.length ? nm(b[i], F) : 0n)) % F.p);
  const polySub = (a, b, F) => range(0, Math.max(a.length, b.length)).map(i => nmod((i < a.length ? nm(a[i], F) : 0n) - (i < b.length ? nm(b[i], F) : 0n), F.p));
  const derivative = (a, F) => range(1, a.length).map(i => nm(a[i], F) * (BigInt(i) % F.p) % F.p);
  function integral(a, F) {
    const v = inverses(a.length, F);
    for (let i = 0; i < a.length; ++i) v[i + 1] = nm(a[i], F) * v[i + 1] % F.p;
    return v;
  }
  const evaluate = (a, x, F) => { let v = 0n; const t = nm(x, F); for (let i = a.length - 1; i >= 0; --i) v = (v * t + nm(a[i], F)) % F.p; return v; };
  // inv.hpp・log.hpp・exp.hpp
  function fpsInv(a, n, F) {
    checkPrecision(n, F);
    if (!n) return [];
    if (!a.length) thrown("domain_error", "FPS の逆数には 0 でない定数項が要ります");
    let g = [inv(nm(a[0], F), F)];
    while (g.length < n) {
      const k = Math.min(n, 2 * g.length), e = productPrefix(prefix(a, k, F), g, k, F).map(x => minus(x, F));
      e[0] = (e[0] + 2n % F.p) % F.p;
      g = productPrefix(g, e, k, F);
    }
    return g;
  }
  function fpsLog(a, n, F) {
    checkPrecision(n, F);
    if (!n) return [];
    if (!a.length || nm(a[0], F) !== 1n) thrown("domain_error", "FPS の log には定数項 1 が要ります");
    return integral(productPrefix(derivative(prefix(a, n, F), F), fpsInv(a, n, F), n - 1, F), F);
  }
  function fpsExp(a, n, F) {
    checkPrecision(n, F);
    if (!n) return [];
    if (a.length && nm(a[0], F)) thrown("domain_error", "FPS の exp には定数項 0 が要ります");
    let g = [1n];
    while (g.length < n) {
      const k = Math.min(n, 2 * g.length), e = polySub(prefix(a, k, F), fpsLog(g, k, F), F);
      e[0] = (e[0] + 1n) % F.p;
      g = productPrefix(g, e, k, F);
    }
    return g;
  }
  // division.hpp（商と剰余は一意なので、Newton の経路でも筆算でも値は同じ）
  function divmod(a, b, F) {
    const r = polyTrim(a, F), d = polyTrim(b, F);
    if (!d.length) thrown("domain_error", "割る多項式が 0 です");
    checkPrecision(Math.max(r.length, d.length), F, "多項式の長さ");
    if (r.length < d.length) return [[], r];
    const q = Array(r.length - d.length + 1).fill(0n), lead = inv(d[d.length - 1], F);
    for (let i = q.length - 1; i >= 0; --i) {
      q[i] = r[i + d.length - 1] * lead % F.p;
      for (let j = 0; j < d.length; ++j) r[i + j] = nmod(r[i + j] - q[i] * d[j], F.p);
    }
    return [trim(q), trim(r.slice(0, d.length - 1))];
  }
  // taylor_shift.hpp
  function taylorShift(a, c, F) {
    const n = a.length;
    checkPrecision(n, F, "長さ");
    if (!n) return [];
    if (BigInt(n) > F.p) thrown("domain_error", `長さ ${n} が法 ${F.p} を超え、階乗の逆元がありません`);
    const fact = [1n];
    for (let i = 1; i < n; ++i) fact.push(fact[i - 1] * BigInt(i) % F.p);
    const invfact = Array(n).fill(1n);
    invfact[n - 1] = inv(fact[n - 1], F);
    for (let i = n - 1; i > 0; --i) invfact[i - 1] = invfact[i] * BigInt(i) % F.p;
    const shift = nm(c, F), left = Array(n), right = Array(n);
    let pw = 1n;
    for (let i = 0; i < n; ++i) { left[n - 1 - i] = nm(a[i], F) * fact[i] % F.p; right[i] = pw * invfact[i] % F.p; pw = pw * shift % F.p; }
    const result = multiply(left, right, F);
    return range(0, n).map(i => result[n - 1 - i] * invfact[i] % F.p);
  }
  // detail/product_tree.hpp
  function productTree(xs, F) {
    const count = xs.length;
    if (count >= F.fpsMax) thrown("length_error", `点の数 ${count} が fps_max_size = ${F.fpsMax} 以上です`);
    let base = 1;
    while (base < count) base *= 2;
    const nodes = Array(2 * base);
    for (let i = 0; i < base; ++i) nodes[base + i] = i < count ? [minus(nm(xs[i], F), F), 1n] : [1n];
    for (let i = base - 1; i > 0; --i) nodes[i] = multiply(nodes[2 * i], nodes[2 * i + 1], F);
    return {count, base, nodes};
  }
  function treeEvaluate(t, a, F, trace) {
    if (!t.count) return [];
    const values = Array(t.count).fill(0n);
    const descend = (index, r) => {
      if (trace) trace(index, r);
      if (index >= t.base) { if (index - t.base < t.count) values[index - t.base] = r.length ? r[0] : 0n; return; }
      descend(2 * index, divmod(r, t.nodes[2 * index], F)[1]);
      if (t.nodes[2 * index + 1].length > 1) descend(2 * index + 1, divmod(r, t.nodes[2 * index + 1], F)[1]);
    };
    descend(1, divmod(a, t.nodes[1], F)[1]);
    return values;
  }

  // ---- detail/finite_field_polynomial.hpp（任意の素数の法、NTT は使わない）------------------------
  const A = {
    trim: (a, F) => trim(a.map(x => nm(x, F))),
    add: (a, b, F) => trim(polyAdd(a, b, F)),
    sub: (a, b, F) => trim(polySub(a, b, F)),
    scale: (a, c, F) => trim(a.map(x => nm(x, F) * c % F.p)),
    mul: (a, b, F) => trim(naive(a, b, F)),
    divmod(a, b, F) {
      a = A.trim(a, F); b = A.trim(b, F);
      if (!b.length) thrown("domain_error", "0 の多項式で割ろうとしました");
      if (a.length < b.length) return [[], a];
      const q = Array(a.length - b.length + 1).fill(0n), lead = inv(b[b.length - 1], F);
      for (let i = q.length - 1; i >= 0; --i) {
        q[i] = a[i + b.length - 1] * lead % F.p;
        for (let j = 0; j < b.length; ++j) a[i + j] = nmod(a[i + j] - q[i] * b[j], F.p);
      }
      return [trim(q), trim(a)];
    },
    mod: (a, b, F) => A.divmod(a, b, F)[1],
    monic(a, F) { a = A.trim(a, F); return a.length ? A.scale(a, inv(a[a.length - 1], F), F) : a; },
    gcd(a, b, F) {
      a = A.trim(a, F); b = A.trim(b, F);
      while (b.length) { const r = A.mod(a, b, F); a = b; b = r; }
      return A.monic(a, F);
    },
    power(a, e, m, F) {
      let r = A.mod([1n], m, F);
      a = A.mod(a, m, F);
      for (; e; e >>= 1n) {
        if (e & 1n) r = A.mod(A.mul(r, a, F), m, F);
        if (e > 1n) a = A.mod(A.mul(a, a, F), m, F);
      }
      return r;
    },
  };
  // SplitMix64（finite_polynomial_detail::random_word）。state は呼び出しの間で引き継ぐ
  const MASK = (1n << 64n) - 1n;
  function randomWord(state) {
    state.s = (state.s + 0x9e3779b97f4a7c15n) & MASK;
    let z = state.s;
    z = ((z ^ (z >> 30n)) * 0xbf58476d1ce4e5b9n) & MASK;
    z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & MASK;
    return z ^ (z >> 31n);
  }
  // split_equal_degree：次数 d の既約因子だけの積 f を、乱択の gcd で 1 個ずつに分ける
  function splitEqualDegree(f, d, state, out, F, log) {
    if (f.length === d + 1) { out.push(f); return; }
    for (;;) {
      const a = range(0, f.length - 1).map(() => randomWord(state) % F.p);
      let g = A.gcd(a, f, F), how = "乱数の多項式 a と f の gcd";
      if (g.length <= 1 || g.length === f.length) {
        if (F.p === 2n) {
          let trace = [], v = A.mod(a, f, F);
          for (let i = 0; i < d; ++i) { trace = A.add(trace, v, F); v = A.power(v, 2n, f, F); }
          g = A.gcd(trace, f, F); how = "トレース a + a^2 + … + a^(2^(d−1)) と f の gcd";
        } else {
          let v = A.power(a, (F.p - 1n) / 2n, f, F), prod = [1n];
          for (let i = 0; i < d; ++i) {
            prod = A.mod(A.mul(prod, v, F), f, F);
            if (i + 1 < d) v = A.power(v, F.p, f, F);
          }
          g = A.gcd(A.sub(prod, [1n], F), f, F); how = `a^((p^${d} − 1)/2) − 1 と f の gcd`;
        }
      }
      const ok = g.length > 1 && g.length < f.length;
      if (log) log(f, a, g, how, ok);
      if (ok) {
        splitEqualDegree(g, d, state, out, F, log);
        splitEqualDegree(A.divmod(f, g, F)[0], d, state, out, F, log);
        return;
      }
    }
  }
  const lexLess = (x, y) => { for (let i = 0; i < Math.min(x.length, y.length); ++i) if (x[i] !== y[i]) return x[i] < y[i]; return x.length < y.length; };

  // ---- 入力 -------------------------------------------------------------------------------
  function ints(input, key, maxLen, name, minLen = 0) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs) || xs.length < minLen || xs.length > maxLen) fail(`${name}は ${minLen}〜${maxLen} 個の整数にしてください。`);
    return xs.map((x, i) => {
      const v = toBig(x, `${name}の ${i + 1} 番目`);
      if (v < I32_MIN || v > I32_MAX) fail(`${name}の ${i + 1} 番目は int（−2^31〜2^31 − 1）にしてください。`);
      return v;
    });
  }
  const sizeArg = (input, key, hi, name) => Number(big(input, key, 0n, BigInt(hi), name));
  const choose = (input, key, allowed, fallback, name) => {
    const v = input[key] === undefined ? fallback : String(input[key]);
    if (!allowed.includes(v)) fail(`${name}は ${allowed.join(" / ")} のどれかにしてください。`);
    return v;
  };
  const modVars = (F, extra = []) => vars("法と上限", [["Mod", S(F.p)], ...(F.cap ? [["NTT の容量", S(F.cap)], ["fps_max_size", S(F.fpsMax)]] : []), ...extra]);

  // ======== 1. 多項式 GCD（polynomial_gcd.hpp）==========================================================
  function polynomialGcd(input) {
    const F = field(input), a = ints(input, "a", 16, "a"), b = ints(input, "b", 16, "b");
    const {steps, emit} = recorder();
    let x = polyTrim(a, F), y = polyTrim(b, F);
    emit("入力", "係数は定数項から昇冪順。末尾の 0 を除いてから Euclid の互除法を始めます。", {Mod: S(F.p)},
      [poly("x = a", x), poly("y = b", y), vars("式", [["a", polyText(x, F)], ["b", polyText(y, F)]])]);
    checkPrecision(Math.max(x.length, y.length), F, "多項式の長さ");
    const rows = [];
    while (y.length) {
      const r = divmod(x, y, F)[1];
      rows.push([S(rows.length + 1), polyText(x, F), polyText(y, F), polyText(r, F)]);
      emit(`互除法 ${rows.length} 回目`, "x を y で割った余り r を求め、(x, y) ← (y, r) と進めます。", {round: rows.length},
        [poly("x", x), poly("y", y), poly("r = x mod y", r), table("互除法", ["回", "x", "y", "x mod y"], rows, {hot: [rows.length - 1]})]);
      x = y; y = r;
    }
    if (x.length) {
      const scale = inv(x[x.length - 1], F);
      x = x.map(v => v * scale % F.p);
      emit("モニックにする", `最後に残った x を最高次の係数で割り、最高次を 1 にします（×${scale}）。`, {}, [poly("gcd", x, {hot: [x.length - 1]}), table("互除法", ["回", "x", "y", "x mod y"], rows)]);
    } else emit("両方とも 0", "gcd(0, 0) は 0（空の列）と決めています。", {}, [poly("gcd", x)]);
    return {steps, answers: {}, result: {gcd: x.length ? join(x) : "（空：零多項式）", formula: polyText(x, F)}, raw: join(x)};
  }

  // ======== 2. 拡張 GCD・剰余逆元（polynomial_extended_gcd.hpp）=============================================
  function xgcdCore(a, b, F, emit, label = "") {
    a = A.trim(a, F); b = A.trim(b, F);
    let u = [1n], v = [], s = [], t = [1n];
    const rows = [];
    const panel = hot => table(`${label}互除法（s·a + t·b = 各行の余り）`, ["回", "商 q", "余り", "s", "t"], rows, {hot});
    while (b.length) {
      const [q, r] = A.divmod(a, b, F);
      const ns = A.sub(u, A.mul(q, s, F), F), nt = A.sub(v, A.mul(q, t, F), F);
      a = b; b = r; u = s; s = ns; v = t; t = nt;
      rows.push([S(rows.length + 1), polyText(q, F), polyText(r, F), polyText(ns, F), polyText(nt, F)]);
      if (emit) emit(`${label}互除法 ${rows.length} 回目`, "商 q で割り、係数の組も (s, t) ← (s_old − q·s, t_old − q·t) と更新します。各行で s·a + t·b がその行の余りに等しくなります。",
        {round: rows.length}, [poly("余り r", r), poly("s", ns), poly("t", nt), panel([rows.length - 1])]);
    }
    if (!a.length) return {gcd: [], first: [], second: [], rows, panel};
    const c = inv(a[a.length - 1], F);
    return {gcd: A.scale(a, c, F), first: A.scale(u, c, F), second: A.scale(v, c, F), rows, panel, c};
  }
  function extendedGcd(input) {
    const F = field(input, true), op = choose(input, "op", ["extended_gcd", "mod_inverse"], "extended_gcd", "関数");
    const a = ints(input, "a", 12, "a"), b = ints(input, "b", 12, op === "mod_inverse" ? "法の多項式 modulus" : "b");
    const {steps, emit} = recorder();
    emit("入力", op === "extended_gcd" ? "末尾の 0 を除き、互除法と同時に s·a + t·b = 余り を満たす (s, t) を育てます。初めは (s, t) = (1, 0) と (0, 1)。"
      : "a と modulus の拡張 GCD を求め、gcd が 1 なら s が a の逆元です（s·a + t·m = 1 なので s·a ≡ 1 mod m）。",
    {Mod: S(F.p)}, [poly("a", A.trim(a, F)), poly(op === "extended_gcd" ? "b" : "modulus", A.trim(b, F)),
      vars("式", [["a", polyText(A.trim(a, F), F)], [op === "extended_gcd" ? "b" : "modulus", polyText(A.trim(b, F), F)]])]);
    if (op === "mod_inverse") {
      const m = A.trim(b, F);
      if (m.length < 2) thrown("invalid_argument", "法の多項式 modulus は 1 次以上にしてください");
      const r = xgcdCore(a, m, F, emit);
      if (!(r.gcd.length === 1 && r.gcd[0] === 1n)) {
        emit("逆元はありません", `gcd(a, modulus) = ${polyText(r.gcd, F)} が 1 でないので、a は modulus を法として逆元を持ちません（C++ は nullopt を返します）。`, {}, [poly("gcd", r.gcd), r.panel([])]);
        return {steps, answers: {}, result: {inverse: "なし（nullopt）", gcd: polyText(r.gcd, F)}, raw: "NONE"};
      }
      const res = A.mod(r.first, m, F);
      emit("逆元", "gcd = 1 なので s を modulus で割った余りが逆元です。", {}, [poly("a⁻¹ mod modulus", res), r.panel([])]);
      return {steps, answers: {}, result: {inverse: join(res), formula: polyText(res, F)}, raw: join(res)};
    }
    const r = xgcdCore(a, b, F, emit);
    if (!r.gcd.length) {
      emit("両方とも 0", "(0, 0) では gcd も係数も 0（空の列）を返します。", {}, [poly("gcd", [])]);
      return {steps, answers: {}, result: {gcd: "（空）", first: "（空）", second: "（空）"}, raw: " |  | "};
    }
    emit("モニックにする", `最後の余りの最高次の係数で gcd・s・t をまとめて割ります（×${r.c}）。gcd = s·a + t·b が成り立ちます。`, {},
      [poly("gcd", r.gcd), poly("first（s）", r.first), poly("second（t）", r.second), r.panel([])]);
    return {steps, answers: {}, result: {gcd: polyText(r.gcd, F), first: polyText(r.first, F), second: polyText(r.second, F)},
      raw: `${join(r.gcd)} | ${join(r.first)} | ${join(r.second)}`};
  }

  // ======== 3. 剰余つき累乗（polynomial_mod_pow.hpp）=========================================================
  function modPow(input) {
    const F = field(input), a = ints(input, "a", 12, "a"), m = ints(input, "modulus", 12, "法の多項式 modulus");
    const e = big(input, "exponent", 0n, U64_MAX, "指数 exponent");
    const {steps, emit} = recorder();
    const divisor = polyTrim(m, F);
    emit("入力", "a(x)^exponent を modulus(x) で割った余りを、指数の 2 進数の下の桁から繰り返し二乗法で求めます。", {exponent: S(e)},
      [poly("a", polyTrim(a, F)), poly("modulus", divisor), vars("式", [["a", polyText(polyTrim(a, F), F)], ["modulus", polyText(divisor, F)]])]);
    let base = divmod(a, divisor, F)[1], result = divmod([1n], divisor, F)[1];
    const rows = [];
    emit("初期化", "base ← a mod modulus、result ← 1 mod modulus（modulus が定数なら 0、つまり空）。", {}, [poly("base", base), poly("result", result)]);
    for (let k = e, bit = 0; k; k >>= 1n, ++bit) {
      if (k & 1n) result = divmod(multiply(result, base, F), divisor, F)[1];
      rows.push([S(bit), S(k & 1n), polyText(result, F), k > 1n ? "base ← base² mod m" : "—"]);
      const before = base;
      if (k > 1n) base = divmod(multiply(base, base, F), divisor, F)[1];
      emit(`指数の ${bit} 桁目 = ${k & 1n}`, k & 1n ? "この桁が 1 なので result ← result·base mod modulus。" : "この桁は 0 なので result はそのまま。", {bit},
        [poly("base（この桁で使った値）", before), poly("result", result), table("繰り返し二乗法", ["桁", "ビット", "result", "次の base"], rows, {hot: [rows.length - 1]})]);
    }
    return {steps, answers: {}, result: {value: result.length ? join(result) : "（空）", formula: polyText(result, F)}, raw: join(result)};
  }

  // ======== 4. 終結式・判別式（polynomial_resultant.hpp）=====================================================
  function resultantCore(a, b, F, emit) {
    a = A.trim(a, F); b = A.trim(b, F);
    let result = 1n;
    const rows = [];
    if (!a.length || !b.length) return {value: 0n, rows, why: "どちらかが 0 の多項式なので 0 です。"};
    while (b.length > 1) {
      const n = a.length - 1, m = b.length - 1;
      if (n < m) {
        if ((n & 1) && (m & 1)) result = minus(result, F);
        [a, b] = [b, a];
        rows.push(["入れ替え", polyText(a, F), polyText(b, F), S(result)]);
        if (emit) emit("次数の小さいほうを後ろへ", `deg a = ${n} < deg b = ${m} なので a と b を入れ替えます。${(n & 1) && (m & 1) ? "両方の次数が奇数なので符号が反転します。" : ""}`, {},
          [poly("a", a), poly("b", b), table("Euclid 型の計算", ["操作", "a", "b", "係数"], rows, {hot: [rows.length - 1]})]);
        continue;
      }
      const r = A.mod(a, b, F);
      if (!r.length) { rows.push(["a mod b = 0", polyText(a, F), polyText(b, F), "0"]); return {value: 0n, rows, why: "途中の余りが 0 になったので、共通根があり 0 です。"}; }
      result = result * powmod(b[b.length - 1], BigInt(n - (r.length - 1)), F.p) % F.p;
      if ((n & 1) && (m & 1)) result = minus(result, F);
      rows.push([`a mod b（×lc(b)^${n - (r.length - 1)}）`, polyText(b, F), polyText(r, F), S(result)]);
      if (emit) emit("a を b で割った余りへ", `Res(a, b) = (−1)^(nm)·lc(b)^(deg a − deg r)·Res(b, r) を使い、(a, b) ← (b, a mod b) とします。`, {},
        [poly("b", b), poly("r = a mod b", r), table("Euclid 型の計算", ["操作", "a", "b", "係数"], rows, {hot: [rows.length - 1]})]);
      a = b; b = r;
    }
    const value = result * powmod(b[0], BigInt(a.length - 1), F.p) % F.p;
    rows.push([`b は定数（×b₀^${a.length - 1}）`, polyText(a, F), polyText(b, F), S(value)]);
    return {value, rows, why: `b が定数 ${b[0]} になったので、係数に b₀^deg(a) を掛けて終わりです。`};
  }
  function resultant(input) {
    const F = field(input, true), op = choose(input, "op", ["resultant", "discriminant"], "resultant", "関数");
    const a = ints(input, "a", 12, "a"), b = op === "resultant" ? ints(input, "b", 12, "b") : [];
    const {steps, emit} = recorder();
    if (op === "resultant") {
      emit("入力", "終結式 Res(a, b) は a と b が共通根を持つとき、そのときだけ 0 になる値です。Euclid の互除法と同じ流れで、余りを取るたびに係数を掛けます。", {Mod: S(F.p)},
        [poly("a", A.trim(a, F)), poly("b", A.trim(b, F)), vars("式", [["a", polyText(A.trim(a, F), F)], ["b", polyText(A.trim(b, F), F)]])]);
      const r = resultantCore(a, b, F, emit);
      emit("終結式", r.why, {}, [vars("結果", [["Res(a, b)", S(r.value)]]), table("Euclid 型の計算", ["操作", "a", "b", "係数"], r.rows, {hot: r.rows.length ? [r.rows.length - 1] : []})]);
      return {steps, answers: {}, result: {value: S(r.value)}, raw: S(r.value)};
    }
    const f = A.trim(a, F);
    emit("入力", "判別式 disc(f) = (−1)^(n(n−1)/2)·Res(f, f′)/lc(f)。f が重根を持つとき、そのときだけ 0 です。", {Mod: S(F.p)}, [poly("f", f), vars("式", [["f", polyText(f, F)]])]);
    let value;
    if (!f.length) { value = 0n; emit("零多項式", "0 の多項式の判別式は 0 と決めています。", {}, [vars("結果", [["disc", "0"]])]); }
    else if (f.length <= 2) { value = 1n; emit("定数・1 次式", "定数と 1 次式の判別式は 1 と決めています。", {}, [vars("結果", [["disc", "1"]])]); }
    else {
      const n = f.length - 1, d = derivative(f, F), drop = d.length ? n - A.trim(d, F).length : 0, lc = f[f.length - 1];
      emit("微分", drop && A.trim(d, F).length
        ? `f′ を求め、Res(f, f′) を計算します。標数 ${F.p} が次数 ${n} を割るので f′ の次数が ${drop} 下がります。判別式は f′ の次数を形式的に n − 1 とみるので、あとで lc(f)^${drop} を掛けます。`
        : "f′ を求め、Res(f, f′) を計算します。", {}, [poly("f", f), poly("f′", A.trim(d, F))]);
      const r = resultantCore(f, d, F, emit);
      let v = r.value * powmod(lc, BigInt(drop), F.p) % F.p * inv(lc, F) % F.p;
      if (n % 4 === 2 || n % 4 === 3) v = minus(v, F);
      value = v;
      emit("判別式", `Res(f, f′) = ${r.value}${drop && r.value ? ` に lc(f)^${drop} を掛けて` : " を"} lc(f) = ${lc} で割り、n = ${n} なので符号は ${n % 4 === 2 || n % 4 === 3 ? "−" : "+"} です。`, {},
        [vars("結果", [["Res(f, f′)", S(r.value)], ["disc(f)", S(value)]]), table("Euclid 型の計算", ["操作", "a", "b", "係数"], r.rows)]);
    }
    return {steps, answers: {}, result: {value: S(value)}, raw: S(value)};
  }

  // ======== 5. 不定和分（polynomial_prefix_sum.hpp）==========================================================
  function prefixSum(input) {
    const F = field(input, true), raw = ints(input, "a", 12, "f");
    const {steps, emit} = recorder();
    const a = polyTrim(raw, F);
    emit("入力", "S(0) = 0、S(x + 1) − S(x) = f(x) を満たす多項式 S（f(0) + … + f(x − 1)）を、上の次数から係数比較で決めます。", {Mod: S(F.p)}, [poly("f", a), vars("式", [["f", polyText(a, F)]])]);
    if (!a.length) { emit("零多項式", "f = 0 なら S = 0（空の列）です。", {}, [poly("S", [])]); return {steps, answers: {}, result: {sum: "（空）"}, raw: ""}; }
    if (BigInt(a.length) >= F.p) thrown("domain_error", `次数 + 1 = ${a.length} が法 ${F.p} 以上です（1/k の逆元が足りません）`);
    const n = a.length, choose2 = [[1n]];
    for (let i = 1; i <= n; ++i) { const row = Array(i + 1).fill(1n); for (let j = 1; j < i; ++j) row[j] = (choose2[i - 1][j - 1] + choose2[i - 1][j]) % F.p; choose2.push(row); }
    const iv = inverses(n, F), result = Array(n + 1).fill(0n);
    for (let k = n; k > 0; --k) {
      result[k] = a[k - 1] * iv[k] % F.p;
      for (let j = 0; j < k; ++j) a[j] = nmod(a[j] - result[k] * choose2[k][j], F.p);
      emit(`S の ${k} 次の係数`, `(x + 1)^${k} − x^${k} の最高次は ${k}·x^${k - 1} なので、残っている f の ${k - 1} 次の係数を ${k} で割ったものが S の ${k} 次の係数です。その項の差分を f から引きます。`, {k},
        [poly("S（決まった所まで）", result, {hot: [k]}), poly("f の残り", trim(a), {empty: "残りは 0"})]);
    }
    return {steps, answers: {}, result: {sum: join(result), formula: polyText(result, F)}, raw: join(result)};
  }

  // ======== 6. 因数分解（polynomial_factorization.hpp）======================================================
  function squareFree(f, F, emit) {
    const out = [];
    const solve = (a, weight) => {
      if (a.length <= 1) return;
      let c = A.gcd(a, derivative(a, F), F), w = A.divmod(a, c, F)[0];
      if (emit) emit(`無平方分解（重み ${weight}）`, "c = gcd(a, a′) は重複した因子、w = a / c は各因子 1 個ずつの積です。gcd(w, c) を取るごとに、重複度 1, 2, … の因子を取り出します。",
        {}, [poly("a", a), poly("c = gcd(a, a′)", c), poly("w = a / c", w)]);
      for (let i = 1; w.length > 1; ++i) {
        const y = A.gcd(w, c, F), z = A.divmod(w, y, F)[0];
        if (z.length > 1) out.push({poly: z, mult: i * weight});
        w = y; c = A.divmod(c, w, F)[0];
      }
      if (c.length > 1) {
        const rootPoly = range(0, Math.floor((c.length - 1) / Number(F.p)) + 1).map(i => c[i * Number(F.p)]);
        if (emit) emit("p 乗の部分", `残った c は微分が 0（p 乗）なので、x^p → x として p 乗根を取り、重み ×${F.p} で同じ処理をします。`, {}, [poly("c", c), poly("p 乗根", rootPoly)]);
        solve(rootPoly, weight * Number(F.p));
      }
    };
    solve(A.monic(f, F), 1);
    // std::sort（16 要素以下は挿入ソートなので、同じ重複度どうしは並びが変わらない）
    return out.map((x, i) => [x, i]).sort((x, y) => x[0].mult - y[0].mult || x[1] - y[1]).map(x => x[0]);
  }
  function distinctDegree(f, F) {
    const out = [];
    let h = A.mod([0n, 1n], f, F);
    for (let d = 1; d <= Math.floor((f.length - 1) / 2); ++d) {
      h = A.power(h, F.p, f, F);
      const g = A.gcd(f, A.sub(h, [0n, 1n], F), F);
      if (g.length > 1) { out.push([g, d]); f = A.divmod(f, g, F)[0]; h = A.mod(h, f, F); }
    }
    if (f.length > 1) out.push([f, f.length - 1]);
    return out;
  }
  function factorization(input) {
    const F = field(input, true), a = ints(input, "a", 16, "f"), seed = big(input, "seed", 0n, U64_MAX, "seed");
    const {steps, emit} = recorder();
    const f = A.trim(a, F);
    emit("入力", "有限体 F_p 上で、無平方分解 → 次数ごとの分解 → 同じ次数の因子の乱択分割（Cantor–Zassenhaus）の順に分けます。", {Mod: S(F.p), seed: S(seed)}, [poly("f", f), vars("式", [["f", polyText(f, F)]])]);
    if (!f.length) thrown("domain_error", "0 の多項式は因数分解できません");
    const lead = f[f.length - 1], factors = [], state = {s: seed};
    for (const sf of squareFree(f, F, emit)) {
      const dd = distinctDegree(sf.poly, F);
      emit(`重複度 ${sf.mult} の部分を次数で分ける`, "h ← h^p mod f を d 回繰り返すと h = x^(p^d)。gcd(f, h − x) は次数が d を割る既約因子の積なので、d = 1, 2, … の順に取り出します。", {},
        [poly("無平方な部分", sf.poly), table("次数ごとの積", ["次数 d", "既約因子の積"], dd.map(([g, d]) => [S(d), polyText(g, F)]))]);
      for (const [g, d] of dd) {
        const parts = [];
        splitEqualDegree(g, d, state, parts, F, (ff, ra, gg, how, ok) => emit(ok ? `${d} 次の因子の積を分割` : `${d} 次の因子の積：分割に失敗、引き直し`,
          `乱数で選んだ a について ${how} を取ります。${ok ? "真の約数が得られたので、両方を再帰的に分けます。" : "自明な約数（1 か f 自身）だったので、別の a を引きます。"}`, {},
          [poly("分ける f", ff), poly("乱数 a", ra), poly("gcd", gg)]));
        for (const part of parts) factors.push({poly: part, mult: sf.mult});
      }
    }
    factors.sort((x, y) => (x.poly.length !== y.poly.length ? x.poly.length - y.poly.length : lexLess(x.poly, y.poly) ? -1 : lexLess(y.poly, x.poly) ? 1 : 0));
    const rows = factors.map(x => [polyText(x.poly, F), S(x.mult)]);
    emit("因数分解", `最高次の係数 ${lead} と、モニックな既約因子（次数・係数の辞書順）です。`, {}, [table(`f = ${lead}·Π 因子^重複度`, ["既約因子", "重複度"], rows)]);
    const raw = `${lead} |` + factors.map((x, i) => `${i ? " ; " : " "}${join(x.poly)} ^${x.mult}`).join("");
    return {steps, answers: {}, result: {leading: S(lead), factors: factors.map(x => `(${polyText(x.poly, F)})${x.mult > 1 ? `^${x.mult}` : ""}`).join(" · ") || "（なし）"}, raw};
  }

  // ======== 7. 根の列挙（polynomial_roots.hpp）=================================================================
  function roots(input) {
    const F = field(input, true), a = ints(input, "a", 16, "f"), seed = big(input, "seed", 0n, U64_MAX, "seed");
    const {steps, emit} = recorder();
    const f = A.monic(a, F);
    emit("入力", "体のすべての元を試さず、gcd(f, x^p − x) で 1 次因子の積だけを取り出し、乱択で 1 次式に分けます。", {Mod: S(F.p)}, [poly("f（モニック）", f), vars("式", [["f", polyText(f, F)]])]);
    if (!f.length) thrown("domain_error", "0 の多項式はすべての元が根です");
    if (f.length === 1) { emit("定数", "0 でない定数なので根はありません。", {}, [poly("根", [], {empty: "なし"})]); return {steps, answers: {}, result: {roots: "（なし）"}, raw: ""}; }
    const xp = A.power([0n, 1n], F.p, f, F), linear = A.gcd(f, A.sub(xp, [0n, 1n], F), F);
    emit("1 次因子の積", "x^p − x は F_p のすべての元を単根に持つので、gcd(f, x^p − x) は f の相異なる根 r についての (x − r) の積です。x^p mod f は繰り返し二乗法で求めます。", {},
      [poly("x^p mod f", xp), poly("gcd(f, x^p − x)", linear)]);
    const parts = [], state = {s: seed};
    if (linear.length > 1) splitEqualDegree(linear, 1, state, parts, F, (ff, ra, gg, how, ok) => emit(ok ? "1 次式へ分割" : "分割に失敗、引き直し",
      `乱数 a について ${how} を取ります。${ok ? "真の約数なので両方を再帰的に分けます。" : "自明な約数だったので別の a を引きます。"}`, {}, [poly("分ける積", ff), poly("乱数 a", ra), poly("gcd", gg)]));
    const rs = parts.map(p => minus(p[0], F)).sort((x, y) => (x < y ? -1 : x > y ? 1 : 0));
    emit("根", "各 1 次式 x − r から r を取り、小さい順に並べます。", {}, [poly("根（昇順）", rs, {empty: "F_p に根はありません"})]);
    return {steps, answers: {}, result: {roots: rs.length ? join(rs) : "（なし）"}, raw: join(rs)};
  }

  // ======== 8. 積木（subproduct_tree.hpp）=====================================================================
  function treePanel(t, F, hot, extra, title = "積木（各節点は子の積）") {
    const rows = range(1, t.nodes.length).filter(i => i < t.base || i - t.base < t.count || t.nodes[i].length > 1)
      .map(i => [`M${i}`, i >= t.base ? `葉 ${i - t.base}` : `M${2 * i}·M${2 * i + 1}`, polyText(t.nodes[i], F), extra ? extra(i) : ""]);
    const idx = range(1, t.nodes.length).filter(i => i < t.base || i - t.base < t.count || t.nodes[i].length > 1);
    return table(title, ["節点", "中身", "多項式", extra ? "値" : ""], rows, {hot: idx.map((i, k) => (hot.includes(i) ? k : -1)).filter(k => k >= 0)});
  }
  function subproductTree(input) {
    const F = field(input), xs = ints(input, "points", 12, "点 points"), op = choose(input, "op", ["evaluate", "interpolate"], "evaluate", "操作");
    const f = ints(input, "values", 16, op === "evaluate" ? "多項式 f" : "値 values");
    const {steps, emit} = recorder();
    emit("入力", "点 x_i ごとの (x − x_i) を葉に置き、2 つずつ掛けて根 M1 = Π(x − x_i) まで積の木を作ります。一度作った木は評価・補間に何度でも使えます。", {count: xs.length},
      [poly("点 points", xs.map(x => nm(x, F)))]);
    const t = productTree(xs, F);
    emit("積木を作る", `葉の数を 2 冪 ${t.base} にそろえ（余りの葉は 1）、下から子の積を求めました。`, {}, [treePanel(t, F, [1])]);
    let out;
    if (op === "evaluate") {
      const remain = {};
      out = treeEvaluate(t, f, F, (i, r) => { remain[i] = r; });
      emit("剰余を下へ配る", "根で f を割った余りを左右の子でさらに割り、葉まで下ろします。葉 (x − x_i) で割った余りの定数が f(x_i) です。", {},
        [poly("f", polyTrim(f, F)), treePanel(t, F, [], i => (remain[i] ? polyText(remain[i], F) : "—"), "各節点で割った余り")]);
      emit("評価値", "葉に届いた定数を点の順に並べます（重複した点も可）。", {}, [poly("f(x_i)", out)]);
    } else {
      if (f.length !== t.count) thrown("invalid_argument", `値の数 ${f.length} が点の数 ${t.count} と違います`);
      if (!t.count) { out = []; emit("点なし", "点が 0 個なので空の多項式です。", {}, [poly("補間した多項式", [])]); }
      else {
        const den = treeEvaluate(t, derivative(t.nodes[1], F), F);
        emit("重みの分母", "Lagrange 補間の分母 Π_{j≠i}(x_i − x_j) は M1′(x_i) に等しいので、M1′ を積木で多点評価します。", {}, [poly("M1′", derivative(t.nodes[1], F)), poly("M1′(x_i)", den)]);
        const pre = [1n];
        for (let i = 0; i < t.count; ++i) {
          if (!den[i]) thrown("domain_error", "補間の点が法で相異なりません（M1′(x_i) = 0）");
          pre.push(pre[i] * den[i] % F.p);
        }
        let iv = inv(pre[t.count], F);
        const work = Array.from({length: 2 * t.base}, () => [0n]), weights = Array(t.count);
        for (let i = t.count - 1; i >= 0; --i) { weights[i] = nm(f[i], F) * (iv * pre[i] % F.p) % F.p; work[t.base + i] = [weights[i]]; iv = iv * den[i] % F.p; }
        emit("葉の重み", "y_i / M1′(x_i) を葉に置きます（逆元は全体の積の逆元 1 回から、前後の積で求めます）。", {}, [poly("重み y_i / M1′(x_i)", weights)]);
        for (let i = t.base - 1; i > 0; --i) work[i] = polyAdd(multiply(work[2 * i], t.nodes[2 * i + 1], F), multiply(work[2 * i + 1], t.nodes[2 * i], F), F);
        out = range(0, t.count).map(i => (i < work[1].length ? work[1][i] : 0n));
        emit("下から合成", "各節点で（左の答え）×（右の積）＋（右の答え）×（左の積）を作ると、根で Σ y_i·Π_{j≠i}(x − x_j)/M1′(x_i) になります。点の数と同じ長さに切ります。", {},
          [treePanel(t, F, [1], i => (i < t.base ? polyText(trim(work[i]), F) : S(work[i][0]))), poly("補間した多項式", out)]);
      }
    }
    return {steps, answers: {}, result: {product: polyText(t.nodes[1], F), values: out.length ? join(out) : "（空）"}, raw: `${join(t.nodes[1])} | ${join(out)}`};
  }

  // ======== 9. 部分分数分解（partial_fraction.hpp）==============================================================
  function partialFraction(input) {
    const F = field(input), num = ints(input, "numerator", 12, "分子 numerator"), rts = ints(input, "roots", 6, "根 roots");
    const mults = input.multiplicities === undefined ? [] : input.multiplicities;
    if (!Array.isArray(mults) || mults.length > 6) fail("重複度 multiplicities は 0〜6 個の整数にしてください。");
    const ms = mults.map((x, i) => Number(big({x}, "x", 0n, 64n, `重複度の ${i + 1} 番目`)));
    const {steps, emit} = recorder();
    emit("入力", "分母 Q = Π (x − r_i)^m_i を根と重複度で与え、P/Q = 多項式部分 + Σ_i Σ_j c_ij/(x − r_i)^j に分けます。", {Mod: S(F.p)},
      [poly("分子 P", polyTrim(num, F)), table("極", ["根 r_i", "重複度 m_i"], rts.map((r, i) => [S(nm(r, F)), i < ms.length ? S(ms[i]) : "—"]))]);
    if (rts.length !== ms.length) thrown("invalid_argument", `根の数 ${rts.length} と重複度の数 ${ms.length} が違います`);
    const used = new Set();
    let degree = 0;
    for (let i = 0; i < rts.length; ++i) {
      if (!ms[i] || used.has(nm(rts[i], F))) thrown("invalid_argument", "根は法で相異なり、重複度は正にしてください");
      used.add(nm(rts[i], F));
      if (ms[i] >= F.fpsMax - degree) thrown("length_error", `分母の次数が fps_max_size = ${F.fpsMax} に達します`);
      degree += ms[i];
    }
    if (BigInt(degree) > F.p) thrown("domain_error", `分母の次数 ${degree} が法 ${F.p} を超えます（Taylor Shift の階乗が逆元を持ちません）`);
    let den = [1n];
    const factors = [];
    for (let i = 0; i < rts.length; ++i) {
      let fac = [1n];
      for (let j = 0; j < ms[i]; ++j) fac = multiply(fac, [minus(nm(rts[i], F), F), 1n], F);
      factors.push(fac); den = multiply(den, fac, F);
    }
    const [q, r] = divmod(num, den, F);
    emit("多項式部分", "P を Q で割り、商が多項式部分、余り R の次数は Q より小さくなります。", {}, [poly("Q", den), poly("多項式部分（商）", q), poly("余り R", r)]);
    const coeffs = [], rows = [];
    for (let i = 0; i < rts.length; ++i) {
      const other = divmod(den, factors[i], F)[0], shifted = taylorShift(r, rts[i], F), local = taylorShift(other, rts[i], F);
      const c = productPrefix(shifted, fpsInv(local, ms[i], F), ms[i], F).reverse();
      coeffs.push(c);
      rows.push([S(nm(rts[i], F)), S(ms[i]), c.map((v, j) => `${v}/(x − ${nm(rts[i], F)})^${j + 1}`).join(" + ")]);
      emit(`根 ${nm(rts[i], F)} の主部`, `t = x − r とおくと R/Q = (R(r + t)/Q_others(r + t))/t^m。R と残りの因子の積 Q_others を r だけ Taylor Shift し、t の冪級数として割った先頭 ${ms[i]} 項を逆順に並べると、1/(x − r)^j の係数です。`, {},
        [poly("R(x + r)", shifted), poly("Q_others(x + r)", local), poly("係数 c_1, …, c_m", c), table("主部", ["根", "重複度", "項"], rows, {hot: [rows.length - 1]})]);
    }
    const raw = `${join(q)} |` + coeffs.map((c, i) => `${i ? " ; " : " "}${join(c)}`).join("");
    return {steps, answers: {}, result: {polynomial: q.length ? polyText(q, F) : "0", parts: rows.map(x => x[2]).join(" + ") || "（なし）"}, raw};
  }

  // ======== 10. 多項式行列（polynomial_matrix.hpp）=============================================================
  function readMatrix(input) {
    const m = input.matrix;
    if (!Array.isArray(m) || m.length > 3) fail("行列 matrix は 0〜3 行の配列 [[[係数…], …], …] にしてください。");
    return m.map((row, i) => {
      if (!Array.isArray(row) || row.length > 3) fail(`行列の ${i + 1} 行目は 0〜3 個の多項式の配列にしてください。`);
      return row.map((p, j) => ints({p}, "p", 4, `(${i + 1}, ${j + 1}) 成分`));
    });
  }
  const dimension = a => { for (const r of a) if (r.length !== a.length) thrown("invalid_argument", "多項式行列が正方行列ではありません"); return a.length; };
  const matText = (a, F) => a.map(r => r.map(p => polyText(p, F)));
  function matrixDeterminant(a, F, emit) {
    const n = dimension(a);
    if (!n) return [1n];
    a = a.map(r => r.map(p => A.trim(p, F)));
    let previous = [1n], sign = 1;
    const head = range(0, n).map(j => `列 ${j}`);
    emit("Bareiss 法", "分数を作らない消去法です。k 段目の各成分を (a_ij·a_kk − a_ik·a_kj) / （前の段の軸）に置き換えます。割り算は必ず割り切れます。", {}, [table("行列", ["行", ...head], matText(a, F).map((r, i) => [S(i), ...r]))]);
    for (let k = 0; k + 1 < n; ++k) {
      let pivot = k;
      while (pivot < n && !a[pivot][k].length) ++pivot;
      if (pivot === n) { emit(`${k} 列目に軸がない`, "この列がすべて 0 なので行列式は 0 です。", {}, [table("行列", ["行", ...head], matText(a, F).map((r, i) => [S(i), ...r]))]); return []; }
      if (pivot !== k) { [a[k], a[pivot]] = [a[pivot], a[k]]; sign = -sign; }
      for (let i = k + 1; i < n; ++i) {
        for (let j = k + 1; j < n; ++j) {
          const numerator = A.sub(A.mul(a[i][j], a[k][k], F), A.mul(a[i][k], a[k][j], F), F);
          const [qq, rr] = A.divmod(numerator, previous, F);
          if (rr.length) fail("Bareiss の割り算が割り切れませんでした（C++ は logic_error）。");
          a[i][j] = qq;
        }
        a[i][k] = [];
      }
      previous = a[k][k];
      emit(`${k} 段目の消去`, `軸 a[${k}][${k}] = ${polyText(previous, F)}${pivot !== k ? `（行 ${pivot} と入れ替え、符号を反転）` : ""}。下の行の ${k} 列目を 0 にしました。`, {sign},
        [table("行列", ["行", ...head], matText(a, F).map((r, i) => [S(i), ...r]), {hot: range(k + 1, n)})]);
    }
    return sign === 1 ? a[n - 1][n - 1] : A.scale(a[n - 1][n - 1], F.p - 1n, F);
  }
  function polynomialMatrix(input) {
    const op = choose(input, "op", ["determinant", "prefix_product"], "determinant", "関数"), F = field(input, op === "determinant"), a = readMatrix(input);
    const {steps, emit} = recorder();
    emit("入力", op === "determinant" ? "成分が多項式の正方行列の行列式を、F_p[x] 上の Bareiss 法で求めます。"
      : "M(start + count − 1)·…·M(start + 1)·M(start) を F_p の値として求めます。x の次数 d の行列を B 個ずつまとめた多項式行列にし、多点評価で一度に値を出します。",
    {Mod: S(F.p)}, [table("M(x)", ["行", ...range(0, a.length ? a[0].length : 0).map(j => `列 ${j}`)], matText(a.map(r => r.map(p => p.map(x => nm(x, F)))), F).map((r, i) => [S(i), ...r]))]);
    if (op === "determinant") {
      const d = matrixDeterminant(a, F, emit);
      emit("行列式", "最後の成分（符号つき）が行列式です。", {}, [poly("det", d)]);
      return {steps, answers: {}, result: {det: d.length ? polyText(d, F) : "0"}, raw: join(d)};
    }
    const start = big(input, "start", 0n, U64_MAX, "start"), count = big(input, "count", 0n, 100000n, "count");
    const maxBlock = BigInt(sizeArg(input, "max_block_degree", 65536, "max_block_degree"));
    const n = dimension(a);
    let degree = 0;
    for (const r of a) for (const p of r) { const t = polyTrim(p, F); if (t.length) degree = Math.max(degree, t.length - 1); }
    const eye = () => range(0, n).map(i => range(0, n).map(j => (i === j ? 1n : 0n)));
    const mul = (x, y) => range(0, n).map(i => range(0, n).map(j => range(0, n).reduce((s, k) => (s + x[i][k] * y[k][j]) % F.p, 0n)));
    let result = eye();
    const show = (title, m) => table(title, ["行", ...range(0, n).map(j => `列 ${j}`)], m.map((r, i) => [S(i), ...r.map(S)]));
    const finish = () => ({steps, answers: {}, result: {product: result.map(r => join(r)).join(" / ") || "（0×0）"}, raw: result.map(r => join(r)).join(" ; ")});
    if (!count || !n) { emit("空の積", "count = 0（または 0×0 行列）なので単位行列を返します。", {}, [show("結果", result)]); return finish(); }
    if (!degree) {
      let base = a.map(r => r.map(p => evaluate(p, 0n, F)));
      emit("定数の行列", "x を含まないので、同じ行列の count 乗を繰り返し二乗法で求めます。", {}, [show("M", base)]);
      for (let k = count; k; k >>= 1n) { if (k & 1n) result = mul(base, result); if (k > 1n) base = mul(base, base); }
      emit("結果", "M^count です。", {}, [show("結果", result)]);
      return finish();
    }
    const block = BigInt(Math.max(1, Math.floor(Math.sqrt(Number(count) / degree))));
    if (block > maxBlock / BigInt(degree) || block * BigInt(degree) >= F.p || block * BigInt(degree) + 1n > BigInt(F.fpsMax) || count / block > maxBlock)
      thrown("length_error", `ブロック B = ${block}（次数 ${block * BigInt(degree)}）が予算（max_block_degree・法・fps_max_size）を超えます`);
    const build = (l, r) => {
      if (r - l === 1n) return a.map(row => row.map(p => taylorShift(p, l % F.p, F)));
      const m = l + (r - l) / 2n, x = build(m, r), y = build(l, m);
      return range(0, n).map(i => range(0, n).map(j => range(0, n).reduce((s, k) => polyAdd(s, multiply(x[i][k], y[k][j], F), F), [])));
    };
    const product = build(0n, block);
    emit("B 個ずつの積", `B = ⌊√(count/d)⌋ = ${block}。P(x) = M(x + B − 1)·…·M(x + 1)·M(x) を分割統治で掛けておくと、P(start + kB) が k 番目のまとまりの積です。`, {block: S(block)},
      [table("P(x)", ["行", ...range(0, n).map(j => `列 ${j}`)], matText(product, F).map((r, i) => [S(i), ...r]))]);
    const blocks = Number(count / block), points = range(0, blocks).map(k => (start % F.p + (BigInt(k) % F.p) * (block % F.p)) % F.p);
    const t = productTree(points, F);
    const values = product.map(r => r.map(p => treeEvaluate(t, p, F)));
    emit("多点評価", `点 start + kB（k < ${blocks}）での P の値を、積木でまとめて求めます。`, {}, [poly("点", points), ...values.map((r, i) => table(`P の ${i} 行目の値`, ["列", "値（k = 0, 1, …）"], r.map((v, j) => [S(j), join(v)])))]);
    for (let k = 0; k < blocks; ++k) result = mul(values.map(r => r.map(v => v[k])), result);
    emit("まとまりを掛ける", "k の小さい順に左から掛けていきます。", {}, [show("ここまでの積", result)]);
    for (let k = count - count % block; k < count; ++k) {
      const x = (start % F.p + k % F.p) % F.p;
      result = mul(a.map(r => r.map(p => evaluate(p, x, F))), result);
    }
    if (count % block) emit("端数", `残りの ${count % block} 個は 1 個ずつ M(start + k) を評価して掛けます。`, {}, [show("結果", result)]);
    return finish();
  }

  // ======== 11. Composed Sum / Product（composed_polynomial.hpp）=================================================
  function powerSums(a, n, F) {
    let p = polyTrim(a, F);
    if (!p.length) thrown("domain_error", "Composed Sum/Product は 0 でない多項式が要ります");
    const degree = p.length - 1, scale = inv(p[p.length - 1], F);
    p = p.reverse().map(x => x * scale % F.p);
    const r = productPrefix(derivative(p, F), fpsInv(p, n, F), n - 1, F);
    r.unshift(BigInt(degree) % F.p);
    for (let i = 1; i < n; ++i) r[i] = minus(r[i], F);
    return r;
  }
  function composed(input) {
    const F = field(input), op = choose(input, "op", ["sum", "product"], "sum", "種類"), a = ints(input, "a", 8, "a"), b = ints(input, "b", 8, "b");
    const {steps, emit} = recorder();
    const sum = op === "sum";
    emit("入力", sum ? "a の根 α_i と b の根 β_j について、Π (x − (α_i + β_j)) を求めます（重複度つき、最高次の係数は捨ててモニック）。"
      : "a の根 α_i と b の根 β_j について、Π (x − α_i·β_j) を求めます（重複度つき、最高次の係数は捨ててモニック）。", {Mod: S(F.p)},
    [poly("a", polyTrim(a, F)), poly("b", polyTrim(b, F)), vars("式", [["a", polyText(polyTrim(a, F), F)], ["b", polyText(polyTrim(b, F), F)]])]);
    const x = polyTrim(a, F), y = polyTrim(b, F);
    if (!x.length || !y.length) thrown("domain_error", "Composed Sum/Product は 0 でない多項式が要ります");
    const m = x.length - 1, n = y.length - 1;
    if (!m || !n) { emit("定数がある", "どちらかが定数（根がない）なので、空の積 1 を返します。", {}, [poly("結果", [1n])]); return {steps, answers: {}, result: {poly: "1"}, raw: "1"}; }
    if (BigInt(m) > (F.p - 1n) / BigInt(n) || m * n >= F.fpsMax) thrown("length_error", `次数 ${m}·${n} が法か fps_max_size = ${F.fpsMax} の範囲を超えます`);
    const d = m * n, u = powerSums(x, d + 1, F), v = powerSums(y, d + 1, F);
    emit("根の冪和", "根の冪和 p_k = Σ α^k は、逆順にした多項式 ã（モニック化）から −ã′/ã の係数で求まります（Newton の恒等式）。p_0 は次数です。", {d},
      [poly("a の冪和 Σ α_i^k", u), poly("b の冪和 Σ β_j^k", v)]);
    let power;
    if (sum) {
      const fact = [1n];
      for (let i = 1; i <= d; ++i) fact.push(fact[i - 1] * BigInt(i) % F.p);
      const invfact = Array(d + 1).fill(1n);
      invfact[d] = inv(fact[d], F);
      for (let i = d; i > 0; --i) invfact[i - 1] = invfact[i] * BigInt(i) % F.p;
      const uu = u.map((z, i) => z * invfact[i] % F.p), vv = v.map((z, i) => z * invfact[i] % F.p);
      power = productPrefix(uu, vv, d + 1, F).map((z, i) => z * fact[i] % F.p);
      emit("和の冪和", "Σ_{i,j} (α_i + β_j)^k = Σ_l C(k, l)·p_l(α)·p_{k−l}(β) なので、p/k! どうしの積に k! を掛けます（指数型の畳み込み）。", {}, [poly("Σ (α_i + β_j)^k", power)]);
    } else {
      power = range(0, d + 1).map(i => u[i] * v[i] % F.p);
      emit("積の冪和", "Σ_{i,j} (α_i·β_j)^k = p_k(α)·p_k(β) なので、各項の積です。", {}, [poly("Σ (α_i β_j)^k", power)]);
    }
    const iv = inverses(d, F);
    power[0] = 0n;
    for (let i = 1; i <= d; ++i) power[i] = minus(power[i] * iv[i] % F.p, F);
    const res = fpsExp(power, d + 1, F).reverse();
    emit("冪和から多項式へ", "Π (1 − γ t) = exp(−Σ_k p_k t^k / k) を求め、係数を逆順にすると Π (x − γ) です。", {}, [poly("−p_k/k", power), poly("結果（モニック）", res, {hot: [res.length - 1]})]);
    return {steps, answers: {}, result: {poly: polyText(res, F)}, raw: join(res)};
  }

  const MODELS = {
    polynomial_gcd: polynomialGcd, polynomial_extended_gcd: extendedGcd, polynomial_mod_pow: modPow, polynomial_resultant: resultant,
    polynomial_prefix_sum: prefixSum, polynomial_factorization: factorization, polynomial_roots: roots, subproduct_tree: subproductTree,
    partial_fraction: partialFraction, polynomial_matrix: polynomialMatrix, composed_polynomial: composed,
  };
  const helpers = {clone, fail, thrown, S, join, range, field, nm, minus, inv, signed, polyText, poly, prefix, trim, polyTrim, checkPrecision, inverses, shape, naive,
    multiply, productPrefix, polyAdd, polySub, derivative, integral, evaluate, fpsInv, fpsLog, fpsExp, divmod, taylorShift, productTree, treeEvaluate, A,
    ints, sizeArg, choose, modVars, recorder, strip, table, vars, big, toBig, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX, NTT_MODS, ANY_MODS};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.FPSPolynomial = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
