// 多項式・形式的冪級数（fps）のうち、polynomial_extensions・b_16_20 から移した「形式的冪級数の操作」10 件の教材用モデル
// （合成・合成逆関数・疎な FPS・オンライン FPS・Subset Sum・Power Projection・高速合成・一次分数変換・多変数 FPS・微分方程式）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ fps/*.hpp の C++ と同じ式・同じ順序・同じ分岐・
// 同じ例外の条件で動かす（値は BigInt で持つ）。NTT・中間積で求める値は、同じ値を定義どおりの和で求める。部品は polynomial_model.js の helpers。
//
//   FPSSeries.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const PM = typeof module !== "undefined" && module.exports ? require("./polynomial_model.js") : root.FPSPolynomial;
  const {fail, thrown, S, join, range, field, nm, minus, inv, polyText, poly, prefix, trim, polyTrim, checkPrecision, inverses, multiply, productPrefix,
    polyAdd, polySub, derivative, integral, fpsInv, fpsLog, fpsExp, ints, sizeArg, choose, recorder, table, vars, big, U64_MAX} = PM.helpers;

  // ======== 1. 合成 f(g(x)) mod x^n（composition.hpp、baby-step / giant-step）==================================
  function composeCore(f, g, n, F, emit) {
    checkPrecision(n, F);
    if (!n) return [];
    if (!f.length) return Array(n).fill(0n);
    let block = 1;
    while (block < Math.floor(f.length / block)) ++block;
    const base = prefix(g, n, F), powers = [range(0, n).map(i => (i ? 0n : 1n))];
    for (let i = 1; i <= block; ++i) powers.push(productPrefix(powers[i - 1], base, n, F));
    if (emit) emit("g の冪を用意（baby step）", `ブロック幅 B = ${block}（B ≥ |f|/B となる最小の整数）。g^0, …, g^B を mod x^${n} で求めます。`, {block},
      [table("g の冪", ["k", "g^k mod x^n"], powers.map((p, k) => [S(k), polyText(p, F)]), {hot: [block]})]);
    let result = Array(n).fill(0n);
    const blocks = Math.floor((f.length - 1) / block) + 1;
    for (let index = blocks - 1; index >= 0; --index) {
      result = productPrefix(result, powers[block], n, F);
      const used = [];
      for (let j = 0; j < block && j < f.length - index * block; ++j) {
        const c = nm(f[index * block + j], F);
        used.push(`${c}·g^${j}`);
        for (let k = 0; k < n; ++k) result[k] = (result[k] + c * powers[j][k]) % F.p;
      }
      if (emit) emit(`ブロック ${index}（giant step）`, `result ← result·g^B + Σ_j f[${index}·B + j]·g^j。上のブロックから Horner 法のように g^B を掛けていきます。`, {block: index},
        [poly("result", result), vars("足した項", [["このブロック", used.join(" + ") || "なし"]])]);
    }
    return result;
  }
  function composition(input) {
    const F = field(input), f = ints(input, "f", 12, "f"), g = ints(input, "g", 12, "g"), n = sizeArg(input, "n", 16, "n");
    const {steps, emit} = recorder();
    emit("入力", "有限の多項式 f と g について f(g(x)) mod x^n を求めます。g[0] ≠ 0 でもよく、f の高次の項も捨てません。", {n},
      [poly("f", f.map(x => nm(x, F))), poly("g", g.map(x => nm(x, F)))]);
    const r = composeCore(f, g, n, F, emit);
    emit("結果", `f(g(x)) mod x^${n} です。`, {}, [poly("f(g(x)) mod x^n", r)]);
    return {steps, answers: {}, result: {values: r.length ? join(r) : "（空）"}, raw: join(r)};
  }

  // ======== 2. 合成逆関数（compositional_inverse.hpp、Newton 法）================================================
  function compositionalInverse(input) {
    const F = field(input), f = ints(input, "f", 12, "f"), n = sizeArg(input, "n", 16, "n");
    const {steps, emit} = recorder();
    emit("入力", "f(g(x)) = x mod x^n となる g を Newton 法で求めます。f[0] = 0 と f[1] ≠ 0 が要ります。", {n}, [poly("f", f.map(x => nm(x, F)))]);
    checkPrecision(n, F);
    if (!n) { emit("n = 0", "空の列を返します。", {}, [poly("g", [])]); return {steps, answers: {}, result: {values: "（空）"}, raw: ""}; }
    if (f.length < 2 || nm(f[0], F) || !nm(f[1], F)) thrown("domain_error", "合成逆関数には f[0] = 0 と f[1] ≠ 0 が要ります");
    const a = prefix(f, n, F), d = derivative(a, F);
    let g = [0n];
    for (let len = 1; len < n;) {
      const next = Math.min(n, 2 * len), error = composeCore(a, g, next, F);
      error[1] = (error[1] - 1n + F.p) % F.p;
      const slope = composeCore(d, g, next, F), delta = productPrefix(error, fpsInv(slope, next, F), next, F);
      const old = g.slice();
      g = range(0, next).map(j => ((j < g.length ? g[j] : 0n) - delta[j] + F.p) % F.p);
      emit(`精度 ${next} へ`, "誤差 e = f(g) − x と傾き f′(g) を求め、g ← g − e/f′(g) と更新します。1 回で正しい項の数が 2 倍になります。", {len: next},
        [poly("旧 g", old), poly("e = f(g) − x", error), poly("f′(g)", slope), poly("新 g", g, {hot: range(len, next)})]);
      len = next;
    }
    return {steps, answers: {}, result: {values: join(g)}, raw: join(g)};
  }

  // ======== 3. 疎な FPS（sparse_fps.hpp、係数の漸化式で O(nk)）==================================================
  function sparseTerms(input) {
    const t = input.terms === undefined ? [] : input.terms;
    if (!Array.isArray(t) || t.length > 12) fail("項 terms は [次数, 係数] の組を 0〜12 個並べた配列にしてください。");
    return t.map((pair, i) => {
      if (!Array.isArray(pair) || pair.length !== 2) fail(`項の ${i + 1} 番目は [次数, 係数] にしてください。`);
      const d = big({x: pair[0]}, "x", 0n, U64_MAX, `項の ${i + 1} 番目の次数`);
      const v = ints({x: [pair[1]]}, "x", 1, `項の ${i + 1} 番目の係数`)[0];
      return [d, v];
    });
  }
  function sparse(input) {
    const F = field(input, true), op = choose(input, "op", ["inv", "exp", "log", "pow"], "inv", "関数"), raw = sparseTerms(input), n = sizeArg(input, "n", 24, "n");
    const k = op === "pow" ? big(input, "exponent", 0n, U64_MAX, "指数 exponent") : 0n;
    const {steps, emit} = recorder();
    // sparse_terms：次数 < n の項だけを次数ごとに足し、0 になった項を除く
    const merged = new Map();
    for (const [d, v] of raw) if (d < BigInt(n)) merged.set(Number(d), ((merged.get(Number(d)) || 0n) + nm(v, F)) % F.p);
    const terms = [...merged.entries()].sort((x, y) => x[0] - y[0]).filter(([, v]) => v);
    const termText = ts => ts.map(([d, v]) => `${v}·x^${d}`).join(" + ") || "0";
    emit("入力", "0 でない項が少ない f について、出力の各係数を、f の項の数 k に比例する手間の漸化式で順に決めます（O(nk)、NTT なし）。同じ次数の項は足し、次数 ≥ n の項は捨てます。",
      {n, op}, [table("項（次数の順）", ["次数", "係数"], terms.map(([d, v]) => [S(d), S(v)])), vars("式", [["f", termText(terms)]])]);
    let out;
    const res = Array(n).fill(0n);
    const show = (title, hot) => poly(title, res, {hot});
    if (!n) out = [];
    else if (op === "inv" || op === "log") {
      const invOf = ts => {
        if (!ts.length || ts[0][0]) thrown("domain_error", "疎な FPS の逆数には 0 でない定数項が要ります");
        const r = Array(n).fill(0n);
        r[0] = inv(ts[0][1], F);
        for (let t = 1; t < n; ++t) {
          let sum = 0n;
          for (let j = 1; j < ts.length && ts[j][0] <= t; ++j) sum = (sum + ts[j][1] * r[t - ts[j][0]]) % F.p;
          r[t] = minus(sum * r[0] % F.p, F);
        }
        return r;
      };
      if (op === "inv") {
        out = invOf(terms);
        out.forEach((v, i) => { res[i] = v; });
        emit("係数を順に決める", "f·g = 1 の t 次の係数から g[t] = −(Σ_{j≥1} f_j·g[t − d_j]) / f_0。和は 0 でない項だけを回ります。", {}, [show("g = 1/f", range(1, n))]);
      } else {
        if (!terms.length || terms[0][0] !== 0 || terms[0][1] !== 1n) thrown("domain_error", "疎な FPS の log には定数項 1 が要ります");
        const g = invOf(terms), iv = inverses(n - 1, F);
        for (let t = 1; t < n; ++t) {
          let sum = 0n;
          for (let j = 1; j < terms.length && terms[j][0] <= t; ++j) sum = (sum + BigInt(terms[j][0]) % F.p * terms[j][1] % F.p * g[t - terms[j][0]]) % F.p;
          res[t] = sum * iv[t] % F.p;
        }
        out = res;
        emit("係数を順に決める", "log(f)′ = f′/f なので、1/f を疎な漸化式で求め、t·h[t] = Σ_j d_j·f_j·(1/f)[t − d_j] から h[t] を出します。", {}, [poly("1/f", g), show("h = log f", range(1, n))]);
      }
    } else if (op === "exp") {
      if (terms.length && !terms[0][0]) thrown("domain_error", "疎な FPS の exp には定数項 0 が要ります");
      const iv = inverses(n - 1, F);
      res[0] = 1n;
      for (let t = 1; t < n; ++t) {
        let sum = 0n;
        for (const [d, v] of terms) { if (d > t) break; sum = (sum + BigInt(d) % F.p * v % F.p * res[t - d]) % F.p; }
        res[t] = sum * iv[t] % F.p;
      }
      out = res;
      emit("係数を順に決める", "g = exp f は g′ = f′·g を満たすので、t·g[t] = Σ_j d_j·f_j·g[t − d_j]。", {}, [show("g = exp f", range(1, n))]);
    } else {
      out = res;
      if (!k) { res[0] = 1n; emit("指数 0", "f^0 = 1 です。", {}, [show("f^0", [0])]); }
      else if (!terms.length) emit("f = 0", "0 の正の冪は 0 です。", {}, [show("f^k", [])]);
      else {
        const first = terms[0][0];
        if (first && k > BigInt(Math.floor((n - 1) / first))) emit("x^(k·v) が n 以上", `先頭の次数 v = ${first} の k 倍が n 以上なので、mod x^${n} で 0 です。`, {}, [show("f^k", [])]);
        else {
          const shift = first * Number(k), length = n - shift, iv = inverses(length - 1, F), a0inv = inv(terms[0][1], F), kk = k % F.p;
          res[shift] = powmodBig(terms[0][1], k, F.p);
          for (let t = 1; t < length; ++t) {
            let sum = 0n;
            for (let j = 1; j < terms.length && terms[j][0] - first <= t; ++j) {
              const deg = terms[j][0] - first, factor = (((kk + 1n) * (BigInt(deg) % F.p) - BigInt(t) % F.p) % F.p + F.p) % F.p;
              sum = (sum + factor * terms[j][1] % F.p * res[shift + t - deg]) % F.p;
            }
            res[shift + t] = sum * a0inv % F.p * iv[t] % F.p;
          }
          emit("係数を順に決める", `f = x^${first}·u と分け、h = u^k が u·h′ = k·u′·h を満たすことから t·u_0·h[t] = Σ_j ((k + 1)·d_j − t)·u_j·h[t − d_j]。最後に x^(k·${first}) だけずらします。`, {shift},
            [show("f^k", range(shift, n))]);
        }
      }
    }
    return {steps, answers: {}, result: {values: out.length ? join(out) : "（空）"}, raw: join(out)};
  }
  function powmodBig(a, e, p) { let r = 1n % p; a %= p; for (; e; e >>= 1n, a = a * a % p) if (e & 1n) r = r * a % p; return r; }

  // ======== 4. オンライン FPS（online_fps.hpp、Relaxed 畳み込み）=================================================
  function online(input) {
    const F = field(input), kind = choose(input, "kind", ["inv", "exp"], "inv", "種類"), terms = sizeArg(input, "terms", 64, "容量 terms"), a = ints(input, "a", 20, "追加する係数 a");
    const {steps, emit, answers} = {...recorder(), answers: []};
    const exp = kind === "exp";
    emit("構築", `OnlineFPS${exp ? "Exp" : "Inverse"}(${terms})。a[t] を 1 個ずつ追加すると、その時点で ${exp ? "exp(a)" : "1/a"} の t 次の係数が決まって返ります。中の積は Relaxed 畳み込み（容量 terms − 1）です。`,
      {terms}, [poly("a", []), poly("出力", [])]);
    const outs = [], seen = [];
    const finish = exc => ({steps, answers: {}, result: {values: outs.length ? join(outs) : "（なし）", ...(exc ? {error: exc} : {})}, raw: [...outs.map(S), ...(exc ? [`EXC ${exc}`] : [])].join(" ")});
    if (terms > 0 && terms - 1 > F.fpsMax) thrown("length_error", `Relaxed 畳み込みの容量 ${terms - 1} が fps_max_size = ${F.fpsMax} を超えます`);
    checkPrecision(terms, F, "容量");
    if (exp && BigInt(terms) > F.p) thrown("domain_error", `exp では添字 ${terms} 未満の逆元が要るので、容量は法 ${F.p} 以下にしてください`);
    let c0inv = 0n;
    for (const raw of a) {
      try {
        if (outs.length === terms) thrown("length_error", `容量 ${terms} 個を使い切っています`);
        const c = nm(raw, F), s = outs.length;
        let out;
        if (!s) {
          if (exp) { if (c) thrown("domain_error", "オンライン exp の定数項は 0 にしてください"); out = 1n; }
          else { c0inv = inv(c, F); out = c0inv; }
        } else {
          seen.push(c);
          let sum = 0n;
          for (let i = 0; i < s; ++i) sum = (sum + (exp ? seen[i] * (BigInt(i + 1) % F.p) % F.p : seen[i]) * outs[s - 1 - i]) % F.p;
          out = exp ? sum * inv(BigInt(s), F) % F.p : minus(sum * c0inv % F.p, F);
        }
        outs.push(out);
        answers.push([`append(${raw})`, S(out)]);
        emit(`append(${raw}) → ${out}`, !s ? (exp ? "定数項 0 を受け取り、exp の定数項 1 を返します。" : "定数項の逆元を返します。")
          : exp ? `g′ = a′·g より s·g[s] = Σ_{j≥1} j·a_j·g[s − j]（s = ${s}）。この和を Relaxed 畳み込みが今の時点の値として返します。`
            : `a·g = 1 より g[s] = −(Σ_{j≥1} a_j·g[s − j])/a_0（s = ${s}）。この和を Relaxed 畳み込みが今の時点の値として返します。`,
        {size: outs.length}, [poly("受け取った a", [...(outs.length ? [nm(a[0], F)] : []), ...seen]), poly("出力", outs, {hot: [s]}), table("append の結果", ["呼び出し", "戻り値"], answers, {hot: [answers.length - 1]})]);
      } catch (e) {
        const m = /C\+\+ は (\w+) を投げます/.exec(e.message);
        if (!m) throw e;
        emit("例外", e.message, {}, [poly("出力", outs), table("append の結果", ["呼び出し", "戻り値"], answers)]);
        return finish(m[1]);
      }
    }
    return finish(null);
  }

  // ======== 5. Subset Sum の数え上げ（sharp_p_subset_sum.hpp）=====================================================
  function subsetSum(input) {
    const F = field(input), ws = input.weights === undefined ? [] : input.weights, limit = sizeArg(input, "limit", 64, "上限 limit");
    if (!Array.isArray(ws) || ws.length > 20) fail("重み weights は 0〜20 個の 0 以上の整数にしてください。");
    const w = ws.map((x, i) => big({x}, "x", 0n, U64_MAX, `重みの ${i + 1} 番目`));
    const {steps, emit} = recorder();
    emit("入力", "重みの和が s になる部分集合の個数を、s = 0, …, limit について数えます。Π (1 + x^w) を log の和にして exp で戻します。", {limit}, [poly("重み", w)]);
    if (BigInt(limit) >= F.p || limit >= F.fpsMax) thrown("length_error", `上限 ${limit} が法か fps_max_size = ${F.fpsMax} 以上です`);
    const freq = Array(limit + 1).fill(0n), log = Array(limit + 1).fill(0n);
    let scale = 1n;
    for (const x of w) { if (!x) scale = scale * 2n % F.p; else if (x <= BigInt(limit)) freq[Number(x)] = (freq[Number(x)] + 1n) % F.p; }
    emit("重みごとの個数", `重み 0 は 1 個ごとに答え全体を 2 倍します（×${scale}）。limit を超える重みは使えないので捨てます。`, {scale: S(scale)}, [poly("cnt[s]", freq)]);
    const iv = inverses(limit, F);
    for (let s = 1; s <= limit; ++s) if (freq[s]) for (let k = 1; k <= Math.floor(limit / s); ++k) {
      const v = freq[s] * iv[k] % F.p;
      log[s * k] = k & 1 ? (log[s * k] + v) % F.p : (log[s * k] - v + F.p) % F.p;
    }
    emit("log の和", "log(1 + x^s) = Σ_k (−1)^(k+1) x^(sk)/k を、重み s の個数倍して足します（調和級数で O(L log L)）。", {}, [poly("Σ cnt[s]·log(1 + x^s)", log)]);
    const out = fpsExp(log, limit + 1, F).map(x => x * scale % F.p);
    emit("exp で戻す", "exp を取ると Π (1 + x^w) mod x^(limit+1) になり、重み 0 の分の 2 の冪を掛けます。", {}, [poly("部分集合の個数", out)]);
    return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
  }

  // ======== 6・7. Power Projection・高速合成（power_projection.hpp・fast_composition.hpp）=========================
  // 2 変数の多項式（x が速い長方形）。x の桁上がりを防ぐため幅 2x − 1 の間隔で 1 本の列に詰めて掛ける
  const rect = (x, y) => ({x, y, a: Array(x * y).fill(0n)});
  const pack = (r, stride) => { const p = Array((r.y - 1) * stride + r.x).fill(0n); for (let j = 0; j < r.y; ++j) for (let i = 0; i < r.x; ++i) p[j * stride + i] = r.a[j * r.x + i]; return p; };
  function descend(a, b, oy, parity, F) {
    const stride = 2 * a.x - 1, c = multiply(pack(a, stride), pack(b, stride), F), out = rect(Math.floor((a.x + 1 - parity) / 2), oy);
    for (let j = 0; j < oy; ++j) for (let i = 0; i < out.x; ++i) out.a[j * out.x + i] = c[j * stride + 2 * i + parity] || 0n;
    return out;
  }
  function fastMiddle(a, b, F) {
    if (!b.length || a.length < b.length) thrown("invalid_argument", "中間積は 0 < |b| ≤ |a| が要ります");
    if (a.length > F.cap) thrown("length_error", `中間積の長さ ${a.length} が NTT の容量 ${F.cap} を超えます`);
    return range(0, a.length - b.length + 1).map(i => b.reduce((s, y, j) => (s + nm(a[i + j], F) * nm(y, F)) % F.p, 0n));
  }
  const rectText = (r, F) => range(0, r.y).map(j => polyText(r.a.slice(j * r.x, (j + 1) * r.x), F));
  function engine(g, n, count, F, emit) {
    const E = {steps: [], inverse: [], n, count, finalRows: 1};
    if (!n || !count) return E;
    checkPrecision(Math.max(n, count), F, "長さ");
    let q = rect(n, Math.min(2, count));
    q.a[0] = 1n;
    if (q.y === 2) for (let i = 0; i < Math.min(n, g.length); ++i) q.a[n + i] = minus(nm(g[i], F), F);
    let target = n - 1, py = 1;
    const rows = [];
    while (target) {
      const neg = {x: q.x, y: q.y, a: q.a.slice()};
      for (let j = 0; j < q.y; ++j) for (let i = 1; i < q.x; i += 2) neg.a[j * q.x + i] = minus(neg.a[j * q.x + i], F);
      const oy = Math.min(count, py + q.y - 1);
      E.steps.push({negative: neg, px: q.x, py, oy, parity: target & 1});
      const next = descend(q, neg, Math.min(count, 2 * q.y - 1), 0, F);
      target = Math.floor(target / 2);
      const reduced = rect(target + 1, next.y);
      for (let j = 0; j < next.y; ++j) for (let i = 0; i < reduced.x; ++i) reduced.a[j * reduced.x + i] = next.a[j * next.x + i];
      rows.push([S(E.steps.length), S(q.x), S(q.y), S(target), rectText(reduced, F).join(" | ")]);
      if (emit) emit(`分母を半分に（${E.steps.length} 段目）`, "Q(x, y)·Q(−x, y) は x の偶数次だけになるので、x² → x と置き換えて x の次数を半分にします（Bostan–Mori と同じ）。y は count 未満の次数だけ残します。", {},
        [table("分母 Q(x, y) の行（y の次数ごと、x の多項式）", ["y^j", "x の多項式"], rectText(reduced, F).map((t, j) => [S(j), t])), table("段", ["段", "x の幅", "y の行", "次の目標次数", "新しい Q"], rows, {hot: [rows.length - 1]})]);
      q = reduced; py = oy;
    }
    E.finalRows = py;
    const den = range(0, q.y).map(j => q.a[j]);
    E.inverse = fpsInv(den, count, F);
    if (emit) emit("y だけの分母の逆数", "x の次数が 0 になったら、残った y の多項式の逆数を mod y^count で求めます。", {}, [poly("分母（y の多項式）", den), poly("1/分母", E.inverse)]);
    return E;
  }
  function powerProjection(input) {
    const F = field(input), w = ints(input, "weights", 12, "重み weights"), g = ints(input, "g", 12, "g"), count = sizeArg(input, "count", 16, "count");
    const {steps, emit} = recorder();
    emit("入力", "out[k] = Σ_i w[i]·[x^i] g(x)^k（k < count）を、1/(1 − y·g(x)) の x の係数を w で重み付けした和として、Bostan–Mori 型の分母の半減で求めます。", {count},
      [poly("重み w", w.map(x => nm(x, F))), poly("g", g.map(x => nm(x, F)))]);
    const n = w.length, E = engine(g, n, count, F, emit);
    let out;
    if (!count) out = [];
    else if (!n) out = Array(count).fill(0n);
    else {
      let p = rect(n, 1);
      for (let i = 0; i < n; ++i) p.a[n - 1 - i] = nm(w[i], F);
      for (const s of E.steps) p = descend(p, s.negative, s.oy, s.parity, F);
      emit("分子を同じ段で縮める", "重みを逆順に並べた分子にも各段の Q(−x, y) を掛け、目標次数の偶奇に合う x の係数だけを残します。", {}, [poly("分子（y の多項式）", p.a)]);
      out = productPrefix(p.a, E.inverse, count, F);
    }
    emit("結果", "分子 × 1/分母 の y の係数が out[k] です。", {}, [poly("out", out)]);
    return {steps, answers: {}, result: {values: out.length ? join(out) : "（空）"}, raw: join(out)};
  }
  function fastComposition(input) {
    const F = field(input), f = ints(input, "f", 12, "外側 f"), g = ints(input, "g", 12, "内側 g"), n = sizeArg(input, "n", 16, "n");
    const {steps, emit} = recorder();
    emit("入力", "f(g(x)) mod x^n（g(0) = 0）を、Power Projection の転置として求めます。Power Projection の各段を逆順にたどり、中間積で戻します。", {n},
      [poly("外側 f", f.map(x => nm(x, F))), poly("内側 g", g.map(x => nm(x, F)))]);
    if (g.length && nm(g[0], F)) thrown("domain_error", "形式的冪級数の合成には内側の定数項 0 が要ります");
    const count = Math.min(n, f.length), E = engine(g, n, count, F, emit);
    let out;
    if (!n) out = [];
    else if (!count) out = Array(n).fill(0n);
    else {
      const w = Array(count + E.inverse.length - 1).fill(0n);
      for (let i = 0; i < Math.min(count, f.length); ++i) w[i] = nm(f[i], F);
      let last = fastMiddle(w, E.inverse, F);
      last = range(0, E.finalRows).map(i => last[i] || 0n);
      let adj = {x: 1, y: E.finalRows, a: last};
      emit("分母の逆数との中間積", "転置では「1/分母を掛ける」が「1/分母との中間積」になります。", {}, [poly("f と 1/分母の中間積", last)]);
      for (let k = E.steps.length - 1; k >= 0; --k) {
        const s = E.steps[k], stride = 2 * s.px - 1, kernel = pack(s.negative, stride), inputLen = (s.py - 1) * stride + s.px;
        const lifted = Array(inputLen + kernel.length - 1).fill(0n);
        for (let j = 0; j < adj.y; ++j) for (let i = 0; i < adj.x; ++i) lifted[j * stride + 2 * i + s.parity] = adj.a[j * adj.x + i];
        const grad = fastMiddle(lifted, kernel, F), prev = rect(s.px, s.py);
        for (let j = 0; j < s.py; ++j) for (let i = 0; i < s.px; ++i) prev.a[j * s.px + i] = grad[j * stride + i];
        adj = prev;
        emit(`${k + 1} 段目を逆にたどる`, "x の係数を偶奇の位置へ戻し（x → x²）、その段の Q(−x, y) との中間積を取ります。", {}, [table("戻した値（y の行ごと）", ["y^j", "x の多項式"], rectText(adj, F).map((t, j) => [S(j), t]))]);
      }
      out = adj.a.slice().reverse();
    }
    emit("結果", "最後に逆順に並べたものが f(g(x)) mod x^n の係数です。", {}, [poly("f(g(x)) mod x^n", out)]);
    return {steps, answers: {}, result: {values: out.length ? join(out) : "（空）"}, raw: join(out)};
  }

  // ======== 8. 一次分数変換 f(x/(1 − cx))（fractional_linear_transform.hpp）=====================================
  function fractional(input) {
    const F = field(input, true), f = ints(input, "f", 12, "f"), c = big(input, "c", -(1n << 63n), (1n << 63n) - 1n, "c"), n = sizeArg(input, "n", 16, "n");
    const {steps, emit} = recorder();
    emit("入力", "f(x/(1 − c·x)) mod x^n を、[x^k](x/(1 − cx))^j = C(k − 1, j − 1)·c^(k − j) の表を 1 行ずつ更新しながら求めます（O(n²)、割り算なし）。", {c: S(c), n},
      [poly("f", f.map(x => nm(x, F)))]);
    const out = Array(n).fill(0n);
    if (!n) return {steps, answers: {}, result: {values: "（空）"}, raw: ""};
    out[0] = f.length ? nm(f[0], F) : 0n;
    const shift = nm(c, F), row = Array(n).fill(0n);
    row[0] = 1n;
    for (let k = 1; k < n; ++k) {
      for (let j = 1; j <= k && j < f.length; ++j) out[k] = (out[k] + nm(f[j], F) * row[j - 1]) % F.p;
      emit(`x^${k} の係数`, `out[${k}] = Σ_j f[j]·[x^${k}](x/(1 − cx))^j。表の行 row[j − 1] = C(${k} − 1, j − 1)·c^(${k} − j) を使います。`, {k},
        [poly("row（この k での表）", row.slice(0, k)), poly("out", out, {hot: [k]})]);
      for (let j = k; j > 0; --j) row[j] = (shift * row[j] + row[j - 1]) % F.p;
      row[0] = shift * row[0] % F.p;
    }
    return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
  }

  // ======== 9. 多変数 FPS（multivariate_fps.hpp）==================================================================
  function multivariate(input) {
    const F = field(input), op = choose(input, "op", ["multiply", "inverse", "log", "exp", "power"], "inverse", "操作");
    const sh = input.shape === undefined ? [] : input.shape;
    if (!Array.isArray(sh) || sh.length > 3) fail("形 shape は 0〜3 個の整数にしてください。");
    const shape = sh.map((x, i) => Number(big({x}, "x", 0n, 8n, `形の ${i + 1} 番目`)));
    const a = ints(input, "a", 64, "a"), b = op === "multiply" ? ints(input, "b", 64, "b") : [], e = op === "power" ? big(input, "exponent", 0n, U64_MAX, "指数 exponent") : 0n;
    const {steps, emit} = recorder();
    emit("入力", "F[x_0, x_1, …]/(x_0^s_0, x_1^s_1, …) の元を、最後の軸が速い順に並べた配列で表します。逆数・log・exp は全次数の Newton 法、積は多次元の畳み込みを切り詰めたものです。",
      {shape: shape.join("×") || "（0 次元）"}, [poly("a", a.map(x => nm(x, F))), ...(op === "multiply" ? [poly("b", b.map(x => nm(x, F)))] : [])]);
    let volume = 1, total = 0;
    for (const x of shape) { if (!x) thrown("invalid_argument", "各軸の長さは正にしてください"); volume *= x; total += x - 1; }
    const degree = range(0, volume).map(i => { let k = i, d = 0; for (let j = shape.length - 1; j >= 0; --j) { d += k % shape[j]; k = Math.floor(k / shape[j]); } return d; });
    const check = v => { if (v.length !== volume) thrown("invalid_argument", `配列の長さ ${v.length} が形の積 ${volume} と違います`); };
    const mul = (x, y) => {
      check(x); check(y);
      const full = shape.map(s => 2 * s - 1), count = full.reduce((s, v) => s * v, 1);
      if (count > F.cap) thrown("length_error", `多次元の積の体積 ${count} が NTT の容量 ${F.cap} を超えます`);
      const out = Array(volume).fill(0n), idx = i => { let k = i; const r = []; for (let j = shape.length - 1; j >= 0; --j) { r.unshift(k % shape[j]); k = Math.floor(k / shape[j]); } return r; };
      for (let i = 0; i < volume; ++i) { const ii = idx(i); for (let j = 0; j < volume; ++j) {
        const jj = idx(j), kk = ii.map((v, t) => v + jj[t]);
        if (kk.some((v, t) => v >= shape[t])) continue;
        const k = kk.reduce((s, v, t) => s * shape[t] + v, 0);
        out[k] = (out[k] + nm(x[i], F) * nm(y[j], F)) % F.p;
      } }
      return out;
    };
    const label = i => { let k = i; const r = []; for (let j = shape.length - 1; j >= 0; --j) { r.unshift(k % shape[j]); k = Math.floor(k / shape[j]); } return `(${r.join(",")})`; };
    const show = (title, v, hot) => ({...poly(title, v, {hot}), labels: v.map((_, i) => label(i))});
    const inverseOf = (x, trace) => {
      check(x);
      let g = Array(volume).fill(0n);
      g[0] = inv(nm(x[0], F), F);
      for (let precision = 1; precision <= total;) {
        const corr = mul(x, g).map(v => minus(v, F));
        corr[0] = (corr[0] + 2n % F.p) % F.p;
        g = mul(g, corr);
        if (trace) emit(`逆数：全次数 ${Math.min(2 * precision, total + 1)} 未満まで`, "g ← g·(2 − a·g)。全次数（各軸の次数の和）で見て、正しい項が 2 倍に増えます。", {}, [show("g", g)]);
        if (precision > Math.floor(total / 2)) break;
        precision *= 2;
      }
      return g;
    };
    const logOf = (x, trace) => {
      check(x);
      if (nm(x[0], F) !== 1n) thrown("domain_error", "多変数の log には定数項 1 が要ります");
      if (BigInt(total) >= F.p) thrown("domain_error", `全次数 ${total} が法 ${F.p} 以上です`);
      const iv = inverses(total, F), d = range(0, volume).map(i => (i ? nm(x[i], F) * BigInt(degree[i]) % F.p : 0n));
      const r = mul(d, inverseOf(x, false));
      for (let i = 1; i < volume; ++i) r[i] = r[i] * iv[degree[i]] % F.p;
      if (trace) emit("log", "全次数で重み付けした微分 E·a（各項に全次数を掛ける）を a で割り、全次数で割り戻します：E·log a = (E·a)/a。", {}, [show("E·a", d), show("log a", r)]);
      return r;
    };
    let out;
    if (op === "multiply") { out = mul(a, b); emit("積", "多次元の通常の積を求め、各軸 s_i 以上の次数を捨てます。", {}, [show("a·b", out)]); }
    else if (op === "inverse") out = inverseOf(a, true);
    else if (op === "log") out = logOf(a, true);
    else if (op === "exp") {
      check(a);
      if (nm(a[0], F)) thrown("domain_error", "多変数の exp には定数項 0 が要ります");
      if (BigInt(total) >= F.p) thrown("domain_error", `全次数 ${total} が法 ${F.p} 以上です`);
      let g = Array(volume).fill(0n);
      g[0] = 1n;
      for (let precision = 1; precision <= total;) {
        const corr = polySub(a, logOf(g, false), F);
        corr[0] = 1n;
        g = mul(g, corr);
        emit(`exp：全次数 ${Math.min(2 * precision, total + 1)} 未満まで`, "g ← g·(1 + a − log g)。", {}, [show("g", g)]);
        if (precision > Math.floor(total / 2)) break;
        precision *= 2;
      }
      out = g;
    } else {
      check(a);
      let r = Array(volume).fill(0n), base = a.map(x => nm(x, F));
      r[0] = 1n;
      for (let k = e; k; k >>= 1n) { if (k & 1n) r = mul(r, base); if (k > 1n) base = mul(base, base); }
      out = r;
      emit("累乗", "繰り返し二乗法で a^exponent を求めます（0 乗は 1）。", {}, [show("a^exponent", out)]);
    }
    if (op !== "multiply" && op !== "power") emit("結果", "各添字 (i_0, i_1, …) の係数です。", {}, [show("結果", out)]);
    return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
  }

  // ======== 10. 微分方程式（differential_equation.hpp）==============================================================
  function linearOde(a, b, initial, n, F, emit) {
    checkPrecision(n, F);
    if (BigInt(n) > F.p) thrown("domain_error", `精度 ${n} が法 ${F.p} を超えます`);
    if (!n) return [];
    const ia = integral(prefix(a, n - 1, F), F), e = fpsExp(ia, n, F), rhs = productPrefix(b, fpsInv(e, n, F), n - 1, F), c = integral(rhs, F);
    c[0] = nm(initial, F);
    const y = productPrefix(e, c, n, F);
    if (emit) emit("積分因子", "E = exp(∫a) とおくと (y/E)′ = b/E。y = E·(initial + ∫ b/E) です。", {}, [poly("E = exp(∫a)", e), poly("initial + ∫ b/E", c), poly("y", y)]);
    return y;
  }
  function ode(input) {
    const F = field(input), op = choose(input, "op", ["polynomial", "linear"], "polynomial", "種類"), n = sizeArg(input, "n", 16, "n");
    const initial = ints({x: [input.initial === undefined ? 0 : input.initial]}, "x", 1, "初期値 initial")[0];
    const {steps, emit} = recorder();
    if (op === "linear") {
      const a = ints(input, "a", 12, "a"), b = ints(input, "b", 12, "b");
      emit("入力", "y′ = a(x)·y + b(x)、y(0) = initial を mod x^n で解きます。", {n}, [poly("a", a.map(x => nm(x, F))), poly("b", b.map(x => nm(x, F)))]);
      const y = linearOde(a, b, initial, n, F, emit);
      return {steps, answers: {}, result: {values: y.length ? join(y) : "（空）"}, raw: join(y)};
    }
    const cs = input.coefficients === undefined ? [] : input.coefficients;
    if (!Array.isArray(cs) || cs.length > 4) fail("係数 coefficients は 0〜4 個の多項式の配列 [[…], […], …] にしてください。");
    const coeffs = cs.map((p, j) => ints({p}, "p", 8, `coefficients[${j}]`));
    emit("入力", "y′ = Σ_j c_j(x)·y^j、y(0) = initial を mod x^n で解きます。Newton 法で線形の方程式に直し、精度を 2 倍ずつ上げます。", {n},
      [table("係数 c_j(x)", ["j", "c_j"], coeffs.map((p, j) => [S(j), polyText(p.map(x => nm(x, F)), F)]))]);
    checkPrecision(n, F);
    if (BigInt(n) > F.p) thrown("domain_error", `精度 ${n} が法 ${F.p} を超えます`);
    if (!n) return {steps, answers: {}, result: {values: "（空）"}, raw: ""};
    let y = [nm(initial, F)];
    while (y.length < n) {
      const target = Math.min(n, 2 * y.length), yn = prefix(y, target, F);
      let value = Array(target - 1).fill(0n), deriv = Array(target - 1).fill(0n), power = Array(target - 1).fill(0n);
      power[0] = 1n;
      for (let j = 0; j < coeffs.length; ++j) {
        value = polyAdd(value, productPrefix(coeffs[j], power, target - 1, F), F);
        if (j + 1 < coeffs.length) {
          const term = productPrefix(coeffs[j + 1], power, target - 1, F).map(x => x * (BigInt(j + 1) % F.p) % F.p);
          deriv = polyAdd(deriv, term, F);
          power = productPrefix(power, yn, target - 1, F);
        }
      }
      const residual = polySub(value, derivative(yn, F), F), corr = linearOde(deriv, residual, 0n, target, F);
      y = polyAdd(yn, corr, F);
      emit(`精度 ${target} へ`, "右辺 G(y) = Σ c_j·y^j と ∂G/∂y = Σ j·c_j·y^(j−1) を今の y で求め、誤差 δ を δ′ = (∂G/∂y)·δ + (G(y) − y′)、δ(0) = 0 で解いて y ← y + δ。", {target},
        [poly("G(y) − y′", residual), poly("∂G/∂y", deriv), poly("δ", corr), poly("y", y, {hot: range(target / 2, target)})]);
    }
    return {steps, answers: {}, result: {values: join(y)}, raw: join(y)};
  }

  const MODELS = {
    composition, compositional_inverse: compositionalInverse, sparse_fps: sparse, online_fps: online, sharp_p_subset_sum: subsetSum,
    power_projection: powerProjection, fast_composition: fastComposition, fractional_linear_transform: fractional,
    multivariate_fps: multivariate, differential_equation: ode,
  };
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.FPSSeries = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
