/* 基本ユーティリティ：剰余と多倍長の 9 件。StaticModInt・DynamicModInt・BarrettReduction・Montgomery 乗算・ModInt61・
 * 安全な整数演算（safe_integer）・BigInt・BigRational・二進浮動小数点と有理数（binary_rational）。
 * 64・128 ビットの値は BigInt で持ち、C++ と同じ式（正規化・補正・畳み込み・例外の条件）で計算して手順を記録する。
 *   BUModint.run(id, input) → {steps, result, raw}
 * raw は検証用に、C++ のドライバと同じ順で結果を空白区切りに並べた文字列。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.BUCommon;
  const LD = node ? require("../numerical_analysis/long_double.js") : root.LongDouble;
  const {H, bound, int, ints, text, raise, attempt, outcome, guard} = C;
  const {fail, recorder, table, vars, strip, grid, extendedGcd, nmod, abs, gcd, range} = H;
  const U32 = (1n << 32n) - 1n, U64 = (1n << 64n) - 1n, MASK = U64, P61 = (1n << 61n) - 1n;
  const VLO = -(1n << 63n), VHI = U64;
  const s = x => String(x);

  // ---- 共通：正規化・累乗・逆元 --------------------------------------------------------------------
  // detail::normalize_modint：C++ の % は 0 の方へ切り捨てるので、負の余りには法を足す
  const normalize = (v, m) => { const r = v % m; return {r, value: r < 0n ? r + m : r}; };
  const normText = (name, v, m, n) => `${name} = ${v} を ${m} で割った余りは ${n.r}${n.r < 0n ? `（負なので ${m} を足して ${n.value}）` : ""}`;
  // 法が小さいときだけ、0〜m − 1 の剰余類を帯で描く
  const ring = (m, hot) => (m <= 30n ? [strip(`剰余類（0〜${m - 1n}）`, range(0, Number(m)), {hot: hot.map(Number)})] : []);
  // ModIntOperators::pow：負の指数は invalid_argument。二進法で、e が残るときだけ base を 2 乗する
  function powTrace(x, e, mul, one, show = s) {
    if (e < 0n) raise("invalid_argument", `pow の指数 ${e} が負です`);
    const rows = [];
    let result = one, base = x;
    while (e) {
      const bit = e & 1n, rest = e >> 1n;
      if (bit) result = mul(result, base);
      if (rest) base = mul(base, base);
      rows.push([s(e), s(bit), show(result), rest ? show(base) : "（2 乗しない）"]);
      e = rest;
    }
    return {value: result, rows};
  }
  const POW_COLS = ["e（残り）", "e & 1", "result（1 なら base を掛ける）", "base（2 乗）"];
  const powText = (r, what) => (r.ok
    ? `${what}：result = 1 から始め、e の最下位ビットが 1 なら result に base を掛け、e を半分にして base を 2 乗します（e が 0 になる回は 2 乗しません）。掛け算は ${r.value.rows.length} 回の反復で済みます。`
    : `${what}：指数が負なので invalid_argument を投げます（unsigned の型なら負にはなりません）。`);
  // ModIntOperators::try_inv → mod_inverse（拡張互除法）。gcd ≠ 1 なら nullopt、inv() は domain_error
  function invTrace(v, m) {
    const e = extendedGcd(v, m);
    return {inv: e.gcd === 1n ? nmod(e.x, m) : null, gcd: e.gcd, rows: e.rows.map(r => r.map(s))};
  }
  const EG_COLS = ["r0", "r1", "商 q", "余り", "x", "y"];
  const invText = (v, m, iv) => (iv.inv !== null
    ? `mod_inverse(${v}, ${m})：拡張互除法で gcd = 1 と x·${v} + y·${m} = 1 の x を求め、x を 0〜${m - 1n} に直して ${iv.inv}。${m === 1n ? "法 1 では逆元も 0 です。" : ""}`
    : `mod_inverse(${v}, ${m})：gcd(${v}, ${m}) = ${iv.gcd} ≠ 1 なので逆元はありません。try_inv() は nullopt、inv() と割り算は domain_error を投げます。`);
  const results = (title, labels, res) => vars(title, Object.keys(labels).filter(k => k in res).map(k => [labels[k], s(res[k])]));

  // ================================ StaticModInt ================================
  const STATIC_LABELS = {a: "a.val()", b: "b.val()", sum: "a + b", difference: "a − b", product: "a · b", power: "a.pow(e)", inverse: "b.inv()", quotient: "a / b"};
  function staticModint(inp) {
    const m = int(inp, "mod", 1n, U32, "法 Mod"), a = int(inp, "a", VLO, VHI, "a"), b = int(inp, "b", VLO, VHI, "b");
    const e = int(inp, "exponent", VLO, VHI, "指数 e");
    const {steps, emit} = recorder(), res = {};
    const show = (hot, extra = []) => [...ring(m, hot), ...extra, results(`StaticModInt<${m}> の値`, STATIC_LABELS, res)];
    emit("入力", `法 Mod = ${m}（テンプレート引数。1〜2^32 − 1 で、合成数でもかまいません）。値は 0〜Mod − 1 の代表元（uint32）で持ちます。a = ${a}、b = ${b}、指数 e = ${e}。`,
      {Mod: m}, show([]));
    const na = normalize(a, m), nb = normalize(b, m), x = na.value, y = nb.value;
    res.a = x; res.b = y;
    emit("Mint(a)・Mint(b)：正規化", `${normText("a", a, m, na)}。${normText("b", b, m, nb)}。どの整数型からでも、__int128 に広げて % を取ります（detail::normalize_modint）。`,
      {"a.val()": x, "b.val()": y}, show([x, y]));
    const sum = x + y;
    res.sum = sum >= m ? sum - m : sum;
    emit("a + b", `sum = ${x} + ${y} = ${sum}（uint64 で足すので溢れません）。${sum >= m ? `Mod 以上なので Mod を引いて ${res.sum}` : "Mod 未満なのでそのまま"}。`, {sum: res.sum}, show([x, y, res.sum]));
    const diff = x + m - y;
    res.difference = diff >= m ? diff - m : diff;
    emit("a − b", `${x} + ${m} − ${y} = ${diff}（先に Mod を足すので負になりません）。${diff >= m ? `Mod 以上なので Mod を引いて ${res.difference}` : "Mod 未満なのでそのまま"}。`,
      {difference: res.difference}, show([x, y, res.difference]));
    res.product = x * y % m;
    emit("a · b", `64 ビットの積 ${x} · ${y} = ${x * y} を Mod で割った余り ${res.product}（どちらも 2^32 未満なので、積は 2^64 未満に収まります）。`, {product: res.product}, show([x, y, res.product]));
    const pw = attempt(() => powTrace(x, e, (p, q) => p * q % m, 1n % m));
    res.power = outcome(pw, r => r.value);
    emit(`a.pow(${e})`, powText(pw, `a^${e}`), {power: res.power},
      show(pw.ok ? [pw.value.value] : [], pw.ok ? [table("pow の記録", POW_COLS, pw.value.rows, {hot: H.last(pw.value.rows)})] : []));
    const iv = invTrace(y, m);
    res.inverse = iv.inv === null ? "なし（nullopt）" : iv.inv;
    emit("b.inv()", invText(y, m, iv), {inverse: res.inverse}, show(iv.inv === null ? [y] : [y, iv.inv], [table("拡張互除法（mod_inverse）", EG_COLS, iv.rows, {empty: "割る回数は 0 回です。"})]));
    res.quotient = iv.inv === null ? "domain_error" : x * iv.inv % m;
    emit("a / b", iv.inv === null ? "b に逆元がないので、a / b は domain_error を投げます。" : `a / b = a · b.inv() = ${x} · ${iv.inv} を Mod で割った余り ${res.quotient}。`,
      {quotient: res.quotient}, show(iv.inv === null ? [x] : [x, res.quotient]));
    emit("結果", `a = ${x}、b = ${y}、a + b = ${res.sum}、a − b = ${res.difference}、a · b = ${res.product}、a^e = ${res.power}、b.inv() = ${res.inverse}、a / b = ${res.quotient}。`, {}, show([]));
    return {steps, result: Object.fromEntries(Object.keys(STATIC_LABELS).map(k => [k, s(res[k])])),
      raw: [x, y, res.sum, res.difference, res.product, res.power, iv.inv === null ? "none" : iv.inv, res.quotient].join(" ")};
  }

  // ================================ DynamicModInt ================================
  const barrettR = m => (m > 1n ? U64 / m + 1n : 0n);
  function barrettReduce(x, m, r) {
    if (m === 1n) return {q: 0n, product: 0n, fix: false, value: 0n};
    const q = (x * r) >> 64n, product = q * m, fix = product > x;
    return {q, product, fix, value: fix ? x + m - product : x - product};
  }
  const DYN_LABELS = {a: "a.val()", a_pow: "a.pow(e)", b_pow: "B(value).pow(e)", set_mod: "A::set_mod(next)", a_after: "その後の a.val()", fresh: "A(value)（新しい法で作り直す）"};
  function dynamicModint(inp) {
    const modA = int(inp, "modA", 1n, U32, "A の法"), modB = int(inp, "modB", 1n, U32, "B の法"), next = int(inp, "next", 0n, U32, "あとで設定する A の法");
    const v = int(inp, "value", VLO, VHI, "値"), e = int(inp, "exponent", VLO, VHI, "指数 e");
    const {steps, emit} = recorder(), res = {};
    const ids = [{name: "A = DynamicModInt<0>", mod: 998244353n, generation: 0n}, {name: "B = DynamicModInt<1>", mod: 998244353n, generation: 0n}];
    const made = [];
    const stat = hot => table("Id ごとの静的な状態", ["型", "法 mod()", "reciprocal（Barrett）", "世代 generation_"], ids.map(d => [d.name, s(d.mod), s(barrettR(d.mod)), s(d.generation)]), {hot});
    const vals = hot => table("作った値", ["値", "value_", "作ったときの世代", "使えるか"], made.map(w => [w.name, s(w.value), s(w.generation), w.generation === ids[w.id].generation ? "使える" : "使えない（logic_error）"]),
      {hot, empty: "まだ値を作っていません。"});
    const show = (hs, hv) => [stat(hs), vals(hv), results("求めた値", DYN_LABELS, res)];
    const setMod = (id, m) => {
      ids[id].mod = m;
      ++ids[id].generation;
    };
    emit("初期状態", "DynamicModInt<Id> は Id ごとに static な BarrettReduction（法）と世代の番号を持ちます。法の既定は 998244353、世代は 0 です。値は作ったときの世代を覚えていて、使うたびに今の世代と比べます。",
      {}, show([], []));
    setMod(0, modA);
    emit(`A::set_mod(${modA})`, `先に BarrettReduction next(${modA}) を作り（reciprocal = ⌊(2^64 − 1) / ${modA}⌋ + 1 = ${barrettR(modA)}${modA === 1n ? "。法 1 では 0" : ""}）、それから法を入れ替えて世代を 0 → 1 に進めます。`,
      {"A::mod()": modA}, show([0], []));
    setMod(1, modB);
    emit(`B::set_mod(${modB})`, "B は別の Id なので、A の法と世代には影響しません。", {"B::mod()": modB}, show([1], []));
    const na = normalize(v, modA);
    made.push({name: "a（A）", id: 0, value: na.value, generation: ids[0].generation});
    res.a = na.value;
    emit(`A a = ${v}`, `${normText("value", v, modA, na)}。a は世代 ${ids[0].generation} で作られたことを覚えます。`, {"a.val()": na.value}, show([0], [0]));
    const mulOf = m => { const r = barrettR(m); return (p, q) => barrettReduce(p * q, m, r).value; };
    const pa = attempt(() => powTrace(na.value, e, mulOf(modA), 1n % modA));
    res.a_pow = outcome(pa, r => r.value);
    emit(`a.pow(${e})`, `${powText(pa, `a^${e}`)}掛け算はどれも Barrett 法（BarrettReduction::multiply）で余りを取ります。`, {"a.pow(e)": res.a_pow},
      [...show([0], [0]), ...(pa.ok ? [table("pow の記録（mod " + modA + "）", POW_COLS, pa.value.rows)] : [])]);
    const nb = normalize(v, modB);
    made.push({name: "B(value)", id: 1, value: nb.value, generation: ids[1].generation});
    const pb = attempt(() => powTrace(nb.value, e, mulOf(modB), 1n % modB));
    res.b_pow = outcome(pb, r => r.value);
    emit(`B(${v}).pow(${e})`, `${normText("value", v, modB, nb)}。${powText(pb, `B の値の ${e} 乗`)}`, {"B(value).pow(e)": res.b_pow},
      [...show([1], [1]), ...(pb.ok ? [table("pow の記録（mod " + modB + "）", POW_COLS, pb.value.rows)] : [])]);
    if (next === 0n) {
      res.set_mod = "invalid_argument";
      emit("A::set_mod(0)", "BarrettReduction next(0) を作るところで invalid_argument を投げます。法と世代を入れ替える前に失敗するので、A の法も世代もそのままで、a はまだ使えます。",
        {}, show([0], [0]));
    } else {
      setMod(0, next);
      res.set_mod = "ok";
      emit(`A::set_mod(${next})`, `法を ${next} にして世代を ${ids[0].generation - 1n} → ${ids[0].generation} に進めます${next === modA ? "（同じ法を設定し直しても世代は進みます）" : ""}。これより前に作った A の値はすべて使えなくなります。`,
        {"A::mod()": next}, show([0], [0]));
    }
    const stale = made[0].generation !== ids[0].generation;
    res.a_after = stale ? "logic_error" : made[0].value;
    emit("a.val()", stale ? `a が作られた世代 ${made[0].generation} と今の世代 ${ids[0].generation} が違うので、check() が logic_error（dynamic modint used after set_mod）を投げます。古い法の値を新しい法で使う誤りを見つけるためです。`
      : `世代が変わっていないので、a.val() = ${made[0].value} をそのまま返します。`, {"a.val()": res.a_after}, show([0], [0]));
    const nf = normalize(v, ids[0].mod);
    made.push({name: "A(value)（作り直し）", id: 0, value: nf.value, generation: ids[0].generation});
    res.fresh = nf.value;
    emit(`A(${v})：作り直す`, `今の法 ${ids[0].mod} で作り直すと ${nf.value}（世代 ${ids[0].generation}）。`, {fresh: nf.value}, show([0], [2]));
    emit("結果", `a = ${res.a}、a^e = ${res.a_pow}、B の値^e = ${res.b_pow}、set_mod は ${res.set_mod}、その後の a.val() は ${res.a_after}、作り直した値は ${res.fresh}。`, {}, show([], []));
    return {steps, result: Object.fromEntries(Object.keys(DYN_LABELS).map(k => [k, s(res[k])])),
      raw: [res.a, res.a_pow, res.b_pow, res.set_mod, res.a_after, res.fresh].join(" ")};
  }

  // ================================ BarrettReduction ================================
  function barrett(inp) {
    const m = int(inp, "mod", 0n, U32, "法 m"), xs = ints(inp, "values", {min: 1, max: 10, lo: 0n, hi: U64, name: "reduce する値"});
    const a = int(inp, "a", 0n, U32, "a"), b = int(inp, "b", 0n, U32, "b");
    if (m === 0n) raise("invalid_argument", "BarrettReduction の法が 0 です");
    const r = barrettR(m), {steps, emit} = recorder(), rows = [], out = [];
    const COLS = ["x", "q = ⌊x·r / 2^64⌋", "本当の商 ⌊x / m⌋", "q·m", "補正", "x mod m"];
    const record = x => {
      const t = barrettReduce(x, m, r);
      rows.push([s(x), s(t.q), s(x / m), s(t.product), m === 1n ? "（法 1 は 0）" : t.fix ? `q·m > x なので x + m − q·m` : "x − q·m", s(t.value)]);
      return t;
    };
    const tab = () => table("reduce の記録", COLS, rows, {hot: H.last(rows), empty: "まだ reduce していません。"});
    emit("BarrettReduction(m)", m === 1n ? "法 1 では、どんな値の余りも 0 なので reciprocal は使いません（0 のまま）。"
      : `reciprocal r = ⌊(2^64 − 1) / ${m}⌋ + 1 = ${r} を前もって求めます。${(m & (m - 1n)) === 0n ? "m が 2 の冪なので r = 2^64 / m ちょうどで、q はいつも本当の商です。" : "r は 2^64 / m の切り上げなので、q = ⌊x·r / 2^64⌋ は本当の商か、それより 1 大きい値です。"}`,
      {m, reciprocal: r}, [tab()]);
    for (const x of xs) {
      const t = record(x);
      out.push(t.value);
      emit(`reduce(${x})`, m === 1n ? "法 1 なので 0 を返します。" : `128 ビットの積 x·r の上位 64 ビットが q = ${t.q}（割り算を使いません）。本当の商は ${x / m}。${t.fix ? `q·m = ${t.product} が x を超えた（q が 1 大きい）ので、x + m − q·m = ${t.value}。` : `q·m = ${t.product} ≤ x なので、x − q·m = ${t.value}。`}`,
        {[`reduce(${x})`]: t.value}, [tab()]);
    }
    const t = record(a * b);
    emit(`multiply(${a}, ${b})`, `a·b = ${a * b}（2^64 未満）を reduce します。結果は ${t.value}。`, {multiply: t.value}, [tab()]);
    emit("結果", `reduce の結果は ${out.join(", ")}、multiply(${a}, ${b}) = ${t.value}。どれも x % m と同じ値です。`, {}, [tab()]);
    return {steps, result: {reciprocal: s(r), reduce: out.join(" "), multiply: s(t.value)}, raw: `${r} ${out.join(" ")} ${t.value}`};
  }

  // ================================ Montgomery ================================
  const MONT_LABELS = {r: "r = 2^64 mod m", r2: "r² mod m", negative_inverse: "negative_inverse_（−m⁻¹ mod 2^64）", a_encoded: "a の内部表現 a·r mod m", b_encoded: "b の内部表現",
    sum: "a + b", difference: "a − b", product_encoded: "multiply_encoded の結果", product: "a · b", power: "base.pow(e)"};
  function montgomery(inp) {
    const m = int(inp, "mod", 0n, U64, "法 m"), a = int(inp, "a", VLO, VHI, "a"), b = int(inp, "b", VLO, VHI, "b");
    const base = int(inp, "base", VLO, VHI, "base"), e = int(inp, "exponent", VLO, VHI, "指数 e");
    if (!(m & 1n) || m >= 1n << 63n) raise("invalid_argument", `法 ${m} は奇数かつ 2^63 未満でなければなりません`);
    const {steps, emit} = recorder(), res = {}, red = [];
    let ninv = 1n;
    const nrows = [];
    const goodBits = w => { const t = (m * w - 1n) & MASK; if (!t) return 64; let k = 0; while (!((t >> BigInt(k)) & 1n)) ++k; return k; };
    for (let i = 1; i <= 6; ++i) {
      ninv = ninv * ((2n - m * ninv) & MASK) & MASK;
      nrows.push([s(i), s(ninv), s((m * ninv) & MASK), `${goodBits(ninv)} ビット`]);
    }
    const inv = ninv;
    ninv = (-ninv) & MASK;
    const r = (1n << 64n) % m, r2 = r * r % m;
    res.r = r; res.r2 = r2; res.negative_inverse = ninv;
    const step = v => { const multiple = (v & MASK) * ninv & MASK, t = (v + multiple * m) >> 64n; return {multiple, t, value: t >= m ? t - m : t}; };
    const redc = (v, what) => {
      const {multiple, t, value} = step(v);
      red.push([what, s(v), s(multiple), s(t), s(value)]);
      return value;
    };
    const RED_COLS = ["呼び出し", "v", "multiple = (v mod 2^64)·n′ mod 2^64", "t = (v + multiple·m) / 2^64", "結果（t ≥ m なら − m）"];
    const redTable = () => table("reduce_unchecked の記録", RED_COLS, red, {hot: H.last(red), empty: "まだ reduce していません。"});
    const show = extra => [redTable(), ...extra, results("値", MONT_LABELS, res)];
    emit("MontgomeryReduction64(m)", `R = 2^64 として、m·n ≡ 1（mod 2^64）となる n を Newton 法 n ← n·(2 − m·n) で求めます。1 回ごとに正しい下位ビットが倍になり、6 回で 64 ビットです（n = ${inv}）。negative_inverse_ = −n = ${ninv}。r = 2^64 mod m = ${r}、r² mod m = ${r2}。`,
      {negative_inverse: ninv, r, r2}, show([table("m⁻¹ mod 2^64 の Newton 法", ["回", "n", "m·n mod 2^64", "正しい下位ビット"], nrows)]));
    const na = normalize(a, m), nb = normalize(b, m);
    const A = redc(na.value * r2, `encode(${na.value})`), B = redc(nb.value * r2, `encode(${nb.value})`);
    res.a_encoded = A; res.b_encoded = B;
    emit("Mint(a)・Mint(b)：encode", `${normText("a", a, m, na)}、${normText("b", b, m, nb)}。encode(x) = reduce(x·r²) = x·r mod m（Montgomery 表現）で持ちます。reduce(v) は v·2^−64 mod m を、割り算の代わりに「v に m の倍数を足して下位 64 ビットを 0 にし、64 ビット右にずらす」ことで求めます。`,
      {a_encoded: A, b_encoded: B}, show([]));
    const dec = X => redc(X, `decode(${X})`);
    const sumE = A + B >= m ? A + B - m : A + B;
    res.sum = dec(sumE);
    const diffE = A >= B ? A - B : m - (B - A);
    res.difference = dec(diffE);
    emit("a + b・a − b", `足し算と引き算は Montgomery 表現のまま行えます：${A} + ${B}${A + B >= m ? " − m" : ""} = ${sumE}、${A >= B ? `${A} − ${B}` : `m − (${B} − ${A})`} = ${diffE}。val() で decode（reduce をもう 1 回）すると ${res.sum} と ${res.difference}。`,
      {sum: res.sum, difference: res.difference}, show([]));
    const P = redc(A * B, `multiply_encoded(${A}, ${B})`);
    res.product_encoded = P;
    res.product = dec(P);
    emit("a · b", `multiply_encoded(A, B) = reduce(A·B) = (a·r)(b·r)·r⁻¹ = a·b·r mod m なので、積も Montgomery 表現のままです（${P}）。decode すると ${res.product}。`,
      {product_encoded: P, product: res.product}, show([]));
    const nbse = normalize(base, m), X = redc(nbse.value * r2, `encode(${nbse.value})`), one = step(r2).value;
    const pw = attempt(() => powTrace(X, e, (p, q) => step(p * q).value, one, Y => s(step(Y).value)));
    res.power = pw.ok ? dec(pw.value.value) : pw.kind;
    emit(`base.pow(${e})`, `${powText(pw, `${nbse.value}^${e}`)}掛け算はどれも multiply_encoded（表は decode した値で示します）。`, {power: res.power},
      show(pw.ok ? [table("pow の記録（decode した値）", POW_COLS, pw.value.rows, {hot: H.last(pw.value.rows)})] : []));
    emit("結果", `a · b = ${res.product}、a + b = ${res.sum}、a − b = ${res.difference}、base^e = ${res.power}。内部表現は a·r mod m（r = 2^64 mod m）です。`, {}, show([]));
    return {steps, result: Object.fromEntries(Object.keys(MONT_LABELS).map(k => [k, s(res[k])])),
      raw: [ninv, r, r2, A, B, res.sum, res.difference, P, res.product, res.power].join(" ")};
  }

  // ================================ ModInt61 ================================
  function mul61(x, y) {
    const product = x * y, low = product & P61, high = product >> 61n, sum = low + high;
    return {product, low, high, sum, value: sum >= P61 ? sum - P61 : sum};
  }
  const add61 = (x, y) => (x + y >= P61 ? x + y - P61 : x + y);
  const sub61 = (x, y) => (x >= y ? x - y : P61 - (y - x));
  const foldText = f => `128 ビットの積 ${f.product} を、下位 61 ビット ${f.low} と上位 ${f.high}（積 >> 61）に分けて足すと ${f.sum}${f.sum >= P61 ? `。p 以上なので p を引いて ${f.value}` : ""}（2^61 ≡ 1 mod p なので、上位は 1 倍して足せばよい）`;
  function modint61(inp) {
    const str = text(inp, "text", {max: 24, name: "文字列"});
    if (!/^[\x20-\x7e]*$/.test(str)) fail("文字列は ASCII の印字できる文字（空白を含む）にしてください。");
    const n = str.length, base = int(inp, "base", VLO, VHI, "base");
    const rg = ints(inp, "ranges", {min: 4, max: 4, lo: 0n, hi: BigInt(n), name: "2 つの区間 l1 r1 l2 r2"}).map(Number);
    if (rg[0] > rg[1] || rg[2] > rg[3]) fail("区間は l ≤ r にしてください（[l, r) の半開区間）。");
    const a = int(inp, "a", VLO, VHI, "a"), b = int(inp, "b", VLO, VHI, "b");
    const {steps, emit} = recorder();
    const B = normalize(base, P61).value, prefix = [0n], power = [1n];
    const tab = hot => table("prefix と power", ["i", "文字（バイト + 1）", "prefix[i]", "power[i]"],
      prefix.map((p, i) => [s(i), i ? `'${str[i - 1]}'（${str.charCodeAt(i - 1) + 1}）` : "—", s(p), s(power[i])]), {hot});
    emit("入力", `p = 2^61 − 1 を法とする ModInt61 で、C++ の使用例と同じローリングハッシュを作ります。base = ${base}${B !== base ? ` → ${B}` : ""}。prefix[i + 1] = prefix[i]·base + (文字のバイト + 1)、power[i + 1] = power[i]·base。`,
      {base: B}, [tab([0])]);
    for (let i = 0; i < n; ++i) {
      const f = mul61(prefix[i], B), c = BigInt(str.charCodeAt(i));
      prefix.push(add61(add61(f.value, c), 1n));
      power.push(mul61(power[i], B).value);
      emit(`${i} 文字目 '${str[i]}'`, `prefix[${i}]·base：${foldText(f)}。それに ${c} + 1 を足して prefix[${i + 1}] = ${prefix[i + 1]}。power[${i + 1}] = ${power[i + 1]}。`,
        {[`prefix[${i + 1}]`]: prefix[i + 1]}, [tab([i + 1])]);
    }
    const hash = (l, r) => {
      const f = mul61(prefix[l], power[r - l]);
      return {f, value: sub61(prefix[r], f.value)};
    };
    const h1 = hash(rg[0], rg[1]), h2 = hash(rg[2], rg[3]);
    const hText = (l, r, h) => `hash(${l}, ${r}) = prefix[${r}] − prefix[${l}]·power[${r - l}]。掛け算は ${foldText(h.f)}。引き算は ${prefix[r] >= h.f.value ? "そのまま" : "負になるので p − (差)"} で ${h.value}。`;
    emit(`hash(${rg[0]}, ${rg[1]})`, hText(rg[0], rg[1], h1), {hash1: h1.value}, [tab([rg[0], rg[1]])]);
    emit(`hash(${rg[2]}, ${rg[3]})`, hText(rg[2], rg[3], h2), {hash2: h2.value}, [tab([rg[2], rg[3]])]);
    const eq = h1.value === h2.value;
    const sub1 = str.slice(rg[0], rg[1]), sub2 = str.slice(rg[2], rg[3]);
    emit("ハッシュを比べる", `${h1.value} ${eq ? "=" : "≠"} ${h2.value}。部分文字列は「${sub1}」と「${sub2}」${sub1 === sub2 ? "で同じです" : "で違います"}。${eq && sub1 !== sub2 ? "違う文字列でハッシュが一致しました（衝突）。" : ""}ハッシュの一致は文字列が同じことを保証しません（違う文字列が一致する確率は、乱択の base で 1 回あたり約 n / 2^61）。`,
      {equal: eq ? 1 : 0}, [tab([rg[0], rg[1], rg[2], rg[3]])]);
    const x = normalize(a, P61).value, y = normalize(b, P61).value, f = mul61(x, y);
    emit("a · b", `Mint(${a}) = ${x}、Mint(${b}) = ${y}。${foldText(f)}。割り算を使わずに余りが求まります。`, {product: f.value},
      [vars("掛け算の畳み込み", [["x", s(x)], ["y", s(y)], ["x·y（128 ビット）", s(f.product)], ["下位 61 ビット", s(f.low)], ["上位（>> 61）", s(f.high)], ["和", s(f.sum)], ["結果", s(f.value)]], {hot: [6]})]);
    return {steps, result: {hash1: s(h1.value), hash2: s(h2.value), equal: eq ? "1（一致）" : "0（不一致）", product: s(f.value)},
      raw: `${h1.value} ${h2.value} ${eq ? 1 : 0} ${f.value}`};
  }

  // ================================ safe_integer ================================
  const TYPES = {int8: ["std::int8_t", 8, true], uint8: ["std::uint8_t", 8, false], int16: ["std::int16_t", 16, true], uint16: ["std::uint16_t", 16, false],
    int32: ["int", 32, true], uint32: ["unsigned", 32, false], int64: ["long long", 64, true], uint64: ["unsigned long long", 64, false],
    int128: ["__int128_t", 128, true], uint128: ["__uint128_t", 128, false]};
  const SAFE_KEYS = ["checked_add", "checked_sub", "checked_mul", "saturating_add", "saturating_sub", "saturating_mul", "floor_div", "ceil_div", "add_leq", "multiply_leq", "infinity_add"];
  function safeInteger(inp) {
    const t = TYPES[inp.type];
    if (!t) fail("型を選んでください。");
    const [cname, bits, signed] = t, W = BigInt(bits);
    const lo = signed ? -(1n << (W - 1n)) : 0n, hi = signed ? (1n << (W - 1n)) - 1n : (1n << W) - 1n;
    const a = int(inp, "a", lo, hi, "a"), b = int(inp, "b", lo, hi, "b"), limit = int(inp, "limit", lo, hi, "limit"), inf = int(inp, "infinity", lo, hi, "infinity");
    const fits = v => v >= lo && v <= hi;
    const {steps, emit} = recorder(), res = {};
    const show = (extra = []) => [...extra, vars("結果", SAFE_KEYS.filter(k => k in res).map(k => [k, s(res[k])]))];
    emit("型と範囲", `T = ${cname}：${bound(lo)}〜${bound(hi)}。a = ${a}、b = ${b}、limit = ${limit}、infinity = ${inf}。どの関数も、数学の値を求めてから型に収まるかを調べ、途中で溢れないように書かれています。`,
      {lowest: lo, max: hi}, show());
    const math = {add: a + b, sub: a - b, mul: a * b}, sym = {add: "+", sub: "−", mul: "·"};
    const rows = [];
    for (const k of ["add", "sub", "mul"]) {
      res[`checked_${k}`] = fits(math[k]) ? math[k] : "nullopt";
      rows.push([`checked_${k}`, `${a} ${sym[k]} ${b} = ${math[k]}`, fits(math[k]) ? "収まる" : math[k] > hi ? "max を超える" : "lowest を下回る", s(res[`checked_${k}`])]);
    }
    emit("checked_add・checked_sub・checked_mul", "__builtin_add_overflow などで、数学の値が T に収まれば値を、収まらなければ nullopt を返します。",
      {}, show([table("checked の判定", ["関数", "数学の値", "T に収まるか", "返り値"], rows)]));
    const sat = {add: b < 0n ? lo : hi, sub: b < 0n ? hi : lo, mul: (a < 0n) !== (b < 0n) ? lo : hi};
    const rule = {add: "b < 0 なら lowest、そうでなければ max", sub: "b < 0 なら max、そうでなければ lowest", mul: "a と b の符号が違えば lowest、同じなら max"};
    const srows = [];
    for (const k of ["add", "sub", "mul"]) {
      res[`saturating_${k}`] = fits(math[k]) ? math[k] : sat[k];
      srows.push([`saturating_${k}`, s(res[`checked_${k}`]), rule[k], s(res[`saturating_${k}`])]);
    }
    emit("saturating_add・saturating_sub・saturating_mul", "checked が nullopt のとき、溢れた向きの端（lowest か max）に張り付けます。向きは数学の値を見ず、引数の符号だけで決まります。",
      {}, show([table("saturating の判定", ["関数", "checked の結果", "溢れたときの値", "返り値"], srows)]));
    const div = attempt(() => {
      if (b === 0n) raise("invalid_argument", "0 で割っています（division by zero）");
      if (signed && a === lo && b === -1n) raise("overflow_error", `${bound(lo)} / −1 は T に収まりません（integer quotient out of range）`);
      const q = a / b, r = a % b;
      return {q, r, floor: q - (r !== 0n && (a < 0n) !== (b < 0n) ? 1n : 0n), ceil: q + (r !== 0n && (a < 0n) === (b < 0n) ? 1n : 0n)};
    });
    res.floor_div = outcome(div, d => d.floor);
    res.ceil_div = outcome(div, d => d.ceil);
    emit("floor_div・ceil_div", div.ok ? `C++ の a / b は 0 の方へ切り捨てるので q = ${div.value.q}、r = a % b = ${div.value.r}。余りが 0 でなく、a と b の符号が違えば（真の商が負）floor は q − 1、同じなら（真の商が正）ceil は q + 1 です。floor = ${div.value.floor}、ceil = ${div.value.ceil}。`
      : div.why + `。floor_div・ceil_div は ${div.kind} を投げます。`, {floor_div: res.floor_div, ceil_div: res.ceil_div}, show());
    const leq = attempt(() => {
      if (a < 0n || b < 0n || limit < 0n) raise("invalid_argument", "add_leq・multiply_leq の a・b・limit に負の値があります（nonnegative inputs required）");
      return {add: a <= limit && b <= limit - a, mul: b === 0n || a <= limit / b};
    });
    res.add_leq = outcome(leq, l => l.add);
    res.multiply_leq = outcome(leq, l => l.mul);
    emit("add_leq・multiply_leq", leq.ok ? `a + b ≤ limit を「a ≤ limit かつ b ≤ limit − a」（${a <= limit ? `b ≤ ${limit - a}` : "a > limit"}）で、a·b ≤ limit を「b = 0 か a ≤ ⌊limit / b⌋」（${b === 0n ? "b = 0" : `a ≤ ${limit / b}`}）で調べるので、和や積を作らず溢れません。数学の値は a + b = ${a + b}、a·b = ${a * b}。`
      : leq.why + "。", {add_leq: res.add_leq, multiply_leq: res.multiply_leq}, show());
    const ia = attempt(() => {
      if (a < 0n || b < 0n || inf < 0n || a > inf || b > inf) raise("invalid_argument", "infinity_add は 0 ≤ a, b ≤ infinity が必要です（invalid infinity addition operands）");
      return a >= inf - b ? inf : a + b;
    });
    res.infinity_add = outcome(ia);
    emit("infinity_add", ia.ok ? `min(a + b, infinity) を「a ≥ infinity − b なら infinity」で求めます（${a} ${a >= inf - b ? "≥" : "<"} ${inf - b}）。infinity は吸収する値（∞ + 何か = ∞）として使えます。結果は ${ia.value}。`
      : ia.why + "。", {infinity_add: res.infinity_add}, show());
    const raw = SAFE_KEYS.map(k => (res[k] === true ? 1 : res[k] === false ? 0 : res[k])).join(" ");
    emit("結果", SAFE_KEYS.map(k => `${k} = ${res[k]}`).join("、") + "。", {}, show());
    return {steps, result: Object.fromEntries(SAFE_KEYS.map(k => [k, s(res[k])])), raw};
  }

  // ================================ BigInt ================================
  const digitOf = c => (c >= "0" && c <= "9" ? c.charCodeAt(0) - 48 : c >= "a" && c <= "f" ? c.charCodeAt(0) - 87 : c >= "A" && c <= "F" ? c.charCodeAt(0) - 55 : 16);
  // BigInt::parse：符号、16 進なら 0x、9 桁（16 進は 8 桁）ずつ value = value·factor + まとまり
  function parseBig(t, base) {
    let pos = 0;
    const negative = t.length > 0 && t[0] === "-";
    if (t.length && (t[0] === "+" || negative)) ++pos;
    let prefix = false;
    if (base === 16 && t.length - pos >= 2 && t[pos] === "0" && (t[pos + 1] === "x" || t[pos + 1] === "X")) { pos += 2; prefix = true; }
    if (pos === t.length) raise("invalid_argument", `「${t}」には数字がありません（empty BigInt digits）`);
    const width = base === 10 ? 9 : 8, B = BigInt(base), chunks = [];
    let value = 0n;
    while (pos < t.length) {
      const count = Math.min(width, t.length - pos), start = pos;
      let chunk = 0n, factor = 1n;
      for (let i = 0; i < count; ++i) {
        const c = t[pos++], d = digitOf(c);
        if (d >= base) raise("invalid_argument", `「${c}」は ${base} 進の数字ではありません（invalid BigInt digit）`);
        chunk = chunk * B + BigInt(d); factor *= B;
      }
      value = value * factor + chunk;
      chunks.push([t.slice(start, pos), s(chunk), `${base}^${count}`, s(value)]);
    }
    return {value: negative ? -value : value, negative, prefix, chunks};
  }
  const hex = v => (v < 0n ? "-" : "") + abs(v).toString(16);
  const BIG_LABELS = {a: "a", a_hex: "a.to_string(16)", b: "b", sum: "a + b", difference: "a − b", product: "a · b", quotient: "divmod の商", remainder: "divmod の余り", gcd: "gcd(a, b)", lcm: "lcm(a, b)"};
  function bigInteger(inp) {
    const at = text(inp, "a", {max: 80, name: "a"}), bt = text(inp, "b", {max: 80, name: "b"});
    const base = inp.base === "16" || inp.base === 16 ? 16 : inp.base === "10" || inp.base === 10 ? 10 : fail("a の基数は 10 か 16 にしてください。");
    const {steps, emit} = recorder(), res = {};
    const show = (extra = []) => [...extra, results("値", BIG_LABELS, res)];
    const pa = parseBig(at, base);
    res.a = pa.value;
    emit(`BigInt("${at}", ${base})：読み取り`, `${pa.negative ? "先頭の - で負、" : ""}${pa.prefix ? "0x を読み飛ばし、" : ""}数字を ${base === 10 ? 9 : 8} 桁ずつのまとまりにして value = value·factor + まとまり で取り込みます（10 進を 9 桁ずつ読むのは、Boost が先頭の 0 を 8 進と読むのを避けるためです）。a = ${pa.value}。`,
      {a: pa.value}, show([table("読み取りの記録", ["まとまり", "値", "factor", "value"], pa.chunks, {hot: H.last(pa.chunks)})]));
    const pb = parseBig(bt, 10);
    res.b = pb.value;
    const a = pa.value, b = pb.value;
    emit(`BigInt("${bt}")：読み取り`, `b = ${b}（10 進）。`, {b}, show([table("読み取りの記録", ["まとまり", "値", "factor", "value"], pb.chunks, {hot: H.last(pb.chunks)})]));
    res.sum = a + b; res.difference = a - b; res.product = a * b;
    emit("a + b・a − b・a · b", `桁数に上限のない整数（boost::multiprecision::cpp_int）なので溢れません。a·b は ${s(a * b).replace("-", "").length} 桁です。`, {}, show());
    const dm = attempt(() => { if (!b) raise("domain_error", "0 で割っています（BigInt division by zero）"); return [a / b, a % b]; });
    res.quotient = outcome(dm, d => d[0]); res.remainder = outcome(dm, d => d[1]);
    emit("divmod(a, b)", dm.ok ? `商は 0 の方へ切り捨てて ${dm.value[0]}、余りは a − 商·b = ${dm.value[1]}（余りの符号は a と同じ。C++ の整数の / と % と同じ規則です）。`
      : "b = 0 なので divmod・/・% は domain_error を投げます。", {quotient: res.quotient, remainder: res.remainder}, show());
    const grows = [];
    let x = abs(a), y = abs(b);
    while (y) { grows.push([s(x), s(y), s(x % y)]); [x, y] = [y, x % y]; }
    res.gcd = x;
    emit("gcd(a, b)", `絶対値の最大公約数（0 以上）。図は互除法で示します（Boost の gcd は別の方法ですが、値は同じです）。gcd = ${x}。`, {gcd: x},
      show([table("互除法", ["x", "y", "x mod y"], grows, {empty: "b = 0 なので gcd = |a|。"})]));
    res.lcm = !a || !b ? 0n : abs(a / x * b);
    emit("lcm(a, b)", !a || !b ? "どちらかが 0 なので lcm = 0。" : `|(a / gcd)·b| = ${res.lcm}（先に割るので途中の値が小さく済みます）。`, {lcm: res.lcm}, show());
    res.a_hex = hex(a);
    emit("a.to_string(16)", `16 進は小文字で、負なら先頭に - を付けます：${res.a_hex}。`, {a_hex: res.a_hex}, show());
    return {steps, result: Object.fromEntries(Object.keys(BIG_LABELS).map(k => [k, s(res[k])])),
      raw: [res.a, res.a_hex, res.b, res.sum, res.difference, res.product, res.quotient, res.remainder, res.gcd, res.lcm].join(" ")};
  }

  // ================================ BigRational ================================
  // BigRational(n, d)：分母 0 は domain_error、分母を正に、gcd で割る
  function makeRational(n, d) {
    if (d === 0n) raise("domain_error", "分母が 0 です（BigRational zero denominator）");
    const flipped = d < 0n;
    if (flipped) { n = -n; d = -d; }
    const g = gcd(n, d);
    return {n: n / g, d: d / g, g, flipped, raw: [n, d]};
  }
  const rstr = q => `${q.n}/${q.d}`;
  function parseRational(t) {
    const slash = t.indexOf("/");
    if (slash < 0) return {...makeRational(parseBig(t, 10).value, 1n), text: [t, "1"]};
    return {...makeRational(parseBig(t.slice(0, slash), 10).value, parseBig(t.slice(slash + 1), 10).value), text: [t.slice(0, slash), t.slice(slash + 1)]};
  }
  const normText2 = q => `${q.flipped ? "分母が負なので分子と分母の符号を反転、" : ""}gcd = ${q.g} で割って ${rstr(q)}`;
  const RAT_LABELS = {a: "a", b: "b", sum: "a + b", difference: "a − b", product: "a · b", quotient: "a / b", less: "a < b", equal: "a == b"};
  function bigRational(inp) {
    const at = text(inp, "a", {max: 80, name: "a"}).trim(), bt = text(inp, "b", {max: 80, name: "b"}).trim();
    const {steps, emit} = recorder(), res = {}, rows = [];
    const show = () => [table("正規化の記録", ["計算", "正規化前（分子 / 分母）", "gcd", "結果"], rows, {hot: H.last(rows)}), results("値", RAT_LABELS, res)];
    const A = parseRational(at);
    rows.push([`parse("${at}")`, `${A.raw[0]} / ${A.raw[1]}`, s(A.g), rstr(A)]);
    res.a = rstr(A);
    emit(`BigRational::parse("${at}")`, `/ で分けて分子「${A.text[0]}」と分母「${A.text[1]}」を BigInt として読み、${normText2(A)}。どの値もこの既約な形（分母 > 0、gcd = 1、0 は 0/1）で持つので、== は分子と分母の比較で済みます。`,
      {a: res.a}, show());
    const Bq = parseRational(bt);
    rows.push([`parse("${bt}")`, `${Bq.raw[0]} / ${Bq.raw[1]}`, s(Bq.g), rstr(Bq)]);
    res.b = rstr(Bq);
    emit(`BigRational::parse("${bt}")`, `${normText2(Bq)}。`, {b: res.b}, show());
    const add = (x, y, label) => {
      const g = gcd(x.d, y.d), left = x.d / g, right = y.d / g, q = makeRational(x.n * right + y.n * left, left * y.d);
      rows.push([label, `${x.n * right + y.n * left} / ${left * y.d}`, s(q.g), rstr(q)]);
      return {q, g, left, right};
    };
    const S = add(A, Bq, "a + b");
    res.sum = rstr(S.q);
    emit("a + b", `分母の gcd = ${S.g} で通分します：分子 = ${A.n}·${S.right} + ${Bq.n}·${S.left}、分母 = ${S.left}·${Bq.d}（分母の積 ${A.d * Bq.d} より小さく済みます）。最後に ${normText2(S.q)}。`, {sum: res.sum}, show());
    const D = add(A, {n: -Bq.n, d: Bq.d}, "a − b");
    res.difference = rstr(D.q);
    emit("a − b", `a + (−b) として計算します。結果は ${res.difference}。`, {difference: res.difference}, show());
    const mul = (x, y, label) => {
      const g = gcd(x.n, y.d), h = gcd(y.n, x.d), q = makeRational((x.n / g) * (y.n / h), (x.d / h) * (y.d / g));
      rows.push([label, `${(x.n / g) * (y.n / h)} / ${(x.d / h) * (y.d / g)}`, s(q.g), rstr(q)]);
      return {q, g, h};
    };
    const M = mul(A, Bq, "a · b");
    res.product = rstr(M.q);
    emit("a · b", `掛ける前に、a の分子と b の分母の gcd = ${M.g}、b の分子と a の分母の gcd = ${M.h} で約分します（交差約分）。積はもう既約なので、最後の gcd は 1 です。結果は ${res.product}。`, {product: res.product}, show());
    const Q = attempt(() => {
      if (!Bq.n) raise("domain_error", "0 で割っています（BigRational division by zero）");
      return mul(A, makeRational(Bq.d, Bq.n), "a / b").q;
    });
    res.quotient = outcome(Q, rstr);
    emit("a / b", Q.ok ? `a · (b の逆数 ${rstr(makeRational(Bq.d, Bq.n))}) として計算します。結果は ${res.quotient}。` : "b = 0 なので domain_error を投げます。", {quotient: res.quotient}, show());
    const less = A.n * Bq.d < Bq.n * A.d, equal = A.n === Bq.n && A.d === Bq.d;
    res.less = less; res.equal = equal;
    emit("a < b・a == b", `分母は正なので、a < b は ${A.n}·${Bq.d} = ${A.n * Bq.d} と ${Bq.n}·${A.d} = ${Bq.n * A.d} の比較で決まります（${less}）。== は既約な形どうしなので分子と分母を比べるだけです（${equal}）。`,
      {less, equal}, show());
    return {steps, result: Object.fromEntries(Object.keys(RAT_LABELS).map(k => [k, s(res[k])])),
      raw: [res.a, res.b, res.sum, res.difference, res.product, res.quotient, less ? 1 : 0, equal ? 1 : 0].join(" ")};
  }

  // ================================ binary_rational ================================
  const bitlen = x => (x === 0n ? 0 : x.toString(2).length);
  // 長い整数は先頭と末尾だけ（桁数を添える）
  const short = x => { const t = s(abs(x)); return (x < 0n ? "−" : "") + (t.length > 60 ? `${t.slice(0, 24)}…${t.slice(-10)}（${t.length} 桁）` : t); };
  const twos = x => { let k = 0; while (x && !((x >> BigInt(k)) & 1n)) ++k; return k; };
  // rational_from_binary の値は分母が 2 の冪：n / 2^k か 奇数·2^k で示す
  function dyadic(n, d) {
    if (d > 1n) return d > 1n << 64n ? `${short(n)} / 2^${bitlen(d) - 1}` : `${s(n)}/${s(d)}`;
    const k = twos(n);
    return k >= 64 ? `${short(n >> BigInt(k))}·2^${k}` : short(n);
  }
  function binaryRational(inp) {
    const xt = String(inp.x === undefined ? "" : inp.x).trim(), x = LD.parse(xt);
    if (x === null) fail("x は 10 進の数（例：0.1、-2.5e-3、inf）にしてください。");
    const rt = text(inp, "r", {max: 6000, name: "有理数 r"}).trim();
    const {steps, emit} = recorder(), res = {};
    const bitsGrid = (M, upto, hot) => grid("仮数の 64 ビット（上位から）", range(0, 8).map(row => range(0, 8).map(col => (row * 8 + col < upto ? s((M >> BigInt(63 - row * 8 - col)) & 1n) : ""))),
      {rowLabels: range(0, 8).map(row => `${row * 8}〜${row * 8 + 7}`), colLabels: range(0, 8).map(String), hot});
    const LABELS = {x: "x（long double）", from_binary: "rational_from_binary(x)", r: "r", to_long_double: "rational_to_long_double(r)", round_trip: "往復（x → 分数 → long double）"};
    const show = (extra = []) => [...extra, results("値", LABELS, res)];
    res.x = LD.str(x);
    emit("入力", `x = "${xt}" を long double に丸めると ${LD.str(x)}（${LD.key(x)}、仮数 64 ビット × 2 の冪）。10 進の 0.1 などは二進では割り切れないので、long double の値は 1/10 ちょうどではありません。rational_from_binary はこの「二進の値」を正確な分数にします。`,
      {x: LD.str(x)}, show());
    // rational_from_binary
    const from = attempt(() => {
      if (!LD.isFinite(x)) raise("invalid_argument", "x が有限ではありません（finite binary value required）");
      if (LD.isZero(x)) return {n: 0n, d: 1n, zero: true};
      const [mant, ex] = LD.frexp(LD.abs(x)), M = mant.m;
      for (let k = 1; k <= 8; ++k)
        emit(`仮数のビットを取り出す（${(k - 1) * 8}〜${k * 8 - 1}）`, k === 1 ? `frexp(|x|) で |x| = mantissa·2^${ex}（0.5 ≤ mantissa < 1）に分け、mantissa を 2 倍して 1 以上なら n に 1 を足して 1 を引く、を 64 回（long double の仮数のビット数）繰り返します。n = n·2 + ビット。`
          : `続けて 8 ビット取り出します。ここまでの n = ${M >> BigInt(64 - k * 8)}。`, {}, show([bitsGrid(M, k * 8, range(0, 8).map(c => [k - 1, c]))]));
      const sh = ex - 64;
      const n0 = sh >= 0 ? M << BigInt(sh) : M, d0 = sh >= 0 ? 1n : 1n << BigInt(-sh);
      const q = makeRational(LD.signbit(x) ? -n0 : n0, d0);
      return {n: q.n, d: q.d, M, ex, sh, g: q.g};
    });
    res.from_binary = from.ok ? dyadic(from.value.n, from.value.d) : from.kind;
    const fromRaw = from.ok ? `${from.value.n}/${from.value.d}` : from.kind;
    emit("rational_from_binary(x)", !from.ok ? `${from.why}。invalid_argument を投げます。` : from.value.zero ? "x = 0 なので 0（0/1）を返します。"
      : `n = ${from.value.M} を 2^(${from.value.ex} − 64) = 2^${from.value.sh} 倍${from.value.sh >= 0 ? "（n を左にずらす）" : "（分母 d = 2^" + -from.value.sh + "）"}${LD.signbit(x) ? "、符号を付け" : ""}、BigRational の正規化で gcd = ${from.value.g}（2 の冪）を割って ${res.from_binary}。非正規化数でも同じ手順で正確です。`,
      {from_binary: res.from_binary}, show(from.ok && !from.value.zero ? [bitsGrid(from.value.M, 64, [])] : []));
    // rational_to_long_double
    const toLD = (q, label) => {
      if (!q.n) return {value: LD.zero(), text: `${label} = 0 なので 0 を返します。`};
      let a = abs(q.n), b = q.d;
      const sa = Math.max(0, bitlen(a) - 1 - 60), sb = Math.max(0, bitlen(b) - 1 - 60);
      a >>= BigInt(sa); b >>= BigInt(sb);
      const quo = LD.div(LD.fromRational(a), LD.fromRational(b)), v0 = LD.ldexp(quo, sa - sb), value = LD.mul(v0, LD.fromInt(q.n < 0n ? -1 : 1));
      const text = `分子と分母を上位 61 ビットに切り詰めます（分子を ${sa} ビット、分母を ${sb} ビット右へ）。${short(a)} / ${short(b)} を long double で割って ${LD.str(quo)}、ldexp で 2^${sa - sb} 倍${q.n < 0n ? "、符号を付けて" : "して"} ${LD.str(value)}。`;
      if (!LD.isFinite(value)) raise("overflow_error", `${text}値が long double に収まりません（rational approximation overflow）`);
      return {value, text};
    };
    const R = attempt(() => parseRational(rt));
    res.r = R.ok ? (R.value.d === 1n ? `${short(R.value.n)}/1` : `${short(R.value.n)} / ${short(R.value.d)}`) : R.kind;
    const to = R.ok ? attempt(() => toLD(R.value, "r")) : R;
    res.to_long_double = to.ok ? LD.str(to.value.value) : to.kind;
    emit("rational_to_long_double(r)", !R.ok ? `r = "${rt}" は BigRational として読めません：${R.why}。` : to.ok ? `r = ${res.r}。${to.value.text}正しく丸めた変換ではなく、切り詰めで最後の数ビットが変わることがあります。`
      : `${to.why}。overflow_error を投げます。`, {to_long_double: res.to_long_double}, show());
    const rt2 = from.ok ? attempt(() => toLD(from.value, "x")) : from;
    res.round_trip = rt2.ok ? LD.str(rt2.value.value) : rt2.kind;
    const same = rt2.ok && LD.same(rt2.value.value, x);
    emit("往復：rational_to_long_double(rational_from_binary(x))", !rt2.ok ? "rational_from_binary が例外を投げるので往復できません。" : `${rt2.value.text}${same ? "元の x と同じ値に戻りました。" : "元の x と違う値になりました：仮数が 61 ビットより長いと、切り詰めで下位のビットが落ちるためです。"}`,
      {round_trip: res.round_trip}, show());
    const key = r => (r.ok ? LD.key(r.value.value) : r.kind);
    return {steps, result: Object.fromEntries(Object.keys(LABELS).map(k => [k, s(res[k])])), raw: `${fromRaw} ${key(to)} ${key(rt2)}`};
  }

  const MODELS = {static_modint: staticModint, dynamic_modint: dynamicModint, barrett_reduction: barrett, montgomery_modint: montgomery, modint61,
    safe_integer: safeInteger, big_integer: bigInteger, big_rational: bigRational, binary_rational: binaryRational};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }, parseBig, makeRational, powTrace, normalize};
  if (node) module.exports = api;
  else root.BUModint = api;
})(typeof window !== "undefined" ? window : globalThis);
