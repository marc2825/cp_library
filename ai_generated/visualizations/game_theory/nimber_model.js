/* ゲーム理論：nim 積（nim_product.hpp）と 64 ビットの nimber（nimber.hpp）の 2 件。C++ と同じ順に計算し、手順を記録する。
 *   GTNimber.run(id, input) → {steps, result, raw}
 * 値は BigInt（uint64 の全域）。nim 積は C++ と同じく、16 × 16 の表を mex の定義から作り、256 × 256 の表に広げ、
 * 64 → 32 → 16 → 8 ビットと半分に分けて掛ける。
 */
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail, thrown, recorder, table, vars, grid} = H;
  const range = n => Array.from({length: n}, (_, i) => i);
  const U64 = (1n << 64n) - 1n;

  // ---- 表（nim_product_detail::byte_table）----------------------------------------------------------
  const SMALL = (() => {
    const small = range(16).map(() => Array(16).fill(0));
    for (let a = 0; a < 16; ++a) for (let b = 0; b < 16; ++b) {
      const seen = Array(16).fill(false);
      for (let x = 0; x < a; ++x) for (let y = 0; y < b; ++y) seen[small[x][b] ^ small[a][y] ^ small[x][y]] = true;
      let value = 0;
      while (value < 16 && seen[value]) ++value;
      small[a][b] = value;
    }
    return small;
  })();
  const BYTE = (() => {
    const t = range(256).map(() => new Uint8Array(256));
    for (let a = 0; a < 256; ++a) for (let b = 0; b < 256; ++b) {
      const low = SMALL[a & 15][b & 15], high = SMALL[a >> 4][b >> 4];
      const upper = SMALL[(a & 15) ^ (a >> 4)][(b & 15) ^ (b >> 4)] ^ low;
      t[a][b] = (low ^ SMALL[high][8] ^ (upper << 4)) & 255;
    }
    return t;
  })();
  // nim_product_detail::multiply。trace(bits, 記録) は 16 ビット以上の呼び出しが終わるたびに呼ぶ
  function multiply(a, b, bits, trace) {
    if (!a || !b) return 0n;
    if (a < 256n && b < 256n) return BigInt(BYTE[Number(a)][Number(b)]);
    const half = bits / 2, h = BigInt(half), mask = (1n << h) - 1n;
    const a0 = a & mask, a1 = a >> h, b0 = b & mask, b1 = b >> h;
    const low = multiply(a0, b0, half, trace), high = multiply(a1, b1, half, trace);
    const upper = multiply(a0 ^ a1, b0 ^ b1, half, trace) ^ low;
    const highShift = multiply(high, 1n << BigInt(half - 1), half, trace);
    const result = low ^ highShift ^ (upper << h);
    if (trace) trace({bits, a, b, a0, a1, b0, b1, low, high, upper, highShift, result});
    return result;
  }
  const nimProduct = (a, b, trace) => multiply(a, b, 64, trace);

  // ---- 入力 ------------------------------------------------------------------------------------
  function u64(s, name) {
    s = String(s === undefined ? "" : s).trim();
    if (!/^\+?\d+$/.test(s)) fail(`${name} は 0〜2^64 − 1 の整数にしてください（「${s}」）。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x > U64) fail(`${name} は 0〜2^64 − 1 の整数にしてください。`);
    return x;
  }

  // ---- nim 積（nim_product.hpp）-----------------------------------------------------------------
  function product(input) {
    const {steps, emit} = recorder();
    const a = u64(input.a, "a"), b = u64(input.b, "b");
    emit("16 × 16 の表を mex で作る", "a ⊗ b = mex{a′ ⊗ b ⊕ a ⊗ b′ ⊕ a′ ⊗ b′ : a′ < a, b′ < b} を 0〜15 で直接計算します（⊕ は XOR）。256 × 256 の表は、この表で 4 ビットずつ分けて掛けて作ります。",
      {}, [grid("nim 積の表（0〜15）", SMALL.map(r => r.map(String)), {rowLabels: range(16), colLabels: range(16), hot: a < 16n && b < 16n ? [[Number(a), Number(b)]] : []})]);
    if (a < 16n && b < 16n && a && b) {
      const reach = [];
      for (let x = 0; x < Number(a); ++x) for (let y = 0; y < Number(b); ++y) reach.push([x, y, SMALL[x][Number(b)] ^ SMALL[Number(a)][y] ^ SMALL[x][y]]);
      const seen = new Set(reach.map(r => r[2]));
      emit(`mex の定義：${a} ⊗ ${b} = ${SMALL[Number(a)][Number(b)]}`, `a′ < ${a}, b′ < ${b} の ${reach.length} 組から a′⊗b ⊕ a⊗b′ ⊕ a′⊗b′ を集め、現れない最小の値を取ります（現れた値：${[...seen].sort((p, q) => p - q).join(", ")}）。`,
        {mex: SMALL[Number(a)][Number(b)]}, [grid("a′ ⊗ b ⊕ a ⊗ b′ ⊕ a′ ⊗ b′（行 a′、列 b′）", range(Number(a)).map(x => range(Number(b)).map(y => String(SMALL[x][Number(b)] ^ SMALL[Number(a)][y] ^ SMALL[x][y]))),
          {rowLabels: range(Number(a)), colLabels: range(Number(b))})]);
    }
    const calls = [];
    const result = nimProduct(a, b, rec => { if (rec.bits >= 16) calls.push(rec); });
    if (!a || !b) emit("0 との積", "どちらかが 0 なら 0 です。", {result}, [vars("nim 積", [["a", String(a)], ["b", String(b)], ["a ⊗ b", String(result)]])]);
    else if (a < 256n && b < 256n) emit(`256 × 256 の表を引く：${result}`, "a, b < 256 なら表を 1 回引くだけです。", {result}, [vars("nim 積", [["a", String(a)], ["b", String(b)], ["a ⊗ b", String(result)]])]);
    for (const c of calls) {
      const half = c.bits / 2;
      emit(`${c.bits} ビット：${c.a} ⊗ ${c.b} = ${c.result}`, `X = 2^${half} とおくと X² = X ⊕ 2^${half - 1}（Fermat 2 冪の体の 2 次拡大）。a = a₁X ⊕ a₀、b = b₁X ⊕ b₀ と分け、`
        + `low = a₀⊗b₀、high = a₁⊗b₁、upper = (a₀⊕a₁)⊗(b₀⊕b₁) ⊕ low の 3 回の積（Karatsuba）と、high ⊗ 2^${half - 1} を使います。`,
      {bits: c.bits, result: c.result},
      [table(`${c.bits} ビットの積を ${half} ビットに分ける`, ["", "値"], [["a₀, a₁", `${c.a0}, ${c.a1}`], ["b₀, b₁", `${c.b0}, ${c.b1}`], ["low = a₀ ⊗ b₀", String(c.low)], ["high = a₁ ⊗ b₁", String(c.high)],
        ["upper = (a₀⊕a₁) ⊗ (b₀⊕b₁) ⊕ low", String(c.upper)], [`high ⊗ 2^${half - 1}`, String(c.highShift)], [`low ⊕ high⊗2^${half - 1} ⊕ (upper << ${half})`, String(c.result)]], {hot: [6]})]);
    }
    emit(`nim_product(${a}, ${b}) = ${result}`, "nim 積は XOR を足し算とする体 GF(2^64) の掛け算で、普通の整数の積ではありません。", {result},
      [vars("nim 積", [["a", String(a)], ["b", String(b)], ["a ⊗ b", String(result)], ["16 ビット以上の呼び出し", calls.length]])]);
    return {steps, result: {nim_product: String(result)}, raw: String(result)};
  }

  // ---- nimber（nimber.hpp）--------------------------------------------------------------------
  function power(emit, a, e, title) {
    let result = 1n, rows = [];
    for (let bit = 0; e; e >>= 1n, ++bit) {
      const take = (e & 1n) === 1n;
      if (take) result = nimProduct(result, a);
      rows.push([bit, take ? "1" : "0", String(result), String(a)]);
      emit(`${title}：ビット ${bit}${take ? "（掛ける）" : ""}`, take ? `このビットが 1 なので result ← result ⊗ a。` : "このビットは 0 なので掛けません。" + (e > 1n ? "a ← a ⊗ a として次のビットへ。" : ""),
        {bit, result}, [table("二分累乗（a は a^(2^bit)）", ["bit", "指数のビット", "result", "a"], rows.slice(-12), {hot: [Math.min(rows.length, 12) - 1]})]);
      if (e > 1n) a = nimProduct(a, a);
    }
    return result;
  }
  const OPS = {add: "a + b", subtract: "a − b", multiply: "a · b", divide: "a / b", inverse: "a.inverse()", power: "a.power(e)", sqrt: "nimber_sqrt(a)"};
  function nimber(input) {
    const {steps, emit} = recorder();
    const op = String(input.operation || "multiply");
    if (!OPS[op]) fail("演算が分かりません。");
    const a = u64(input.a, "a"), b = ["add", "subtract", "multiply", "divide"].includes(op) ? u64(input.b, "b") : null, e = op === "power" ? u64(input.e, "e") : null;
    emit(`Nimber(${a})${b !== null ? `, Nimber(${b})` : ""}`, "64 ビットの nimber は体 GF(2^64) です。足し算・引き算は XOR、掛け算は nim 積、割り算は逆元を掛けます（逆元は a^(2^64 − 2)）。",
      {a, b: b === null ? "—" : b, e: e === null ? "—" : e}, [vars("入力", [["a", String(a)], ...(b !== null ? [["b", String(b)]] : []), ...(e !== null ? [["e", String(e)]] : [])])]);
    let result;
    const inverse = (x, name) => {
      if (!x) thrown("domain_error", `${name} = 0 には逆元がありません（zero nimber has no inverse）`);
      return power(emit, x, U64 - 1n, `${name}^(2^64 − 2)`);
    };
    if (op === "add" || op === "subtract") {
      result = a ^ b;
      emit(`${a} ⊕ ${b} = ${result}`, op === "add" ? "足し算は XOR です。a + a = 0 なので、どの元も自分自身が −a です。" : "引き算も XOR です（−b = b）。", {result}, [vars("結果", [[OPS[op], String(result)]])]);
    } else if (op === "multiply") {
      result = nimProduct(a, b);
      emit(`${a} ⊗ ${b} = ${result}`, "nim_product を 1 回呼びます（手順は nim 積の図解）。", {result}, [vars("結果", [[OPS[op], String(result)]])]);
    } else if (op === "divide") {
      const inv = inverse(b, "b");
      result = nimProduct(a, inv);
      emit(`${a} ⊗ ${inv} = ${result}`, `b の逆元 ${inv} を掛けます（b ⊗ ${inv} = ${nimProduct(b, inv)}）。`, {result}, [vars("結果", [["b⁻¹", String(inv)], [OPS[op], String(result)]])]);
    } else if (op === "inverse") {
      result = inverse(a, "a");
      emit(`a⁻¹ = ${result}`, `GF(2^64) の 0 でない元は a^(2^64 − 1) = 1 なので、a^(2^64 − 2) が逆元です（a ⊗ a⁻¹ = ${nimProduct(a, result)}）。`, {result}, [vars("結果", [[OPS[op], String(result)]])]);
    } else if (op === "power") {
      result = power(emit, a, e, `a^${e}`);
      emit(`a^${e} = ${result}`, e ? "指数のビットを下から見る二分累乗です。" : "指数 0 なら 1 です（0^0 も 1）。", {result}, [vars("結果", [[OPS[op], String(result)]])]);
    } else {
      let x = a;
      const rows = [];
      for (let i = 0; i < 63; ++i) {
        x = nimProduct(x, x);
        rows.push([i + 1, String(x)]);
        emit(`${i + 1} 回目の 2 乗`, `x ← x ⊗ x（a^(2^${i + 1})）。2 乗は Frobenius 写像で、63 回続けると平方根になります。`, {i: i + 1, x},
          [table("繰り返し 2 乗", ["回", "x"], rows.slice(-12), {hot: [Math.min(rows.length, 12) - 1]})]);
      }
      result = x;
      emit(`√a = ${result}`, `a^(2^63) は (a^(2^63))² = a^(2^64) = a を満たします（${result} ⊗ ${result} = ${nimProduct(result, result)}）。`, {result}, [vars("結果", [[OPS[op], String(result)]])]);
    }
    return {steps, result: {[OPS[op]]: String(result)}, raw: String(result)};
  }

  const RUN = {nim_product: product, nimber};
  const api = {run: (id, input) => (RUN[id] ? RUN[id](input) : fail(`未知のモード ${id}`)), modes: Object.keys(RUN), nimProduct};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.GTNimber = api;
})(typeof window !== "undefined" ? window : globalThis);
