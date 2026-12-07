// 線形代数（linear_algebra）のうち、整数・半環・組合せの 9 件の教材用モデル
// （任意の法の行列式・整数の行列式・半環の行列・Pfaffian・パーマネント・ハフニアン・Smith 標準形・Hermite 標準形・GF(2) の多項式）。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ linear_algebra/*.hpp の C++ と同じ式・同じ順序・同じ分岐・
// 同じ例外の条件で動かす（値は BigInt。long long を選んだ API は detail/arithmetic.hpp と同じ順に超過を調べる）。
// Smith 標準形の変形は field_model.js（LinearAlgebraField）の helpers.smith を共有する（Frobenius 標準形と同じ normal_form_detail::smith）。
//
//   LinearAlgebraInteger.run(id, input) → {steps, answers, result, raw}（raw は C++ ドライバの出力と同じ書式）
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const NTM = node ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const LF = node ? require("./field_model.js") : root.LinearAlgebraField;
  const {clone, fail, thrown, range, toBig, recorder, strip, table, vars, gcd, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const {modulus, readMatrix, readVector, choice, count, smith, matGrid, rowsRaw, limited} = LF.helpers;
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");
  const list = xs => (xs.length ? join(xs) : "（空）");
  const BIG = 10n ** 40n, BIG_NAME = "BigInt（図では絶対値 10^40 未満）";

  // ---- 要素の型 -----------------------------------------------------------------------------------
  // BigInt（多倍長、超過なし）か long long（detail/arithmetic.hpp と同じ条件で overflow_error）
  const overflow = what => thrown("overflow_error", `途中の${what}が long long の範囲（−2^63〜2^63 − 1）を超えます`);
  const LL = {name: "long long", lo: I64_MIN, hi: I64_MAX, typeName: "long long",
    add(a, b) { const x = a + b; if (x < I64_MIN || x > I64_MAX) overflow("加算"); return x; },
    sub(a, b) { const x = a - b; if (x < I64_MIN || x > I64_MAX) overflow("減算"); return x; },
    mul(a, b) { const x = a * b; if (x < I64_MIN || x > I64_MAX) overflow("乗算"); return x; }};
  const BI = {name: "BigInt", lo: -BIG + 1n, hi: BIG - 1n, typeName: BIG_NAME, add: (a, b) => a + b, sub: (a, b) => a - b, mul: (a, b) => a * b};
  const elementType = input => (choice(input, "type", ["BigInt", "long long"], "BigInt", "要素の型 T") === "BigInt" ? BI : LL);
  const bigMatrix = (input, key, name, T = BI, max = 5) => readMatrix(input, key, name, {lo: T.lo, hi: T.hi, typeName: T.typeName, max});
  const square = (A, what) => { if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。${what}）`); };
  // 整数の環（smith_normal_form.hpp の integer_matrix_detail::Ring）。divmod は 0 方向への切り捨て（JS の BigInt と同じ）
  const Z = {zero: 0n, one: 1n, add: (a, b) => a + b, sub: (a, b) => a - b, mul: (a, b) => a * b, isZero: x => x === 0n,
    divmod: (a, b) => { if (!b) thrown("domain_error", "BigInt の 0 除算"); return [a / b, a % b]; }, unit: a => (a < 0n ? -1n : 1n), inverseUnit: a => a, show: S,
    unitNote: "負なら行を −1 倍して正にします。"};
  const residue = (x, m) => { x %= m; return x < 0n ? x + m : x; };
  // integer_matrix_detail::inverse（拡張 Euclid。単数でなければ domain_error）
  function modInverse(a, m) {
    let b = m, x = 1n, y = 0n;
    while (b !== 0n) { const q = a / b, r = a - q * b, z = x - q * y; a = b; b = r; x = y; y = z; }
    if (a !== 1n) thrown("domain_error", "整数の法の逆元が存在しません（integer modular inverse requires a unit）");
    return residue(x, m);
  }
  const matVec = (m, v) => m.map(row => row.reduce((s, x, j) => s + x * v[j], 0n));

  // ======== 1. 任意の法の行列式（determinant_any_mod.hpp）==========================================
  function detAnyMod(input) {
    const A = bigMatrix(input, "a", "A"), m = count(input, "modulus", "modulus", 0, U64_MAX, 12);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    if (!m) thrown("invalid_argument", "法が 0 です（determinant modulus must be positive）");
    square(A, "determinant needs a square matrix");
    const n = A.rows, a = A.data.map(r => r.map(x => residue(x, m)));
    const sub = (x, y) => (x >= y ? x - y : m - (y - x));
    let answer = 1n % m;
    const panel = hot => matGrid("a（法 modulus の剰余）", a, S, {hot});
    emit("剰余にする", `法 ${m} は合成数でもよいので逆元は使いません。列ごとに、行どうしの Euclid の互除法で対角より下を 0 にします。answer = 1 % modulus から始めます。`, {answer: S(answer)}, [panel([])]);
    for (let k = 0; k < n; ++k) {
      for (let i = k + 1; i < n; ++i) while (a[i][k]) {
        const q = a[k][k] / a[i][k];
        for (let j = k; j < n; ++j) { a[k][j] = sub(a[k][j], q * a[i][j] % m); [a[k][j], a[i][j]] = [a[i][j], a[k][j]]; }
        answer = answer ? m - answer : 0n;
        emit(`行 ${k} −= ${q} × 行 ${i}、2 行を交換`, `q = a(${k}, ${k}) / a(${i}, ${k})（切り捨て）を掛けて引き、行を入れ替えます。a(${i}, ${k}) は余りへ小さくなり、いずれ 0 になります。行の交換で answer の符号を反転します（answer = modulus − answer）。`,
          {k, i, q: S(q), answer: S(answer)}, [panel([[k, k], [i, k]])]);
      }
      const before = answer;
      answer = answer * a[k][k] % m;
      emit(`対角 a(${k}, ${k}) = ${a[k][k]} を掛ける`, "列 k の下が 0 になったので、対角の値を answer に掛けます（128 ビットの積を法で割る）。", {k, answer: S(answer)},
        [panel([[k, k]]), vars("answer", [["前", S(before)], ["後", S(answer)]])]);
    }
    return {steps, answers: {}, result: {det: S(answer)}, raw: S(answer)};
  }

  // ======== 2. 整数の行列式（determinant_integer.hpp、Bareiss 法）==================================
  function detInteger(input) {
    const A = bigMatrix(input, "a", "A");
    const {steps, emit} = recorder();
    square(A, "determinant needs a square matrix");
    const n = A.rows, a = A.data.map(r => r.slice());
    const done = (v, why) => { emit(`det = ${v}`, why, {det: S(v)}, [matGrid("a", a, S, {hot: n ? [[n - 1, n - 1]] : []})]); return {steps, answers: {}, result: {det: S(v)}, raw: S(v)}; };
    if (!n) return done(1n, "0×0 行列の行列式は 1 です。");
    let previous = 1n, sign = 1n;
    emit("入力", "Bareiss 法：割り算はすべて割り切れ、途中の値は小行列式になるので、分数を使わずに整数のまま消去できます。", {previous: "1", sign: "1"}, [matGrid("a", a, S)]);
    for (let k = 0; k + 1 < n; ++k) {
      let pivot = k;
      while (pivot < n && a[pivot][k] === 0n) ++pivot;
      if (pivot === n) return done(0n, `列 ${k} の行 ${k} 以降がすべて 0 なので、行列式は 0 です。`);
      if (pivot !== k) { [a[k], a[pivot]] = [a[pivot], a[k]]; sign = -sign; }
      for (let i = k + 1; i < n; ++i) {
        for (let j = k + 1; j < n; ++j) {
          const num = a[i][j] * a[k][k] - a[i][k] * a[k][j];
          if (num % previous !== 0n) thrown("logic_error", "Bareiss の割り算が割り切れません（nonexact Bareiss division）");
          a[i][j] = num / previous;
        }
        a[i][k] = 0n;
      }
      emit(`pivot (${k}, ${k}) = ${a[k][k]}${pivot !== k ? `（行 ${pivot} と交換）` : ""}`, `a(i, j) ← (a(i, j)·a(k, k) − a(i, k)·a(k, j)) / previous（previous = ${previous}、割り切れる）。${pivot !== k ? "行の交換で符号を反転します。" : ""}`,
        {k, previous: S(previous), sign: S(sign)}, [matGrid("a", a, S, {hot: [[k, k], ...range(k + 1, n).flatMap(i => range(k + 1, n).map(j => [i, j]))]})]);
      previous = a[k][k];
    }
    return done(sign * a[n - 1][n - 1], `最後の対角 a(${n - 1}, ${n - 1}) = ${a[n - 1][n - 1]} に符号 ${sign} を掛けたものが行列式です。`);
  }

  // ======== 3. 半環の行列（semiring_matrix.hpp）====================================================
  function semiring(input) {
    const kind = choice(input, "semiring", ["min", "max", "boolean"], "min", "半環"), op = choice(input, "op", ["power", "product"], "power", "関数");
    const bool = kind === "boolean", INF = null;
    const read = (key, name) => {
      const rows = input[key] === undefined ? [] : input[key];
      if (!Array.isArray(rows) || rows.some(r => !Array.isArray(r))) fail(`${name}は 1 行に 1 つの行を書いてください。`);
      if (rows.length > 5 || rows.some(r => r.length > 5)) fail(`図では${name}を 5×5 までにしています。`);
      if (rows.some(r => !r.length)) fail(`${name}に値の無い行があります。`);
      const data = rows.map((r, i) => r.map((x, j) => {
        const t = String(x).trim();
        if (!bool && /^(inf|∞|-|nullopt)$/i.test(t)) return INF;
        const v = toBig(t, `${name}の (${i}, ${j}) 成分`);
        if (bool ? v < 0n || v > 255n : v < I64_MIN || v > I64_MAX) fail(`${name}の (${i}, ${j}) 成分は ${bool ? "uint8_t（0〜255）" : "long long か inf（nullopt）"}にしてください。`);
        return v;
      }));
      const cols = data.length ? data[0].length : 0;
      if (data.some(r => r.length !== cols)) thrown("invalid_argument", `${name}の行の長さがそろっていません（matrix rows must have equal lengths）`);
      return {rows: data.length, cols, data};
    };
    const s = bool ? {zero: 0n, one: 1n, add: (a, b) => (a || b ? 1n : 0n), mul: (a, b) => (a && b ? 1n : 0n)}
      : {zero: INF, one: 0n, add: (a, b) => (a === INF ? b : b === INF ? a : kind === "max" ? (a > b ? a : b) : (a < b ? a : b)), mul: (a, b) => (a === INF || b === INF ? INF : LL.add(a, b))};
    const shown = x => (x === INF ? "∞" : S(x)), rawOf = x => (x === INF ? "inf" : S(x));
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const prod = (x, y, show) => {
      const c = range(0, x.length).map(() => Array(y.length ? y[0].length : 0).fill(s.zero));
      for (let i = 0; i < x.length; ++i) for (let k = 0; k < (x[0] ? x[0].length : 0); ++k) for (let j = 0; j < c[0].length; ++j) c[i][j] = s.add(c[i][j], s.mul(x[i][k], y[k][j]));
      if (show) show(c);
      return c;
    };
    const name = bool ? "BooleanSemiring（OR・AND）" : `${kind === "min" ? "MinPlus" : "MaxPlus"}Semiring<long long>（${kind}・+、∞ = nullopt）`;
    const A = read("a", "A");
    if (op === "product") {
      const B = read("b", "B");
      if (A.cols !== B.rows) thrown("invalid_argument", `A の列数 ${A.cols} と B の行数 ${B.rows} が違います（semiring matrix dimensions mismatch）`);
      emit("入力", `${name}：行列積の「和」を ${bool ? "OR" : kind}、「積」を ${bool ? "AND" : "+"} に置き換えます。零元は ${bool ? "0" : "∞（nullopt）"} です。`, {},
        [matGrid("A", A.data, shown), matGrid("B", B.data, shown)]);
      const c = prod(A.data, B.data);
      emit("C(i, j) = ⊕_k A(i, k) ⊗ B(k, j)", bool ? "到達可能性：i から k、k から j へ行けるかの OR です。" : `最短${kind === "max" ? "（最長）" : ""}路：i → k → j の長さの ${kind} です。long long の + は超過を調べます。`,
        {}, [matGrid("C", c, shown)]);
      return {steps, answers: {}, result: {matrix: rowsRaw(c, shown)}, raw: rowsRaw(c, rawOf)};
    }
    let e = count(input, "exponent", "exponent", 0, U64_MAX, 2);
    if (A.rows !== A.cols) thrown("invalid_argument", `正方行列ではありません（${A.rows}×${A.cols}。semiring power needs a square matrix）`);
    let a = A.data.map(r => r.slice()), result = range(0, A.rows).map(i => range(0, A.rows).map(j => (i === j ? s.one : s.zero)));
    emit("単位行列から始める", `${name} の単位行列は対角が ${bool ? "1" : "0"}、ほかが ${bool ? "0" : "∞"} です。指数を 2 進で見て、ビットが 1 なら result に掛けます。`, {exponent: S(e)},
      [matGrid("result", result, shown), matGrid("a", a, shown)]);
    for (let bit = 0; e; e >>= 1n, ++bit) {
      if (e & 1n) { result = prod(result, a); emit(`ビット ${bit} が 1：result ⊗= a`, `a は A^(2^${bit}) です。${bool ? "長さちょうど 2^bit の歩道の有無" : "辺の数がちょうど 2^bit の歩道の最良値"}を result に合成します。`, {bit},
        [matGrid("result", result, shown, {hot: range(0, A.rows).flatMap(i => range(0, A.rows).map(j => [i, j]))}), matGrid("a", a, shown)]); }
      if (e > 1n) { a = prod(a, a); emit(`a を二乗（A^(2^${bit + 1})）`, "次のビットのために a を二乗します（最後のビットの後は二乗しません）。", {bit}, [matGrid("result", result, shown), matGrid("a", a, shown)]); }
    }
    emit("結果", bool ? "result(i, j) = 1 ⇔ i から j へ長さ exponent の歩道がある。" : `result(i, j) = 辺の数がちょうど exponent の歩道の長さの ${kind}（無ければ ∞）。`, {}, [matGrid("result", result, shown)]);
    return {steps, answers: {}, result: {matrix: rowsRaw(result, shown)}, raw: rowsRaw(result, rawOf)};
  }

  // ======== 4. Pfaffian（pfaffian.hpp）=============================================================
  function pfaffian(input) {
    const F = modulus(input, {what: "pfaffian_mod"}), A = readMatrix(input, "a", "A", {max: 6});
    const {steps, emit} = recorder();
    square(A, "Pfaffian needs a square matrix");
    const n = A.rows, a = A.data.map(r => r.map(F.norm));
    for (let i = 0; i < n; ++i) {
      if (a[i][i]) thrown("invalid_argument", `対角 (${i}, ${i}) が 0 ではありません（alternating matrix diagonal must be zero）`);
      for (let j = 0; j < i; ++j) if (F.add(a[i][j], a[j][i])) thrown("invalid_argument", `a(${i}, ${j}) + a(${j}, ${i}) ≠ 0 です（matrix must be alternating）`);
    }
    const panel = hot => matGrid("a（交代行列、法 Mod）", a, S, {hot});
    if (n & 1) { emit("n が奇数：0", "奇数次の交代行列の Pfaffian は 0 です（完全マッチングが無い）。", {n}, [panel([])]); return {steps, answers: {}, result: {pf: "0"}, raw: "0"}; }
    let answer = 1n;
    emit("入力", "Pf(A)² = det(A)。行と列を同時に入れ替え・消去し、(k, k + 1) の値を 2 つずつ掛けていきます（O(n³)）。", {answer: "1"}, [panel([])]);
    for (let k = 0; k < n; k += 2) {
      let pivot = k + 1;
      while (pivot < n && !a[k][pivot]) ++pivot;
      if (pivot === n) { emit(`行 ${k} の右側がすべて 0：Pf = 0`, `a(${k}, j)（j > ${k}）がすべて 0 なので、頂点 ${k} の相手がいません。`, {k}, [panel(range(k + 1, n).map(j => [k, j]))]); return {steps, answers: {}, result: {pf: "0"}, raw: "0"}; }
      if (pivot !== k + 1) {
        for (let i = 0; i < n; ++i) [a[i][k + 1], a[i][pivot]] = [a[i][pivot], a[i][k + 1]];
        for (let j = 0; j < n; ++j) [a[k + 1][j], a[pivot][j]] = [a[pivot][j], a[k + 1][j]];
        answer = F.sub(0n, answer);
      }
      answer = F.mul(answer, a[k][k + 1]);
      const inverse = F.inv(a[k][k + 1]);
      for (let i = k + 2; i < n; ++i) for (let j = i + 1; j < n; ++j) {
        const cross = F.sub(F.mul(a[k][i], a[k + 1][j]), F.mul(a[k][j], a[k + 1][i]));
        a[i][j] = F.sub(a[i][j], F.mul(inverse, cross));
        a[j][i] = F.sub(0n, a[i][j]);
      }
      emit(`(${k}, ${k + 1}) = ${a[k][k + 1]} を掛ける${pivot !== k + 1 ? `（${k + 1} と ${pivot} を交換、符号反転）` : ""}`,
        `answer ×= a(${k}, ${k + 1})。残りの頂点 i < j で a(i, j) −= (a(k, i)·a(k + 1, j) − a(k, j)·a(k + 1, i)) / a(k, k + 1) と更新し、交代性を保ちます。`,
        {k, answer: S(answer)}, [panel([[k, k + 1], ...range(k + 2, n).flatMap(i => range(i + 1, n).map(j => [i, j]))])]);
    }
    return {steps, answers: {}, result: {pf: S(answer)}, raw: S(answer)};
  }

  // ======== 5. パーマネント（permanent.hpp、Ryser 法を Gray code 順で）================================
  function permanent(input) {
    const T = elementType(input), A = bigMatrix(input, "a", "A", T, 6), maxDim = Number(count(input, "max_dimension", "max_dimension", 0, 64, 24));
    const {steps, emit} = recorder();
    square(A, "permanent needs a square matrix");
    const n = A.rows;
    if (n > maxDim || n >= 64) thrown("length_error", `n = ${n} が max_dimension = ${maxDim} を超えます（permanent dimension budget exceeded）`);
    if (!n) { emit("0×0：1", "空の行列のパーマネントは 1 です（順列は空の 1 個だけで、積は 1）。", {}, [vars("結果", [["per(A)", "1"]])]); return {steps, answers: {}, result: {per: "1"}, raw: "1"}; }
    const a = A.data, sums = Array(n).fill(0n), rows = [];
    let result = 0n, previous = 0, odd = false;
    emit("入力", `perm(A) = Σ_{S ⊆ 列} (−1)^(n − |S|) Π_i (Σ_{j∈S} a(i, j))（Ryser）。列集合 S を Gray code の順にたどると、行和 sums は 1 列ずつの加減で更新できます（${T.name}）。`,
      {n}, [matGrid("A", a, S)]);
    for (let k = 1; k < (1 << n); ++k) {
      const gray = k ^ (k >> 1), bit = gray ^ previous;
      let column = 0;
      while ((1 << column) !== bit) ++column;
      let product = 1n;
      for (let i = 0; i < n; ++i) {
        sums[i] = gray & bit ? T.add(sums[i], a[i][column]) : T.sub(sums[i], a[i][column]);
        product = T.mul(product, sums[i]);
      }
      odd = !odd;
      const plus = odd === Boolean(n & 1);
      result = plus ? T.add(result, product) : T.sub(result, product);
      previous = gray;
      rows.push([gray.toString(2).padStart(n, "0"), `${gray & bit ? "+" : "−"}列 ${column}`, join(sums), S(product), plus ? "+" : "−", S(result)]);
      emit(`S = ${gray.toString(2).padStart(n, "0")}（列 ${column} を${gray & bit ? "加える" : "除く"}）`, `|S| の偶奇は 1 歩ごとに変わります。(−1)^(n − |S|) が + なら足し、− なら引きます。`,
        {S: gray.toString(2).padStart(n, "0"), result: S(result)}, [table("Gray code の順", ["S（列 n−1…0）", "変化", "sums", "Π sums", "符号", "result"], rows, {hot: [rows.length - 1]})]);
    }
    return {steps, answers: {}, result: {per: S(result)}, raw: S(result)};
  }

  // ======== 6. ハフニアン（hafnian.hpp、ビット DP）==================================================
  function hafnian(input) {
    const T = elementType(input), A = bigMatrix(input, "a", "A", T, 8), maxDim = Number(count(input, "max_dimension", "max_dimension", 0, 64, 22));
    const {steps, emit} = recorder();
    square(A, "hafnian needs a square matrix");
    const n = A.rows, a = A.data;
    if (n > maxDim || n >= 64) thrown("length_error", `n = ${n} が max_dimension = ${maxDim} を超えます（hafnian dimension budget exceeded）`);
    for (let i = 0; i < n; ++i) for (let j = i + 1; j < n; ++j) if (a[i][j] !== a[j][i]) thrown("invalid_argument", `a(${i}, ${j}) ≠ a(${j}, ${i}) です（hafnian matrix must be symmetric）`);
    if (n & 1) { emit("n が奇数：0", "頂点が奇数個なら完全マッチングは無く、ハフニアンは 0 です。", {n}, [matGrid("A", a, S)]); return {steps, answers: {}, result: {haf: "0"}, raw: "0"}; }
    const size = 1 << n, dp = Array(size).fill(0n);
    dp[0] = 1n;
    const pop = x => { let c = 0; for (; x; x &= x - 1) ++c; return c; }, bin = x => x.toString(2).padStart(n, "0");
    emit("入力", "haf(A) = Σ_{完全マッチング M} Π_{(i,j)∈M} a(i, j)。dp[mask] = mask の頂点の完全マッチングの重みの和。対角は使いません。", {n}, [matGrid("A", a, S)]);
    for (let level = 2; level <= n; level += 2) {
      const rows = [];
      for (let mask = 1; mask < size; ++mask) {
        if (pop(mask) !== level) continue;
        let i = 0;
        while (!(mask & (1 << i))) ++i;
        const rest = mask ^ (1 << i), parts = [];
        for (let j = i + 1; j < n; ++j) if (rest & (1 << j)) {
          dp[mask] = T.add(dp[mask], T.mul(a[i][j], dp[rest ^ (1 << j)]));
          parts.push(`a(${i},${j})·dp[${bin(rest ^ (1 << j))}]`);
        }
        rows.push([bin(mask), S(i), parts.join(" + "), S(dp[mask])]);
      }
      emit(`頂点 ${level} 個の集合`, "mask の最小の頂点 i の相手 j を決め、残りの完全マッチングの dp に掛けて足します（i を固定するので同じマッチングを 2 度数えません）。",
        {level}, [table(`|mask| = ${level} の dp`, ["mask（頂点 n−1…0）", "最小の頂点 i", "項", "dp[mask]"], rows)]);
    }
    const r = dp[size - 1];
    return {steps, answers: {}, result: {haf: S(r)}, raw: S(r)};
  }

  // ======== 7. Smith 標準形と整数・合同式の連立方程式（smith_normal_form.hpp）=====================
  function smithModel(input) {
    const op = choice(input, "op", ["smith", "integer", "congruence"], "smith", "関数");
    const A = bigMatrix(input, "a", "A", BI, 4);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    let b = null, m = null;
    if (op === "congruence") {
      m = toBig(input.modulus === undefined || input.modulus === "" ? "0" : input.modulus, "modulus");
      if (m <= -BIG || m >= BIG) fail(`modulus は ${BIG_NAME}にしてください。`);
      if (m <= 0n) thrown("invalid_argument", "法が正ではありません（congruence modulus must be positive）");
    }
    if (op !== "smith") {
      b = readVector(input, "b", "b", {lo: -BIG + 1n, hi: BIG - 1n, typeName: BIG_NAME, max: 4});
      if (b.length !== A.rows) thrown("invalid_argument", `b の長さ ${b.length} が A の行数 ${A.rows} と違います（${op === "integer" ? "integer system" : "congruence"} RHS dimension mismatch）`);
    }
    emit("入力", "左から行の基本変形、右から列の基本変形（どれも整数の逆を持つ）をして、D = L·A·R を対角 d0 | d1 | …（前が後を割り切る、正）にします。", {}, [matGrid("A", A.data, S)]);
    const s = smith(Z, A.data, false, emit);
    const diag = range(0, Math.min(A.rows, A.cols)).map(i => s.diagonal[i][i]);
    emit("D = L·A·R", `rank = ${s.rank}。対角の 0 でない値が不変因子です（d_i | d_(i+1)）。`, {rank: s.rank},
      [matGrid("D（diagonal）", s.diagonal, S), matGrid("L（left）", s.left, S), matGrid("R（right）", s.right, S)]);
    const smithRaw = `${rowsRaw(s.diagonal)} | ${rowsRaw(s.left)} | ${rowsRaw(s.right)} | ${s.rank}`;
    if (op === "smith") return {steps, answers: {}, result: {diagonal: list(diag), rank: S(s.rank), left: rowsRaw(s.left), right: rowsRaw(s.right)}, raw: smithRaw};
    const c = matVec(s.left, b), y = Array(A.cols).fill(0n);
    if (op === "integer") {
      let ok = true;
      const rows = [];
      for (let i = 0; i < s.rank && ok; ++i) {
        const d = s.diagonal[i][i];
        if (c[i] % d !== 0n) { ok = false; rows.push([S(i), S(c[i]), S(d), "割り切れない → 解なし"]); break; }
        y[i] = c[i] / d;
        rows.push([S(i), S(c[i]), S(d), `y${i} = ${y[i]}`]);
      }
      if (ok) for (let i = s.rank; i < A.rows; ++i) if (c[i] !== 0n) { ok = false; rows.push([S(i), S(c[i]), "0", "0 でない → 解なし"]); break; }
      emit("D·y = L·b を解く", "x = R·y と置くと A x = b ⇔ D y = L b。対角なので各成分を割るだけです。整数解があるのは、すべて割り切れて、rank 以降の L b が 0 のときです。",
        {solvable: ok ? "true" : "false"}, [strip("L·b", c.map(S)), table("各成分", ["i", "(L b)_i", "d_i", "判定"], rows)]);
      if (!ok) return {steps, answers: {}, result: {solvable: "false"}, raw: "0 | - | -"};
      const x = matVec(s.right, y), kernel = range(s.rank, A.cols).map(j => range(0, A.cols).map(i => s.right[i][j]));
      emit("x = R·y と整数の零空間", "R の列 rank 以降は A·v = 0 を満たし、整数の零空間（の基底）になります。一般解は x + Σ t_k v_k（t_k は任意の整数）。", {},
        [strip("particular", x.map(S), {empty: "（空）"}), matGrid("kernel_basis（行ごと）", kernel, S, {empty: "零空間は {0}"})]);
      return {steps, answers: {}, result: {solvable: "true", particular: list(x), kernel: kernel.length ? rowsRaw(kernel) : "（空）"}, raw: `1 | ${x.length ? join(x) : "-"} | ${kernel.length ? rowsRaw(kernel) : "-"}`};
    }
    const orders = Array(A.cols).fill(m), stepv = Array(A.cols).fill(1n), rows = [];
    for (let i = 0; i < s.rank; ++i) {
      const d = s.diagonal[i][i], g = gcd(d, m);
      if (c[i] % g !== 0n) {
        rows.push([S(i), S(c[i]), S(d), S(g), "g で割り切れない → 解なし"]);
        emit("d_i y_i ≡ (L b)_i (mod m) を解く", "gcd(d_i, m) が (L b)_i を割り切らない成分があるので、解はありません。", {solvable: "false"}, [strip("L·b", c.map(S)), table("各成分", ["i", "(L b)_i", "d_i", "g", "判定"], rows)]);
        return {steps, answers: {}, result: {solvable: "false"}, raw: "0 | - | - | -"};
      }
      const reduced = m / g;
      y[i] = reduced === 1n ? 0n : residue(modInverse(d / g, reduced) * (c[i] / g), reduced);
      orders[i] = g; stepv[i] = reduced;
      rows.push([S(i), S(c[i]), S(d), S(g), `y${i} ≡ ${y[i]} (mod ${reduced})、${g} 通り`]);
    }
    for (let i = s.rank; i < A.rows; ++i) if (residue(c[i], m) !== 0n) {
      rows.push([S(i), S(c[i]), "0", S(m), "0 (mod m) でない → 解なし"]);
      emit("d_i y_i ≡ (L b)_i (mod m) を解く", "rank 以降の成分が 0 (mod m) でないので、解はありません。", {solvable: "false"}, [strip("L·b", c.map(S)), table("各成分", ["i", "(L b)_i", "d_i", "g", "判定"], rows)]);
      return {steps, answers: {}, result: {solvable: "false"}, raw: "0 | - | - | -"};
    }
    emit("d_i y_i ≡ (L b)_i (mod m) を解く", "g = gcd(d_i, m) が (L b)_i を割り切れば、y_i は mod m/g で 1 通りに決まり、mod m では g 通りあります。rank 以降の変数は mod m で自由です。",
      {solvable: "true"}, [strip("L·b", c.map(S)), table("各成分", ["i", "(L b)_i", "d_i", "g", "判定"], rows)]);
    const x = matVec(s.right, y).map(v => residue(v, m)), gens = [], ords = [];
    for (let j = 0; j < A.cols; ++j) if (orders[j] > 1n) { gens.push(range(0, A.cols).map(i => residue(s.right[i][j] * stepv[j], m))); ords.push(orders[j]); }
    emit("x = R·y と生成元", "解は x + Σ t_k·generators[k]（0 ≤ t_k < orders[k]）で、mod m でちょうど Π orders 個です。", {},
      [strip("particular（mod m）", x.map(S), {empty: "（空）"}), table("生成元", ["k", "generators[k]", "orders[k]"], gens.map((g, k) => [S(k), join(g), S(ords[k])]), {empty: "解は 1 通り"})]);
    return {steps, answers: {}, result: {solvable: "true", particular: list(x), generators: gens.length ? gens.map(join).join(" / ") : "（空）", orders: list(ords)},
      raw: `1 | ${x.length ? join(x) : "-"} | ${gens.length ? rowsRaw(gens) : "-"} | ${ords.length ? join(ords) : "-"}`};
  }

  // ======== 8. Hermite 標準形（hermite_normal_form.hpp、行の形）====================================
  function hermite(input) {
    const A = bigMatrix(input, "a", "A", BI, 4);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const a = A.data.map(r => r.slice()), m = A.rows, n = A.cols, u = range(0, m).map(i => range(0, m).map(j => (i === j ? 1n : 0n)));
    const swapRows = (i, j) => { [a[i], a[j]] = [a[j], a[i]]; [u[i], u[j]] = [u[j], u[i]]; };
    const subRow = (i, j, q) => { for (let c = 0; c < n; ++c) a[i][c] -= q * a[j][c]; for (let c = 0; c < m; ++c) u[i][c] -= q * u[j][c]; };
    const panel = hot => matGrid("form（変形の途中）", a, S, {hot});
    emit("入力", "行の基本変形（整数の逆を持つもの）だけで、階段形・pivot は正・pivot の上は 0 以上 pivot 未満、にします。行が張る格子は変わりません。", {}, [panel([])]);
    const pivots = [];
    for (let c = 0, r = 0; c < n && r < m; ++c) {
      let p = r;
      while (p < m && a[p][c] === 0n) ++p;
      if (p === m) { emit(`列 ${c}：0 だけ`, `行 ${r} 以降の列 ${c} がすべて 0 なので、pivot は無く次の列へ進みます。`, {c, r}, [panel(range(r, m).map(i => [i, c]))]); continue; }
      swapRows(r, p);
      for (let i = r + 1; i < m; ++i) while (a[i][c] !== 0n) {
        const q = a[r][c] / a[i][c];
        subRow(r, i, q);
        swapRows(r, i);
        emit(`行 ${r} −= ${q} × 行 ${i}、2 行を交換`, `q = a(${r}, ${c}) / a(${i}, ${c})（切り捨て）。行どうしの Euclid の互除法で、列 ${c} の行 ${i} を 0 にします。`, {c, r, q: S(q)}, [panel([[r, c], [i, c]])]);
      }
      if (a[r][c] < 0n) { for (let j = 0; j < n; ++j) a[r][j] = -a[r][j]; for (let j = 0; j < m; ++j) u[r][j] = -u[r][j]; }
      const reds = [];
      for (let i = 0; i < r; ++i) {
        let q = a[i][c] / a[r][c];
        if (a[i][c] % a[r][c] < 0n) --q;
        subRow(i, r, q);
        reds.push(`行 ${i} −= ${q} × 行 ${r}`);
      }
      pivots.push(c);
      emit(`pivot (${r}, ${c}) = ${a[r][c]}`, `pivot を正にし、上の行の列 ${c} を floor 除算で 0 以上 pivot 未満にします（${reds.length ? reds.join("、") : "上の行はありません"}）。`, {c, r},
        [panel([[r, c], ...range(0, r).map(i => [i, c])])]);
      ++r;
    }
    emit("form = left·A", `pivot 列 = ${list(pivots)}。0 の行は下に残ります。`, {rank: pivots.length}, [matGrid("form", a, S), matGrid("left", u, S)]);
    return {steps, answers: {}, result: {form: rowsRaw(a), left: rowsRaw(u), pivots: list(pivots)}, raw: `${rowsRaw(a)} | ${rowsRaw(u)} | ${pivots.length ? join(pivots) : "-"}`};
  }

  // ======== 9. GF(2) の多項式（gf2_polynomial.hpp）================================================
  function gf2Polynomial(input) {
    const op = choice(input, "op", ["multiply", "divmod", "gcd", "extended_gcd", "inverse", "power", "is_irreducible"], "multiply", "関数");
    const bits = (key, name) => {
      const t = String(input[key] === undefined || input[key] === "" ? "0" : input[key]).trim();
      const v = /^0b[01]+$/i.test(t) ? BigInt(t) : toBig(t, name);
      if (v >= 1n << 128n) fail(`図では${name}を 2^128 未満にしています。`);
      if (v < 0n) thrown("invalid_argument", `${name}が負です（GF2 polynomial bit pattern must be nonnegative）`);
      return v;
    };
    const a0 = bits("a", "a"), b0 = op === "is_irreducible" ? 0n : bits("b", op === "inverse" || op === "power" ? "modulus" : "b"), e = count(input, "exponent", "exponent", 0, U64_MAX, 5);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const deg = x => (x === 0n ? -1 : x.toString(2).length - 1);
    const text = x => { if (!x) return "0"; const t = []; for (let i = deg(x); i >= 0; --i) if ((x >> BigInt(i)) & 1n) t.push(i === 0 ? "1" : i === 1 ? "x" : `x^${i}`); return t.join(" + "); };
    const bin = x => x.toString(2);
    const desc = x => `${x}（${bin(x)}₂ = ${text(x)}）`;
    const mul = x0 => y0 => { let r = 0n, x = x0, y = y0; while (y) { if (y & 1n) r ^= x; y >>= 1n; x <<= 1n; } return r; };
    const divmod = (a, b, trace) => {
      if (!b) thrown("domain_error", "0 で割りました（GF2 polynomial division by zero）");
      let q = 0n;
      while (deg(a) >= deg(b)) { const shift = BigInt(deg(a) - deg(b)); q ^= 1n << shift; a ^= b << shift; if (trace) trace(shift, q, a); }
      return [q, a];
    };
    const gcdOf = (a, b, trace) => { while (b) { const r = divmod(a, b)[1]; if (trace) trace(a, b, r); [a, b] = [b, r]; } return a; };
    const xgcd = (a, b, trace) => {
      let x = 1n, y = 0n, u = 0n, v = 1n;
      while (b) {
        const [q, r] = divmod(a, b), nx = x ^ mul(q)(u), ny = y ^ mul(q)(v);
        if (trace) trace(a, b, q, r, nx, ny);
        [a, b, x, y, u, v] = [b, r, u, v, nx, ny];
      }
      return [a, x, y];
    };
    const done = (result, rawText) => ({steps, answers: {}, result, raw: rawText});
    emit("入力", "GF(2) 係数の多項式を、ビット i が x^i の係数の整数で表します。足し算・引き算は XOR、掛け算は繰り上がりの無い掛け算です。", {},
      [vars("多項式", [["a", desc(a0)], ...(op === "is_irreducible" ? [] : [[op === "inverse" || op === "power" ? "modulus" : "b", desc(b0)]])])]);
    if (op === "multiply") {
      const rows = [];
      let r = 0n, x = a0, y = b0;
      while (y) { if (y & 1n) r ^= x; rows.push([bin(y), bin(x), y & 1n ? "XOR" : "—", bin(r)]); y >>= 1n; x <<= 1n; }
      emit("a·b：b のビットごとに a をずらして XOR", "b の最下位ビットが 1 なら、いまの x（a を i ビットずらしたもの）を答えに XOR します。", {}, [table("掛け算", ["残りの b", "x", "", "答え（途中）"], rows, {empty: "b = 0：積は 0"}), vars("a·b", [["積", desc(r)]])]);
      return done({value: desc(r)}, S(r));
    }
    if (op === "divmod") {
      const rows = [];
      const [q, r] = divmod(a0, b0, (shift, q, a) => rows.push([S(shift), bin(q), bin(a)]));
      emit("divmod(a, b)：最高次を XOR で消す", "deg(a) ≥ deg(b) の間、b を deg(a) − deg(b) だけずらして XOR し、商にそのビットを立てます。", {}, [table("割り算", ["ずらす量", "商（途中）", "残り"], rows, {empty: "deg(a) < deg(b)：商 0"}), vars("結果", [["商", desc(q)], ["余り", desc(r)]])]);
      return done({quotient: desc(q), remainder: desc(r)}, `${q} ${r}`);
    }
    if (op === "gcd") {
      const rows = [];
      const g = gcdOf(a0, b0, (a, b, r) => rows.push([bin(a), bin(b), bin(r)]));
      emit("gcd：互除法", "(a, b) ← (b, a mod b) を b = 0 まで繰り返します。GF(2) では最高次の係数が 1 なので、結果は自動的にモニックです。", {}, [table("互除法", ["a", "b", "a mod b"], rows, {empty: "b = 0：gcd = a"}), vars("結果", [["gcd", desc(g)]])]);
      return done({gcd: desc(g)}, S(g));
    }
    if (op === "extended_gcd") {
      const rows = [];
      const [g, x, y] = xgcd(a0, b0, (a, b, q, r, nx, ny) => rows.push([bin(a), bin(b), bin(q), bin(r), bin(nx), bin(ny)]));
      emit("拡張 Euclid", "a·first + b·second = gcd を、商 q で (x, y) を (u, v) へ更新しながら求めます（GF(2) では − も XOR）。", {},
        [table("互除法", ["a", "b", "q", "r", "x + q·u", "y + q·v"], rows, {empty: "b = 0"}), vars("結果", [["gcd", desc(g)], ["first", desc(x)], ["second", desc(y)]])]);
      return done({gcd: desc(g), first: desc(x), second: desc(y)}, `${g} ${x} ${y}`);
    }
    if (op === "inverse") {
      if (deg(b0) < 1) thrown("invalid_argument", "法の次数が 1 未満です（GF2 polynomial modulus needs positive degree）");
      const [g, x] = xgcd(a0, b0);
      const ok = g === 1n, r = ok ? divmod(x, b0)[1] : null;
      emit(ok ? "a⁻¹ mod modulus" : "gcd ≠ 1：nullopt", ok ? "拡張 Euclid の first を modulus で割った余りが逆元です。" : "a と modulus が互いに素でないので、逆元はありません。", {},
        [vars("結果", [["gcd", desc(g)], ["逆元", ok ? desc(r) : "nullopt"]])]);
      return done({inverse: ok ? desc(r) : "nullopt"}, ok ? S(r) : "nullopt");
    }
    if (op === "power") {
      if (deg(b0) < 1) thrown("invalid_argument", "法の次数が 1 未満です（GF2 polynomial modulus needs positive degree）");
      const md = x => divmod(x, b0)[1];
      let r = md(1n), a = md(a0), x = e;
      const rows = [];
      for (let bit = 0; x; x >>= 1n, ++bit) {
        if (x & 1n) r = md(mul(r)(a));
        rows.push([S(bit), x & 1n ? "1" : "0", bin(a), bin(r)]);
        if (x > 1n) a = md(mul(a)(a));
      }
      emit("二分累乗（mod modulus）", "result = 1 mod modulus から、指数のビットが 1 なら掛け、次のために a を二乗します（どちらも modulus で割った余り）。", {},
        [table("累乗", ["bit", "値", "a（このビットの冪）", "result"], rows, {empty: "exponent = 0"}), vars("結果", [[`a^${e}`, desc(r)]])]);
      return done({value: desc(r)}, S(r));
    }
    const f = a0;
    if (deg(f) < 1) { emit("次数 1 未満：既約でない", "定数（0 と 1）は既約多項式ではありません。", {}, [vars("結果", [["f", desc(f)], ["既約", "false"]])]); return done({irreducible: "false"}, "0"); }
    const n = deg(f), checks = [];
    let rr = n;
    for (let p = 2; p <= Math.floor(rr / p); ++p) if (rr % p === 0) { checks.push(n / p); while (rr % p === 0) rr /= p; }
    if (rr > 1) checks.push(n / rr);
    const x = divmod(2n, f)[1];
    let h = x, ok = true;
    const rows = [];
    for (let i = 1; i <= n; ++i) {
      h = divmod(mul(h)(h), f)[1];
      let note = "";
      if (checks.includes(i)) { const g = gcdOf(h ^ x, f); note = `gcd(h + x, f) = ${text(g)}`; if (g !== 1n) { ok = false; rows.push([S(i), bin(h), `${note} → 可約`]); break; } }
      rows.push([S(i), bin(h), note]);
    }
    if (ok && h !== x) { ok = false; rows[rows.length - 1][2] += " h ≠ x → 可約"; }
    emit("Rabin の既約判定", `次数 n = ${n}。h = x^(2^i) mod f を二乗で作り、i = n/q（q は n の素因数）で gcd(h + x, f) = 1、最後に h = x を確かめます。`, {irreducible: ok ? "true" : "false"},
      [table("h = x^(2^i) mod f", ["i", "h", "判定"], rows)]);
    return done({irreducible: ok ? "true" : "false"}, ok ? "1" : "0");
  }

  const MODELS = {determinant_any_mod: detAnyMod, determinant_integer: detInteger, semiring_matrix: semiring, pfaffian, permanent, hafnian,
    smith_normal_form: smithModel, hermite_normal_form: hermite, gf2_polynomial: gf2Polynomial};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    const out = MODELS[id](input || {});
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.LinearAlgebraInteger = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
