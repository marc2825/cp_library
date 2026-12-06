// 組合せ論（combinatorics）のうち、旧ページ（math_a・b_12_15・combinatorics_extensions）から移した「数の表・軌道の数え上げ・数列の変換」の
// 16 件の教材用モデル。描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ combinatorics/*.hpp の C++ と同じ漸化式・同じ順序・
// 同じ例外の条件で動かす（値は BigInt で持ち、C++ の mod 演算と同じ正規化をする）。
// C++ が NTT・形式的冪級数の log/exp で計算するところ（Lagrange 反転・標本点のずらし・Lah/Euler 変換）は、同じ式を素朴な多項式演算で
// 計算する（法 998244353 の値は同じ）。そのことは各図解の「図で省略していること」に書く。
// 部品（入力の読み取り・記録・図の部品）は number_theory_basic/modular_model.js（NTModular.helpers）を使う。
//
//   CombSequences.run(id, input) → {steps, answers, result, raw}（形は NTModular と同じ）
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, big, bigs, readOps, recorder, strip, table, grid, vars, last, nmod, gcd, powmod, modInverse, I32_MIN, I32_MAX, I64_MIN, I64_MAX, U64_MAX} = NTM.helpers;
  const P998 = 998244353n;
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const S = x => String(x);
  const join = xs => xs.map(S).join(" ");

  // ---- 入力 -------------------------------------------------------------------------------
  // 法：C++ は long long で受け、0 以下なら invalid_argument
  function modulus(input, key = "modulus") {
    const m = big(input, key, I64_MIN, I64_MAX, "法");
    if (m <= 0n) thrown("invalid_argument", `法 ${m} が正ではありません`);
    return m;
  }
  // 上限 n：C++ は int で受け、負なら invalid_argument。図の上限 limit を超えたら図の誤り
  function bound(input, key, limit, name, kind = "invalid_argument") {
    const n = big(input, key, I32_MIN, I32_MAX, name);
    if (n < 0n) thrown(kind, `${name} = ${n} が負です`);
    if (n > BigInt(limit)) fail(`${name}は図では ${limit} までにしています。`);
    return Number(n);
  }
  // 三角表を格子の行にする（三角の外は空欄）
  const triangle = (rows, width) => rows.map(row => [...row.map(S), ...Array(Math.max(0, width - row.length)).fill("")]);
  const triangleGrid = (title, rows, n, hot) => grid(title, triangle(rows, n + 1), {rowLabels: rows.map((_, i) => `n=${i}`), colLabels: range(0, n + 1).map(k => `k=${k}`), hot});

  // ---- Stirling 数（stirling.hpp）---------------------------------------------------------
  function stirlingTable(kind, n, m) { // stirling_first(n, m, signed) / stirling_second(n, m) と同じ漸化式
    const t = [[1n % m]];
    for (let i = 1; i <= n; ++i) {
      const row = Array(i + 1).fill(0n);
      for (let k = 1; k <= i; ++k) {
        const a = t[i - 1][k - 1];
        if (kind === "second") row[k] = (a + (k < i ? BigInt(k) * t[i - 1][k] % m : 0n)) % m;
        else { const b = k < i ? BigInt(i - 1) * t[i - 1][k] % m : 0n; row[k] = kind === "signed" ? nmod(a - b, m) : (a + b) % m; }
      }
      t.push(row);
    }
    return t;
  }
  const STIRLING = {first: "第 1 種（符号なし）c(n, k)", signed: "第 1 種（符号付き）s(n, k)", second: "第 2 種 S(n, k)"};
  function stirling(input) {
    const kind = String(input.kind);
    if (!STIRLING[kind]) fail("種類は first / signed / second のどれかにしてください。");
    const n = bound(input, "n", 20, "n"), m = modulus(input), k = Number(big(input, "k", 0n, BigInt(n), "k"));
    const {steps, emit} = recorder(), t = [[1n % m]];
    const formula = kind === "second" ? "S(n,k) = S(n−1,k−1) + k·S(n−1,k)" : kind === "signed" ? "s(n,k) = s(n−1,k−1) − (n−1)·s(n−1,k)" : "c(n,k) = c(n−1,k−1) + (n−1)·c(n−1,k)";
    emit(`${STIRLING[kind]} の表（法 ${m}）`, `0 行目は 1 だけです。各行を ${formula} で前の行から作ります（k = n の項では第 2 項を 0 とします）。`,
      {n: 0}, [triangleGrid("三角表", t, n, [[0, 0]])]);
    const full = stirlingTable(kind, n, m);
    for (let i = 1; i <= n; ++i) {
      t.push(full[i]);
      emit(`${i} 行目`, `${formula} を k = 1〜${i} で計算します。k = 0 は ${i > 0 ? "0" : "1"} です。`, {n: i},
        [triangleGrid("三角表", t, n, range(1, i + 1).map(c => [i, c])), strip(`${i} 行目`, full[i].map(S), {labels: range(0, i + 1).map(c => `k=${c}`)})]);
    }
    emit(`表の (${n}, ${k}) は ${full[n][k]}`, `${STIRLING[kind]} の ${n} 行目 ${k} 列目です。`, {value: full[n][k]},
      [triangleGrid("三角表", t, n, [[n, k]])]);
    return {steps, answers: {}, result: {value: S(full[n][k]), row: join(full[n])}, raw: full.map(join).join(" / ")};
  }

  // ---- Eulerian 数（eulerian_numbers.hpp）---------------------------------------------------
  function eulerian(input) {
    const n = bound(input, "n", 20, "n"), m = modulus(input), k = Number(big(input, "k", 0n, BigInt(n), "k"));
    const {steps, emit} = recorder(), t = [[1n % m]];
    emit(`Eulerian 数の表（法 ${m}）`, "A(n, k) は n 要素の順列で上昇がちょうど k 個のものの数です。0 行目は 1 だけです。",
      {n: 0}, [triangleGrid("三角表 A(n, k)", t, n, [[0, 0]])]);
    for (let i = 1; i <= n; ++i) {
      const row = Array(i + 1).fill(0n);
      for (let c = 0; c < i; ++c) {
        const a = c ? BigInt(i - c) * t[i - 1][c - 1] % m : 0n, b = c < i - 1 || i === 1 ? BigInt(c + 1) * t[i - 1][c] % m : 0n;
        row[c] = (a + b) % m;
      }
      t.push(row);
      emit(`${i} 行目`, `A(n,k) = (n−k)·A(n−1,k−1) + (k+1)·A(n−1,k)。新しい最大値 n を、上昇を増やす場所（n−k 通り）と増やさない場所（k+1 通り）へ入れます。末尾 A(${i},${i}) は 0 です。`,
        {n: i}, [triangleGrid("三角表 A(n, k)", t, n, range(0, i).map(c => [i, c]))]);
    }
    emit(`A(${n}, ${k}) = ${t[n][k]}`, `${n} 要素の順列のうち上昇が ${k} 個のものの数（法 ${m}）です。`, {value: t[n][k]}, [triangleGrid("三角表 A(n, k)", t, n, [[n, k]])]);
    return {steps, answers: {}, result: {value: S(t[n][k]), row: join(t[n])}, raw: t.map(join).join(" / ")};
  }

  // ---- Bell 数（bell.hpp）・分割数（partition_numbers.hpp）・Montmort 数（derangements.hpp）------------
  function bell(input) {
    const n = bound(input, "n", 40, "n"), m = modulus(input), {steps, emit} = recorder();
    const answer = [1n % m];
    let row = [1n % m];
    emit(`Bell 三角形（法 ${m}）`, "B(0) = 1。各行は、前の行の末尾から始めて、左の値と前の行の同じ位置の値を足して右へ伸ばします。行頭が Bell 数です。",
      {n: 0}, [strip("三角形の行", row.map(S), {hot: [0]}), strip("Bell 数 B(0..n)", answer.map(S), {labels: answer.map((_, i) => `B${i}`), hot: [0]})]);
    for (let i = 1; i <= n; ++i) {
      const next = [row[row.length - 1]];
      for (let k = 1; k <= i; ++k) next.push((next[k - 1] + row[k - 1]) % m);
      row = next; answer.push(next[0]);
      emit(`${i} 行目：B(${i}) = ${next[0]}`, `行頭は前の行の末尾 ${next[0]}。next[k] = next[k−1] + row[k−1] で ${i + 1} 個に伸ばします。`,
        {n: i, B: next[0]}, [strip(`三角形の ${i} 行目`, next.map(S), {hot: [0]}), strip("Bell 数 B(0..n)", answer.map(S), {labels: answer.map((_, j) => `B${j}`), hot: [i]})]);
    }
    return {steps, answers: {}, result: {value: S(answer[n]), list: join(answer)}, raw: join(answer)};
  }
  function partitions(input) {
    const n = bound(input, "n", 100, "n"), m = modulus(input), {steps, emit} = recorder();
    const answer = Array(n + 1).fill(0n); answer[0] = 1n % m;
    const labels = range(0, n + 1).map(i => `p${i}`);
    emit(`分割数 p(0..${n})（法 ${m}）`, "Euler の五角数定理：p(n) = Σ_{k≥1} (−1)^(k+1) (p(n − k(3k−1)/2) + p(n − k(3k+1)/2))。五角数ごとに +, +, −, −, … の順に足し引きします。",
      {n: 0}, [strip("p(0..n)", answer.map(S), {labels, hot: [0]})]);
    for (let i = 1; i <= n; ++i) {
      const rows = [];
      for (let k = 1; k * (3 * k - 1) / 2 <= i; ++k) for (const p of [k * (3 * k - 1) / 2, k * (3 * k + 1) / 2]) if (p <= i) {
        answer[i] = k % 2 ? (answer[i] + answer[i - p]) % m : nmod(answer[i] - answer[i - p], m);
        rows.push([k, p, k % 2 ? "+" : "−", `p(${i - p}) = ${answer[i - p]}`, S(answer[i])]);
      }
      emit(`p(${i}) = ${answer[i]}`, `五角数 ${rows.map(r => r[1]).join(", ")} だけ戻った値を足し引きします。`, {n: i, p: answer[i]},
        [strip("p(0..n)", answer.map(S), {labels, hot: [i, ...rows.map(r => i - r[1])]}), table(`p(${i}) の計算`, ["k", "五角数", "符号", "戻った値", "途中の和"], rows, {hot: last(rows)})]);
    }
    return {steps, answers: {}, result: {value: S(answer[n]), list: join(answer)}, raw: join(answer)};
  }
  function derangements(input) {
    const n = bound(input, "n", 60, "n"), m = modulus(input), {steps, emit} = recorder();
    const answer = Array(n + 1).fill(0n); answer[0] = 1n % m;
    const labels = range(0, n + 1).map(i => `D${i}`);
    emit(`Montmort 数 D(0..${n})（法 ${m}）`, "D(0) = 1、D(1) = 0。D(n) = (n−1)(D(n−1) + D(n−2))：要素 n の行き先 i を選び（n−1 通り）、i と n を入れ替えるか（D(n−2)）、入れ替えないか（D(n−1)）で分けます。",
      {n: Math.min(n, 1)}, [strip("D(0..n)", answer.map(S), {labels, hot: n ? [0, 1] : [0]})]);
    for (let i = 2; i <= n; ++i) {
      answer[i] = BigInt(i - 1) * ((answer[i - 1] + answer[i - 2]) % m) % m;
      emit(`D(${i}) = ${answer[i]}`, `(${i}−1) × (D(${i - 1}) + D(${i - 2})) = ${i - 1} × (${answer[i - 1]} + ${answer[i - 2]})`, {n: i, D: answer[i]},
        [strip("D(0..n)", answer.map(S), {labels, hot: [i - 2, i - 1, i]})]);
    }
    return {steps, answers: {}, result: {value: S(answer[n]), list: join(answer)}, raw: join(answer)};
  }

  // ---- Bernoulli 数（bernoulli_numbers.hpp）・Narayana 数（narayana.hpp）-------------------------------
  // FactorialTable(max_n, m) の構築：factorials（invalid_argument）→ 最後の逆元（無ければ domain_error）→ 逆階乗
  function factorialTable(maxN, m) {
    if (maxN < 0 || m <= 0n) thrown("invalid_argument", "上限が負か、法が正ではありません（invalid factorial bound or modulus）");
    const fact = [1n % m];
    for (let i = 1; i <= maxN; ++i) fact.push(fact[i - 1] * BigInt(i) % m);
    const inv = modInverse(fact[maxN], m);
    if (inv === null) thrown("domain_error", `${maxN}! = ${fact[maxN]} は mod ${m} で逆元を持ちません`);
    const ifact = Array(maxN + 1).fill(0n); ifact[maxN] = inv;
    for (let i = maxN; i > 0; --i) ifact[i - 1] = ifact[i] * BigInt(i) % m;
    const choose = (a, b) => {
      if (a < 0 || b < 0 || b > a) return 0n;
      if (a > maxN) thrown("out_of_range", `factorial(${a}) は 0〜${maxN} の表の外です`);
      return fact[a] * ifact[b] % m * ifact[a - b] % m;
    };
    return {fact, ifact, choose, maxN};
  }
  function bernoulli(input) {
    const n = Number(big(input, "n", I32_MIN, I32_MAX, "n"));
    if (n < 0 || n === 2147483647) thrown("invalid_argument", `n = ${n} は 0〜2^31 − 2 にしてください（Bernoulli bound）`);
    if (n > 30) fail("nは図では 30 までにしています。");
    const m = modulus(input), {steps, emit} = recorder(), t = factorialTable(n + 1, m);
    const b = [1n % m], labels = range(0, n + 1).map(i => `B${i}`);
    emit(`Bernoulli 数 B(0..${n})（法 ${m}）`, `B(0) = 1。Σ_{k=0}^{i} C(i+1, k)·B(k) = 0（i ≥ 1）から B(i) = −Σ_{k<i} C(i+1,k)·B(k) / (i+1) を順に決めます（B(1) = −1/2 の規約）。` +
      `C++ は FactorialTable(${n + 1}) を作るので、${n + 1}! が法で逆元を持つ必要があります。`, {n: 0}, [strip("B(0..n)", [S(b[0]), ...Array(n).fill("?")], {labels, hot: [0]})]);
    for (let i = 1; i <= n; ++i) {
      let sum = 0n; const rows = [];
      for (let k = 0; k < i; ++k) { const c = t.choose(i + 1, k); sum = (sum + c * b[k]) % m; rows.push([k, S(c), S(b[k]), S(sum)]); }
      b.push(nmod(-sum, m) * modInverse(BigInt(i + 1), m) % m);
      emit(`B(${i}) = ${b[i]}`, `−(${sum}) × (${i + 1})^(−1) mod ${m}`, {i, sum, B: b[i]},
        [strip("B(0..n)", [...b.map(S), ...Array(n - i).fill("?")], {labels, hot: [i]}), table(`Σ C(${i + 1}, k)·B(k)`, ["k", `C(${i + 1},k)`, "B(k)", "途中の和"], rows, {hot: last(rows)})]);
    }
    return {steps, answers: {}, result: {list: join(b), value: S(b[n])}, raw: join(b)};
  }
  function narayana(input) {
    const maxN = bound(input, "bound", 60, "前計算の上限"), m = modulus(input);
    const n = big(input, "n", I64_MIN, I64_MAX, "n"), k = big(input, "k", I64_MIN, I64_MAX, "k");
    const {steps, emit} = recorder(), t = factorialTable(maxN, m);
    emit(`FactorialTable(${maxN})（法 ${m}）`, `階乗と逆階乗を ${maxN} まで作ります。N(n, k) = C(n, k)·C(n, k−1) / n は、n 組の括弧列（Dyck 路）で山がちょうど k 個のものの数です。`,
      {bound: maxN}, [strip("階乗 i!", t.fact.map(S), {labels: t.fact.map((_, i) => `${i}!`)})]);
    let value;
    if (n === 0n && k === 0n) { value = 1n % m; emit("N(0, 0) = 1", "空の括弧列 1 個だけです（C++ も 1 % 法 を返します）。", {value}, [vars("値", [["N(0,0)", S(value)]])]); }
    else if (n <= 0n || k <= 0n || k > n) { value = 0n; emit(`N(${n}, ${k}) = 0`, "n ≤ 0、k ≤ 0、k > n のときは 0 です。", {value}, [vars("値", [["N(n,k)", "0"]])]); }
    else {
      const a = t.choose(Number(n), Number(k)), b = t.choose(Number(n), Number(k - 1n)), inv = modInverse(n % m, m);
      value = a * b % m * inv % m;
      emit(`N(${n}, ${k}) = ${value}`, `C(${n},${k}) × C(${n},${k - 1n}) × ${n}^(−1) = ${a} × ${b} × ${inv} mod ${m}`, {value},
        [table("計算", ["項", "値"], [[`C(${n}, ${k})`, S(a)], [`C(${n}, ${k - 1n})`, S(b)], [`${n}^(−1)`, S(inv)], ["N(n, k)", S(value)]], {hot: [3]})]);
    }
    return {steps, answers: {}, result: {value: S(value)}, raw: S(value)};
  }

  // ---- Burnside の補題（burnside.hpp）・Pólya の数え上げ（polya.hpp）-------------------------------------
  function burnside(input) {
    const m = big(input, "modulus", I64_MIN, I64_MAX, "法"), counts = bigs(input, "fixed", 24, 0n, U64_MAX, "固定点の数"), {steps, emit} = recorder();
    const labels = counts.map((_, i) => `g${i}`);
    if (m === 0n) { // burnside_orbits_exact
      if (!counts.length) thrown("invalid_argument", "群が空です（empty group）");
      let sum = 0n; const rows = [];
      emit(`固定点の数を足す（${counts.length} 個の群要素）`, "Burnside の補題：軌道の数 = 各群要素で動かないものの数の平均。正確な整数で足し、最後に群の位数で割ります。",
        {sum: 0}, [strip("固定点の数", counts.map(S), {labels})]);
      counts.forEach((x, i) => {
        if (sum > U64_MAX - x) thrown("overflow_error", "固定点の数の和が 2^64 − 1 を超えます");
        sum += x; rows.push([`g${i}`, S(x), S(sum)]);
      });
      emit(`和 = ${sum}`, `${counts.map(S).join(" + ")} = ${sum}`, {sum}, [strip("固定点の数", counts.map(S), {labels, hot: range(0, counts.length)}), table("和", ["群要素", "固定点", "途中の和"], rows, {hot: last(rows)})]);
      const size = BigInt(counts.length);
      if (sum % size) thrown("domain_error", `和 ${sum} が群の位数 ${size} で割り切れません（群作用になっていません）`);
      const value = sum / size;
      emit(`軌道の数 = ${sum} / ${size} = ${value}`, "割り切れるので、平均が軌道の数です。", {orbits: value}, [vars("結果", [["固定点の和", S(sum)], ["群の位数", S(size)], ["軌道の数", S(value)]])]);
      return {steps, answers: {}, result: {orbits: S(value)}, raw: S(value)};
    }
    // burnside_orbits(group_order, fixed, modulus)
    if (!counts.length || m < 0n) thrown("invalid_argument", "群の位数か法が正ではありません（invalid group order or modulus）");
    let sum = 0n; const rows = [];
    emit(`固定点の数を mod ${m} で足す`, "各固定点の数を long long で受け、mod で足します。最後に群の位数の逆元を掛けます（法で割れないときは domain_error）。", {sum: 0},
      [strip("固定点の数", counts.map(S), {labels})]);
    counts.forEach((x, i) => {
      if (x > I64_MAX) thrown("invalid_argument", `${i + 1} 番目の固定点の数 ${x} は long long で負になります（negative fixed-point count）`);
      sum = (sum + x % m) % m; rows.push([`g${i}`, S(x), S(sum)]);
    });
    emit(`和 ≡ ${sum} (mod ${m})`, "固定点の数の和です。", {sum}, [table("和", ["群要素", "固定点", "途中の和（mod）"], rows, {hot: last(rows)})]);
    const size = BigInt(counts.length), inv = modInverse(size, m);
    if (inv === null) thrown("domain_error", `群の位数 ${size} は mod ${m} で逆元を持ちません`);
    const value = sum * inv % m;
    emit(`軌道の数 ≡ ${value} (mod ${m})`, `${sum} × ${size}^(−1) = ${sum} × ${inv} mod ${m}`, {orbits: value}, [vars("結果", [["固定点の和", S(sum)], [`${size}^(−1)`, S(inv)], ["軌道の数", S(value)]])]);
    return {steps, answers: {}, result: {orbits: S(value)}, raw: S(value)};
  }
  // 置換の列（1 行 1 個）。viewer の lines は 1 語の行を文字列で返すので、両方を受ける
  function permutations(input) {
    const lines = Array.isArray(input.group) ? input.group : [];
    if (!lines.length) thrown("invalid_argument", "群が空です（invalid group size）");
    if (lines.length > 24) fail("群の要素は図では 24 個までにしています。");
    return lines.map((line, i) => {
      const xs = Array.isArray(line) ? line : String(line).trim().split(/[\s,]+/).filter(Boolean);
      if (xs.length > 12) fail("置換の次数は図では 12 までにしています。");
      return xs.map(x => { const v = Number(x); if (!Number.isInteger(v)) fail(`${i + 1} 行目の置換は整数で書いてください。`); return v; });
    });
  }
  function cycleType(p) { // polya.hpp と同じ順に cycle をたどる
    const used = Array(p.length).fill(false), counts = Array(p.length + 1).fill(0), cycles = [];
    for (let v = 0; v < p.length; ++v) if (!used[v]) {
      const cycle = []; let u = v;
      do { used[u] = true; cycle.push(u); u = p[u]; } while (u !== v);
      ++counts[cycle.length]; cycles.push(cycle);
    }
    return {counts, cycles};
  }
  const lexLess = (a, b) => { for (let i = 0; i < Math.min(a.length, b.length); ++i) if (a[i] !== b[i]) return a[i] < b[i]; return a.length < b.length; };
  const monomial = counts => counts.map((c, i) => (i && c ? `x${i}${c > 1 ? `^${c}` : ""}` : "")).filter(Boolean).join("·") || "1";
  function polya(input) {
    const group = permutations(input), {steps, emit} = recorder();
    const degree = group[0].length, order = BigInt(group.length);
    const terms = new Map(), rows = [];
    for (const [i, p] of group.entries()) {
      if (p.length !== degree) thrown("invalid_argument", `${i + 1} 行目の置換の長さ ${p.length} が 1 行目の ${degree} と違います（permutation degree mismatch）`);
      const used = Array(degree).fill(false);
      for (const v of p) { if (v < 0 || v >= degree || used[v]) thrown("invalid_argument", `${i + 1} 行目は 0〜${degree - 1} の並べ替えではありません（invalid permutation）`); used[v] = true; }
      const {counts, cycles} = cycleType(p), key = counts.join(",");
      terms.set(key, (terms.get(key) || 0n) + 1n);
      rows.push([i, p.join(" "), cycles.map(c => `(${c.join(" ")})`).join(""), monomial(counts)]);
    }
    emit(`巡回指数（群の位数 ${order}、次数 ${degree}）`, "各置換を巡回に分け、長さ i の巡回の個数 c_i を数えます。巡回指数 Z = (1/|G|) Σ_g Π x_i^{c_i} です。",
      {order, degree}, [table("置換と巡回", ["#", "置換", "巡回", "項"], rows)]);
    const keys = [...terms.keys()].map(k => k.split(",").map(Number)).sort((a, b) => (lexLess(a, b) ? -1 : lexLess(b, a) ? 1 : 0));
    const termRows = keys.map(c => [monomial(c), S(terms.get(c.join(",")))]);
    emit(`項をまとめる（${keys.length} 種類）`, "同じ巡回の型の置換をまとめます（C++ は std::map で型の辞書順に並べます）。", {terms: keys.length},
      [table("巡回指数の項", ["型", "個数"], termRows)]);
    const m = modulus(input), colors = big(input, "colors", I64_MIN, I64_MAX, "色の数");
    function evaluate(weights, label) {
      let sum = 0n; const out = [];
      for (const c of keys) {
        let value = terms.get(c.join(",")) % m;
        for (let i = 1; i <= degree; ++i) if (c[i]) value = value * powmod(weights[i], BigInt(c[i]), m) % m;
        sum = (sum + value) % m; out.push([monomial(c), S(terms.get(c.join(","))), S(value), S(sum)]);
      }
      const inv = modInverse(order % m, m);
      if (inv === null) thrown("domain_error", `群の位数 ${order} は mod ${m} で逆元を持ちません`);
      const value = sum * inv % m;
      emit(`${label} = ${value}`, `各項の x_i に重みを代入して足し（${sum}）、群の位数 ${order} の逆元を掛けます。`, {sum, value},
        [table(`${label}：代入した値`, ["型", "個数", "値", "途中の和"], out, {hot: last(out)})]);
      return value;
    }
    if (colors < 0n) thrown("invalid_argument", `色の数 ${colors} が負です（negative color count）`);
    const a = evaluate(Array(degree + 1).fill(colors), `colorings(${colors})`);
    const w = bigs(input, "weights", 13, I64_MIN, I64_MAX, "重み");
    let b = null;
    if (w.length) {
      if (w.length !== degree + 1) thrown("invalid_argument", `重みは次数 + 1 = ${degree + 1} 個にしてください（invalid cycle weights）`);
      b = evaluate(w, `evaluate(${w.join(", ")})`);
    }
    const raw = `${keys.map(c => `${c.join(" ")}:${terms.get(c.join(","))}`).join(",")} | ${a} ${b === null ? "-" : b}`;
    return {steps, answers: {}, result: {colorings: S(a), ...(b === null ? {} : {evaluate: S(b)})}, raw};
  }

  // ---- 数列の変換（stirling_transform.hpp・binomial_transform.hpp・factorial_basis.hpp）------------------
  function sequence(input, m) {
    if (!Array.isArray(input.a)) fail("数列を空白区切りで書いてください。");
    if (input.a.length > 16) fail("数列は図では 16 項までにしています。");
    return bigs(input, "a", 16, I64_MIN, I64_MAX, "数列");
  }
  function transform(input, title, tableOf, accumulate, note) {
    const m = modulus(input), a = sequence(input, m), {steps, emit} = recorder();
    if (!a.length) { emit(`${title}：空の数列`, "空の数列は空を返します。", {n: 0}, [strip("結果", [], {empty: "空です。"})]); return {steps, answers: {}, result: {b: "（空）"}, raw: ""}; }
    const n = a.length - 1, t = tableOf(n, m), b = Array(a.length).fill(0n), labels = a.map((_, i) => `[${i}]`);
    emit(title, note, {n}, [strip("入力 a", a.map(x => S(nmod(x, m))), {labels}), triangleGrid("係数の表", t, n, [])]);
    for (let i = 0; i <= n; ++i) {
      const rows = accumulate(i, n, t, a, b, m);
      emit(`b[${i}] = ${b[i]}`, `${i} 行目の係数と a を掛けて足します。`, {i, b: b[i]},
        [strip("結果 b", b.map((x, j) => (j <= i ? S(x) : "?")), {labels, hot: [i]}), triangleGrid("係数の表", t, n, range(0, i + 1).map(k => [i, k])),
          table(`b[${i}] の項`, ["k", "係数", "a[k]", "途中の和"], rows, {hot: last(rows), place: "details"})]);
    }
    return {steps, answers: {}, result: {b: join(b)}, raw: join(b)};
  }
  function stirlingTransform(input) {
    const inverse = String(input.direction) === "inverse";
    return transform(input, inverse ? "逆 Stirling 変換 b[n] = Σ s(n,k)·a[k]（符号付き第 1 種）" : "Stirling 変換 b[n] = Σ S(n,k)·a[k]（第 2 種）",
      (n, m) => stirlingTable(inverse ? "signed" : "second", n, m),
      (i, n, t, a, b, m) => range(0, i + 1).map(k => { b[i] = (b[i] + t[i][k] * nmod(a[k], m)) % m; return [k, S(t[i][k]), S(nmod(a[k], m)), S(b[i])]; }),
      "第 2 種 Stirling 数 S(n,k) は n 個を k 組に分ける方法の数です。逆変換は符号付き第 1 種 s(n,k) の表を使います。");
  }
  function pascal(n, m) { const rows = []; for (let i = 0; i <= n; ++i) { const r = Array(i + 1).fill(1n % m); for (let k = 1; k < i; ++k) r[k] = (rows[i - 1][k - 1] + rows[i - 1][k]) % m; rows.push(r); } return rows; }
  function binomialTransform(input) {
    const inverse = String(input.direction) === "inverse";
    return transform(input, inverse ? "逆二項変換 b[n] = Σ (−1)^(n−k) C(n,k)·a[k]" : "二項変換 b[n] = Σ C(n,k)·a[k]", pascal,
      (i, n, t, a, b, m) => range(0, i + 1).map(k => { const term = t[i][k] * nmod(a[k], m) % m; b[i] = inverse && (i - k) % 2 ? nmod(b[i] - term, m) : (b[i] + term) % m; return [k, `${inverse && (i - k) % 2 ? "−" : ""}${t[i][k]}`, S(nmod(a[k], m)), S(b[i])]; }),
      "Pascal の三角形（加算だけ。合成数の法でもよい）の係数を掛けて足します。逆は (−1)^(n−k) を掛けます。");
  }
  const BASIS = {
    power_to_falling: ["冪基底 → 下降階乗基底", false, false], power_to_rising: ["冪基底 → 上昇階乗基底", false, true],
    falling_to_power: ["下降階乗基底 → 冪基底", true, false], rising_to_power: ["上昇階乗基底 → 冪基底", true, true],
  };
  function factorialBasis(input) {
    const def = BASIS[String(input.kind)];
    if (!def) fail("変換は power_to_falling / power_to_rising / falling_to_power / rising_to_power のどれかにしてください。");
    const [title, toPower, rising] = def, m = modulus(input), a = sequence(input, m), {steps, emit} = recorder();
    if (!a.length) { emit(`${title}：空の数列`, "空の数列は空を返します。", {n: 0}, [strip("結果", [], {empty: "空です。"})]); return {steps, answers: {}, result: {b: "（空）"}, raw: ""}; }
    const n = a.length - 1, t = toPower ? stirlingTable(rising ? "first" : "signed", n, m) : stirlingTable("second", n, m), b = Array(a.length).fill(0n), labels = a.map((_, i) => `[${i}]`);
    emit(title, toPower ? `x の${rising ? "上昇" : "下降"}階乗 = Σ ${rising ? "c" : "s"}(k, j)·x^j（第 1 種 Stirling 数${rising ? "" : "、符号付き"}）を使い、係数 a[k] を冪 x^j の係数へ配ります。`
      : `x^k = Σ S(k, j)·x の${rising ? "上昇階乗（符号 (−1)^(k−j) を付ける）" : "下降階乗"}（第 2 種 Stirling 数）を使い、係数 a[k] を階乗基底の係数へ配ります。`,
      {n}, [strip("入力 a（昇冪・次数順）", a.map(x => S(nmod(x, m))), {labels}), triangleGrid("係数の表", t, n, [])]);
    for (let k = 0; k <= n; ++k) {
      const rows = [];
      for (let j = 0; j <= k; ++j) {
        const term = a[k] * t[k][j], sub = !toPower && rising && (k - j) % 2;
        b[j] = sub ? nmod(b[j] - nmod(term, m), m) : nmod(b[j] + term, m);
        rows.push([j, `${sub ? "−" : ""}${t[k][j]}`, S(b[j])]);
      }
      emit(`a[${k}] を配る`, `a[${k}] = ${nmod(a[k], m)} に ${k} 行目の係数を掛けて b[0..${k}] へ足します。`, {k},
        [strip("結果 b", b.map(S), {labels, hot: range(0, k + 1)}), triangleGrid("係数の表", t, n, range(0, k + 1).map(j => [k, j])), table(`a[${k}] の配り先`, ["j", "係数", "b[j]"], rows, {place: "details"})]);
    }
    return {steps, answers: {}, result: {b: join(b)}, raw: join(b)};
  }

  // ---- 二項係数の累積和（binomial_prefix_sum.hpp）----------------------------------------------------
  function binomialPrefixSum(input) {
    const maxN = bound(input, "bound", 30, "前計算の上限"), m = modulus(input), ops = readOps(input, {prefix: 2, sum: 3}, 8, 1000n, "引数");
    const {steps, emit} = recorder(), rows = pascal(maxN, m), prefix = rows.map(r => { const p = []; r.forEach((x, k) => p.push(k ? (p[k - 1] + x) % m : x)); return p; });
    emit(`BinomialPrefixSum(${maxN})（法 ${m}）`, "Pascal の三角形を加算だけで作り、各行の累積和 Σ_{j≤k} C(n, j) を持ちます。合成数の法でも使えます。", {bound: maxN},
      [triangleGrid("累積和の表 Σ_{j≤k} C(n, j)", prefix, maxN, [])]);
    const answers = {}, at = (n, k) => { if (n < 0n || k < 0n) return 0n; if (n > BigInt(maxN)) thrown("out_of_range", `n = ${n} が表（0〜${maxN}）の外です`); return prefix[Number(n)][Number(k < n ? k : n)]; };
    ops.forEach(([name, n, a, b], i) => {
      let value, detail, hot = [];
      if (name === "prefix") { value = at(n, a); detail = `Σ_{j=0}^{${a}} C(${n}, j) は表の (${n}, ${a < n ? a : n}) です。`; if (n <= BigInt(maxN)) hot = [[Number(n), Number(a < n ? a : n)]]; }
      else {
        if (n < 0n || a >= b || b <= 0n) { value = 0n; detail = "l ≥ r なので 0 です。"; }
        else {
          if (n > BigInt(maxN)) thrown("out_of_range", `n = ${n} が表（0〜${maxN}）の外です`);
          const l = a, r = b < n + 1n ? b : n + 1n;
          if (l >= r) { value = 0n; detail = `r を n + 1 = ${n + 1n} に切ると空の区間なので 0 です。`; }
          else { const hi = at(n, r - 1n), lo = at(n, l - 1n); value = nmod(hi - lo, m); detail = `表の (${n}, ${r - 1n}) − (${n}, ${l - 1n}) = ${hi} − ${lo}`; hot = [[Number(n), Number(r - 1n)], ...(l ? [[Number(n), Number(l - 1n)]] : [])]; }
        }
      }
      answers[i] = S(value);
      emit(`${name}(${[n, a, ...(name === "sum" ? [b] : [])].join(", ")}) = ${value}`, detail, {value}, [triangleGrid("累積和の表 Σ_{j≤k} C(n, j)", prefix, maxN, hot)], i);
    });
    return {steps, answers, result: {}, raw: Object.values(answers).join(" ")};
  }

  // ---- 法 998244353 の多項式（素朴な掛け算・指数）-----------------------------------------------------
  const nrm = x => nmod(BigInt(x), P998);
  const inv998 = x => powmod(x, P998 - 2n, P998);
  function mulTrunc(a, b, n) { const c = Array(n).fill(0n); for (let i = 0; i < a.length && i < n; ++i) if (a[i]) for (let j = 0; j < b.length && i + j < n; ++j) c[i + j] = (c[i + j] + a[i] * b[j]) % P998; return c; }
  function ints(input, key, max, name) {
    const xs = input[key] === undefined ? [] : input[key];
    if (!Array.isArray(xs)) fail(`${name}を空白区切りで書いてください。`);
    if (xs.length > max) fail(`${name}は図では ${max} 項までにしています。`);
    return bigs(input, key, max, I32_MIN, I32_MAX, name);
  }
  // Lagrange 反転（lagrange_inversion.hpp）
  function lagrange(input) {
    const n = Number(big(input, "n", 0n, 30n, "n")), phi = ints(input, "phi", 31, "φ"), f = ints(input, "f", 31, "F"), {steps, emit} = recorder();
    if (n === 0) {
      const value = f.length ? nrm(f[0]) : 0n;
      emit(`[x^0] F(g) = ${value}`, "g(0) = 0 なので F(g) の定数項は F の定数項です（F が空なら 0）。", {value}, [vars("値", [["n", "0"], ["答え", S(value)]])]);
      return {steps, answers: {}, result: {value: S(value)}, raw: S(value)};
    }
    let power = Array(n).fill(0n); power[0] = 1n;
    const ph = phi.map(nrm);
    emit(`φ(t)^${n} を mod t^${n} で求める`, `g = x·φ(g) のとき [x^n] F(g) = [t^(n−1)] F'(t)·φ(t)^n / n。まず φ^n の t^0〜t^(n−1) の係数を作ります（C++ は fps_pow で log/exp）。`, {k: 0},
      [strip("φ(t)", ph.map(S), {labels: ph.map((_, i) => `t^${i}`)}), strip("φ(t)^0", power.map(S), {labels: power.map((_, i) => `t^${i}`)})]);
    for (let k = 1; k <= n; ++k) {
      power = mulTrunc(power, ph, n);
      if (k === n || k <= 3) emit(`φ(t)^${k}`, `前の冪に φ(t) を掛け、t^${n} 以上を捨てます。`, {k}, [strip(`φ(t)^${k} mod t^${n}`, power.map(S), {labels: power.map((_, i) => `t^${i}`), hot: k === n ? range(0, n) : []})]);
    }
    let result = 0n; const rows = [];
    for (let i = 1; i < f.length && i <= n; ++i) {
      const term = BigInt(i) * nrm(f[i]) % P998 * power[n - i] % P998;
      result = (result + term) % P998; rows.push([i, S(nrm(f[i])), S(power[n - i]), S(term), S(result)]);
    }
    const value = result * inv998(BigInt(n)) % P998;
    emit(`[x^${n}] F(g) = ${value}`, `Σ_i i·F[i]·[t^(n−i)]φ^n = ${result}、これを n = ${n} で割ります（mod 998244353）。`, {sum: result, value},
      [table("i·F[i]·[t^(n−i)] φ(t)^n", ["i", "F[i]", `[t^${n}−i]φ^n`, "項", "途中の和"], rows, {hot: last(rows)}), vars("値", [["和", S(result)], ["÷ n", S(value)]])]);
    return {steps, answers: {}, result: {value: S(value)}, raw: S(value)};
  }
  // 標本点のずらし（shift_sample_points.hpp）：f(0..n−1) から f(first..first+count−1)
  function shiftSamples(input) {
    const ys = ints(input, "samples", 16, "f(0), f(1), …").map(nrm), first = big(input, "first", I64_MIN, I64_MAX, "first"), count = Number(big(input, "count", 0n, 16n, "count"));
    const {steps, emit} = recorder(), n = ys.length;
    if (!count) { emit("count = 0", "空の列を返します。", {count}, [strip("結果", [], {empty: "空です。"})]); return {steps, answers: {}, result: {values: "（空）"}, raw: ""}; }
    if (!n) { const zeros = Array(count).fill("0"); emit("標本点がない", "次数 < 0 の多項式（0）とみなし、0 を count 個返します。", {count}, [strip("結果", zeros)]); return {steps, answers: {}, result: {values: zeros.join(" ")}, raw: zeros.join(" ")}; }
    const out = [];
    emit(`f(0..${n - 1}) から f(${first}..)`, `次数 < ${n} の多項式 f を f(0..${n - 1}) で決め、x = first から ${count} 点の値を求めます（mod 998244353。C++ は補間と多点評価を NTT で行います）。ここでは Lagrange の式 f(x) = Σ_i f(i)·Π_{j≠i} (x−j)/(i−j) で計算します。`,
      {first, count}, [strip("標本点 f(0..n−1)", ys.map(S), {labels: ys.map((_, i) => `f(${i})`)})]);
    let x = nmod(first, P998);
    for (let t = 0; t < count; ++t) {
      let value = 0n; const rows = [];
      for (let i = 0; i < n; ++i) {
        let num = 1n, den = 1n;
        for (let j = 0; j < n; ++j) if (j !== i) { num = num * nmod(x - BigInt(j), P998) % P998; den = den * nmod(BigInt(i - j), P998) % P998; }
        const w = num * inv998(den) % P998; value = (value + ys[i] * w) % P998; rows.push([i, S(ys[i]), S(w), S(value)]);
      }
      out.push(value);
      emit(`f(${x}) = ${value}`, `x = ${x} での Lagrange 基底の重みを掛けて足します。`, {x, value},
        [strip("結果", out.map(S), {labels: out.map((_, j) => `f(${nmod(first + BigInt(j), P998)})`), hot: [t]}), table(`x = ${x} での重み`, ["i", "f(i)", "重み", "途中の和"], rows, {hot: last(rows), place: "details"})]);
      x = x + 1n === P998 ? 0n : x + 1n;
    }
    return {steps, answers: {}, result: {values: join(out)}, raw: join(out)};
  }
  // Lah・Euler 変換（combinatorial_transforms.hpp）
  const CT = {lah: "Lah 変換", lah_inverse: "逆 Lah 変換", euler: "Euler 変換", euler_inverse: "逆 Euler 変換"};
  function combinatorialTransforms(input) {
    const kind = String(input.kind);
    if (!CT[kind]) fail("変換は lah / lah_inverse / euler / euler_inverse のどれかにしてください。");
    const a = ints(input, "a", 20, "数列 a"), n = a.length, {steps, emit} = recorder(), labels = a.map((_, i) => `[${i}]`);
    if (!n) { emit(`${CT[kind]}：空の数列`, "空の数列は空を返します。", {n: 0}, [strip("結果", [], {empty: "空です。"})]); return {steps, answers: {}, result: {b: "（空）"}, raw: ""}; }
    const an = a.map(nrm);
    const fac = [1n]; for (let i = 1; i < n; ++i) fac.push(fac[i - 1] * BigInt(i) % P998);
    const ifac = fac.map(inv998);
    let b;
    if (kind.startsWith("lah")) {
      const inverse = kind === "lah_inverse";
      b = Array(n).fill(0n); b[0] = an[0];
      emit(CT[kind], `b[i] = Σ_j L(i, j)·a[j]、L(i, j) = C(i−1, j−1)·i!/j!（Lah 数${inverse ? "。逆は (−1)^(i−j) を掛ける" : ""}）。C++ は a[j]/(j!(j−1)!) と ${inverse ? "(−1)^t" : ""}1/t! の畳み込みに i!(i−1)! を掛けます。b[0] = a[0]。`,
        {n}, [strip("入力 a", an.map(S), {labels}), strip("結果 b", [S(b[0]), ...Array(n - 1).fill("?")], {labels, hot: [0]})]);
      for (let i = 1; i < n; ++i) {
        let s = 0n; const rows = [];
        for (let j = 1; j <= i; ++j) {
          const left = an[j] * ifac[j] % P998 * ifac[j - 1] % P998, right = inverse && (i - j) % 2 ? nmod(-ifac[i - j], P998) : ifac[i - j];
          s = (s + left * right) % P998; rows.push([j, S(left), S(right), S(s)]);
        }
        b[i] = s * fac[i] % P998 * fac[i - 1] % P998;
        emit(`b[${i}] = ${b[i]}`, `畳み込みの ${i} 項目 ${s} に ${i}!·${i - 1}! を掛けます。`, {i, b: b[i]},
          [strip("結果 b", b.map((x, j) => (j <= i ? S(x) : "?")), {labels, hot: [i]}), table(`b[${i}] の畳み込み`, ["j", "a[j]/(j!(j−1)!)", "右の係数", "途中の和"], rows, {hot: last(rows), place: "details"})]);
      }
    } else if (kind === "euler") {
      if (an[0] !== 0n) thrown("invalid_argument", "Euler 変換は a[0] = 0 が必要です（invalid Euler constant term）");
      const c = Array(n).fill(0n);
      for (let d = 1; d < n; ++d) { const v = BigInt(d) * an[d] % P998; for (let j = d; j < n; j += d) c[j] = (c[j] + v) % P998; }
      for (let i = 1; i < n; ++i) c[i] = c[i] * inv998(BigInt(i)) % P998;
      emit("Euler 変換：log を作る", "Π_k (1 − x^k)^(−a[k]) の log は Σ_i x^i/i · Σ_{d|i} d·a[d] です。約数ごとに d·a[d] を配り、i で割ります。", {n},
        [strip("入力 a", an.map(S), {labels}), strip("log の係数", c.map(S), {labels, hot: range(1, n)})]);
      b = Array(n).fill(0n); b[0] = 1n;
      for (let i = 1; i < n; ++i) {
        let s = 0n; for (let k = 1; k <= i; ++k) s = (s + BigInt(k) * c[k] % P998 * b[i - k]) % P998;
        b[i] = s * inv998(BigInt(i)) % P998;
        emit(`b[${i}] = ${b[i]}`, `exp を b' = (log)'·b から 1 項ずつ：b[i] = (1/i) Σ_k k·log[k]·b[i−k]（C++ は fps_exp）。`, {i, b: b[i]},
          [strip("結果 b", b.map((x, j) => (j <= i ? S(x) : "?")), {labels, hot: [i]})]);
      }
    } else {
      if (an[0] !== 1n) thrown("invalid_argument", "逆 Euler 変換は a[0] = 1 が必要です（invalid Euler constant term）");
      const lg = Array(n).fill(0n);
      for (let i = 1; i < n; ++i) { let s = 0n; for (let k = 1; k < i; ++k) s = (s + BigInt(k) * lg[k] % P998 * an[i - k]) % P998; lg[i] = nmod(an[i] - s * inv998(BigInt(i)), P998); }
      emit("逆 Euler 変換：log を作る", "a の log（C++ は fps_log）を作り、i 倍して Σ_{d|i} d·b[d] の形にします。", {n},
        [strip("入力 a", an.map(S), {labels}), strip("log の係数", lg.map(S), {labels, hot: range(1, n)})]);
      b = lg.map((x, i) => x * BigInt(i) % P998);
      for (let d = 1; d < n; ++d) {
        const value = b[d];
        for (let j = d + d; j < n; j += d) b[j] = nmod(b[j] - value, P998);
        b[d] = value * inv998(BigInt(d)) % P998;
        emit(`b[${d}] = ${b[d]}`, `d = ${d} の分を倍数 ${d + d}, ${d + d + d}, … から引き、d で割ります。`, {d, b: b[d]},
          [strip("結果 b", b.map((x, j) => (j <= d ? S(x) : `(${x})`)), {labels, hot: [d]})]);
      }
    }
    return {steps, answers: {}, result: {b: join(b)}, raw: join(b)};
  }

  const MODELS = {
    stirling, bell, partition_numbers: partitions, derangements, burnside, polya, eulerian_numbers: eulerian, bernoulli_numbers: bernoulli, narayana,
    stirling_transform: stirlingTransform, binomial_transform: binomialTransform, factorial_basis: factorialBasis, binomial_prefix_sum: binomialPrefixSum,
    lagrange_inversion: lagrange, shift_sample_points: shiftSamples, combinatorial_transforms: combinatorialTransforms,
  };
  const api = {MODES: Object.keys(MODELS), STIRLING, BASIS, CT, helpers: {factorialTable, stirlingTable, pascal, modulus, bound, triangleGrid}, run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    return {...out, steps: clone(out.steps), result: clone(out.result), answers: clone(out.answers)};
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.CombSequences = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
