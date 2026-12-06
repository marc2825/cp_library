// 数論の畳み込み・総和（number_theory_convolution）のうち、64 ビットの素数判定と素因数分解の図解の教材用モデル。
// miller_rabin.hpp の is_prime_64 と pollard_rho.hpp の factorize_64 を、BigInt で同じ手順・同じ乱数列のまま動かす
// （小さい素数での割り算、7 つの基底、SplitMix の乱数、Brent の倍増と 128 回まとめた GCD、g = n のときの戻り直しまで C++ と同じ）。
//
//   NTCFactor.run(id, input) → {steps, answers, result, raw}（形は ../number_theory_basic/modular_model.js と同じ）
// 部品（入力の読み取り・記録・図の部品）は ../number_theory_basic/modular_model.js（NTModular.helpers）を使う。
(function (root) {
  "use strict";
  const NTM = typeof module !== "undefined" && module.exports ? require("../number_theory_basic/modular_model.js") : root.NTModular;
  const {clone, fail, thrown, big, recorder, strip, table, vars, gcd, U64_MAX} = NTM.helpers;
  const MASK = U64_MAX;
  const SMALL = [2n, 3n, 5n, 7n, 11n, 13n, 17n, 19n, 23n, 29n, 31n, 37n];
  const BASES = [2n, 325n, 9375n, 28178n, 450775n, 9780504n, 1795265022n];
  function power(a, b, m) { let r = 1n; while (b) { if (b & 1n) r = r * a % m; b >>= 1n; if (b) a = a * a % m; } return r; }
  const absDiff = (a, b) => (a > b ? a - b : b - a);

  // ---- Miller–Rabin（is_prime_64）。trace があれば判定の途中を書き込む -------------------------
  function isPrime64(n, trace) {
    if (n < 2n) { if (trace) trace.reason = "2 未満"; return false; }
    for (const p of SMALL) if (n % p === 0n) { if (trace) { trace.small = p; trace.reason = n === p ? `小さい素数 ${p} そのもの` : `${p} で割り切れる`; } return n === p; }
    let d = n - 1n, s = 0;
    while (!(d & 1n)) { d >>= 1n; ++s; }
    if (trace) Object.assign(trace, {d, s, bases: []});
    for (const base of BASES) {
      const a = base % n, row = {base, a, xs: []};
      if (trace) trace.bases.push(row);
      if (!a) { row.verdict = "skip"; continue; }
      let x = power(a, d, n);
      row.xs.push(x);
      if (x === 1n || x === n - 1n) { row.verdict = "pass"; continue; }
      let pass = false;
      for (let r = 1; r < s; ++r) { x = x * x % n; row.xs.push(x); if (x === n - 1n) { pass = true; break; } }
      row.verdict = pass ? "pass" : "witness";
      if (!pass) { if (trace) trace.reason = `基底 ${base} が合成数の証拠`; return false; }
    }
    if (trace) trace.reason = "7 つの基底をすべて通過";
    return true;
  }

  function primality(input) {
    const n = big(input, "n", 0n, U64_MAX, "n"), {steps, emit} = recorder(), trace = {};
    const result = isPrime64(n, trace);
    emit(`is_prime_64(${n})`, "2 未満は素数ではありません。次に 2〜37 の 12 個の小さい素数で割り、割り切れたらその素数そのものかどうかで決まります。",
      {n}, [strip("小さい素数で割る（2〜37）", SMALL.map(String), {hot: trace.small ? [SMALL.indexOf(trace.small)] : [],
        states: SMALL.map(p => (trace.small === p ? (n === p ? "mark" : "changed") : trace.small && p > trace.small ? "pending" : n >= 2n ? "outside" : "pending"))})]);
    if (n < 2n || trace.small) {
      emit(result ? "素数" : "素数ではない", `${trace.reason}なので、${result ? "素数" : "素数ではありません"}。基底による判定はしません。`, {n, result}, [vars("判定", [["n", n], ["理由", trace.reason], ["is_prime_64", result]])]);
      return {steps, answers: {}, result: {is_prime: String(result)}, raw: result ? "1" : "0"};
    }
    const {d, s} = trace, rows = [];
    emit(`n − 1 = 2^${s} × ${d}`, "n − 1 を 2 で割れるだけ割り、奇数 d と回数 s に分けます。n が素数なら、どの a でも a^d ≡ 1 か、a^(2^r·d) ≡ −1（r < s）のどれかが成り立ちます。",
      {n, d, s}, [vars("分解", [["n − 1", n - 1n], ["d（奇数）", d], ["s", s]])]);
    for (const row of trace.bases) {
      const text = row.verdict === "skip" ? "a = base mod n が 0 なので、この基底は飛ばします。"
        : row.verdict === "pass" ? (row.xs.length === 1 ? (row.xs[0] === 1n ? "a^d mod n = 1 なので通過します。" : `a^d mod n = ${row.xs[0]}（n − 1）なので通過します。`) : `二乗を続けて n − 1 = ${n - 1n} が出たので通過します。`)
        : `a^d が 1 でも n − 1 でもなく、s − 1 回二乗しても n − 1 が出ません。n は合成数です（a = ${row.a} が証拠）。`;
      rows.push([row.base, row.a, row.verdict === "skip" ? "—" : row.xs.join(" → "), row.verdict === "skip" ? "飛ばす" : row.verdict === "pass" ? "通過" : "証拠"]);
      emit(`基底 ${row.base}${row.verdict === "witness" ? "：合成数の証拠" : ""}`, text, {a: row.a, x: row.xs.length ? row.xs[row.xs.length - 1] : null},
        [table(`基底ごとの列（a^d, a^(2d), …）。n − 1 = ${n - 1n}`, ["base", "a = base mod n", "x の列", "判定"], rows, {hot: [rows.length - 1]})]);
    }
    emit(result ? "素数" : "合成数", result ? "7 つの基底（2, 325, 9375, 28178, 450775, 9780504, 1795265022）をすべて通過しました。この組は 2^64 未満のすべての合成数に証拠を持つので、判定は確定です。"
      : `${trace.reason}なので合成数です。`, {n, result}, [table("基底ごとの列", ["base", "a = base mod n", "x の列", "判定"], rows)]);
    return {steps, answers: {}, result: {is_prime: String(result)}, raw: result ? "1" : "0"};
  }

  // ---- Pollard–Rho（factorize_64）---------------------------------------------------------
  // SplitMix64。state は C++ の参照引数と同じく、呼び出しをまたいで進む
  function random(rng) {
    rng.state = (rng.state + 0x9e3779b97f4a7c15n) & MASK;
    let x = rng.state;
    x = ((x ^ (x >> 30n)) * 0xbf58476d1ce4e5b9n) & MASK;
    x = ((x ^ (x >> 27n)) * 0x94d049bb133111ebn) & MASK;
    return x ^ (x >> 31n);
  }
  // divisor(n, state)。log に試行と倍増の記録を残す
  function divisor(n, rng, log) {
    for (const p of [2n, 3n, 5n]) if (n % p === 0n) { log.push({kind: "small", p}); return p; }
    for (;;) {
      const y0 = random(rng) % (n - 1n) + 1n, c = random(rng) % (n - 1n) + 1n;
      let y = y0, g = 1n, r = 1n, x = 0n, saved = 0n;
      const step = v => { const z = v * v % n; return z >= n - c ? z - (n - c) : z + c; };
      const rounds = [];
      log.push({kind: "try", y: y0, c, rounds});
      while (g === 1n && r <= 1n << 20n) {
        x = y;
        for (let i = 0n; i < r; ++i) y = step(y);
        let batches = 0;
        for (let k = 0n; k < r && g === 1n; k += 128n) {
          saved = y;
          let product = 1n;
          const len = r - k < 128n ? r - k : 128n;
          for (let i = 0n; i < len; ++i) { y = step(y); product = product * absDiff(x, y) % n; }
          g = gcd(product, n);
          ++batches;
        }
        rounds.push({r, x, y, batches, g});
        r *= 2n;
      }
      if (g === n) {
        let back = 0;
        do { saved = step(saved); g = gcd(absDiff(x, saved), n); ++back; } while (g === 1n);
        log.push({kind: "back", g, back});
      }
      if (g > 1n && g < n) { log.push({kind: "found", g}); return g; }
      log.push({kind: "retry", g});
    }
  }
  function rho(input) {
    const n = big(input, "n", 0n, U64_MAX, "n"), seed = big(input, "seed", 0n, U64_MAX, "seed");
    if (!n) thrown("invalid_argument", "factorize_64(0) は正の整数ではありません");
    const {steps, emit} = recorder(), rng = {state: seed}, result = [], stack = [n];
    const show = () => [strip("スタック（右端から取り出す）", stack.map(String), {hot: stack.length ? [stack.length - 1] : [], empty: "空です。"}),
      strip("見つけた素因数（見つけた順）", result.map(String), {states: result.map(() => "mark"), empty: "まだありません。"})];
    emit(`factorize_64(${n})`, `スタックに n を積みます。取り出した数が素数なら答えへ、合成数なら Pollard–Rho で約数 d を 1 つ見つけ、d と v/d を積み直します。乱数の状態は seed = ${seed} から始め、呼び出しをまたいで進みます。`,
      {n, seed}, show());
    while (stack.length) {
      const v = stack.pop();
      if (v === 1n) { emit("1 を取り出す", "1 は素因数を持たないので捨てます。", {v}, show()); continue; }
      if (isPrime64(v)) { result.push(v); emit(`${v} は素数`, "Miller–Rabin（is_prime_64）で素数と分かったので、答えに加えます。", {v}, show()); continue; }
      const log = [], d = divisor(v, rng, log);
      for (const item of log) {
        if (item.kind === "small") emit(`${v} は ${item.p} で割り切れる`, "divisor は最初に 2・3・5 で割れるかを調べ、割れればその数を返します。", {v, d: item.p}, show());
        else if (item.kind === "try") {
          const rows = item.rounds.map(o => [o.r, o.x, o.y, o.batches, o.g]), lastRound = item.rounds[item.rounds.length - 1];
          emit(`${v} に Rho：c = ${item.c}`, `y = ${item.y}、f(z) = z² + c (mod v) の列を進めます。区間の長さ r を 1, 2, 4, … と倍にし、各区間の始めの x と、その後の y の差 |x − y| を 128 個ずつ掛けて gcd を取ります（Brent）。`
            + (lastRound.g === 1n ? "" : lastRound.g === v ? ` r = ${lastRound.r} で積の gcd が v そのものになりました。` : ` r = ${lastRound.r} で gcd = ${lastRound.g} が見つかりました。`),
            {v, c: item.c, r: lastRound.r, g: lastRound.g},
            [table(`倍増の記録（v = ${v}）`, ["r", "x（区間の始め）", "y（区間の終わり）", "gcd を取った回数", "g"], rows.slice(-14), {hot: [Math.min(rows.length, 14) - 1]}), ...show()]);
        } else if (item.kind === "back") emit("1 つずつ戻って調べ直す", `128 個まとめた積の gcd が v になったので、その組の始め（saved）から 1 歩ずつ進め、|x − saved| の gcd が 1 でなくなる所を探しました（${item.back} 歩、g = ${item.g}）。`,
          {v, g: item.g}, show());
        else if (item.kind === "retry") emit("見つからず、乱数を引き直す", `g = ${item.g} で約数になりませんでした。新しい y と c で最初からやり直します。`, {v, g: item.g}, show());
      }
      stack.push(d, v / d);
      emit(`${v} = ${d} × ${v / d}`, `約数 d = ${d} が見つかりました。d と v/d をスタックに積みます（v/d を先に取り出します）。`, {v, d}, show());
    }
    result.sort((a, b) => (a < b ? -1 : a > b ? 1 : 0));
    emit("昇順に並べる", "取り出した順に集めた素因数を昇順に並べたものが factorize_64 の答えです（重複あり。1 は空）。", {count: result.length},
      [strip("素因数（昇順）", result.map(String), {states: result.map(() => "mark"), empty: "空です（n = 1）。"})]);
    return {steps, answers: {}, result: {factors: result.length ? result.join(" × ") : "（空）"}, raw: result.join(" ")};
  }

  const MODELS = {primality, rho};
  const api = {MODES: Object.keys(MODELS), helpers: {isPrime64}, run(id, input) {
    const model = MODELS[id];
    if (!model) fail(`未対応の図解です：${id}`);
    const out = model(input);
    out.result = clone(out.result);
    return out;
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.NTCFactor = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
