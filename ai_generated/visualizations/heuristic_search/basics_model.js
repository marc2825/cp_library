/* 探索・ヒューリスティック：乱数（random.hpp）・Timer（timer.hpp）・分布からのサンプリング（distribution_sampling.hpp）・
 * IndexSet（index_set.hpp）・Zobrist hash（zobrist_hash.hpp）・Undo Manager（undo_manager.hpp）・TSP の近傍（tsp_neighborhood.hpp）の 7 件。
 * C++ と同じ順に計算し、手順を記録する。
 *   HSBasics.run(id, input) → {steps, result, raw}
 * raw は C++ の結果を 1 行に並べたもの（verify/visualizations/heuristic_search_model_test.js の C++ の出力と比べる）。
 * 乱数は C++ と同じ SplitMix64 を BigInt で計算する（Random は annealing_model.js・beam_model.js も使う）。
 */
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail, thrown, recorder, table, vars, strip, grid} = H;
  const range = n => Array.from({length: n}, (_, i) => i);
  const M64 = (1n << 64n) - 1n, I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  const list = xs => (xs.length ? xs.join(", ") : "なし");
  const hex = x => "0x" + x.toString(16).padStart(16, "0");

  // ---- 入力 ------------------------------------------------------------------------------------
  const INT = /^[-+]?\d+$/;
  const NUM = /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/;
  const words = v => (Array.isArray(v) ? v.flatMap(words) : String(v === undefined ? "" : v).trim().split(/[\s,]+/).filter(Boolean));
  const named = name => (/[A-Za-z0-9_)]$/.test(name) ? name + " " : name);
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (!INT.test(s)) fail(`${named(name)}は整数にしてください。`);
    const x = Number(s);
    if (x < lo || x > hi) fail(`${named(name)}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function bigint(s, lo, hi, name, show) {
    s = String(s === undefined ? "" : s).trim();
    if (!INT.test(s)) fail(`${named(name)}は整数にしてください（「${s}」）。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x < lo || x > hi) fail(`${named(name)}は ${show} の整数にしてください。`);
    return x;
  }
  const u64 = (s, name) => bigint(s, 0n, M64, name, "0〜2^64 − 1");
  function real(s, name, {allowInf = false} = {}) {
    s = String(s === undefined ? "" : s).trim();
    if (allowInf && /^\+?inf(inity)?$/i.test(s)) return Infinity;
    if (!NUM.test(s)) fail(`${named(name)}は数にしてください（「${s}」）。`);
    const x = Number(s);
    if (!Number.isFinite(x) || Math.abs(x) > 1e12) fail(`${named(name)}は絶対値 10^12 以下の数にしてください。`);
    return x;
  }
  // 操作の行（lines の欄）。1 語の行は文字列、それ以外は語の配列で来る
  const opsOf = (v, max, name) => {
    const rows = (Array.isArray(v) ? v : []).map(r => (Array.isArray(r) ? r : String(r).trim().split(/\s+/)).filter(Boolean)).filter(r => r.length);
    if (rows.length > max) fail(`${name}は ${max} 行までにしてください。`);
    return rows;
  };
  function argc(row, k, n, usage) {
    if (row.length !== n + 1) fail(`${k + 1} 行目「${row.join(" ")}」の形が違います（${usage}）。`);
  }

  // ---- SplitMix64（random.hpp の Random）-------------------------------------------------------
  class Random {
    constructor(seed) { this.state = BigInt(seed) & M64; this.draws = 0; }
    next() {
      const z0 = this.state = (this.state + 0x9e3779b97f4a7c15n) & M64;
      let z = ((z0 ^ (z0 >> 30n)) * 0xbf58476d1ce4e5b9n) & M64;
      z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & M64;
      ++this.draws;
      return z ^ (z >> 31n);
    }
    // [0, bound)。棄却で剰余の偏りを除く（bound = 0 は invalid_argument）
    uniform(bound, trace) {
      bound = BigInt(bound);
      if (bound === 0n) thrown("invalid_argument", "uniform の bound が 0 です（random bound must be positive）");
      const threshold = ((1n << 64n) - bound) % bound;
      for (;;) {
        const x = this.next();
        if (trace) trace.push({raw: x, threshold, accepted: x >= threshold});
        if (x >= threshold) return x % bound;
      }
    }
    real() { return Number(this.next() >> 11n) * 2 ** -53; }
    // (0, 1) の開区間：2^52 個の区間の中点（distribution_sampling.hpp の open_uniform）
    open() { return (Number(this.next() >> 12n) + 0.5) * 2 ** -52; }
    // 符号付き 64 ビットの [lo, hi]（Random::integer<long long>）
    integer(lo, hi, trace) {
      if (hi < lo) thrown("invalid_argument", `integer の区間 [${lo}, ${hi}] が逆向きです（reversed random interval）`);
      const span = (((hi - lo) & M64) + 1n) & M64;
      const v = span ? this.uniform(span, trace) : this.next();
      if (!span && trace) trace.push({raw: v, threshold: 0n, accepted: true});
      const encoded = ((lo & M64) + v) & M64;
      return encoded > I64_MAX ? encoded - (1n << 64n) : encoded;
    }
    shuffle(a, trace) {
      for (let i = a.length; i > 1; --i) {
        const j = Number(this.uniform(BigInt(i), trace));
        [a[i - 1], a[j]] = [a[j], a[i - 1]];
      }
      return a;
    }
  }

  // ================================ 乱数 Random ================================
  function random(input) {
    const seed = u64(input.seed, "seed");
    const calls = opsOf(input.calls, 12, "呼び出し");
    const {steps, emit} = recorder();
    const rng = new Random(seed), results = [], raws = [], shown = [];
    const state = extra => ({seed: String(seed), state: hex(rng.state), draws: rng.draws, ...extra});
    const digits = () => strip("状態 state（16 進 16 桁。変わった桁を強調）", rng.state.toString(16).padStart(16, "0").split(""));
    emit("Random(seed) を作る", `SplitMix64 は 64 ビットの状態を 1 つだけ持ちます。状態 = seed = ${seed}。同じ seed なら同じ列になります。`, state(),
      [digits(), vars("SplitMix64 の状態", [["state", hex(rng.state)], ["増分", "0x9e3779b97f4a7c15"]])], -1);
    const USAGE = "raw・uniform b・integer lo hi・real・shuffle n";
    calls.forEach((row, k) => {
      const name = row[0], before = rng.state, trace = [];
      let value, text, detail;
      if (name === "raw") {
        argc(row, k, 0, USAGE);
        value = rng.next(); trace.push({raw: value, accepted: true});
        text = String(value); results.push(text);
        detail = "状態に定数 0x9e3779b97f4a7c15 を足し、2 回の「右シフトと XOR → 奇数の定数を掛ける」と最後の XOR で混ぜた値を返します（2^64 を法とする計算）。";
      } else if (name === "uniform") {
        argc(row, k, 1, USAGE);
        const bound = u64(row[1], `${k + 1} 行目の bound`);
        value = rng.uniform(bound, trace); text = String(value); results.push(text);
        const th = trace[0].threshold;
        detail = `threshold = 2^64 mod ${bound} = ${th}。raw が threshold 未満なら捨てて引き直し、残った raw を ${bound} で割った余りを返します（どの余りも同じ個数になるので偏りません）。`
          + (trace.length > 1 ? `${trace.length - 1} 回棄却しました。` : "");
      } else if (name === "integer") {
        argc(row, k, 2, USAGE);
        const lo = bigint(row[1], I64_MIN, I64_MAX, `${k + 1} 行目の lo`, "−2^63〜2^63 − 1"), hi = bigint(row[2], I64_MIN, I64_MAX, `${k + 1} 行目の hi`, "−2^63〜2^63 − 1");
        value = rng.integer(lo, hi, trace); text = String(value); results.push(text);
        const span = (((hi - lo) & M64) + 1n) & M64;
        detail = span ? `幅 = hi − lo + 1 = ${span}。uniform(${span}) の値を lo に足します（2^64 を法として足し、符号付きに戻す）。`
          : "全域（幅が 2^64）なので、raw 1 個をそのまま符号付きに直します。";
      } else if (name === "real") {
        argc(row, k, 0, USAGE);
        const raw = rng.next(); trace.push({raw, accepted: true});
        value = Number(raw >> 11n) * 2 ** -53; text = String(value); results.push(String(raw >> 11n)); shown[k] = `${raw >> 11n} / 2^53 = ${text}`;
        detail = `raw の上位 53 ビット（${raw >> 11n}）を 2^53 で割ります。[0, 1) の等間隔の格子の値で、raw をちょうど 1 個使います。`;
      } else if (name === "shuffle") {
        argc(row, k, 1, USAGE);
        const n = small(row[1], 0, 16, `${k + 1} 行目の n`);
        value = rng.shuffle(range(n), trace); text = value.join(" "); results.push(text);
        detail = `0〜${n - 1} を Fisher–Yates で並べ替えます。i = ${n} から 2 まで、[0, i) の一様な位置 j と i − 1 番目を入れ替えます（uniform を ${Math.max(0, n - 1)} 回）。`;
      } else fail(`${k + 1} 行目「${row.join(" ")}」の呼び出しが分かりません（${USAGE}）。`);
      raws.push(...trace.map(t => t.raw));
      const rows = trace.map((t, i) => [i + 1, String(t.raw), t.threshold === undefined ? "−" : String(t.threshold), t.accepted ? "採用" : "棄却"]);
      emit(`${k + 1} 行目：${row.join(" ")} → ${text}`, detail, state({value: text}),
        [digits(), vars("SplitMix64 の状態", [["呼ぶ前", hex(before)], ["呼んだ後", hex(rng.state)], ["raw を引いた回数（累計）", rng.draws]]),
          table("この呼び出しで引いた raw", ["回", "raw", "threshold", ""], rows, {hot: trace.map((t, i) => (t.accepted ? i : -1)).filter(i => i >= 0)}),
          name === "shuffle" ? strip("並べ替えた結果", value) : vars("結果", [[row.join(" "), text]])], k);
    });
    // real は 2^53 で割る前の整数と値を並べる（比べるときは整数を使う）
    const display = results.map((r, k) => shown[k] ?? r);
    const result = {results: list(display), draws: rng.draws};
    emit("結果", `呼び出し ${calls.length} 回で raw を ${rng.draws} 回引きました。`, state(), [digits(), table("呼び出しの結果", ["行", "呼び出し", "結果"], calls.map((r, k) => [k + 1, r.join(" "), display[k]]))]);
    return {steps, result, raw: results.join(";")};
  }

  // ================================ Timer（模擬時計）================================
  function timer(input) {
    const limitText = String(input.limit === undefined ? "" : input.limit).trim();
    const limit = real(limitText, "制限秒数", {allowInf: true});
    const ops = opsOf(input.ops, 16, "操作");
    const {steps, emit} = recorder();
    const check = (x, what) => { if (Number.isNaN(x) || x < 0) thrown("invalid_argument", `${what} ${x} が負です（invalid timer limit）`); };
    check(limit, "制限秒数");
    let now = 0, start = 0, lim = limit;
    const elapsed = () => now - start, remaining = () => Math.max(0, lim - elapsed()), expired = () => elapsed() >= lim;
    const progress = () => (lim === 0 ? 1 : lim === Infinity ? 0 : Math.min(1, Math.max(0, elapsed() / lim)));
    const show = x => (x === Infinity ? "∞" : String(Math.round(x * 1e9) / 1e9));
    const snap = () => `${elapsed()} ${remaining()} ${expired() ? 1 : 0} ${progress()}`;
    const out = [snap()];
    const panel = () => [strip("時計の値（秒）", [now, start, lim, elapsed(), remaining(), progress()].map(show), {labels: ["now", "start", "limit", "elapsed", "remaining", "progress"],
      states: [0, 0, 0, 0, 0, expired() ? "mark" : ""].map(x => x || "")}), vars("Timer", [["時計 now", show(now)], ["start", show(start)], ["limit", show(lim)], ["elapsed() = now − start", show(elapsed())],
      ["remaining() = max(0, limit − elapsed)", show(remaining())], ["expired() ⇔ elapsed ≥ limit", expired() ? "true" : "false"], ["progress()", show(progress())]])];
    const state = () => ({now: show(now), elapsed: show(elapsed()), remaining: show(remaining()), expired: expired() ? "true" : "false", progress: show(progress())});
    emit("Timer を作る", `作った時刻を start にします（limit = ${show(lim)} 秒）。図では時計を手で進めます（C++ は steady_clock の実時間）。`, state(), panel(), -1);
    const USAGE = "advance 秒・reset・reset 秒";
    ops.forEach((row, k) => {
      let detail;
      if (row[0] === "advance") {
        argc(row, k, 1, USAGE);
        const t = real(row[1], `${k + 1} 行目の秒数`);
        if (t < 0) fail(`${k + 1} 行目：時計は戻せません（steady_clock は単調増加）。0 以上の秒数にしてください。`);
        now += t;
        detail = expired() ? "elapsed ≥ limit なので expired() は true です（ちょうど limit でも true）。remaining は 0 で止まります。" : "まだ時間が残っています。";
      } else if (row[0] === "reset" && row.length === 1) {
        start = now;
        detail = "start を今の時刻にします（limit はそのまま）。";
      } else if (row[0] === "reset") {
        argc(row, k, 1, USAGE);
        const s = real(row[1], `${k + 1} 行目の秒数`, {allowInf: true});
        check(s, `${k + 1} 行目の制限秒数`);
        lim = s; start = now;
        detail = `limit を ${show(s)} 秒にして、start を今の時刻にします。`;
      } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
      out.push(snap());
      emit(`${k + 1} 行目：${row.join(" ")}`, detail, state(), panel(), k);
    });
    const result = {elapsed: show(elapsed()), remaining: show(remaining()), expired: expired() ? "true" : "false", progress: show(progress())};
    emit("結果", "探索ループでは expired()（または progress() による温度）を見て止めます。limit = 0 なら progress は 1、limit = ∞ なら 0 です。", state(), panel());
    return {steps, result, raw: out.join(";")};
  }

  // ================================ 分布からのサンプリング ================================
  const fnum = x => String(Math.round(x * 1e9) / 1e9);
  function sampling(input) {
    const method = String(input.method || "alias");
    const count = small(input.count, 0, 20, "個数");
    const seed = u64(input.seed, "seed");
    const {steps, emit} = recorder();
    const rng = new Random(seed);
    if (method === "alias") {
      const ws = words(input.weights);
      if (ws.length > 16) fail("重みは 16 個までにしてください。");
      const w = ws.map((s, i) => u64(s, `重み ${i}`));
      if (!w.length) thrown("invalid_argument", "重みが空です（empty alias distribution）");
      let total = 0n;
      for (const x of w) { if (x > M64 - total) thrown("overflow_error", "重みの合計が 2^64 − 1 を超えます（alias weight total）"); total += x; }
      if (total === 0n) thrown("invalid_argument", "重みの合計が 0 です（zero alias weight total）");
      const n = w.length, N = BigInt(n);
      const mass = w.map(x => x * N), threshold = Array(n).fill(0n), alias = Array(n).fill(0);
      const small_ = [], large = [];
      range(n).forEach(i => (mass[i] < total ? small_ : large).push(i));
      const colRows = () => range(n).map(i => [i, String(w[i]), String(mass[i]), String(threshold[i]), alias[i]]);
      const massStrip = (hot = []) => strip(`列の質量（満杯 = total = ${total}）`, mass.map(String), {hot});
      emit("Vose の alias 表を作る", `各列の質量 = 重み × n（n = ${n}）。合計 total = ${total} を 1 列の満杯とし、満杯未満の列（small）と以上の列（large）に分けます。整数なので丸めがありません。`,
        {total: String(total), small: list(small_), large: list(large)}, [massStrip(), table("列", ["列", "重み", "質量", "threshold", "alias"], colRows()), vars("待ち行列", [["small", list(small_)], ["large", list(large)]])], -1);
      while (small_.length && large.length) {
        const s = small_.pop(), l = large.pop();
        threshold[s] = mass[s]; alias[s] = l;
        mass[l] -= total - mass[s];
        (mass[l] < total ? small_ : large).push(l);
        emit(`列 ${s} を列 ${l} で埋める`, `small の末尾 ${s} と large の末尾 ${l} を取ります。列 ${s} の threshold = 質量 ${threshold[s]}、残り（total − threshold）を列 ${l} から借りて alias = ${l}。列 ${l} の質量は ${mass[l]} になり、${mass[l] < total ? "small" : "large"} へ戻します。`,
          {total: String(total), small: list(small_), large: list(large)}, [massStrip([s, l]), table("列", ["列", "重み", "質量", "threshold", "alias"], colRows(), {hot: [s, l]}), vars("待ち行列", [["small", list(small_)], ["large", list(large)]])]);
      }
      for (const i of large.concat(small_)) { threshold[i] = total; alias[i] = i; }
      emit("残りの列は満杯にする", "最後に残った列は threshold = total、alias = 自分自身にします（丸めのない整数なので、残るのは満杯の列だけです）。",
        {total: String(total)}, [strip("threshold（coin がこれ未満なら列そのもの）", threshold.map(String)), table("列", ["列", "重み", "質量", "threshold", "alias"], colRows())]);
      const samples = [];
      for (let t = 0; t < count; ++t) {
        const column = Number(rng.uniform(N)), coin = rng.uniform(total);
        const pick = coin < threshold[column] ? column : alias[column];
        samples.push(pick);
        emit(`${t + 1} 個目：列 ${column}、coin ${coin} → ${pick}`, `列を uniform(${n}) で、coin を uniform(${total}) で選びます。${coin < threshold[column] ? `coin < threshold[${column}] = ${threshold[column]} なので列 ${column} そのものです。` : `coin ≥ threshold[${column}] = ${threshold[column]} なので alias[${column}] = ${alias[column]} です。`}`,
          {column, coin: String(coin), sample: pick}, [table("列", ["列", "重み", "質量", "threshold", "alias"], colRows(), {hot: [column]}), strip("引いた値", samples.slice())], t);
      }
      const result = {thresholds: list(threshold.map(String)), aliases: list(alias), samples: list(samples)};
      emit("結果", `重み ${list(w.map(String))} に比例した確率で ${count} 個引きました。1 回あたり O(1)（uniform 2 回）です。`, {samples: list(samples)}, [strip("引いた値", samples)]);
      return {steps, result, raw: `${threshold.join(" ")}|${alias.join(" ")}|${samples.join(" ")}`};
    }
    const params = words(input.params).map((s, i) => real(s, `パラメータ ${i + 1}`));
    const positive = (x, name) => { if (!(x > 0)) thrown("invalid_argument", `${name} = ${x} が正ではありません（positive finite sampling parameter required）`); };
    const finite = x => { if (!Number.isFinite(x)) thrown("overflow_error", "値が有限になりません（nonfinite sample）"); return x; };
    if (method === "without_replacement") {
      const ws = words(input.weights);
      if (ws.length > 16) fail("重みは 16 個までにしてください。");
      const w = ws.map((s, i) => real(s, `重み ${i}`));
      w.forEach((x, i) => { if (x < 0) thrown("invalid_argument", `重み ${i} = ${x} が負です（invalid sample weight）`); });
      const pos = w.filter(x => x > 0).length;
      if (count > pos) thrown("invalid_argument", `個数 ${count} が正の重みの個数 ${pos} を超えます（sample exceeds positive support）`);
      emit("指数時計で重み付き非復元抽出", "重みが正の要素ごとに key = log(−log U) − log w（U は (0, 1) の一様乱数）を作り、key の小さい順に count 個取ります。各要素に速さ w の指数分布の時計を置き、早く鳴った順に取るのと同じです。",
        {count}, [strip("重み", w.map(fnum)), table("重み", ["要素", "重み"], w.map((x, i) => [i, fnum(x)]))], -1);
      if (!count) {
        emit("結果", "個数 0 なので乱数を使わずに空を返します。", {samples: "なし"}, [strip("取った要素", [])]);
        return {steps, result: {samples: "なし"}, raw: ""};
      }
      const keys = [];
      w.forEach((x, i) => {
        if (x <= 0) return;
        const u = rng.open(), key = Math.log(-Math.log(u)) - Math.log(x);
        keys.push({i, u, key});
        emit(`要素 ${i} の key`, `U = ${fnum(u)}、key = log(−log U) − log ${fnum(x)} = ${fnum(key)}。key の小さい ${count} 個を残します（大きい順のヒープ）。`,
          {element: i, key: fnum(key)}, [strip("key（小さい順に取る）", keys.map(e => fnum(e.key)), {labels: keys.map(e => `要素 ${e.i}`), hot: [keys.length - 1]}),
            table("key", ["要素", "U", "key"], keys.map(e => [e.i, fnum(e.u), fnum(e.key)]), {hot: [keys.length - 1]})]);
      });
      const order = keys.slice().sort((a, b) => a.key - b.key || a.i - b.i).slice(0, count).map(e => e.i);
      const result = {samples: list(order)};
      emit("結果", "key の小さい順（時計が早く鳴った順）に並べて返します。要素の番号順ではありません。", {samples: list(order)},
        [table("key", ["要素", "U", "key", "順位"], keys.map(e => [e.i, fnum(e.u), fnum(e.key), order.includes(e.i) ? order.indexOf(e.i) + 1 : "−"]), {hot: keys.map((e, k) => (order.includes(e.i) ? k : -1)).filter(k => k >= 0)}), strip("取った要素", order)]);
      return {steps, result, raw: order.join(" ")};
    }
    const values = [];
    if (method === "exponential") {
      if (params.length !== 1) fail("パラメータは rate の 1 個にしてください。");
      const [rate] = params;
      if (count) positive(rate, "rate"); // C++ は引くときに確かめる（0 個なら例外にならない）
      emit("指数分布 Exponential(rate)", `X = −log U / rate（U は (0, 1) の一様乱数）。rate = ${fnum(rate)}、平均 1/rate = ${fnum(1 / rate)}。`, {rate: fnum(rate)}, [strip("値", [])], -1);
      for (let t = 0; t < count; ++t) {
        const u = rng.open(), x = finite(-Math.log(u) / rate);
        values.push(x);
        emit(`${t + 1} 個目：${fnum(x)}`, `U = ${fnum(u)}、X = −log U / ${fnum(rate)} = ${fnum(x)}。`, {value: fnum(x)}, [strip("値", values.map(fnum))], t);
      }
    } else if (method === "truncated") {
      if (params.length !== 3) fail("パラメータは rate lower upper の 3 個にしてください。");
      const [rate, lower, upper] = params;
      if (count) positive(rate, "rate");
      if (count && (lower < 0 || upper < lower)) thrown("invalid_argument", `区間 [${lower}, ${upper}] が 0 ≤ lower ≤ upper を満たしません（invalid truncated exponential interval）`);
      const width = upper - lower, z = rate * width;
      emit("[lower, upper] に制限した指数分布", `記憶のなさから X − lower は幅 ${fnum(width)} に制限した指数分布です。逆関数法 offset = −log1p(U·expm1(−z)) / rate（z = rate × 幅 = ${fnum(z)}）。z < 10^−8 では一様分布に近い展開を使います。`,
        {rate: fnum(rate), lower: fnum(lower), upper: fnum(upper)}, [strip("値", [])], -1);
      for (let t = 0; t < count; ++t) {
        let x, detail;
        if (lower === upper) { x = lower; detail = "lower = upper なので乱数を使わずに lower を返します。"; }
        else {
          const u = rng.open();
          const offset = z < 1e-8 ? width * (u - z * u * (1 - u) / 2) : -Math.log1p(u * Math.expm1(-z)) / rate;
          x = Math.min(upper, Math.max(lower, finite(lower + offset)));
          detail = `U = ${fnum(u)}、offset = ${fnum(offset)}、X = lower + offset = ${fnum(x)}（[lower, upper] に収める）。`;
        }
        values.push(x);
        emit(`${t + 1} 個目：${fnum(x)}`, detail, {value: fnum(x)}, [strip("値", values.map(fnum))], t);
      }
    } else if (method === "normal") {
      if (params.length !== 2) fail("パラメータは mean sd の 2 個にしてください。");
      const [mean, sd] = params;
      if (count && sd < 0) thrown("invalid_argument", `標準偏差 ${sd} が負です（invalid normal parameters）`);
      emit("正規分布 N(mean, sd²)：Box–Muller 法", "U1, U2 から半径 √(−2 log U1) と角度 2π U2 を作り、cos と sin の 2 個の標準正規乱数を得ます。sin の方は次の呼び出しのためにとっておきます。",
        {mean: fnum(mean), sd: fnum(sd)}, [strip("値", [])], -1);
      let cached = false, spare = 0;
      for (let t = 0; t < count; ++t) {
        let x, detail;
        if (sd === 0) { x = mean; detail = "sd = 0 なので乱数を使わずに mean を返します（とっておいた値もそのまま）。"; }
        else {
          let zz;
          if (cached) { zz = spare; cached = false; detail = `とっておいた sin の値 z = ${fnum(zz)} を使います（乱数を使わない）。`; }
          else {
            const u1 = rng.open(), u2 = rng.open(), radius = Math.sqrt(-2 * Math.log(u1)), angle = 2 * Math.acos(-1) * u2;
            zz = radius * Math.cos(angle); spare = radius * Math.sin(angle); cached = true;
            detail = `U1 = ${fnum(u1)}、U2 = ${fnum(u2)}。z = r cos θ = ${fnum(zz)}、r sin θ = ${fnum(spare)} はとっておきます。`;
          }
          x = finite(sd * zz + mean);
          detail += ` X = mean + sd · z = ${fnum(x)}。`;
        }
        values.push(x);
        emit(`${t + 1} 個目：${fnum(x)}`, detail, {value: fnum(x)}, [strip("値", values.map(fnum))], t);
      }
    } else fail("方法が分かりません。");
    const result = {samples: list(values.map(fnum))};
    emit("結果", `${values.length} 個の値です。乱数は (0, 1) の開区間の一様乱数（2^52 個の区間の中点）を使うので、log(0) にはなりません。`, {samples: list(values.map(fnum))}, [strip("値", values.map(fnum))]);
    return {steps, result, raw: values.map(String).join(" ")};
  }

  // ================================ IndexSet ================================
  function indexSet(input) {
    const universe = small(input.universe, -5, 16, "universe");
    const ops = opsOf(input.ops, 16, "操作");
    const seed = u64(input.seed, "seed");
    if (universe < 0) thrown("invalid_argument", `universe ${universe} が負です（negative IndexSet universe）`);
    const {steps, emit} = recorder();
    const rng = new Random(seed), dense = [], position = Array(universe).fill(-1), out = [];
    const check = x => { if (x < 0 || x >= universe) thrown("out_of_range", `要素 ${x} が [0, ${universe}) の外です（IndexSet element）`); };
    const panels = hot => [strip("dense（要素を詰めた配列）", dense.slice(), {hot: hot.dense || []}),
      strip("position（要素 → dense の位置、−1 は入っていない）", position.slice(), {hot: hot.position || [], states: position.map(p => (p < 0 ? "outside" : ""))})];
    emit("IndexSet(universe) を作る", `要素は 0〜${universe - 1} の整数。dense に入っている要素を詰め、position[x] に dense での位置を持ちます（入っていなければ −1）。`, {size: 0}, panels({}), -1);
    const USAGE = "insert x・erase x・contains x・position x・at p・clear・sample";
    const num = (row, k) => { argc(row, k, 1, USAGE); return small(row[1], -1000, 1000, `${k + 1} 行目の値`); };
    ops.forEach((row, k) => {
      const name = row[0];
      let value, detail, hot = {};
      if (name === "insert") {
        const x = num(row, k); check(x);
        if (position[x] >= 0) { value = 0; detail = `${x} はもう入っているので何もしません（false）。`; }
        else { dense.push(x); position[x] = dense.length - 1; value = 1; detail = `dense の末尾に ${x} を足し、position[${x}] = ${dense.length - 1} にします（true）。`; hot = {dense: [dense.length - 1], position: [x]}; }
      } else if (name === "erase") {
        const x = num(row, k); check(x);
        const p = position[x];
        if (p < 0) { value = 0; detail = `${x} は入っていないので何もしません（false）。`; }
        else {
          const lastV = dense[dense.length - 1];
          dense[p] = lastV; position[lastV] = p; dense.pop(); position[x] = -1; value = 1;
          detail = `dense の末尾の ${lastV} を ${x} の位置 ${p} へ移して末尾を消します（O(1)。順番は変わります）。`;
          hot = {dense: p < dense.length ? [p] : [], position: [x, lastV]};
        }
      } else if (name === "contains") {
        const x = num(row, k); check(x);
        value = position[x] >= 0 ? 1 : 0; detail = `position[${x}] = ${position[x]} なので ${value ? "true" : "false"}。`; hot = {position: [x]};
      } else if (name === "position") {
        const x = num(row, k); check(x);
        value = position[x]; detail = `position[${x}] = ${value}（入っていなければ −1）。`; hot = {position: [x]};
      } else if (name === "at") {
        argc(row, k, 1, USAGE);
        const p = small(row[1], 0, 1000, `${k + 1} 行目の位置`);
        if (p >= dense.length) thrown("out_of_range", `位置 ${p} が dense の大きさ ${dense.length} 以上です（vector::at）`);
        value = dense[p]; detail = `dense[${p}] = ${value}。`; hot = {dense: [p]};
      } else if (name === "clear") {
        argc(row, k, 0, USAGE);
        for (const x of dense) position[x] = -1;
        dense.length = 0; value = "-"; detail = "入っている要素の position だけを −1 に戻します（O(大きさ)。universe 全体は触りません）。";
      } else if (name === "sample") {
        argc(row, k, 0, USAGE);
        if (!dense.length) { value = "none"; detail = "空なので nullopt です（乱数を使いません）。"; }
        else { const p = Number(rng.uniform(BigInt(dense.length))); value = dense[p]; detail = `dense の位置を uniform(${dense.length}) = ${p} で選び、${value} を返します。`; hot = {dense: [p]}; }
      } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
      out.push(String(value));
      emit(`${k + 1} 行目：${row.join(" ")} → ${value === 1 && name !== "position" && name !== "at" && name !== "sample" ? "true" : value === 0 && (name === "insert" || name === "erase" || name === "contains") ? "false" : value}`,
        detail, {size: dense.length, value: String(value)}, panels(hot), k);
    });
    const result = {results: list(out), values: list(dense)};
    emit("結果", `大きさ ${dense.length}。insert・erase・contains・sample はどれも O(1) です。`, {size: dense.length}, panels({}));
    return {steps, result, raw: `${out.join(";")}|${dense.join(" ")}`};
  }

  // ================================ Zobrist hash ================================
  function zobrist(input) {
    const positions = small(input.positions, 0, 16, "位置の数");
    const values = small(input.values, 0, 16, "値の種類");
    const seed = u64(input.seed, "seed");
    const stateIn = words(input.state).map((s, i) => small(s, -1000, 1000, `状態の位置 ${i}`));
    const ops = opsOf(input.ops, 12, "変更");
    const {steps, emit} = recorder();
    if (!values) thrown("invalid_argument", "値の種類が 0 です（Zobrist values must be positive）");
    const rng = new Random(seed), keys = range(positions * values).map(() => rng.next());
    const token = (p, v) => {
      if (p < 0 || v < 0 || p >= positions || v >= values) thrown("out_of_range", `位置 ${p}・値 ${v} が表の外です（Zobrist position or value）`);
      return keys[p * values + v];
    };
    const tableGrid = hot => grid("鍵の表（位置 × 値。下位 16 ビットを 16 進で表示）", range(positions).map(p => range(values).map(v => keys[p * values + v].toString(16).slice(-4).padStart(4, "0"))),
      {rowLabels: range(positions).map(p => `位置 ${p}`), colLabels: range(values).map(String), hot});
    emit("鍵の表を作る", `位置 × 値（${positions} × ${values}）の各組に、Random(seed = ${seed}) の 64 ビットの値を順に割り当てます。`, {table: `${positions} × ${values}`}, [tableGrid([])], -1);
    if (stateIn.length !== positions) thrown("invalid_argument", `状態の長さ ${stateIn.length} が位置の数 ${positions} と違います（Zobrist state size differs）`);
    stateIn.forEach((v, i) => { if (v < 0) thrown("out_of_range", `位置 ${i} の値 ${v} が負です（negative Zobrist value）`); });
    const st = stateIn.slice();
    let h = 0n;
    st.forEach((v, i) => { h ^= token(i, v); });
    const out = [String(h)];
    emit(`hash(状態) = ${hex(h)}`, "各位置の (位置, 値) の鍵をすべて XOR します。", {hash: hex(h)},
      [tableGrid(st.map((v, i) => [i, v])), strip("状態", st.slice()), vars("hash", [["hash", hex(h)], ["10 進", String(h)]])]);
    const USAGE = "change 位置 新しい値";
    ops.forEach((row, k) => {
      if (row[0] !== "change") fail(`${k + 1} 行目「${row.join(" ")}」の形が違います（${USAGE}）。`);
      argc(row, k, 2, USAGE);
      const p = small(row[1], 0, 1000, `${k + 1} 行目の位置`), v = small(row[2], 0, 1000, `${k + 1} 行目の値`);
      if (p >= positions) thrown("out_of_range", `位置 ${p} が表の外です（Zobrist position or value）`);
      const old = st[p];
      const next = h ^ token(p, old) ^ token(p, v);
      st[p] = v; h = next; out.push(String(h));
      emit(`${k + 1} 行目：位置 ${p} を ${old} → ${v}`, `hash ⊕ 鍵(${p}, ${old}) ⊕ 鍵(${p}, ${v})。同じ鍵を 2 回 XOR すると消えるので、1 か所の変更は O(1) で更新できます。`, {hash: hex(h)},
        [tableGrid([[p, old], [p, v]]), strip("状態", st.slice(), {hot: [p]}), vars("hash", [["hash", hex(h)], ["10 進", String(h)]])], k);
    });
    let full = 0n;
    st.forEach((v, i) => { full ^= token(i, v); });
    const result = {hash: String(h), recomputed: String(full)};
    emit("結果", `差分で更新した hash と、状態から計算し直した hash は一致します（${h === full ? "一致" : "不一致"}）。違う状態が同じ hash になる衝突はありえます。`, {hash: hex(h)},
      [strip("状態", st.slice()), vars("hash", [["差分で更新", hex(h)], ["計算し直し", hex(full)]])]);
    return {steps, result, raw: `${out.join(";")}|${full}`};
  }

  // ================================ Undo Manager ================================
  function undoManager(input) {
    const init = words(input.array).map((s, i) => small(s, -1000000, 1000000, `配列の位置 ${i}`));
    if (init.length > 8) fail("配列は 8 個までにしてください。");
    const ops = opsOf(input.ops, 16, "操作");
    const {steps, emit} = recorder();
    const a = init.slice(), history = [], guards = [], snaps = [], out = [];
    let serial = 0, epoch = 0;
    const panels = (hot = {}) => [strip("配列", a.slice(), {hot: hot.a || []}),
      table("履歴（新しいものが下）", ["serial", "戻す操作"], history.map(e => [e.serial, e.text]), {hot: hot.h || []}),
      vars("状態", [["transaction の深さ", guards.length], ["guard（transaction 開始時の履歴の長さ）", list(guards)], ["snapshot", list(snaps.map((s, i) => `#${i}=長さ ${s.depth}`))]])];
    const state = () => ({array: a.join(","), history: history.length, transactions: guards.length});
    const unwind = depth => { const undone = []; while (history.length > depth) { const e = history.pop(); a[e.i] = e.old; undone.push(e.serial); } return undone; };
    emit("UndoManager を作る", "変更ごとに「元に戻す操作」を履歴に積みます。set(target, value) は元の値を覚えて代入し、戻すときは元の値に戻します。", state(), panels(), -1);
    const USAGE = "set i v・snapshot・rollback k・undo・begin・commit・abort・clear";
    let depthOpen = 0;
    ops.forEach((row, k) => {
      if (row[0] === "begin") ++depthOpen;
      if (row[0] === "commit" || row[0] === "abort") { if (!depthOpen) fail(`${k + 1} 行目：対応する begin がありません。`); --depthOpen; }
    });
    if (depthOpen) fail("begin に対応する commit・abort が足りません。");
    const record = () => out.push(`${a.join(",")}:${history.length}`);
    ops.forEach((row, k) => {
      const name = row[0];
      let detail, hot = {};
      if (name === "set") {
        argc(row, k, 2, USAGE);
        const i = small(row[1], 0, a.length - 1, `${k + 1} 行目の位置`), v = small(row[2], -1000000, 1000000, `${k + 1} 行目の値`);
        history.push({serial: ++serial, i, old: a[i], text: `a[${i}] = ${a[i]} に戻す`, depth: history.length});
        const old = a[i]; a[i] = v;
        detail = `a[${i}] を ${old} → ${v}。戻す操作（a[${i}] = ${old}）を serial ${serial} として積みます。`; hot = {a: [i], h: [history.length - 1]};
        record();
      } else if (name === "snapshot") {
        argc(row, k, 0, USAGE);
        snaps.push({depth: history.length, tail: history.length ? history[history.length - 1].serial : 0, epoch});
        detail = `snapshot #${snaps.length - 1}：履歴の長さ ${history.length} と末尾の serial を覚えます（値はコピーしません）。`;
        record();
      } else if (name === "rollback") {
        argc(row, k, 1, USAGE);
        const id = small(row[1], 0, 15, `${k + 1} 行目の snapshot 番号`);
        if (id >= snaps.length) fail(`${k + 1} 行目：snapshot #${id} はまだありません。`);
        const s = snaps[id];
        if (s.epoch !== epoch || s.depth > history.length || (s.depth && history[s.depth - 1].serial !== s.tail) || (guards.length && s.depth < guards[guards.length - 1]))
          thrown("invalid_argument", `snapshot #${id} は今の履歴（または今の transaction の中）にありません（snapshot is not on the current transaction history）`);
        const undone = unwind(s.depth);
        detail = `履歴を長さ ${s.depth} まで新しい順に戻します（serial ${list(undone)}）。`;
        record();
      } else if (name === "undo") {
        argc(row, k, 0, USAGE);
        if (!history.length || (guards.length && history.length === guards[guards.length - 1]))
          thrown("out_of_range", "戻せる操作がありません（この transaction の中で、no undoable operation in this transaction）");
        const undone = unwind(history.length - 1);
        detail = `最後の操作（serial ${undone[0]}）を戻します。`;
        record();
      } else if (name === "begin") {
        argc(row, k, 0, USAGE);
        guards.push(history.length);
        detail = `transaction を始めます。guard = 今の履歴の長さ ${history.length}。中で例外が起きると、ここまで戻します。`;
      } else if (name === "commit") {
        argc(row, k, 0, USAGE);
        record();
        guards.pop();
        detail = "transaction の関数が正常に終わりました。履歴はそのまま残ります（あとで undo・rollback できます）。";
      } else if (name === "abort") {
        argc(row, k, 0, USAGE);
        const g = guards.pop();
        const undone = unwind(g);
        detail = `transaction の中で例外が起きたとして、guard の長さ ${g} まで戻してから例外を投げ直します（serial ${list(undone)} を戻した）。図では例外を受け止めて続けます。`;
        record();
      } else if (name === "clear") {
        argc(row, k, 0, USAGE);
        if (guards.length) thrown("logic_error", "transaction の中では履歴を捨てられません（cannot discard an active transaction）");
        history.length = 0; ++epoch;
        detail = "履歴を捨てます。epoch が変わるので、それまでの snapshot には rollback できなくなります。";
        record();
      } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
      emit(`${k + 1} 行目：${row.join(" ")}`, detail, state(), panels(hot), k);
    });
    const result = {array: a.join(", "), history: history.length};
    emit("結果", "戻す操作は例外を投げない（noexcept）約束です。前に進める操作が途中で失敗したら、その操作の分も戻します。", state(), panels());
    return {steps, result, raw: out.join(";")};
  }

  // ================================ TSP の近傍（2-opt・Or-opt）================================
  function pointsOf(v) {
    const rows = (Array.isArray(v) ? v : []).map(r => (Array.isArray(r) ? r : String(r).trim().split(/\s+/)).filter(Boolean)).filter(r => r.length);
    if (rows.length > 10) fail("都市は 10 個までにしてください。");
    return rows.map((r, i) => {
      if (r.length !== 2) fail(`都市 ${i} は「x y」の形にしてください。`);
      return r.map(s => small(s, -1000, 1000, `都市 ${i} の座標`));
    });
  }
  const distanceOf = pts => (a, b) => { const dx = pts[a][0] - pts[b][0], dy = pts[a][1] - pts[b][1]; return Math.round(Math.sqrt(dx * dx + dy * dy)); }; // llround(sqrt(dx² + dy²))
  function tourOf(v, n, name = "巡回路") {
    const t = words(v).map((s, i) => small(s, 0, 1000, `${name}の位置 ${i}`));
    if (t.length !== n || new Set(t).size !== n || t.some(x => x >= n)) fail(`${name}は 0〜${n - 1} を 1 回ずつ並べてください。`);
    return t;
  }
  const tourCost = (tour, d) => tour.reduce((s, v, i) => s + d(v, tour[(i + 1) % tour.length]), 0);
  function twoOptDelta(tour, l, r, d) {
    const n = tour.length;
    if (r < l) thrown("out_of_range", `区間 [${l}, ${r}) が逆向きです（TSP reverse interval）`);
    if (l > n || r - l > n - l) thrown("out_of_range", `区間 [${l}, ${r}) が巡回路の外です（TSP interval）`);
    if (r - l <= 1) return 0;
    const nv = i => tour[i >= l && i < r ? l + r - 1 - i : i];
    const change = i => { const j = (i + 1) % n; return d(nv(i), nv(j)) - d(tour[i], tour[j]); };
    if (r - l === n) return 0;
    return change((l + n - 1) % n) + change(r - 1);
  }
  function orOptCheck(n, f, c, after) {
    if (f > n || c > n - f) thrown("out_of_range", `ブロック [${f}, ${f + c}) が巡回路の外です（TSP interval）`);
    if (!c || c === n || after >= n || (after >= f && after < f + c)) thrown("invalid_argument", "ブロックか移す先が正しくありません（invalid Or-opt destination/block）");
    return after === (f + n - 1) % n;
  }
  function orOptDelta(tour, f, c, after, d) {
    const n = tour.length;
    if (orOptCheck(n, f, c, after)) return 0;
    const A = tour[(f + n - 1) % n], B = tour[f], C = tour[f + c - 1], D = tour[(f + c) % n], E = tour[after], Fv = tour[(after + 1) % n];
    return (d(A, D) - d(A, B)) + (d(E, B) - d(E, Fv)) + (d(C, Fv) - d(C, D));
  }
  function applyOrOpt(tour, f, c, after) {
    const n = tour.length;
    if (orOptCheck(n, f, c, after)) return;
    const block = tour.slice(f, f + c);
    const rest = tour.slice(0, f).concat(tour.slice(f + c));
    const pos = after < f ? after + 1 : after + 1 - c;
    rest.splice(pos, 0, ...block);
    tour.splice(0, n, ...rest);
  }
  const tourPanel = (title, pts, tour, hotEdges = []) => ({title, geo: {points: pts.map(([x, y], i) => ({x, y, label: String(i), state: ""})),
    segments: tour.map((v, i) => { const w = tour[(i + 1) % tour.length]; return {x1: pts[v][0], y1: pts[v][1], x2: pts[w][0], y2: pts[w][1], state: hotEdges.some(([a, b]) => (a === v && b === w) || (a === w && b === v)) ? "now" : ""}; })}});
  function tsp(input) {
    const pts = pointsOf(input.points), n = pts.length;
    if (n < 1) fail("都市を 1 個以上書いてください。");
    const tour = tourOf(input.tour, n);
    const ops = opsOf(input.ops, 12, "操作");
    const d = distanceOf(pts);
    const {steps, emit} = recorder();
    let cost = tourCost(tour, d);
    const out = [String(cost)];
    emit(`巡回路の長さ ${cost}`, "距離は 2 点のユークリッド距離を四捨五入した整数です（図の距離関数。C++ は任意の distance(a, b) を受け取ります）。", {cost, tour: tour.join(" ")},
      [tourPanel("巡回路", pts, tour), strip("巡回路（位置 → 都市）", tour.slice())], -1);
    const USAGE = "2opt first last・oropt first count after";
    ops.forEach((row, k) => {
      let delta, detail, hotPos = [], removed = [];
      const before = tour.slice();
      if (row[0] === "2opt") {
        argc(row, k, 2, USAGE);
        const l = small(row[1], 0, 1000, `${k + 1} 行目の first`), r = small(row[2], 0, 1000, `${k + 1} 行目の last`);
        delta = twoOptDelta(tour, l, r, d);
        if (r - l > 1 && r - l < n) removed = [[tour[(l + n - 1) % n], tour[l]], [tour[r - 1], tour[r % n]]];
        for (let i = l, j = r - 1; i < j; ++i, --j) [tour[i], tour[j]] = [tour[j], tour[i]];
        hotPos = range(r - l).map(i => l + i);
        detail = r - l <= 1 ? "長さ 1 以下の区間を反転しても変わらないので、差分は 0 です。" : r - l === n ? "全体の反転は向きが変わるだけなので、対称な距離では差分 0 です。"
          : `位置 [${l}, ${r}) を反転します。変わる辺は区間の両端の 2 本だけなので、差分 = 新しい 2 辺 − 古い 2 辺 = ${delta}（O(1)。対称な距離のとき）。`;
      } else if (row[0] === "oropt") {
        argc(row, k, 3, USAGE);
        const f = small(row[1], 0, 1000, `${k + 1} 行目の first`), c = small(row[2], 0, 1000, `${k + 1} 行目の count`), after = small(row[3], 0, 1000, `${k + 1} 行目の after`);
        delta = orOptDelta(tour, f, c, after, d);
        const noop = after === (f + n - 1) % n;
        if (!noop) removed = [[tour[(f + n - 1) % n], tour[f]], [tour[f + c - 1], tour[(f + c) % n]], [tour[after], tour[(after + 1) % n]]];
        applyOrOpt(tour, f, c, after);
        hotPos = range(c).map(i => tour.indexOf(before[f + i]));
        detail = noop ? "移す先がブロックの直前なので、何も変わりません（差分 0）。"
          : `位置 [${f}, ${f + c}) のブロックを、元の位置 ${after} の都市 ${before[after]} の後ろへ移します（折り返さない）。外す 3 辺と足す 3 辺から差分 = ${delta}。`;
      } else fail(`${k + 1} 行目「${row.join(" ")}」の操作が分かりません（${USAGE}）。`);
      cost += delta;
      const full = tourCost(tour, d);
      out.push(`${delta} ${full} ${tour.join(",")}`);
      const added = tour.map((v, i) => [v, tour[(i + 1) % n]]).filter(([a, b]) => !before.some((v, i) => (v === a && before[(i + 1) % n] === b) || (v === b && before[(i + 1) % n] === a)));
      emit(`${k + 1} 行目：${row.join(" ")}（差分 ${delta >= 0 ? "+" : ""}${delta}）`, `${detail} 長さ ${cost - delta} → ${cost}（計算し直しても ${full}）。`, {delta, cost, tour: tour.join(" ")},
        [tourPanel("巡回路（太い辺が新しく足した辺）", pts, tour, added), strip("巡回路（位置 → 都市）", tour.slice(), {hot: hotPos}),
          table("外した辺と足した辺", ["", "辺", "距離"], removed.map(([a, b]) => ["外す", `${a}–${b}`, d(a, b)]).concat(added.map(([a, b]) => ["足す", `${a}–${b}`, d(a, b)])))], k);
    });
    const result = {cost: String(cost), tour: tour.join(" ")};
    emit("結果", "差分は辺の付け替えだけで計算するので、近傍を O(1) で評価できます（非対称な距離の 2-opt は反転区間の中の辺も数えるので O(区間の長さ)）。", {cost, tour: tour.join(" ")},
      [tourPanel("巡回路", pts, tour), strip("巡回路（位置 → 都市）", tour.slice())]);
    return {steps, result, raw: out.join(";")};
  }

  const MODELS = {random, timer, distribution_sampling: sampling, index_set: indexSet, zobrist_hash: zobrist, undo_manager: undoManager, tsp_neighborhood: tsp};
  const helpers = {Random, words, small, bigint, u64, real, opsOf, argc, list, fnum, hex, pointsOf, distanceOf, tourOf, tourCost, twoOptDelta, tourPanel, range};
  const api = {MODES: Object.keys(MODELS), helpers, run(id, input) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.HSBasics = api;
})(typeof window !== "undefined" ? window : globalThis);
