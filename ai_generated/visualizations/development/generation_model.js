/* 開発・検証ツール（development）の図解：テストデータの生成（random）と差分テスト（stress）。
 *   DevGeneration.run(id, input) → {steps, result, raw}
 * tools/cp_tools/random_data.py と tools/cp_tools/stress.py の手順をそのまま追う。Python が ValueError を送出する入力は
 * PyError（kind = "ValueError"）にする。raw は検証用に、Python で同じ入力を実行した結果と同じ形に並べた文字列。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("../basic_utility/common_model.js") : root.BUCommon;
  const {H, int, text} = C;
  const {fail, recorder, table, vars, strip, range} = H;
  const s = x => String(x);
  const MASK = (1n << 64n) - 1n;

  class PyError extends Error {
    constructor(kind, why) { super(`${why}（Python は ${kind} を送出します）。`); this.kind = kind; this.why = why; }
  }
  const pyRaise = (kind, why) => { throw new PyError(kind, why); };

  // ================================ Random（SplitMix64）================================
  class Random {
    constructor(seed) { this.state = BigInt.asUintN(64, seed); this.calls = 0; this.log = []; }
    nextU64() {
      this.state = (this.state + 0x9E3779B97F4A7C15n) & MASK;
      let z = this.state;
      z = ((z ^ (z >> 30n)) * 0xBF58476D1CE4E5B9n) & MASK;
      z = ((z ^ (z >> 27n)) * 0x94D049BB133111EBn) & MASK;
      ++this.calls;
      return z ^ (z >> 31n);
    }
    below(n) {
      const b = BigInt(n);
      if (b < 1n || b > 1n << 64n) pyRaise("ValueError", "below requires 1 <= n <= 2**64");
      const limit = (1n << 64n) - (1n << 64n) % b;
      for (let rejected = 0; ; ++rejected) {
        const v = this.nextU64();
        if (v < limit) { const r = Number(v % b); this.log.push([n, r, rejected]); return r; }
      }
    }
    shuffle(a) { for (let i = a.length - 1; i > 0; --i) { const j = this.below(i + 1); [a[i], a[j]] = [a[j], a[i]]; } }
    sample(values, count) {
      const a = [...values];
      if (!(count >= 0 && count <= a.length)) pyRaise("ValueError", "invalid sample size");
      for (let i = 0; i < count; ++i) { const j = i + this.below(a.length - i); [a[i], a[j]] = [a[j], a[i]]; }
      return a.slice(0, count);
    }
  }

  const edgeText = es => es.map(([u, v]) => `${u}-${v}`).join(" ");
  const graphPanel = (title, n, edges, opts = {}) => ({title, graph: {n, edges: edges.map(([u, v]) => [u, v]), directed: !!opts.directed, activeEdges: opts.active || []},
    empty: "辺がありません。"});
  const drawsPanel = rng => table("乱数の使い方（below(n) の値。棄却した回数）", ["回", "below(n)", "値", "棄却"], rng.log.slice(-12).map((r, i) => [s(rng.log.length - Math.min(12, rng.log.length) + i + 1), `below(${r[0]})`, s(r[1]), s(r[2])]),
    {hot: rng.log.length ? [Math.min(12, rng.log.length) - 1] : [], empty: "まだ乱数を使っていません。"});

  const KINDS = {tree: "tree(rng, n)", forest: "forest(rng, n, components)", undirected_graph: "undirected_graph(rng, n, m, components=…, multi=…, loops=…)",
    dag: "dag(rng, n, m)", simple_polygon: "simple_polygon(rng, n, bound)"};
  function randomData(inp) {
    const kind = inp.kind;
    if (!KINDS[kind]) fail("生成する種類を選んでください。");
    const seed = int(inp, "seed", -(1n << 128n), 1n << 128n, "seed");
    const n = Number(int(inp, "n", 0n, 24n, "n（図では 0〜24）"));
    const {steps, emit} = recorder(), rng = new Random(seed);
    const flag = key => (inp[key] === "true" ? true : inp[key] === "false" ? false : fail(`${key} は true か false にしてください。`));
    emit("Random(seed)", `状態 = seed & (2^64 − 1) = ${rng.state}（負の seed も 2 の補数で 64 ビットに丸めます）。next_u64 は SplitMix64 です。below(n) は 2^64 − (2^64 mod n) 以上の値を捨てて引き直すので偏りません。`,
      {seed: s(seed), state: s(rng.state)}, [vars("Random", [["seed", s(seed)], ["状態", s(rng.state)]])]);
    let result, raw;
    const treeEdges = () => {
      const labels = range(0, n);
      rng.shuffle(labels);
      emit("labels を shuffle", `頂点の番号 0〜${n - 1} を Fisher–Yates で並べ替えます（i = ${n - 1} から 1 へ、below(i + 1) と入れ替え）：${labels.join(" ") || "（空）"}。`, {labels: labels.join(" ")},
        [strip("labels（並べ替えた頂点の番号）", labels.map(s), {empty: "頂点がありません。"}), drawsPanel(rng)]);
      const edges = [];
      for (let i = 1; i < n; ++i) {
        const j = rng.below(i);
        edges.push([labels[i], labels[j]]);
        if (i <= 10 || i === n - 1) emit(`i = ${i}：辺 (labels[${i}], labels[below(${i})])`, `below(${i}) = ${j} なので、${labels[i]} を前の頂点 ${labels[j]} につなぎます（前の頂点のどれかにつなぐので木になります）。`, {},
          [graphPanel("木（辺を足す順）", n, edges, {active: [edges.length - 1]}), drawsPanel(rng)]);
      }
      rng.shuffle(edges);
      emit("辺を shuffle", `辺の並びも並べ替えます：${edgeText(edges) || "（なし）"}。`, {edges: edgeText(edges)}, [graphPanel("木", n, edges), drawsPanel(rng)]);
      return edges;
    };
    if (kind === "tree") {
      const edges = treeEdges();
      result = {n, edges}; raw = `${n} | ${edgeText(edges)}`;
    } else if (kind === "forest") {
      const c = Number(int(inp, "components", -1n, 24n, "components"));
      if (!((n === 0 && c === 0) || (c >= 1 && c <= n))) pyRaise("ValueError", "invalid component count");
      const t = treeEdges(), edges = rng.sample(t, n - c);
      emit(`sample(木の辺, ${n} − ${c})`, `木の辺から ${n - c} 本を非復元抽出します（先頭から順に、残りの中から below で 1 本選んで前へ）。辺を ${c - 1} 本除くので、成分は ${c} 個になります。`, {edges: edgeText(edges)},
        [graphPanel(`森（成分 ${c} 個）`, n, edges), drawsPanel(rng)]);
      result = {n, edges}; raw = `${n} | ${edgeText(edges)}`;
    } else if (kind === "undirected_graph") {
      const m = Number(int(inp, "m", 0n, 60n, "m（図では 0〜60）")), multi = flag("multi"), loops = flag("loops");
      const ctext = String(inp.components === undefined ? "" : inp.components).trim();
      const components = ctext === "" || ctext === "None" ? null : Number(int(inp, "components", -1n, 24n, "components"));
      if (components !== null && !((n === 0 && components === 0) || (components >= 1 && components <= n))) pyRaise("ValueError", "invalid component count");
      const labels = range(0, n);
      rng.shuffle(labels);
      const groups = components === null ? [labels] : n ? [labels.slice(0, n - components + 1), ...labels.slice(n - components + 1).map(x => [x])] : [];
      emit("labels を shuffle し、塊に分ける", components === null ? `components を指定しないので、全頂点 ${labels.join(" ") || "（なし）"} を 1 つの塊にします。` :
        `components = ${components} なので、先頭 ${n - components + 1} 頂点の大きな塊と、残り ${components - 1} 個の 1 頂点の塊に分けます（どの m も作れるように）。`,
        {groups: groups.map(g => g.join(",")).join(" | ")}, [table("塊（groups）", ["塊", "頂点"], groups.map((g, i) => [s(i), g.join(" ")]), {empty: "頂点がありません。"}), drawsPanel(rng)]);
      const required = [], key = (a, b) => (a < b ? [a, b] : [b, a]);
      if (components !== null) for (const g of groups) for (let i = 1; i < g.length; ++i) required.push(key(g[i], g[rng.below(i)]));
      if (components !== null) emit("連結にする辺（required）", `各塊の中で、i 番目の頂点を前の頂点 below(i) につなぎます（塊の中の木）。${required.length} 本：${edgeText(required) || "（なし）"}。`, {},
        [graphPanel("required", n, required), drawsPanel(rng)]);
      const candidates = [];
      for (const g of groups) for (let i = 0; i < g.length; ++i) for (let j = loops ? i : i + 1; j < g.length; ++j) candidates.push(key(g[i], g[j]));
      if (m < required.length || (!multi && m > candidates.length) || (m && !candidates.length)) pyRaise("ValueError", "infeasible edge count");
      let edges;
      if (multi) {
        edges = [...required];
        for (let k = required.length; k < m; ++k) edges.push(candidates[rng.below(candidates.length)]);
        emit("残りの辺を復元抽出", `multi = True なので、候補 ${candidates.length} 本（塊の中の頂点の組${loops ? "、自己ループを含む" : ""}）から below で ${m - required.length} 本を重複を許して選びます。`, {}, [graphPanel("辺", n, edges), drawsPanel(rng)]);
      } else {
        const used = new Set(required.map(e => e.join(","))), rest = candidates.filter(e => !used.has(e.join(",")));
        edges = [...required, ...rng.sample(rest, m - required.length)];
        emit("残りの辺を非復元抽出", `required にない候補 ${rest.length} 本から ${m - required.length} 本を sample します（多重辺はできません）。`, {}, [graphPanel("辺", n, edges), drawsPanel(rng)]);
      }
      rng.shuffle(edges);
      emit("辺を shuffle", `最後に辺の並びを並べ替えます：${edgeText(edges) || "（なし）"}。一様な分布ではありません（docstring の注意）。`, {edges: edgeText(edges)}, [graphPanel("無向グラフ", n, edges), drawsPanel(rng)]);
      result = {n, edges}; raw = `${n} | ${edgeText(edges)}`;
    } else if (kind === "dag") {
      const m = Number(int(inp, "m", 0n, 276n, "m"));
      if (!(m >= 0 && m <= n * (n - 1) / 2)) pyRaise("ValueError", "infeasible DAG size");
      const order = range(0, n);
      rng.shuffle(order);
      emit("位相順 order を shuffle", `頂点の並び ${order.join(" ") || "（空）"} を位相順にします。辺は order の前から後ろへだけ向けるので、閉路はできません。`, {order: order.join(" ")},
        [strip("order", order.map(s), {empty: "頂点がありません。"}), drawsPanel(rng)]);
      const all = [];
      for (let i = 0; i < n; ++i) for (let j = i + 1; j < n; ++j) all.push([order[i], order[j]]);
      const edges = rng.sample(all, m);
      emit(`sample(前から後ろへの ${all.length} 本, ${m})`, `order の前の頂点から後ろの頂点への組 ${all.length} 本から ${m} 本を非復元抽出します（辺の並びは抽出した順）。`, {edges: edgeText(edges)},
        [graphPanel("DAG", n, edges, {directed: true}), drawsPanel(rng)]);
      result = {n, edges}; raw = `${n} | ${edgeText(edges)}`;
    } else {
      const bound = Number(int(inp, "bound", -5n, 100n, "bound（図では 100 まで）"));
      if (bound < 1 || !(n >= 3 && n <= 2 * bound + 1)) pyRaise("ValueError", "need 3 <= n <= 2*bound+1");
      const xs = rng.sample(range(-bound, bound + 1), n).sort((a, b) => a - b);
      emit(`sample(range(−${bound}, ${bound + 1}), ${n}) を整列`, `x 座標を ${n} 個選んで昇順にします：${xs.join(" ")}。点 (x, x²) は放物線の上にあるので、どの 3 点も一直線に並ばず、狭義凸（したがって単純）な多角形になります。`, {xs: xs.join(" ")},
        [strip("x 座標", xs.map(s)), drawsPanel(rng)]);
      const points = xs.map(x => [x, x * x]), start = rng.below(n), rotated = points.slice(start).concat(points.slice(0, start));
      const geo = {free: true, points: rotated.map(([x, y], i) => ({x, y, label: s(i), state: i === 0 ? "now" : ""})),
        segments: rotated.map(([x, y], i) => { const [x2, y2] = rotated[(i + 1) % n]; return {x1: x, y1: y, x2, y2, state: ""}; })};
      emit(`start = below(${n}) = ${start} から回す`, `始点を ${start} 番目にずらします（反時計回りのまま）。点：${rotated.map(([x, y]) => `(${x}, ${y})`).join(" ")}。`, {start},
        [{title: "単純多角形（反時計回り、0 が始点）", geo}, drawsPanel(rng)]);
      result = {points: rotated}; raw = rotated.map(([x, y]) => `${x},${y}`).join(" ");
    }
    emit("結果", `next_u64 を ${rng.calls} 回呼びました。同じ seed なら Python の生成器と同じ列になります。`, {}, [vars("結果", [["next_u64 の回数", s(rng.calls)], ["状態", s(rng.state)]])]);
    const res = result.points ? {points: result.points.map(([x, y]) => `(${x}, ${y})`).join(" "), calls: s(rng.calls)}
      : {n: s(result.n), m: s(result.edges.length), edges: edgeText(result.edges) || "（なし）", calls: s(rng.calls)};
    return {steps, result: res, raw};
  }

  // ================================ stress ================================
  // 1 行が 1 つの seed：「generator の出力 | fast の出力 | naive の出力」。各部分の末尾に !exit=N か !timeout を付けると失敗にする
  const unescape = t => t.replace(/\\(.)/g, (_, c) => ({n: "\n", t: "\t", r: "\r", v: "\v", f: "\f", "\\": "\\", "|": "|", s: " "}[c] ?? fail(`「\\${c}」は使えないエスケープです（\\n \\t \\r \\v \\f \\s \\\\ \\| が使えます）。`)));
  const show = t => (t === "" ? "（空）" : t.replace(/\\/g, "\\\\").replace(/\n/g, "\\n").replace(/\t/g, "\\t").replace(/\r/g, "\\r").replace(/\v/g, "\\v").replace(/\f/g, "\\f"));
  function parsePart(part, where) {
    const m = /^(.*?)(?:(?:^|\s+)!(exit=(-?\d+)|timeout))?$/.exec(part.trim());
    const out = unescape(m[1].trim());
    const code = m[2] === "timeout" ? -9 : m[3] !== undefined ? Number(m[3]) : 0;
    if (m[3] !== undefined && (code < -255 || code > 255)) fail(`${where}：終了コードは −255〜255 にしてください。`);
    return {stdout: out, returncode: code, timeout: m[2] === "timeout", get ok() { return this.returncode === 0 && !this.timeout; }};
  }
  // bytes.split()：ASCII の空白（空白・\t・\n・\r・\v・\f）で区切り、空の部分を捨てる
  const tokens = t => t.split(/[ \t\n\r\v\f]+/).filter(Boolean);
  function stress(inp) {
    const compare = inp.compare;
    if (compare !== "tokens" && compare !== "exact") pyRaise("ValueError", "compare must be exact or tokens");
    const start = Number(int(inp, "seed", -(10n ** 9n), 10n ** 9n, "--seed"));
    const timeoutText = String(inp.timeout === undefined ? "" : inp.timeout).trim();
    const timeout = Number(timeoutText);
    if (!/^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/.test(timeoutText)) fail("timeout は数にしてください。");
    if (!Number.isFinite(timeout) || timeout <= 0) pyRaise("ValueError", "timeout must be finite and positive");
    const lines = text(inp, "runs", {max: 2000, name: "各 seed の実行結果"}).split("\n").map(l => l.replace(/\s+$/, "")).filter(l => l.trim());
    if (lines.length < 1 || lines.length > 20) fail("各 seed の実行結果は 1〜20 行（--cases は行の数）にしてください。");
    const cases = lines.map((line, k) => {
      const parts = line.split(/(?<!\\)\|/);
      if (parts.length !== 3) fail(`${k + 1} 行目：「generator の出力 | fast の出力 | naive の出力」の 3 つに分けてください（出力の中の | は \\| と書きます）。`);
      return {generator: parsePart(parts[0], `${k + 1} 行目の generator`), fast: parsePart(parts[1], `${k + 1} 行目の fast`), naive: parsePart(parts[2], `${k + 1} 行目の naive`)};
    });
    const {steps, emit} = recorder(), log = [];
    const status = r => (r.timeout ? "timeout" : r.returncode ? `exit ${r.returncode}` : "ok");
    const logPanel = (hot = []) => table("実行した seed", ["seed", "generator", "fast", "naive", "結果"], log, {hot, empty: "まだ実行していません。"});
    emit("load_config", `generator・fast・naive は空でない argv の配列、timeout = ${timeout} 秒（有限の正の数）、compare = ${compare}。--seed ${start} --cases ${cases.length} で seed ${start}〜${start + cases.length - 1} を順に試します。`,
      {compare, timeout, cases: cases.length}, [vars("設定", [["compare", compare], ["timeout", s(timeout)], ["seed", `${start}〜${start + cases.length - 1}`]])]);
    let final = null;
    for (let k = 0; k < cases.length; ++k) {
      const seed = start + k, c = cases[k];
      const row = [s(seed), status(c.generator), "—", "—", ""];
      log.push(row);
      if (!c.generator.ok) {
        row[4] = "generator_failed";
        emit(`seed ${seed}：generator`, `generator の argv の {seed} を ${seed} に置き換えて実行しましたが、${c.generator.timeout ? `timeout（${timeout} 秒）でプロセスグループごと止めました` : `終了コード ${c.generator.returncode} で終わりました`}。fast と naive は実行しません。`,
          {}, [logPanel([k])]);
        final = {status: "generator_failed", seed, input: c.generator.stdout, ran: ["generator"]};
        break;
      }
      row[2] = status(c.fast); row[3] = status(c.naive);
      emit(`seed ${seed}：同じ入力を fast と naive へ`, `generator の標準出力「${show(c.generator.stdout)}」を、fast と naive の標準入力に渡します（どちらも、片方が失敗しても実行します）。`, {},
        [logPanel([k]), table("出力", ["プログラム", "stdout", "終了"], [["generator", show(c.generator.stdout), status(c.generator)], ["fast", show(c.fast.stdout), status(c.fast)], ["naive", show(c.naive.stdout), status(c.naive)]])]);
      let st;
      if (!c.fast.ok) st = "fast_failed";
      else if (!c.naive.ok) st = "naive_failed";
      else {
        const same = compare === "exact" ? c.fast.stdout === c.naive.stdout : JSON.stringify(tokens(c.fast.stdout)) === JSON.stringify(tokens(c.naive.stdout));
        st = same ? "ok" : "mismatch";
        emit(`seed ${seed}：比べる（${compare}）`, compare === "exact" ? `バイト列としてそのまま比べます：${same ? "一致" : "不一致"}。末尾の改行の有無も区別します。` :
          `空白（空白・\\t・\\n・\\r・\\v・\\f）で区切った字句の列を比べます：fast [${tokens(c.fast.stdout).join(", ")}]、naive [${tokens(c.naive.stdout).join(", ")}] → ${same ? "一致" : "不一致"}。`, {status: st},
          [logPanel([k]), table("字句", ["プログラム", compare === "exact" ? "バイト列" : "字句"], [["fast", compare === "exact" ? show(c.fast.stdout) : tokens(c.fast.stdout).join(" · ") || "（なし）"], ["naive", compare === "exact" ? show(c.naive.stdout) : tokens(c.naive.stdout).join(" · ") || "（なし）"]])]);
      }
      row[4] = st;
      if (st !== "ok") {
        if (st !== "mismatch") emit(`seed ${seed}：${st}`, `${st === "fast_failed" ? "fast" : "naive"} が ${status(st === "fast_failed" ? c.fast : c.naive)} で終わったので、出力は比べずに失敗にします（fast を先に調べます）。`, {status: st}, [logPanel([k])]);
        final = {status: st, seed, input: c.generator.stdout, ran: ["generator", "fast", "naive"]};
        break;
      }
    }
    let message, files = [];
    if (final) {
      files = ["input.txt", ...final.ran.flatMap(p => [`${p}.stdout`, `${p}.stderr`]), "case.json"];
      message = `${final.status}: seed=${final.seed}; saved to .stress-failures/seed-${final.seed}-…`;
      emit("失敗を保存して止まる", `最初に失敗した seed ${final.seed} で止め、.stress-failures/seed-${final.seed}-（一時名）/ に保存します。終了コードは 1。--replay でこのフォルダを渡すと、保存した入力で fast と naive を実行し直します${final.status === "generator_failed" ? "（generator_failed のときは generator から実行し直します）" : ""}。`,
        {status: final.status, seed: final.seed}, [logPanel([log.length - 1]), table("保存するファイル", ["ファイル", "中身"], files.map(f => [f, f === "input.txt" ? show(final.input) : f === "case.json" ? `version 1、seed ${final.seed}、status ${final.status}、設定と各プロセスの記録` : "そのプロセスの出力"]))]);
    } else {
      message = `OK: ${cases.length} cases, seeds ${start}..${start + cases.length - 1}`;
      emit("すべて一致", `${cases.length} 個の seed で fast と naive の出力が一致しました。終了コードは 0。`, {}, [logPanel()]);
    }
    return {steps, result: {message, status: final ? final.status : "ok", executed: s(log.length), saved: files.join(" ") || "（なし）"},
      raw: `${message.replace(/-…$/, "-*")} | ${files.join(" ")}`};
  }

  const MODELS = {random: randomData, stress};
  const run = (id, input) => {
    if (!MODELS[id]) fail(`モード ${id} はありません。`);
    return MODELS[id](input);
  };
  const api = {MODES: Object.keys(MODELS), Random, PyError, tokens, unescape, run};
  if (node) module.exports = api;
  root.DevGeneration = api;
})(typeof window === "undefined" ? globalThis : window);
