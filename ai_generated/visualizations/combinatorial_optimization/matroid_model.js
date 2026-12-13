/* 組合せ最適化：マトロイドの 7 件（matroid_intersection・graphic_matroid・partition_matroid・maximum_weight_independent_set・
 * linear_matroid_parity・matroid_union・weighted_matroid_intersection）。C++ と同じ順にオラクルを呼び、手順を記録する。
 *   COMatroid.run(id, input) → {steps, result, raw}
 * マトロイドは 1 行の文で書く（C++ ドライバも同じ文から同じオラクルを作る）。
 *   uniform k                   … |S| ≤ k（k < 0 なら空集合も独立でない）
 *   partition g₀ g₁ … / c₀ c₁ …  … PartitionMatroid(groups, capacities)
 *   graphic V / u-v u-v …       … GraphicMatroid(V, edges)。要素 i は i 本目の辺
 */
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail, thrown, recorder, table, vars, strip} = H;
  const range = n => Array.from({length: n}, (_, i) => i);
  const INT = /^[-+]?\d+$/;
  const I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";  // 「max_pivots は」のように英字の名前の後ろは空ける
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = Number(s);
    if (x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function int64(s, name) {
    s = String(s).trim();
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x < I64_MIN || x > I64_MAX) fail(`${name}は long long の範囲の整数にしてください。`);
    return x;
  }
  const tokens = v => (Array.isArray(v) ? v.flat().map(String) : String(v === undefined ? "" : v).trim().split(/[\s,]+/)).filter(s => s !== "");
  const lines = v => (Array.isArray(v) ? v.map(r => (Array.isArray(r) ? r.join(" ") : String(r))) : String(v || "").split("\n")).map(s => s.trim()).filter(Boolean);
  const setText = s => `{${s.join(", ")}}`;

  // ---- マトロイドの文 → オラクル（C++ のクラスと同じ順に例外を投げる）----------------------------------
  class DSU {
    constructor(n) { this.p = range(n); }
    find(x) { while (this.p[x] !== x) { this.p[x] = this.p[this.p[x]]; x = this.p[x]; } return x; }
    merge(a, b) { a = this.find(a); b = this.find(b); if (a === b) return false; this.p[b] = a; return true; }
  }
  function matroid(text, name) {
    const [kind, ...rest] = String(text || "").trim().split(/\s+/);
    const body = rest.join(" "), [left, right] = body.split("/").map(s => (s === undefined ? undefined : s.trim()));
    if (kind === "uniform") {
      const k = small(body, -1, 12, `${name}の k`);
      return {kind, size: null, text: `uniform ${k}`, label: () => "", test: s => s.length <= k, describe: `|S| ≤ ${k} の一様マトロイド`};
    }
    if (kind === "partition") {
      if (right === undefined) fail(`${name}は「partition グループ… / 容量…」と書いてください。`);
      const groups = tokens(left).map((g, i) => small(g, -1e9, 1e9, `${name}の ${i} 番目のグループ`));
      const capacity = tokens(right).map((c, i) => small(c, -1e9, 1e9, `${name}の ${i} 番目の容量`));
      if (groups.length > 12 || capacity.length > 12) fail(`${name}の要素と容量は 12 個までにしてください。`);
      if (capacity.some(c => c < 0)) thrown("invalid_argument", `${name}の容量が負です（negative partition capacity）`);
      if (groups.some(g => g < 0 || g >= capacity.length)) thrown("out_of_range", `${name}のグループが容量の個数の範囲外です（partition group）`);
      return {kind, size: groups.length, groups, capacity, text: `partition ${groups.join(" ")} / ${capacity.join(" ")}`, label: e => `g${groups[e]}`,
        describe: `分割マトロイド（グループ ${groups.join(" ")}、容量 ${capacity.join(" ")}）`,
        test(s) {
          const count = Array(capacity.length).fill(0), seen = Array(groups.length).fill(false);
          for (const e of s) {
            if (e < 0 || e >= groups.length) thrown("out_of_range", `${name}に要素 ${e} がありません（partition matroid element）`);
            if (seen[e]) return false;
            seen[e] = true;
            if (count[groups[e]] === capacity[groups[e]]) return false;
            ++count[groups[e]];
          }
          return true;
        }};
    }
    if (kind === "graphic") {
      if (right === undefined) fail(`${name}は「graphic 頂点数 / u-v u-v …」と書いてください。`);
      const vertices = small(left, -1, 12, `${name}の頂点数`);
      const edges = tokens(right).map((t, i) => {
        const m = /^(-?\d+)-(-?\d+)$/.exec(t);
        if (!m) fail(`${name}の ${i} 番目の辺「${t}」は u-v の形にしてください。`);
        return [Number(m[1]), Number(m[2])];
      });
      if (edges.length > 12) fail(`${name}の辺は 12 本までにしてください。`);
      if (vertices < 0) thrown("invalid_argument", `${name}の頂点数が負です`);
      if (edges.some(([u, v]) => u < 0 || v < 0 || u >= vertices || v >= vertices)) thrown("out_of_range", `${name}の辺の端点が頂点の範囲外です（graphic matroid edge endpoint）`);
      return {kind, size: edges.length, vertices, edges, text: `graphic ${vertices} / ${edges.map(e => e.join("-")).join(" ")}`, label: e => (edges[e] ? edges[e].join("-") : ""),
        describe: `グラフ的マトロイド（${vertices} 頂点、辺 ${edges.map(e => e.join("-")).join(" ") || "なし"}）`,
        test(s) {
          const dsu = new DSU(vertices);
          for (const e of s) {
            if (e < 0 || e >= edges.length) thrown("out_of_range", `${name}に要素 ${e} がありません（graphic matroid element）`);
            if (!dsu.merge(edges[e][0], edges[e][1])) return false;
          }
          return true;
        }};
    }
    return fail(`${name}は uniform・partition・graphic のどれかで始めてください。`);
  }
  const counting = m => { const o = {...m, calls: 0}; o.call = s => { ++o.calls; return m.test(s); }; return o; };

  // ---- matroid_intersection ----------------------------------------------------------------------
  function intersection(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, -1, 12, "要素数 n");
    const first = matroid(input.first, "M₁"), second = matroid(input.second, "M₂");
    if (n < 0) thrown("invalid_argument", "要素数が負です（negative matroid ground size）");
    let calls = 0;
    const selected = Array(n).fill(false);
    const elements = (extra = {}) => table("要素", ["要素", "M₁", "M₂", "選んだ", ...Object.keys(extra)],
      range(n).map(e => [e, first.label(e), second.label(e), selected[e] ? "○" : "", ...Object.values(extra).map(col => col[e])]), {hot: extra.hot || []});
    emit("入力", `M₁：${first.describe}。M₂：${second.describe}。両方で独立な最大の集合を、交換グラフの最短の増加路で 1 個ずつ大きくします。`, {n},
      [elements()]);
    ++calls; const e1 = first.test([]); ++calls; const e2 = e1 ? second.test([]) : false;
    if (!e1 || !e2) { calls = e1 ? 2 : 1; thrown("invalid_argument", "空集合が独立でないマトロイドがあります（matroids must contain the empty set）"); }
    calls = 2;
    for (let round = 0; ; ++round) {
      const inside = range(n).filter(e => selected[e]), outside = range(n).filter(e => !selected[e]);
      const test = (oracle, remove, add) => { const s = inside.filter(e => e !== remove); s.push(add); ++calls; return oracle.test(s); };
      const parent = Array(n).fill(-1), queue = [], arcs = [];
      for (const e of outside) if (test(first, -1, e)) { parent[e] = -2; queue.push(e); }
      const sources = queue.slice();
      let target = -1;
      while (queue.length && target < 0) {
        const e = queue.shift();
        if (!selected[e]) {
          if (test(second, -1, e)) { target = e; break; }
          for (const x of inside) if (parent[x] < 0 && parent[x] !== -2 && test(second, x, e)) { parent[x] = e; queue.push(x); arcs.push([e, x]); }
        } else for (const x of outside) if (parent[x] === -1 && test(first, e, x)) { parent[x] = e; queue.push(x); arcs.push([e, x]); }
      }
      const role = range(n).map(e => (sources.includes(e) ? "始点（I+e ∈ M₁）" : parent[e] >= 0 ? `${parent[e]} から` : ""));
      const graph = {title: "交換グラフの探索（幅優先）", graph: {n, directed: true, edges: arcs.map(([a, b]) => [a, b, ""]), active: target >= 0 ? [target] : [],
        labels: range(n).map(e => (selected[e] ? `${e}●` : String(e))), sub: range(n).map(e => (e === target ? "終点" : sources.includes(e) ? "始点" : ""))}};
      if (target < 0) {
        emit(`増加路がない（${round + 1} 回目の探索）`, `始点から終点（I+e ∈ M₂）へ着けないので、今の ${inside.length} 個が最大です。`, {selected: setText(inside), oracle_calls: calls},
          [elements({探索: role}), graph], round);
        const result = {selected: setText(inside), size: String(inside.length), oracle_calls: String(calls)};
        emit("答え", `両方で独立な最大の集合は ${setText(inside)}（${inside.length} 個）。オラクルは ${calls} 回呼びました。`, {selected: setText(inside), oracle_calls: calls}, [elements()]);
        return {steps, result, raw: [inside.length, "|", ...inside, "|", calls]};
      }
      const path = [];
      for (let v = target; v >= 0; v = parent[v]) path.push(v);
      for (const v of path) selected[v] = !selected[v];
      emit(`増加路 ${path.slice().reverse().join(" → ")} で入れ替える`, `I に入っていない要素（${path.filter(v => selected[v]).join("・")}）を入れ、入っていた要素（${path.filter(v => !selected[v]).join("・") || "なし"}）を出します。最短の路なので、両方で独立なまま 1 個増えます。`,
        {selected: setText(range(n).filter(e => selected[e])), oracle_calls: calls}, [elements({探索: role, hot: path}), {...graph, graph: {...graph.graph, active: path}}], round);
    }
  }

  // ---- graphic_matroid / partition_matroid --------------------------------------------------------
  function queries(input, m, max) {
    return lines(input.queries).slice(0, max + 1).map((line, k) => {
      if (k >= max) fail(`問い合わせは ${max} 個までにしてください。`);
      return tokens(line === "-" ? "" : line).map((s, i) => small(s, -1e9, 1e9, `${k + 1} 番目の集合の ${i + 1} 個目`));
    });
  }
  function graphic(input) {
    const {steps, emit} = recorder();
    const m = matroid(`graphic ${input.vertices} / ${tokens(input.edges).join(" ")}`, "グラフ");
    const sets = queries(input, m, 6), answers = [];
    const picture = (title, chosen, hot, cycle) => ({title, graph: {n: m.vertices, directed: false,
      edges: m.edges.map(([u, v], i) => [u, v, `e${i}`, cycle.includes(i) ? "" : chosen.includes(i) ? "changed" : "dashed"]), activeEdges: hot}});
    emit("入力", `${m.vertices} 頂点・${m.edges.length} 本の辺。辺の集合が独立 ⇔ 閉路を含まない（森）です。union-find で 1 本ずつ足して調べます。`, {}, [picture("グラフ", [], [], [])]);
    sets.forEach((s, k) => {
      const dsu = new DSU(m.vertices), taken = [];
      let answer = true;
      for (const e of s) {
        if (e < 0 || e >= m.edges.length) thrown("out_of_range", `辺 ${e} がありません（graphic matroid element）`);
        const [u, v] = m.edges[e];
        if (!dsu.merge(u, v)) {
          answer = false;
          emit(`集合 ${setText(s)}：辺 e${e} で閉路ができる`, `${u} と ${v} はすでに同じ木にあるので、e${e} を足すと閉路です。独立ではありません（以降の辺は調べません）。`, {answer: "false"},
            [picture(`集合 ${k + 1}`, taken, [e], [])], k);
          break;
        }
        taken.push(e);
        emit(`集合 ${setText(s)}：辺 e${e} を足す`, `${u} と ${v} は別の木なので併合します。`, {}, [picture(`集合 ${k + 1}`, taken, [e], [])], k);
      }
      if (answer) emit(`集合 ${setText(s)} は独立`, "閉路ができずに全部足せました（森）。", {answer: "true"}, [picture(`集合 ${k + 1}`, taken, [], [])], k);
      answers.push(answer);
    });
    emit("答え", sets.map((s, k) => `${setText(s)} → ${answers[k]}`).join("、") || "問い合わせがありません。", {}, [table("independent", ["集合", "答え"], sets.map((s, k) => [setText(s), String(answers[k])]))]);
    return {steps, result: {answers: answers.map(String).join(" ") || "なし"}, raw: answers.map(a => (a ? 1 : 0))};
  }
  function partition(input) {
    const {steps, emit} = recorder();
    const m = matroid(`partition ${tokens(input.groups).join(" ")} / ${tokens(input.capacities).join(" ")}`, "分割マトロイド");
    const sets = queries(input, m, 6), answers = [];
    const panel = (title, count, hot) => table(title, ["グループ", "容量", "数えた数"], m.capacity.map((c, g) => [g, c, count[g]]), {hot});
    emit("入力", `要素 ${m.groups.length} 個、グループ ${m.capacity.length} 個。集合が独立 ⇔ どのグループでも選んだ数が容量以下、です。`, {},
      [strip("要素のグループ", m.groups, {labels: range(m.groups.length).map(e => `要素 ${e}`)}), panel("グループの容量", m.capacity.map(() => 0), [])]);
    sets.forEach((s, k) => {
      const count = Array(m.capacity.length).fill(0), seen = Array(m.groups.length).fill(false);
      let answer = true, why = "全部の要素を数えても容量を超えませんでした。";
      for (const e of s) {
        if (e < 0 || e >= m.groups.length) thrown("out_of_range", `要素 ${e} がありません（partition matroid element）`);
        if (seen[e]) { answer = false; why = `要素 ${e} が 2 回あります（集合ではないので false）。`; break; }
        seen[e] = true;
        const g = m.groups[e];
        if (count[g] === m.capacity[g]) { answer = false; why = `要素 ${e} のグループ ${g} はすでに容量 ${m.capacity[g]} に達しています。`; break; }
        ++count[g];
      }
      emit(`集合 ${setText(s)} → ${answer}`, why, {answer: String(answer)}, [panel(`集合 ${k + 1} の数え上げ`, count, [])], k);
      answers.push(answer);
    });
    emit("答え", sets.map((s, k) => `${setText(s)} → ${answers[k]}`).join("、") || "問い合わせがありません。", {}, [table("independent", ["集合", "答え"], sets.map((s, k) => [setText(s), String(answers[k])]))]);
    return {steps, result: {answers: answers.map(String).join(" ") || "なし"}, raw: answers.map(a => (a ? 1 : 0))};
  }

  // ---- maximum_weight_independent_set ------------------------------------------------------------
  function mwis(input) {
    const kind = String(input.kind || "matroid");
    if (kind === "matroid") return mwisMatroid(input);
    if (kind === "graph") return mwisGraph(input);
    return fail("種類は matroid か graph にしてください。");
  }
  function mwisMatroid(input) {
    const {steps, emit} = recorder();
    const weights = tokens(input.weights).map((w, i) => int64(w, `${i} 番目の重み`));
    if (weights.length > 12) fail("重みは 12 個までにしてください。");
    const m = matroid(input.matroid, "マトロイド");
    if (!m.test([])) thrown("invalid_argument", "空集合が独立ではありません（matroid must contain empty set）");
    const order = range(weights.length).sort((a, b) => (weights[a] !== weights[b] ? (weights[a] > weights[b] ? -1 : 1) : a - b));
    const selected = [], verdict = Array(weights.length).fill("");
    let weight = 0n;
    const panel = hot => table("重みの大きい順に調べる", ["順", "要素", "重み", m.kind === "uniform" ? "" : "マトロイド", "判定"], order.map((e, k) => [k + 1, e, String(weights[e]), m.label(e), verdict[e]]), {hot});
    emit("入力", `${m.describe}。重みの大きい順（同じ重みは番号の小さい順）に、足しても独立なら選びます。重みが 0 以下の要素は選びません。`, {}, [panel([])]);
    order.forEach((e, k) => {
      if (weights[e] <= 0n) { verdict[e] = "重み ≤ 0 で選ばない"; return; }
      const candidate = [...selected, e];
      if (m.test(candidate)) { selected.push(e); weight += weights[e]; verdict[e] = "選ぶ"; }
      else verdict[e] = "従属になるので選ばない";
      emit(`要素 ${e}（重み ${weights[e]}）`, verdict[e] === "選ぶ" ? `${setText(candidate)} は独立なので選びます。重みの和 ${weight}。` : `${setText(candidate)} は独立ではありません。`,
        {weight: String(weight), selected: setText(selected)}, [panel([k])], k);
    });
    const sorted = selected.slice().sort((a, b) => a - b);
    emit("答え", `重みの和 ${weight}、選んだ要素 ${setText(sorted)}。マトロイドでは、この貪欲法が最大重みの独立集合を返します。`, {weight: String(weight)}, [panel([])]);
    return {steps, result: {weight: String(weight), selected: setText(sorted)}, raw: [String(weight), "|", ...sorted]};
  }
  function mwisGraph(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, 0, 12, "頂点数");
    const weights = tokens(input.weights).map((w, i) => int64(w, `${i} 番目の重み`));
    if (weights.length !== n) thrown("invalid_argument", "重みの個数が頂点数と違います");
    const edges = lines(input.edges).map((line, k) => {
      const t = tokens(line);
      if (t.length !== 2) fail(`${k + 1} 本目の辺は「u v」の 2 個の数で書いてください。`);
      return t.map(s => small(s, 0, n - 1, `${k + 1} 本目の辺の端点`));
    });
    if (edges.length > 24) fail("辺は 24 本までにしてください。");
    const adjacent = Array(n).fill(0n);
    let candidates = 0n;
    for (let v = 0; v < n; ++v) if (weights[v] > 0n) candidates |= 1n << BigInt(v);
    for (const [a, b] of edges) {
      if (a === b) candidates &= ~(1n << BigInt(a));
      else { adjacent[a] |= 1n << BigInt(b); adjacent[b] |= 1n << BigInt(a); }
    }
    const has = (mask, v) => (mask >> BigInt(v)) & 1n;
    const pop = mask => { let k = 0; for (; mask; mask &= mask - 1n) ++k; return k; };
    let best = {weight: 0n, selected: []}, nodes = 0, shown = 0;
    const LIMIT = 80;
    const current = [];
    const picture = (title, active, chosen) => ({title, graph: {n, directed: false, edges: edges.map(([a, b]) => [a, b, ""]),
      sub: range(n).map(v => `w=${weights[v]}`), active: range(n).filter(v => has(active, v)),
      classes: range(n).map(v => (chosen.includes(v) ? "done" : has(active, v) ? "" : "muted"))}});
    emit("入力", `${n} 頂点の無向グラフで、隣り合わない頂点の集合の重みの和を最大にします（NP 困難なので分枝限定法、最悪は指数時間）。重みが 0 以下の頂点と自己ループのある頂点は最初から候補にしません。`,
      {}, [picture("グラフ（太字は候補）", candidates, [])]);
    const note = (title, detail, active) => { ++nodes; if (shown < LIMIT) { ++shown; emit(title, detail, {best: String(best.weight), nodes}, [picture("探索中（太字は残りの候補、塗りは選んだ頂点）", active, current.slice())], nodes); } };
    const search = (active, score) => {
      let bound = score, vertex = -1, degree = -1;
      for (let v = 0; v < n; ++v) if (has(active, v)) { bound += weights[v]; const d = pop(active & adjacent[v]); if (d > degree) { degree = d; vertex = v; } }
      if (bound <= best.weight) { note("枝刈り", `上界 ${bound}（今の和 ${score} + 残りの候補の重み）が最良 ${best.weight} 以下です。`, active); return; }
      if (vertex < 0) {
        if (score > best.weight) { best = {weight: score, selected: current.slice()}; note(`よりよい解 ${score}`, `候補がなくなりました。${setText(current.slice().sort((a, b) => a - b))} を最良にします。`, active); }
        return;
      }
      if (degree === 0) {
        const selected = current.slice();
        for (let v = 0; v < n; ++v) if (has(active, v)) selected.push(v);
        best = {weight: bound, selected};
        note(`よりよい解 ${bound}`, "残りの候補はどれも隣り合わないので全部選びます。", active);
        return;
      }
      note(`頂点 ${vertex} で分ける`, `残りの候補で次数が最大の頂点 ${vertex}（次数 ${degree}）を、選ぶ（隣を候補から外す）・選ばないの 2 通りに分けます。`, active);
      const rest = active & ~(1n << BigInt(vertex));
      current.push(vertex);
      search(rest & ~adjacent[vertex], score + weights[vertex]);
      current.pop();
      search(rest, score);
    };
    search(candidates, 0n);
    const sorted = best.selected.slice().sort((a, b) => a - b);
    emit("答え", `重みの和 ${best.weight}、選んだ頂点 ${setText(sorted)}。探索した節点は ${nodes} 個${nodes > shown ? `（図は最初の ${shown} 個）` : ""}です。`, {weight: String(best.weight)},
      [picture("最大重み独立集合", 0n, sorted)]);
    return {steps, result: {weight: String(best.weight), selected: setText(sorted)}, raw: [String(best.weight), "|", ...sorted]};
  }

  // ---- linear_matroid_parity ---------------------------------------------------------------------
  const PRIMES = [2, 3, 5, 7, 998244353];
  function splitmix(seed) {
    let state = BigInt.asUintN(64, seed);
    const M = (1n << 64n) - 1n;
    const next = () => {
      state = (state + 0x9e3779b97f4a7c15n) & M;
      let z = state;
      z = ((z ^ (z >> 30n)) * 0xbf58476d1ce4e5b9n) & M;
      z = ((z ^ (z >> 27n)) * 0x94d049bb133111ebn) & M;
      return z ^ (z >> 31n);
    };
    return {uniform(bound) {
      const b = BigInt(bound), threshold = ((1n << 64n) - b) % b;
      for (;;) { const v = next(); if (v >= threshold) return Number(v % b); }
    }};
  }
  function parity(input) {
    const {steps, emit} = recorder();
    const mod = small(input.modulus, 2, 998244353, "法");
    if (!PRIMES.includes(mod)) fail(`法は ${PRIMES.join("・")} のどれかにしてください（C++ ではテンプレート引数）。`);
    const M = BigInt(mod), norm = x => Number(((BigInt(x) % M) + M) % M);
    const pairs = lines(input.pairs).map((line, k) => {
      const halves = line.split("|");
      if (halves.length !== 2) fail(`${k + 1} 行目は「u の成分 | v の成分」と書いてください。`);
      return halves.map(h => tokens(h).map((s, j) => small(s, -1e9, 1e9, `${k + 1} 行目の ${j + 1} 個目の成分`)));
    });
    if (pairs.length > 8) fail("組は 8 個までにしてください。");
    const d = pairs.length ? pairs[0][0].length : 0;
    if (d > 6) fail("ベクトルの次元は 6 までにしてください。");
    if (pairs.some(([u, v]) => u.length !== d || v.length !== d)) thrown("invalid_argument", "組によってベクトルの次元が違います（matroid pair dimensions differ）");
    const P = pairs.map(([u, v]) => [u.map(norm), v.map(norm)]);
    const mul = (a, b) => Number(BigInt(a) * BigInt(b) % M), sub = (a, b) => (a >= b ? a - b : a - b + mod), add = (a, b) => (a + b >= mod ? a + b - mod : a + b);
    const inverse = a => { let r = 1, e = mod - 2; for (; e; e >>= 1, a = mul(a, a)) if (e & 1) r = mul(r, a); return r; };
    const rank = (rows, columns) => {
      const a = rows.map(r => r.slice());
      let r = 0;
      for (let col = 0; col < columns && r < a.length; ++col) {
        let row = r;
        while (row < a.length && !a[row][col]) ++row;
        if (row === a.length) continue;
        [a[r], a[row]] = [a[row], a[r]];
        const inv = inverse(a[r][col]);
        for (let j = col; j < columns; ++j) a[r][j] = mul(a[r][j], inv);
        for (let i = r + 1; i < a.length; ++i) { const f = a[i][col]; for (let j = col; j < columns; ++j) a[i][j] = sub(a[i][j], mul(f, a[r][j])); }
        ++r;
      }
      return r;
    };
    const independent = sel => rank(sel.flatMap(i => [P[i][0], P[i][1]]), d) === 2 * sel.length;
    const vec = v => `(${v.join(", ")})`;
    const pairTable = (title, chosen, hot) => table(title, ["組", "u", "v", "選んだ"], P.map(([u, v], i) => [i, vec(u), vec(v), chosen.includes(i) ? "○" : ""]), {hot});
    const method = String(input.method || "randomized");
    emit("入力", `${pairs.length} 組のベクトルの組（${d} 次元、法 ${mod}）。選んだ組の 2 本ずつを全部並べて一次独立になる、組の最大個数を求めます。`, {}, [pairTable("組", [], [])]);
    if (method === "exact") {
      let best = [], visited = 0, shown = 0;
      const current = [];
      const dfs = i => {
        if (current.length + P.length - i <= best.length) return;
        if (i === P.length) {
          best = current.slice();
          emit(`よりよい集合 ${setText(best)}`, `${best.length} 組を選べました。`, {best: setText(best)}, [pairTable("探索", best, [])], ++visited);
          return;
        }
        current.push(i);
        const ok = independent(current);
        if (shown++ < 60) emit(`組 ${i} を足すか`, ok ? `${setText(current)} は一次独立なので、足したまま先へ進みます。` : `${setText(current)} は一次従属なので、足さない方だけ調べます。`, {best: setText(best)}, [pairTable("探索", current.slice(), [i])], ++visited);
        if (ok) dfs(i + 1);
        current.pop();
        dfs(i + 1);
      };
      dfs(0);
      emit("答え", `最大は ${best.length} 組 ${setText(best)}（全探索、O(2^m poly)）。`, {size: best.length}, [pairTable("答え", best, [])]);
      return {steps, result: {selected: setText(best), size: String(best.length)}, raw: [best.length, "|", ...best]};
    }
    if (method !== "randomized") fail("方法は randomized か exact にしてください。");
    const trials = small(input.trials, 0, 8, "試行回数");
    const seedText = String(input.seed === undefined ? "20261018" : input.seed).trim();
    if (!/^\d+$/.test(seedText) || BigInt(seedText) >= 1n << 64n) fail("seed は 0〜2^64 − 1 の整数にしてください。");
    if (!trials) thrown("invalid_argument", "試行回数が 0 です（matroid parity needs a positive trial count）");
    let best = [];
    for (let i = 0; i < P.length; ++i) { const next = [...best, i]; if (independent(next)) best = next; }
    emit("貪欲な初期解", `番号順に、足しても一次独立なら足します。全部の試行が外れても、この集合は返せます：${setText(best)}。`, {best: setText(best)}, [pairTable("貪欲", best, [])]);
    const random = splitmix(BigInt(seedText));
    for (let trial = 0; trial < trials; ++trial) {
      const coefficients = P.map(() => random.uniform(mod));
      const matrix = range(d).map(() => Array(d).fill(0));
      const update = (k, sign) => {
        const [u, v] = P[k];
        for (let i = 0; i < d; ++i) for (let j = 0; j < d; ++j) {
          const delta = mul(coefficients[k], sub(mul(u[i], v[j]), mul(v[i], u[j])));
          matrix[i][j] = sign > 0 ? add(matrix[i][j], delta) : sub(matrix[i][j], delta);
        }
      };
      for (let k = 0; k < P.length; ++k) update(k, 1);
      const target = rank(matrix, d), selected = [];
      emit(`試行 ${trial + 1}：交代行列 Σ xₖ(uₖvₖᵀ − vₖuₖᵀ)`, `乱数 x = ${coefficients.join(", ")}。rank ${target} なので、${target / 2 | 0} 組が選べる見込みです（Lovász）。`, {rank: target},
        [table("交代行列", range(d).map(j => `列 ${j}`), matrix.map(r => r.slice()))], trial + 1);
      for (let k = 0; k < P.length; ++k) {
        update(k, -1);
        if (rank(matrix, d) !== target) { update(k, 1); selected.push(k); }
      }
      const accepted = selected.length === (target >> 1) && selected.length > best.length && independent(selected);
      if (accepted) best = selected;
      emit(`試行 ${trial + 1}：組を 1 つずつ外して rank を見る`, `外すと rank が下がる組を残しました：${setText(selected)}。${accepted ? "一次独立で、今までより多いので採用します。" : "採用しません（個数が rank/2 と違う、今までより多くない、または一次従属）。"}`,
        {best: setText(best)}, [pairTable(`試行 ${trial + 1}`, selected, [])], trial + 1);
    }
    emit("答え", `${setText(best)}（${best.length} 組）。返す集合が一次独立なことは必ず確かめますが、最大であることは確率的です（固定の seed なので結果は毎回同じ）。`, {size: best.length}, [pairTable("答え", best, [])]);
    return {steps, result: {selected: setText(best), size: String(best.length)}, raw: [best.length, "|", ...best]};
  }

  // ---- matroid_union -----------------------------------------------------------------------------
  function union(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, -1, 12, "要素数 n");
    const specs = lines(input.matroids);
    if (specs.length > 4) fail("マトロイドは 4 個までにしてください。");
    const oracles = specs.map((s, j) => matroid(s, `M${j}`));
    if (n < 0) thrown("invalid_argument", "要素数が負です（negative union ground size）");
    let calls = 0;
    for (const o of oracles) { ++calls; if (!o.test([])) thrown("invalid_argument", "空集合が独立でないマトロイドがあります（matroid must contain empty set）"); }
    const assignment = Array(n).fill(-1), sets = oracles.map(() => []);
    let cardinality = 0;
    const panel = (title, extra = [], hot = []) => table(title, ["要素", "割り当て", ...extra.map(e => e[0])], range(n).map(e => [e, assignment[e] < 0 ? "なし" : `M${assignment[e]}`, ...extra.map(x => x[1][e])]), {hot});
    emit("入力", `${oracles.map((o, j) => `M${j}：${o.describe}`).join("。")}。要素を各マトロイドの独立集合に分けて割り当て、割り当てる個数を最大にします（matroid_partition も同じ）。`, {}, [panel("要素")]);
    for (let round = 0; ; ++round) {
      const parent = Array(n).fill(-1), queue = [];
      for (let e = 0; e < n; ++e) if (assignment[e] < 0) { parent[e] = -2; queue.push(e); }
      let last = -1, target = 0;
      const test = (j, remove, add) => { const s = sets[j].slice(); if (remove >= 0) s.splice(s.indexOf(remove), 1); s.push(add); ++calls; return oracles[j].test(s); };
      while (queue.length && last < 0) {
        const e = queue.shift();
        for (let j = 0; j < oracles.length && last < 0; ++j) {
          if (assignment[e] >= 0 && assignment[e] === j) continue;
          if (test(j, -1, e)) { last = e; target = j; break; }
          for (const removed of sets[j]) if (parent[removed] === -1 && test(j, removed, e)) { parent[removed] = e; queue.push(removed); }
        }
      }
      const via = range(n).map(e => (parent[e] === -2 ? "始点（未割り当て）" : parent[e] >= 0 ? `${parent[e]} に場所を譲る` : ""));
      if (last < 0) {
        emit(`増加路がない（${round + 1} 回目の探索）`, `どの未割り当ての要素からも、空きのあるマトロイドへ着けませんでした。${cardinality} 個が最大です。`, {cardinality, oracle_calls: calls}, [panel("探索", [["探索", via]])], round);
        break;
      }
      const path = [];
      let color = target;
      for (let v = last; v >= 0; v = parent[v]) { const old = assignment[v]; assignment[v] = color; path.push(`${v}→M${color}`); color = old; }
      for (const s of sets) s.length = 0;
      for (let e = 0; e < n; ++e) if (assignment[e] >= 0) sets[assignment[e]].push(e);
      ++cardinality;
      emit(`増加路で割り当て直す（${cardinality} 個）`, `要素 ${last} を M${target} に入れ、路に沿って ${path.join("、")} と割り当て直します。`, {cardinality, oracle_calls: calls},
        [panel("探索", [["探索", via]], [last])], round);
    }
    const complete = cardinality === n;
    emit("答え", `${cardinality} 個を割り当てました（complete = ${complete}）。${sets.map((s, j) => `M${j}：${setText(s)}`).join("、")}。オラクルは ${calls} 回。`, {cardinality, complete: String(complete)}, [panel("割り当て")]);
    return {steps, result: {cardinality: String(cardinality), complete: String(complete), sets: sets.map((s, j) => `M${j}${setText(s)}`).join(" "), oracle_calls: String(calls)},
      raw: [cardinality, complete ? 1 : 0, "|", ...assignment, "|", calls]};
  }

  // ---- weighted_matroid_intersection -------------------------------------------------------------
  function weighted(input) {
    const {steps, emit} = recorder();
    const weights = tokens(input.weights).map((w, i) => int64(w, `${i} 番目の重み`));
    if (weights.length > 10) fail("重みは 10 個までにしてください。");
    const first = matroid(input.first, "M₁"), second = matroid(input.second, "M₂");
    const n = weights.length, source = n, sink = n + 1;
    let calls = 2;
    if (!first.test([]) || !second.test([])) thrown("invalid_argument", "空集合が独立でないマトロイドがあります（matroids must contain empty set）");
    const bySize = [{weight: 0n, selected: []}];
    let best = {weight: 0n, selected: []};
    const selected = Array(n).fill(false);
    const elements = (extra = [], hot = []) => table("要素", ["要素", "重み", "M₁", "M₂", "選んだ", ...extra.map(x => x[0])],
      range(n).map(e => [e, String(weights[e]), first.label(e), second.label(e), selected[e] ? "○" : "", ...extra.map(x => x[1][e])]), {hot});
    emit("入力", `M₁：${first.describe}。M₂：${second.describe}。両方で独立な集合のうち重みの和が最大のものを、要素数ごとに求めます。入れる要素に −w、出す要素に +w の長さを付け、長さ（同じなら辺の数）が最小の増加路で 1 個ずつ増やします。`,
      {}, [elements()]);
    for (let round = 0; ; ++round) {
      const inside = range(n).filter(e => selected[e]), outside = range(n).filter(e => !selected[e]);
      const arcs = [];
      const test = (oracle, remove, add) => { const s = inside.filter(e => e !== remove); s.push(add); ++calls; return oracle.test(s); };
      for (const e of outside) {
        if (test(first, -1, e)) arcs.push({from: source, to: e, cost: -weights[e]});
        if (test(second, -1, e)) arcs.push({from: e, to: sink, cost: 0n});
        for (const x of inside) {
          if (test(first, x, e)) arcs.push({from: x, to: e, cost: -weights[e]});
          if (test(second, x, e)) arcs.push({from: e, to: x, cost: weights[x]});
        }
      }
      const distance = Array(n + 2).fill(0n), length = Array(n + 2).fill(0), parent = Array(n + 2).fill(-1), reached = Array(n + 2).fill(false);
      reached[source] = true;
      for (let pass = 0; pass < n + 2; ++pass) {
        let changed = false;
        for (const a of arcs) if (reached[a.from]) {
          const next = distance[a.from] + a.cost, hops = length[a.from] + 1;
          if (!reached[a.to] || next < distance[a.to] || (next === distance[a.to] && hops < length[a.to])) {
            reached[a.to] = true; distance[a.to] = next; length[a.to] = hops; parent[a.to] = a.from; changed = true;
          }
        }
        if (!changed) break;
        if (pass === n + 1) thrown("logic_error", "交換グラフに負の閉路があります（オラクルがマトロイドではありません）");
      }
      const name = v => (v === source ? "s" : v === sink ? "t" : String(v));
      const graph = {title: "交換グラフ（辺の数は長さ）", graph: {n: n + 2, directed: true, labels: range(n + 2).map(v => (v < n && selected[v] ? `${v}●` : name(v))),
        columns: [[source], outside, inside, [sink]].filter(c => c.length),
        edges: arcs.map(a => [a.from, a.to, String(a.cost)]), sub: range(n + 2).map(v => (reached[v] ? `${distance[v]}` : "∞"))}};
      if (!reached[sink]) {
        emit(`t に着かない（要素数 ${inside.length} で終わり）`, "これ以上大きい共通の独立集合はありません。", {weight: String(best.weight)}, [elements(), graph], round);
        break;
      }
      const path = [];
      for (let e = parent[sink]; e !== source; e = parent[e]) { if (e < 0 || e >= n || path.length >= n) thrown("logic_error", "増加路が不正です"); path.push(e); }
      const pathEdges = [];
      for (let v = sink; v !== source; v = parent[v]) pathEdges.push(arcs.findIndex(a => a.to === v && a.from === parent[v]));
      for (const e of path) selected[e] = !selected[e];
      const now = range(n).filter(e => selected[e]), weight = now.reduce((s, e) => s + weights[e], 0n);
      calls += 2;
      if (now.length !== bySize.length || !first.test(now) || !second.test(now)) thrown("logic_error", "増やした集合が独立ではありません");
      if (weight >= best.weight) best = {weight, selected: now};
      bySize.push({weight, selected: now});
      emit(`長さ ${distance[sink]} の増加路で ${now.length} 個にする`, `路 s → ${path.slice().reverse().join(" → ")} → t（長さ = 失う重み）。要素数 ${now.length} での最大の重みは ${weight}：${setText(now)}。`,
        {weight: String(weight), size: now.length}, [elements([], path), {...graph, graph: {...graph.graph, activeEdges: pathEdges}}], round);
    }
    emit("答え", `重みの和の最大は ${best.weight}（${setText(best.selected)}、同じ重みなら要素の多い方）。要素数ごとの最大：${bySize.map((s, k) => `${k} 個 ${s.weight}`).join("、")}。`, {weight: String(best.weight)},
      [table("by_size", ["要素数", "重み", "集合"], bySize.map((s, k) => [k, String(s.weight), setText(s.selected)]))]);
    return {steps, result: {weight: String(best.weight), selected: setText(best.selected), by_size: bySize.map(s => String(s.weight)).join(" "), oracle_calls: String(calls)},
      raw: [String(best.weight), "|", ...best.selected, "|", ...bySize.map(s => String(s.weight)), "|", calls]};
  }

  const MODELS = {matroid_intersection: intersection, graphic_matroid: graphic, partition_matroid: partition, maximum_weight_independent_set: mwis,
    linear_matroid_parity: parity, matroid_union: union, weighted_matroid_intersection: weighted};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id} です。`);
    return MODELS[id](input || {});
  }, matroid, splitmix};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.COMatroid = api;
})(typeof window !== "undefined" ? window : globalThis);
