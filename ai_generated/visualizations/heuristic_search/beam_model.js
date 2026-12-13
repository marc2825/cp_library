/* 探索・ヒューリスティック：ビームサーチ（beam_search.hpp）・重複を除くビームサーチ（beam_search_unique.hpp）・
 * 差分のビームサーチ（delta_beam_search.hpp）・chokudai search（chokudai_search.hpp）の 4 件。C++ と同じ順に計算し、手順を記録する。
 *   HSBeam.run(id, input) → {steps, result, raw}
 * 図の問題は「整数 v から始め、1 手で moves のどれかを足す。評価値は (v − target)²」。C++ は任意の State と callback を受け取る。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const H = node ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const B = node ? require("./basics_model.js").helpers : root.HSBasics.helpers;
  const {fail, thrown, recorder, table, vars, strip} = H;
  const {words, small, list, range} = B;

  // ---- 入力と問題 ----------------------------------------------------------------------------
  function toyOf(input) {
    const start = small(input.start, -1000, 1000, "開始値"), target = small(input.target, -1000, 1000, "目標値");
    const moves = words(input.moves).map((s, i) => small(s, -50, 50, `${i + 1} 番目の手`));
    if (moves.length > 4) fail("手は 4 個までにしてください。");
    const goal = String(input.goal || "minimize");
    if (goal !== "minimize" && goal !== "maximize") fail("目的は minimize か maximize にしてください。");
    return {start, target, moves, goal, score: v => (v - target) * (v - target)};
  }
  const better = (a, b, goal) => (goal === "minimize" ? a < b : a > b);
  const signed = m => (m >= 0 ? `+${m}` : `${m}`);
  const intro = t => `整数 ${t.start} から始め、1 手で ${t.moves.length ? list(t.moves.map(signed)) : "（手なし）"} のどれかを足します。評価値は (v − ${t.target})² で、${t.goal === "minimize" ? "小さい" : "大きい"}ほど良い状態です。`;
  // 探索木の図：nodes = [{value, score, parent, move, cls}]
  const treePanel = (title, nodes) => ({title, graph: {n: nodes.length, tree: true, directed: true, edges: nodes.flatMap((x, i) => (x.parent >= 0 ? [[x.parent, i, signed(x.move)]] : [])),
    labels: nodes.map(x => String(x.value)), sub: nodes.map(x => `${x.score}`), classes: nodes.map(x => x.cls || "")}});
  const TERM = {depth_limit: "深さの上限", exhausted: "子がない（展開できない）", stopped: "停止"};

  // ================================ ビームサーチ（重複あり・なし）================================
  function beam(input, unique) {
    const t = toyOf(input);
    const width = small(input.width, 0, 4, "幅 width"), maxDepth = small(input.depth, 0, 6, "深さの上限");
    const {steps, emit} = recorder();
    if (!width) thrown("invalid_argument", "幅が 0 です（beam width must be positive）");
    const s0 = t.score(t.start);
    const kept = [{value: t.start, score: s0, parent: -1, move: 0, depth: 0}];
    let frontier = [0], depth = 0, evaluations = 1, termination = "depth_limit";
    const show = (extra = [], hot = []) => kept.map((x, i) => Object.assign({}, x, {cls: hot.includes(i) ? "now" : frontier.includes(i) ? "changed" : ""})).concat(extra);
    emit("初期状態", `${intro(t)} 各深さで、今のビーム（幅 ${width} 以下）の全状態を展開し、子を評価値の順に並べて上位 ${width} 個だけを残します。${unique ? "同じ状態（key = 値）は、良い方（同点なら先に出た方）を 1 つだけ残します。" : "同じ状態が何度出ても別々に残します。"}`,
      {depth: 0, frontier: `${t.start}`}, [treePanel("探索木（数字は値、下は評価値）", show())], -1);
    for (let d = 0; d < maxDepth; ++d) {
      const next = [];
      frontier.forEach((p, rank) => t.moves.forEach((m, c) => {
        ++evaluations;
        const v = kept[p].value + m;
        next.push({value: v, score: t.score(v), parent: p, move: m, depth: d + 1, rank, child: c});
      }));
      if (!next.length) {
        termination = "exhausted";
        emit(`深さ ${d + 1}：子がない`, "どの状態にも子がないので、今のビームのまま終わります。", {depth}, [treePanel("探索木（数字は値、下は評価値）", show())], d);
        break;
      }
      const cands = next.map(x => Object.assign({}, x, {cls: "now"}));
      emit(`深さ ${d + 1}：${frontier.length} 個の状態を展開して ${next.length} 個の子`, `ビームの順（良い順）に親を取り、手の順に子を作って評価します（評価 ${next.length} 回）。`, {depth: d + 1, children: next.length},
        [treePanel("探索木（強調はこれから選ぶ子、塗りは今のビーム）", show(cands)),
          table("子", ["#", "親の値", "手", "値", "評価値"], next.map((x, i) => [i, kept[x.parent].value, signed(x.move), x.value, x.score]))], d);
      const order = next.map((x, i) => i).sort((a, b) => (better(next[a].score, next[b].score, t.goal) ? -1 : better(next[b].score, next[a].score, t.goal) ? 1 : a - b));
      const take = [], dropped = new Set(), dup = new Set();
      if (unique) {
        const seen = new Set();
        for (const i of order) {
          if (take.length === width) { dropped.add(i); continue; }
          if (seen.has(next[i].value)) { dup.add(i); continue; }
          seen.add(next[i].value); take.push(i);
        }
      } else order.forEach((i, k) => (k < width ? take.push(i) : dropped.add(i)));
      const ids = take.map(i => { kept.push(next[i]); return kept.length - 1; });
      const rows = order.map(i => [i, next[i].value, next[i].score, take.includes(i) ? "残す" : dup.has(i) ? "同じ値（消す）" : "幅の外"]);
      frontier = ids;
      ++depth;
      const nodes = show(next.map((x, i) => (take.includes(i) ? null : Object.assign({}, x, {cls: "red"}))).filter(Boolean));
      emit(`深さ ${d + 1}：上位 ${ids.length} 個を残す`, `評価値の順に安定ソートし（同点なら親・手の順）、${unique ? "同じ値の 2 個目以降を消しながら" : ""}先頭 ${width} 個を残します。${unique && dup.size ? `重複で消えた子 ${dup.size} 個。` : ""}${!unique && new Set(ids.map(i => kept[i].value)).size < ids.length ? "同じ値の状態が重複して残っています（beam_search_unique なら 1 つにまとめます）。" : ""}`,
        {depth, frontier: ids.map(i => kept[i].value).join(" ")}, [treePanel("探索木（塗りが残した状態、破線は捨てた子）", nodes),
          table("並べ替えた子", ["#", "値", "評価値", ""], rows, {hot: rows.map((r, k) => (r[3] === "残す" ? k : -1)).filter(k => k >= 0)})], d);
    }
    const best = kept[frontier[0]];
    const result = {best_state: best.value, best_score: best.score, frontier: list(frontier.map(i => `${kept[i].value}（${kept[i].score}）`)), depth, evaluations, termination};
    emit("結果", `${TERM[termination]}で終わりました。最良は ${best.value}（評価値 ${best.score}）。frontier は最後の深さの状態だけで、途中の深さのもっと良い状態は返しません。`, {best: best.value},
      [treePanel("探索木（塗りが最後のビーム）", show([], [frontier[0]]))]);
    return {steps, result, raw: `${frontier.map(i => `${kept[i].value}:${kept[i].score}`).join(" ")}|${depth} ${evaluations} ${termination}`};
  }

  // ================================ 差分のビームサーチ ================================
  function deltaBeam(input) {
    const t = toyOf(input);
    const width = small(input.width, 0, 4, "幅 width"), maxDepth = small(input.depth, 0, 6, "深さの上限");
    const {steps, emit} = recorder();
    if (!width) thrown("invalid_argument", "幅が 0 です（beam width must be positive）");
    const nodes = [{parent: 0, move: null, score: t.score(t.start), children: [], value: t.start}];
    let frontier = [0], depth = 0, evaluations = 1, termination = "depth_limit", applies = 0;
    const show = (extra = [], hot = []) => nodes.map((x, i) => ({value: x.value, score: x.score, parent: i ? x.parent : -1, move: x.move, cls: hot.includes(i) ? "now" : frontier.includes(i) ? "changed" : ""})).concat(extra);
    emit("初期状態", `${intro(t)} 状態は 1 つだけ持ち、ノードには「親と手と評価値」だけを保存します。各深さで、ビームの状態の祖先をたどる深さ優先で手を apply・undo し、子の評価値は差分 delta だけで求めます。`,
      {state: t.start}, [treePanel("保存したノード（数字は値、下は評価値）", show())], -1);
    for (; depth < maxDepth;) {
      const active = Array(nodes.length).fill(false), rank = Array(nodes.length).fill(frontier.length);
      frontier.forEach((q0, i) => { let q = q0; rank[q] = i; while (!active[q]) { active[q] = true; if (!q) break; q = nodes[q].parent; } });
      const cands = [], log = [];
      let state = t.start;
      const stack = [{node: 0, next: 0}], pathMoves = [];
      while (stack.length) {
        const top = stack[stack.length - 1], q = top.node;
        if (rank[q] !== frontier.length) {
          t.moves.forEach((m, c) => {
            ++evaluations; applies += 2;
            const value = nodes[q].score + ((state + m - t.target) ** 2 - (state - t.target) ** 2);
            cands.push({parent: q, rank: rank[q], child: c, move: m, score: value, value: state + m});
          });
          log.push([`値 ${state} の子を評価`, t.moves.length ? t.moves.map(m => `${signed(m)}→${nodes[q].score + ((state + m - t.target) ** 2 - (state - t.target) ** 2)}`).join("、") : "手なし"]);
          stack.pop();
          if (q) { const m = pathMoves.pop(); state -= m; ++applies; log.push([`undo ${signed(m)}`, `値 ${state}`]); }
          continue;
        }
        while (top.next < nodes[q].children.length && !active[nodes[q].children[top.next]]) ++top.next;
        if (top.next === nodes[q].children.length) {
          stack.pop();
          if (q) { const m = pathMoves.pop(); state -= m; ++applies; log.push([`undo ${signed(m)}`, `値 ${state}`]); }
        } else {
          const child = nodes[q].children[top.next++];
          state += nodes[child].move; pathMoves.push(nodes[child].move); ++applies;
          log.push([`apply ${signed(nodes[child].move)}`, `値 ${state}`]);
          stack.push({node: child, next: 0});
        }
      }
      if (!cands.length) {
        termination = "exhausted";
        emit(`深さ ${depth + 1}：子がない`, "手がないので候補ができません。今のビームのまま終わります。", {depth}, [treePanel("保存したノード", show())], depth);
        break;
      }
      emit(`深さ ${depth + 1}：深さ優先で ${cands.length} 個の子を差分評価`, `根から、ビームの状態の祖先だけをたどります（共通の手順は 1 回の apply で済む）。ビームの状態に着いたら、各手を apply → 評価値 = 親の評価値 + delta → undo します。状態は最後に元へ戻ります。`,
        {depth: depth + 1, candidates: cands.length}, [treePanel("保存したノード（強調は候補、塗りは今のビーム）", show(cands.map(c => ({value: c.value, score: c.score, parent: c.parent, move: c.move, cls: "now"})))),
          table("apply と undo の順", ["操作", "状態"], log.slice(0, 30))], depth);
      const order = cands.map((c, i) => i).sort((a, b) => {
        const x = cands[a], y = cands[b];
        if (x.score !== y.score) return better(x.score, y.score, t.goal) ? -1 : 1;
        return x.rank - y.rank || x.child - y.child;
      });
      const take = order.slice(0, width);
      frontier = [];
      for (const i of take) {
        const c = cands[i], id = nodes.length;
        nodes.push({parent: c.parent, move: c.move, score: c.score, children: [], value: c.value});
        nodes[c.parent].children.push(id);
        frontier.push(id);
      }
      ++depth;
      emit(`深さ ${depth}：上位 ${take.length} 個をノードとして保存`, "候補を評価値の順に並べ（同点ならビームの順・手の順）、先頭 width 個だけを新しいノードにします。状態そのものは保存しません。",
        {depth, stored: nodes.length}, [treePanel("保存したノード（塗りがビーム）", show(cands.map((c, i) => (take.includes(i) ? null : {value: c.value, score: c.score, parent: c.parent, move: c.move, cls: "red"})).filter(Boolean))),
          table("並べ替えた候補", ["親の値", "手", "値", "評価値", ""], order.map(i => [nodes[cands[i].parent].value, signed(cands[i].move), cands[i].value, cands[i].score, take.includes(i) ? "保存" : "捨てる"]), {hot: range(take.length)})], depth - 1);
    }
    const best = frontier[0], moves = [];
    for (let q = best; q; q = nodes[q].parent) moves.push(nodes[q].move);
    moves.reverse();
    const bestValue = t.start + moves.reduce((a, b) => a + b, 0);
    const result = {best_state: bestValue, best_score: nodes[best].score, moves: list(moves.map(signed)), depth, evaluations, stored_nodes: nodes.length, termination};
    emit("結果", `${TERM[termination]}で終わりました。最良のノードから根へたどって手順 ${moves.length ? moves.map(signed).join(" ") : "（なし）"} を得て、それを apply して best_state（${bestValue}）を作り、また元に戻します。入力の状態は ${t.start} のままです。保存したノード ${nodes.length} 個。`,
      {best: bestValue}, [treePanel("保存したノード（塗りが最良）", show([], [best])), vars("結果", [["best_state", bestValue], ["best_score", nodes[best].score], ["手順", moves.length ? moves.map(signed).join(" ") : "なし"], ["apply・undo の回数（図で数えたもの）", applies]])]);
    return {steps, result, raw: `${bestValue} ${nodes[best].score}|${moves.join(" ")}|${depth} ${evaluations} ${nodes.length} ${termination}|${t.start}`};
  }

  // ================================ chokudai search ================================
  function chokudai(input) {
    const t = toyOf(input);
    const maxDepth = small(input.depth, 0, 6, "深さの上限"), per = small(input.expansions_per_depth, 0, 3, "深さごとの展開数");
    const maxExp = small(input.max_expansions, 0, 20, "展開の上限"), maxNodes = small(input.max_nodes, 0, 60, "評価の上限");
    const {steps, emit} = recorder();
    if (!per || !maxNodes) thrown("invalid_argument", "深さごとの展開数か評価の上限が 0 です（invalid chokudai budget）");
    const s0 = t.score(t.start);
    const queues = range(maxDepth).map(() => []), best = Array(maxDepth + 1).fill(null);
    best[0] = {value: t.start, score: s0};
    let deepest = 0, expansions = 0, evaluations = 1, queued = 0, serial = 1, termination = "expansion_limit";
    if (maxDepth) { queues[0].push({value: t.start, score: s0, serial: 0}); queued = 1; }
    const before = (a, b) => (a.score !== b.score ? better(a.score, b.score, t.goal) : a.serial < b.serial);
    const pop = q => { let k = 0; q.forEach((x, i) => { if (before(x, q[k])) k = i; }); return q.splice(k, 1)[0]; };
    const sorted = q => q.slice().sort((a, b) => (before(a, b) ? -1 : 1));
    const panels = (hotDepth = -1) => [strip("深さごとの最良の評価値（− はまだない）", best.map(x => (x ? x.score : "−")), {hot: hotDepth >= 0 ? [hotDepth] : [], labels: range(maxDepth + 1).map(d => `深さ ${d}`),
      states: best.map(x => (x ? "" : "outside"))}), table("深さごとの優先度付きキュー（良い順。値:評価値）", ["深さ", "キュー"], queues.map((q, d) => [d, q.length ? sorted(q).map(x => `${x.value}:${x.score}`).join(" ") : "空"]), {hot: hotDepth >= 0 && hotDepth < maxDepth ? [hotDepth] : []})];
    emit("初期状態", `${intro(t)} 深さごとに優先度付きキューを持ち、深さ 0 から順に各キューの良い状態を ${per} 個ずつ取り出して展開し、子を 1 つ深いキューへ入れます。これを 1 周として、展開の上限 ${maxExp} 回・評価の上限 ${maxNodes} 回まで周回します。`,
      {queued}, panels(0), -1);
    let done = false, round = 0;
    while (!done) {
      let progressed = false;
      ++round;
      for (let d = 0; d < maxDepth && !done; ++d) for (let k = 0; k < per && queues[d].length && !done; ++k) {
        if (expansions === maxExp) { done = true; break; }
        const parent = pop(queues[d]);
        --queued; ++expansions; progressed = true;
        const made = [];
        for (const m of t.moves) {
          if (evaluations === maxNodes) { termination = "node_limit"; done = true; break; }
          const v = parent.value + m, s = t.score(v);
          ++evaluations;
          const dd = d + 1, upd = !best[dd] || better(s, best[dd].score, t.goal);
          if (upd) best[dd] = {value: v, score: s};
          deepest = Math.max(deepest, dd);
          if (dd < maxDepth) { queues[dd].push({value: v, score: s, serial: serial++}); ++queued; }
          made.push(`${v}:${s}${upd ? "（最良を更新）" : ""}`);
        }
        emit(`${round} 周目・深さ ${d}：${parent.value}（${parent.score}）を展開`, `キューの最良（同点なら先に入れた方）を取り出し、子 ${made.length ? made.join("、") : "なし"} を深さ ${d + 1} の${d + 1 < maxDepth ? "キューへ入れます" : "最良と比べます（最深なのでキューには入れません）"}。${termination === "node_limit" ? `評価の回数が上限 ${maxNodes} に達したので、ここで止まります。` : ""}`,
          {expansions, evaluations, queued}, panels(d + 1), expansions - 1);
      }
      if (!done && !progressed) { termination = "exhausted"; done = true; }
    }
    const names = {expansion_limit: "展開の上限", node_limit: "評価の上限", exhausted: "どのキューも空"};
    const top = best[deepest];
    const result = {best_state: top.value, best_score: top.score, deepest, expansions, evaluations, queued, termination, reached_target: deepest === maxDepth ? "true" : "false"};
    emit("結果", `${names[termination]}で終わりました。いちばん深く届いた深さ ${deepest} の最良 ${top.value}（${top.score}）が best() です。深い層を浅い層より先に使い切る必要はなく、キューは周回をまたいで残ります。`, {deepest},
      panels(deepest));
    return {steps, result, raw: `${best.map(x => (x ? `${x.value}:${x.score}` : "-")).join(" ")}|${deepest} ${expansions} ${evaluations} ${queued} ${termination}`};
  }

  const MODELS = {beam_search: i => beam(i, false), beam_search_unique: i => beam(i, true), delta_beam_search: deltaBeam, chokudai_search: chokudai};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return MODELS[id](input || {});
  }};
  if (node) module.exports = api;
  else root.HSBeam = api;
})(typeof window !== "undefined" ? window : globalThis);
