/* ゲーム理論：Nim（nim.hpp）・Misère Nim（misere_nim.hpp）・Grundy 数（grundy.hpp）・DAG ゲーム（dag_game.hpp）・
 * 周期的な Grundy 数列（periodic_grundy.hpp）・閉路のあるゲーム（graph_game.hpp）の 6 件。C++ と同じ順に計算し、手順を記録する。
 *   GTImpartial.run(id, input) → {steps, result, raw}
 * raw は C++ の結果を 1 行に並べたもの（verify/visualizations/game_theory_model_test.js の C++ の出力と比べる）。
 * 石数は BigInt（uint64 の全域）。
 */
(function (root) {
  "use strict";
  const H = (typeof module !== "undefined" && module.exports) ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const {fail, thrown, recorder, table, vars, strip, grid} = H;
  const range = n => Array.from({length: n}, (_, i) => i);
  const U64 = (1n << 64n) - 1n;
  const list = xs => (xs.length ? xs.join(", ") : "なし");
  const yes = b => (b ? "true" : "false");

  // ---- 入力 ------------------------------------------------------------------------------------
  const INT = /^[-+]?\d+$/;
  const words = v => (Array.isArray(v) ? v.flatMap(words) : String(v === undefined ? "" : v).trim().split(/[\s,]+/).filter(Boolean));
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";
    if (!INT.test(s)) fail(`${name}は整数にしてください。`);
    const x = Number(s);
    if (x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function u64(s, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = BigInt(s.replace(/^\+/, ""));
    if (x < 0n || x > U64) fail(`${name}は 0〜2^64 − 1 の整数にしてください。`);
    return x;
  }
  // 山の石数。C++ の Int が符号付きなら負の山は invalid_argument
  function pilesOf(input) {
    const ws = words(input.piles);
    if (ws.length > 12) fail("山は 12 個までにしてください。");
    return ws.map((s, i) => {
      if (!INT.test(s)) fail(`山 ${i} の石数は整数にしてください（「${s}」）。`);
      const x = BigInt(s.replace(/^\+/, ""));
      if (x < 0n) thrown("invalid_argument", `山 ${i} の石数 ${x} が負です（Int が符号付きのとき。Nim pile size must be nonnegative）`);
      if (x > U64) fail(`山 ${i} の石数は 2^64 − 1 以下にしてください。`);
      return x;
    });
  }
  // 1 行に 1 局面の移動先（- は移動先なし）。範囲外の移動先は C++ の例外の名前で返す
  function movesOf(input, maxN, maxEdges, outOfRange) {
    const rows = Array.isArray(input.moves) ? input.moves.map(r => (Array.isArray(r) ? r : String(r).trim().split(/[\s,]+/))) : [];
    if (rows.length > maxN) fail(`局面は ${maxN} 個までにしてください。`);
    const moves = rows.map((r, u) => r.filter(s => s !== "" && s !== "-").map(s => {
      if (!INT.test(s)) fail(`局面 ${u} の移動先は整数にしてください（「${s}」）。`);
      const x = Number(s);
      if (!Number.isSafeInteger(x) || Math.abs(x) > 2147483647) fail(`局面 ${u} の移動先は int の範囲の整数にしてください。`);
      return x;
    }));
    if (moves.reduce((s, r) => s + r.length, 0) > maxEdges) fail(`移動（辺）は合わせて ${maxEdges} 本までにしてください。`);
    const n = moves.length;
    moves.forEach((r, u) => r.forEach(v => { if (v < 0 || v >= n) thrown("out_of_range", `局面 ${u} の移動先 ${v} が 0〜${n - 1} の外です（${outOfRange}）`); }));
    return moves;
  }

  // ---- 図の部品 --------------------------------------------------------------------------------
  const edgesOf = moves => moves.flatMap((r, u) => r.map(v => [u, v]));
  const edgeId = (moves, u, k) => moves.slice(0, u).reduce((s, r) => s + r.length, 0) + k;
  // 局面は円周に並べる（列に分けると、列を飛ばす辺が途中の頂点に重なる）
  function gamePanel(title, moves, {sub, classes, active = [], activeEdges = [], top} = {}) {
    return {title, graph: {n: moves.length, edges: edgesOf(moves), directed: true, sub, classes, active, activeEdges, top}};
  }
  const movesTable = (moves, extra = {}) => table("移動先（moves）", ["局面", "移動先", ...(extra.columns || [])],
    moves.map((r, u) => [u, r.length ? r.join(", ") : "なし（終局）", ...(extra.cells ? extra.cells(u) : [])]), {hot: extra.hot, place: "details"});
  // 石数のビット。16 ビット以下なら升目、長いときは 4 桁ごとに区切った 2 進の表
  function bitsPanel(title, piles, sum, hot, extraRows = []) {
    const rows = [...piles.map((x, i) => [`山 ${i}`, x]), ...extraRows, ["XOR", sum]];
    const width = Math.max(1, ...rows.map(([, x]) => x.toString(2).length));
    if (width <= 16) {
      return grid(title, rows.map(([, x]) => range(width).map(k => String((x >> BigInt(width - 1 - k)) & 1n))),
        {rowLabels: rows.map(([name, x]) => `${name}（${x}）`), colLabels: range(width).map(k => `2^${width - 1 - k}`), hot: hot.flatMap(r => range(width).map(c => [r, c]))});
    }
    const bin = x => x.toString(2).padStart(width, "0").replace(/(?=(\d{4})+$)/g, " ").trim();
    return table(title, ["", "石数", "2 進（4 桁ごと）"], rows.map(([name, x]) => [name, String(x), bin(x)]), {hot});
  }

  // ---- Nim（nim.hpp）-----------------------------------------------------------------------------
  // game_detail::nim_summary と normal_move
  function summary(piles) {
    let sum = 0n, ones = 0, large = 0, oneIndex = 0, largeIndex = 0;
    piles.forEach((x, i) => { sum ^= x; if (x === 1n) { ones++; oneIndex = i; } if (x > 1n) { large++; largeIndex = i; } });
    return {sum, ones, large, oneIndex, largeIndex};
  }
  function xorSteps(emit, piles) {
    let sum = 0n;
    piles.forEach((x, i) => {
      sum ^= x;
      emit(`山 ${i} を XOR（${x}）`, `XOR の各桁は、その桁が 1 の山の数の偶奇です。ここまでの XOR = ${sum}。`, {i, xor_sum: sum},
        [bitsPanel("山の石数（2 進）と、ここまでの XOR", piles.slice(0, i + 1), sum, [i])]);
    });
    return sum;
  }
  function normalMove(emit, piles, sum, title) {
    if (!sum) return null;
    for (let i = 0; i < piles.length; ++i) {
      const target = piles[i] ^ sum, ok = target < piles[i];
      emit(`山 ${i}：${piles[i]} XOR ${sum} = ${target}`, ok ? `${target} < ${piles[i]} なので、山 ${i} を ${target} 個に減らせば XOR が 0 になります。`
        : `${target} ≥ ${piles[i]} なので、この山からは XOR を 0 にできません（石を増やす手はない）。`, {i, target},
      [bitsPanel(title, piles, sum, [i], [[`山 ${i} ⊕ XOR`, target]])]);
      if (ok) return {pile: i, remaining: target, removed: piles[i] - target};
    }
    return null;
  }
  const moveText = m => (m ? `${m.pile} ${m.remaining} ${m.removed}` : "-");
  const moveLabel = m => (m ? `山 ${m.pile} を ${m.remaining} 個にする（${m.removed} 個取る）` : "なし（nullopt）");
  function nim(input) {
    const {steps, emit} = recorder();
    const piles = pilesOf(input);
    emit("入力", `${piles.length} 個の山。手番では 1 つの山から 1 個以上を取り、最後の石を取った側が勝ちです（通常ルール）。`, {piles: piles.length},
      [bitsPanel("山の石数（2 進）", piles, 0n, [])]);
    const sum = xorSteps(emit, piles);
    const move = normalMove(emit, piles, sum, "勝ち手の候補：山 ⊕ XOR が元の石数より小さい山");
    const winning = sum !== 0n;
    emit(winning ? "手番側の勝ち" : "手番側の負け", winning ? `XOR = ${sum} ≠ 0 なので、XOR を 0 にする手があります。相手はどう動いても XOR ≠ 0 に戻します。`
      : `XOR = 0 なので、どの手も XOR を 0 でなくします（空の局面も XOR = 0 で負け）。nim_winning_move は nullopt です。`,
    {nim_sum: sum, winning, move: moveLabel(move)}, [bitsPanel("最後の XOR", piles, sum, move ? [move.pile] : [])]);
    return {steps, result: {nim_sum: String(sum), nim_winning: yes(winning), nim_winning_move: moveLabel(move)}, raw: `${sum} ${winning ? 1 : 0} ${moveText(move)}`};
  }

  // ---- Misère Nim（misere_nim.hpp）---------------------------------------------------------------
  function misere(input) {
    const {steps, emit} = recorder();
    const piles = pilesOf(input);
    emit("入力", `${piles.length} 個の山。最後の石を取った側が負けです（misère）。合法手がない局面（石がない）は手番側の勝ちと決めています。`, {piles: piles.length},
      [bitsPanel("山の石数（2 進）", piles, 0n, [])]);
    const sum = xorSteps(emit, piles), s = summary(piles);
    const counts = vars("山の分類", [["石が 1 個の山（ones）", s.ones], ["石が 2 個以上の山（large）", s.large], ["XOR", String(sum)]]);
    let winning, move = null;
    if (!s.large) {
      winning = s.ones % 2 === 0;
      if (s.ones && !(s.ones % 2)) move = {pile: s.oneIndex, remaining: 0n, removed: 1n};
      emit("2 個以上の山がない", !s.ones ? "石がないので合法手はありません。決まりにより手番側の勝ち（true）、手は nullopt です。"
        : winning ? `1 個の山が ${s.ones} 個（偶数）。1 個取ると相手に奇数個が残り、最後の 1 個は相手が取ります。手は最後の 1 個の山（山 ${s.oneIndex}）から。`
          : `1 個の山が ${s.ones} 個（奇数）。どう取っても最後の 1 個は自分が取るので負けです。`, {ones: s.ones, large: 0, winning, move: moveLabel(move)}, [counts]);
    } else if (s.large === 1) {
      winning = true;
      const target = s.ones % 2 ? 0n : 1n, size = piles[s.largeIndex];
      move = {pile: s.largeIndex, remaining: target, removed: size - target};
      emit(`2 個以上の山が 1 つ（山 ${s.largeIndex}）`, `1 個の山が ${s.ones} 個なので、山 ${s.largeIndex} を ${target} 個にして、1 個の山を奇数個（${s.ones + Number(target)} 個）だけ相手に残します。`,
        {ones: s.ones, large: 1, winning, move: moveLabel(move)}, [counts, bitsPanel("山の石数", piles, sum, [s.largeIndex])]);
    } else {
      winning = sum !== 0n;
      emit("2 個以上の山が 2 つ以上", `この間は通常の Nim と同じく XOR を 0 にする手を選びます（XOR = ${sum}）。大きい山が 1 つになった時点で上の規則に切り替えます。`,
        {ones: s.ones, large: s.large, xor_sum: sum}, [counts]);
      move = normalMove(emit, piles, sum, "通常の Nim と同じ勝ち手の候補");
    }
    emit(winning ? "手番側の勝ち" : "手番側の負け", move ? `misere_nim_winning_move：${moveLabel(move)}。` : "misere_nim_winning_move は nullopt です。",
      {winning, move: moveLabel(move)}, [counts]);
    return {steps, result: {misere_nim_winning: yes(winning), misere_nim_winning_move: moveLabel(move)}, raw: `${winning ? 1 : 0} ${moveText(move)}`};
  }

  // ---- Grundy 数（grundy.hpp）-------------------------------------------------------------------
  // calculate_grundy の本体。trace が false なら手順を記録しない（DAG ゲームの準備に使う）
  function grundyCore(emit, moves, trace = true) {
    const n = moves.length, indegree = Array(n).fill(0);
    for (const r of moves) for (const to of r) indegree[to]++;
    const order = range(n).filter(v => !indegree[v]);
    const deg = indegree.slice();
    const sub = v => `入次数 ${deg[v]}`;
    if (trace) emit("入次数 0 の局面を順に並べる（Kahn 法）", `どこからも移動してこない局面 ${list(order)} から始め、取り出した局面の移動先の入次数を減らします。到達しない成分も全部調べます。`,
      {order: list(order)}, [gamePanel("ゲームのグラフ（辺は 1 手の移動）", moves, {sub: range(n).map(sub), active: order}), movesTable(moves)]);
    for (let head = 0; head < order.length; ++head) {
      const v = order[head], added = [];
      for (const to of moves[v]) if (--deg[to] === 0) { order.push(to); added.push(to); }
      if (trace) emit(`局面 ${v} を取り出す`, `移動先 ${list(moves[v])} の入次数を 1 ずつ減らし、0 になった ${list(added)} を後ろに足します。`, {head, order: list(order)},
        [gamePanel("ゲームのグラフ（辺は 1 手の移動）", moves, {sub: range(n).map(sub), active: [v], activeEdges: moves[v].map((_, k) => edgeId(moves, v, k)),
          classes: range(n).map(u => (order.indexOf(u) >= 0 && order.indexOf(u) <= head ? "changed" : ""))}), movesTable(moves)]);
    }
    if (order.length !== n) {
      const left = range(n).filter(v => !order.includes(v));
      thrown("invalid_argument", `局面 ${list(left)} が順に並ばず、閉路があります（game graph must be acyclic）`);
    }
    const values = Array(n).fill(null);
    for (const v of [...order].reverse()) {
      const seen = new Set(moves[v].map(to => values[to]));
      let value = 0;
      while (value < n && seen.has(value)) ++value;
      values[v] = value;
      if (trace) {
        const cand = range(Math.max(...moves[v].map(to => values[to] + 1), value + 1, 1));
        emit(`g(${v}) = mex{${moves[v].map(to => values[to]).join(", ")}} = ${value}`, moves[v].length ? `移動先 ${list(moves[v])} の Grundy 数はもう決まっています。そこに現れない最小の非負整数が g(${v}) です。`
          : `局面 ${v} は移動先がない（終局）ので g(${v}) = mex{} = 0 です。`, {v, grundy: value},
        [gamePanel("ゲームのグラフ（下の数は決まった Grundy 数）", moves, {sub: values.map(x => (x === null ? "?" : `g=${x}`)), active: [v],
          activeEdges: moves[v].map((_, k) => edgeId(moves, v, k)), classes: values.map((x, u) => (x !== null && u !== v ? "changed" : ""))}),
        strip(`mex の候補（印は移動先に現れる値）`, cand, {states: cand.map(x => (x === value ? "now" : seen.has(x) ? "mark" : "")), hot: [value]})]);
      }
    }
    return {values, order};
  }
  function grundy(input) {
    const {steps, emit} = recorder();
    const method = String(input.method || "calculate_grundy");
    if (method === "grundy_mex") {
      const ws = words(input.values);
      if (ws.length > 16) fail("値は 16 個までにしてください。");
      const values = ws.map((s, i) => {
        if (!INT.test(s) || Math.abs(Number(s)) > 2147483647) fail(`${i + 1} 番目の値は int の範囲の整数にしてください。`);
        return Number(s);
      });
      const seen = Array(values.length + 1).fill(false);
      emit("seen を値の個数 + 1 だけ用意する", `${values.length} 個の値の mex は ${values.length} 以下なので、${values.length + 1} より大きい値は印を付けずに読み飛ばします（大きな値でも確保は増えません）。`,
        {size: seen.length}, [strip("seen", seen.map(() => ""), {})]);
      values.forEach((x, i) => {
        if (x < 0) thrown("invalid_argument", `${i + 1} 番目の値 ${x} が負です（Grundy values must be nonnegative）`);
        const used = x < seen.length;
        if (used) seen[x] = true;
        emit(`値 ${x}`, used ? `seen[${x}] に印を付けます。` : `${x} ≥ ${seen.length} なので読み飛ばします。`, {i, x},
          [strip("seen（印は現れた値）", seen.map((b, k) => (b ? "✓" : "")), {labels: range(seen.length), hot: used ? [x] : []})]);
      });
      let answer = 0;
      while (seen[answer]) ++answer;
      emit(`mex = ${answer}`, `印のない最小の位置が mex です。`, {mex: answer}, [strip("seen（印は現れた値）", seen.map(b => (b ? "✓" : "")), {labels: range(seen.length), hot: [answer]})]);
      return {steps, result: {grundy_mex: answer}, raw: String(answer)};
    }
    if (method !== "calculate_grundy") fail("方法は calculate_grundy か grundy_mex にしてください。");
    const moves = movesOf(input, 10, 40, "game transition endpoint");
    const {values, order} = grundyCore(emit, moves);
    emit("Grundy 数が決まった", `values = [${values.join(", ")}]。g = 0 の局面が手番側の負け、それ以外が勝ちです。topological_order = [${order.join(", ")}]（移動は必ずこの順で前から後ろ）。`,
      {values: list(values)}, [gamePanel("Grundy 数（下の数）", moves, {sub: values.map(x => `g=${x}`), classes: values.map(x => (x ? "" : "changed"))}), movesTable(moves, {columns: ["Grundy 数"], cells: u => [values[u]]})]);
    return {steps, result: {values: `[${values.join(", ")}]`, topological_order: `[${order.join(", ")}]`}, raw: `${values.join(" ")}|${order.join(" ")}`};
  }

  // ---- DAG ゲーム（dag_game.hpp）----------------------------------------------------------------
  function dagGame(input) {
    const {steps, emit} = recorder();
    const moves = movesOf(input, 10, 40, "game transition endpoint"), n = moves.length;
    const ws = words(input.tokens);
    if (ws.length > 12) fail("駒は 12 個までにしてください。");
    const tokens = ws.map((s, i) => {
      if (!INT.test(s) || Math.abs(Number(s)) > 2147483647) fail(`${i + 1} 番目の駒の位置は int の範囲の整数にしてください。`);
      return Number(s);
    });
    const {values, order} = grundyCore(emit, moves, false);
    emit("DAGGame を作る（calculate_grundy）", `全局面の Grundy 数を前もって求めます：[${values.join(", ")}]。駒はそれぞれ独立なゲームで、1 手で 1 つの駒だけを動かします。`,
      {grundy: list(values)}, [gamePanel("Grundy 数（下の数）と駒（上の印）", moves, {sub: values.map(x => `g=${x}`), top: range(n).map(v => tokens.filter(t => t === v).map(() => "●").join(""))}),
        movesTable(moves, {columns: ["Grundy 数"], cells: u => [values[u]]})]);
    let sum = 0;
    tokens.forEach((v, i) => {
      if (v < 0 || v >= n) thrown("out_of_range", `駒 ${i} の位置 ${v} が 0〜${n - 1} の外です（DAG game vertex）`);
      sum ^= values[v];
      emit(`駒 ${i}（局面 ${v}、g = ${values[v]}）を XOR`, `独立な和の Grundy 数は各駒の Grundy 数の XOR です。同じ局面に駒が 2 つあれば打ち消し合います。nim_sum = ${sum}。`,
        {i, nim_sum: sum}, [gamePanel("Grundy 数（下の数）と駒（上の印）", moves, {sub: values.map(x => `g=${x}`), active: [v], top: range(n).map(u => tokens.filter(t => t === u).map(() => "●").join(""))})]);
    });
    let move = null;
    if (sum) {
      for (let i = 0; i < tokens.length; ++i) {
        const from = tokens[i], target = sum ^ values[from];
        if (target < values[from]) {
          const k = moves[from].findIndex(to => values[to] === target), to = moves[from][k];
          if (k < 0) throw new Error("inconsistent DAG Grundy table");
          move = {component: i, from, to};
          emit(`駒 ${i}：g = ${values[from]} → ${target}`, `${sum} XOR ${values[from]} = ${target} < ${values[from]}。mex の定義から、g(${from}) より小さい値 ${target} の移動先が必ずあり、最初に見つかるのは局面 ${to} です（move_to_grundy）。`,
            {component: i, from, to, target}, [gamePanel("勝ち手（太い辺）", moves, {sub: values.map(x => `g=${x}`), active: [from, to], activeEdges: [edgeId(moves, from, k)]})]);
          break;
        }
        emit(`駒 ${i}：${sum} XOR ${values[from]} = ${target} ≥ ${values[from]}`, "この駒を動かしても XOR を 0 にできません。", {component: i, target},
          [gamePanel("Grundy 数（下の数）", moves, {sub: values.map(x => `g=${x}`), active: [from]})]);
      }
    }
    const label = move ? `駒 ${move.component} を ${move.from} → ${move.to}` : "なし（nullopt）";
    emit(sum ? "手番側の勝ち" : "手番側の負け", sum ? `winning_move：${label}。動かした後の XOR は 0 です。` : "nim_sum = 0 なので、どの手も相手に XOR ≠ 0 を渡します。winning_move は nullopt です。",
      {nim_sum: sum, winning: sum !== 0}, [gamePanel("Grundy 数（下の数）", moves, {sub: values.map(x => `g=${x}`), active: move ? [move.from, move.to] : [],
        activeEdges: move ? [edgeId(moves, move.from, moves[move.from].indexOf(move.to))] : []})]);
    return {steps, result: {grundy: `[${values.join(", ")}]`, nim_sum: sum, winning: yes(sum !== 0), winning_move: label},
      raw: `${sum} ${sum ? 1 : 0} ${move ? `${move.component} ${move.from} ${move.to}` : "-"}`};
  }

  // ---- 周期的な Grundy 数列（periodic_grundy.hpp）--------------------------------------------------
  function zArray(s) {
    const n = s.length, z = Array(n).fill(0);
    if (!n) return z;
    z[0] = n;
    for (let i = 1, left = 0, right = 0; i < n; ++i) {
      if (i < right) z[i] = Math.min(right - i, z[i - left]);
      while (z[i] < n - i && s[z[i]] === s[i + z[i]]) ++z[i];
      if (i + z[i] > right) { left = i; right = i + z[i]; }
    }
    return z;
  }
  const periodText = p => (p ? `{preperiod: ${p.preperiod}, period: ${p.period}}` : "nullopt");
  function periodic(input) {
    const {steps, emit} = recorder();
    const method = String(input.method || "subtraction_grundy");
    const valuesStrip = (title, values, period, hot = []) => strip(title, values, {hot,
      states: values.map((_, i) => (period && i >= period.preperiod ? ((i - period.preperiod) % period.period === 0 ? "mark" : "") : "outside"))});
    if (method === "detect_grundy_period") {
      const ws = words(input.values);
      if (ws.length > 48) fail("値は 48 個までにしてください。");
      const minRep = small(input.min_repetitions, 0, 48, "min_repetitions");
      const maxText = String(input.max_period === undefined ? "" : input.max_period).trim();
      const maxPeriod = maxText === "" ? Infinity : Number(u64(maxText, "max_period"));
      if (minRep < 2) thrown("invalid_argument", "min_repetitions が 2 未満です（period detection requires at least two repetitions）");
      const values = ws.map((s, i) => {
        if (!INT.test(s) || Math.abs(Number(s)) > 2147483647) fail(`${i + 1} 番目の値は int の範囲の整数にしてください。`);
        return Number(s);
      });
      values.forEach((x, i) => { if (x < 0) thrown("invalid_argument", `${i + 1} 番目の値 ${x} が負です（Grundy values must be nonnegative）`); });
      const n = values.length, z = zArray([...values].reverse());
      emit("列を逆にして Z 配列を作る", `逆順の列の z[p] は「末尾から p ずらしても一致する長さ」です。末尾の p + z[p] 個が周期 p の繰り返しになります（観測した範囲だけの候補で、この先も周期的という証明ではありません）。`,
        {n, min_repetitions: minRep}, [strip("観測した列", values, {}), strip("z[p]（逆順の列）", z, {labels: range(n)})]);
      let result = null;
      const top = Math.min(maxPeriod, Math.floor(n / minRep));
      for (let p = 1; p <= top; ++p) {
        const start = n - p - z[p], reps = Math.floor((n - start) / p), better = reps >= minRep && (!result || start < result.preperiod);
        if (better) result = {preperiod: start, period: p};
        emit(`周期 p = ${p}：始まり ${start}、${reps} 回`, better ? `${minRep} 回以上繰り返し、始まりが今までで最も早いので候補にします。` : reps < minRep ? `繰り返しが ${minRep} 回に足りません。` : `始まり ${start} は候補 ${result.preperiod} より早くありません。`,
          {p, start, repetitions: reps, best: periodText(result)}, [valuesStrip("観測した列（印は周期の頭）", values, better ? result : {preperiod: start, period: p}, range(n).filter(i => i >= start))]);
      }
      emit(result ? `preperiod ${result.preperiod}、period ${result.period}` : "nullopt", result ? "始まりが最も早い候補（同じなら短い周期）を返します。" : "どの周期も条件を満たさないので nullopt です。",
        {result: periodText(result)}, [valuesStrip("観測した列（印は周期の頭）", values, result)]);
      return {steps, result: {detect_grundy_period: periodText(result)}, raw: result ? `${result.preperiod} ${result.period}` : "-"};
    }
    if (method !== "subtraction_grundy") fail("方法は subtraction_grundy か detect_grundy_period にしてください。");
    const maxTerms = small(input.max_terms, 0, 200, "max_terms");
    const ws = words(input.moves);
    if (ws.length > 8) fail("引き算の手は 8 個までにしてください。");
    let moves = ws.map((s, i) => {
      if (!INT.test(s) || Math.abs(Number(s)) > 2147483647) fail(`${i + 1} 番目の手は int の範囲の整数にしてください。`);
      return Number(s);
    });
    const index = u64(input.index, "index");
    if (!maxTerms) thrown("invalid_argument", "max_terms が 0 です（at least g(0) must be computed）");
    moves.forEach(m => { if (m <= 0) thrown("invalid_argument", `手 ${m} が正ではありません（subtraction moves must be positive）`); });
    moves = [...new Set(moves)].sort((a, b) => a - b);
    const values = Array(maxTerms).fill(0);
    emit("g(0) = 0", `手は ${list(moves)}（重複を除いて昇順）。石が n 個の局面から、手 m ≤ n の数だけ取れます。0 個の局面は終局です。`, {moves: list(moves), max_terms: maxTerms},
      [strip("g(n)", values.slice(0, 1), {hot: [0]})]);
    for (let n = 1; n < maxTerms; ++n) {
      const reach = moves.filter(m => m <= n).map(m => values[n - m]), seen = new Set(reach);
      let value = 0;
      while (seen.has(value)) ++value;
      values[n] = value;
      emit(`g(${n}) = mex{${reach.join(", ")}} = ${value}`, `n − m（m ∈ {${moves.filter(m => m <= n).join(", ")}}）の値の mex です。`, {n, grundy: value},
        [strip("g(n)", values.slice(0, n + 1), {hot: [n, ...moves.filter(m => m <= n).map(m => n - m)]})]);
    }
    let period = null;
    if (!moves.length) {
      period = {preperiod: 0, period: 1};
      emit("手がない", "どの局面も終局なので全部 0 です。周期 {0, 1} を返します。", {period: periodText(period)}, [valuesStrip("g(n)（印は周期の頭）", values, period)]);
    } else {
      const window = moves[moves.length - 1], z = zArray([...values].reverse()), found = [];
      for (let p = 1; p < maxTerms; ++p) if (z[p] >= window) {
        const start = maxTerms - p - z[p];
        found.push([p, z[p], start]);
        if (!period || start < period.preperiod) period = {preperiod: start, period: p};
      }
      emit(period ? `周期を証明：preperiod ${period.preperiod}、period ${period.period}` : "周期は証明できない", `g(n) は直前の ${window} 個（最大の手）だけで決まります。同じ ${window} 個の並びが p ずれて現れれば、その先はずっと周期 p です。`
        + (period ? "始まりが最も早いもの（同じなら短い周期）を選びます。" : `末尾から ${window} 個以上一致する p がないので period = nullopt（max_terms を増やすと見つかることがあります）。`),
      {window, period: periodText(period)}, [valuesStrip("g(n)（印は周期の頭）", values, period),
        table("z[p] ≥ 最大の手 になる p", ["p", "z[p]", "始まり"], found.slice(0, 16), {empty: "ありません。"})]);
    }
    let value, valueText;
    if (index < BigInt(maxTerms)) { value = values[Number(index)]; valueText = String(value); }
    else if (period) { value = values[period.preperiod + Number((index - BigInt(period.preperiod)) % BigInt(period.period))]; valueText = String(value); }
    else valueText = "EXC out_of_range";
    emit(`value(${index})`, value !== undefined ? `g(${index}) = ${value}。${index < BigInt(maxTerms) ? "計算した範囲の中です。" : `preperiod + (index − preperiod) mod period の位置の値です。`}`
      : "計算した範囲の外で、周期も証明できていないので out_of_range を投げます（Grundy index exceeds observed values and no period was certified）。",
    {index, value: value !== undefined ? value : "out_of_range"}, [valuesStrip("g(n)（印は周期の頭）", values, period)]);
    return {steps, result: {values: values.length > 40 ? `[${values.slice(0, 40).join(", ")}, …]（${values.length} 個）` : `[${values.join(", ")}]`, period: periodText(period),
      value: value !== undefined ? value : "out_of_range を投げます"}, raw: `${values.join(" ")}|${period ? `${period.preperiod} ${period.period}` : "-"}|${valueText}`};
  }

  // ---- 閉路のあるゲーム（graph_game.hpp）---------------------------------------------------------
  function graphGame(input) {
    const {steps, emit} = recorder();
    const moves = movesOf(input, 10, 40, "graph-game transition"), n = moves.length;
    const status = Array(n).fill("draw"), move = Array(n).fill(-1), rem = Array(n).fill(-1), largest = Array(n).fill(0), remaining = moves.map(r => r.length);
    const reverse = range(n).map(() => []);
    moves.forEach((r, u) => r.forEach(v => reverse[v].push(u)));
    const queue = range(n).filter(u => !moves[u].length);
    queue.forEach(u => { status[u] = "lose"; rem[u] = 0; });
    const NAME = {lose: "負", win: "勝", draw: "引"};
    const sub = () => range(n).map(v => (status[v] === "draw" ? "?" : `${NAME[status[v]]}${rem[v]}`));
    const panel = (title, extra = {}) => gamePanel(title, moves, {sub: sub(), classes: status.map(s => (s === "lose" ? "root" : "")), ...extra});
    const detail = () => table("局面ごとの状態", ["局面", "status", "remoteness", "move", "残りの移動先"], range(n).map(v => [v, status[v], rem[v], move[v], status[v] === "draw" ? remaining[v] : "—"]), {place: "details"});
    emit("終局を負けとして待ち行列に入れる", `移動先がない局面 ${list(queue)} は手番側の負け（remoteness 0）です。ここから逆向きに、勝ち負けが決まる局面を広げます（retrograde 解析）。`,
      {queue: list(queue)}, [panel("ゲームのグラフ（下は 勝/負 と remoteness、? は未定）", {active: queue}), detail()]);
    for (let head = 0; head < queue.length; ++head) {
      const v = queue[head], changes = [];
      for (const u of reverse[v]) if (status[u] === "draw") {
        if (status[v] === "lose") { status[u] = "win"; move[u] = v; rem[u] = rem[v] + 1; queue.push(u); changes.push(`${u} は勝ち（${v} へ動く）`); }
        else {
          largest[u] = Math.max(largest[u], rem[v]);
          if (!--remaining[u]) { status[u] = "lose"; rem[u] = largest[u] + 1; queue.push(u); changes.push(`${u} は負け（どこへ動いても相手の勝ち）`); }
          else changes.push(`${u} の残り ${remaining[u]}`);
        }
      }
      const inEdges = moves.flatMap((r, u) => r.map((to, k) => (to === v ? edgeId(moves, u, k) : -1))).filter(id => id >= 0);
      emit(`局面 ${v}（${status[v] === "lose" ? "負け" : "勝ち"}）から逆にたどる`, status[v] === "lose" ? `負けの局面へ動ける未定の局面は勝ちです（remoteness = ${rem[v]} + 1）。${changes.length ? changes.join("、") + "。" : "未定の前の局面はありません。"}`
        : `勝ちの局面へ動く手は悪手です。未定の局面の残りの移動先を 1 減らし、0 になれば負け（remoteness は移動先の最大 + 1）。${changes.length ? changes.join("、") + "。" : "未定の前の局面はありません。"}`,
      {v, queue: list(queue.slice(head + 1))}, [panel("ゲームのグラフ（下は 勝/負 と remoteness、? は未定）", {active: [v], activeEdges: inEdges}), detail()]);
    }
    const draws = range(n).filter(u => status[u] === "draw");
    for (const u of draws) { const v = moves[u].find(to => status[to] === "draw"); if (v !== undefined) move[u] = v; }
    emit(draws.length ? `残った局面 ${list(draws)} は引き分け` : "全局面の勝ち負けが決まった", draws.length ? "負けへ動けず、勝ちの局面だけに囲まれてもいないので、双方が最善なら永遠に続きます（draw、remoteness = −1）。move は引き分けを保つ最初の移動先です。"
      : "勝ちの局面の move は負けの局面への手、負けの局面の move は −1 です。", {draws: list(draws)},
    [panel("結果（下は 勝/負 と remoteness、? は引き分け）", {active: draws}), detail()]);
    const letter = {lose: "L", win: "W", draw: "D"};
    return {steps, result: {status: `[${status.join(", ")}]`, move: `[${move.join(", ")}]`, remoteness: `[${rem.join(", ")}]`},
      raw: `${status.map(s => letter[s]).join("")}|${move.join(" ")}|${rem.join(" ")}`};
  }

  const RUN = {nim, misere_nim: misere, grundy, dag_game: dagGame, periodic_grundy: periodic, graph_game: graphGame};
  const api = {run: (id, input) => (RUN[id] ? RUN[id](input) : fail(`未知のモード ${id}`)), modes: Object.keys(RUN), zArray};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.GTImpartial = api;
})(typeof window !== "undefined" ? window : globalThis);
