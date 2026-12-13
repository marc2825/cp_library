/* 基本ユーティリティ：区間・列・データ構造の 10 件。区間の集合（RangeSet）・区間の併合と分割・循環列・Fractional Cascading・
 * 平方分割・順列木（Permutation Tree）・過去を編集できる操作列（RetroactiveOperations）・巻き戻せる配列・動的 MEX・基数ソート。
 * 操作の列を 1 つずつ C++ と同じ手順で実行し、出力（問い合わせの答えと例外）を記録する。
 *   BUStructure.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.BUCommon;
  const {H, int, ints, pairs, text, raise, attempt, guard, readOps, opText} = C;
  const {fail, recorder, table, vars, strip, range} = H;
  const I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  const s = x => String(x);
  const min = (a, b) => (a < b ? a : b), max = (a, b) => (a < b ? b : a);
  const cmp = (a, b) => (a < b ? -1 : a > b ? 1 : 0);
  // 数直線に半開区間を並べる図（rows = [{l, r, y, state, label}]）
  const N = x => Number(x);
  const lineFigure = (title, rows, pts = []) => ({title, geo: {free: true, segments: rows.map(q => ({x1: N(q.l), y1: q.y, x2: N(q.r), y2: q.y, state: q.state || "", label: q.label})),
    points: rows.flatMap(q => [{x: N(q.l), y: q.y, state: q.state || "muted"}]).concat(pts), empty: "区間がありません。"}});

  // ================================ range_set ================================
  function rangeSet(inp) {
    const ops = readOps(inp, {insert: 2, erase: 2, contains: 1, covers: 2, containing: 1, clear: 0}, 20, I64_MIN, I64_MAX);
    const {steps, emit} = recorder(), out = [];
    let m = []; // 昇順の [l, r)
    const fig = (hot = [], pts = []) => [lineFigure("区間の集合（半開区間 [l, r)）", m.map(([l, r], i) => ({l, r, y: 0, state: hot.includes(i) ? "now" : "", label: `[${l}, ${r})`})), pts),
      table("intervals()", ["l", "r"], m.map(([l, r]) => [s(l), s(r)]), {hot, empty: "空"})];
    const containing = x => { for (const [l, r] of m) if (l <= x && x < r) return [l, r]; return null; };
    emit("RangeSet<long long>", "std::map に [l, r) を左端の順に持ちます。重なる区間も、接する区間（[1, 3) と [3, 5)）もまとめるので、どの 2 つの区間も離れています。座標に ±1 や番兵を使わないので、整数の端でも使えます。", {}, fig());
    for (const op of ops) {
      const [name, a, b] = op;
      if ((name === "insert" || name === "erase" || name === "covers") && b < a) fail(`${opText(op)}：l ≤ r にしてください（C++ では debug assert です）。`);
      if (name === "insert") {
        if (a < b) {
          const absorbed = m.filter(([l, r]) => !(r < a) && !(b < l));
          let L = a, R = b;
          for (const [l, r] of absorbed) { if (l < L) L = l; if (R < r) R = r; }
          m = m.filter(q => !absorbed.includes(q)).concat([[L, R]]).sort((x, y) => cmp(x[0], y[0]));
          emit(opText(op), `[${a}, ${b}) と重なるか接する区間 ${absorbed.length ? absorbed.map(([l, r]) => `[${l}, ${r})`).join("・") : "（なし）"} を取り除き、まとめた [${L}, ${R}) を入れます（lower_bound で探し、1 つ前も接していれば含めます）。`,
            {}, fig([m.findIndex(q => q[0] === L)]));
        } else emit(opText(op), "空の区間なので何もしません。", {}, fig());
      } else if (name === "erase") {
        if (a < b) {
          const next = [];
          for (const [l, r] of m) {
            if (r <= a || b <= l) { next.push([l, r]); continue; }
            if (l < a) next.push([l, a]);
            if (b < r) next.push([b, r]);
          }
          m = next;
          emit(opText(op), `[${a}, ${b}) と重なる部分を削り、はみ出した左右の部分 [l, ${a}) と [${b}, r) だけを残します。`, {}, fig());
        } else emit(opText(op), "空の区間なので何もしません。", {}, fig());
      } else if (name === "contains" || name === "containing") {
        const c = containing(a);
        const ans = name === "contains" ? (c ? "1" : "0") : c ? `[${c[0]},${c[1]})` : "nullopt";
        out.push(ans);
        emit(opText(op), `upper_bound(${a}) の 1 つ前の区間を見て、${a} を含むか調べます：${c ? `[${c[0]}, ${c[1]}) に含まれます` : "含む区間はありません"}。答えは ${ans}。`, {}, fig(c ? [m.findIndex(q => q[0] === c[0])] : [], [{x: N(a), y: 0, state: "now", label: s(a)}]));
      } else if (name === "covers") {
        const c = a < b ? containing(a) : null, ans = !(a < b) ? "1" : c && !(c[1] < b) ? "1" : "0";
        out.push(ans);
        emit(opText(op), !(a < b) ? "空の区間はいつも覆われています（1）。" : `${a} を含む区間 ${c ? `[${c[0]}, ${c[1]})` : "（なし）"} が ${b} まで届くかを見ます。答えは ${ans}。`, {}, fig(c ? [m.findIndex(q => q[0] === c[0])] : []));
      } else {
        m = [];
        emit("clear()", "すべての区間を消します。", {}, fig());
      }
    }
    emit("結果", `interval_count() = ${m.length}、intervals() = ${m.map(([l, r]) => `[${l}, ${r})`).join(" ") || "（空）"}。${out.length ? `問い合わせの答え：${out.join(" ")}。` : ""}`, {}, fig());
    return {steps, result: {intervals: m.map(([l, r]) => `[${l}, ${r})`).join(" ") || "（空）", interval_count: s(m.length), answers: out.join(" ") || "（なし）"},
      raw: `${m.length} ${m.map(([l, r]) => `${l}:${r}`).join(",") || "-"} ${out.join(" ")}`};
  }

  // ================================ interval_operations ================================
  function intervalOperations(inp) {
    const iv = pairs(inp, "intervals", 2, {max: 12, lo: I64_MIN, hi: I64_MAX, name: "区間（l r の組）"});
    const sl = int(inp, "split_l", I64_MIN, I64_MAX, "分割する区間の l"), sr = int(inp, "split_r", I64_MIN, I64_MAX, "分割する区間の r");
    const cuts = ints(inp, "cuts", {min: 0, max: 12, lo: I64_MIN, hi: I64_MAX, name: "分割点"});
    for (const [l, r] of iv) if (r < l) fail(`区間 [${l}, ${r}) は l ≤ r にしてください（C++ では debug assert です）。`);
    if (sr < sl) fail("分割する区間は l ≤ r にしてください（C++ では debug assert です）。");
    const {steps, emit} = recorder();
    const sorted = [...iv].sort((x, y) => cmp(x[0], y[0]) || cmp(x[1], y[1])), merged = [];
    const fig = (hot = -1, extra = []) => [lineFigure("入力の区間（上）とまとめた区間（下）", [
      ...sorted.map(([l, r], i) => ({l, r, y: sorted.length - i, state: i === hot ? "now" : "muted", label: `[${l}, ${r})`})),
      ...merged.map(([l, r]) => ({l, r, y: 0, state: "changed", label: `[${l}, ${r})`})), ...extra])];
    emit("merge_intervals：並べる", `区間を (l, r) の順に並べ替えます：${sorted.map(([l, r]) => `[${l}, ${r})`).join(" ") || "（なし）"}。`, {}, fig());
    sorted.forEach(([l, r], i) => {
      let what;
      if (!(l < r)) what = "空の区間なので捨てます。";
      else if (!merged.length || merged[merged.length - 1][1] < l) { merged.push([l, r]); what = "前の区間と離れているので、新しい区間として加えます。"; }
      else if (merged[merged.length - 1][1] < r) { what = `前の区間 [${merged[merged.length - 1][0]}, ${merged[merged.length - 1][1]}) と重なるか接する（r ≥ l）ので、右端を ${r} に伸ばします。`; merged[merged.length - 1][1] = r; }
      else what = "前の区間に含まれるので、何もしません。";
      emit(`[${l}, ${r})`, what, {}, fig(i));
    });
    const cs = [...cuts].sort(cmp), parts = [];
    let L = sl;
    const used = [];
    for (const x of cs) if (L < x && x < sr) { parts.push([L, x]); used.push(x); L = x; }
    if (L < sr) parts.push([L, sr]);
    emit(`split_interval(${sl}, ${sr}, {${cuts.join(", ")}})`, `分割点を並べ、区間の内側（l < x < r）にあって前の点より右のものだけを使います（使った点：${used.join(", ") || "なし"}。端点・区間の外・重複は無視）。結果：${parts.map(([a, b]) => `${a}:${b}`).join(" ") || "（空）"}。`,
      {}, [lineFigure("分割した区間", parts.map(([a, b], i) => ({l: a, r: b, y: 0, state: i % 2 ? "changed" : "now", label: `[${a}, ${b})`})), cs.map(x => ({x: N(x), y: 0.4, state: used.includes(x) ? "now" : "muted", label: `cut ${x}`})))]);
    return {steps, result: {merged: merged.map(([l, r]) => `[${l}, ${r})`).join(" ") || "（空）", split: parts.map(([a, b]) => `${a}:${b}`).join(" ") || "（空）"},
      raw: `${merged.map(([l, r]) => `${l}:${r}`).join(",") || "-"} ${parts.map(([a, b]) => `${a}:${b}`).join(",") || "-"}`};
  }

  // ================================ cyclic_sequence ================================
  function cyclicSequence(inp) {
    const a = ints(inp, "a", {min: 0, max: 16, lo: I64_MIN, hi: I64_MAX, name: "a"});
    const shift = int(inp, "shift", I64_MIN, I64_MAX, "shift"), start = int(inp, "start", I64_MIN, I64_MAX, "start"), count = Number(int(inp, "count", -5n, 40n, "count"));
    if (count < 0 || (count > 0 && !a.length)) fail("cyclic_slice は count ≥ 0、count > 0 なら列が空でないことが必要です（C++ では debug assert です）。");
    const {steps, emit} = recorder(), n = BigInt(a.length);
    const ci = (i, m) => { const r = i % m; return r < 0n ? r + m : r; };
    emit("入力", `a = (${a.join(" ")})。cyclic_index(i, n) は i を n で割った余りを 0〜n − 1 に直したもの（C++ の % は 0 の方へ切り捨てるので、負なら n を足す）。`, {}, [strip("a", a.map(s), {empty: "空の列"})]);
    let b = [...a];
    if (a.length) {
      const k = Number(ci(shift, n));
      b = a.slice(k).concat(a.slice(0, k));
      emit(`rotate_left(a, ${shift})`, `k = cyclic_index(${shift}, ${n}) = ${k}。std::rotate で a[${k}] を先頭にします（左に ${k} 回し。負の shift は右回しになります）。`, {}, [strip("回す前", a.map(s), {hot: [k]}), strip("回した後", b.map(s), {hot: [0]})]);
    } else emit(`rotate_left(a, ${shift})`, "空の列なので何もしません。", {}, [strip("a", [], {empty: "空の列です。"})]);
    const sl = [];
    if (count > 0) {
      let p = Number(ci(start, n));
      const p0 = p, hits = [];
      for (let i = 0; i < count; ++i) { sl.push(b[p]); hits.push(p); if (++p === b.length) p = 0; }
      emit(`cyclic_slice(a, ${start}, ${count})`, `p = cyclic_index(${start}, ${n}) = ${p0} から ${count} 個、末尾の次は先頭に戻って読みます：${sl.join(" ")}。`, {}, [strip("a（回した後）", b.map(s), {hot: [...new Set(hits)]}), strip("切り出した列", sl.map(s))]);
    } else emit(`cyclic_slice(a, ${start}, 0)`, "count = 0 なので空の列を返します。", {}, [strip("a（回した後）", b.map(s), {empty: "空の列です。"}), strip("切り出した列", [], {empty: "count = 0 なので空です。"})]);
    return {steps, result: {rotated: b.join(" ") || "（空）", slice: sl.join(" ") || "（空）"}, raw: `${b.join(",") || "-"} ${sl.join(",") || "-"}`};
  }

  // ================================ fractional_cascading ================================
  function fractionalCascading(inp) {
    const t = String(inp.lists === undefined ? "" : inp.lists);
    const parts = t.trim() ? t.split(/[;\n]/).map(x => x.trim()) : [];
    if (parts.length > 6) fail("列は 6 本までにしてください（; で区切ります）。");
    const lists = parts.map((x, i) => ints({v: x}, "v", {min: 0, max: 12, lo: I64_MIN, hi: I64_MAX, name: `${i + 1} 本目の列`}));
    lists.forEach((l, i) => { for (let j = 1; j < l.length; ++j) if (l[j] < l[j - 1]) fail(`${i + 1} 本目の列は昇順にしてください（C++ では debug assert です）。`); });
    const xs = ints(inp, "queries", {min: 0, max: 6, lo: I64_MIN, hi: I64_MAX, name: "lower_bounds の x"});
    const {steps, emit} = recorder(), k = lists.length, cat = range(0, k).map(() => null);
    const catTable = (i, hot = []) => table(`カタログ ${i}`, ["値", "元の列での位置 original", "次のカタログでの位置 next"],
      cat[i].values.map((v, j) => [`${v}${cat[i].sampled[j] ? "（次から）" : ""}`, s(cat[i].original[j]), s(cat[i].next[j])]).concat([["（末尾）", s(cat[i].original[cat[i].values.length]), s(cat[i].next[cat[i].values.length])]]), {hot});
    emit("FractionalCascading(lists)", `${k} 本の昇順の列を後ろから順に「カタログ」にします。カタログ i は、元の列 i と、カタログ i + 1 から 1 つおき（奇数番目）に取り出した値を併合したものです。各値に「元の列 i での lower_bound の位置」と「カタログ i + 1 での位置」を持たせると、最初の列だけ二分探索すれば残りはポインタをたどるだけで済みます。`,
      {}, [table("入力の列", ["列", "値"], lists.map((l, i) => [s(i), l.join(" ") || "（空）"]))]);
    for (let i = k - 1; i >= 0; --i) {
      const sample = [];
      if (i + 1 < k) for (let j = 1; j < cat[i + 1].values.length; j += 2) sample.push(cat[i + 1].values[j]);
      const values = [], sampled = [];
      let x = 0, y = 0;
      while (x < lists[i].length || y < sample.length) {
        if (y < sample.length && (x === lists[i].length || sample[y] < lists[i][x])) { values.push(sample[y++]); sampled.push(true); } else { values.push(lists[i][x++]); sampled.push(false); }
      }
      const original = [], next = [];
      let p = 0, q = 0;
      for (const v of values) {
        while (p < lists[i].length && lists[i][p] < v) ++p;
        original.push(p);
        if (i + 1 < k) while (q < cat[i + 1].values.length && cat[i + 1].values[q] < v) ++q;
        next.push(q);
      }
      original.push(lists[i].length);
      next.push(i + 1 < k ? cat[i + 1].values.length : 0);
      cat[i] = {values, sampled, original, next};
      emit(`カタログ ${i}`, `元の列 (${lists[i].join(" ") || "空"}) と、${i + 1 < k ? `カタログ ${i + 1} の奇数番目 (${sample.join(" ") || "なし"})` : "（最後の列なので取り出す値なし）"} を std::merge で併合します（同じ値は元の列が先）。`, {}, [catTable(i)]);
    }
    const answers = [];
    for (const x of xs) {
      const res = [];
      if (k) {
        let p = cat[0].values.findIndex(v => !(v < x));
        if (p < 0) p = cat[0].values.length;
        const rows = [];
        for (let i = 0; i < k; ++i) {
          res.push(cat[i].original[p]);
          let note = `元の列 ${i} での位置 ${cat[i].original[p]}`;
          if (i + 1 < k) {
            let np = cat[i].next[p];
            const fix = np > 0 && !(cat[i + 1].values[np - 1] < x);
            if (fix) --np;
            note += `、next = ${cat[i].next[p]}${fix ? `（1 つ前も ${x} 以上なので 1 戻して ${np}）` : ""}`;
            rows.push([s(i), s(p), note]);
            p = np;
          } else rows.push([s(i), s(p), note]);
        }
        emit(`lower_bounds(${x})`, `カタログ 0 だけを二分探索し（位置 ${rows[0][1]}）、以後は next をたどります。取り出した値は 1 つおきなので、たどった先で直すのは高々 1 つ戻すだけです。答え：(${res.join(", ")})。`, {},
          [table("たどった位置", ["カタログ", "位置", "読んだ値"], rows)]);
      } else emit(`lower_bounds(${x})`, "列がないので空の結果です。", {}, [strip("列", [], {empty: "列がありません。"})]);
      answers.push(res);
    }
    return {steps, result: {lower_bounds: answers.map((r, i) => `x = ${xs[i]}：(${r.join(", ")})`).join("　") || "（問い合わせなし）"}, raw: answers.map(r => r.join(",") || "-").join(" ")};
  }

  // ================================ sqrt_decomposition ================================
  const SQRT_OPS = {sum: ["a + b", 0n, (a, b) => a + b], min: ["min(a, b)", I64_MAX, min], max: ["max(a, b)", I64_MIN, max], gcd: ["gcd(a, b)", 0n, (a, b) => H.gcd(a, b)]};
  function sqrtDecomposition(inp) {
    const op = SQRT_OPS[inp.op];
    if (!op) fail("演算を選んでください。");
    const a = ints(inp, "a", {min: 0, max: 40, lo: -(10n ** 12n), hi: 10n ** 12n, name: "a"});
    const ops = readOps(inp, {set: 2, prod: 2, get: 1}, 16, -(10n ** 12n), 10n ** 12n);
    const [opName, e, f] = op, n = a.length, w = Math.max(1, Math.floor(Math.sqrt(n))), nb = Math.ceil(n / w);
    const {steps, emit} = recorder(), out = [], vals = [...a], blocks = range(0, nb).map(() => e);
    const rebuild = b => { let x = e; for (let i = b * w; i < Math.min(n, (b + 1) * w); ++i) x = f(x, vals[i]); blocks[b] = x; };
    for (let b = 0; b < nb; ++b) rebuild(b);
    const showE = v => (v === I64_MAX ? "e = 2^63 − 1" : v === I64_MIN ? "e = −2^63" : s(v));
    const fig = (hotV = [], hotB = []) => [{...strip(`値（幅 ${w} のブロックごとに色を変える）`, vals.map(s), {hot: hotV, states: vals.map((_, i) => (Math.floor(i / w) % 2 ? "outside" : "")), empty: "空の列"}), cols: Math.min(Math.max(n, 1), 20)},
      strip("ブロックごとの積", blocks.map(showE), {hot: hotB, empty: "ブロックなし"})];
    emit("SqrtDecomposition(a)", `演算 ${opName}（単位元 ${showE(e)}）。幅 w = max(1, ⌊√${n}⌋) = ${w} のブロック ${nb} 個に分け、各ブロックの積を持ちます。`, {width: w}, fig());
    for (const o of ops) {
      const [name, x, y] = o;
      if (name === "set") {
        if (x < 0n || x >= BigInt(n)) fail(`${opText(o)}：位置は 0〜n − 1 にしてください（C++ では debug assert です）。`);
        vals[Number(x)] = y;
        rebuild(Math.floor(Number(x) / w));
        emit(opText(o), `値を書き換え、そのブロック ${Math.floor(Number(x) / w)} の積だけを作り直します（O(√n)）。`, {}, fig([Number(x)], [Math.floor(Number(x) / w)]));
      } else if (name === "get") {
        if (x < 0n || x >= BigInt(n)) fail(`${opText(o)}：位置は 0〜n − 1 にしてください（C++ では debug assert です）。`);
        out.push(s(vals[Number(x)]));
        emit(opText(o), `値 ${vals[Number(x)]} をそのまま返します。`, {}, fig([Number(x)]));
      } else {
        let l = Number(x), r = Number(y);
        if (!(0 <= l && l <= r && r <= n)) fail(`${opText(o)}：0 ≤ l ≤ r ≤ n にしてください（C++ では debug assert です）。`);
        let res = e;
        const hv = [], hb = [];
        while (l < r && l % w) { res = f(res, vals[l]); hv.push(l++); }
        while (r - l >= w) { res = f(res, blocks[l / w]); hb.push(l / w); l += w; }
        while (l < r) { res = f(res, vals[l]); hv.push(l++); }
        out.push(s(res));
        emit(opText(o), `左の端数 ${hv.filter(i => i < (hb.length ? hb[0] * w : Infinity)).length} 個・まるごとのブロック ${hb.length} 個・右の端数を左から順に掛けます（非可換でも順番どおり）。結果 ${showE(res)}。`, {}, fig(hv, hb));
      }
    }
    return {steps, result: {answers: out.join(" ") || "（なし）", values: vals.join(" ") || "（空）"}, raw: `${out.join(" ")}`};
  }

  // ================================ permutation_tree ================================
  function permutationTree(inp) {
    const p = ints(inp, "p", {min: 0, max: 16, lo: -100n, hi: 100n, name: "p"}).map(Number);
    const seen = p.map(() => false);
    for (const x of p) { if (x < 0 || x >= p.length || seen[x]) raise("invalid_argument", "p は 0〜n − 1 の並べ替えではありません（expected permutation of [0,n)）"); seen[x] = true; }
    const n = p.length, {steps, emit} = recorder();
    const nodes = [], stack = [], gaps = range(0, n).map(() => 0);
    const maxima = [-1], minima = [-1];
    const TYPE = {Leaf: "葉", Increasing: "増加", Decreasing: "減少", Prime: "素"};
    const apply = (l, r, v) => { for (let i = l; i < r; ++i) gaps[i] += v; };
    const appendChild = (pa, ch) => { const a = nodes[pa], b = nodes[ch]; a.children.push(ch); a.left = Math.min(a.left, b.left); a.right = Math.max(a.right, b.right); a.low = Math.min(a.low, b.low); a.high = Math.max(a.high, b.high); };
    // 森の図：x = 位置の区間の中央、y = −深さ
    const forest = (hot = []) => {
      const parent = {};
      nodes.forEach((nd, id) => nd.children.forEach(c => { parent[c] = id; }));
      const depth = id => (parent[id] === undefined ? 0 : depth(parent[id]) + 1);
      const pts = nodes.map((nd, id) => ({x: (nd.left + nd.right) / 2, y: -depth(id), state: hot.includes(id) ? "now" : stack.includes(id) ? "changed" : "", label: nd.type === "Leaf" ? `${p[nd.left]}` : TYPE[nd.type], sub: `[${nd.left},${nd.right})`}));
      const segs = [];
      nodes.forEach((nd, id) => nd.children.forEach(c => segs.push({x1: pts[id].x, y1: pts[id].y, x2: pts[c].x, y2: pts[c].y, state: hot.includes(id) ? "now" : ""})));
      return {title: "順列木（根の並びが今のスタック）", geo: {free: true, points: pts, segments: segs, empty: "まだ節がありません。"}};
    };
    const nodeTable = () => table("節", ["番号", "種類", "位置 [left, right)", "値 [low, high)", "子"], nodes.map((nd, id) => [s(id), TYPE[nd.type], `[${nd.left}, ${nd.right})`, `[${nd.low}, ${nd.high})`, nd.children.join(", ") || "—"]), {empty: "まだありません。"});
    emit("PermutationTree(p)", `p = (${p.join(" ")})。位置の区間 [l, r) の値が連続する整数になるもの（共通区間）を木で表します。増加・減少の節は「子のどの連続部分も共通区間」、素の節は「子全体だけが共通区間」です。左から 1 つずつ葉を加え、スタックの右端の節と結合できるだけ結合します。gaps[l] = (max − min) − (i − l) を遅延セグメント木で持ち、0 なら [l, i] が共通区間です。`,
      {}, [forest(), nodeTable()]);
    for (let i = 0; i < n; ++i) {
      while (maxima[maxima.length - 1] >= 0 && p[maxima[maxima.length - 1]] < p[i]) { apply(maxima[maxima.length - 2] + 1, maxima[maxima.length - 1] + 1, p[i] - p[maxima[maxima.length - 1]]); maxima.pop(); }
      maxima.push(i);
      while (minima[minima.length - 1] >= 0 && p[i] < p[minima[minima.length - 1]]) { apply(minima[minima.length - 2] + 1, minima[minima.length - 1] + 1, p[minima[minima.length - 1]] - p[i]); minima.pop(); }
      minima.push(i);
      let cur = nodes.length;
      nodes.push({type: "Leaf", left: i, right: i + 1, low: p[i], high: p[i] + 1, children: []});
      const acts = [];
      for (;;) {
        let join = "Prime";
        if (stack.length) {
          if (nodes[stack[stack.length - 1]].high === nodes[cur].low) join = "Increasing";
          if (nodes[cur].high === nodes[stack[stack.length - 1]].low) join = "Decreasing";
        }
        if (join !== "Prime") {
          let prev = stack.pop();
          if (nodes[prev].type !== join) {
            const old = nodes[prev];
            nodes.push({type: join, left: old.left, right: old.right, low: old.low, high: old.high, children: [prev]});
            prev = nodes.length - 1;
            acts.push(`スタックの右端と値が${join === "Increasing" ? "続けて増える" : "続けて減る"}ので、新しい${TYPE[join]}の節 ${prev} を作って結合`);
          } else acts.push(`スタックの右端の${TYPE[join]}の節 ${prev} に子として加える`);
          appendChild(prev, cur);
          cur = prev;
        } else if (Math.min(...gaps.slice(0, nodes[cur].left).concat([Infinity])) === 0) {
          const old = nodes[cur];
          nodes.push({type: "Prime", left: old.left, right: old.right, low: old.low, high: old.high, children: [cur]});
          cur = nodes.length - 1;
          do { appendChild(cur, stack.pop()); } while (nodes[cur].high - nodes[cur].low !== nodes[cur].right - nodes[cur].left);
          nodes[cur].children.reverse();
          acts.push(`gaps の最小が 0（左に共通区間がある）ので、値が連続になるまでスタックから取り出して素の節 ${cur} にまとめる`);
        } else break;
      }
      stack.push(cur);
      apply(0, i + 1, -1);
      emit(`i = ${i}（p[i] = ${p[i]}）`, `葉を作り、${acts.length ? acts.join("。次に、") : "結合できる節がないのでそのまま"}。スタックに積みます。`, {}, [forest([cur]), nodeTable()]);
    }
    const rootId = n ? stack[0] : -1;
    let cnt = 0n;
    for (const nd of nodes) { const k = BigInt(nd.children.length); cnt += nd.type === "Increasing" || nd.type === "Decreasing" ? k * (k - 1n) / 2n : 1n; }
    const r = n ? nodes[rootId] : null;
    emit("結果", n ? `根は節 ${rootId}（位置 [${r.left}, ${r.right})、子 ${r.children.length} 個）。節は ${nodes.length} 個。共通区間の個数は、増加・減少の節は子の連続部分 C(k, 2) 個（長さ 2 以上）、ほかの節は 1 個ずつで ${cnt}。` : "空の順列なので木は空（root = −1）です。", {}, [forest([rootId]), nodeTable()]);
    return {steps, result: {root: n ? `節 ${rootId}：[${r.left}, ${r.right})、子 ${r.children.length} 個` : "−1（空）", nodes: s(nodes.length), common_interval_count: s(cnt)},
      raw: `${rootId} ${r ? `${r.left} ${r.right} ${r.children.length}` : "- - -"} ${nodes.length} ${cnt} ${nodes.map(nd => `${nd.type[0]}${nd.left}-${nd.right}:${nd.children.join(".")}`).join(",")}`};
  }


  // ================================ retroactive_operations ================================
  const LL = (v, what) => { if (v < I64_MIN || v > I64_MAX) fail(`${what}が long long に収まりません（C++ では未定義動作です）。値を小さくしてください。`); return v; };
  const affText = f => (f.a === 1n && f.b === 0n ? "x（恒等）" : `${f.a === 1n ? "" : f.a === -1n ? "−" : f.a}x${f.b ? (f.b < 0n ? ` − ${-f.b}` : ` + ${f.b}`) : ""}`);
  function retroactive(inp) {
    const times = ints(inp, "times", {min: 0, max: 10, lo: I64_MIN, hi: I64_MAX, name: "登録する時刻"});
    const ops = readOps(inp, {set: 3, erase: 1, get: 1, contains: 1, before: 1, through: 1, fold: 2, all: 0}, 16, I64_MIN, I64_MAX);
    const x = int(inp, "x", -1000n, 1000n, "x");
    const T = [...new Set(times.map(String))].map(BigInt).sort(cmp), n = T.length;
    const ops2 = T.map(() => null);
    const {steps, emit} = recorder(), out = [];
    const E = {a: 1n, b: 0n};
    const op = (f, g) => ({a: LL(g.a * f.a, "合成した係数"), b: LL(g.a * f.b + g.b, "合成した係数")});
    const prod = (l, r) => { let acc = E; for (let i = l; i < r; ++i) if (ops2[i]) acc = op(acc, ops2[i]); return acc; };
    const lower = t => { let i = 0; while (i < n && T[i] < t) ++i; return i; };
    const position = t => { const p = lower(t); if (p === n || T[p] !== t) raise("out_of_range", `時刻 ${t} は登録されていません（unregistered operation timestamp）`); return p; };
    const evalAt = f => LL(f.a * x + f.b, "f(x)");
    const fig = (hot = []) => [strip("時刻ごとの操作（空欄はなし = 単位元）", ops2.map(f => (f ? affText(f) : "")), {labels: T.map(String), hot, empty: "時刻が登録されていません。"})];
    emit("RetroactiveOperations(times)", `登録した時刻 ${T.join(", ") || "（なし）"}（並べて重複を除く）に 1 次関数 f(x) = ax + b を置きます。op(f, g) は「f の後に g」= g(f(x))。時刻の順にセグメント木で合成するので、過去の時刻に操作を挿入・置換・削除しても、どの時点までの合成も O(log n) で求まります。問い合わせの答えは、合成した関数に x = ${x} を入れた値です。`,
      {}, fig());
    for (const o of ops) {
      const [name, a, b, c] = o;
      const r = attempt(() => {
        if (name === "set") { const p = position(a); ops2[p] = {a: b, b: c}; return {p, text: `時刻 ${a} の操作を ${affText({a: b, b: c})} にします（なければ挿入、あれば置換）。`}; }
        if (name === "erase") { const p = position(a); const had = !!ops2[p]; ops2[p] = null; return {p, ans: had ? "1" : "0", text: had ? `時刻 ${a} の操作を消して単位元に戻します（true）。` : `時刻 ${a} には操作がないので false。`}; }
        if (name === "get") { const p = position(a); return {p, ans: ops2[p] ? `${ops2[p].a}x+${ops2[p].b}` : "nullopt", text: ops2[p] ? `時刻 ${a} の操作は ${affText(ops2[p])}。` : `時刻 ${a} には操作がないので nullopt。`}; }
        if (name === "contains") { const p = lower(a), has = p < n && T[p] === a && !!ops2[p]; return {p: has ? p : -1, ans: has ? "1" : "0", text: `時刻 ${a} に操作が${has ? "あります" : "ありません"}（登録していない時刻でも例外にならず false）。`}; }
        let l = 0, rr = 0, what;
        if (name === "before") { rr = lower(a); what = `時刻 ${a} より前`; }
        else if (name === "through") { rr = T.findIndex(t => t > a); if (rr < 0) rr = n; what = `時刻 ${a} まで（${a} を含む）`; }
        else if (name === "fold") { if (b < a) raise("invalid_argument", `fold(${a}, ${b}) の範囲が逆向きです（reversed operation time range）`); l = lower(a); rr = lower(b); what = `時刻 [${a}, ${b})`; }
        else { rr = n; what = "すべて"; }
        const f = prod(l, rr);
        return {range: [l, rr], ans: s(evalAt(f)), text: `${what}の操作を時刻の順に合成すると ${affText(f)}。x = ${x} を入れて ${evalAt(f)}。`};
      });
      if (r.ok && r.value.ans !== undefined) out.push(r.value.ans);
      if (!r.ok) out.push(r.kind);
      emit(opText(o), r.ok ? r.value.text : `${r.why}。`, {}, fig(r.ok ? (r.value.range ? range(r.value.range[0], r.value.range[1]) : r.value.p >= 0 && r.value.p !== undefined ? [r.value.p] : []) : []));
    }
    return {steps, result: {answers: out.join(" ") || "（なし）", size: s(ops2.filter(Boolean).length)}, raw: `${out.join(" ")} | ${ops2.filter(Boolean).length}`};
  }

  // ================================ rollback_array ================================
  function rollbackArray(inp) {
    const n = Number(int(inp, "n", 0n, 12n, "要素数 n")), init = ints(inp, "value", {min: 2, max: 2, lo: -(10n ** 12n), hi: 10n ** 12n, name: "初期値（first second）"});
    const ops = readOps(inp, {set: 3, modify: 3, get: 1, snapshot: 0, rollback: 1, clear_history: 0}, 20, -(10n ** 12n), 10n ** 12n);
    const vals = range(0, n).map(() => [init[0], init[1]]), hist = [], snaps = [], out = [];
    let serial = 0, epoch = 0;
    const {steps, emit} = recorder();
    const pr = v => `(${v[0]}, ${v[1]})`;
    const fig = (hot = []) => [strip("値（pair<long long, long long>）", vals.map(pr), {hot, empty: "空の配列"}),
      table("変更の履歴（古い値を積む）", ["添字", "古い値", "通し番号"], hist.map(c => [s(c.i), pr(c.old), s(c.serial)]), {hot: H.last(hist), empty: "空"}),
      table("スナップショット", ["番号", "深さ", "末尾の通し番号", "世代"], snaps.map((q, k) => [s(k), s(q.depth), s(q.tail), s(q.epoch)]), {empty: "まだありません。"})];
    emit("RollbackArray(n, value)", `${n} 個の (first, second) をすべて ${pr(init)} にします。読み取りは const 参照だけなので、書き換えは必ず set（modify）を通り、そのたびに「添字・古い値・通し番号」を履歴に積みます。snapshot は履歴の深さと末尾の通し番号を覚え、rollback はそこまで履歴を戻します。`,
      {}, fig());
    const set = (i, v) => {
      if (i < 0 || i >= n) raise("out_of_range", `添字 ${i} が範囲外です（vector::at）`);
      hist.push({i, old: vals[i], serial: serial + 1});
      ++serial;
      vals[i] = v;
    };
    for (const o of ops) {
      const [name, a, b, c] = o, i = a === undefined ? 0 : Number(a);
      const r = attempt(() => {
        if (name === "set") { set(i, [b, c]); return {hot: [i], text: `値を ${pr([b, c])} にし、古い値を通し番号 ${serial} で履歴に積みます。`}; }
        if (name === "modify") {
          if (i < 0 || i >= n) raise("out_of_range", `添字 ${i} が範囲外です（vector::at）`);
          const next = [vals[i][0] + b, c];
          set(i, next);
          return {hot: [i], text: `コピーした値を関数で変えて（C++ の使用例と同じく first += ${b}、second = ${c}）、set で書き戻します：${pr(next)}。`};
        }
        if (name === "get") { if (i < 0 || i >= n) raise("out_of_range", `添字 ${i} が範囲外です（vector::at）`); return {hot: [i], ans: `${vals[i][0]}:${vals[i][1]}`, text: `state[${i}] = ${pr(vals[i])}。`}; }
        if (name === "snapshot") { snaps.push({depth: hist.length, tail: hist.length ? hist[hist.length - 1].serial : 0, epoch}); return {hot: [], text: `スナップショット ${snaps.length - 1}：深さ ${hist.length}、末尾の通し番号 ${snaps[snaps.length - 1].tail}、世代 ${epoch}。`}; }
        if (name === "rollback") {
          const q = snaps[Number(a)];
          if (!q) fail(`スナップショット ${a} はまだ作っていません。`);
          if (q.epoch !== epoch || q.depth > hist.length || (q.depth && hist[q.depth - 1].serial !== q.tail))
            raise("invalid_argument", `スナップショット ${a} は今の履歴の上にありません（snapshot is not on the current history）`);
          const undone = [];
          while (hist.length > q.depth) { const ch = hist.pop(); vals[ch.i] = ch.old; undone.push(ch.i); }
          return {hot: undone, text: `履歴を深さ ${q.depth} まで後ろから戻し、古い値を書き戻します（${undone.length} 件）。`};
        }
        hist.length = 0; ++epoch;
        return {hot: [], text: `履歴を捨てて世代を ${epoch} に進めます。それより前のスナップショットには戻れません。`};
      });
      if (r.ok && r.value.ans !== undefined) out.push(r.value.ans);
      if (!r.ok) out.push(r.kind);
      emit(opText(o), r.ok ? r.value.text : `${r.why}。`, {}, fig(r.ok ? r.value.hot : []));
    }
    return {steps, result: {answers: out.join(" ") || "（なし）", values: vals.map(pr).join(" ") || "（空）", history_size: s(hist.length)},
      raw: `${out.join(" ")} | ${vals.map(v => `${v[0]}:${v[1]}`).join(",") || "-"} ${hist.length}`};
  }

  // ================================ dynamic_mex ================================
  function dynamicMex(inp) {
    const ops = readOps(inp, {insert: 1, erase: 1, mex: 0, count: 1, size: 0, clear: 0}, 24, I64_MIN, I64_MAX);
    const cnt = new Map(), out = [];
    let size = 0n;
    const {steps, emit} = recorder();
    const present = () => [...cnt.keys()].map(BigInt).filter(v => v >= 0n).sort(cmp);
    const ranges = () => { const r = []; for (const v of present()) { if (r.length && r[r.length - 1][1] === v) r[r.length - 1][1] = v + 1n; else r.push([v, v + 1n]); } return r; };
    const mex = () => { const r = ranges(); return r.length && r[0][0] === 0n ? r[0][1] : 0n; };
    const fig = (hot = []) => {
      const top = Number(present().filter(v => v < 40n).reduce(max, -1n)) + 2;
      return [strip("0 以上の値の有無（● = 入っている）", range(0, Math.max(top, 1)).map(v => (cnt.get(s(v)) ? "●" : "")), {hot: hot.filter(v => v >= 0 && v < top)}),
        table("個数（std::map）", ["値", "個数"], [...cnt.entries()].sort((a, b) => cmp(BigInt(a[0]), BigInt(b[0]))).map(([k, v]) => [k, s(v)]), {empty: "空"}),
        vars("状態", [["入っている 0 以上の値の区間（RangeSet）", ranges().map(([l, r]) => `[${l}, ${r})`).join(" ") || "（空）"], ["mex()", s(mex())], ["size()", s(size)]])];
    };
    emit("DynamicMex", "値ごとの個数を std::map に、0 以上で 1 個以上ある値の集合を RangeSet（区間の集合）に持ちます。MEX（含まれない最小の 0 以上の整数）は「0 を含む区間の右端」（0 を含む区間がなければ 0）です。負の値は数えるだけで MEX には影響しません。", {}, fig());
    for (const o of ops) {
      const [name, a] = o, k = s(a);
      if (name === "insert") {
        const was = cnt.get(k) || 0n;
        cnt.set(k, was + 1n); ++size;
        emit(opText(o), `${a} の個数を ${was} → ${was + 1n} にします。${was === 0n && a >= 0n ? `初めて入ったので RangeSet に [${a}, ${a + 1n}) を入れます（隣と接すればまとまります）。` : ""}`, {}, fig([Number(a)]));
      } else if (name === "erase") {
        const was = cnt.get(k);
        if (!was) { out.push("0"); emit(opText(o), `${a} は入っていないので false を返します。`, {}, fig()); continue; }
        if (was === 1n) cnt.delete(k); else cnt.set(k, was - 1n);
        --size;
        out.push("1");
        emit(opText(o), `${a} の個数を ${was} → ${was - 1n} にします（true）。${was === 1n && a >= 0n ? `0 個になったので RangeSet から [${a}, ${a + 1n}) を消します。` : ""}`, {}, fig([Number(a)]));
      } else if (name === "mex") { out.push(s(mex())); emit("mex()", `0 を含む区間 ${ranges().length && ranges()[0][0] === 0n ? `[0, ${ranges()[0][1]})` : "（なし）"} の右端なので ${mex()}。`, {}, fig([Number(mex())])); }
      else if (name === "count") { out.push(s(cnt.get(k) || 0n)); emit(opText(o), `${a} は ${cnt.get(k) || 0n} 個です。`, {}, fig([Number(a)])); }
      else if (name === "size") { out.push(s(size)); emit("size()", `重複も数えて ${size} 個です。`, {}, fig()); }
      else { cnt.clear(); size = 0n; emit("clear()", "すべて消します。", {}, fig()); }
    }
    return {steps, result: {answers: out.join(" ") || "（なし）", mex: s(mex()), size: s(size)}, raw: `${out.join(" ")} | ${mex()} ${size}`};
  }

  // ================================ radix_sort ================================
  // 擬似コード：C++ の処理の順に合わせる。手順の line はこの配列の 1 始まりの行番号（直前に emit した手順に付ける）
  const CODE = {radix_sort: ["key[i] ← 符号なしに直したキー", "order ← 0, 1, …, n − 1", "for b ← 0 to sizeof(K) − 1:", "  d(i) ← key[i] の第 b バイト", "  count[x] ← d(i) = x の個数", "  count を先頭位置に直す", "  for i in order:", "    next[count[d(i)]++] ← i", "  order ← next", "values を order の順に並べ直す"]};
  const KEY_TYPES = {int8: [8, true], uint8: [8, false], int16: [16, true], uint16: [16, false], int32: [32, true], uint32: [32, false], int64: [64, true], uint64: [64, false]};
  function radixSort(inp) {
    const kt = KEY_TYPES[inp.type];
    if (!kt) fail("キーの型を選んでください。");
    const [bits, signed] = kt, W = BigInt(bits);
    const lo = signed ? -(1n << (W - 1n)) : 0n, hi = signed ? (1n << (W - 1n)) - 1n : (1n << W) - 1n;
    const keys = ints(inp, "keys", {min: 0, max: 16, lo, hi, name: "キー"});
    const tags = keys.map((_, i) => String.fromCharCode(97 + i));
    const ukey = keys.map(k => { let u = k < 0n ? k + (1n << W) : k; if (signed) u ^= 1n << (W - 1n); return u; });
    const bytes = bits / 8, {steps, emit} = recorder();
    let order = range(0, keys.length);
    const hexb = u => range(0, bytes).map(b => ((u >> BigInt(8 * (bytes - 1 - b))) & 255n).toString(16).padStart(2, "0")).join(" ");
    const recTable = (hotByte = -1) => table("並び（今の順）", ["レコード", "キー", `符号なしに直したキー（16 進、上位から）${hotByte >= 0 ? `：今は第 ${hotByte} バイト` : ""}`], order.map(i => [`${keys[i]}:${tags[i]}`, s(keys[i]), hexb(ukey[i])]), {empty: "空"});
    emit("radix_sort_by", `各レコードのキーを 1 回だけ求め、符号なしの整数に直します${signed ? "（符号つきなので最上位ビットを反転し、負の値が先に来るようにする）" : ""}。下位バイトから 1 バイトずつ、${bytes} 回の安定な計数ソート（256 個のバケツ）で並べ替えます。レコードの並べ替えは添字の列で行い、最後に 1 回だけコピーします。`,
      {}, [recTable()]);
    steps[steps.length - 1].line = [1, 2];
    for (let b = 0; b < bytes; ++b) {
      const digit = i => Number((ukey[i] >> BigInt(8 * b)) & 255n);
      const count = new Map();
      for (const i of order) count.set(digit(i), (count.get(digit(i)) || 0) + 1);
      const buckets = [...count.keys()].sort((x, y) => x - y);
      let off = 0;
      const start = new Map();
      for (const d of buckets) { start.set(d, off); off += count.get(d); }
      const next = [];
      for (const i of order) { const d = digit(i); next[start.get(d)] = i; start.set(d, start.get(d) + 1); }
      order = next;
      emit(`第 ${b} バイト（下から）`, `バケツ ${buckets.map(d => `0x${d.toString(16).padStart(2, "0")}（${count.get(d)} 個）`).join("、")}。個数の累積和で各バケツの先頭位置を決め、今の順に置いていくので、同じバケツの中では前の順が保たれます（安定）。`,
        {}, [recTable(bytes - 1 - b)]);
      steps[steps.length - 1].line = [4, 5, 6, 8, 9];
    }
    const res = order.map(i => `${keys[i]}:${tags[i]}`);
    return {steps, result: {sorted: res.join(" ") || "（空）"}, raw: res.join(",") || "-"};
  }

  const MODELS = {range_set: rangeSet, interval_operations: intervalOperations, cyclic_sequence: cyclicSequence, fractional_cascading: fractionalCascading,
    sqrt_decomposition: sqrtDecomposition, permutation_tree: permutationTree, retroactive_operations: retroactive, rollback_array: rollbackArray, dynamic_mex: dynamicMex, radix_sort: radixSort};
  const api = {MODES: Object.keys(MODELS), MODELS, readOps, opText, code: CODE, run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.BUStructure = api;
})(typeof window !== "undefined" ? window : globalThis);
