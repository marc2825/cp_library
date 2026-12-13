// 計算幾何の平面構造の図解 6 件（geometry_extensions から移した）。C++ の rational 版
// segment_arrangement.hpp・planar_embedding.hpp・polygon_union_area.hpp・polygon_triangulation.hpp・delaunay.hpp・voronoi.hpp と
// 同じ手順で計算する（値は BigInt の既約分数）。Delaunay の三角形の番号の再利用・未処理の辺の順（std::set）・隣接の表（std::map）も
// C++ と同じにしているので、共円の点があっても三角形分割は C++ と一致する。
//
//   CGStructures.run(id, input) → {steps, result, raw}
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const K = node ? require("./kernel.js") : root.CGKernel;
  const Hm = node ? require("./hull_model.js") : root.CGHulls;
  const {fail, thrown, recorder, table, vars, limited, P, Q, q, R, intRows, viewOf, geo, gp, gs, gpoly} = K;
  const {rhull, rcut, rcontains, segmentIntersection, onSegment} = Hm;
  const rn = p => R.num(p), rt = p => R.text(p);
  const area2 = p => { let a = q(0); for (let i = 0; i < p.length; ++i) a = a.add(R.cross(p[i], p[(i + 1) % p.length])); return a; };
  const pointsOf = (input, key, name, max) => intRows(input, key, 2, max, name).map(([x, y]) => R.of(P(x, y)));
  const segsOf = (input, key, name, max) => intRows(input, key, 4, max, name).map(([x1, y1, x2, y2]) => ({a: R.of(P(x1, y1)), b: R.of(P(x2, y2))}));
  const qmin = (a, b) => (a.cmp(b) <= 0 ? a : b), qmax = (a, b) => (a.cmp(b) >= 0 ? a : b);

  // ---- 線分の交点と arrangement --------------------------------------------------------------------
  function sweep(segments, callback, maxCandidates, log) {
    const order = segments.map((s, i) => i), low = i => qmin(segments[i].a.x, segments[i].b.x), high = i => qmax(segments[i].a.x, segments[i].b.x);
    order.sort((i, j) => low(i).cmp(low(j)) || i - j);
    let candidates = 0, active = [];
    for (const i of order) {
      active = active.filter(j => !(high(j).cmp(low(i)) < 0));
      for (const j of active) {
        if (candidates++ >= maxCandidates) thrown("length_error", "線分の走査の候補の予算を超えました");
        const a = segments[i], b = segments[j];
        if (qmax(qmin(a.a.y, a.b.y), qmin(b.a.y, b.b.y)).cmp(qmin(qmax(a.a.y, a.b.y), qmax(b.a.y, b.b.y))) > 0) { if (log) log(i, j, null); continue; }
        const points = segmentIntersection(a.a, a.b, b.a, b.b);
        if (log) log(i, j, points);
        if (points.length) callback(Math.min(i, j), Math.max(i, j), points);
      }
      active.push(i);
    }
  }
  function intersections(segments, maxPairs, maxCandidates, log) {
    const out = [];
    sweep(segments, (i, j, points) => { if (out.length === maxPairs) thrown("length_error", "交点の出力の予算を超えました"); out.push({first: i, second: j, points}); }, maxCandidates, log);
    out.sort((a, b) => a.first - b.first || a.second - b.second);
    return out;
  }
  function arrangement(segments, maxPairs = 2000000, maxCandidates = 20000000, log) {
    const cuts = segments.map(s => [s.a, s.b]);
    const crossings = intersections(segments, maxPairs, maxCandidates, log);
    for (const c of crossings) for (const i of [c.first, c.second]) cuts[i].push(...c.points);
    const ids = new Map();
    const all = [];
    for (let k = 0; k < cuts.length; ++k) {
      cuts[k] = cuts[k].sort(R.cmp).filter((v, i, list) => i === 0 || !R.eq(v, list[i - 1]));
      all.push(...cuts[k]);
    }
    const vertices = all.sort(R.cmp).filter((v, i, list) => i === 0 || !R.eq(v, list[i - 1]));
    vertices.forEach((v, i) => ids.set(rt(v), i));
    const edgeMap = new Map();
    cuts.forEach((c, i) => { for (let j = 1; j < c.length; ++j) { const key = `${ids.get(rt(c[j - 1]))},${ids.get(rt(c[j]))}`; if (!edgeMap.has(key)) edgeMap.set(key, []); edgeMap.get(key).push(i); } });
    const edges = [...edgeMap.entries()].map(([key, segs]) => { const [from, to] = key.split(",").map(Number); return {from, to, segments: segs}; }).sort((a, b) => a.from - b.from || a.to - b.to);
    return {vertices, edges, crossings, cuts};
  }
  const budget = (input, key, def, name) => {
    const t = String(input[key] === undefined || input[key] === "" ? def : input[key]).trim();
    if (!/^\d+$/.test(t) || Number(t) > 1e9) fail(`${name}は 0〜10^9 の整数にしてください。`);
    return Number(t);
  };
  function segmentArrangement(input) {
    const segments = segsOf(input, "segments", "線分", 10);
    const maxPairs = budget(input, "max_pairs", "2000000", "max_pairs"), maxCandidates = budget(input, "max_candidates", "20000000", "max_candidates");
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const view = viewOf(segments.flatMap(s => [rn(s.a), rn(s.b)]));
    const base = hot => segments.map((s, k) => gs(rn(s.a), rn(s.b), hot.includes(k) ? "now" : "", `s${k}`));
    emit("x の範囲で走査", "線分を x の左端の順に並べ、x の範囲が重なる（まだ終わっていない）線分とだけ組を作ります。y の範囲も重なる組だけ交点を求めます（Bentley–Ottmann ではなく、最悪 O(n²)）。", {segments: segments.length}, [geo("線分", view, {segments: base([])})]);
    const found = [];
    const log = (i, j, points) => {
      if (points && points.length) found.push(...points);
      emit(`組 (s${Math.min(i, j)}, s${Math.max(i, j)})`, points === null ? "y の範囲が重ならないので飛ばします。" : points.length ? `交点 ${points.map(rt).join("・")}${points.length === 2 ? "（重なる区間の両端）" : ""}。` : "交わりません。", {pair: `${Math.min(i, j)}, ${Math.max(i, j)}`},
        [geo("線分と見つけた交点", view, {segments: base([i, j]), points: found.map(p => gp(rn(p), "", "changed"))})]);
    };
    const arr = arrangement(segments, maxPairs, maxCandidates, log);
    emit("分割", `各線分を端点と交点で区切り、頂点（辞書順に番号）${arr.vertices.length} 個と辺 ${arr.edges.length} 本にします。同じ区間に重なる線分は 1 本の辺にまとめ、元の線分の番号を持ちます。`, {vertices: arr.vertices.length, edges: arr.edges.length},
      [geo("arrangement（頂点の番号）", view, {segments: arr.edges.map(e => gs(rn(arr.vertices[e.from]), rn(arr.vertices[e.to]), "changed")), points: arr.vertices.map((v, k) => gp(rn(v), `v${k}`, ""))}),
        table("辺", ["辺", "from", "to", "元の線分"], arr.edges.map((e, k) => [k, `v${e.from} ${rt(arr.vertices[e.from])}`, `v${e.to} ${rt(arr.vertices[e.to])}`, e.segments.map(s => `s${s}`).join(" ")])),
        table("交差（segment_intersections）", ["線分の組", "交点"], arr.crossings.map(c => [`s${c.first}, s${c.second}`, c.points.map(rt).join(" ")]), {place: "details"})]);
    return {steps, result: {vertices: String(arr.vertices.length), edges: String(arr.edges.length), crossings: String(arr.crossings.length)},
      raw: [String(arr.vertices.length), ...arr.vertices.flatMap(v => [String(v.x), String(v.y)]), String(arr.edges.length), ...arr.edges.flatMap(e => [String(e.from), String(e.to), e.segments.join(",")])]};
  }

  // ---- 平面埋め込み（面の列挙と双対） ------------------------------------------------------------------
  function leftSample(base, edges) {
    const middle = R.div(R.add(base.a, base.b), q(2)), v = R.sub(base.b, base.a), normal = {x: v.y.neg(), y: v.x};
    let step = q(1);
    const consider = t => { if (t.sign() > 0 && t.div(q(2)).cmp(step) < 0) step = t.div(q(2)); };
    for (const e of edges) {
      const w = R.sub(e.b, e.a), d = R.cross(normal, w);
      if (d.sign()) {
        const t = R.cross(R.sub(e.a, middle), w).div(d), u = R.cross(R.sub(e.a, middle), normal).div(d);
        if (u.sign() >= 0 && u.cmp(q(1)) <= 0) consider(t);
      } else if (!R.cross(R.sub(e.a, middle), normal).sign()) {
        const norm = R.dot(normal, normal);
        consider(R.dot(R.sub(e.a, middle), normal).div(norm));
        consider(R.dot(R.sub(e.b, middle), normal).div(norm));
      }
    }
    return R.add(middle, R.mul(normal, step));
  }
  function embed(points, edges, check, emit) {
    const keys = new Set(points.map(rt));
    if (keys.size !== points.length) thrown("invalid_argument", "頂点が重複しています");
    const segments = [], seen = new Set();
    edges.forEach(([u, v]) => {
      if (u >= points.length || v >= points.length || u === v || u < 0 || v < 0) thrown("invalid_argument", `辺 (${u}, ${v}) が不正です`);
      const key = `${Math.min(u, v)},${Math.max(u, v)}`;
      if (seen.has(key)) thrown("invalid_argument", `辺 (${u}, ${v}) が重複しています`);
      seen.add(key);
      segments.push({a: points[u], b: points[v]});
    });
    if (check) for (let i = 0; i < edges.length; ++i) {
      for (let p = 0; p < points.length; ++p) if (p !== edges[i][0] && p !== edges[i][1] && onSegment(segments[i].a, segments[i].b, points[p])) thrown("invalid_argument", `辺 ${i} の途中に頂点 ${p} があります（先に辺を分けてください）`);
      for (let j = 0; j < i; ++j) {
        const x = segmentIntersection(segments[i].a, segments[i].b, segments[j].a, segments[j].b);
        if (x.length > 1) thrown("invalid_argument", `辺 ${j} と辺 ${i} が重なります`);
        if (x.length === 1 && ((!R.eq(x[0], segments[i].a) && !R.eq(x[0], segments[i].b)) || (!R.eq(x[0], segments[j].a) && !R.eq(x[0], segments[j].b)))) thrown("invalid_argument", `辺 ${j} と辺 ${i} が交差します（先に交点で分けてください）`);
      }
    }
    const half = [], adjacency = points.map(() => []);
    edges.forEach(([u, v]) => { const h = half.length; half.push({from: u, to: v, twin: h + 1, next: 0, face: 0}, {from: v, to: u, twin: h, next: 0, face: 0}); adjacency[u].push(h); adjacency[v].push(h + 1); });
    const upper = p => p.y.sign() > 0 || (!p.y.sign() && p.x.sign() > 0);
    adjacency.forEach((list, v) => {
      list.sort((a, b) => {
        const x = R.sub(points[half[a].to], points[v]), y = R.sub(points[half[b].to], points[v]);
        if (upper(x) !== upper(y)) return upper(x) ? -1 : 1;
        return -R.cross(x, y).sign();
      });
      for (let i = 0; i < list.length; ++i) half[half[list[i]].twin].next = list[(i + list.length - 1) % list.length];
    });
    const faces = [{boundaries: [], isolated: [], area: q(0)}], walks = [], visited = new Array(half.length).fill(false);
    for (let start = 0; start < half.length; ++start) {
      if (visited[start]) continue;
      const walk = {half: [], polygon: [], face: 0};
      let h = start;
      do { visited[h] = true; walk.half.push(h); walk.polygon.push(points[half[h].from]); h = half[h].next; } while (h !== start);
      walk.area2 = area2(walk.polygon);
      if (walk.area2.sign() > 0) { walk.face = faces.length; faces.push({boundaries: [], isolated: [], area: q(0)}); }
      walks.push(walk);
    }
    const container = p => {
      let id = 0, smallest = null;
      for (const w of walks) if (w.area2.sign() > 0 && rcontains(w.polygon, p) === "inside" && (!id || w.area2.cmp(smallest) < 0)) { id = w.face; smallest = w.area2; }
      return id;
    };
    for (const walk of walks) {
      if (walk.area2.sign() <= 0) { const e = half[walk.half[0]]; walk.sample = leftSample({a: points[e.from], b: points[e.to]}, segments); walk.face = container(walk.sample); }
      faces[walk.face].boundaries.push(walk.half);
      if (walk.face) faces[walk.face].area = faces[walk.face].area.add(walk.area2.div(q(2)));
      for (const h of walk.half) half[h].face = walk.face;
    }
    points.forEach((p, v) => { if (!adjacency[v].length) faces[container(p)].isolated.push(v); });
    const dual = edges.map((e, i) => ({first: half[2 * i].face, second: half[2 * i + 1].face, primal: i}));
    if (emit) emit(walks);
    return {half, faces, dual, walks};
  }
  function planarEmbedding(input) {
    const points = pointsOf(input, "points", "頂点", 12);
    const edges = intRows(input, "edges", 2, 16, "辺", {limit: 1000}).map(r => { if (!r.every(Number.isInteger)) fail("辺は頂点の番号の組にしてください。"); return r; });
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf(points.map(rn));
    const drawEdges = state => edges.filter(([u, v]) => u < points.length && v < points.length && u >= 0 && v >= 0).map(([u, v], k) => gs(rn(points[u]), rn(points[v]), state, `e${k}`));
    emit("入力", "頂点は相異なり、辺は端点以外で交わらない（check_embedding = true で確かめる）とします。", {vertices: points.length, edges: edges.length}, [geo("頂点と辺", view, {segments: drawEdges(""), points: points.map((p, k) => gp(rn(p), `${k}`))})]);
    const res = embed(points, edges, true, walks => {
      emit("半辺と回転順", "各辺を向きの逆な 2 本の半辺にし、各頂点で出ていく半辺を偏角の順に並べます。半辺 h の次（next）は、h の行き先で h の逆向きの 1 つ手前（時計回りに次）の半辺です。", {half_edges: 2 * edges.length}, [geo("頂点と辺", view, {segments: drawEdges(""), points: points.map((p, k) => gp(rn(p), `${k}`))})]);
      walks.forEach((w, k) => emit(`周回 ${k}（${w.half.length} 本）`, w.area2.sign() > 0 ? `符号付き面積 ${w.area2.div(q(2))} > 0 なので、新しい有界な面 ${w.face} の外周です。` : `面積が 0 以下（外側の周や穴の周）なので、左側の点 ${rt(w.sample || w.polygon[0])} を含む最小の周の面 ${w.face} に属します（0 は外側の非有界な面）。`,
        {walk: k, face: w.face}, [geo("周回（太線）", view, {segments: drawEdges("muted"),
          polygons: [gpoly(w.polygon.map(rn), w.area2.sign() > 0 ? "changed" : "now", "", w.area2.sign() <= 0)], points: [...points.map((p, i) => gp(rn(p), `${i}`)), ...(w.sample ? [gp(rn(w.sample), "左の点", "now")] : [])]})]));
    });
    emit("面と双対", `面 ${res.faces.length} 個（面 0 は非有界）と、辺ごとの双対辺 ${res.dual.length} 本です（橋の双対辺はループ）。`, {faces: res.faces.length, dual_edges: res.dual.length},
      [geo("頂点と辺", view, {segments: drawEdges("changed"), points: points.map((p, k) => gp(rn(p), `${k}`))}),
        table("面", ["面", "周の数", "孤立頂点", "面積"], res.faces.map((f, k) => [k, f.boundaries.length, f.isolated.join(" ") || "—", k ? String(f.area) : "（非有界）"])),
        table("双対辺", ["辺", "左の面", "右の面"], res.dual.map(d => [`e${d.primal}`, d.first, d.second]))]);
    return {steps, result: {faces: String(res.faces.length), dual_edges: String(res.dual.length), areas: res.faces.slice(1).map(f => String(f.area)).join(" ") || "なし"},
      raw: [String(res.faces.length), ...res.faces.flatMap(f => [String(f.boundaries.length), f.boundaries.map(b => b.join(",")).join(";") || "-", f.isolated.join(",") || "-", String(f.area)]), String(res.dual.length), ...res.dual.flatMap(d => [String(d.first), String(d.second)])]};
  }

  // ---- 多角形の和集合の面積 ---------------------------------------------------------------------------
  function polygonUnionArea(input) {
    const raw0 = input.polygons === undefined ? [] : input.polygons;
    const lines = (Array.isArray(raw0) ? raw0 : String(raw0).split("\n")).map(r => (Array.isArray(r) ? r.map(String) : String(r).trim().split(/\s+/).filter(Boolean))).filter(r => r.length);
    if (lines.length > 4) fail("多角形は 0〜4 行にしてください。");
    const polys = lines.map((r, i) => {
      if (r.length % 2 || r.length > 16) fail(`${i + 1} 行目は「x y」の組を 8 個までにしてください。`);
      const v = r.map(s => K.parseNumber(s, `${i + 1} 行目`, 1000));
      if (!v.every(Number.isInteger)) fail(`${i + 1} 行目は整数にしてください。`);
      return Array.from({length: v.length / 2}, (_, k) => R.of(P(v[2 * k], v[2 * k + 1])));
    });
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf(polys.flat().map(rn));
    const base = polys.map((p, k) => gpoly(p.map(rn), "", `P${k}`));
    const segments = [];
    polys.forEach(p => { if (p.length < 3 || !area2(p).sign()) return; for (let i = 0; i < p.length; ++i) if (!R.eq(p[i], p[(i + 1) % p.length])) segments.push({a: p[i], b: p[(i + 1) % p.length]}); });
    emit("辺を集める", `頂点が 3 個以上で面積が 0 でない多角形の辺 ${segments.length} 本を集めます（向きは問いません）。`, {segments: segments.length}, [geo("多角形", view, {polygons: base})]);
    const arr = arrangement(segments);
    const emb = embed(arr.vertices, arr.edges.map(e => [e.from, e.to]), false);
    const split = arr.edges.map(e => ({a: arr.vertices[e.from], b: arr.vertices[e.to]}));
    emit("arrangement と面", `交点で辺を分け（頂点 ${arr.vertices.length}・辺 ${arr.edges.length}）、平面埋め込みで面 ${emb.faces.length - 1} 個（有界）に分けます。`, {vertices: arr.vertices.length, edges: arr.edges.length, faces: emb.faces.length},
      [geo("arrangement", view, {polygons: base, segments: split.map(s => gs(rn(s.a), rn(s.b), "now")), points: arr.vertices.map(v => gp(rn(v), "", ""))})]);
    let area = q(0);
    for (let f = 1; f < emb.faces.length; ++f) {
      const face = emb.faces[f];
      let start = face.boundaries[0][0], outer = face.boundaries[0];
      for (const b of face.boundaries) { const p = b.map(h => arr.vertices[emb.half[h].from]); if (area2(p).sign() > 0) { start = b[0]; outer = b; break; } }
      const e = emb.half[start], sample = leftSample({a: arr.vertices[e.from], b: arr.vertices[e.to]}, split);
      const owner = polys.findIndex(p => rcontains(p, sample) === "inside");
      if (owner >= 0) area = area.add(face.area);
      emit(`面 ${f}`, owner >= 0 ? `外周の辺の左の点 ${rt(sample)} が P${owner} の内側なので、面積 ${face.area} を足します。` : `外周の辺の左の点 ${rt(sample)} はどの多角形の内側でもないので足しません（囲まれた隙間）。`, {face: f, area: String(area)},
        [geo("面（色付き）と調べる点", view, {polygons: [...base, gpoly(outer.map(h => rn(arr.vertices[emb.half[h].from])), owner >= 0 ? "changed" : "now")], points: [gp(rn(sample), "", "now")]})]);
    }
    emit("完了", `和集合の面積は ${area} です。`, {area: String(area)}, [geo("多角形", view, {polygons: base.map(b => ({...b, state: "changed"}))})]);
    return {steps, result: {area: String(area), approx: K.num(area.num())}, raw: [String(area)]};
  }

  // ---- 単純多角形の三角形分割（耳の切り取り） ----------------------------------------------------------------
  function triangulatePolygon(input) {
    const polygon = pointsOf(input, "polygon", "多角形", 16);
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf(polygon.map(rn));
    const labels = () => polygon.map((p, k) => gp(rn(p), `${k}`));
    let order = [];
    polygon.forEach((p, i) => { if (!order.length || !R.eq(polygon[order[order.length - 1]], p)) order.push(i); });
    if (order.length > 1 && R.eq(polygon[order[0]], polygon[order[order.length - 1]])) order.pop();
    const done = (why, out = []) => { emit("結果", why, {triangles: out.length}, [geo("多角形", view, {polygons: [gpoly(polygon.map(rn), ""), ...out.map(t => gpoly(t.map(i => rn(polygon[i])), "changed"))], points: labels()})]); return {steps, result: {triangles: out.map(t => t.join("-")).join(" ") || "なし", count: String(out.length)}, raw: [String(out.length), ...out.map(t => t.join(","))]}; };
    if (order.length < 3) return done("相異なる頂点が 3 個未満なので、三角形はありません。");
    if (order.every(i => !R.orient(polygon[order[0]], polygon[order[1]], polygon[i]))) return done("全部が一直線なので、三角形はありません。");
    for (let i = 0; i < order.length; ++i) for (let j = 0; j < i; ++j) {
      const i1 = (i + 1) % order.length, j1 = (j + 1) % order.length;
      const x = segmentIntersection(polygon[order[i]], polygon[order[i1]], polygon[order[j]], polygon[order[j1]]);
      if (!x.length) continue;
      if ((i1 === j || j1 === i) && x.length === 1) continue;
      thrown("invalid_argument", `辺 ${order[j]}→${order[j1]} と辺 ${order[i]}→${order[i1]} が交わるので単純な周ではありません`);
    }
    let changed = true;
    while (changed && order.length > 2) {
      changed = false;
      for (let i = 0; i < order.length; ++i) if (onSegment(polygon[order[(i + order.length - 1) % order.length]], polygon[order[(i + 1) % order.length]], polygon[order[i]])) { order.splice(i, 1); changed = true; break; }
    }
    if (order.length < 3) return done("一直線上の頂点を除くと 3 個未満なので、三角形はありません。");
    if (area2(order.map(i => polygon[i])).sign() < 0) order.reverse();
    const n = order.length, previous = order.map((_, i) => (i + n - 1) % n), next = order.map((_, i) => (i + 1) % n), alive = new Array(n).fill(true);
    const ear = i => {
      if (!alive[i]) return false;
      const a = polygon[order[previous[i]]], b = polygon[order[i]], c = polygon[order[next[i]]];
      if (R.orient(a, b, c) <= 0) return false;
      for (let j = 0; j < n; ++j) if (alive[j] && j !== i && j !== previous[i] && j !== next[i]) { const p = polygon[order[j]]; if (R.orient(a, b, p) >= 0 && R.orient(b, c, p) >= 0 && R.orient(c, a, p) >= 0) return false; }
      return true;
    };
    const ready = [];
    for (let i = 0; i < n; ++i) if (ear(i)) ready.push(i);
    emit("耳の候補", `一直線上の頂点を除いた ${n} 頂点を反時計回りにし、凸で他の頂点を含まない「耳」${ready.length} 個を待ち行列に入れます。`, {vertices: n, ready: ready.map(i => order[i]).join(" ")},
      [geo("多角形（◆が耳）", view, {polygons: [gpoly(order.map(i => rn(polygon[i])), "")], points: polygon.map((p, k) => gp(rn(p), `${k}`, ready.some(i => order[i] === k) ? "changed" : ""))})]);
    const out = [];
    let remaining = n;
    while (remaining > 3) {
      if (!ready.length) thrown("logic_error", "耳が見つかりません");
      const i = ready.shift();
      if (!ear(i)) continue;
      const a = previous[i], b = next[i];
      out.push([order[a], order[i], order[b]]);
      alive[i] = false; next[a] = b; previous[b] = a; --remaining;
      if (ear(a)) ready.push(a);
      if (ear(b)) ready.push(b);
      emit(`耳 ${order[i]} を切る`, `三角形 (${order[a]}, ${order[i]}, ${order[b]}) を出力し、頂点 ${order[i]} を外します。両隣を耳か調べ直します。`, {ready: ready.map(k => order[k]).join(" "), remaining},
        [geo("多角形と切り取った三角形", view, {polygons: [gpoly(order.filter((_, k) => alive[k]).map(k => rn(polygon[k])), ""), ...out.map((t, k) => gpoly(t.map(x => rn(polygon[x])), k === out.length - 1 ? "now" : "changed"))], points: labels()})]);
    }
    for (let i = 0; i < n; ++i) if (alive[i]) { out.push([order[i], order[next[i]], order[next[next[i]]]]); break; }
    return done(`三角形 ${out.length} 個（反時計回り、入力の番号）です。`, out);
  }

  // ---- Delaunay 三角形分割（挿入と Lawson の辺の反転） -----------------------------------------------------------------
  const incircle = (a, b, c, d) => {
    const [ax, ay, bx, by, cx, cy] = [a.x.sub(d.x), a.y.sub(d.y), b.x.sub(d.x), b.y.sub(d.y), c.x.sub(d.x), c.y.sub(d.y)];
    return ax.mul(ax).add(ay.mul(ay)).mul(bx.mul(cy).sub(by.mul(cx))).sub(bx.mul(bx).add(by.mul(by)).mul(ax.mul(cy).sub(ay.mul(cx)))).add(cx.mul(cx).add(cy.mul(cy)).mul(ax.mul(by).sub(ay.mul(bx)))).sign();
  };
  function delaunay(input, emit, view) {
    const points = input.slice().sort(R.cmp).filter((v, i, all) => i === 0 || !R.eq(v, all[i - 1]));
    const ids = new Map(points.map((p, i) => [rt(p), i]));
    const original = input.map(p => ids.get(rt(p)));
    const hull = rhull(points);
    const out = {vertices: points, original, triangles: [], edges: []};
    const say = (title, why, faces, active, hot) => emit && emit(title, why, {triangles: faces.filter((f, k) => active[k]).length}, [geo("点と三角形（青が今の三角形）", view, {
      polygons: faces.map((t, k) => (active[k] ? gpoly(t.map(i => rn(points[i])), hot && hot.includes(k) ? "now" : "") : null)).filter(Boolean), points: points.map((p, k) => gp(rn(p), `${k}`))})]);
    if (hull.length < 3) {
      for (let i = 1; i < points.length; ++i) out.edges.push([i - 1, i]);
      if (emit) emit("一直線", "凸包が 3 点未満（全部が一直線）なので三角形はなく、隣り合う点を辺で結びます。", {edges: out.edges.length}, [geo("点", view, {points: points.map((p, k) => gp(rn(p), `${k}`)), segments: out.edges.map(([a, b]) => gs(rn(points[a]), rn(points[b]), "changed"))})]);
      return out;
    }
    const faces = [], active = [], free = [], adjacent = new Map(), pending = new Set();
    const key = (a, b) => `${Math.min(a, b)},${Math.max(a, b)}`;
    const add = t => {
      const turn = R.orient(points[t[0]], points[t[1]], points[t[2]]);
      if (!turn) thrown("logic_error", "退化した三角形");
      if (turn < 0) t = [t[0], t[2], t[1]];
      let id;
      if (!free.length) { id = faces.length; faces.push(t); active.push(true); } else { id = free.pop(); faces[id] = t; active[id] = true; }
      for (let i = 0; i < 3; ++i) { const e = key(t[i], t[(i + 1) % 3]); if (!adjacent.has(e)) adjacent.set(e, []); adjacent.get(e).push(id); pending.add(e); }
      return id;
    };
    const remove = id => {
      active[id] = false; free.push(id);
      const t = faces[id];
      for (let i = 0; i < 3; ++i) { const e = key(t[i], t[(i + 1) % 3]), list = adjacent.get(e); list.splice(list.indexOf(id), 1); if (!list.length) { adjacent.delete(e); pending.delete(e); } }
    };
    const pairOf = e => e.split(",").map(Number);
    const legalize = () => {
      while (pending.size) {
        let e = null;
        for (const x of pending) { const [a, b] = pairOf(x); if (e === null || a < e[0] || (a === e[0] && b < e[1])) e = [a, b]; }
        const ek = `${e[0]},${e[1]}`;
        pending.delete(ek);
        const list = adjacent.get(ek);
        if (!list || list.length !== 2) continue;
        const [f, g] = list, [u, v] = e;
        let a = u, b = u;
        for (const x of faces[f]) if (x !== u && x !== v) a = x;
        for (const x of faces[g]) if (x !== u && x !== v) b = x;
        if (R.orient(points[a], points[b], points[u]) * R.orient(points[a], points[b], points[v]) >= 0) continue;
        const t = faces[f];
        if (incircle(points[t[0]], points[t[1]], points[t[2]], points[b]) <= 0) continue;
        remove(f); remove(g);
        const x = add([a, b, u]), y = add([b, a, v]);
        say(`辺 (${u}, ${v}) を反転`, `点 ${b} が三角形 (${t.join(", ")}) の外接円の内側なので、辺 (${u}, ${v}) を辺 (${a}, ${b}) に替えます。`, faces, active, [x, y]);
      }
    };
    const onHull = new Array(points.length).fill(false);
    for (const p of hull) onHull[ids.get(rt(p))] = true;
    for (let i = 1; i + 1 < hull.length; ++i) add([ids.get(rt(hull[0])), ids.get(rt(hull[i])), ids.get(rt(hull[i + 1]))]);
    say("凸包を扇形に分ける", `凸包の ${hull.length} 頂点を頂点 ${ids.get(rt(hull[0]))} からの扇形に分けます。`, faces, active, []);
    legalize();
    for (let p = 0; p < points.length; ++p) {
      if (onHull[p]) continue;
      const hit = [];
      for (let f = 0; f < faces.length; ++f) if (active[f] && [0, 1, 2].every(i => R.orient(points[faces[f][i]], points[faces[f][(i + 1) % 3]], points[p]) >= 0)) hit.push(f);
      if (!hit.length || hit.length > 2) thrown("logic_error", "点の位置が決まりません");
      const old = [];
      for (const f of hit) { old.push(faces[f]); remove(f); }
      const made = [];
      for (const t of old) for (let i = 0; i < 3; ++i) if (R.orient(points[t[i]], points[t[(i + 1) % 3]], points[p])) made.push(add([t[i], t[(i + 1) % 3], p]));
      say(`点 ${p} を挿入`, `点 ${p} を含む三角形 ${hit.length} 個${hit.length === 2 ? "（辺の上）" : ""}を消し、点 ${p} と各辺を結ぶ三角形に分けます。`, faces, active, made);
      legalize();
    }
    for (let f = 0; f < faces.length; ++f) if (active[f]) out.triangles.push(faces[f]);
    out.edges = [...adjacent.keys()].map(pairOf).sort((x, y) => x[0] - y[0] || x[1] - y[1]);
    return out;
  }
  function delaunayMode(input) {
    const pts = pointsOf(input, "points", "点", 12);
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf(pts.map(rn));
    emit("入力", "点を辞書順に並べて重複を除き、凸包の扇形から始めて内側の点を 1 つずつ挿入します。新しい辺は外接円の判定（厳密な incircle）で正しくなるまで反転します。", {points: pts.length}, [geo("点", view, {points: pts.map((p, k) => gp(rn(p), `P${k}`))})]);
    const d = delaunay(pts, emit, view);
    emit("結果", `頂点 ${d.vertices.length}・三角形 ${d.triangles.length}・辺 ${d.edges.length}。`, {vertices: d.vertices.length, triangles: d.triangles.length, edges: d.edges.length},
      [geo("Delaunay 三角形分割", view, {polygons: d.triangles.map(t => gpoly(t.map(i => rn(d.vertices[i])), "changed")), segments: d.edges.map(([a, b]) => gs(rn(d.vertices[a]), rn(d.vertices[b]), "")), points: d.vertices.map((p, k) => gp(rn(p), `${k}`))}),
        table("三角形（反時計回り）", ["番号", "頂点"], d.triangles.map((t, k) => [k, t.join(", ")]))]);
    return {steps, result: {vertices: String(d.vertices.length), triangles: String(d.triangles.length), edges: String(d.edges.length)},
      raw: [String(d.vertices.length), d.original.join(","), String(d.triangles.length), ...d.triangles.map(t => t.join(",")), String(d.edges.length), ...d.edges.map(e => e.join(","))]};
  }

  // ---- Voronoi 図（Delaunay の双対）と矩形で切った領域 -------------------------------------------------------------------
  function circumcenter(a, b, c) {
    const u = R.sub(b, a), v = R.sub(c, a), d = R.cross(u, v).mul(q(2));
    if (!d.sign()) thrown("domain_error", "3 点が一直線です");
    const uu = R.dot(u, u), vv = R.dot(v, v);
    return R.add(a, {x: v.y.mul(uu).sub(u.y.mul(vv)).div(d), y: u.x.mul(vv).sub(v.x.mul(uu)).div(d)});
  }
  function voronoi(input) {
    const pts = pointsOf(input, "points", "点", 10);
    const [lx, ly] = K.intNumbers(input, "lower", 2, "左下", {limit: 1000}), [ux, uy] = K.intNumbers(input, "upper", 2, "右上", {limit: 1000});
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf([...pts.map(rn), P(lx, ly), P(ux, uy)]);
    const d = delaunay(pts, null, view);
    const sites = d.vertices;
    const sitePts = () => sites.map((p, k) => gp(rn(p), `${k}`));
    emit("Delaunay 三角形分割", `点を辞書順に並べた ${sites.length} 個のサイトで Delaunay 三角形分割（三角形 ${d.triangles.length}・辺 ${d.edges.length}）を作ります。Voronoi の辺は Delaunay の辺の双対です。`, {triangles: d.triangles.length},
      [geo("サイトと Delaunay 三角形分割", view, {segments: d.edges.map(([a, b]) => gs(rn(sites[a]), rn(sites[b]), "dashed")), points: sitePts()})]);
    const faces = new Map(), centers = [];
    d.triangles.forEach((t, f) => { centers.push(circumcenter(sites[t[0]], sites[t[1]], sites[t[2]])); for (let j = 0; j < 3; ++j) { const k = `${Math.min(t[j], t[(j + 1) % 3])},${Math.max(t[j], t[(j + 1) % 3])}`; if (!faces.has(k)) faces.set(k, []); faces.get(k).push([f, j]); } });
    const edges = [];
    for (const [u, v] of d.edges) {
      const adj = faces.get(`${u},${v}`) || [];
      if (!adj.length) { const delta = R.sub(sites[v], sites[u]); edges.push({kind: "line", origin: R.div(R.add(sites[u], sites[v]), q(2)), direction: {x: delta.y.neg(), y: delta.x}, u, v}); }
      else if (adj.length === 1) { const [f, j] = adj[0], t = d.triangles[f], delta = R.sub(sites[t[(j + 1) % 3]], sites[t[j]]); edges.push({kind: "ray", origin: centers[f], direction: {x: delta.y, y: delta.x.neg()}, u, v}); }
      else { const a = centers[adj[0][0]], b = centers[adj[1][0]]; if (!R.eq(a, b)) edges.push({kind: "segment", origin: a, direction: R.sub(b, a), u, v}); }
    }
    const edgeShape = (e, state) => {
      const o = rn(e.origin), dir = rn(e.direction);
      if (e.kind === "segment") return {segments: [gs(o, P(o.x + dir.x, o.y + dir.y), state)]};
      if (e.kind === "line") return {lines: [{x1: o.x, y1: o.y, x2: o.x + dir.x, y2: o.y + dir.y, state}]};
      const len = 4 * Math.max(ux - lx, uy - ly, 1) / Math.hypot(dir.x, dir.y);
      return {segments: [gs(o, P(o.x + dir.x * len, o.y + dir.y * len), state)]};
    };
    const merged = list => list.reduce((acc, s) => ({segments: acc.segments.concat(s.segments || []), lines: acc.lines.concat(s.lines || [])}), {segments: [], lines: []});
    emit("Voronoi の辺", `Delaunay の辺ごとに、両側の三角形の外心を結ぶ線分・片側だけなら外心からの半直線・三角形が無ければ垂直二等分線（直線）にします。${edges.length} 本。`, {edges: edges.length},
      [geo("Voronoi 図（点線は Delaunay）", view, {...merged(edges.map(e => edgeShape(e, "changed"))), points: [...sitePts(), ...centers.map(c => gp(rn(c), "", "muted"))]}),
        table("辺", ["種類", "origin", "direction", "サイト"], edges.map(e => [e.kind, rt(e.origin), rt(e.direction), `${e.u}, ${e.v}`]))]);
    if (lx > ux || ly > uy) thrown("invalid_argument", "切り取る矩形の左下と右上が逆です");
    const adjacency = sites.map(() => []);
    for (const [a, b] of d.edges) { adjacency[a].push(b); adjacency[b].push(a); }
    const cells = sites.map((s, i) => {
      let cell = rhull([P(lx, ly), P(ux, ly), P(ux, uy), P(lx, uy)].map(R.of));
      for (const j of adjacency[i]) { const dd = R.sub(sites[j], sites[i]), middle = R.div(R.add(sites[j], sites[i]), q(2)); cell = rcut(cell, middle, {x: dd.y.neg(), y: dd.x}); }
      emit(`サイト ${i} の領域`, `矩形 [${lx}, ${ux}] × [${ly}, ${uy}] を、Delaunay で隣り合うサイト ${adjacency[i].join("・") || "なし"} との垂直二等分線で切り、サイト ${i} に近い側を残します。`, {site: i, vertices: cell.length},
        [geo("切り取った領域", view, {polygons: [gpoly([P(lx, ly), P(ux, ly), P(ux, uy), P(lx, uy)], "dashed"), gpoly(cell.map(rn), "changed")], points: sites.map((p, k) => gp(rn(p), `${k}`, k === i ? "now" : ""))})]);
      return cell;
    });
    let area = q(0);
    for (const c of cells) area = area.add(area2(c).abs().div(q(2)));
    return {steps, result: {edges: String(edges.length), cells: String(cells.length), area: String(area)},
      raw: [String(edges.length), ...edges.flatMap(e => [e.kind, String(e.origin.x), String(e.origin.y), String(e.direction.x), String(e.direction.y), String(e.u), String(e.v)]), String(cells.length), ...cells.map(c => c.map(p => `${p.x},${p.y}`).join(";") || "-")]};
  }

  const MODELS = {segment_arrangement: segmentArrangement, planar_embedding: planarEmbedding, polygon_union_area: polygonUnionArea, polygon_triangulation: triangulatePolygon,
    delaunay: delaunayMode, voronoi};
  const api = {MODES: Object.keys(MODELS), arrangement, embed, delaunay, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGStructures = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
