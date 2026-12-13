// 計算幾何の凸包・多角形の図解 8 件（b_21_25・geometry_extensions から移した）。それぞれ C++ の
// convex_layers.hpp・minkowski_sum.hpp・farthest_pair.hpp・pick.hpp・half_plane_intersection.hpp（exact 版）と
// polygon_centroid.hpp・convex_polygon_intersection.hpp（rational 版）・convex_farthest_neighbors.hpp と同じ手順で計算する。
// 整数座標は |座標| ≤ 10^6 なので外積・距離² は Number で厳密。分数になる値は BigInt の既約分数（kernel.js の Q）で持つ。
//
//   CGHulls.run(id, input) → {steps, result, raw}
(function (root) {
  "use strict";
  const K = (typeof module !== "undefined" && module.exports) ? require("./kernel.js") : root.CGKernel;
  const {fail, thrown, recorder, table, vars, limited, P, Q, q, R, exactHull, iturn, icmp, ieq, intRows, intNumbers, num, viewOf, geo, gp, gs, gpoly} = K;
  const ipt = p => `(${p.x}, ${p.y})`;
  const icross = (a, b, c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  const idist2 = (a, b) => (a.x - b.x) ** 2 + (a.y - b.y) ** 2;
  const pointsOf = (input, key, name, max = 16) => intRows(input, key, 2, max, name).map(([x, y]) => P(x, y));
  const rnum = p => R.num(p);

  // ---- 凸包の層 -------------------------------------------------------------------------------
  function convexLayers(input) {
    const pts = pointsOf(input, "points", "点");
    const {steps, emit} = recorder(), view = viewOf(pts);
    const layer = new Array(pts.length).fill(null);
    let active = pts.map((p, i) => i), depth = 0;
    const figure = boundary => geo("点（ラベルは層の番号）", view, {points: pts.map((p, i) => gp(p, layer[i] === null ? `P${i}` : `P${i}:${layer[i]}`, layer[i] === depth ? "changed" : layer[i] === null ? "" : "muted")),
      polygons: boundary ? [gpoly(boundary, "changed")] : []});
    emit("入力", "残っている点の凸包（辺の上の点も含める）の境界の点を 1 層として取り除き、点が無くなるまで繰り返します。同じ座標の点は同じ層です。", {points: pts.length}, [figure(null)]);
    while (active.length) {
      const boundary = exactHull(active.map(i => pts[i]), true), set = new Set(boundary.map(p => `${p.x},${p.y}`)), next = [];
      for (const i of active) { if (set.has(`${pts[i].x},${pts[i].y}`)) layer[i] = depth; else next.push(i); }
      emit(`層 ${depth}`, `凸包（共線の点を残す）の境界の ${boundary.length} 点（${active.length - next.length} 個の入力点）を層 ${depth} にします。`, {depth, removed: active.length - next.length, remaining: next.length}, [figure(boundary)]);
      active = next; ++depth;
    }
    return {steps, result: {layers: layer.join(" ") || "なし", depth: String(depth)}, raw: layer.map(String)};
  }

  // ---- Minkowski 和 -------------------------------------------------------------------------------
  function minkowskiSum(input) {
    const A0 = pointsOf(input, "a", "A の点", 10), B0 = pointsOf(input, "b", "B の点", 10);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    let a = exactHull(A0), b = exactHull(B0);
    const allSums = A0.flatMap(x => B0.map(y => P(x.x + y.x, x.y + y.y)));
    const view = viewOf([...A0, ...B0, ...allSums, P(0, 0)]);
    const shapes = extra => ({polygons: [gpoly(a, "", "A"), gpoly(b, "", "B"), ...(extra || [])]});
    emit("2 つの凸包", `A と B を strict な CCW 凸包にします（${a.length} 点・${b.length} 点）。`, {a: a.length, b: b.length}, [geo("A・B の凸包", view, shapes())]);
    if (!a.length || !b.length) {
      emit("空", "どちらかが空なので空を返します。", {}, [geo("A・B の凸包", view, shapes())]);
      return {steps, result: {sum: "なし", size: "0"}, raw: ["0"]};
    }
    let sum;
    if (a.length < 3 || b.length < 3) {
      const all = a.flatMap(x => b.map(y => P(x.x + y.x, x.y + y.y)));
      sum = exactHull(all);
      emit("点・線分を含む和", "どちらかが 3 点未満なので、全組の和の凸包をとります。", {pairs: all.length}, [geo("和", view, {...shapes([gpoly(sum, "changed", "A+B")]), points: all.map(p => gp(p, "", "muted"))})]);
    } else {
      const low = (x, y) => (x.y !== y.y ? x.y < y.y : x.x < y.x);
      const rotateLow = h => { let k = 0; for (let i = 1; i < h.length; ++i) if (low(h[i], h[k])) k = i; return h.slice(k).concat(h.slice(0, k)); };
      a = rotateLow(a); b = rotateLow(b);
      const n = a.length, m = b.length;
      let i = 0, j = 0, current = P(a[0].x + b[0].x, a[0].y + b[0].y);
      const chain = [current];
      emit("最も下の点から", "両方の凸包を y 最小（同じなら x 最小）の点から始め、a[0] + b[0] から辺を偏角の順に足していきます。", {current: ipt(current)}, [geo("和の折れ線", view, shapes([gpoly(chain, "now", "", true)]))]);
      while (i < n || j < m) {
        const u = i < n ? P(a[(i + 1) % n].x - a[i].x, a[(i + 1) % n].y - a[i].y) : P(0, 0), v = j < m ? P(b[(j + 1) % m].x - b[j].x, b[(j + 1) % m].y - b[j].y) : P(0, 0);
        const turn = i < n && j < m ? Math.sign(u.x * v.y - u.y * v.x) : 0;
        const takeA = i < n && (j === m || turn >= 0), takeB = j < m && (i === n || turn <= 0);
        if (takeA) { current = P(current.x + u.x, current.y + u.y); ++i; }
        if (takeB) { current = P(current.x + v.x, current.y + v.y); ++j; }
        chain.push(current);
        emit(`辺を足す（${takeA && takeB ? "A と B の辺（平行）" : takeA ? "A の辺" : "B の辺"}）`, `外積 cross(u, v) = ${u.x * v.y - u.y * v.x} の符号で、偏角の小さい方の辺を進みます。`, {i, j, current: ipt(current)},
          [geo("和の折れ線", view, shapes([gpoly(chain, "now", "", true)]))]);
      }
      if (chain.length > 1 && ieq(chain[0], chain[chain.length - 1])) chain.pop();
      sum = exactHull(chain);
    }
    emit("結果", `和の凸包（strict・CCW）は ${sum.length} 点です。`, {size: sum.length}, [geo("A + B", view, shapes([gpoly(sum, "changed", "A+B")])), table("A + B の頂点", ["番号", "座標"], sum.map((p, k) => [k, ipt(p)]))]);
    return {steps, result: {sum: sum.map(ipt).join(" "), size: String(sum.length)}, raw: [String(sum.length), ...sum.flatMap(p => [String(p.x), String(p.y)])]};
  }

  // ---- 最遠点対（凸包 + 回転キャリパー） -----------------------------------------------------------------
  function diameterOf(p, emit, figure) {
    if (!p.length) return null;
    if (p.length === 1) return {d: 0, first: 0, second: 0};
    let best = {d: idist2(p[0], p[1]), first: 0, second: 1};
    const update = (a, b) => { if (a === b) return; const d = idist2(p[a], p[b]); if (d > best.d) { if (a > b) [a, b] = [b, a]; best = {d, first: a, second: b}; } };
    if (p.length === 2) return best;
    const n = p.length;
    for (let i = 0, j = 1; i < n; ++i) {
      const next = (i + 1) % n, area = at => Math.abs(icross(p[i], p[next], p[at]));
      while (area((j + 1) % n) > area(j)) j = (j + 1) % n;
      update(i, j); update(next, j);
      if (area((j + 1) % n) === area(j)) { update(i, (j + 1) % n); update(next, (j + 1) % n); }
      if (emit) emit(`辺 ${i}→${next} の対蹠点 ${j}`, "辺に対する三角形の面積が増える間、反対側の頂点を進め、両端との距離² で最大を更新します（同じ面積の次の頂点も候補）。",
        {i, j, best: best.d, pair: `${best.first}, ${best.second}`}, [figure([gs(p[i], p[next], "now"), gs(p[i], p[j], "dashed"), gs(p[next], p[j], "dashed"), gs(p[best.first], p[best.second], "changed")])]);
    }
    return best;
  }
  function farthestPair(input) {
    const pts = pointsOf(input, "points", "点");
    const {steps, emit: raw} = recorder(), emit = limited(raw), view = viewOf(pts);
    const hull = exactHull(pts);
    const figure = segs => geo("点と凸包（ラベルは凸包の番号）", view, {points: pts.map(p => gp(p, "", "muted")).concat(hull.map((p, k) => gp(p, `h${k}`, ""))), polygons: [gpoly(hull, "")], segments: segs});
    emit("凸包", `strict な凸包（${hull.length} 頂点）の上で回転キャリパーを回します。`, {hull: hull.length}, [figure([])]);
    const best = diameterOf(hull, emit, figure);
    if (!best) {
      emit("空", "点が無いので nullopt です。", {}, [figure([])]);
      return {steps, result: {pair: "nullopt"}, raw: ["nullopt"]};
    }
    const find = h => pts.findIndex(p => ieq(p, hull[h]));
    const first = find(best.first), second = find(best.second);
    emit("結果", `凸包の頂点 ${best.first}・${best.second} を、入力で最初に現れる添字 ${first}・${second} に戻します。`, {squared_distance: best.d, first, second},
      [figure([gs(hull[best.first], hull[best.second], "changed")])]);
    return {steps, result: {squared_distance: String(best.d), first: String(first), second: String(second)}, raw: [String(best.d), String(first), String(second)]};
  }

  // ---- Pick の定理 ---------------------------------------------------------------------------------------
  function pick(input) {
    let poly = pointsOf(input, "polygon", "多角形", 20);
    const {steps, emit} = recorder(), view = viewOf(poly);
    if (poly.length > 1 && ieq(poly[0], poly[poly.length - 1])) poly = poly.slice(0, -1);
    if (poly.length < 3) thrown("invalid_argument", "頂点が 3 個未満です");
    let area = 0;
    for (let i = 1; i + 1 < poly.length; ++i) area += icross(poly[0], poly[i], poly[i + 1]);
    area = Math.abs(area);
    if (!area) thrown("domain_error", "面積が 0 です");
    const base = {polygons: [gpoly(poly, "")], points: poly.map((p, k) => gp(p, `${k}`))};
    emit("2 倍の面積", `2S = |Σ 外積| = ${area}。`, {area2: area}, [geo("多角形", view, base)]);
    let boundary = 0;
    const edges = [];
    for (let i = 0; i < poly.length; ++i) {
      const u = poly[i], v = poly[(i + 1) % poly.length];
      let dx = Math.abs(v.x - u.x), dy = Math.abs(v.y - u.y);
      while (dy) { const next = dx % dy; dx = dy; dy = next; }
      boundary += dx;
      edges.push([`${i}→${(i + 1) % poly.length}`, `${Math.abs(v.x - u.x)}, ${Math.abs(v.y - u.y)}`, dx, boundary]);
    }
    emit("境界の格子点", "各辺の格子点は gcd(|dx|, |dy|) 個（始点を含み終点を含まない）。", {boundary}, [geo("多角形", view, base), table("辺", ["辺", "|dx|, |dy|", "gcd", "累計 B"], edges)]);
    const twice = area - boundary + 2;
    if (twice < 0 || twice % 2) thrown("domain_error", `2I = 2S − B + 2 = ${twice} が負か奇数です（自己交差など）`);
    emit("Pick の定理", `S = I + B/2 − 1 より I = (2S − B + 2) / 2 = ${twice / 2}。`, {interior: twice / 2, boundary}, [geo("多角形", view, {...base, polygons: [gpoly(poly, "changed")]})]);
    return {steps, result: {interior: String(twice / 2), boundary: String(boundary)}, raw: [String(twice / 2), String(boundary)]};
  }

  // ---- 半平面の共通部分（明示的な境界矩形の中、exact 版） ----------------------------------------------------
  function exactCut(p, line) {
    if (!p.length) return [];
    const a = R.of(line.a), d = R.sub(R.of(line.b), a), side = x => R.cross(d, R.sub(x, a)), out = [];
    const append = x => { if (!out.length || !R.eq(out[out.length - 1], x)) out.push(x); };
    for (let i = 0; i < p.length; ++i) {
      const u = p[i], v = p[(i + 1) % p.length], s = side(u), t = side(v);
      if (s.sign() >= 0) append(u);
      if (s.sign() * t.sign() < 0) append(R.add(u, R.mul(R.sub(v, u), s.div(s.sub(t)))));
    }
    if (out.length > 1 && R.eq(out[0], out[out.length - 1])) out.pop();
    return out;
  }
  const rationalArea = p => { let s = q(0); for (let i = 1; i + 1 < p.length; ++i) s = s.add(R.cross(R.sub(p[i], p[0]), R.sub(p[i + 1], p[0]))); return s.abs().div(q(2)); };
  function halfPlaneIntersection(input) {
    const lines = intRows(input, "lines", 4, 10, "半平面", {limit: 1000}).map(([x1, y1, x2, y2]) => ({a: P(x1, y1), b: P(x2, y2)}));
    const [lx, ly] = intNumbers(input, "lower", 2, "左下", {limit: 1000}), [ux, uy] = intNumbers(input, "upper", 2, "右上", {limit: 1000});
    if (ux < lx || uy < ly) thrown("invalid_argument", "境界矩形の左下と右上が逆です");
    const {steps, emit} = recorder();
    const view = viewOf([P(lx, ly), P(ux, uy)]);
    let poly = [];
    for (const c of [P(lx, ly), P(ux, ly), P(ux, uy), P(lx, uy)]) { const r = R.of(c); if (!poly.length || !R.eq(poly[poly.length - 1], r)) poly.push(r); }
    if (poly.length > 1 && R.eq(poly[0], poly[poly.length - 1])) poly.pop();
    const figure = (now, done) => geo("境界矩形・半平面（実線が今の直線）と共通部分", view, {polygons: [gpoly(poly.map(rnum), "changed")],
      lines: lines.map((l, k) => ({x1: l.a.x, y1: l.a.y, x2: l.b.x, y2: l.b.y, state: k === now ? "now" : k < done ? "muted" : "dashed", label: `L${k}`}))});
    emit("境界矩形", `[${lx}, ${ux}] × [${ly}, ${uy}] から始めます（重なる角は 1 つにまとめます）。`, {vertices: poly.length}, [figure(-1, 0)]);
    lines.forEach((l, k) => {
      if (ieq(l.a, l.b)) thrown("invalid_argument", `半平面 L${k} の 2 点が同じです`);
      poly = exactCut(poly, l);
      emit(`L${k} で切る`, `有向直線 ${ipt(l.a)}→${ipt(l.b)} の左側（境界込み）を残します（convex_polygon_cut）。頂点 ${poly.length} 個。`, {k, vertices: poly.length},
        [figure(k, k + 1), table("頂点", ["番号", "座標"], poly.map((p, i) => [i, R.text(p)]))]);
    });
    const area = rationalArea(poly);
    return {steps, result: {vertices: poly.map(R.text).join(" ") || "なし", area: String(area)}, raw: [String(poly.length), ...poly.flatMap(p => [String(p.x), String(p.y)]), String(area)]};
  }

  // ---- 多角形の重心（rational 版） ----------------------------------------------------------------------------
  function polygonCentroid(input) {
    const poly = pointsOf(input, "polygon", "多角形", 20), rp = poly.map(R.of);
    const {steps, emit: raw} = recorder(), emit = limited(raw), view = viewOf(poly);
    let area = q(0), sum = R.of(P(0, 0));
    const base = {polygons: [gpoly(poly, "")], points: poly.map((p, k) => gp(p, `${k}`))};
    emit("入力", "辺ごとに w = cross(a, b) を面積へ、(a + b)·w を和へ足します（原点を頂点にした三角形の符号付き面積の 2 倍とその重心の 3 倍）。", {}, [geo("多角形", view, base)]);
    for (let i = 0; i < rp.length; ++i) {
      const a = rp[i], b = rp[(i + 1) % rp.length], w = R.cross(a, b);
      area = area.add(w); sum = R.add(sum, R.mul(R.add(a, b), w));
      emit(`辺 ${i}`, `w = ${w}。`, {w: String(w), area: String(area), sum: R.text(sum)}, [geo("多角形（三角形は原点と辺）", view, {...base, polygons: [gpoly(poly, ""), gpoly([P(0, 0), poly[i], poly[(i + 1) % poly.length]], w.sign() >= 0 ? "now" : "changed")]})]);
    }
    if (!area.sign()) {
      emit("面積 0", "Σ w = 0 なので nullopt です。", {area: "0"}, [geo("多角形", view, base)]);
      return {steps, result: {centroid: "nullopt"}, raw: ["nullopt"]};
    }
    const c = R.div(sum, area.mul(q(3)));
    emit("重心", `和 / (3·Σw) = ${R.text(c)}。`, {centroid: R.text(c)}, [geo("多角形と重心", view, {...base, points: [...base.points, gp(rnum(c), "重心", "changed")]})]);
    return {steps, result: {centroid: R.text(c), approx: `(${num(c.x.num())}, ${num(c.y.num())})`}, raw: [String(c.x), String(c.y)]};
  }

  // ---- 凸多角形の共通部分（rational 版） ---------------------------------------------------------------------------
  function rhull(points) {
    const p = [...points].sort(R.cmp).filter((v, i, all) => i === 0 || !R.eq(v, all[i - 1]));
    if (p.length < 3) return p;
    const out = [];
    for (const v of p) { while (out.length > 1 && R.orient(out[out.length - 2], out[out.length - 1], v) <= 0) out.pop(); out.push(v); }
    const lower = out.length;
    for (let i = p.length - 1; i-- > 0;) { while (out.length > lower && R.orient(out[out.length - 2], out[out.length - 1], p[i]) <= 0) out.pop(); out.push(p[i]); }
    out.pop();
    return out;
  }
  const onSegment = (a, b, p) => !R.orient(a, b, p) && R.dot(R.sub(p, a), R.sub(p, b)).sign() <= 0;
  function rcontains(p, x) {
    let inside = false;
    for (let i = 0; i < p.length; ++i) {
      const a = p[i], b = p[(i + 1) % p.length];
      if (onSegment(a, b, x)) return "boundary";
      if ((a.y.cmp(x.y) > 0) !== (b.y.cmp(x.y) > 0) && (R.orient(a, b, x) > 0) === (b.y.cmp(a.y) > 0)) inside = !inside;
    }
    return inside ? "inside" : "outside";
  }
  function segmentIntersection(a0, a1, b0, b1) {
    const u = R.sub(a1, a0), v = R.sub(b1, b0), d = R.cross(u, v);
    if (d.sign()) {
      const t = R.cross(R.sub(b0, a0), v).div(d), s = R.cross(R.sub(b0, a0), u).div(d);
      return t.sign() >= 0 && t.cmp(q(1)) <= 0 && s.sign() >= 0 && s.cmp(q(1)) <= 0 ? [R.add(a0, R.mul(u, t))] : [];
    }
    let out = [a0, a1, b0, b1].filter(p => onSegment(a0, a1, p) && onSegment(b0, b1, p)).sort(R.cmp).filter((v, i, all) => i === 0 || !R.eq(v, all[i - 1]));
    if (out.length > 2) out = [out[0], out[out.length - 1]];
    return out;
  }
  function rcut(p, origin, direction) {
    if (!direction.x.sign() && !direction.y.sign()) thrown("invalid_argument", "切る向きが 0 です");
    let out = [];
    for (let i = 0; i < p.length; ++i) {
      const a = p[i], b = p[(i + 1) % p.length], u = R.cross(direction, R.sub(a, origin)), v = R.cross(direction, R.sub(b, origin));
      if (u.sign() >= 0) out.push(a);
      if (u.sign() * v.sign() < 0) out.push(R.add(a, R.mul(R.sub(b, a), u.div(u.sub(v)))));
    }
    out = out.filter((v, i, all) => i === 0 || !R.eq(v, all[i - 1]));
    if (out.length > 1 && R.eq(out[0], out[out.length - 1])) out.pop();
    return out;
  }
  function convexPolygonIntersection(input) {
    const A0 = pointsOf(input, "a", "A の点", 12), B0 = pointsOf(input, "b", "B の点", 12);
    const {steps, emit} = recorder(), view = viewOf([...A0, ...B0]);
    let a = rhull(A0.map(R.of)), b = rhull(B0.map(R.of));
    const figure = (res, cut) => geo("A・B の凸包と共通部分", view, {polygons: [gpoly(a.map(rnum), "", "A"), gpoly(b.map(rnum), "", "B"), ...(res ? [gpoly(res.map(rnum), "changed")] : [])],
      lines: cut ? [{...gs(rnum(cut[0]), rnum(cut[1]), "now")}] : []});
    emit("凸包", `A・B を凸包にします（${a.length} 点・${b.length} 点）。`, {a: a.length, b: b.length}, [figure(null)]);
    let result;
    if (!a.length || !b.length) result = [];
    else if (b.length < 3) {
      if (a.length < b.length) [a, b] = [b, a];
      const candidates = [];
      for (const p of b) if (rcontains(a, p) !== "outside") candidates.push(p);
      for (const p of a) if (rcontains(b, p) !== "outside") candidates.push(p);
      for (let i = 0; i < a.length; ++i) for (let j = 0; j < b.length; ++j) candidates.push(...segmentIntersection(a[i], a[(i + 1) % a.length], b[j], b[(j + 1) % b.length]));
      result = rhull(candidates);
      emit("点・線分を含む場合", "B が 3 点未満（必要なら A と入れ替え）なので、相手に含まれる頂点と辺どうしの交点を集めて凸包をとります。", {candidates: candidates.length}, [figure(result)]);
    } else {
      let cur = a;
      for (let i = 0; i < b.length && cur.length; ++i) {
        const origin = b[i], next = b[(i + 1) % b.length];
        cur = rcut(cur, origin, R.sub(next, origin));
        emit(`B の辺 ${i} で切る`, `辺 ${R.text(origin)}→${R.text(next)} の左側（境界込み）を残します。頂点 ${cur.length} 個。`, {i, vertices: cur.length}, [figure(cur, [origin, next])]);
      }
      result = rhull(cur);
    }
    let area = q(0);
    for (let i = 0; i < result.length; ++i) area = area.add(R.cross(result[i], result[(i + 1) % result.length]));
    area = area.abs().div(q(2));
    emit("結果", `共通部分の凸包は ${result.length} 点、面積 ${area}。`, {size: result.length, area: String(area)}, [figure(result), table("頂点", ["番号", "座標"], result.map((p, k) => [k, R.text(p)]))]);
    return {steps, result: {vertices: result.map(R.text).join(" ") || "なし", size: String(result.length), area: String(area)}, raw: [String(result.length), ...result.flatMap(p => [String(p.x), String(p.y)])]};
  }

  // ---- 凸多角形の全頂点の最遠点 ---------------------------------------------------------------------------------
  function convexFarthestNeighbors(input) {
    const pts = pointsOf(input, "vertices", "頂点", 16);
    const {steps, emit: raw} = recorder(), emit = limited(raw), view = viewOf(pts);
    const hull = exactHull(pts), n = hull.length;
    if (n !== pts.length) thrown("invalid_argument", "頂点は相異なる strict な凸位置にしてください");
    if (!n) { emit("空", "頂点が無いので空です。", {}, [geo("頂点", view, {})]); return {steps, result: {neighbors: "なし"}, raw: []}; }
    const ids = new Map(pts.map((p, i) => [`${p.x},${p.y}`, i])), id = p => ids.get(`${p.x},${p.y}`);
    const far = new Array(n).fill(null);
    const figure = (mid, best) => geo("凸包の頂点（ラベルは凸包の番号）と最遠点", view, {polygons: [gpoly(hull, "")], points: hull.map((p, k) => gp(p, `h${k}`, k === mid ? "now" : "")),
      segments: [...far.map((f, k) => (f === null || k === mid ? null : gs(hull[k], hull[f], "muted"))).filter(Boolean), ...(mid !== undefined ? [gs(hull[mid], hull[best], "changed")] : [])]});
    let anchor = 0;
    for (let j = 1; j < n; ++j) if (idist2(hull[0], hull[j]) >= idist2(hull[0], hull[anchor])) anchor = j;
    far[0] = anchor;
    emit("頂点 0 の最遠点", `凸包の頂点 0 から最も遠い頂点（同じ距離なら後ろ）は ${anchor}。以降は最遠点の番号が単調に進むことを使い、分割統治で探す範囲を狭めます。`, {anchor}, [figure(0, anchor)]);
    const search = (l, r, low, high) => {
      if (l >= r) return;
      const mid = l + Math.floor((r - l) / 2), begin = Math.max(low, mid), end = Math.min(high, mid + n - 1);
      let best = begin;
      for (let j = begin + 1; j <= end; ++j) if (idist2(hull[mid], hull[j % n]) >= idist2(hull[mid], hull[best % n])) best = j;
      far[mid] = best % n;
      emit(`頂点 ${mid}`, `候補 ${begin % n}〜${end % n}（巡回）から最も遠い ${best % n}（距離² ${idist2(hull[mid], hull[best % n])}）。左右の半分は探す範囲を ${best % n} で分けます。`, {l, r, mid, low, high, best: best % n}, [figure(mid, best % n)]);
      search(l, mid, low, best);
      search(mid + 1, r, best, high);
    };
    search(1, n, anchor, anchor + n);
    const out = new Array(n);
    for (let i = 0; i < n; ++i) out[id(hull[i])] = {index: id(hull[far[i]]), d: idist2(hull[i], hull[far[i]])};
    emit("結果", "入力の順に、最遠の頂点の添字と距離² を返します。", {}, [figure(), table("最遠点", ["頂点（入力）", "最遠の頂点", "距離²"], out.map((o, i) => [i, o.index, o.d]))]);
    return {steps, result: {neighbors: out.map(o => `${o.index}`).join(" "), squared_distances: out.map(o => o.d).join(" ")}, raw: out.flatMap(o => [String(o.index), String(o.d)])};
  }

  const MODELS = {convex_layers: convexLayers, minkowski_sum: minkowskiSum, farthest_pair: farthestPair, pick, half_plane_intersection: halfPlaneIntersection,
    polygon_centroid: polygonCentroid, convex_polygon_intersection: convexPolygonIntersection, convex_farthest_neighbors: convexFarthestNeighbors};
  const api = {MODES: Object.keys(MODELS), rhull, rcut, rcontains, segmentIntersection, onSegment, exactCut, rationalArea, diameterOf, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGHulls = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
