// 計算幾何の円の図解 7 件（geometry_extensions・b_21_25 から移した）。C++ の floating 版のヘッダ
// （minimum_enclosing_circle.hpp・circle_intersection.hpp・circle_tangents.hpp・triangle_centers.hpp・circle_area.hpp）と
// 同じ式・同じ順で計算する（long double の代わりに double）。最小包含円のシャッフルは std::mt19937_64 と std::shuffle を再現する。
//
//   CGCircles.run(id, input) → {steps, result, raw}
//   raw は C++ の出力と比べるための値の列（数は Number のまま、検証で相対誤差を見て比べる）。
(function (root) {
  "use strict";
  const K = (typeof module !== "undefined" && module.exports) ? require("./kernel.js") : root.CGKernel;
  const {fail, thrown, recorder, table, vars, limited, fin, P, add, sub, mul, div, dot, cross, cross3, norm2, dist2, dist, less, almostEqual,
    projection, checkLine, checkCircle, num, pt, circleText, rows, numbers, epsilonOf, viewOf, geo, gp, gs, gc, gpoly, mt19937_64, shuffle} = K;
  const PI = Math.acos(-1), TAU = 2 * PI;
  const circleOf = (input, key, name) => { const [x, y, r] = numbers(input, key, 3, name); return checkCircle(P(x, y), r); };
  const pointOf = (input, key, name) => { const [x, y] = numbers(input, key, 2, name); return P(x, y); };

  // ---- 最小包含円 ---------------------------------------------------------------------------------
  const contains = (c, p, t) => t.sign(fin(dist2(c.c, p) - fin(c.r * c.r))) <= 0;
  const diameter = (a, b) => { const c = add(a, div(sub(b, a), 2)); return {c, r: dist(a, c)}; };
  function throughThree(a, b, c) {
    const u = sub(b, a), v = sub(c, a), d = fin(2 * cross(u, v));
    if (!d) {
      let result = diameter(a, b);
      for (const candidate of [diameter(a, c), diameter(b, c)]) if (candidate.r > result.r) result = candidate;
      return result;
    }
    const uu = norm2(u), vv = norm2(v);
    const offset = P(fin(fin(fin(v.y * uu) - fin(u.y * vv)) / d), fin(fin(fin(u.x * vv) - fin(v.x * uu)) / d));
    const center = add(a, offset);
    return {c: center, r: dist(center, a)};
  }
  function minimumEnclosingCircle(input) {
    const pts = rows(input, "points", 2, 16, "点").map(([x, y]) => P(x, y));
    const seedText = String(input.seed === undefined || input.seed === "" ? "20261018" : input.seed).trim();
    if (!/^\d+$/.test(seedText) || BigInt(seedText) > (1n << 64n) - 1n) fail("seed は 0〜2^64 − 1 の整数にしてください。");
    const t = epsilonOf(input);
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const view = viewOf(pts);
    if (!pts.length) {
      emit("空の入力", "点が無いので nullopt を返します。", {result: "nullopt"}, [geo("点", view, {})]);
      return {steps, result: {circle: "nullopt"}, raw: ["nullopt"]};
    }
    const order = shuffle(pts.map((p, i) => i), mt19937_64(BigInt(seedText)));
    const q = order.map(i => pts[i]);
    const label = k => `${k}（P${order[k]}）`;
    const figure = (c, hot) => geo("点（シャッフル後の番号、かっこ内は入力の番号）と今の円", view,
      {points: q.map((p, k) => gp(p, String(k), hot.includes(k) ? "now" : "")), circles: [gc(c, "changed")]});
    let circle = {c: q[0], r: 0};
    emit("固定 seed でシャッフル", `std::mt19937_64(${seedText}) で std::shuffle し、この順に点を足します。最初の円は点 0 だけの円（半径 0）です。`,
      {order: order.join(" "), circle: circleText(circle)}, [figure(circle, [0]), table("シャッフル後の順", ["番号", "入力の番号", "座標"], q.map((p, k) => [k, `P${order[k]}`, pt(p)]))]);
    for (let i = 0; i < q.length; ++i) {
      if (contains(circle, q[i], t)) continue;
      circle = {c: q[i], r: 0};
      emit(`点 ${label(i)} が外：点 ${i} を周に`, `点 ${i} は今の円の外なので、点 ${i} を必ず周に通る円を作り直します（まず点 ${i} だけの円）。`, {i, circle: circleText(circle)}, [figure(circle, [i])]);
      for (let j = 0; j < i; ++j) {
        if (contains(circle, q[j], t)) continue;
        circle = diameter(q[i], q[j]);
        emit(`点 ${label(j)} も外：2 点を直径に`, `点 ${i} と点 ${j} を直径の両端とする円にします。`, {i, j, circle: circleText(circle)}, [figure(circle, [i, j])]);
        for (let k = 0; k < j; ++k) {
          if (contains(circle, q[k], t)) continue;
          circle = throughThree(q[i], q[j], q[k]);
          emit(`点 ${label(k)} も外：3 点を通る円`, `点 ${i}・${j}・${k} を通る円（3 点が一直線なら 3 つの直径円の最大）にします。`, {i, j, k, circle: circleText(circle)}, [figure(circle, [i, j, k])]);
        }
      }
    }
    emit("完了", "すべての点が円の内側か周上（EPS 込み）です。", {circle: circleText(circle)}, [figure(circle, [])]);
    return {steps, result: {center: pt(circle.c), radius: num(circle.r), order: order.join(" ")}, raw: [circle.c.x, circle.c.y, circle.r]};
  }

  // ---- 円と円・円と直線の交点 -------------------------------------------------------------------------
  function circleCircle(a, b, t, note) {
    const delta = sub(b.c, a.c), d = dist(a.c, b.c);
    note("中心の距離", {d: num(d)}, null, `d = |c₂ − c₁| = ${num(d)} です。EPS 込みで 0・r₁ + r₂・|r₁ − r₂| と比べ、同心か・離れているか・片方が内側かを調べます。`);
    if (!t.sign(d)) {
      if (t.sign(fin(a.r - b.r))) return note("同心で半径が違う", {}, {coincident: false, points: []});
      if (!a.r && !b.r) return note("同じ点の円（半径 0）", {}, {coincident: false, points: [a.c]});
      return note("同じ円（coincident）", {}, {coincident: true, points: []});
    }
    if (t.sign(fin(d - fin(a.r + b.r))) > 0) return note("離れている（d > r₁ + r₂）", {}, {coincident: false, points: []});
    if (t.sign(fin(d - Math.abs(fin(a.r - b.r)))) < 0) return note("片方が内側（d < |r₁ − r₂|）", {}, {coincident: false, points: []});
    const along = fin(fin(fin(a.r * a.r) - fin(b.r * b.r) + fin(d * d)) / fin(2 * d));
    const height2 = fin(fin(a.r * a.r) - fin(along * along));
    note("中心線上の足と高さ²", {along: num(along), height2: num(height2)}, null, `中心線上で A の中心から along = (r₁² − r₂² + d²) / (2d) = ${num(along)} の点が交点の中点で、高さ² = r₁² − along² = ${num(height2)} です。`);
    if (t.sign(height2) < 0) return note("高さ² < 0", {}, {coincident: false, points: []});
    const unit = div(delta, d), center = add(a.c, mul(unit, along));
    if (t.sign(height2) === 0) return note("接する（高さ 0）", {}, {coincident: false, points: [center]});
    const offset = mul(P(-unit.y, unit.x), fin(Math.sqrt(height2)));
    const points = [sub(center, offset), add(center, offset)].sort((p, q) => (less(p, q) ? -1 : less(q, p) ? 1 : 0));
    return note("2 交点（x, y の辞書順）", {}, {coincident: false, points});
  }
  function circleLine(c, l, t, note) {
    const center = projection(l, c.c);
    const height2 = fin(fin(c.r * c.r) - dist2(center, c.c));
    note("中心から直線への垂線の足と高さ²", {foot: pt(center), height2: num(height2)}, null, `円の中心を直線へ射影した点 ${pt(center)} が交点の中点で、高さ² = r² − 距離² = ${num(height2)} です。`);
    if (t.sign(height2) < 0) return note("交わらない（高さ² < 0）", {}, {coincident: false, points: []});
    if (t.sign(height2) === 0) return note("接する（高さ 0）", {}, {coincident: false, points: [center]});
    const direction = sub(l.b, l.a), norm = fin(Math.sqrt(norm2(direction)));
    if (!norm) thrown("domain_error", "直線の向きが 0 になりました");
    const offset = mul(direction, fin(Math.sqrt(height2) / norm));
    const points = [sub(center, offset), add(center, offset)].sort((p, q) => (less(p, q) ? -1 : less(q, p) ? 1 : 0));
    return note("2 交点（x, y の辞書順）", {}, {coincident: false, points});
  }
  function circleIntersection(input) {
    const kind = input.kind === "line" ? "line" : "circles", t = epsilonOf(input), a = circleOf(input, "a", "円 A");
    const b = kind === "circles" ? circleOf(input, "b", "円 B") : null;
    let line = null;
    if (kind === "line") { const [x1, y1, x2, y2] = numbers(input, "line", 4, "直線"); line = checkLine(P(x1, y1), P(x2, y2)); }
    const {steps, emit} = recorder();
    const view = viewOf(kind === "circles" ? [a, b] : [a, line.a, line.b]);
    const shapes = kind === "circles" ? {circles: [gc(a, "", "A"), gc(b, "", "B")]} : {circles: [gc(a, "", "A")], lines: [gs(line.a, line.b, "", "直線")]};
    let found = [];
    const note = (title, state, ret, detail) => {
      emit(title, ret ? `${ret.coincident ? "coincident = true（交点は無数）" : `交点 ${ret.points.length} 個`}です。` : detail, state,
        [geo(kind === "circles" ? "2 つの円と交点" : "円・直線と交点", view, {...shapes, points: (ret ? ret.points : found).map((p, k) => gp(p, `交点${k}`, "changed"))})]);
      if (ret) found = ret.points;
      return ret;
    };
    const res = kind === "circles" ? circleCircle(a, b, t, note) : circleLine(a, line, t, note);
    return {steps, result: {coincident: String(res.coincident), points: res.points.length ? res.points.map(p => pt(p)).join(" ") : "なし"},
      raw: [res.coincident ? 1 : 0, res.points.length, ...res.points.flatMap(p => [p.x, p.y])]};
  }

  // ---- 共通接線 --------------------------------------------------------------------------------------
  function commonTangents(a, b, t, emit, figure) {
    const delta = sub(b.c, a.c), d = dist(a.c, b.c);
    if (!d) {
      emit("中心が一致", `中心が同じなので接線はありません（半径も同じなら infinite = true）。`, {d: 0, infinite: String(a.r === b.r)}, [figure([])]);
      return {infinite: a.r === b.r, lines: []};
    }
    const u = div(delta, d), out = [];
    for (const side of [1, -1]) {
      const h = fin((a.r - side * b.r) / d);
      if (t.sign(Math.abs(h) - 1) > 0) {
        emit(side === 1 ? "外接線：無し" : "内接線：無し", `h = (r₁ ${side === 1 ? "−" : "+"} r₂) / d = ${num(h)} で |h| > 1 なので、この組の接線はありません。`, {side, h: num(h)}, [figure(out)]);
        continue;
      }
      const bounded = Math.min(1, Math.max(-1, h)), height = Math.sqrt(Math.max(0, 1 - bounded * bounded));
      for (const direction of [1, -1]) {
        const n = add(mul(u, bounded), mul(P(-u.y, u.x), direction * height));
        const p = add(a.c, mul(n, a.r)), q = add(b.c, mul(n, side * b.r));
        let normal = n, offset = fin(dot(n, a.c) + a.r);
        if (normal.x < 0 || (normal.x === 0 && normal.y < 0)) { normal = mul(normal, -1); offset = -offset; }
        const duplicate = out.some(l => almostEqual(l.normal, normal, t) && !t.sign(l.offset - offset));
        if (!duplicate) out.push({normal, offset, first: p, second: q});
        emit(`${side === 1 ? "外接線" : "内接線"}（向き ${direction > 0 ? "+" : "−"}）`, duplicate ? "すでにある接線と同じ（EPS 込み）なので足しません。" : `単位法線 n = ${pt(normal)}、n·x = ${num(offset)} を足します。接点は ${pt(p)} と ${pt(q)}。`,
          {side, direction, h: num(h), normal: pt(normal), offset: num(offset), duplicate: String(duplicate)}, [figure(out, {first: p, second: q, normal})]);
      }
    }
    out.sort((x, y) => (x.normal.x !== y.normal.x || x.normal.y !== y.normal.y ? (less(x.normal, y.normal) ? -1 : 1) : x.offset < y.offset ? -1 : x.offset > y.offset ? 1 : 0));
    return {infinite: false, lines: out};
  }
  function circleTangents(input) {
    const kind = input.kind === "point" ? "point" : "circles", t = epsilonOf(input);
    let a, b;
    if (kind === "circles") { a = circleOf(input, "a", "円 A"); b = circleOf(input, "b", "円 B"); } else { b = circleOf(input, "a", "円"); a = checkCircle(pointOf(input, "point", "点"), 0); }
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const view = viewOf([a, b]);
    const tangentLine = (l, state) => { const dir = P(-l.normal.y, l.normal.x); return {x1: l.first.x, y1: l.first.y, x2: l.first.x + dir.x, y2: l.first.y + dir.y, state}; };
    const figure = (lines, now) => geo(kind === "circles" ? "2 つの円と接線" : "点と円と接線", view, {
      circles: [gc(a, kind === "point" ? "muted" : "", kind === "point" ? "" : "A"), gc(b, "", kind === "point" ? "円" : "B")],
      lines: [...lines.map(l => tangentLine(l, "changed")), ...(now ? [tangentLine(now, "now")] : [])],
      points: [...(kind === "point" ? [gp(a.c, "点", "")] : []), ...lines.flatMap(l => [gp(l.first, "", "changed"), gp(l.second, "", "changed")]), ...(now ? [gp(now.first, "", "now"), gp(now.second, "", "now")] : [])]});
    const res = commonTangents(a, b, t, emit, figure);
    emit("完了", `接線 ${res.lines.length} 本を法線、offset の順に並べました。${res.infinite ? "同じ円なので infinite = true。" : ""}`, {infinite: String(res.infinite), lines: res.lines.length},
      [figure(res.lines), table("接線（n·x = offset）", ["番号", "単位法線 n", "offset", "接点（1 つ目の円）", "接点（2 つ目の円）"], res.lines.map((l, k) => [k, pt(l.normal), num(l.offset), pt(l.first), pt(l.second)]))]);
    return {steps, result: {infinite: String(res.infinite), lines: String(res.lines.length), tangents: res.lines.map(l => `${pt(l.normal)}·x = ${num(l.offset)}`).join("、") || "なし"},
      raw: [res.infinite ? 1 : 0, res.lines.length, ...res.lines.flatMap(l => [l.normal.x, l.normal.y, l.offset, l.first.x, l.first.y, l.second.x, l.second.y])]};
  }

  // ---- 三角形の中心 ----------------------------------------------------------------------------------
  function triangleCenters(input) {
    const a = pointOf(input, "a", "頂点 a"), b = pointOf(input, "b", "頂点 b"), c = pointOf(input, "c", "頂点 c"), t = epsilonOf(input);
    const {steps, emit} = recorder();
    const tri = [a, b, c], base = {polygons: [gpoly(tri, "")], points: [gp(a, "a"), gp(b, "b"), gp(c, "c")]};
    const det = cross3(a, b, c);
    if (!t.sign(det)) {
      emit("退化した三角形", `外積 ${num(det)} が EPS 以下なので nullopt を返します。`, {det: num(det), result: "nullopt"}, [geo("三角形", viewOf(tri), base)]);
      return {steps, result: {centers: "nullopt"}, raw: ["nullopt"]};
    }
    const ab = dist(a, b), bc = dist(b, c), ca = dist(c, a), perimeter = fin(ab + bc + ca);
    const center = add(add(a, mul(sub(b, a), ca / perimeter)), mul(sub(c, a), ab / perimeter));
    const outer = throughThree(a, b, c), inner = checkCircle(center, fin(Math.abs(det) / perimeter));
    const centroid = add(add(a, div(sub(b, a), 3)), div(sub(c, a), 3));
    const ortho = add(add(a, sub(b, outer.c)), sub(c, outer.c));
    const view = viewOf([...tri, outer, ortho]);
    emit("外接円", "3 点を通る円（through_three）。", {det: num(det), circumcircle: circleText(outer)}, [geo("三角形と外接円", view, {...base, circles: [gc(outer, "changed", "外接円")], points: [...base.points, gp(outer.c, "外心", "changed")]})]);
    emit("内接円", `内心 = (a·|bc| + b·|ca| + c·|ab|) / 周長、半径 = |外積| / 周長（周長 ${num(perimeter)}）。`, {perimeter: num(perimeter), incircle: circleText(inner)},
      [geo("三角形と内接円", view, {...base, circles: [gc(outer, "muted"), gc(inner, "changed", "内接円")], points: [...base.points, gp(inner.c, "内心", "changed")]})]);
    emit("重心と垂心", "重心 = a + (b − a)/3 + (c − a)/3、垂心 = a + (b − 外心) + (c − 外心)。", {centroid: pt(centroid), orthocenter: pt(ortho)},
      [geo("4 つの中心", view, {...base, circles: [gc(outer, "muted"), gc(inner, "muted")],
        points: [...base.points, gp(outer.c, "外心", ""), gp(inner.c, "内心", ""), gp(centroid, "重心", "changed"), gp(ortho, "垂心", "changed")]})]);
    return {steps, result: {circumcircle: circleText(outer), incircle: circleText(inner), centroid: pt(centroid), orthocenter: pt(ortho)},
      raw: [outer.c.x, outer.c.y, outer.r, inner.c.x, inner.c.y, inner.r, centroid.x, centroid.y, ortho.x, ortho.y]};
  }

  // ---- 円と多角形の共通部分の面積 -----------------------------------------------------------------------
  function circlePolygonArea(input) {
    const circle = circleOf(input, "circle", "円"), poly = rows(input, "polygon", 2, 16, "多角形").map(([x, y]) => P(x, y));
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const view = viewOf([circle, ...poly]), base = {circles: [gc(circle, "")], polygons: [gpoly(poly, "")]};
    if (!circle.r || poly.length < 3) {
      emit("面積 0", circle.r ? "頂点が 3 個未満なので 0 です。" : "半径 0 なので 0 です。", {area: 0}, [geo("円と多角形", view, base)]);
      return {steps, result: {area: "0", area_over_pi: "0"}, raw: [0]};
    }
    const r2 = fin(circle.r * circle.r);
    let sum = 0;
    emit("境界の積分", "各辺を円との交点で区切り、中心から見た符号付きの面積（円の内側は三角形、外側は扇形）を足します。向きによらず最後に絶対値の半分をとります。", {r2: num(r2), sum: 0}, [geo("円と多角形", view, base)]);
    for (let i = 0; i < poly.length; ++i) {
      const a = sub(poly[i], circle.c), b = sub(poly[(i + 1) % poly.length], circle.c), v = sub(b, a), vv = norm2(v);
      if (!vv) { emit(`辺 ${i}：長さ 0`, "同じ点が続くので飛ばします。", {i}, [geo("円と多角形", view, base)]); continue; }
      const ts = [0, 1], middle = fin(-dot(a, v) / vv), closest = add(a, mul(v, middle)), height2 = fin((r2 - norm2(closest)) / vv);
      if (height2 > 0) { const h = Math.sqrt(height2); for (const q of [middle - h, middle + h]) if (q > 0 && q < 1) ts.push(q); }
      ts.sort((x, y) => x - y);
      const pieces = [];
      for (let j = 1; j < ts.length; ++j) {
        const p = add(a, mul(v, ts[j - 1])), q = add(a, mul(v, ts[j])), mid = add(a, mul(v, (ts[j - 1] + ts[j]) / 2));
        // 直線が開いた円板を通らない（height2 ≤ 0、接する辺など）なら区間は円の外側
        const inside = height2 > 0 && norm2(mid) <= r2, part = inside ? cross(p, q) : fin(r2 * Math.atan2(cross(p, q), dot(p, q)));
        sum = fin(sum + part);
        pieces.push({p: add(p, circle.c), q: add(q, circle.c), inside, part});
      }
      emit(`辺 ${i}`, `t = ${ts.map(x => num(x, 5)).join(", ")} で ${pieces.length} 区間に分け、${pieces.map(s => (s.inside ? "三角形" : "扇形")).join("・")}を足します。`, {i, sum: num(sum)},
        [geo("円と多角形（太線がこの辺の区間）", view, {...base, segments: pieces.flatMap(s => [gs(s.p, s.q, s.inside ? "now" : "changed"), gs(circle.c, s.p, "dashed"), gs(circle.c, s.q, "dashed")])}),
          table("区間", ["区間", "始点", "終点", "種類", "符号付き 2 倍面積"], pieces.map((s, k) => [k, pt(s.p), pt(s.q), s.inside ? "円の内側：外積" : "円の外側：r²·角度", num(s.part)]))]);
    }
    const area = Math.abs(sum) / 2;
    emit("完了", `|和| / 2 = ${num(area)}（= ${num(area / PI)} π）。`, {sum: num(sum), area: num(area)}, [geo("円と多角形", view, base)]);
    return {steps, result: {area: num(area), area_over_pi: num(area / PI)}, raw: [area]};
  }

  // ---- 2 円の共通部分の面積 ------------------------------------------------------------------------------
  function circleIntersectionArea(input) {
    const a = circleOf(input, "a", "円 A"), b = circleOf(input, "b", "円 B");
    const {steps, emit} = recorder();
    const view = viewOf([a, b]), base = {circles: [gc(a, "", "A"), gc(b, "", "B")]};
    const r = a.r, s = b.r, d = dist(a.c, b.c);
    let area, why;
    if (!r || !s || d >= fin(r + s)) { area = 0; why = !r || !s ? "半径 0 の円があるので 0。" : "d ≥ r₁ + r₂ なので重ならず 0。"; }
    else if (d <= Math.abs(r - s)) { area = fin(PI * Math.min(r, s) * Math.min(r, s)); why = "d ≤ |r₁ − r₂| なので小さい円が丸ごと入り、π·min(r)²。"; }
    else {
      const x = Math.min(1, Math.max(-1, fin(fin(fin(r * r) - fin(s * s) + fin(d * d)) / fin(2 * d * r))));
      const y = Math.min(1, Math.max(-1, fin(fin(fin(s * s) - fin(r * r) + fin(d * d)) / fin(2 * d * s))));
      const sa = r * r * (Math.acos(x) - x * Math.sqrt(Math.max(0, 1 - x * x))), sb = s * s * (Math.acos(y) - y * Math.sqrt(Math.max(0, 1 - y * y)));
      area = Math.max(0, fin(sa + sb));
      why = `弦で切った 2 つの弓形の和。cos α = ${num(x)}、cos β = ${num(y)}。弓形 ${num(sa)}・${num(sb)}（それぞれ r²(α − sin α cos α)）。`;
    }
    emit("中心の距離", `d = ${num(d)}、r₁ = ${num(r)}、r₂ = ${num(s)}。`, {d: num(d)}, [geo("2 つの円", view, base)]);
    emit("面積", why, {area: num(area)}, [geo("2 つの円（共通部分の面積）", view, {circles: [gc(a, "changed", "A"), gc(b, "changed", "B")]})]);
    return {steps, result: {area: num(area), area_over_pi: num(area / PI)}, raw: [area]};
  }

  // ---- 円の和集合の面積 ------------------------------------------------------------------------------------
  function circleUnionArea(input) {
    const circles = rows(input, "circles", 3, 10, "円").map(([x, y, r]) => checkCircle(P(x, y), r));
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    const view = viewOf(circles);
    const origin = circles.length ? circles[0].c : P(0, 0);
    let total = 0;
    const base = hot => circles.map((c, k) => gc(c, k === hot ? "now" : "", `C${k}`));
    emit("見えている弧の積分", "各円の周のうち、他の円に覆われていない弧（反時計回り）について ½∮(x dy − y dx) を足します（積分は最初の円の中心を原点にずらして行います）。", {total: 0}, [geo("円", view, {circles: base(-1)})]);
    for (let i = 0; i < circles.length; ++i) {
      const a = circles[i];
      if (!a.r) { emit(`C${i}：半径 0`, "面積に寄与しないので飛ばします。", {i}, [geo("円", view, {circles: base(i)})]); continue; }
      let hidden = null;
      const covered = [];
      for (let j = 0; j < circles.length && !hidden; ++j) {
        if (i === j) continue;
        const b = circles[j];
        if (!b.r) continue;
        const d = dist(a.c, b.c);
        if (a.c.x === b.c.x && a.c.y === b.c.y && a.r === b.r) { if (j < i) hidden = `C${j} と同じ円（前のものだけ数える）`; continue; }
        if (fin(d + a.r) <= b.r) { hidden = `C${j} の内側`; break; }
        if (d >= fin(a.r + b.r) || fin(d + b.r) <= a.r) continue;
        const ratio = Math.min(1, Math.max(-1, fin(fin(fin(d * d) + fin(a.r * a.r) - fin(b.r * b.r)) / fin(2 * d * a.r))));
        const half = Math.acos(ratio);
        let angle = Math.atan2(b.c.y - a.c.y, b.c.x - a.c.x);
        if (angle < 0) angle += TAU;
        const l = angle - half, r = angle + half;
        if (l < 0) { covered.push([l + TAU, TAU]); covered.push([0, r]); } else if (r > TAU) { covered.push([l, TAU]); covered.push([0, r - TAU]); } else covered.push([l, r]);
      }
      if (hidden) { emit(`C${i}：隠れる`, `${hidden}なので、周は全部覆われます。`, {i, total: num(total)}, [geo("円", view, {circles: base(i)})]); continue; }
      covered.sort((x, y) => x[0] - y[0] || x[1] - y[1]);
      let end = 0;
      const arcs = [];
      const arc = (l, r) => {
        if (l === 0 && r === TAU) { total = fin(total + PI * a.r * a.r); arcs.push([l, r, PI * a.r * a.r]); return; }
        const center = sub(a.c, origin);
        const integral = fin(a.r * a.r * (r - l) + a.r * (center.x * (Math.sin(r) - Math.sin(l)) - center.y * (Math.cos(r) - Math.cos(l))));
        total = fin(total + integral / 2);
        arcs.push([l, r, integral / 2]);
      };
      for (const p of covered) { if (p[0] > end) arc(end, p[0]); end = Math.max(end, p[1]); }
      if (end < TAU) arc(end, TAU);
      const deg = x => `${num(x * 180 / PI, 5)}°`;
      emit(`C${i}：見えている弧 ${arcs.length} 本`, `覆われた角度の区間 ${covered.length} 個を並べ、隙間の弧を積分します。`, {i, total: num(total)},
        [geo("円（青が今の円）", view, {circles: base(i), points: arcs.flatMap(([l, r]) => [gp(P(a.c.x + a.r * Math.cos(l), a.c.y + a.r * Math.sin(l)), "", "changed"), gp(P(a.c.x + a.r * Math.cos(r), a.c.y + a.r * Math.sin(r)), "", "changed")])}),
          table("見えている弧", ["始め", "終わり", "½∮(x dy − y dx)"], arcs.map(([l, r, v]) => [deg(l), deg(r), num(v)])),
          table("覆われた区間", ["始め", "終わり"], covered.map(([l, r]) => [deg(l), deg(r)]), {place: "details"})]);
    }
    const area = Math.max(0, total);
    emit("完了", `和集合の面積 = ${num(area)}（= ${num(area / PI)} π）。`, {total: num(area)}, [geo("円", view, {circles: circles.map((c, k) => gc(c, "changed", `C${k}`))})]);
    return {steps, result: {area: num(area), area_over_pi: num(area / PI)}, raw: [area]};
  }

  const MODELS = {minimum_enclosing_circle: minimumEnclosingCircle, circle_intersection: circleIntersection, circle_tangents: circleTangents,
    triangle_centers: triangleCenters, circle_polygon_area: circlePolygonArea, circle_intersection_area: circleIntersectionArea, circle_union_area: circleUnionArea};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGCircles = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
