// 計算幾何の領域の図解 5 件（geometry_extensions から移した）。C++ の rectangle_union.hpp（長方形の和集合の面積・周長）・
// origin_rectangle_union.hpp・rational_lattice.hpp（rational 版）・triangle_point_count.hpp と同じ手順で計算する。
// 長方形の走査は被覆数の区間木（CoverTree）を同じ形で持ち、三角形の点数は Kd 木を libstdc++ の std::nth_element と同じ手順で作る
// （../offline_query/variants_model.js の nthElement）。格子点の数は BigInt の floor sum で数える。
//
//   CGRegions.run(id, input) → {steps, result, raw}
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const K = node ? require("./kernel.js") : root.CGKernel;
  const nthElement = (node ? require("../offline_query/variants_model.js") : root.OfflineQueryVariants).nthElement;
  const {fail, thrown, recorder, table, vars, limited, P, Q, q, R, intRows, num, viewOf, geo, gp, gs, gpoly} = K;
  const ipt = p => `(${p.x}, ${p.y})`;

  // ---- 長方形の和集合（面積と周長を同じ走査で） -------------------------------------------------------
  function rectangleMeasure(id, input) {
    const rects = intRows(input, "rectangles", 4, 10, "長方形");
    const {steps, emit: raw} = recorder(), emit = limited(raw);
    for (const [x1, y1, x2, y2] of rects) if (x1 > x2 || y1 > y2) thrown("invalid_argument", `長方形 (${x1}, ${y1}, ${x2}, ${y2}) の向きが逆です`);
    const view = viewOf(rects.flatMap(([x1, y1, x2, y2]) => [P(x1, y1), P(x2, y2)]));
    const shapes = rects.map(([x1, y1, x2, y2], k) => gpoly([P(x1, y1), P(x2, y1), P(x2, y2), P(x1, y2)], "", `R${k}`));
    const events = [], ys = [];
    rects.forEach(([x1, y1, x2, y2], k) => {
      if (x1 === x2 || y1 === y2) return;
      events.push({x: x1, y1, y2, delta: 1, k}, {x: x2, y1, y2, delta: -1, k});
      ys.push(y1, y2);
    });
    const which = id === "rectangle_area" ? "面積" : "周長";
    if (!events.length) {
      emit("空", "幅か高さが 0 の長方形は面積にも周長にも寄与しないので、0 です。", {area: 0, perimeter: 0}, [geo("長方形", view, {polygons: shapes})]);
      return {steps, result: {area: "0", perimeter: "0"}, raw: ["0"]};
    }
    const Y = [...new Set(ys)].sort((a, b) => a - b);
    events.sort((a, b) => (a.x !== b.x ? a.x - b.x : b.delta - a.delta) || a.k - b.k);
    const tree = Array.from({length: 4 * Y.length}, () => ({cover: 0, components: 0, left: false, right: false, length: 0}));
    const add = (ql, qr, delta, v, l, r) => {
      if (qr <= l || r <= ql) return;
      if (ql <= l && r <= qr) tree[v].cover += delta;
      else { const m = l + Math.floor((r - l) / 2); add(ql, qr, delta, 2 * v, l, m); add(ql, qr, delta, 2 * v + 1, m, r); }
      const n = tree[v];
      if (n.cover) { n.length = Y[r] - Y[l]; n.components = 1; n.left = n.right = true; }
      else if (r - l === 1) { n.length = 0; n.components = 0; n.left = n.right = false; }
      else { const a = tree[2 * v], b = tree[2 * v + 1]; n.length = a.length + b.length; n.components = a.components + b.components - (a.right && b.left ? 1 : 0); n.left = a.left; n.right = b.right; }
    };
    const covered = (v, l, r, out) => { if (tree[v].cover) { if (out.length && out[out.length - 1][1] === Y[l]) out[out.length - 1][1] = Y[r]; else out.push([Y[l], Y[r]]); } else if (r - l > 1) { const m = l + Math.floor((r - l) / 2); covered(2 * v, l, m, out); covered(2 * v + 1, m, r, out); } return out; };
    let area = 0, perimeter = 0, previous = events[0].x;
    emit("走査の準備", `y 座標 ${Y.length} 個を圧縮し、x の小さい順（同じ x では始まりを先）に辺のイベント ${events.length} 個を処理します。被覆の区間木は、覆われた長さと連結成分の数（縦の辺の本数 / 2）を持ちます。`,
      {ys: Y.join(" "), events: events.length}, [geo("長方形", view, {polygons: shapes})]);
    for (const e of events) {
      const dx = e.x - previous;
      area += tree[1].length * dx;
      perimeter += 2 * tree[1].components * dx;
      const before = tree[1].length;
      const l = Y.indexOf(e.y1), r = Y.indexOf(e.y2);
      add(l, r, e.delta, 1, 0, Y.length - 1);
      perimeter += Math.abs(tree[1].length - before);
      previous = e.x;
      const segs = covered(1, 0, Y.length - 1, []).map(([a, b]) => gs(P(e.x, a), P(e.x, b), "now"));
      emit(`x = ${e.x}：R${e.k} の${e.delta > 0 ? "左辺（始まり）" : "右辺（終わり）"}`, `前のイベントからの幅 ${dx} の帯に覆われた長さ × 幅を面積へ、2 × 成分数 × 幅（横の辺）を周長へ足し、区間 [${e.y1}, ${e.y2}] に ${e.delta > 0 ? "+1" : "−1"} してから、覆われた長さの変化 |${tree[1].length} − ${before}|（縦の辺）を周長へ足します。`,
        {x: e.x, length: tree[1].length, components: tree[1].components, area, perimeter},
        [geo("長方形と走査線（青が覆われた区間）", view, {polygons: shapes.map((s, k) => (k === e.k ? {...s, state: "changed"} : s)), lines: [{x1: e.x, y1: 0, x2: e.x, y2: 1, state: "dashed"}], segments: segs}),
          vars("区間木の根", [["覆われた長さ", tree[1].length], ["連結成分", tree[1].components], ["面積", area], ["周長", perimeter]])]);
    }
    emit("完了", `${which}は ${id === "rectangle_area" ? area : perimeter} です（閉じた長方形の和集合）。`, {area, perimeter}, [geo("長方形", view, {polygons: shapes.map(s => ({...s, state: "changed"}))})]);
    return {steps, result: {area: String(area), perimeter: String(perimeter)}, raw: [String(id === "rectangle_area" ? area : perimeter)]};
  }

  // ---- 原点を共有する長方形の和集合（増分） --------------------------------------------------------------------
  function originRectangleUnion(input) {
    const ops = intRows(input, "rectangles", 2, 12, "長方形");
    const {steps, emit} = recorder();
    const view = viewOf([P(0, 0), ...ops.map(([x, y]) => P(Math.max(x, 0), Math.max(y, 0)))]);
    const corners = [];
    let area = 0;
    const contribution = k => (corners[k][0] - (k === 0 ? 0 : corners[k - 1][0])) * corners[k][1];
    const shape = () => { if (!corners.length) return []; const pts = [P(0, 0), P(0, corners[0][1])]; corners.forEach(([x, y], k) => { pts.push(P(x, y)); pts.push(P(x, k + 1 < corners.length ? corners[k + 1][1] : 0)); }); return pts; };
    const figure = (x, y) => geo("和集合（スカイライン）と今の長方形", view, {polygons: [gpoly(shape(), "changed"), ...(x !== undefined ? [gpoly([P(0, 0), P(x, 0), P(x, y), P(0, y)], "now")] : [])],
      points: corners.map(([cx, cy]) => gp(P(cx, cy), `(${cx}, ${cy})`))});
    emit("空", "角（x が増えると y が減る）を std::map で持ち、面積を差分で更新します。", {area: 0}, [figure()]);
    const areas = [];
    ops.forEach(([x, y], i) => {
      if (x < 0 || y < 0) thrown("invalid_argument", `insert(${x}, ${y})：座標は 0 以上にしてください`);
      let why;
      if (!x || !y) why = "幅か高さが 0 なので変わりません。";
      else {
        let k = corners.findIndex(c => c[0] >= x);
        if (k < 0) k = corners.length;
        if (k < corners.length && corners[k][1] >= y) why = `角 (${corners[k][0]}, ${corners[k][1]}) に覆われるので変わりません。`;
        else {
          if (k < corners.length) area -= contribution(k);
          if (k < corners.length && corners[k][0] === x) { if (k + 1 < corners.length) area -= contribution(k + 1); corners.splice(k, 1); }
          let removed = 0;
          while (k > 0) { if (corners[k - 1][1] > y) break; area -= contribution(k - 1); corners.splice(k - 1, 1); --k; ++removed; }
          corners.splice(k, 0, [x, y]);
          area += contribution(k);
          if (k + 1 < corners.length) area += contribution(k + 1);
          why = `覆われる角 ${removed} 個を消して角 (${x}, ${y}) を入れ、前後の寄与（幅 × 高さ）を差し替えます。`;
        }
      }
      areas.push(area);
      emit(`insert(${x}, ${y})`, why, {area, skyline: corners.map(c => `(${c[0]}, ${c[1]})`).join(" ")}, [figure(x, y)], i);
    });
    return {steps, result: {areas: areas.join(" ") || "なし", skyline: corners.map(c => `(${c[0]}, ${c[1]})`).join(" ") || "なし"}, raw: areas.map(String)};
  }

  // ---- 有理数の凸領域の格子点と整数凸包（rational 版） ------------------------------------------------------------
  const floorQ = x => { let d = x.n / x.d; if (x.n % x.d < 0n) d -= 1n; return d; };
  const ceilQ = x => -floorQ(x.neg());
  const floorDiv = (a, b) => { const d = a / b, r = a % b; return d - (r < 0n ? 1n : 0n); };
  function floorSum(n, m, a, b) {
    let result = 0n;
    for (;;) {
      const qa = floorDiv(a, m), qb = floorDiv(b, m);
      result += qa * n * (n - 1n) / 2n + qb * n;
      a -= qa * m; b -= qb * m;
      const maximum = a * n + b;
      if (maximum < m) return result;
      n = maximum / m; b = maximum % m;
      [a, m] = [m, a];
    }
  }
  const at = (line, x) => line.slope.mul(q(x)).add(line.intercept);
  const sumLine = (line, l, r) => {
    const a = line.slope.n * line.intercept.d, b = line.intercept.n * line.slope.d, m = line.slope.d * line.intercept.d;
    return floorSum(r - l + 1n, m, a, a * l + b);
  };
  function slabs(p) {
    if (!p.length) return [];
    const xs = p.map(v => v.x).sort((a, b) => a.cmp(b)).filter((v, i, all) => i === 0 || !v.eq(all[i - 1]));
    const out = [];
    for (let k = 1; k < xs.length; ++k) {
      const left = ceilQ(xs[k - 1]), right = ceilQ(xs[k]) - 1n;
      if (left > right) continue;
      const middle = xs[k - 1].add(xs[k]).div(q(2));
      let have = false, low = null, high = null;
      for (let i = 0; i < p.length; ++i) {
        const a = p[i], b = p[(i + 1) % p.length];
        const lo = a.x.cmp(b.x) < 0 ? a.x : b.x, hi = a.x.cmp(b.x) < 0 ? b.x : a.x;
        if (a.x.eq(b.x) || middle.cmp(lo) <= 0 || middle.cmp(hi) >= 0) continue;
        const slope = b.y.sub(a.y).div(b.x.sub(a.x)), line = {slope, intercept: a.y.sub(slope.mul(a.x))};
        const value = slope.mul(middle).add(line.intercept);
        if (!have || value.cmp(low.slope.mul(middle).add(low.intercept)) < 0) low = line;
        if (!have || value.cmp(high.slope.mul(middle).add(high.intercept)) > 0) high = line;
        have = true;
      }
      if (have) out.push({l: left, r: right, lower: low, upper: high});
    }
    const lastX = xs[xs.length - 1], last = floorQ(lastX);
    if (q(last).eq(lastX)) {
      let have = false, lo = null, hi = null;
      for (const v of p) if (v.x.eq(lastX)) { if (!have || v.y.cmp(lo) < 0) lo = v.y; if (!have || v.y.cmp(hi) > 0) hi = v.y; have = true; }
      out.push({l: last, r: last, lower: {slope: q(0), intercept: lo}, upper: {slope: q(0), intercept: hi}});
    }
    return out;
  }
  function rationalOf(s, name) {
    const t = String(s).trim();
    const m = /^([-+]?\d+)(?:\/(\d+))?$/.exec(t);
    if (!m) fail(`${name}は整数か分数（p/q）にしてください（「${t}」）。`);
    if (m[2] !== undefined && BigInt(m[2]) === 0n) fail(`${name}の分母が 0 です。`);
    const v = q(BigInt(m[1]), BigInt(m[2] || 1));
    if (v.abs().cmp(q(100)) > 0) fail(`${name}は絶対値 100 以下にしてください。`);
    return v;
  }
  function rationalLattice(input) {
    const raw = input.vertices === undefined ? [] : input.vertices;
    const list = (Array.isArray(raw) ? raw : String(raw).split("\n")).map(r => (Array.isArray(r) ? r.map(String) : String(r).trim().split(/\s+/).filter(Boolean))).filter(r => r.length);
    if (list.length > 12) fail("頂点は 0〜12 行にしてください。");
    const verts = list.map((r, i) => { if (r.length !== 2) fail(`頂点の ${i + 1} 行目は 2 個の数にしてください。`); return {x: rationalOf(r[0], `頂点の ${i + 1} 行目`), y: rationalOf(r[1], `頂点の ${i + 1} 行目`)}; });
    const maxText = String(input.max_columns === undefined || input.max_columns === "" ? "1000000" : input.max_columns).trim();
    if (!/^\d+$/.test(maxText)) fail("max_columns は 0 以上の整数にしてください。");
    const maxColumns = BigInt(maxText);
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const hull = require_hull()(verts);
    const view = viewOf([...verts.map(R.num), P(0, 0)]);
    const pts = [];
    const sl = slabs(hull);
    let count = 0n;
    const rows = [];
    for (const s of sl) {
      const up = sumLine(s.upper, s.l, s.r), down = sumLine({slope: s.lower.slope.neg(), intercept: s.lower.intercept.neg()}, s.l, s.r);
      count += up + down + s.r - s.l + 1n;
      rows.push([`${s.l}〜${s.r}`, `${s.lower.slope}x + ${s.lower.intercept}`, `${s.upper.slope}x + ${s.upper.intercept}`, String(up), String(down), String(up + down + s.r - s.l + 1n)]);
    }
    let columns = 0n;
    for (const s of sl) columns += s.r - s.l + 1n;
    const drawLattice = count <= 600n;
    const endpoints = [];
    if (columns <= maxColumns) for (const s of sl) for (let x = s.l; x <= s.r; ++x) {
      const lo = ceilQ(at(s.lower, x)), hi = floorQ(at(s.upper, x));
      if (lo <= hi) {
        endpoints.push({x: q(x), y: q(lo)});
        if (lo !== hi) endpoints.push({x: q(x), y: q(hi)});
        if (drawLattice) for (let y = lo; y <= hi; ++y) pts.push(P(Number(x), Number(y)));
      }
    }
    const shapes = extra => ({polygons: [gpoly(hull.map(R.num), "")].concat(extra || []), points: [...verts.map((v, k) => gp(R.num(v), `${k}`, "")), ...pts.map(p => gp(p, "", "muted"))]});
    emit("凸包", `頂点の順は問わず、まず有理数の凸包（${hull.length} 点）をとります。`, {hull: hull.map(R.text).join(" ")}, [geo("凸領域（小さい点は格子点）", view, shapes())]);
    emit("x の帯ごとの floor sum", `頂点の x で区切った帯ごとに、上の辺 y = ax + b と下の辺について Σ⌊上⌋ + Σ⌊−下⌋ + 列の数 = Σ(⌊上⌋ − ⌈下⌉ + 1) を floor sum で数えます（格子を走査しません）。`, {count: String(count)},
      [geo("凸領域（小さい点は格子点）", view, shapes()), table("帯", ["x の範囲", "下の辺", "上の辺", "Σ⌊上⌋", "Σ⌊−下⌋", "格子点"], rows)]);
    if (columns > maxColumns) thrown("length_error", `integer_hull の列の数 ${columns} が max_columns = ${maxColumns} を超えました（count_lattice_points = ${count} は数え終えています）`);
    const ihull = require_hull()(endpoints);
    emit("整数凸包", `列（整数の x）ごとに含まれる格子点の上下端 ${endpoints.length} 点を集め、凸包をとります（${columns} 列）。`, {count: String(count), integer_hull: ihull.map(R.text).join(" ")},
      [geo("凸領域と整数凸包", view, shapes([gpoly(ihull.map(R.num), "changed")])), table("整数凸包の頂点", ["番号", "座標"], ihull.map((p, k) => [k, R.text(p)]))]);
    return {steps, result: {count: String(count), integer_hull: ihull.map(R.text).join(" ") || "なし", size: String(ihull.length)}, raw: [String(count), String(ihull.length), ...ihull.flatMap(p => [String(p.x), String(p.y)])]};
  }
  const require_hull = () => (node ? require("./hull_model.js") : root.CGHulls).rhull;

  // ---- 三角形の中の点の数（Kd 木） ---------------------------------------------------------------------------------
  function trianglePointCount(input) {
    const pts = intRows(input, "points", 2, 40, "点").map(([x, y]) => P(x, y));
    const queries = intRows(input, "queries", 7, 6, "三角形").map((r, i) => { if (r[6] !== 0 && r[6] !== 1) fail(`三角形の ${i + 1} 行目の最後（境界を含むか）は 1 か 0 にしてください。`); return r; });
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const view = viewOf([...pts, ...queries.flatMap(r => [P(r[0], r[1]), P(r[2], r[3]), P(r[4], r[5])])]);
    const sign = (a, b, c) => Math.sign((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
    const order = pts.slice(), nodes = [];
    const build = (l, r) => {
      const id = nodes.length;
      let lo = P(order[l].x, order[l].y), hi = P(order[l].x, order[l].y);
      for (let i = l; i < r; ++i) { lo = P(Math.min(lo.x, order[i].x), Math.min(lo.y, order[i].y)); hi = P(Math.max(hi.x, order[i].x), Math.max(hi.y, order[i].y)); }
      nodes.push({begin: l, end: r, left: -1, right: -1, low: lo, high: hi});
      if (r - l > 16) {
        const byX = (hi.x - lo.x) > (hi.y - lo.y), m = l + Math.floor((r - l) / 2);
        nthElement(order, l, m, r, (a, b) => (byX ? (a.x !== b.x ? a.x < b.x : a.y < b.y) : (a.y !== b.y ? a.y < b.y : a.x < b.x)));
        const a = build(l, m), b = build(m, r);
        nodes[id].left = a; nodes[id].right = b;
      }
      return id;
    };
    if (pts.length) build(0, pts.length);
    const box = n => [n.low, P(n.high.x, n.low.y), n.high, P(n.low.x, n.high.y)];
    emit("Kd 木", `点 ${pts.length} 個で Kd 木を作ります（17 点以上の節点は、幅の広い軸の中央で std::nth_element により 2 つに分けます）。節点 ${nodes.length} 個。`, {nodes: nodes.length},
      [geo("点と Kd 木の節点の箱", view, {points: pts.map(p => gp(p, "", "")), polygons: nodes.map((n, k) => gpoly(box(n), n.left < 0 ? "dashed" : "muted", `#${k}`))})]);
    const answers = [];
    queries.forEach(([ax, ay, bx, by, cx, cy, flag], qi) => {
      let a = P(ax, ay), b = P(bx, by), c = P(cx, cy);
      const boundary = flag === 1;
      if (!nodes.length) { answers.push(0); emit(`三角形 ${qi}`, "点が無いので 0 です。", {count: 0}, [geo("三角形", view, {polygons: [gpoly([a, b, c], "now")]})], qi); return; }
      const s = sign(a, b, c);
      if (s < 0) [b, c] = [c, b];
      const tri = [a, b, c], degenerate = s === 0, visits = [];
      const lexMin = list => list.reduce((x, y) => (y.x < x.x || (y.x === x.x && y.y < x.y) ? y : x)), lexMax = list => list.reduce((x, y) => (x.x < y.x || (x.x === y.x && x.y < y.y) ? y : x));
      const query = v => {
        const n = nodes[v], corners = box(n);
        let full = true;
        if (!degenerate) {
          for (let i = 0; i < 3; ++i) {
            let smallest = 1, largest = -1;
            for (const p of corners) { const z = sign(tri[i], tri[(i + 1) % 3], p); smallest = Math.min(smallest, z); largest = Math.max(largest, z); }
            if (boundary ? largest < 0 : largest <= 0) { visits.push([v, "外", 0]); return 0; }
            if (boundary ? smallest < 0 : smallest <= 0) full = false;
          }
          if (full) { visits.push([v, "丸ごと内側", n.end - n.begin]); return n.end - n.begin; }
        } else {
          if (!boundary) { visits.push([v, "退化（境界なし）", 0]); return 0; }
          const lo = lexMin(tri), hi = lexMax(tri);
          if (n.high.x < Math.min(lo.x, hi.x) || n.low.x > Math.max(lo.x, hi.x) || n.high.y < Math.min(lo.y, hi.y) || n.low.y > Math.max(lo.y, hi.y)) { visits.push([v, "外", 0]); return 0; }
        }
        if (n.left >= 0) return query(n.left) + query(n.right);
        let result = 0;
        for (let i = n.begin; i < n.end; ++i) {
          const p = order[i];
          let inside = true;
          if (degenerate) {
            const lo = lexMin(tri), hi = lexMax(tri);
            inside = !sign(lo, hi, p) && Math.min(lo.x, hi.x) <= p.x && p.x <= Math.max(lo.x, hi.x) && Math.min(lo.y, hi.y) <= p.y && p.y <= Math.max(lo.y, hi.y);
          } else for (let j = 0; j < 3; ++j) { const side = sign(tri[j], tri[(j + 1) % 3], p); inside = inside && (boundary ? side >= 0 : side > 0); }
          result += inside ? 1 : 0;
        }
        visits.push([v, "葉を 1 点ずつ調べる", result]);
        return result;
      };
      const count = query(0);
      answers.push(count);
      const counted = order.filter(p => {
        if (degenerate) { if (!boundary) return false; const lo = lexMin(tri), hi = lexMax(tri); return !sign(lo, hi, p) && Math.min(lo.x, hi.x) <= p.x && p.x <= Math.max(lo.x, hi.x) && Math.min(lo.y, hi.y) <= p.y && p.y <= Math.max(lo.y, hi.y); }
        return [0, 1, 2].every(j => { const side = sign(tri[j], tri[(j + 1) % 3], p); return boundary ? side >= 0 : side > 0; });
      });
      emit(`count(${ipt(P(ax, ay))}, ${ipt(P(bx, by))}, ${ipt(P(cx, cy))}${boundary ? "" : ", false"})`,
        `${degenerate ? "3 点が一直線なので線分として数えます。" : s < 0 ? "時計回りなので b と c を入れ替えます。" : ""}節点の箱の 4 隅と 3 辺の向きを比べ、箱が丸ごと外なら 0、丸ごと内側なら点の数をそのまま足し、どちらでもない葉は 1 点ずつ調べます。${boundary ? "境界上の点も数えます。" : "境界上の点は数えません。"}`,
        {count, visited: visits.length}, [geo("三角形・数えた点（◆）・調べた箱", view, {points: pts.map(p => gp(p, "", counted.includes(p) ? "changed" : "")), polygons: [gpoly([a, b, c], "now"), ...visits.map(([v]) => gpoly(box(nodes[v]), "dashed", `#${v}`))]}),
          table("訪れた節点", ["節点", "判定", "数"], visits.map(([v, why, n]) => [`#${v}`, why, n]))], qi);
    });
    return {steps, result: {counts: answers.join(" ") || "なし"}, raw: answers.map(String)};
  }

  const MODELS = {rectangle_area: input => rectangleMeasure("rectangle_area", input), rectangle_perimeter: input => rectangleMeasure("rectangle_perimeter", input),
    origin_rectangle_union: originRectangleUnion, rational_lattice: rationalLattice, triangle_point_count: trianglePointCount};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGRegions = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
