// 計算幾何の残りの図解 3 件（geometry_extensions から移した）。C++ の dynamic_convex_hull.hpp（ブロックごとの凸包）・
// robust_predicates.hpp（区間で符号が決まらなければ厳密な有理数で計算する向き・外接円の判定）・geometry3d.hpp（spatial::exact の
// 三次元の凸包）と同じ手順で計算する。三次元の図は斜投影で描く。
//
//   CGMisc.run(id, input) → {steps, result, raw}
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const K = node ? require("./kernel.js") : root.CGKernel;
  const Hm = node ? require("./hull_model.js") : root.CGHulls;
  const {fail, thrown, recorder, table, vars, limited, P, Q, q, R, exactHull, intRows, intNumbers, numbers, num, viewOf, geo, gp, gs, gpoly} = K;
  const ipt = p => `(${p.x}, ${p.y})`;
  const lexLess = (a, b) => (a.x !== b.x ? a.x < b.x : a.y < b.y);
  const isign = (a, b, c) => Math.sign((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
  const onSeg = (a, b, p) => !isign(a, b, p) && Math.min(a.x, b.x) <= p.x && p.x <= Math.max(a.x, b.x) && Math.min(a.y, b.y) <= p.y && p.y <= Math.max(a.y, b.y);
  // detail::convex_contains（strict CCW 凸包に対する二分探索）
  function convexContains(p, x) {
    const n = p.length;
    if (!n) return "outside";
    if (n === 1) return p[0].x === x.x && p[0].y === x.y ? "boundary" : "outside";
    if (n === 2) return onSeg(p[0], p[1], x) ? "boundary" : "outside";
    const first = isign(p[0], p[1], x), lastTurn = isign(p[0], p[n - 1], x);
    if (first < 0 || lastTurn > 0) return "outside";
    if (!first) return onSeg(p[0], p[1], x) ? "boundary" : "outside";
    if (!lastTurn) return onSeg(p[0], p[n - 1], x) ? "boundary" : "outside";
    let left = 1, right = n - 1;
    while (right - left > 1) { const mid = left + Math.floor((right - left) / 2); if (isign(p[0], p[mid], x) >= 0) left = mid; else right = mid; }
    const side = isign(p[left], p[right], x);
    return side > 0 ? "inside" : !side && onSeg(p[left], p[right], x) ? "boundary" : "outside";
  }
  const LOCATION = {outside: 0, boundary: 1, inside: 2};

  // ---- 動的凸包（ブロックに分けた多重集合） --------------------------------------------------------------
  function dynamicConvexHull(input) {
    const bText = String(input.block_size === undefined || input.block_size === "" ? "128" : input.block_size).trim();
    if (!/^\d+$/.test(bText) || Number(bText) > 1e9) fail("ブロックの大きさ B は 0〜10^9 の整数にしてください。");
    const B = Number(bText);
    const rawOps = input.ops === undefined ? [] : input.ops;
    const ops = (Array.isArray(rawOps) ? rawOps : String(rawOps).split("\n")).map(r => (Array.isArray(r) ? r.map(String) : String(r).trim().split(/\s+/).filter(Boolean))).filter(r => r.length);
    if (ops.length > 16) fail("操作は 0〜16 個にしてください。");
    const ARGS = {insert: 2, erase: 2, support: 2, hull: 0, contains: 2};
    const parsed = ops.map((r, k) => {
      if (!(r[0] in ARGS)) fail(`${k + 1} 番目の操作 ${r[0]} が分かりません（insert・erase・support・hull・contains）。`);
      if (r.length - 1 !== ARGS[r[0]]) fail(`${k + 1} 番目の操作 ${r[0]} の引数は ${ARGS[r[0]]} 個です。`);
      const v = r.slice(1).map(s => K.parseNumber(s, `${k + 1} 番目の操作`, 1000));
      if (!v.every(Number.isInteger)) fail(`${k + 1} 番目の操作の引数は整数にしてください。`);
      return [r[0], ...v];
    });
    if (!B) thrown("invalid_argument", "ブロックの大きさ B は 1 以上にしてください");
    const {steps, emit} = recorder();
    const all = parsed.filter(o => o[0] !== "hull" && o[0] !== "support").map(o => P(o[1], o[2]));
    const view = viewOf(all.length ? all : [P(0, 0)]);
    let blocks = [], size = 0, dirty = true, cached = [];
    const rebuild = b => {
      b.hull = exactHull(b.points.map(e => e.p));
      b.lower = []; b.upper = [];
      if (!b.hull.length) return;
      let right = 0;
      for (let i = 1; i < b.hull.length; ++i) if (lexLess(b.hull[right], b.hull[i])) right = i;
      b.lower = b.hull.slice(0, right + 1);
      b.upper = [b.hull[0]];
      for (let i = b.hull.length - 1; i > right; --i) b.upper.push(b.hull[i]);
      if (right !== 0) b.upper.push(b.hull[right]);
    };
    const findBlock = p => { let it = 0; while (it + 1 < blocks.length && lexLess(blocks[it].points[blocks[it].points.length - 1].p, p)) ++it; return it; };
    const indexIn = (b, p) => b.points.findIndex(e => e.p.x === p.x && e.p.y === p.y);
    const hull = () => { if (dirty) { cached = exactHull(blocks.flatMap(b => b.hull)); dirty = false; } return cached; };
    const product = (a, d) => a.x * d.x + a.y * d.y;
    const split = (it, b) => {
      const next = {points: [], hull: [], lower: [], upper: []};
      blocks.splice(it + 1, 0, next);
      const middle = Math.floor(b.points.length / 2);
      next.points = b.points.slice(middle); b.points = b.points.slice(0, middle);
      rebuild(next);
    };
    const figure = (extra = {}) => geo("点（ラベルはブロックの番号）・ブロックの凸包（点線）・全体の凸包", view, {
      points: blocks.flatMap((b, k) => b.points.map(e => gp(e.p, `B${k}${e.count > 1 ? `×${e.count}` : ""}`, ""))).concat(extra.points || []),
      polygons: [...blocks.map(b => gpoly(b.hull, "dashed")), ...(extra.hull ? [gpoly(extra.hull, "changed")] : [])], segments: extra.segments || []});
    emit("空", `ブロックの大きさ B = ${B}。点を辞書順にブロックへ分けて持ち、各ブロックの凸包を更新のたびに作り直します（1 ブロックは 2B 点を超えたら分け、B/2 点未満になったら隣とまとめます）。`, {B, size: 0}, [figure()]);
    const out = [];
    parsed.forEach((o, k) => {
      const [name, x, y] = o, p = P(x, y);
      let why, extra = {};
      if (name === "insert") {
        if (!blocks.length) blocks.push({points: [], hull: [], lower: [], upper: []});
        const it = findBlock(p), b = blocks[it];
        ++size;
        let i = indexIn(b, p);
        if (i >= 0) { ++b.points[i].count; why = `同じ点がブロック ${it} にあるので、個数だけ増やします（凸包は変わりません）。`; }
        else {
          b.points.push({p, count: 1}); b.points.sort((u, v) => (lexLess(u.p, v.p) ? -1 : 1));
          dirty = true;
          if (b.points.length > 2 * B) { split(it, b); why = `ブロック ${it} に入れると 2B = ${2 * B} 点を超えたので、半分に分けます。`; }
          else why = `ブロック ${it} に入れ、その凸包を作り直します。`;
          rebuild(b);
        }
        out.push("-");
        extra.points = [gp(p, "", "now")];
      } else if (name === "erase") {
        let ok = false;
        if (!blocks.length) why = "空なので false。";
        else {
          let it = findBlock(p);
          const i = indexIn(blocks[it], p);
          if (i < 0) why = "点が無いので false。";
          else {
            ok = true; --size;
            const b = blocks[it];
            if (--b.points[i].count) why = "個数を 1 減らします（まだ残るので凸包は変わりません）。";
            else {
              b.points.splice(i, 1); dirty = true;
              if (!b.points.length) { blocks.splice(it, 1); why = `ブロック ${it} が空になったので消します。`; }
              else {
                why = `ブロック ${it} から消して、凸包を作り直します。`;
                if (blocks.length > 1 && b.points.length < Math.floor(B / 2)) {
                  let nx = it + 1;
                  if (nx === blocks.length) { nx = it; --it; }
                  const target = blocks[it], other = blocks[nx];
                  target.points = target.points.concat(other.points).sort((u, v) => (lexLess(u.p, v.p) ? -1 : 1));
                  if (target.points.length <= 2 * B) { blocks.splice(nx, 1); why += `B/2 = ${Math.floor(B / 2)} 点未満になったので、隣のブロックとまとめます。`; }
                  else { const middle = Math.floor(target.points.length / 2); other.points = target.points.slice(middle); target.points = target.points.slice(0, middle); rebuild(other); why += "B/2 点未満になったので隣と合わせ、2B 点を超えたので半分ずつに分け直します。"; }
                }
                rebuild(blocks[it]);
              }
            }
          }
        }
        out.push(ok ? "1" : "0");
        extra.points = [gp(p, "", "now")];
      } else if (name === "support") {
        let best = null;
        for (const b of blocks) {
          const chain = y >= 0 ? b.upper : b.lower;
          let l = 0, r = chain.length - 1;
          while (l < r) { const m = l + Math.floor((r - l) / 2); if (product(chain[m], p) <= product(chain[m + 1], p)) l = m + 1; else r = m; }
          if (!best || product(best, p) < product(chain[l], p)) best = chain[l];
        }
        why = best ? `各ブロックの${y >= 0 ? "上" : "下"}側の鎖を二分探索して、向き (${x}, ${y}) との内積が最大の点 ${ipt(best)}（内積 ${product(best, p)}）を選びます。` : "空なので nullopt。";
        out.push(best ? `${best.x},${best.y}` : "nullopt");
        if (best) { extra.points = [gp(best, "support", "changed")]; extra.segments = [gs(best, P(best.x + x, best.y + y), "now")]; }
      } else if (name === "hull") {
        const h = hull();
        why = `ブロックの凸包の頂点を集めて全体の凸包（${h.length} 点）を作ります（変更があったときだけ作り直します）。`;
        out.push(`${h.length}:${h.map(v => `${v.x},${v.y}`).join(";")}`);
        extra.hull = h;
      } else {
        const loc = convexContains(hull(), p);
        why = `全体の凸包に対して ${loc}。`;
        out.push(String(LOCATION[loc]));
        extra.points = [gp(p, loc, "now")]; extra.hull = hull();
      }
      emit(`${name}${name === "hull" ? "()" : `(${x}, ${y})`}`, why, {size, blocks: blocks.length, output: out[out.length - 1]}, [figure(extra)], k);
    });
    return {steps, result: {outputs: out.join(" ") || "なし", size: String(size), hull: hull().map(ipt).join(" ") || "なし"}, raw: out};
  }

  // ---- 厳密な判定（区間の絞り込みと有理数への切り替え） ------------------------------------------------------
  const view64 = new DataView(new ArrayBuffer(8));
  function nextafter(x, dir) {
    if (Number.isNaN(x) || x === dir) return x;
    if (x === 0) return dir > 0 ? Number.MIN_VALUE : -Number.MIN_VALUE;
    view64.setFloat64(0, x);
    let bits = view64.getBigUint64(0);
    bits += (x < dir) === (x > 0) ? 1n : -1n;
    view64.setBigUint64(0, bits);
    return view64.getFloat64(0);
  }
  function dyadic(x) {
    let n = x, e = 0n;
    while (!Number.isInteger(n)) { n *= 2; e += 1n; }
    return q(BigInt(n), 1n << e);
  }
  const I = {
    of: x => [x, x],
    widen: (l, h) => (Number.isNaN(l) || Number.isNaN(h) ? [-Infinity, Infinity] : [nextafter(l, -Infinity), nextafter(h, Infinity)]),
    add: (a, b) => I.widen(a[0] + b[0], a[1] + b[1]),
    sub: (a, b) => I.widen(a[0] - b[1], a[1] - b[0]),
    mul: (a, b) => { const v = [a[0] * b[0], a[0] * b[1], a[1] * b[0], a[1] * b[1]]; return v.some(Number.isNaN) ? [-Infinity, Infinity] : I.widen(Math.min(...v), Math.max(...v)); },
    sign: a => (a[0] > 0 ? 1 : a[1] < 0 ? -1 : 0),
  };
  // detail::orient と detail::circle（同じ式の順）。ops は {add, sub, mul}
  const orient = (o, ax, ay, bx, by, cx, cy) => o.sub(o.mul(o.sub(bx, ax), o.sub(cy, ay)), o.mul(o.sub(by, ay), o.sub(cx, ax)));
  function circle(o, ax, ay, bx, by, cx, cy, dx, dy) {
    ax = o.sub(ax, dx); ay = o.sub(ay, dy); bx = o.sub(bx, dx); by = o.sub(by, dy); cx = o.sub(cx, dx); cy = o.sub(cy, dy);
    return o.add(o.sub(o.mul(o.add(o.mul(ax, ax), o.mul(ay, ay)), o.sub(o.mul(bx, cy), o.mul(by, cx))), o.mul(o.add(o.mul(bx, bx), o.mul(by, by)), o.sub(o.mul(ax, cy), o.mul(ay, cx)))),
      o.mul(o.add(o.mul(cx, cx), o.mul(cy, cy)), o.sub(o.mul(ax, by), o.mul(ay, bx))));
  }
  const QO = {add: (a, b) => a.add(b), sub: (a, b) => a.sub(b), mul: (a, b) => a.mul(b)};
  function robustPredicates(input) {
    const floating = input.arithmetic === "floating";
    const read = key => { const v = numbers(input, key, 2, `点 ${key}`); if (!floating && !v.every(Number.isInteger)) fail(`点 ${key} は整数にしてください（浮動小数点の入力は「計算」で floating を選びます）。`); return P(v[0], v[1]); };
    const a = read("a"), b = read("b"), c = read("c"), d = read("d");
    const {steps, emit} = recorder();
    const view = viewOf([a, b, c, d]);
    const base = extra => ({polygons: [gpoly([a, b, c], "")], points: [gp(a, "a"), gp(b, "b"), gp(c, "c"), gp(d, "d", "now")], ...extra});
    // 外接円（図だけ。a・b・c が一直線なら描かない）
    const ux = b.x - a.x, uy = b.y - a.y, vx = c.x - a.x, vy = c.y - a.y, den = 2 * (ux * vy - uy * vx);
    const cc = den ? (() => { const uu = ux * ux + uy * uy, vv = vx * vx + vy * vy, x = a.x + (vy * uu - uy * vv) / den, y = a.y + (ux * vv - vx * uu) / den;
      return [{x, y, r: Math.hypot(x - a.x, y - a.y), state: "dashed"}]; })() : [];
    const side = s => (s > 0 ? "反時計回り" : s < 0 ? "時計回り" : "一直線"), place = s => (s > 0 ? "内側" : s < 0 ? "外側" : "円周上");
    let o, ic;
    if (!floating) {
      const big = p => [q(p.x), q(p.y)];
      const od = orient(QO, ...big(a), ...big(b), ...big(c)), cd = circle(QO, ...big(a), ...big(b), ...big(c), ...big(d));
      o = od.sign(); ic = cd.sign();
      emit("向き orientation(a, b, c)", `(b − a) × (c − a) = ${od} です。exact::Point は 64 ビット整数なので、BigInt でそのまま計算して符号を返します（丸めはありません）。符号 ${o}：a → b → c は${side(o)}。`,
        {orientation: String(o), orientation_det: String(od)}, [geo("a・b・c と d", view, base())]);
      emit("外接円 incircle(a, b, c, d)", `d を原点へ移した 3 × 3 の行列式は ${cd} です。符号 ${ic}：a・b・c が反時計回りなら d は外接円の${place(ic)}です（時計回りなら符号が逆になります）。`,
        {incircle: String(ic), incircle_det: String(cd)}, [geo("a・b・c と d（点線は外接円）", view, base({circles: cc}))]);
    } else {
      const iv = p => [I.of(p.x), I.of(p.y)];
      const fo = orient(I, ...iv(a), ...iv(b), ...iv(c)), fc = circle(I, ...iv(a), ...iv(b), ...iv(c), ...iv(d));
      const so = I.sign(fo), sc = I.sign(fc);
      const dy = p => [dyadic(p.x), dyadic(p.y)];
      o = so || orient(QO, ...dy(a), ...dy(b), ...dy(c)).sign();
      ic = sc || circle(QO, ...dy(a), ...dy(b), ...dy(c), ...dy(d)).sign();
      emit("区間で絞る", `各演算の結果を 1 ulp 外へ広げた区間で行列式を囲みます。向き：[${num(fo[0], 6)}, ${num(fo[1], 6)}]${so ? ` で符号 ${so} が確定` : " は 0 をまたぐので未確定"}、外接円：[${num(fc[0], 6)}, ${num(fc[1], 6)}]${sc ? ` で符号 ${sc} が確定` : " は 0 をまたぐので未確定"}。`,
        {orientation_interval: `[${num(fo[0], 6)}, ${num(fo[1], 6)}]`, incircle_interval: `[${num(fc[0], 6)}, ${num(fc[1], 6)}]`}, [geo("a・b・c と d", view, base())]);
      emit(so && sc ? "確定" : "厳密な有理数で計算", so && sc ? "どちらも区間で符号が決まったので、厳密な計算は要りません。" : "符号が決まらなかった判定は、座標を 2 進の厳密な有理数（dyadic）にして行列式を計算し直します。", {orientation: o, incircle: ic, exact_fallback: `${so ? "" : "orientation "}${sc ? "" : "incircle"}`.trim() || "なし"},
        [geo("a・b・c と d（点線は外接円）", view, base({circles: cc}))]);
    }
    return {steps, result: {orientation: String(o), incircle: String(ic)}, raw: [String(o), String(ic)]};
  }

  // ---- 三次元の凸包（spatial::exact） -----------------------------------------------------------------------
  const V3 = {
    sub: (a, b) => ({x: a.x.sub(b.x), y: a.y.sub(b.y), z: a.z.sub(b.z)}),
    add: (a, b) => ({x: a.x.add(b.x), y: a.y.add(b.y), z: a.z.add(b.z)}),
    div: (a, k) => ({x: a.x.div(k), y: a.y.div(k), z: a.z.div(k)}),
    dot: (a, b) => a.x.mul(b.x).add(a.y.mul(b.y)).add(a.z.mul(b.z)),
    cross: (a, b) => ({x: a.y.mul(b.z).sub(a.z.mul(b.y)), y: a.z.mul(b.x).sub(a.x.mul(b.z)), z: a.x.mul(b.y).sub(a.y.mul(b.x))}),
    zero: a => !a.x.sign() && !a.y.sign() && !a.z.sign(),
    cmp: (a, b) => a.x.cmp(b.x) || a.y.cmp(b.y) || a.z.cmp(b.z),
    eq: (a, b) => a.x.eq(b.x) && a.y.eq(b.y) && a.z.eq(b.z),
  };
  const orient3 = (a, b, c, d) => V3.dot(V3.cross(V3.sub(b, a), V3.sub(c, a)), V3.sub(d, a)).sign();
  function geometry3d(input) {
    const raw = intRows(input, "points", 3, 12, "点", {limit: 100});
    const {steps, emit: rec} = recorder(), emit = limited(rec);
    const proj = p => P(p.x.num() + 0.45 * p.z.num(), p.y.num() + 0.3 * p.z.num());
    const pts = raw.map(([x, y, z]) => ({x: q(x), y: q(y), z: q(z)})).sort(V3.cmp).filter((v, i, all) => i === 0 || !V3.eq(v, all[i - 1]));
    const view = viewOf(pts.length ? pts.map(proj) : [P(0, 0)]);
    const n = pts.length, out = {dimension: -1, faces: [], boundary: []};
    const labels = () => pts.map((p, k) => gp(proj(p), `${k}`, "", `(${p.x}, ${p.y}, ${p.z})`));
    const figure = (title, hot = [], extra = {}) => geo(`${title}（斜投影：x + 0.45z, y + 0.3z）`, view, {points: labels(), polygons: [...out.faces.map((f, k) => gpoly(f.map(i => proj(pts[i])), hot.includes(k) ? "now" : "")), ...(extra.polygons || [])], segments: extra.segments || []});
    const finish = why => {
      let vol = q(0);
      if (out.dimension === 3) { for (const f of out.faces) vol = vol.add(V3.dot(pts[f[0]], V3.cross(pts[f[1]], pts[f[2]]))); vol = vol.abs().div(q(6)); }
      emit("結果", why, {dimension: out.dimension, faces: out.faces.length, volume: String(vol)}, [figure("凸包", out.faces.map((f, k) => k)), table("面（外から見て反時計回り）", ["番号", "頂点"], out.faces.map((f, k) => [k, f.join(", ")]))]);
      return {steps, result: {dimension: String(out.dimension), faces: String(out.faces.length), volume: String(vol), boundary: out.boundary.join(" ") || "なし"},
        raw: [String(out.dimension), String(out.faces.length), ...out.faces.map(f => f.join(",")), out.boundary.join(",") || "-", String(vol)]};
    };
    emit("入力", `点を (x, y, z) の辞書順に並べて重複を除きます（${n} 点）。次元の低い入力（点・線分・平面）も扱います。`, {points: n}, [figure("点")]);
    if (!n) return finish("点が無いので次元は −1 です。");
    out.dimension = 0; out.boundary = [0];
    if (n === 1) return finish("1 点なので次元は 0 です。");
    let third = 2;
    while (third < n && V3.zero(V3.cross(V3.sub(pts[1], pts[0]), V3.sub(pts[third], pts[0])))) ++third;
    if (third === n) { out.dimension = 1; out.boundary = [0, n - 1]; return finish("全部が一直線なので次元は 1、境界は両端の 2 点です。"); }
    let fourth = 1;
    while (fourth < n && !orient3(pts[0], pts[1], pts[third], pts[fourth])) ++fourth;
    if (fourth === n) {
      out.dimension = 2;
      const normal = V3.cross(V3.sub(pts[1], pts[0]), V3.sub(pts[third], pts[0]));
      const projection = pts.map(p => (normal.x.sign() ? {x: p.y, y: p.z} : normal.y.sign() ? {x: p.z, y: p.x} : {x: p.x, y: p.y}));
      const ids = new Map(projection.map((p, i) => [R.text(p), i]));
      out.boundary = Hm.rhull(projection).map(p => ids.get(R.text(p)));
      for (let i = 1; i + 1 < out.boundary.length; ++i) out.faces.push([out.boundary[0], out.boundary[i], out.boundary[i + 1]]);
      return finish("全部が同じ平面にあるので次元は 2。法線の 0 でない成分の軸を落として二次元の凸包をとり、扇形に分けます。");
    }
    out.dimension = 3;
    out.boundary = [];
    const inside = V3.div(V3.add(V3.add(pts[0], pts[1]), V3.add(pts[third], pts[fourth])), q(4));
    const add = (a, b, c) => {
      if (V3.zero(V3.cross(V3.sub(pts[b], pts[a]), V3.sub(pts[c], pts[a])))) return;
      if (orient3(pts[a], pts[b], pts[c], inside) > 0) [b, c] = [c, b];
      out.faces.push([a, b, c]);
    };
    add(0, 1, third); add(0, fourth, 1); add(0, third, fourth); add(1, fourth, third);
    emit("最初の四面体", `同じ平面にない 4 点 0・1・${third}・${fourth} で四面体を作り、各面を内側の点が裏になる向きにします。`, {third, fourth, faces: out.faces.length}, [figure("四面体", [0, 1, 2, 3])]);
    for (let p = 0; p < n; ++p) {
      if (p === 0 || p === 1 || p === third || p === fourth) continue;
      const kept = [], horizon = new Map(), visible = [];
      for (const face of out.faces) {
        if (orient3(pts[face[0]], pts[face[1]], pts[face[2]], pts[p]) <= 0) { kept.push(face); continue; }
        visible.push(face);
        for (let j = 0; j < 3; ++j) {
          const e = [face[j], face[(j + 1) % 3]], key = `${e[0]},${e[1]}`, rev = `${e[1]},${e[0]}`;
          if (horizon.has(rev)) horizon.delete(rev); else horizon.set(key, e);
        }
      }
      out.faces = kept;
      const before = out.faces.length;
      const edges = [...horizon.values()].sort((x, y) => x[0] - y[0] || x[1] - y[1]);
      for (const e of edges) add(e[0], e[1], p);
      emit(`点 ${p} を足す`, visible.length ? `点 ${p} から見える面 ${visible.length} 個を消し、その境界（地平線）の辺 ${edges.length} 本と点 ${p} で新しい面を作ります。` : `点 ${p} は凸包の内側（どの面からも見えない）なので変わりません。`,
        {p, visible: visible.length, horizon: edges.length, faces: out.faces.length}, [figure("凸包（青が新しい面、点線が消した面）", out.faces.map((f, k) => k).filter(k => k >= before), {polygons: visible.map(f => gpoly(f.map(i => proj(pts[i])), "dashed"))})]);
    }
    return finish(`三次元の凸包の面 ${out.faces.length} 個（三角形）。体積は |Σ p₀·(p₁ × p₂)| / 6。`);
  }

  const MODELS = {dynamic_convex_hull: dynamicConvexHull, robust_predicates: robustPredicates, geometry3d};
  const api = {MODES: Object.keys(MODELS), dyadic, nextafter, run(id, input) {
    if (!MODELS[id]) fail(`未対応の図解です：${id}`);
    return MODELS[id](input || {});
  }};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.CGMisc = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
