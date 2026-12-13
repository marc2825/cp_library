// 計算幾何の基本 12 件（model.js の GeometryModel）を共通の図解の枠に合わせる。
// GeometryModel.run は手順を frames（図形の一覧・式・値の組）で返すので、それを手順（steps）と図（geo の panel）に直し、
// 結果を表示用の値と C++ ドライバと同じ値の列（raw）にする。計算そのものは model.js のまま（C++ との突き合わせは model.js で行う）。
//
//   CGCore.run(id, input) → {steps, result, raw}
//   input は図解の入力欄：arithmetic（exact / floating）・epsilon・points（1 行に「x y」）・query・line・other・keep（yes / no）
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const M = node ? require("./model.js") : root.GeometryModel;
  const K = node ? require("./kernel.js") : root.CGKernel;
  const {fail, vars, table, viewOf, geo, gp, gs, gpoly} = K;
  const LOC = {outside: "0", boundary: "1", inside: "2"}, PLACE = {outside: "外側", boundary: "周上", inside: "内側"};
  const value = s => { const [n, d] = String(s).split("/"); return Number(n) / (d === undefined ? 1 : Number(d)); };
  const P = ([x, y]) => ({x: value(x), y: value(y)});
  const pointText = p => `(${p[0]}, ${p[1]})`;
  const listText = ps => (ps.length ? ps.map(pointText).join(" ") : "（空）");
  // 入力欄の値を GeometryModel.run の設定（座標は文字列）にする
  function configOf(id, input) {
    const text = key => {
      const v = input[key];
      if (v === undefined) return undefined;
      return Array.isArray(v) ? v.map(r => (Array.isArray(r) ? r.join(" ") : String(r))).join("\n") : String(v);
    };
    const config = {mode: id};
    for (const key of ["arithmetic", "epsilon", "points", "query", "line", "other"]) if (input[key] !== undefined) config[key] = text(key);
    if (config.epsilon !== undefined && config.epsilon.trim() === "") config.epsilon = "1e-10";
    config.keep = input.keep === "yes" || input.keep === true;
    return config;
  }
  // 入力として描く点（手順の間で同じ）
  function baseOf(id, data) {
    const [a, b] = data.line, [c, d] = data.other;
    if (id === "vectors" || id === "projection") return [[a, "a"], [b, "b"], [data.query, "q"]];
    if (id === "segments" || id === "lines") return [[a, "a"], [b, "b"], [c, "c"], [d, "d"]];
    const own = data.points.map((p, i) => [p, String(i)]);
    if (id === "inside" || id === "convex") own.push([data.query, "q"]);
    if (id === "cut") own.push([a, "a"], [b, "b"]);
    return own;
  }
  const STATE = {active: "now", source: ""};
  function panelOf(id, data, frame, view, base) {
    const parts = {points: base.map(([p, label]) => gp(P(p), label, label === "q" ? "mark" : "")), segments: [], lines: [], polygons: []};
    if (id === "area" || id === "inside" || id === "cut") {
      if (data.points.length >= 2) parts.polygons.push(gpoly(data.points.map(P), "muted", "", data.points.length < 3));
    }
    for (const s of frame.shapes) {
      const pts = s.points.map(P), state = STATE[s.role] === undefined ? "now" : STATE[s.role];
      if (s.kind === "point") parts.points.push(gp(pts[0], "", s.role === "source" ? "changed" : "now"));
      else if (s.kind === "segment") parts.segments.push(gs(pts[0], pts[1], state));
      else if (s.kind === "line") parts.lines.push(gs(pts[0], pts[1], state === "now" ? "now" : "dashed"));
      else if (s.kind === "polygon" || s.kind === "chain") {
        if (pts.length === 1) parts.points.push(gp(pts[0], "", state || "changed"));
        else if (pts.length === 2) parts.segments.push(gs(pts[0], pts[1], state || "changed"));
        else if (pts.length) parts.polygons.push(gpoly(pts, state, "", s.kind === "chain"));
      }
    }
    return geo("平面", view, parts);
  }
  // 結果の表示と C++ ドライバと同じ値の列
  function summarize(id, r, data) {
    const flat = list => [String(list.length), ...list.flat()];
    switch (id) {
      case "vectors": return [{dot: r.dot, cross: r.cross, ccw: r.ccw}, [r.dot, r.cross, String(r.ccw)]];
      case "segments": return [{intersects: r ? "true（交わる）" : "false（交わらない）"}, [r ? "1" : "0"]];
      case "lines": return r.relation === "unique" ? [{relation: "unique（1 点で交わる）", point: pointText(r.point)}, ["unique", ...r.point]]
        : [{relation: r.relation === "parallel" ? "parallel（平行）" : "coincident（同じ直線）"}, [r.relation]];
      case "projection": return [{foot: pointText(r.point), line_distance2: r.lineSquared, segment_distance2: r.segmentSquared}, [...r.point, r.lineSquared, r.segmentSquared]];
      case "hull": return [{hull: listText(r), size: r.length}, flat(r)];
      case "angle": return [{order: listText(r)}, flat(r)];
      case "area": return [{signed_area2: r.signedArea2, area: r.area}, [r.signedArea2, r.area]];
      case "inside": case "convex": return [{location: `${r}（${PLACE[r]}）`}, [LOC[r]]];
      case "cut": return [{polygon: listText(r.points), area: r.area}, [...flat(r.points), r.area]];
      case "calipers": return r ? [{squared_distance: r.squaredDistance, pair: `${r.pair[0]}, ${r.pair[1]}（凸包の頂点番号）`, hull: listText(r.hull)}, [r.squaredDistance, ...r.pair.map(String)]]
        : [{result: "nullopt（点がありません）"}, ["nullopt"]];
      case "closest": return r ? [{squared_distance: r.squaredDistance, pair: `${r.pair[0]}, ${r.pair[1]}（入力の番号）`}, [r.squaredDistance, ...r.pair.map(String)]]
        : [{result: "nullopt（点が 2 個未満）"}, ["nullopt"]];
      default: return [{result: JSON.stringify(r)}, [JSON.stringify(r)], data];
    }
  }
  function run(id, input) {
    if (!M.MODES.includes(id)) fail(`未対応の図解です：${id}`);
    const data = M.run(configOf(id, input || {}));
    const base = baseOf(id, data);
    const items = base.map(([p]) => P(p));
    for (const f of data.frames) for (const s of f.shapes) if (s.kind !== "line") for (const p of s.points) items.push(P(p));
    const view = viewOf(items);
    const steps = data.frames.map((f, i) => {
      const state = {};
      if (f.formula) state.式 = f.formula;
      // 値は「名前 値」の組か、点の列（「番号 x y」。偏角ソートの順・切断で残した頂点）
      const listed = f.values.length && f.values[0].length === 3;
      for (const row of f.values) if (listed) state[`点 ${row[0]}`] = `(${row[1]}, ${row[2]})`; else state[row[0]] = row[1];
      const panels = [panelOf(id, data, f, view, base)];
      if (listed) panels.push(table(id === "angle" ? "並べた順" : "残した頂点", ["番号", "x", "y"], f.values, {place: "details"}));
      else if (f.values.length) panels.push(vars("値", f.values, {place: "details"}));
      return {title: f.title, detail: i === data.frames.length - 1 ? "計算が終わりました。結果の表を見てください。" : f.description, op: i ? 0 : -1, state, panels};
    });
    const [result, raw] = summarize(id, data.result, data);
    return {steps, result, raw};
  }
  const api = {MODES: M.MODES, run};
  if (node) module.exports = api;
  else root.CGCore = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
