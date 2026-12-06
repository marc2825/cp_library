/* 図解の共通の図（DESIGN.md の「状態の表し方」）。viewer.js の後に読む。
 * 状態の印は now（いま見ている）・changed（値が変わった、旧値に取り消し線）・later（あとで再計算）・
 * pending（更新が届いていない）・outside（配列の外）。色だけでなく線の種類とラベルでも区別する。
 */
(function (root) {
  "use strict";
  const {h} = root.Viewer;
  const SVG = "http://www.w3.org/2000/svg";
  const text = value => (value === null || value === undefined ? "" : String(value));
  const LEGEND = {
    now: ["now", "いま見ている要素"],
    changed: ["changed", "この手順で値が変わった（旧値に取り消し線）"],
    later: ["later", "戻るときに再計算する"],
    pending: ["pending", "更新がまだ届いていない"],
    outside: ["outside", "配列の外（埋め草）"],
  };

  /** 1 つのマス。props: range（小さい見出し）, value, was（旧値）, tag, note, state（空白区切りの状態）, small */
  function cell(props) {
    const states = (props.state || "").trim();
    const valueRow = props.was !== undefined && props.was !== null && text(props.was) !== text(props.value)
      ? h("span", {}, h("span", {class: "was"}, text(props.was)), " ", h("span", {class: `value${props.small ? " small" : ""}`}, text(props.value)))
      : h("span", {class: `value${props.small ? " small" : ""}`}, text(props.value));
    return h("div", {class: `cell ${states}`, "data-key": props.key ?? null, title: props.title ?? null,
      style: props.span ? `grid-column: ${props.start + 1} / span ${props.span}` : null},
      props.range !== undefined && h("span", {class: "range"}, text(props.range)), valueRow,
      props.tag && h("span", {class: "tag"}, props.tag), props.note && h("span", {class: "note"}, props.note));
  }

  /** 列 cols 本の上に、区間 [start, start+span) を占めるマスを段ごとに並べる（セグメント木・BIT）。 */
  function levels(el, {cols, rows, axis = true, title}) {
    const box = h("div", {class: "levels", style: `--cols: ${cols}`},
      axis && h("div", {class: "axis", "aria-hidden": "true"}, Array.from({length: cols}, (_, i) => h("span", {}, i))),
      rows.map(row => h("div", {class: "level"}, row.map(item => cell(item)))));
    el.append(block(title, box));
  }

  function block(title, content) {
    return h("div", {class: "figure-block"}, title && h("h3", {}, title), content);
  }

  /** 1 次元の配列。prev は前の手順の配列、active(i) でいま見ている要素を示す。 */
  function strip(el, {values, prev, active = () => false, title, label = i => i, state = () => ""}) {
    if (!values.length) { el.append(block(title, h("p", {class: "figure-empty"}, "要素がありません。"))); return; }
    const row = h("div", {class: "strip", style: `--cols: ${values.length}`},
      values.map((value, i) => {
        const was = prev && i < prev.length ? prev[i] : undefined;
        const changed = was !== undefined && text(was) !== text(value);
        return cell({range: label(i), value, was: changed ? was : undefined,
          state: `${changed ? "changed " : ""}${active(i) ? "now " : ""}${state(i)}`});
      }));
    el.append(block(title, h("div", {style: "overflow-x: auto"}, row)));
  }

  /** 2 次元の表。rows[r][c]。active(r, c) でいま見ているマスを示す。 */
  function grid(el, {rows, prev, active = () => false, rowLabel = r => r, colLabel = c => c, title}) {
    const cols = Math.max(1, ...rows.map(row => row.length));
    const box = h("div", {class: "grid2d", style: `--cols: ${cols}`},
      h("span", {class: "head", "aria-hidden": "true"}),
      Array.from({length: cols}, (_, c) => h("span", {class: "head"}, colLabel(c))),
      rows.map((row, r) => [h("span", {class: "head"}, rowLabel(r)), Array.from({length: cols}, (_, c) => {
        if (c >= row.length) return h("span", {});
        const was = prev && prev[r] && c < prev[r].length ? prev[r][c] : undefined;
        const changed = was !== undefined && text(was) !== text(row[c]);
        return cell({value: row[c], was: changed ? was : undefined, small: text(row[c]).length > 6,
          state: `${changed ? "changed " : ""}${active(r, c) ? "now" : ""}`});
      })]));
    el.append(block(title, h("div", {style: "overflow-x: auto"}, box)));
  }

  /** 名前と値の組（カード）。 */
  function cards(el, {items, prev, title}) {
    const before = new Map((prev || []).map(item => [item.label, item.value]));
    el.append(block(title, h("div", {class: "cards"}, items.map(item => {
      const was = before.get(item.label), changed = prev && was !== undefined && text(was) !== text(item.value);
      return cell({range: item.label, value: item.value, was: changed ? was : undefined, small: text(item.value).length > 12,
        state: changed ? "changed" : ""});
    }))));
  }

  /** 表。先頭列が行の名前として一意なら、前の手順の同じ行と比べて変わったマスに印を付ける。hot は強調する行の番号。 */
  function table(el, {columns, rows, prev, title, tall = false, hot = []}) {
    if (!rows || !rows.length) return;
    const keyed = list => (list && new Set(list.map(row => text(row[0]))).size === list.length);
    const sameColumns = prev && JSON.stringify(prev.columns) === JSON.stringify(columns);
    const useKey = sameColumns && keyed(rows) && keyed(prev.rows);
    const before = useKey ? new Map(prev.rows.map(row => [text(row[0]), row])) : null;
    const body = rows.map((row, r) => {
      const old = !sameColumns ? null : useKey ? before.get(text(row[0])) : prev.rows[r];
      const added = sameColumns && !old;
      const classes = `${added ? "added" : ""}${hot.includes(r) ? " now" : ""}`.trim();
      return h("tr", {class: classes || null}, row.map((value, c) => {
        const was = old ? old[c] : undefined, changed = old && text(was) !== text(value);
        return h("td", {class: changed ? "changed" : null}, changed && h("span", {class: "was"}, text(was)), text(value));
      }));
    });
    el.append(block(title, h("div", {class: `table-wrap${tall ? " tall" : ""}`},
      h("table", {class: "data"}, columns && columns.length && h("thead", {}, h("tr", {}, columns.map(c => h("th", {scope: "col"}, text(c))))),
        h("tbody", {}, body)))));
  }

  function svg(tag, attrs, content) {
    const el = root.document.createElementNS(SVG, tag);
    for (const [key, value] of Object.entries(attrs)) if (value !== undefined && value !== null) el.setAttribute(key, String(value));
    if (content !== undefined) el.textContent = String(content);
    return el;
  }

  /** 頂点と辺。tree なら入次数 0 の頂点を根として段に並べ、undirected なら円周に並べて向きのない線で結ぶ。
   *  labels[i] が前の手順と違う頂点に印を付ける。edges[k] = [u, v, 辺の文字?, class?]（class "hidden" の辺は描かない）。
   *  activeEdges は強調する辺の番号、nodeClasses[i] は頂点に足す class（root・changed など）、topLabels[i] は頂点の上に出す短い文。 */
  function graph(el, {n, edges, tree, undirected, labels, sublabels, topLabels, activeVertices, activeEdges, nodeClasses}, prev, {title, dashed = () => false} = {}) {
    const label = i => text(labels && labels[i] !== undefined ? labels[i] : i);
    const widths = Array.from({length: n}, (_, i) => Math.max(44, label(i).length * 8 + 18));
    let positions, width, height;
    const top = topLabels && topLabels.some(t => t !== undefined && t !== null && t !== "") ? 18 : 0;
    // 頂点の下に文があるときは、木の辺をその下から始める（辺の文字と重ならない）
    const below = tree && sublabels && sublabels.some(t => t !== undefined && t !== null && t !== "") ? 18 : 0;
    if (tree) {
      // 葉を深さ優先の順に並べ、親を子の真ん中に置く（辺が交差しない）
      const indegree = Array(n).fill(0), children = Array.from({length: n}, () => []), depth = Array(n).fill(-1), slot = Array(n);
      for (const [u, v] of edges) { if (v < n && u < n && u !== v) { indegree[v]++; children[u].push(v); } }
      const slotWidth = Math.max(...widths, 44) + 14;
      let leaves = 0;
      const place = (v, d) => {
        if (depth[v] >= 0) return;
        depth[v] = d;
        const own = children[v].filter(c => depth[c] < 0);
        own.forEach(c => place(c, d + 1));
        const placed = own.filter(c => slot[c] !== undefined);
        slot[v] = placed.length ? (slot[placed[0]] + slot[placed[placed.length - 1]]) / 2 : leaves++;
      };
      for (let i = 0; i < n; i++) if (!indegree[i]) place(i, 0);
      for (let i = 0; i < n; i++) place(i, 0);
      const levels = Math.max(...depth) + 1;
      width = Math.max(320, leaves * slotWidth + 20);
      // 頂点の上にも文があるときは段の間を広げ、辺はその文の上で止める
      height = levels * (68 + below + top) + 8;
      positions = Array.from({length: n}, (_, v) => ({x: 10 + (slot[v] + 0.5) * slotWidth, y: 26 + top + depth[v] * (68 + below + top)}));
    } else if (undirected) {
      const radius = n < 2 ? 0 : Math.max(80, n * 17), widest = Math.max(...widths, 44);
      width = Math.max(320, 2 * radius + widest + 40); height = 2 * radius + 56 + top + (sublabels ? 16 : 0);
      positions = Array.from({length: n}, (_, i) => {
        const angle = -Math.PI / 2 + 2 * Math.PI * i / Math.max(1, n);
        return {x: width / 2 + radius * Math.cos(angle), y: 28 + top + radius + radius * Math.sin(angle)};
      });
    } else {
      const per = Math.min(6, Math.max(1, n));
      width = Math.max(560, per * 130); height = Math.ceil(n / per) * 100 + 20 + top;
      positions = Array.from({length: n}, (_, i) => ({x: (i % per + 0.5) * width / per, y: 50 + top + Math.floor(i / per) * 100}));
    }
    const box = svg("svg", {viewBox: `0 0 ${width} ${height}`, width, role: "img", "aria-label": title || "頂点と辺の図"});
    box.style.minWidth = `${Math.min(width, 640)}px`;
    const defs = svg("defs", {});
    const marker = svg("marker", {id: "arrow", viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 6, markerHeight: 6, orient: "auto-start-reverse"});
    marker.append(svg("path", {d: "M 0 0 L 10 5 L 0 10 z"}));
    defs.append(marker); box.append(defs);
    const hot = new Set(activeEdges || []);
    const pairs = new Map();
    edges.forEach(([u, v, edgeLabel, edgeClass], id) => {
      const a = positions[u], b = positions[v];
      if (!a || !b || edgeClass === "hidden") return;
      const classes = `${edgeClass ? ` ${edgeClass}` : ""}${dashed(edgeLabel) ? " dashed" : ""}${hot.has(id) ? " now" : ""}`;
      const labelText = edgeLabel === undefined || edgeLabel === null || edgeLabel === "" ? null : edgeLabel;
      if (undirected) {
        // 同じ 2 頂点を結ぶ辺は左右へ膨らませて重ならないようにする。自己ループは頂点の上の輪
        const key = `${Math.min(u, v)},${Math.max(u, v)}`, k = pairs.get(key) || 0;
        pairs.set(key, k + 1);
        let d, lx, ly;
        if (u === v) {
          const r = 14 + 8 * k;
          d = `M ${a.x - 8} ${a.y - 18} C ${a.x - 8 - r} ${a.y - 30 - 2 * r}, ${a.x + 8 + r} ${a.y - 30 - 2 * r}, ${a.x + 8} ${a.y - 18}`;
          lx = a.x; ly = a.y - 24 - 1.5 * r;
        } else {
          const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, trim = 22;
          const ax = a.x + dx / len * trim, ay = a.y + dy / len * trim, bx = b.x - dx / len * trim, by = b.y - dy / len * trim;
          const bend = k === 0 ? 0 : (k % 2 ? 1 : -1) * Math.ceil(k / 2) * 22 * (u < v ? 1 : -1);
          const cx = (a.x + b.x) / 2 - dy / len * bend, cy = (a.y + b.y) / 2 + dx / len * bend;
          d = `M ${ax} ${ay} Q ${cx} ${cy} ${bx} ${by}`;
          lx = (ax + 2 * cx + bx) / 4; ly = (ay + 2 * cy + by) / 4 + 4;
        }
        box.append(svg("path", {class: `edge${classes}`, d}));
        if (labelText !== null) box.append(svg("text", {class: `edge-label${hot.has(id) ? " now" : ""}`, x: lx, y: ly, "text-anchor": "middle"}, labelText));
        return;
      }
      const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, end = b.y - 20 - (tree ? top : 0);
      const offset = tree ? 0 : (id % 3 - 1) * 14 + 15, cx = (a.x + b.x) / 2 - dy / len * offset, cy = (a.y + b.y) / 2 + dx / len * offset;
      box.append(svg("path", {class: `edge${classes}`, d: `M ${a.x} ${a.y + 18 + below} Q ${cx} ${cy} ${b.x} ${end}`, "marker-end": tree ? null : "url(#arrow)"}));
      if (labelText === null) return;
      // 木では親の下に辺が集まるので、数は子の側（6 割の位置）に置く
      const lx = tree ? a.x + (b.x - a.x) * 0.6 : cx, ly = tree ? a.y + 18 + below + (end - a.y - 18 - below) * 0.6 + 4 : cy - 4;
      box.append(svg("text", {class: `edge-label${hot.has(id) ? " now" : ""}`, x: lx, y: ly, "text-anchor": "middle"}, labelText));
    });
    const active = new Set(activeVertices || []);
    for (let i = 0; i < n; i++) {
      const p = positions[i];
      if (!p) continue;
      const was = prev && prev.labels && prev.n === n ? text(prev.labels[i]) : undefined;
      const changed = was !== undefined && was !== label(i);
      const extra = nodeClasses && nodeClasses[i] ? ` ${nodeClasses[i]}` : "";
      const g = svg("g", {class: `node${changed ? " changed" : ""}${active.has(i) ? " now" : ""}${extra}`});
      g.append(svg("rect", {x: p.x - widths[i] / 2, y: p.y - 18, width: widths[i], height: 36, rx: 8,
        class: "shape"}));
      g.append(svg("text", {x: p.x, y: p.y + 4, "text-anchor": "middle"}, label(i)));
      if (sublabels && sublabels[i] !== undefined) g.append(svg("text", {class: "sub", x: p.x, y: p.y + 32, "text-anchor": "middle"}, sublabels[i]));
      if (topLabels && topLabels[i] !== undefined && topLabels[i] !== null) g.append(svg("text", {class: "sub", x: p.x, y: p.y - 24, "text-anchor": "middle"}, topLabels[i]));
      if (changed) g.append(svg("title", {}, `前は ${was}`));
      box.append(g);
    }
    el.append(block(title, h("div", {class: "graph", style: "overflow-x: auto"}, box)));
  }

  /** 区間 [l, r) を横棒で並べる。hot は強調する棒の番号、probe = [l, r] は調べている区間（破線の棒）。目盛りが 24 を超えると 5 の倍数だけ書く。 */
  function bars(el, {intervals, title, hot = [], probe = null}) {
    const all = probe ? [...intervals, probe] : intervals;
    if (!all.length) return;
    const lo = Math.min(...all.map(p => p[0])), hi = Math.max(...all.map(p => Math.max(p[0] + 1, p[1]))), cols = Math.max(1, hi - lo);
    const tick = v => (cols <= 24 || v % 5 === 0 ? v : "");
    const row = ([l, r], cls, label) => h("div", {class: "bar-row", style: `--cols: ${cols}`},
      h("div", {class: `bar${cls}`, style: `grid-column: ${l - lo + 1} / span ${Math.max(1, r - l)}`}, label));
    el.append(block(title, h("div", {class: "bars"},
      h("div", {class: "axis", style: `--cols: ${cols}`, "aria-hidden": "true"}, Array.from({length: cols}, (_, i) => h("span", {}, tick(lo + i)))),
      intervals.map((p, k) => row(p, hot.includes(k) ? " now" : "", `[${p[0]}, ${p[1]})`)),
      probe && row(probe, " probe", `調べる [${probe[0]}, ${probe[1]})`))));
  }

  /** 平面の点・長方形・直線。軸ごとに、値の幅が 16 以下なら実際の間隔、それより広ければ値の順に等間隔で並べ、目盛りに値を書く。
   *  points[k] = {x, y, label, sub?, state?}（同じ位置の点は 1 つにまとめる）。
   *  rects[k] = {l, d, r, u, label?, state?, closed?}：半開区間 [l, r) × [d, u)。辺を目盛りの少し手前に引くので、右と上の辺の上の点は外に見える。
   *    辺が null ならその向きの端まで、closed なら r と u の目盛りも含む（x ≤ r・y ≤ u）。
   *  lines[k] = {x} か {y}（と label）。state は now・changed・dashed。 */
  function plane(el, {points = [], rects = [], lines = [], title, empty = "点がありません。"}) {
    const finite = v => typeof v === "number" && Number.isFinite(v);
    const axis = values => {
      const list = [...new Set(values.filter(finite))].sort((a, b) => a - b);
      if (!list.length) list.push(0);
      // 実際の間隔で並べる軸は両側に 1 目盛り余白を足す（端まで伸びる長方形が端の外へ続くと分かるように）
      const linear = list[list.length - 1] - list[0] <= 16, lo = list[0] - (linear ? 1 : 0), hi = list[list.length - 1] + (linear ? 1 : 0);
      const ticks = linear ? Array.from({length: hi - lo + 1}, (_, i) => lo + i) : list;
      return {ticks, linear, pos: v => (linear ? v - lo : list.indexOf(v))};
    };
    const X = axis([...points.map(p => p.x), ...rects.flatMap(q => [q.l, q.r]), ...lines.map(q => q.x)]);
    const Y = axis([...points.map(p => p.y), ...rects.flatMap(q => [q.d, q.u]), ...lines.map(q => q.y)]);
    if (!points.length && !rects.length) { el.append(block(title, h("p", {class: "figure-empty"}, empty))); return; }
    const unit = 38, left = 44, top = 22, w = X.ticks.length * unit, hgt = Y.ticks.length * unit;
    const px = i => left + (i + 0.5) * unit, py = i => top + hgt - (i + 0.5) * unit;
    const box = svg("svg", {viewBox: `0 0 ${left + w + 70} ${top + hgt + 30}`, width: left + w + 70, height: top + hgt + 30, role: "img", "aria-label": title || "平面"});
    box.append(svg("rect", {class: "frame", x: left, y: top, width: w, height: hgt}));
    X.ticks.forEach((v, i) => { box.append(svg("line", {class: "grid-line", x1: px(i), y1: top, x2: px(i), y2: top + hgt})); box.append(svg("text", {class: "tick", x: px(i), y: top + hgt + 16, "text-anchor": "middle"}, v)); });
    Y.ticks.forEach((v, i) => { box.append(svg("line", {class: "grid-line", x1: left, y1: py(i), x2: left + w, y2: py(i)})); box.append(svg("text", {class: "tick", x: left - 8, y: py(i) + 4, "text-anchor": "end"}, v)); });
    box.append(svg("text", {class: "tick axis-name", x: left + w + 8, y: top + hgt + 16}, X.linear ? "x" : "x（値の順）"));
    box.append(svg("text", {class: "tick axis-name", x: 2, y: top - 8}, Y.linear ? "y" : "y（値の順）"));
    const rank = {dashed: 0, "": 1, changed: 2, now: 3};
    const order = rects.map((q, k) => k).sort((a, b) => (rank[rects[a].state || ""] ?? 1) - (rank[rects[b].state || ""] ?? 1) || a - b);
    for (const k of order) {
      const q = rects[k], shift = 0.3;
      const x0 = finite(q.l) ? X.pos(q.l) - shift : -0.5, x1 = finite(q.r) ? X.pos(q.r) + (q.closed ? shift : -shift) : X.ticks.length - 0.5;
      const y0 = finite(q.d) ? Y.pos(q.d) - shift : -0.5, y1 = finite(q.u) ? Y.pos(q.u) + (q.closed ? shift : -shift) : Y.ticks.length - 0.5;
      if (!(x0 < x1) || !(y0 < y1)) continue;
      const a = left + (x0 + 0.5) * unit, b = top + hgt - (y1 + 0.5) * unit;
      box.append(svg("rect", {class: `region ${q.state || ""}`.trim(), x: a, y: b, width: (x1 - x0) * unit, height: (y1 - y0) * unit, rx: 3}));
      if (q.label) box.append(svg("text", {class: `region-label ${q.state || ""}`.trim(), x: a + 4, y: b + 13}, q.label));
    }
    for (const q of lines) {
      if (finite(q.x)) {
        const x = px(X.pos(q.x));
        box.append(svg("line", {class: "cut", x1: x, y1: top - 6, x2: x, y2: top + hgt}));
        if (q.label) box.append(svg("text", {class: "cut-label", x: x + 4, y: top - 8}, q.label));
      } else if (finite(q.y)) {
        const y = py(Y.pos(q.y));
        box.append(svg("line", {class: "cut", x1: left, y1: y, x2: left + w + 6, y2: y}));
        if (q.label) box.append(svg("text", {class: "cut-label", x: left + w + 8, y: y + 4}, q.label));
      }
    }
    const groups = new Map();
    for (const p of points) {
      const key = `${p.x},${p.y}`, g = groups.get(key) || {x: p.x, y: p.y, labels: [], subs: [], states: []};
      g.labels.push(text(p.label)); if (p.sub !== undefined && p.sub !== "") g.subs.push(text(p.sub)); g.states.push(p.state || "");
      groups.set(key, g);
    }
    for (const g of groups.values()) {
      const x = px(X.pos(g.x)), y = py(Y.pos(g.y)), state = g.states.includes("now") ? "now" : g.states.includes("changed") ? "changed" : "";
      const node = svg("g", {class: `pt ${state}`.trim()});
      node.append(state === "changed" ? svg("rect", {class: "mark", x: x - 6, y: y - 6, width: 12, height: 12, transform: `rotate(45 ${x} ${y})`}) : svg("circle", {class: "mark", cx: x, cy: y, r: state === "now" ? 7 : 6}));
      node.append(svg("text", {class: "pt-label", x: x + 9, y: y - 6}, g.labels.join("・")));
      if (g.subs.length) node.append(svg("text", {class: "pt-sub", x: x + 9, y: y + 12}, g.subs.join("・")));
      box.append(node);
    }
    el.append(block(title, h("div", {class: "graph plane", style: "overflow-x: auto"}, box)));
  }

  root.Figures = {cell, levels, strip, grid, cards, table, graph, bars, plane, block, svg, LEGEND};
})(typeof window !== "undefined" ? window : globalThis);
