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
  function strip(el, {values, prev, active = () => false, title, label = i => i, state = () => "", cols}) {
    if (!values.length) { el.append(block(title, h("p", {class: "figure-empty"}, "要素がありません。"))); return; }
    // cols を指定すると、その列数で折り返す（篩の表など長い列）
    const row = h("div", {class: "strip", style: `--cols: ${cols ? Math.min(cols, values.length) : values.length}`},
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
   *  circle なら有向グラフも円周に並べ、矢印で結ぶ（同じ 2 頂点の辺は左右へ膨らませて数は真ん中に重ねて書き、自己ループは円の外向きの輪）。
   *  labels[i] が前の手順と違う頂点に印を付ける。edges[k] = [u, v, 辺の文字?, class?]（class "hidden" の辺は描かない。
   *  "mark" は選んだ辺＝太い実線、"dashed" は点線）。
   *  activeEdges は強調する辺の番号、nodeClasses[i] は頂点に足す class（root・changed など）、topLabels[i] は頂点の上に出す短い文。
   *  columns = [[頂点...], ...] なら頂点を列ごとに縦に並べる（二部グラフの左右、フローの始点から終点への層など。載っていない頂点は最後の列）。 */
  function graph(el, {n, edges, tree, undirected, circle, columns, labels, sublabels, topLabels, activeVertices, activeEdges, nodeClasses}, prev, {title, dashed = () => false} = {}) {
    const label = i => text(labels && labels[i] !== undefined ? labels[i] : i);
    const widths = Array.from({length: n}, (_, i) => Math.max(44, label(i).length * 8 + 18));
    // 頂点の上下の文（12px の等幅。全角は 1 文字 12px と見積もる）が、となりの頂点の文と重ならないのに要る幅
    const textWidth = value => [...text(value)].reduce((w, c) => w + (c.charCodeAt(0) > 0x2e7f ? 12 : 7.3), 0);
    const room = list => (list ? Math.max(0, ...list.map(t => (t === undefined || t === null || t === "" ? 0 : textWidth(t)))) : 0);
    const labelRoom = Math.ceil(Math.max(room(sublabels), room(topLabels)));
    const edgeRoom = Math.ceil(room(edges.filter(e => e[3] !== "hidden").map(e => e[2])));
    let positions, width, height, loopDirs = [];
    const top = topLabels && topLabels.some(t => t !== undefined && t !== null && t !== "") ? 18 : 0;
    // 頂点の下に文があるときは、木の辺をその下から始める（辺の文字と重ならない）
    const below = tree && sublabels && sublabels.some(t => t !== undefined && t !== null && t !== "") ? 18 : 0;
    if (tree) {
      // 葉を深さ優先の順に並べ、親を子の真ん中に置く（辺が交差しない）
      const indegree = Array(n).fill(0), children = Array.from({length: n}, () => []), depth = Array(n).fill(-1), slot = Array(n);
      for (const [u, v] of edges) { if (v < n && u < n && u !== v) { indegree[v]++; children[u].push(v); } }
      // 辺の数は子の側（6 割の位置）に書くので、隣り合う兄弟の辺の数（12px の等幅と白い縁）が重ならない幅にする。
      // 頂点の上下の文も、となりの頂点の文と重ならない幅にする
      const edgeChars = Math.max(0, ...edges.map(e => (e[2] === undefined || e[2] === null ? 0 : text(e[2]).length)));
      const slotWidth = Math.max(...widths, 44, edgeChars ? Math.ceil((edgeChars * 7.3 + 13) / 0.6) - 14 : 0, labelRoom + 8) + 14;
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
    } else if (columns) {
      // 列ごとに上から並べる。列の高さがそろわないときは縦の真ん中に寄せる
      const listed = new Set(columns.flat()), rest = Array.from({length: n}, (_, i) => i).filter(i => !listed.has(i));
      const cols = [...columns, ...(rest.length ? [rest] : [])].filter(c => c.length), rows = Math.max(1, ...cols.map(c => c.length));
      // 辺の文字は始点から 3 割の位置に書くので、その文字が始点の頂点の枠にかからない列の間隔にする
      const widest = Math.max(...widths, 44), clear = Math.ceil(44 + (widest / 2 + edgeRoom / 2 + 4 - 22) / 0.3);
      const gap = Math.max(130, widest + 70, labelRoom + 24, clear), step = 64 + (sublabels ? 12 : 0);
      width = Math.max(320, (cols.length - 1) * gap + widest + 60); height = rows * step + 16 + top;
      positions = Array(n);
      cols.forEach((col, c) => col.forEach((v, k) => { positions[v] = {x: 30 + widest / 2 + c * gap, y: 28 + top + (k + (rows - col.length) / 2) * step}; }));
      loopDirs = Array.from({length: n}, () => ({x: 0, y: -1}));
    } else if (undirected || circle) {
      // となりの頂点（円周上の距離 2r·sin(π/n)）の上下の文が重ならない半径にする。辺の中点に書く文字が
      // となりの頂点の下の文にかからないよう、下の文があるときは「下の文の幅 + 辺の文字の幅」より大きくする
      const spread = sublabels ? labelRoom + edgeRoom + 10 : 0;
      const radius = n < 2 ? 0 : Math.max(80, n * 17, (labelRoom + 16) / (2 * Math.sin(Math.PI / n)), spread), widest = Math.max(...widths, 44, labelRoom);
      const angle = i => -Math.PI / 2 + 2 * Math.PI * i / Math.max(1, n);
      // 自己ループは円の外向きに描く（下半分の頂点では頂点の下の文と重ならないよう横向き）
      loopDirs = Array.from({length: n}, (_, i) => {
        let x = n < 2 ? 0 : Math.cos(angle(i)), y = n < 2 ? -1 : Math.sin(angle(i));
        if (y > 0.3) { x = x >= 0 ? 1 : -1; y = 0; }
        return {x, y};
      });
      const loops = edges.filter(([u, v, , c]) => u === v && c !== "hidden" && loopDirs[u]).map(([u]) => loopDirs[u]);
      const side = loops.some(o => Math.abs(o.x) > 0.5) ? 56 : 0, over = loops.some(o => o.y < -0.5) ? 40 : 0;
      width = Math.max(320, 2 * radius + widest + 40 + 2 * side); height = 2 * radius + 56 + top + over + (sublabels ? 16 : 0);
      positions = Array.from({length: n}, (_, i) => ({x: width / 2 + radius * Math.cos(angle(i)), y: 28 + top + over + radius + radius * Math.sin(angle(i))}));
    } else {
      const per = Math.min(6, Math.max(1, n));
      width = Math.max(560, per * Math.max(130, labelRoom + 24)); height = Math.ceil(n / per) * 100 + 20 + top;
      positions = Array.from({length: n}, (_, i) => ({x: (i % per + 0.5) * width / per, y: 50 + top + Math.floor(i / per) * 100}));
    }
    const box = svg("svg", {viewBox: `0 0 ${width} ${height}`, width, role: "img", "aria-label": title || "頂点と辺の図"});
    box.style.minWidth = `${Math.min(width, 640)}px`;
    const defs = svg("defs", {});
    // 矢印の色は辺の状態に合わせる（いまの辺・選んだ辺は別の marker）
    for (const id of ["arrow", "arrow-now", "arrow-mark"]) {
      const marker = svg("marker", {id, viewBox: "0 0 10 10", refX: 9, refY: 5, markerWidth: 6, markerHeight: 6, orient: "auto-start-reverse"});
      marker.append(svg("path", {d: "M 0 0 L 10 5 L 0 10 z"}));
      defs.append(marker);
    }
    box.append(defs);
    const arrowOf = (edgeClass, isHot) => (isHot ? "url(#arrow-now)" : String(edgeClass || "").split(" ").includes("mark") ? "url(#arrow-mark)" : "url(#arrow)");
    const hot = new Set(activeEdges || []);
    const pairs = new Map(), multiplicity = new Map(), stacked = new Map(), labelLayer = [];
    for (const [u, v, , edgeClass] of edges) {
      if (u === v || edgeClass === "hidden") continue;
      const key = `${Math.min(u, v)},${Math.max(u, v)}`;
      multiplicity.set(key, (multiplicity.get(key) || 0) + 1);
    }
    edges.forEach(([u, v, edgeLabel, edgeClass], id) => {
      const a = positions[u], b = positions[v];
      if (!a || !b || edgeClass === "hidden") return;
      const classes = `${edgeClass ? ` ${edgeClass}` : ""}${dashed(edgeLabel) ? " dashed" : ""}${hot.has(id) ? " now" : ""}`;
      const labelText = edgeLabel === undefined || edgeLabel === null || edgeLabel === "" ? null : edgeLabel;
      if (undirected || circle || columns) {
        // 同じ 2 頂点を結ぶ辺は左右へ膨らませて重ならないようにする。自己ループは頂点の上の輪
        const key = `${Math.min(u, v)},${Math.max(u, v)}`, k = pairs.get(key) || 0;
        pairs.set(key, k + 1);
        let d, lx, ly, anchor = "middle";
        if (u === v) {
          // o：輪を出す向き。t：頂点の枠の端までの距離。輪の両端は o に垂直な向きへ ±8 ずらす
          const r = 14 + 8 * k, o = loopDirs[u], hw = widths[u] / 2;
          const t = Math.min(o.x ? hw / Math.abs(o.x) : Infinity, o.y ? 18 / Math.abs(o.y) : Infinity), far = t + 12 + 2 * r;
          const at = (along, side) => `${a.x + o.x * along - o.y * side} ${a.y + o.y * along + o.x * side}`;
          d = `M ${at(t, -8)} C ${at(far, -8 - r)}, ${at(far, 8 + r)}, ${at(t, 8)}`;
          if (Math.abs(o.y) >= Math.abs(o.x)) { lx = a.x + o.x * (t + 6 + 1.5 * r); ly = a.y + o.y * (t + 6 + 1.5 * r); }
          else { lx = a.x + o.x * (t + 14 + 1.5 * r); ly = a.y + 4; anchor = o.x > 0 ? "start" : "end"; }
        } else {
          const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, trim = 22;
          const ax = a.x + dx / len * trim, ay = a.y + dy / len * trim, bx = b.x - dx / len * trim, by = b.y - dy / len * trim;
          const same = columns && Math.abs(dx) < 1 ? 40 : 0;
          const bend = (k === 0 ? 0 : (k % 2 ? 1 : -1) * Math.ceil(k / 2) * 22 * (u < v ? 1 : -1)) + same;
          const cx = (a.x + b.x) / 2 - dy / len * bend, cy = (a.y + b.y) / 2 + dx / len * bend;
          d = `M ${ax} ${ay} Q ${cx} ${cy} ${bx} ${by}`;
          // 列に並べたときは、列の間で交差する辺の文字が真ん中に集まらないよう、始点から 3 割の位置に書く
          const t = columns && !same ? 0.3 : 0.5;
          lx = (1 - t) * (1 - t) * ax + 2 * (1 - t) * t * cx + t * t * bx; ly = (1 - t) * (1 - t) * ay + 2 * (1 - t) * t * cy + t * t * by + 4;
          if (multiplicity.get(key) > 1) {
            // 同じ 2 頂点を結ぶ辺が何本もあるときは、数を 2 頂点の真ん中に 1 行ずつ重ねて書く（膨らみの横に書くと重なる）
            if (labelText !== null) {
              if (!stacked.has(key)) stacked.set(key, {x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, lines: []});
              stacked.get(key).lines.push({text: labelText, hot: hot.has(id)});
            }
            box.append(svg("path", {class: `edge${classes}`, d, "marker-end": undirected ? null : arrowOf(edgeClass, hot.has(id))}));
            return;
          }
        }
        box.append(svg("path", {class: `edge${classes}`, d, "marker-end": undirected ? null : arrowOf(edgeClass, hot.has(id))}));
        if (labelText !== null) labelLayer.push(svg("text", {class: `edge-label${hot.has(id) ? " now" : ""}`, x: lx, y: ly, "text-anchor": anchor}, labelText));
        return;
      }
      const dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, end = b.y - 20 - (tree ? top : 0);
      const offset = tree ? 0 : (id % 3 - 1) * 14 + 15, cx = (a.x + b.x) / 2 - dy / len * offset, cy = (a.y + b.y) / 2 + dx / len * offset;
      box.append(svg("path", {class: `edge${classes}`, d: `M ${a.x} ${a.y + 18 + below} Q ${cx} ${cy} ${b.x} ${end}`, "marker-end": tree ? null : arrowOf(edgeClass, hot.has(id))}));
      if (labelText === null) return;
      // 木では親の下に辺が集まるので、数は子の側（6 割の位置）に置く
      const lx = tree ? a.x + (b.x - a.x) * 0.6 : cx, ly = tree ? a.y + 18 + below + (end - a.y - 18 - below) * 0.6 + 4 : cy - 4;
      labelLayer.push(svg("text", {class: `edge-label${hot.has(id) ? " now" : ""}`, x: lx, y: ly, "text-anchor": "middle"}, labelText));
    });
    for (const {x, y, lines} of stacked.values()) {
      const block = svg("text", {class: "edge-label", x, y: y + 4 - (lines.length - 1) * 6, "text-anchor": "middle"});
      lines.forEach(({text: line, hot: isHot}, i) => block.append(svg("tspan", {x, dy: i ? 12 : 0, class: isHot ? "now" : null}, line)));
      labelLayer.push(block);
    }
    // 辺の数は全部の辺の後に書く（後から描いた辺が数の上を通らない）
    box.append(...labelLayer);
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
  function bars(el, {intervals, title, hot = [], probe = null, plain = false}) {
    const all = probe ? [...intervals, probe] : intervals;
    if (!all.length) return;
    const lo = Math.min(...all.map(p => p[0])), hi = Math.max(...all.map(p => Math.max(p[0] + 1, p[1]))), cols = Math.max(1, hi - lo);
    const tick = v => (cols <= 24 || v % 5 === 0 ? v : "");
    const row = ([l, r], cls, label) => h("div", {class: "bar-row", style: `--cols: ${cols}`},
      h("div", {class: `bar${cls}`, style: `grid-column: ${l - lo + 1} / span ${Math.max(1, r - l)}`}, label));
    el.append(block(title, h("div", {class: "bars"},
      h("div", {class: "axis", style: `--cols: ${cols}`, "aria-hidden": "true"}, Array.from({length: cols}, (_, i) => h("span", {}, tick(lo + i)))),
      intervals.map((p, k) => row(p, hot.includes(k) ? " now" : plain ? " plain" : "", `[${p[0]}, ${p[1]})`)),
      probe && row(probe, " probe", `調べる [${probe[0]}, ${probe[1]})`))));
  }

  /** 平面の点・長方形・直線。軸ごとに、値の幅が 16 以下なら実際の間隔、それより広ければ値の順に等間隔で並べ、目盛りに値を書く。
   *  points[k] = {x, y, label, sub?, state?}（同じ位置の点は 1 つにまとめる）。
   *  rects[k] = {l, d, r, u, label?, state?, closed?}：半開区間 [l, r) × [d, u)。辺を目盛りの少し手前に引くので、右と上の辺の上の点は外に見える。
   *    辺が null ならその向きの端まで、closed なら r と u の目盛りも含む（x ≤ r・y ≤ u）。
   *  lines[k] = {x} か {y}（と label）。segments[k] = {x1, y1, x2, y2, state?}：2 点を結ぶ線分（state は now・mark・dashed）。
   *  state は now・changed・dashed。 */
  function plane(el, {points = [], rects = [], lines = [], segments = [], title, empty = "点がありません。"}) {
    const finite = v => typeof v === "number" && Number.isFinite(v);
    const axis = values => {
      const list = [...new Set(values.filter(finite))].sort((a, b) => a - b);
      if (!list.length) list.push(0);
      // 実際の間隔で並べる軸は両側に 1 目盛り余白を足す（端まで伸びる長方形が端の外へ続くと分かるように）
      const linear = list[list.length - 1] - list[0] <= 16, lo = list[0] - (linear ? 1 : 0), hi = list[list.length - 1] + (linear ? 1 : 0);
      const ticks = linear ? Array.from({length: hi - lo + 1}, (_, i) => lo + i) : list;
      return {ticks, linear, pos: v => (linear ? v - lo : list.indexOf(v))};
    };
    const X = axis([...points.map(p => p.x), ...rects.flatMap(q => [q.l, q.r]), ...lines.map(q => q.x), ...segments.flatMap(q => [q.x1, q.x2])]);
    const Y = axis([...points.map(p => p.y), ...rects.flatMap(q => [q.d, q.u]), ...lines.map(q => q.y), ...segments.flatMap(q => [q.y1, q.y2])]);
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
    // 線分は太いもの（mark・now）を後に描いて上に出す
    const segRank = {dashed: 0, "": 1, mark: 2, now: 3};
    segments.map((q, k) => k).sort((a, b) => (segRank[segments[a].state || ""] ?? 1) - (segRank[segments[b].state || ""] ?? 1) || a - b).forEach(k => {
      const q = segments[k];
      box.append(svg("line", {class: `seg ${q.state || ""}`.trim(), x1: px(X.pos(q.x1)), y1: py(Y.pos(q.y1)), x2: px(X.pos(q.x2)), y2: py(Y.pos(q.y2))}));
    });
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

  /** 実数の座標平面（計算幾何）。x と y を同じ縮尺で描き、目盛りは 1・2・5 × 10^k の間隔。
   *  view = [xmin, ymin, xmax, ymax]（手順の間で縮尺を揃えるために図解が渡す。無ければ中身から決める）。
   *  points[k] = {x, y, label?, sub?, state?}、segments[k] = {x1, y1, x2, y2, label?, state?}、
   *  lines[k] = {x1, y1, x2, y2, label?, state?}（2 点を通る直線。枠で切る）、
   *  polygons[k] = {points: [[x, y], …], label?, state?, open?}（open は閉じない折れ線）、circles[k] = {x, y, r, label?, state?}。
   *  state は now（いま見ている）・changed（この手順で変わった・結果）・mark（太線）・dashed（補助）・muted（薄く）。
   *  free なら x と y を別の縮尺にする（関数のグラフ。目盛りも軸ごと。8px 以内の点はまとめる）。円は同じ縮尺のときだけ描く。 */
  function geo(el, {view, points = [], segments = [], lines = [], polygons = [], circles = [], title, empty = "図形がありません。", free = false}) {
    const finite = v => typeof v === "number" && Number.isFinite(v);
    const xs = [], ys = [];
    const add = (x, y) => { if (finite(x) && finite(y)) { xs.push(x); ys.push(y); } };
    if (view) { add(view[0], view[1]); add(view[2], view[3]); } else {
      points.forEach(p => add(p.x, p.y)); segments.concat(lines).forEach(s => { add(s.x1, s.y1); add(s.x2, s.y2); });
      polygons.forEach(g => g.points.forEach(([x, y]) => add(x, y))); circles.forEach(c => { add(c.x - c.r, c.y - c.r); add(c.x + c.r, c.y + c.r); });
    }
    if (!xs.length && !points.length && !segments.length && !polygons.length && !circles.length) { el.append(block(title, h("p", {class: "figure-empty"}, empty))); return; }
    if (!xs.length) add(0, 0);
    let x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    let scale, sx, sy;
    if (free) {
      const widen = (lo, hi, k) => { const s = hi - lo || Math.max(Math.abs(lo), 1) * 0.5; return [lo - s * k, hi + s * k]; };
      [x0, x1] = widen(x0, x1, 0.04); [y0, y1] = widen(y0, y1, 0.08);
      sx = 460 / (x1 - x0); sy = 260 / (y1 - y0); scale = Math.min(sx, sy);
    } else {
      const span = Math.max(x1 - x0, y1 - y0) || Math.max(Math.abs(x0), Math.abs(y0), 1);
      const pad = span * 0.08;
      x0 -= pad; x1 += pad; y0 -= pad; y1 += pad;
      if (x1 - x0 < span * 0.3) { const c = (x0 + x1) / 2; x0 = c - span * 0.15; x1 = c + span * 0.15; }
      if (y1 - y0 < span * 0.3) { const c = (y0 + y1) / 2; y0 = c - span * 0.15; y1 = c + span * 0.15; }
      const maxW = 460, maxH = 340;
      scale = sx = sy = Math.min(maxW / (x1 - x0), maxH / (y1 - y0));
    }
    const left = free ? 62 : 46, top = 14, w = (x1 - x0) * sx, hgt = (y1 - y0) * sy;
    const X = x => left + (x - x0) * sx, Y = y => top + (y1 - y) * sy;
    const stepOf = width => { const raw = width / 6, mag = 10 ** Math.floor(Math.log10(raw)); return [1, 2, 5, 10].map(m => m * mag).find(s => s >= raw); };
    const stepSize = stepOf(x1 - x0), stepY = free ? stepOf(y1 - y0) : stepSize;
    // free のときは大きい・小さい目盛りを 1e+15 のように短く書く
    const fmtBy = step => v => { const r = Math.round(v / step) * step, z = Math.abs(r) < step / 2 ? 0 : Number(r.toPrecision(10));
      return free && z && (Math.abs(z) >= 1e5 || Math.abs(z) < 1e-3) ? String(Number(z.toPrecision(3)).toExponential()) : String(z); };
    const fmt = fmtBy(stepSize), fmtY = fmtBy(stepY);
    const box = svg("svg", {viewBox: `0 0 ${left + w + 24} ${top + hgt + 30}`, width: Math.round(left + w + 24), height: Math.round(top + hgt + 30), role: "img", "aria-label": title || "平面"});
    const clipId = `geo-clip-${geo.count = (geo.count || 0) + 1}`;
    const defs = svg("defs", {}), clip = svg("clipPath", {id: clipId});
    clip.append(svg("rect", {x: left, y: top, width: w, height: hgt})); defs.append(clip); box.append(defs);
    box.append(svg("rect", {class: "frame", x: left, y: top, width: w, height: hgt}));
    // 文字の占める箱（等幅 12px の英数字はおよそ 0.61 em、全角は 1 em と見積もる）。置いた文字・点・目盛りの箱を taken に集め、
    // 点の番号や線の名前は、既定の位置がそれらと重なるときだけ点の左や下に回す（どこも重なるなら既定の位置）
    const SIZE = 12, taken = [];
    let right = left + w + 24;
    const boxOf = (x, y, s, anchor) => { let wd = 0; for (const ch of String(s)) wd += ch.codePointAt(0) > 0x2e80 ? SIZE : SIZE * 0.61;
      const a = anchor === "end" ? x - wd : anchor === "middle" ? x - wd / 2 : x; return [a, y - SIZE * 0.8, a + wd, y + SIZE * 0.25]; };
    const hits = b => taken.some(t => b[0] < t[2] + 1 && t[0] < b[2] + 1 && b[1] < t[3] + 1 && t[1] < b[3] + 1);
    // 候補は「何とも重ならず、いちばん近い点が自分の点」＞「何とも重ならない」＞先頭の順に選ぶ（mine は文字の持ち主の点）
    const marks = [];
    const gap = (b, [px, py]) => Math.hypot(Math.max(b[0] - px, 0, px - b[2]), Math.max(b[1] - py, 0, py - b[3]));
    const put = (parent, cls, s, cands, mine) => {
      const ok = ([cx, cy, ca]) => { const b = boxOf(cx, cy, s, ca); return b[0] >= 0 && !hits(b); };
      const near = ([cx, cy, ca]) => { const b = boxOf(cx, cy, s, ca), d = gap(b, mine); return marks.every(m => m === mine || gap(b, m) >= d); };
      const [x, y, anchor] = (mine && cands.find(c => ok(c) && near(c))) || cands.find(ok) || cands[0];
      const b = boxOf(x, y, s, anchor);
      taken.push(b); right = Math.max(right, b[2] + 6);
      parent.append(svg("text", {class: cls, x, y, "text-anchor": anchor}, s));
    };
    // 目盛りの数は、となりの目盛りの数や左下の隅で縦横の目盛りどうしが重なるなら書かない（線は引く）
    const tick = (x, y, s, anchor) => { const b = boxOf(x, y, s, anchor); if (hits(b)) return; taken.push(b); box.append(svg("text", {class: "tick", x, y, "text-anchor": anchor}, s)); };
    for (let v = Math.ceil(x0 / stepSize) * stepSize; v <= x1 + 1e-9 * stepSize; v += stepSize) {
      box.append(svg("line", {class: `grid-line${Math.abs(v) < stepSize / 2 ? " axis" : ""}`, x1: X(v), y1: top, x2: X(v), y2: top + hgt}));
      tick(X(v), top + hgt + 16, fmt(v), "middle");
    }
    for (let v = Math.ceil(y0 / stepY) * stepY; v <= y1 + 1e-9 * stepY; v += stepY) {
      box.append(svg("line", {class: `grid-line${Math.abs(v) < stepY / 2 ? " axis" : ""}`, x1: left, y1: Y(v), x2: left + w, y2: Y(v)}));
      tick(left - 6, Y(v) + 4, fmtY(v), "end");
    }
    const layer = svg("g", {"clip-path": `url(#${clipId})`});
    box.append(layer);
    const labels = [];
    const rank = {muted: 0, dashed: 1, "": 2, mark: 3, changed: 4, now: 5};
    const byRank = list => list.map((q, k) => k).sort((a, b) => (rank[list[a].state || ""] ?? 2) - (rank[list[b].state || ""] ?? 2) || a - b).map(k => list[k]);
    for (const g of byRank(polygons)) {
      const pts = g.points.filter(([x, y]) => finite(x) && finite(y));
      if (!pts.length) continue;
      const d = pts.map(([x, y]) => `${X(x).toFixed(2)},${Y(y).toFixed(2)}`).join(" ");
      layer.append(svg(g.open ? "polyline" : "polygon", {class: `shape${g.open ? " open" : ""} ${g.state || ""}`.trim(), points: d}));
      if (g.label) { const cx = pts.reduce((s, p) => s + p[0], 0) / pts.length, cy = pts.reduce((s, p) => s + p[1], 0) / pts.length; labels.push(["shape-label", g.state, g.label, [[X(cx), Y(cy), "middle"], [X(cx), Y(cy) + 16, "middle"]]]); }
    }
    for (const c of byRank(circles)) {
      if (![c.x, c.y, c.r].every(finite) || sx !== sy) continue;
      layer.append(svg("circle", {class: `shape ${c.state || ""}`.trim(), cx: X(c.x), cy: Y(c.y), r: Math.max(c.r * scale, 0.5)}));
      if (c.label) labels.push(["shape-label", c.state, c.label, [[X(c.x), Y(c.y + c.r) - 4, "middle"], [X(c.x), Y(c.y + c.r) + 14, "middle"]]]);
    }
    for (const q of byRank(lines)) {
      const dx = q.x2 - q.x1, dy = q.y2 - q.y1;
      if (![q.x1, q.y1, q.x2, q.y2].every(finite) || (!dx && !dy)) continue;
      const far = 4 * (Math.abs(x1 - x0) + Math.abs(y1 - y0) + Math.abs(q.x1 - x0) + Math.abs(q.y1 - y0)) / Math.hypot(dx, dy);
      layer.append(svg("line", {class: `seg line ${q.state || ""}`.trim(), x1: X(q.x1 - dx * far), y1: Y(q.y1 - dy * far), x2: X(q.x1 + dx * far), y2: Y(q.y1 + dy * far)}));
      if (q.label) { const lx = X(q.x2), ly = Y(q.y2); labels.push(["seg-label", q.state, q.label, [[lx, ly - 6, "start"], [lx, ly + 16, "start"], [lx, ly - 6, "end"], [lx, ly + 16, "end"]]]); }
    }
    for (const q of byRank(segments)) {
      if (![q.x1, q.y1, q.x2, q.y2].every(finite)) continue;
      layer.append(svg("line", {class: `seg ${q.state || ""}`.trim(), x1: X(q.x1), y1: Y(q.y1), x2: X(q.x2), y2: Y(q.y2)}));
      if (q.label) { const mx = X((q.x1 + q.x2) / 2), my = Y((q.y1 + q.y2) / 2); labels.push(["seg-label", q.state, q.label, [[mx + 4, my - 4, "start"], [mx - 4, my - 4, "end"], [mx + 4, my + 14, "start"], [mx - 4, my + 14, "end"]]]); }
    }
    // 同じ位置の点は 1 つにまとめる（free のときは 8px 以内の点も。関数のグラフでは収束した点が重なるため）
    const groups = new Map();
    for (const p of points) {
      if (!finite(p.x) || !finite(p.y)) continue;
      let key = `${X(p.x).toFixed(1)},${Y(p.y).toFixed(1)}`;
      if (free && !groups.has(key)) for (const [k, q] of groups) if (Math.abs(X(q.x) - X(p.x)) < 8 && Math.abs(Y(q.y) - Y(p.y)) < 8) { key = k; break; }
      const g = groups.get(key) || {x: p.x, y: p.y, labels: [], subs: [], states: []};
      if (p.label !== undefined && p.label !== "") g.labels.push(text(p.label));
      if (p.sub !== undefined && p.sub !== "") g.subs.push(text(p.sub));
      g.states.push(p.state || ""); groups.set(key, g);
    }
    // 点の印をすべて先に置いてから、番号（右上、だめなら左上・真上・右下・左下・真下・左右）と座標（右下から同じように）を置く
    const pts = [...groups.values()].map(g => {
      const x = X(g.x), y = Y(g.y), state = ["now", "changed", "", "muted"].find(s => g.states.includes(s)) ?? "", r = state === "now" || state === "changed" ? 6 : state === "muted" ? 3.5 : 4.5;
      taken.push([x - r, y - r, x + r, y + r]); marks.push([x, y]);
      return {g, x, y, state, mine: marks[marks.length - 1]};
    });
    for (const {g, x, y, state, mine} of pts) {
      const node = svg("g", {class: `pt ${state}`.trim()});
      node.append(state === "changed" ? svg("rect", {class: "mark", x: x - 5, y: y - 5, width: 10, height: 10, transform: `rotate(45 ${x} ${y})`}) : svg("circle", {class: "mark", cx: x, cy: y, r: state === "now" ? 6 : state === "muted" ? 3.5 : 4.5}));
      const above = [[x + 7, y - 6, "start"], [x - 7, y - 6, "end"], [x, y - 10, "middle"]], below = [[x + 7, y + 14, "start"], [x - 7, y + 14, "end"], [x, y + 17, "middle"]];
      const side = [[x + 10, y + 4, "start"], [x - 10, y + 4, "end"]];
      if (g.labels.length) put(node, "pt-label", g.labels.join("・"), [...above, ...below, ...side], mine);
      if (g.subs.length) put(node, "pt-sub", g.subs.join("・"), [...below, ...above, ...side], mine);
      box.append(node);
    }
    for (const [cls, state, label, cands] of labels) put(box, `${cls} ${state || ""}`.trim(), label, cands);
    // 右端の点の番号・座標が切れないよう、はみ出す分だけ幅を広げる
    if (right > left + w + 24) { box.setAttribute("viewBox", `0 0 ${right} ${top + hgt + 30}`); box.setAttribute("width", Math.round(right)); }
    el.append(block(title, h("div", {class: "graph plane geo", style: "overflow-x: auto"}, box)));
  }

  root.Figures = {cell, levels, strip, grid, cards, table, graph, bars, plane, geo, block, svg, LEGEND};
})(typeof window !== "undefined" ? window : globalThis);
