// Union-Find の派生 15 件の教材用モデル。描画から独立し、ブラウザと Node.js の両方で検証する。
// それぞれ union_find/*.hpp の C++ と同じ手順（併合の向き・経路圧縮の有無・返り値）で動かす。
//
//   UnionFindVariants.run(id, input) → {steps, answers, result}
//   step = {title, detail, op（-1 は初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）,
//           fig?（木の図：{n, labels, edges: [[親, 子, 辺の数, class]], top, sub, roots, undirected}）,
//           active（強調する頂点）, hot（強調する辺の子の頂点。undirected では辺の番号）, panels（表・列・格子）}
// 図の操作の答えは answers[操作の番号]、結果は C++ の使用例と同じ形。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const last = list => list[list.length - 1];
  const fail = message => { throw new Error(message); };
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  const vertexOf = n => (v, name = "頂点") => integer(v, 0, n - 1, name);
  const signed = x => (x < 0 ? `(${x})` : String(x));

  // 操作列を順に実行し、手順と答えを集める。snapshot() は {state, fig, panels} を返す。
  function session(snapshot) {
    const steps = [], answers = {};
    let op = -1;
    return {
      steps, answers,
      get op() { return op; },
      emit(title, detail, {active = [], hot = [], ...extra} = {}) {
        steps.push({title, detail, op, ...clone(snapshot(extra)), active: [...new Set(active)], hot: [...new Set(hot)]});
      },
      answer(value) { answers[op] = value; },
      run(ops, handlers) {
        if (!Array.isArray(ops)) fail("操作列は配列で指定してください。");
        if (ops.length > 40) fail("操作は 40 個までにしてください。");
        ops.forEach((item, k) => {
          op = k;
          if (!Array.isArray(item) || !Object.prototype.hasOwnProperty.call(handlers, item[0])) fail(`${k + 1} 番目の操作「${Array.isArray(item) ? item[0] : item}」は使えません。使える操作：${Object.keys(handlers).join("、")}`);
          try { handlers[item[0]](...item.slice(1)); }
          catch (error) { throw new Error(`${k + 1} 番目の操作（${item.join(" ")}）：${error.message}`); }
        });
      },
    };
  }

  // parent[v]（根は -1）から木の図のデータを作る。
  function forest(parent, {labels, top, sub, edgeLabel, edgeClass} = {}) {
    const edges = [];
    parent.forEach((p, v) => { if (p >= 0) edges.push([p, v, edgeLabel ? edgeLabel(v) : undefined, edgeClass ? edgeClass(v) : undefined]); });
    return {n: parent.length, labels: labels || parent.map((_, v) => String(v)), edges,
      top: top ? parent.map((_, v) => top(v)) : undefined, sub: sub ? parent.map((_, v) => sub(v)) : undefined, roots: parent.map(p => p < 0)};
  }
  // 根までの経路（v から根まで）。next(v) は親、根なら -1。
  function walk(v, next) {
    const path = [v];
    for (let p = next(v); p >= 0; p = next(p)) path.push(p);
    return path;
  }
  const edgesOf = path => path.slice(0, -1);   // 経路の辺（子の頂点で表す）

  // C++ の DisjointSetUnion（経路圧縮・サイズによる併合・同じサイズなら u 側を残す）。
  function plainDsu(n) {
    const d = {par: Array(n).fill(-1), siz: Array(n).fill(1), count: n};
    d.path = v => walk(v, x => d.par[x]);
    d.leader = v => {
      const path = d.path(v), r = last(path), moved = path.slice(0, -1).filter(x => d.par[x] !== r);
      for (const x of path.slice(0, -1)) d.par[x] = r;
      return {root: r, path, moved};
    };
    d.merge = (u, v) => {
      u = d.leader(u).root; v = d.leader(v).root;
      if (u === v) return null;
      if (d.siz[u] < d.siz[v]) [u, v] = [v, u];
      d.par[v] = u; d.siz[u] += d.siz[v]; --d.count;
      return [u, v];
    };
    return d;
  }
  // leader を呼び、経路圧縮で親が変わったら 1 手順として見せる。
  function compressStep(s, d, v, label = "頂点") {
    const before = d.path(v), out = d.leader(v);
    if (out.moved.length) s.emit(`経路圧縮：${out.moved.join("・")} を根 ${out.root} へ直接つなぐ`,
      `leader(${v}) は ${before.join(" → ")} とたどって代表元 ${out.root} に着きます。たどった${label}の親を代表元に付け替えます。`, {active: before, hot: edgesOf(before)});
    return out.root;
  }

  // ---- Rollback DSU（rollback_disjoint_set_union.hpp） ----------------------------------------------
  function rollbackCore(n) {
    const d = {parent: Array.from({length: n}, (_, v) => v), size: Array(n).fill(1), history: [], components: n};
    d.path = v => walk(v, x => (d.parent[x] === x ? -1 : d.parent[x]));
    d.leader = v => last(d.path(v));
    d.merge = (u, v) => {
      u = d.leader(u); v = d.leader(v);
      if (u === v) { d.history.push([-1, -1]); return null; }
      if (d.size[u] < d.size[v]) [u, v] = [v, u];
      d.history.push([u, v]); d.parent[v] = u; d.size[u] += d.size[v]; --d.components;
      return [u, v];
    };
    d.undo = () => {
      const [u, v] = d.history.pop();
      if (u !== -1) { d.size[u] -= d.size[v]; d.parent[v] = v; ++d.components; }
      return [u, v];
    };
    d.fig = (top = v => `サイズ ${d.size[v]}`) => forest(d.parent.map((p, v) => (p === v ? -1 : p)), {top: v => (d.parent[v] === v ? top(v) : undefined)});
    d.state = () => {
      const state = {};
      d.parent.forEach((p, v) => { state[`parent_[${v}]`] = p; state[`size_[${v}]`] = d.size[v]; });
      state.components_ = d.components; state["history_ の長さ"] = d.history.length;
      return state;
    };
    d.historyPanel = hot => ({title: "履歴 history_（末尾から取り消す）", columns: ["#", "残った根 u", "吸収された根 v"],
      rows: d.history.map(([u, v], i) => [i, u === -1 ? "−1（失敗）" : u, v === -1 ? "−1（失敗）" : v]), hot: hot === undefined ? [] : [hot], place: "figure"});
    return d;
  }
  function leadersStep(s, d, u, v, title = "代表元を探す") {
    const pu = d.path(u), pv = d.path(v);
    s.emit(title, `leader(${u}) = ${last(pu)}（${pu.join(" → ")}）、leader(${v}) = ${last(pv)}（${pv.join(" → ")}）。経路圧縮はしないので、親は変わりません。`,
      {active: [...pu, ...pv], hot: [...edgesOf(pu), ...edgesOf(pv)]});
  }
  function rollback(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n), d = rollbackCore(n);
    const s = session(() => ({state: d.state(), fig: d.fig(), panels: [d.historyPanel(hotRow)]}));
    let hotRow;
    s.emit("各頂点が 1 つずつの成分です", "親は自分自身（parent_[v] = v）、サイズは 1、履歴は空です。");
    const undoStep = (title) => {
      const [u, v] = d.undo();
      hotRow = undefined;
      s.emit(title || (u === -1 ? "失敗した merge の記録を取り除く" : `根 ${v} を独立に戻す`),
        u === -1 ? "履歴の末尾は (−1, −1) なので、構造は変えずに記録だけ取り除きます。" : `履歴の末尾 (${u}, ${v}) を取り出し、size_[${u}] を ${d.size[u]} に戻して parent_[${v}] = ${v} にします。成分数は ${d.components} です。`,
        {active: u === -1 ? [] : [u, v]});
    };
    s.run(input.ops, {
      merge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        leadersStep(s, d, u, v);
        const out = d.merge(u, v);
        hotRow = d.history.length - 1;
        if (!out) { s.emit("同じ成分なので併合しない", `merge は false を返します。それでも履歴に (−1, −1) を 1 件積むので、undo 1 回でこの merge を取り消せます。`, {active: [d.leader(u)]}); s.answer(false); return; }
        s.emit(`根 ${out[1]} を根 ${out[0]} の下へつなぐ`, `サイズの大きい根 ${out[0]} を残し（同じなら u 側）、履歴に (${out[0]}, ${out[1]}) を積みます。成分数は ${d.components} です。`, {active: out, hot: [out[1]]});
        s.answer(true);
      },
      snapshot() {
        hotRow = undefined;
        s.answer(d.history.length);
        s.emit(`snapshot() = ${d.history.length}`, `いまの履歴の長さを返すだけです。rollback(${d.history.length}) でこの時点に戻れます。`);
      },
      undo() {
        if (!d.history.length) fail("取り消す履歴がありません（C++ では assert で止まります）。");
        undoStep();
      },
      rollback(t) {
        integer(t, 0, d.history.length, "保存点 t ");
        if (d.history.length === t) { s.emit(`rollback(${t})：戻すものはありません`, `履歴の長さはすでに ${t} です。`); return; }
        s.emit(`rollback(${t})：履歴が ${t} 件になるまで undo する`, `いまの履歴は ${d.history.length} 件です。末尾から ${d.history.length - t} 件を順に取り消します。`, {});
        while (d.history.length > t) undoStep(`undo（rollback(${t}) の途中）`);
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = d.leader(u) === d.leader(v);
        s.answer(answer);
        const pu = d.path(u), pv = d.path(v);
        s.emit(`same(${u}, ${v}) = ${answer}`, `代表元は ${last(pu)} と ${last(pv)} です。`, {active: [...pu, ...pv], hot: [...edgesOf(pu), ...edgesOf(pv)]});
      },
      size(v) {
        V(v);
        const path = d.path(v), r = last(path);
        s.answer(d.size[r]);
        s.emit(`component_size(${v}) = ${d.size[r]}`, `代表元 ${r} の size_ を返します。`, {active: path, hot: edgesOf(path)});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {parent: d.parent, component_count: d.components}};
  }

  // ---- DSU callback と付随データの Rollback（rollback_disjoint_set_union_with_data.hpp） ---------------
  function rollbackWithData(input) {
    const values = input.values;
    if (!Array.isArray(values) || values.length < 1 || values.length > 10 || values.some(x => !Number.isSafeInteger(x) || Math.abs(x) > 1000000))
      fail("初期値は −1000000〜1000000 の整数を 1〜10 個入れてください。");
    const n = values.length, V = vertexOf(n), d = rollbackCore(n), data = values.slice(), dataHistory = [], history = [], tokens = [], counts = [];
    let serial = 0, hotToken, hotData;
    const dataRollback = depth => { while (dataHistory.length > depth) { const {index, old} = dataHistory.pop(); data[index] = old; } };
    const s = session(() => {
      const state = d.state();
      data.forEach((x, v) => { state[`data[${v}]`] = x; });
      state["wrapper の history_ の長さ"] = history.length;
      return {state, fig: d.fig(v => `和 ${data[v]}`), panels: [
        {title: "保存点（snapshot）", columns: ["保存点", "DSU の履歴長", "末尾の通し番号", "Data の履歴長"],
          rows: tokens.map((t, i) => [i, t.depth, t.tail, t.data]), hot: hotToken === undefined ? [] : [hotToken], place: "figure"},
        {title: "wrapper の履歴（merge ごとに Data の履歴長と通し番号）", columns: ["#", "Data の履歴長", "通し番号"], rows: history.map((h, i) => [i, h.before, h.serial]), place: "details"},
        {title: "Data（RollbackArray）の履歴", columns: ["#", "添字", "前の値"], rows: dataHistory.map((h, i) => [i, h.index, h.old]), hot: hotData === undefined ? [] : [hotData], place: "details"},
      ]};
    });
    s.emit("付随データ data を持つ Rollback DSU", "data[v] は成分の和です。merge の callback が根の data を書きかえ、DSU と同じ保存点へ一緒に巻き戻します。");
    const undoOnce = title => {
      const h = history.pop();
      dataRollback(h.before);
      const [u, v] = d.undo();
      hotData = undefined;
      s.emit(title, u === -1 ? "末尾は失敗した merge の記録です。Data の履歴も同じ長さに戻すだけです。"
        : `Data を履歴長 ${h.before} まで戻し（data[${u}] = ${data[u]}）、DSU の (${u}, ${v}) を取り消します。`, {active: u === -1 ? [] : [u, v]});
    };
    s.run(input.ops, {
      snapshot() {
        tokens.push({depth: history.length, tail: history.length ? last(history).serial : 0, data: dataHistory.length});
        hotToken = tokens.length - 1;
        counts.push(d.components);
        s.answer(`保存点 ${tokens.length - 1}`);
        s.emit(`snapshot() → 保存点 ${tokens.length - 1}`, `DSU の履歴長 ${history.length}、末尾の通し番号 ${last(tokens).tail}、Data の snapshot（履歴長 ${dataHistory.length}）を覚えます。`);
      },
      merge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        hotToken = undefined;
        history.push({before: dataHistory.length, serial: ++serial});
        leadersStep(s, d, u, v, `merge(${u}, ${v})：Data の snapshot を積んで代表元を探す`);
        const a = d.leader(u), b = d.leader(v);
        if (a === b) {
          d.history.push([-1, -1]);
          s.emit("同じ成分：callback は呼ばない", "merge は false。wrapper の履歴と DSU の履歴は 1 件ずつ増えるので、undo 1 回で取り消せます。", {active: [a]});
          s.answer(false);
        } else {
          let [x, y] = d.size[a] < d.size[b] ? [b, a] : [a, b];
          dataHistory.push({index: x, old: data[x]}); hotData = dataHistory.length - 1;
          data[x] += data[y];
          s.emit(`callback：data[${x}] = data[${x}] + data[${y}] = ${data[x]}`, `構造を変える直前に callback(data, 残る根 ${x}, 吸収される根 ${y}) を呼びます。RollbackArray の set なので、前の値が Data の履歴に残ります。`, {active: [x, y]});
          d.merge(u, v);
          s.emit(`根 ${y} を根 ${x} の下へつなぐ`, `成分数は ${d.components} です。`, {active: [x, y], hot: [y]});
          s.answer(true);
        }
        counts.push(d.components);
      },
      undo() {
        if (!history.length) fail("取り消す履歴がありません（C++ では assert で止まります）。");
        hotToken = undefined;
        undoOnce("undo()：最後の merge を取り消す");
        counts.push(d.components);
      },
      rollback(i) {
        integer(i, 0, tokens.length - 1, "保存点の番号 i ");
        const t = tokens[i];
        hotToken = i;
        if (t.depth > history.length || (t.depth && history[t.depth - 1].serial !== t.tail)) {
          s.answer("invalid_argument");
          s.emit("invalid_argument：この保存点はいまの履歴の上にありません", `保存点 ${i} は履歴の ${t.depth} 件目（通し番号 ${t.tail}）を指しますが、いまの履歴は${t.depth > history.length ? `${history.length} 件しかありません` : ` ${t.depth} 件目の通し番号が ${history[t.depth - 1].serial} です（巻き戻したあとで別の merge をした枝）`}。C++ は例外を投げ、何も変えません。`);
        } else {
          s.emit(`rollback(保存点 ${i})`, `Data を履歴長 ${t.data} へ、DSU と wrapper の履歴を ${t.depth} 件へ戻します。`);
          dataRollback(t.data);
          while (history.length > t.depth) undoOnce(`undo（rollback(保存点 ${i}) の途中）`);
          s.answer("戻した");
        }
        counts.push(d.components);
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = d.leader(u) === d.leader(v);
        s.answer(answer); counts.push(d.components);
        s.emit(`same(${u}, ${v}) = ${answer}`, `代表元は ${d.leader(u)} と ${d.leader(v)} です。`, {active: [...d.path(u), ...d.path(v)], hot: [...edgesOf(d.path(u)), ...edgesOf(d.path(v))]});
      },
      sum(v) {
        V(v);
        const r = d.leader(v);
        s.answer(data[r]); counts.push(d.components);
        s.emit(`data()[leader(${v})] = ${data[r]}`, `成分の和は代表元 ${r} の data に入っています。`, {active: d.path(v), hot: edgesOf(d.path(v))});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {components: d.components, sums: data, history: counts}};
  }

  // ---- 部分永続 Union-Find（partially_persistent_disjoint_set_union.hpp） ------------------------------
  function partiallyPersistent(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n);
    const parent = Array(n).fill(-1), linkedAt = Array(n).fill(Infinity), sizes = Array.from({length: n}, () => [[0, 1]]);
    let time = 0, view = null;
    const path = (t, v) => walk(v, x => (parent[x] !== -1 && linkedAt[x] <= t ? parent[x] : -1));
    const sizeAt = (r, t) => { let answer = sizes[r][0][1]; for (const [at, size] of sizes[r]) if (at <= t) answer = size; return answer; };
    const s = session(() => {
      const state = {"time_": time};
      parent.forEach((p, v) => { state[`parent_[${v}]`] = p; state[`linked_at_[${v}]`] = linkedAt[v] === Infinity ? "∞" : linkedAt[v]; state[`sizes_[${v}]`] = sizes[v].map(([t, x]) => `${x}@${t}`).join(" "); });
      const t = view === null ? time : view;
      return {state, fig: forest(parent, {edgeLabel: v => `t=${linkedAt[v]}`, edgeClass: v => (linkedAt[v] > t ? "dashed" : undefined),
        top: v => (parent[v] === -1 ? `サイズ ${last(sizes[v])[1]}` : undefined)}),
      panels: [{title: "根のサイズの履歴 sizes_（(時刻, サイズ) の列）", columns: ["頂点", "履歴"], rows: sizes.map((list, v) => [v, list.map(([at, x]) => `(${at}, ${x})`).join(" ")]).filter((_, v) => sizes[v].length > 1 || parent[v] === -1), place: "details"}]};
    });
    s.emit("時刻 0：各頂点が 1 つずつの成分です", "親を付けた時刻 linked_at_ は ∞、サイズの履歴は (0, 1) だけです。図の辺の数は親を付けた時刻です。");
    const query = (t, vertices, title, detail, answer) => {
      view = t;
      const paths = vertices.map(v => path(t, v));
      s.answer(answer);
      s.emit(title, detail(paths), {active: paths.flat(), hot: paths.flatMap(edgesOf)});
      view = null;
    };
    s.run(input.ops, {
      merge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        let a = last(path(time, u)), b = last(path(time, v));
        ++time;
        if (a === b) { s.answer(false); s.emit(`時刻 ${time}：同じ成分なので併合しない`, `merge は false を返しますが、time() は ${time} に進みます。`, {active: [a]}); return; }
        if (last(sizes[a])[1] < last(sizes[b])[1]) [a, b] = [b, a];
        parent[b] = a; linkedAt[b] = time;
        sizes[a].push([time, last(sizes[a])[1] + last(sizes[b])[1]]);
        s.answer(true);
        s.emit(`時刻 ${time}：根 ${b} を根 ${a} の下へつなぐ`, `parent_[${b}] = ${a}、linked_at_[${b}] = ${time}。根 ${a} のサイズの履歴に (${time}, ${last(sizes[a])[1]}) を足します。経路圧縮はしないので、過去の親は書きかえません。`, {active: [a, b], hot: [b]});
      },
      same(t, u, v) {
        integer(t, 0, time, "時刻 t "); V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = last(path(t, u)) === last(path(t, v));
        query(t, [u, v], `same(${t}, ${u}, ${v}) = ${answer}`, ([pu, pv]) => `時刻 ${t} までに付いた親（linked_at_ ≤ ${t}）だけをたどります。点線の辺はまだありません。代表元は ${last(pu)} と ${last(pv)} です。`, answer);
      },
      size(t, v) {
        integer(t, 0, time, "時刻 t "); V(v);
        const r = last(path(t, v)), answer = sizeAt(r, t);
        query(t, [v], `size(${t}, ${v}) = ${answer}`, () => `時刻 ${t} の代表元は ${r} です。sizes_[${r}] の中で時刻が ${t} 以下の最後の値（upper_bound の 1 つ前）を返します。`, answer);
      },
      leader(t, v) {
        integer(t, 0, time, "時刻 t "); V(v);
        const r = last(path(t, v));
        query(t, [v], `leader(${t}, ${v}) = ${r}`, ([p]) => `${p.join(" → ")}。時刻 ${t} より後に付いた親は使いません。`, r);
      },
    });
    return {steps: s.steps, answers: s.answers, result: {time, parent, linked_at: linkedAt.map(t => (t === Infinity ? null : t))}};
  }

  // ---- 完全永続 Union-Find（persistent_disjoint_set_union.hpp） -----------------------------------------
  function persistent(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n);
    const versions = [{data: Array(n).fill(-1), from: null, made: "empty_root()"}];
    let focus = 0, changed = [];
    const path = (r, v) => walk(v, x => versions[r].data[x]);
    const s = session(() => {
      const data = versions[focus].data, state = {"版の数": versions.length, "見ている版": focus};
      data.forEach((x, v) => { state[`data[${v}]`] = x; });
      return {state, fig: forest(data.map(x => (x < 0 ? -1 : x)), {top: v => (data[v] < 0 ? `サイズ ${-data[v]}` : undefined)}),
        panels: [{title: "版の一覧（図は「見ている版」）", columns: ["版", "元の版", "作った操作", "成分数"],
          rows: versions.map((x, i) => [i, x.from === null ? "—" : x.from, x.made, x.data.filter(y => y < 0).length]), hot: [focus], place: "figure"}]};
    });
    s.emit("版 0 = empty_root()：すべて孤立", "data[v] は、根なら −(サイズ)、そうでなければ親です。どの版も書きかえず、merge は新しい版を返します。");
    const version = r => integer(r, 0, versions.length - 1, "版 root ");
    s.run(input.ops, {
      merge(r, u, v) {
        version(r); V(u, "頂点 u "); V(v, "頂点 v ");
        focus = r;
        const pu = path(r, u), pv = path(r, v);
        let a = last(pu), b = last(pv);
        s.emit(`版 ${r} で代表元を探す`, `leader(${r}, ${u}) = ${a}、leader(${r}, ${v}) = ${b}。経路圧縮はしません。`, {active: [...pu, ...pv], hot: [...edgesOf(pu), ...edgesOf(pv)]});
        if (a === b) { s.answer(r); s.emit(`同じ成分なので版 ${r} をそのまま返す`, "新しい版は作りません。返り値は受け取った root と同じです。", {active: [a]}); return; }
        const data = versions[r].data.slice();
        let x = data[a], y = data[b];
        if (x > y) { [a, b] = [b, a]; [x, y] = [y, x]; }
        data[a] = x + y; data[b] = a;
        versions.push({data, from: r, made: `merge(${r}, ${u}, ${v})`});
        focus = versions.length - 1; changed = [a, b];
        s.answer(focus);
        s.emit(`版 ${focus} を作る：根 ${b} を根 ${a} の下へ`, `data[${a}] = ${x + y}、data[${b}] = ${a} の 2 か所だけを変えた版です。版 ${r} はそのまま残ります。`, {active: changed, hot: [b]});
      },
      same(r, u, v) {
        version(r); V(u, "頂点 u "); V(v, "頂点 v ");
        focus = r;
        const pu = path(r, u), pv = path(r, v), answer = last(pu) === last(pv);
        s.answer(answer);
        s.emit(`same(${r}, ${u}, ${v}) = ${answer}`, `版 ${r} で代表元は ${last(pu)} と ${last(pv)} です。`, {active: [...pu, ...pv], hot: [...edgesOf(pu), ...edgesOf(pv)]});
      },
      size(r, v) {
        version(r); V(v);
        focus = r;
        const p = path(r, v), answer = -versions[r].data[last(p)];
        s.answer(answer);
        s.emit(`size(${r}, ${v}) = ${answer}`, `版 ${r} の代表元 ${last(p)} の data は −${answer} です。`, {active: p, hot: edgesOf(p)});
      },
      leader(r, v) {
        version(r); V(v);
        focus = r;
        const p = path(r, v);
        s.answer(last(p));
        s.emit(`leader(${r}, ${v}) = ${last(p)}`, `${p.join(" → ")}。`, {active: p, hot: edgesOf(p)});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {versions: versions.map(x => x.data), from: versions.map(x => x.from)}};
  }

  // ---- 連結成分のモノイド集約（aggregate_disjoint_set_union.hpp） ---------------------------------------
  function checkValues(values, max = 12) {
    if (!Array.isArray(values) || values.length < 1 || values.length > max || values.some(x => !Number.isSafeInteger(x) || Math.abs(x) > 1000000))
      fail(`初期値は −1000000〜1000000 の整数を 1〜${max} 個入れてください。`);
    return values.slice();
  }
  function aggregate(input) {
    const values = checkValues(input.values), n = values.length, V = vertexOf(n), d = plainDsu(n);
    const s = session(() => {
      const state = {};
      d.par.forEach((p, v) => { state[`par[${v}]`] = p; state[`siz[${v}]`] = d.siz[v]; state[`values_[${v}]`] = values[v]; });
      return {state, fig: forest(d.par, {top: v => (d.par[v] === -1 ? `和 ${values[v]}` : undefined)}),
        panels: [{title: "values_（根の値だけを使う）", columns: ["頂点", "values_[v]", "使うか"], rows: values.map((x, v) => [v, x, d.par[v] === -1 ? "根：成分の和" : "根でない：古い値のまま"]), place: "details"}]};
    });
    s.emit("各頂点が 1 つずつの成分です", "values_[v] は成分の集約（ここでは和）で、意味を持つのは根の値だけです。");
    s.run(input.ops, {
      merge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a = compressStep(s, d, u), b = compressStep(s, d, v);
        if (a === b) { s.answer(false); s.emit("同じ成分なので何もしない", `代表元はどちらも ${a} です。merge は false を返します。`, {active: [a]}); return; }
        const x = values[a] + values[b];
        const [keep, gone] = d.merge(a, b);
        values[keep] = x;
        s.answer(true);
        s.emit(`根 ${gone} を根 ${keep} の下へ。values_[${keep}] = ${x}`, `先に x = op(values_[${a}], values_[${b}]) = ${x} を求めてから併合し、残った根に書きます。values_[${gone}] は古い値のまま残りますが、使いません。`, {active: [keep, gone], hot: [gone]});
      },
      add(v, x) {
        V(v); integer(x, -1000000, 1000000, "足す値 x ");
        const r = compressStep(s, d, v);
        values[r] += x;
        s.emit(`add(${v}, ${signed(x)})：values_[${r}] = ${values[r]}`, `寄与は代表元 ${r} にまとめて足します。頂点の値の上書きではありません。`, {active: [v, r], hot: edgesOf(d.path(v))});
      },
      prod(v) {
        V(v);
        const r = compressStep(s, d, v);
        s.answer(values[r]);
        s.emit(`prod(${v}) = ${values[r]}`, `代表元 ${r} の values_ を返します。`, {active: [v, r], hot: edgesOf(d.path(v))});
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a = compressStep(s, d, u), b = compressStep(s, d, v);
        s.answer(a === b);
        s.emit(`same(${u}, ${v}) = ${a === b}`, `代表元は ${a} と ${b} です。`, {active: [u, v, a, b]});
      },
      size(v) {
        V(v);
        const r = compressStep(s, d, v);
        s.answer(d.siz[r]);
        s.emit(`size(${v}) = ${d.siz[r]}`, `代表元 ${r} の siz を返します。`, {active: [v, r]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {parent: d.par, values}};
  }

  // ---- 加算操作付き DSU（additive_disjoint_set_union.hpp） --------------------------------------------
  const plus = x => (x > 0 ? `+${x}` : x < 0 ? `−${-x}` : "0");
  function additive(input) {
    const base = checkValues(input.values), n = base.length, V = vertexOf(n);
    const parent = Array(n).fill(-1), offset = Array(n).fill(0), sum = base.slice();
    let components = n;
    const path = v => walk(v, x => (parent[x] < 0 ? -1 : parent[x]));
    const value = v => base[v] + path(v).reduce((acc, x) => acc + offset[x], 0);
    const s = session(() => {
      const state = {components_: components};
      parent.forEach((p, v) => { state[`parent_[${v}]`] = p; state[`offset_[${v}]`] = offset[v]; state[`base_[${v}]`] = base[v]; state[`sum_[${v}]`] = sum[v]; });
      return {state, fig: forest(parent.map(p => (p < 0 ? -1 : p)), {edgeLabel: v => plus(offset[v]), top: v => (parent[v] < 0 ? `tag ${plus(offset[v])}` : undefined), sub: v => `値 ${value(v)}`}),
        panels: [{title: "根ごとの値（tag = 成分全体に足した量、和 = 成分の値の合計）", columns: ["根", "サイズ", "tag offset_[r]", "和 sum_[r]"],
          rows: parent.map((p, v) => [v, -p, offset[v], sum[v]]).filter((_, v) => parent[v] < 0), place: "figure"}]};
    });
    s.emit("各頂点が 1 つずつの成分です", "頂点の値 = base_[v] + （v から根までの offset_ の和）。辺の数は子の offset_、根の tag は成分全体に足した量です。");
    const leader = v => {
      const p = path(v), r = last(p), moved = [];
      for (let i = p.length - 2; i >= 0; --i) {
        const x = p[i], old = parent[x];
        if (old !== r) { offset[x] += offset[old]; parent[x] = r; moved.push(x); }
      }
      if (moved.length) s.emit(`経路圧縮：${moved.join("・")} を根 ${r} へつなぎ、offset_ を足し込む`,
        `${p.join(" → ")} とたどります。親を根に付け替えるとき、元の親の offset_ を自分の offset_ に足すので、頂点の値は変わりません。`, {active: p, hot: edgesOf(p)});
      return r;
    };
    s.run(input.ops, {
      merge(a, b) {
        V(a, "頂点 u "); V(b, "頂点 v ");
        let u = leader(a), v = leader(b);
        if (u === v) { s.answer(false); s.emit("同じ成分なので何もしない", `代表元はどちらも ${u} です。merge は false を返します。`, {active: [u]}); return; }
        if (parent[u] > parent[v]) [u, v] = [v, u];
        const before = offset[v];
        offset[v] -= offset[u]; parent[u] += parent[v]; parent[v] = u; sum[u] += sum[v]; --components;
        s.answer(true);
        s.emit(`根 ${v} を根 ${u} の下へ：offset_[${v}] = ${before} − ${signed(offset[u])} = ${offset[v]}`,
          `根 ${u} の tag ${plus(offset[u])} は、併合より前に ${u} の成分へ足した量です。${v} の成分には届いていないので、offset_[${v}] から引いて打ち消します。どの頂点の値も変わらず、これからの tag だけを共有します。和は ${sum[u]} です。`, {active: [u, v], hot: [v]});
      },
      add_component(v, x) {
        V(v); integer(x, -1000000, 1000000, "足す値 x ");
        const r = leader(v);
        offset[r] += x; sum[r] += x * -parent[r];
        s.emit(`add_component(${v}, ${signed(x)})：根 ${r} の tag に足す`, `成分のすべての頂点に ${signed(x)} を足すことになります。和には ${signed(x)} × サイズ ${-parent[r]} を足します。`, {active: [v, r]});
      },
      add_vertex(v, x) {
        V(v); integer(x, -1000000, 1000000, "足す値 x ");
        const r = leader(v);
        base[v] += x; sum[r] += x;
        s.emit(`add_vertex(${v}, ${signed(x)})：base_[${v}] だけに足す`, `${v === r ? `${v} は代表元ですが、tag ではなく base_ に足すので、ほかの頂点へは広がりません。` : `頂点 ${v} の base_ だけを変えます。`}和には ${signed(x)} を足します。`, {active: [v]});
      },
      get(v) {
        V(v);
        const r = leader(v), answer = base[v] + (v === r ? offset[r] : offset[v] + offset[r]);
        s.answer(answer);
        s.emit(`get(${v}) = ${answer}`, v === r ? `代表元なので base_[${v}] + offset_[${v}] = ${base[v]} + ${signed(offset[v])}。` : `base_[${v}] + offset_[${v}] + offset_[${r}] = ${base[v]} + ${signed(offset[v])} + ${signed(offset[r])}。`, {active: [v, r], hot: v === r ? [] : [v]});
      },
      component_sum(v) {
        V(v);
        const r = leader(v);
        s.answer(sum[r]);
        s.emit(`component_sum(${v}) = ${sum[r]}`, `代表元 ${r} の sum_ を返します。`, {active: [v, r]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {values: base.map((_, v) => value(v)), sums: base.map((_, v) => sum[last(path(v))])}};
  }

  // ---- 二部グラフ判定付き Union-Find（bipartite_disjoint_set_union.hpp） ---------------------------------
  function bipartite(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n);
    const parent = Array.from({length: n}, (_, v) => v), size = Array(n).fill(1), parity = Array(n).fill(0), bad = Array(n).fill(false), added = [];
    let badCount = 0;
    const path = v => walk(v, x => (parent[x] === x ? -1 : parent[x]));
    const color = v => path(v).slice(0, -1).reduce((acc, x) => acc ^ parity[x], 0);
    const s = session(() => {
      const state = {bad_count_: badCount};
      parent.forEach((p, v) => { state[`parent_[${v}]`] = p; state[`parity_[${v}]`] = parity[v]; state[`size_[${v}]`] = size[v]; state[`bad_[${v}]`] = bad[v]; });
      return {state, fig: forest(parent.map((p, v) => (p === v ? -1 : p)), {edgeLabel: v => `差 ${parity[v]}`, sub: v => `色 ${color(v)}`,
        top: v => (parent[v] === v ? (bad[v] ? "奇閉路あり" : "二部") : undefined)}),
        panels: [{title: "足した辺（入力のグラフ）", columns: ["#", "辺", "両端の色", "add_edge の答え"], rows: added.map((e, i) => [i, `${e.u} − ${e.v}`, e.colors, e.answer]), hot: added.length ? [added.length - 1] : [], place: "figure"}]};
    });
    s.emit("各頂点が 1 つずつの成分です", "parity_ は親との色の差（0 か 1）、色は根からの差の XOR です。辺の両端の色が同じで同じ成分なら奇閉路です。");
    const find = v => {
      const p = path(v), r = last(p), moved = [];
      for (let i = p.length - 2; i >= 0; --i) {
        const x = p[i], old = parent[x];
        if (old !== r) { parity[x] ^= parity[old]; parent[x] = r; moved.push(x); }
      }
      if (moved.length) s.emit(`経路圧縮：${moved.join("・")} を根 ${r} へつなぎ、parity_ を根との差にする`, `${p.join(" → ")} とたどり、元の親の parity_ を XOR します。色は変わりません。`, {active: p, hot: edgesOf(p)});
      return [r, v === r ? 0 : parity[v]];
    };
    s.run(input.ops, {
      add_edge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        let [a, x] = find(u), [b, y] = find(v);
        const entry = {u, v, colors: `${x} と ${y}`};
        added.push(entry);
        if (a === b) {
          const odd = x === y;
          if (odd && !bad[a]) { bad[a] = true; ++badCount; }
          entry.answer = !bad[a];
          s.answer(!bad[a]);
          s.emit(odd ? `同じ色の ${u} と ${v} を結ぶ：奇閉路` : `色の違う ${u} と ${v} を結ぶ：二部のまま`,
            `どちらも根 ${a} の成分です。${odd ? (u === v ? "自己ループは長さ 1 の奇閉路です。" : "両端の色が同じなので、この辺で奇閉路ができます。") : "両端の色が違うので、二部性は保たれます。"}bad_[${a}] = ${bad[a]}。add_edge はこの成分が二部なら true を返します（全体の判定は is_bipartite）。`, {active: [u, v, a]});
          return;
        }
        if (size[a] < size[b]) [a, b] = [b, a];
        badCount -= Number(bad[a]) + Number(bad[b]);
        parent[b] = a; parity[b] = x ^ y ^ 1; size[a] += size[b]; bad[a] = bad[a] || bad[b];
        badCount += Number(bad[a]);
        entry.answer = !bad[a];
        s.answer(!bad[a]);
        s.emit(`根 ${b} を根 ${a} の下へ：parity_[${b}] = ${x} ⊕ ${y} ⊕ 1 = ${parity[b]}`, `辺の両端 ${u}・${v} の色が違うように、根どうしの差を決めます（両端の色 ${x}・${y}）。成分の二部性は ${!bad[a]} です。`, {active: [a, b, u, v], hot: [b]});
      },
      is_bipartite() {
        s.answer(badCount === 0);
        s.emit(`is_bipartite() = ${badCount === 0}`, `奇閉路を持つ成分の数 bad_count_ は ${badCount} です。`);
      },
      component_is_bipartite(v) {
        V(v);
        const [r] = find(v);
        s.answer(!bad[r]);
        s.emit(`component_is_bipartite(${v}) = ${!bad[r]}`, `代表元 ${r} の bad_ は ${bad[r]} です。`, {active: [v, r]});
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const [a] = find(u), [b] = find(v);
        s.answer(a === b);
        s.emit(`same(${u}, ${v}) = ${a === b}`, `代表元は ${a} と ${b} です。`, {active: [u, v, a, b]});
      },
      size(v) {
        V(v);
        const [r] = find(v);
        s.answer(size[r]);
        s.emit(`size(${v}) = ${size[r]}`, `代表元 ${r} の size_ を返します。`, {active: [v, r]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {is_bipartite: badCount === 0, components: parent.map((_, v) => last(path(v)))}};
  }

  // ---- 区間 Union-Find（interval_disjoint_set_union.hpp） -----------------------------------------------
  function interval(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n), d = plainDsu(n), next = Array.from({length: n + 1}, (_, i) => i);
    let hot = [];
    const s = session(() => {
      const state = {};
      d.par.forEach((p, v) => { state[`par[${v}]`] = p; state[`siz[${v}]`] = d.siz[v]; });
      next.forEach((x, i) => { state[`next_[${i}]`] = x; });
      return {state, fig: forest(d.par, {top: v => (d.par[v] === -1 ? `サイズ ${d.siz[v]}` : undefined)}),
        panels: [{title: "next_（next_[i] = i の境界 i | i + 1 はまだ結んでいない）", strip: next.slice(), labels: next.map((_, i) => i), hot, place: "figure"}]};
    });
    s.emit("各頂点が 1 つずつの成分です", "next_[i] = i なら、頂点 i と i + 1 の境界はまだ結んでいません。結んだ境界は next_ で飛ばします。");
    const nextOf = x => {
      const p = walk(x, i => (next[i] === i ? -1 : next[i])), r = last(p), moved = p.slice(0, -1).filter(i => next[i] !== r);
      for (const i of p.slice(0, -1)) next[i] = r;
      return {r, p, moved};
    };
    s.run(input.ops, {
      merge(l, r) {
        integer(l, 0, n, "左端 l "); integer(r, l, n, "右端 r（l 以上）");
        let count = 0, {r: i, p} = nextOf(l);
        hot = [i];
        s.emit(`merge(${l}, ${r})：最初の境界 next(${l}) = ${i}`, p.length > 1 ? `${p.join(" → ")} と結んだ境界を飛ばし、たどった next_ を ${i} に付け替えます。` : `境界 ${l} | ${l + 1} はまだ結んでいません。`);
        if (!(i + 1 < r)) { hot = []; s.answer(0); s.emit("結ぶ境界はありません", `i + 1 < r を満たさないので終わります。merge は 0 を返します。`); return; }
        for (; i + 1 < r; i = nextOf(i).r) {
          compressStep(s, d, i); compressStep(s, d, i + 1);
          const merged = d.merge(i, i + 1);
          count += merged ? 1 : 0;
          const after = nextOf(i + 1).r;
          next[i] = after;
          hot = [i];
          s.emit(`境界 ${i} | ${i + 1} を結ぶ（${merged ? "新しく併合" : "すでに同じ成分"}）`, `${merged ? `merge(${i}, ${i + 1}) で根 ${merged[1]} を ${merged[0]} の下へつなぎます。` : "別の経路ですでにつながっていたので、数えません。"}next_[${i}] = next(${i + 1}) = ${after} として、この境界を今後飛ばします。`, {active: [i, i + 1], hot: merged ? [merged[1]] : []});
        }
        hot = [];
        s.answer(count);
        s.emit(`merge(${l}, ${r}) = ${count}`, `[${l}, ${r}) の隣り合う頂点をすべてつなぎ終えました。新しく併合した回数を返します。`);
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a = compressStep(s, d, u), b = compressStep(s, d, v);
        s.answer(a === b);
        s.emit(`same(${u}, ${v}) = ${a === b}`, `代表元は ${a} と ${b} です。`, {active: [u, v, a, b]});
      },
      size(v) {
        V(v);
        const r = compressStep(s, d, v);
        s.answer(d.siz[r]);
        s.emit(`size(${v}) = ${d.siz[r]}`, `代表元 ${r} の siz を返します。`, {active: [v, r]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {components: d.count, next}};
  }

  // ---- マージ履歴木（merge_tree.hpp） ---------------------------------------------------------------------
  function mergeTree(input) {
    const n = integer(input.n, 1, 10, "頂点数 n "), V = vertexOf(n), d = plainDsu(n), top = Array.from({length: n}, (_, v) => v);
    const parent = Array(n).fill(-1), children = Array.from({length: n}, () => [-1, -1]), madeBy = Array(n).fill(null);
    const s = session(() => {
      const state = {};
      parent.forEach((p, k) => { state[`parent[${k}]`] = p; });
      top.forEach((t, v) => { state[`top_[${v}]`] = t; });
      const edges = [];
      children.forEach(([a, b], k) => { if (a >= 0) edges.push([k, a], [k, b]); });
      return {state, fig: {n: parent.length, labels: parent.map((_, k) => String(k)), edges, roots: parent.map(p => p === -1),
        sub: parent.map((_, k) => (k >= n ? `${madeBy[k] + 1} 番目の操作` : "元の頂点")), top: undefined},
      panels: [{title: "内部の Union-Find（元の頂点）", columns: ["元の頂点", "par", "代表元", "top_[代表元]"], rows: d.par.map((p, v) => { const r = last(d.path(v)); return [v, p, r, top[r]]; }), place: "details"}]};
    });
    s.emit("葉 0〜n − 1 だけの森", "成功した併合ごとに、2 つの成分の今の根を子にした新しい頂点を作ります。内部の Union-Find は、元の頂点の成分と、その成分の今の根 top_ を持ちます。");
    s.run(input.ops, {
      merge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a0 = compressStep(s, d, u), b0 = compressStep(s, d, v);
        if (a0 === b0) { s.answer(top[a0]); s.emit(`同じ成分なので今の根 ${top[a0]} を返す`, "新しい頂点は作りません。", {active: [top[a0]]}); return; }
        const a = top[a0], b = top[b0], k = parent.length;
        parent[a] = parent[b] = k; parent.push(-1); children.push([a, b]); madeBy.push(s.op);
        d.merge(a0, b0); top[d.leader(a0).root] = k;
        s.answer(k);
        s.emit(`頂点 ${k} を作り、${a} と ${b} を子にする`, `children[${k}] = {${a}, ${b}}、parent[${a}] = parent[${b}] = ${k}。内部の Union-Find も併合し、top_[代表元] = ${k} にします。merge は ${k} を返します。`, {active: [k, a, b], hot: [a, b]});
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a = compressStep(s, d, u), b = compressStep(s, d, v);
        s.answer(a === b);
        s.emit(`same(${u}, ${v}) = ${a === b}`, `内部の Union-Find で代表元は ${a} と ${b} です。`, {active: [u, v]});
      },
      component_root(v) {
        V(v);
        const r = compressStep(s, d, v);
        s.answer(top[r]);
        s.emit(`component_root(${v}) = ${top[r]}`, `内部の代表元 ${r} の top_ が、${v} を含む部分木の根です。`, {active: [v, top[r]]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {parent, children: children.slice(n)}};
  }

  // ---- 動的 Union-Find（dynamic_disjoint_set_union.hpp） -----------------------------------------------
  function dynamicDsu(input) {
    const keys = [], parent = [], index = new Map();
    let components = 0;
    const path = v => walk(v, x => (parent[x] < 0 ? -1 : parent[x]));
    const s = session(() => {
      const state = {components_: components};
      [...index.keys()].sort().forEach(key => { state[`index_["${key}"]`] = index.get(key); });
      parent.forEach((p, v) => { state[`parent_[${v}]`] = p; });
      return {state, fig: forest(parent.map(p => (p < 0 ? -1 : p)), {labels: keys.slice(), sub: v => `ID ${v}`, top: v => (parent[v] < 0 ? `サイズ ${-parent[v]}` : undefined)}),
        panels: [{title: "index_（std::map：ラベルの順）", columns: ["ラベル", "ID"], rows: [...index.keys()].sort().map(key => [key, index.get(key)]), place: "figure"}]};
    });
    s.emit("頂点はまだありません", "ラベルを初めて使ったときに ID を振って頂点を足します。ID は足した順の 0, 1, 2, … です。");
    const check = key => {
      if (typeof key !== "string" || !/^[A-Za-z0-9_]{1,12}$/.test(key)) fail(`ラベル「${key}」は英数字と _ の 1〜12 文字にしてください。`);
      return key;
    };
    const add = key => {
      check(key);
      if (index.has(key)) return index.get(key);
      if (keys.length >= 12) fail("頂点は 12 個までにしてください。");
      const v = keys.length;
      index.set(key, v); keys.push(key); parent.push(-1); ++components;
      s.emit(`add("${key}")：ID ${v} の頂点を足す`, `辞書になかったので、ID ${v} を振って 1 頂点の成分を作ります。成分数は ${components} です。`, {active: [v]});
      return v;
    };
    const rootOf = v => {
      const p = path(v), r = last(p), moved = p.slice(0, -1).filter(x => parent[x] !== r);
      for (const x of p.slice(0, -1)) parent[x] = r;
      if (moved.length) s.emit(`経路圧縮：ID ${moved.join("・")} を根 ${r} へつなぐ`, `${p.map(x => keys[x]).join(" → ")} とたどります。`, {active: p, hot: edgesOf(p)});
      return r;
    };
    s.run(input.ops, {
      merge(a, b) {
        let u = rootOf(add(a)), v = rootOf(add(b));
        if (u === v) { s.answer(false); s.emit("同じ成分なので何もしない", `どちらも代表元 ${keys[u]}（ID ${u}）の成分です。merge は false を返します。`, {active: [u]}); return; }
        if (parent[u] > parent[v]) [u, v] = [v, u];
        parent[u] += parent[v]; parent[v] = u; --components;
        s.answer(true);
        s.emit(`根 ${keys[v]} を根 ${keys[u]} の下へつなぐ`, `サイズの大きい根（同じなら 1 つ目のラベルの側）を残します。成分数は ${components} です。`, {active: [u, v], hot: [v]});
      },
      same(a, b) {
        const u = add(a), v = add(b), answer = rootOf(u) === rootOf(v);
        s.answer(answer);
        s.emit(`same("${a}", "${b}") = ${answer}`, "same も未登録のラベルを頂点として足します。", {active: [u, v]});
      },
      size(a) {
        const r = rootOf(add(a));
        s.answer(-parent[r]);
        s.emit(`size("${a}") = ${-parent[r]}`, `代表元 ${keys[r]} の −parent_ を返します。`, {active: [index.get(a), r]});
      },
      contains(a) {
        check(a);
        s.answer(index.has(a));
        s.emit(`contains("${a}") = ${index.has(a)}`, "contains は頂点を足しません。");
      },
    });
    return {steps: s.steps, answers: s.answers, result: {labels: keys, groups: parent.map((_, v) => last(path(v)))}};
  }

  // ---- 非可換群上の Potentialized DSU（group_potentialized_disjoint_set_union.hpp） ------------------------
  // 群は {0, 1, 2} の置換。"120" は 0→1, 1→2, 2→0。op(a, b)[i] = a[b[i]]（b を先に適用）。
  const E = "012";
  const op = (a, b) => [0, 1, 2].map(i => a[Number(b[i])]).join("");
  const inverse = a => { const b = []; for (let i = 0; i < 3; ++i) b[Number(a[i])] = String(i); return b.join(""); };
  function permutation(w) {
    const text = String(w);
    if (!/^[012]{3}$/.test(text) || new Set(text).size !== 3) fail(`置換「${w}」は 0・1・2 を 1 回ずつ並べた 3 文字（例 120）にしてください。`);
    return text;
  }
  function groupPotential(input) {
    const n = integer(input.n, 1, 10, "頂点数 n "), V = vertexOf(n), parent = Array(n).fill(-1), weight = Array(n).fill(E), printed = [];
    let components = n;
    const path = v => walk(v, x => (parent[x] < 0 ? -1 : parent[x]));
    const potential = v => path(v).slice(0, -1).reverse().reduce((acc, x) => op(acc, weight[x]), E);
    const s = session(() => {
      const state = {components_: components};
      parent.forEach((p, v) => { state[`parent_[${v}]`] = p; state[`weight_[${v}]`] = weight[v]; });
      return {state, fig: forest(parent.map(p => (p < 0 ? -1 : p)), {edgeLabel: v => weight[v], sub: v => `P = ${potential(v)}`, top: v => (parent[v] < 0 ? `サイズ ${-parent[v]}` : undefined)}), panels: []};
    });
    s.emit("各頂点が 1 つずつの成分です", "辺の文字は weight_[子] = inverse(P[親])·P[子]、頂点の下は代表元から見た P です。置換 120 は 0→1, 1→2, 2→0 で、積 a·b は b を先に適用します。");
    const leader = v => {
      const p = path(v), r = last(p), moved = [];
      for (let i = p.length - 2; i >= 0; --i) {
        const x = p[i], old = parent[x];
        if (old !== r) { weight[x] = op(weight[old], weight[x]); parent[x] = r; moved.push(x); }
      }
      if (moved.length) s.emit(`経路圧縮：${moved.join("・")} を根 ${r} へつなぐ`, `weight_[x] = weight_[親]·weight_[x] と、根に近い側を左に掛けます。積の順序を入れ替えないので、非可換でも P は変わりません。`, {active: p, hot: edgesOf(p)});
      return r;
    };
    const show = answer => (answer === null ? ["nullopt"] : answer.split(""));
    s.run(input.ops, {
      merge(u, v, w) {
        V(u, "頂点 u "); V(v, "頂点 v "); w = permutation(w);
        let a = leader(u), b = leader(v);
        if (a === b) {
          const known = op(inverse(weight[u]), weight[v]), result = known === w ? "AlreadyConsistent" : "Contradiction";
          s.answer(result);
          s.emit(result === "AlreadyConsistent" ? "既に同じ成分：制約と一致" : "矛盾する制約は採用しない", `inverse(P[${u}])·P[${v}] = inverse(${weight[u]})·${weight[v]} = ${known}。w = ${w} と${known === w ? "一致するので AlreadyConsistent" : "異なるので Contradiction を返し、何も変えません"}。`, {active: [u, v]});
          return;
        }
        let shift = op(op(weight[u], w), inverse(weight[v]));
        const formula = `weight_[${u}]·w·inverse(weight_[${v}]) = ${weight[u]}·${w}·${inverse(weight[v])} = ${shift}`;
        let swapped = false;
        if (-parent[a] < -parent[b]) { [a, b] = [b, a]; shift = inverse(shift); swapped = true; }
        parent[a] += parent[b]; parent[b] = a; weight[b] = shift; --components;
        s.answer("Merged");
        s.emit(`根 ${b} を根 ${a} の下へ：weight_[${b}] = ${shift}`, `根どうしの差は ${formula}。${swapped ? `小さい成分を下につなぐため向きが逆になり、逆元 ${shift} を使います。` : ""}Merged を返します。`, {active: [a, b, u, v], hot: [b]});
      },
      diff(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const a = leader(u), b = leader(v), answer = a === b ? op(inverse(weight[u]), weight[v]) : null;
        s.answer(answer === null ? "nullopt" : answer); printed.push(...show(answer));
        s.emit(`diff(${u}, ${v}) = ${answer === null ? "nullopt" : answer}`, answer === null ? "別の成分なので nullopt です。" : `inverse(P[${u}])·P[${v}] = inverse(${weight[u]})·${weight[v]} = ${answer}。`, {active: [u, v]});
      },
      potential(v) {
        V(v);
        const r = leader(v);
        s.answer(weight[v]); printed.push(...show(weight[v]));
        s.emit(`potential(${v}) = ${weight[v]}`, `代表元 ${r} から見た差です。代表元が変わると、この値も変わります。`, {active: [v, r]});
      },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = leader(u) === leader(v);
        s.answer(answer);
        s.emit(`same(${u}, ${v}) = ${answer}`, "", {active: [u, v]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: printed};
  }

  // ---- Fully Dynamic Connectivity（fully_dynamic_connectivity.hpp） ---------------------------------------
  function fullyDynamic(input) {
    const n = integer(input.n, 1, 10, "頂点数 n "), V = vertexOf(n), edges = [], printed = [];
    let components = n, scan = [];
    const treeAdj = v => edges.map((e, id) => [e, id]).filter(([e]) => e.active && e.tree && (e.u === v || e.v === v)).map(([, id]) => id);
    const incident = v => edges.map((e, id) => [e, id]).filter(([e]) => e.active && (e.u === v || e.v === v)).map(([, id]) => id);
    const reach = start => {   // 全域森（木の辺だけ）で start から届く頂点。C++ と同じ順で集める
      const seen = new Set([start]), order = [start];
      for (let i = 0; i < order.length; ++i) for (const id of treeAdj(order[i])) {
        const next = edges[id].u ^ edges[id].v ^ order[i];
        if (!seen.has(next)) { seen.add(next); order.push(next); }
      }
      return order;
    };
    const kind = e => (!e.active ? "削除済み" : e.tree ? "木の辺" : "木に入らない辺");
    const s = session(() => {
      const state = {components_: components};
      edges.forEach((e, id) => { state[`辺 #${id}（${e.u}−${e.v}）`] = kind(e); });
      return {state, fig: {n, labels: Array.from({length: n}, (_, v) => String(v)), undirected: true,
        edges: edges.map((e, id) => [e.u, e.v, `#${id}`, !e.active ? "hidden" : e.tree ? undefined : "dashed"]), roots: Array(n).fill(false)},
      panels: [{title: "辺の一覧（実線 = 全域森の木の辺、点線 = 木に入らない辺）", columns: ["辺 ID", "端点", "状態"], rows: edges.map((e, id) => [id, `${e.u} − ${e.v}`, kind(e)]), hot: scan, place: "figure"}]};
    });
    s.emit("辺のないグラフ", "全域森（各成分をつなぐ木の辺）を持ちます。C++ は全域森をオイラーツアー木で持ち、連結判定と成分の大きさをそこから求めます。");
    s.run(input.ops, {
      add_edge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        if (edges.length >= 20) fail("辺は 20 本までにしてください。");
        const id = edges.length, linked = !reach(u).includes(v);
        edges.push({u, v, active: true, tree: linked});
        if (linked) --components;
        scan = [id];
        s.answer(id);
        s.emit(`add_edge(${u}, ${v}) = 辺 #${id}：${linked ? "木の辺にする" : "木に入らない辺"}`, linked ? `${u} と ${v} は全域森でつながっていなかったので、この辺で 2 つの木を link します。成分数は ${components} です。` : `${u} と ${v} はすでに全域森でつながっているので、木には入れず、代わりの辺の候補として持っておきます。`, {active: [u, v], hot: [id]});
      },
      remove_edge(id) {
        integer(id, 0, 1000, "辺 ID ");
        if (id >= edges.length || !edges[id].active) { scan = []; s.answer(false); s.emit(`remove_edge(${id}) = false`, id >= edges.length ? "まだ発行していない ID です。何も変えません。" : "すでに削除した辺です。何も変えません。"); return; }
        const e = edges[id];
        e.active = false;
        if (!e.tree) { scan = [id]; s.answer(true); s.emit(`remove_edge(${id})：木に入らない辺を消す`, "全域森は変わらず、連結性も変わりません。", {active: [e.u, e.v]}); return; }
        e.tree = false; ++components;
        const su = reach(e.u).length, sv = reach(e.v).length, start = su <= sv ? e.u : e.v;
        scan = [id];
        s.emit(`remove_edge(${id})：木の辺を cut する`, `全域森が 2 つに分かれます（${e.u} 側 ${su} 頂点、${e.v} 側 ${sv} 頂点）。小さい側の ${start} から代わりの辺を探します。`, {active: [e.u, e.v]});
        const side = reach(start), seen = new Set(side);
        for (const v of side) for (const other of incident(v)) {
          const f = edges[other], next = f.u ^ f.v ^ v;
          if (!seen.has(next)) {
            f.tree = true; --components; scan = [other];
            s.answer(true);
            s.emit(`代わりの辺 #${other} を木の辺にする`, `小さい側 {${side.join(", ")}} の頂点 ${v} から出る辺 #${other} の先 ${next} は反対側にあるので、これで再びつなぎます。成分数は ${components} です。`, {active: [...side, next], hot: [other]});
            return;
          }
        }
        scan = [];
        s.answer(true);
        s.emit("代わりの辺はないので成分が分かれる", `小さい側 {${side.join(", ")}} から出る辺は、どれも同じ側の中で閉じています。成分数は ${components} です。`, {active: side});
      },
      connected(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = reach(u).includes(v);
        scan = []; s.answer(answer); printed.push(answer ? "1" : "0");
        s.emit(`connected(${u}, ${v}) = ${answer}`, "全域森で同じ木にあるかを調べます。", {active: [u, v]});
      },
      component_size(v) {
        V(v);
        const side = reach(v);
        scan = []; s.answer(side.length); printed.push(String(side.length));
        s.emit(`component_size(${v}) = ${side.length}`, `全域森で ${v} を含む木の頂点数です。`, {active: side});
      },
      component_count() {
        scan = []; s.answer(components); printed.push(String(components));
        s.emit(`component_count() = ${components}`, "辺を足して木をつなぐと 1 減り、代わりのない木の辺を消すと 1 増えます。");
      },
    });
    return {steps: s.steps, answers: s.answers, result: printed};
  }

  // ---- Parallel Union-Find（parallel_disjoint_set_union.hpp） ---------------------------------------------
  function parallel(input) {
    const n = integer(input.n, 1, 16, "頂点数 n "), V = vertexOf(n), levels = [plainDsu(n)];
    for (let k = 1; 2 ** k <= n; ++k) levels.push(plainDsu(n - 2 ** k + 1));
    let cells = [];
    const s = session(() => {
      const state = {};
      levels.forEach((d, k) => d.par.forEach((_, i) => { state[`層 ${k} の leader(${i})`] = last(d.path(i)); }));
      return {state, fig: forest(levels[0].par, {top: v => (levels[0].par[v] === -1 ? `サイズ ${levels[0].siz[v]}` : undefined)}),
        panels: [{title: "各層の代表元（層 k のマス i は区間 [i, i + 2^k) を表す。同じ値の区間どうしは位置ごとに併合済み）",
          grid: levels.map(d => d.par.map((_, i) => last(d.path(i)))), rowLabels: levels.map((_, k) => `長さ ${2 ** k}`), hot: cells, place: "figure"}]};
    });
    s.emit("各層の Union-Find は独立した要素だけ", "層 k は長さ 2^k の区間の組を表す Union-Find です。層 0 が本当の頂点の Union-Find です。");
    const unite = (k, a, b) => {
      const merged = levels[k].merge(a, b);
      cells = [[k, a], [k, b]];
      if (!merged) { s.emit(`長さ ${2 ** k}：[${a}, ${a + 2 ** k}) と [${b}, ${b + 2 ** k}) はもう併合済み`, "この組は前に処理したので、下の層へは伝えずに止めます。"); return; }
      s.emit(`長さ ${2 ** k}：[${a}, ${a + 2 ** k}) と [${b}, ${b + 2 ** k}) を初めて併合`, k ? `下の層へ、前半どうし（${a} と ${b}）と後半どうし（${a + 2 ** (k - 1)} と ${b + 2 ** (k - 1)}）として伝えます。` : `頂点 ${a} と ${b} を併合しました。`, k ? {} : {active: [a, b], hot: [merged[1]]});
      if (!k) return;
      unite(k - 1, a, b); unite(k - 1, a + 2 ** (k - 1), b + 2 ** (k - 1));
    };
    s.run(input.ops, {
      merge_ranges(a, b, length) {
        integer(a, 0, n, "開始 a "); integer(b, 0, n, "開始 b ");
        integer(length, 0, Math.min(n - a, n - b), "長さ length ");
        if (!length) { cells = []; s.emit("長さ 0 なので何もしない", ""); return; }
        let k = 0;
        while (2 ** (k + 1) <= length) ++k;
        cells = [];
        s.emit(`merge_ranges(${a}, ${b}, ${length})：長さ ${2 ** k} の 2 組に分ける`, `[${a}, ${a + length}) と [${b}, ${b + length}) を、先頭からと末尾からの長さ ${2 ** k} の区間 2 組で覆います（重なってもよい）。`);
        unite(k, a, b); unite(k, a + length - 2 ** k, b + length - 2 ** k);
      },
      merge(a, b) {
        V(a, "頂点 a "); V(b, "頂点 b ");
        const merged = levels[0].merge(a, b);
        cells = [[0, a], [0, b]];
        s.answer(!!merged);
        s.emit(`merge(${a}, ${b}) = ${!!merged}`, "層 0 だけを併合します。上の層は変えません。", merged ? {active: [a, b], hot: [merged[1]]} : {active: [a, b]});
      },
      same(a, b) {
        V(a, "頂点 a "); V(b, "頂点 b ");
        const answer = levels[0].leader(a).root === levels[0].leader(b).root;
        cells = [[0, a], [0, b]];
        s.answer(answer);
        s.emit(`same(${a}, ${b}) = ${answer}`, "層 0 の Union-Find で調べます。", {active: [a, b]});
      },
      size(v) {
        V(v);
        const r = levels[0].leader(v).root;
        cells = [[0, v]];
        s.answer(levels[0].siz[r]);
        s.emit(`size(${v}) = ${levels[0].siz[r]}`, "", {active: [v, r]});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {groups: levels[0].par.map((_, v) => last(levels[0].path(v))), components: levels[0].count}};
  }

  // ---- Incremental Bridge Connectivity（incremental_bridge_connectivity.hpp） -----------------------------
  function incrementalBridge(input) {
    const n = integer(input.n, 1, 12, "頂点数 n "), V = vertexOf(n);
    const block = Array.from({length: n}, (_, v) => v), component = block.slice(), size = Array(n).fill(1), parent = Array(n).fill(-1);
    let bridges = 0;
    const blockOf = v => { if (v < 0) return -1; let r = v; while (block[r] !== r) r = block[r]; while (v !== r) { const x = block[v]; block[v] = r; v = x; } return r; };
    const componentOf = v => { v = blockOf(v); let r = v; while (component[r] !== r) r = blockOf(component[r]); while (v !== r) { const x = blockOf(component[v]); component[v] = r; v = x; } return r; };
    const peekBlock = v => { while (block[v] !== v) v = block[v]; return v; };
    const s = session(() => {
      const reps = block.map((_, v) => v).filter(v => block[v] === v), at = new Map(reps.map((v, i) => [v, i]));
      const members = reps.map(r => block.map((_, v) => v).filter(v => peekBlock(v) === r));
      const edges = [];
      reps.forEach(r => { if (parent[r] >= 0) edges.push([at.get(peekBlock(parent[r])), at.get(r), "橋"]); });
      const state = {bridges_: bridges};
      block.forEach((b, v) => { state[`block(${v})`] = peekBlock(v); });
      reps.forEach(r => { state[`parent_[${r}]`] = parent[r] < 0 ? -1 : peekBlock(parent[r]); });
      return {state, fig: {n: reps.length, labels: members.map(list => list.join("·")), edges, roots: reps.map(r => parent[r] < 0), sub: reps.map(r => `ブロック ${r}`), ids: reps}, panels: []};
    });
    s.emit("各頂点が 1 つずつのブロックです", "図の頂点は二重辺連結成分（ブロック）、辺は橋です。各連結成分の橋は根付き木（parent_）になります。");
    const mark = vs => vs.map(v => peekBlock(v));
    s.run(input.ops, {
      add_edge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        let a = blockOf(u), b = blockOf(v);
        if (a === b) { s.emit(`add_edge(${u}, ${v})：同じブロックの中`, `${u} と ${v} はすでに二重辺連結です。橋の数は ${bridges} のままです。`, {active: mark([a])}); return; }
        let ca = componentOf(a), cb = componentOf(b);
        if (ca === cb) {
          const visited = new Set(), pa = [], pb = [];
          let x = a, y = b, ancestor = -1;
          while (ancestor < 0) {
            for (const side of [0, 1]) {
              let w = side ? y : x;
              const list = side ? pb : pa;
              if (w < 0) continue;
              w = blockOf(w); list.push(w);
              if (visited.has(w)) { ancestor = w; break; }
              visited.add(w);
              if (side) y = parent[w]; else x = parent[w];
            }
          }
          s.emit(`閉路ができる：共通の祖先ブロック ${ancestor} まで両側からのぼる`, `${u} 側 ${pa.join(" → ")}、${v} 側 ${pb.join(" → ")}。この経路上の橋は、新しい辺と閉路を作るので橋でなくなります。`, {active: mark([...pa, ...pb])});
          let removed = 0;
          for (const list of [pa, pb]) for (const w of list) { block[w] = ancestor; if (w === ancestor) break; --bridges; ++removed; }
          s.emit(`経路上のブロックを ${ancestor} に縮約：橋が ${removed} 本消える`, `block_ を ${ancestor} に付け替えます。橋の数は ${bridges} です。`, {active: mark([ancestor])});
          return;
        }
        ++bridges;
        if (size[ca] > size[cb]) { [a, b] = [b, a]; [ca, cb] = [cb, ca]; }
        const chain = [];
        for (let w = blockOf(a); w !== -1; w = blockOf(parent[w])) chain.push(w);
        if (chain.length > 1) {
          let w = blockOf(a), child = -1;
          const top = w;
          while (w !== -1) { const next = blockOf(parent[w]); parent[w] = child; component[w] = top; child = w; w = next; }
          size[top] = size[child];
          s.emit(`小さい木をブロック ${top} を根に付け直す（reroot）`, `${chain.join(" → ")} の親の向きを逆にして、${top} を根にします。`, {active: mark(chain)});
        }
        const r = blockOf(a);
        parent[r] = b; component[r] = b; size[cb] += size[r];
        s.emit(`別の連結成分をつなぐ：辺 ${u}−${v} は橋`, `小さい側の根 ${r} を ${b} の下へつなぎます。橋の数は ${bridges} です。`, {active: mark([r, b])});
      },
      bridge_count() { s.answer(bridges); s.emit(`bridge_count() = ${bridges}`, ""); },
      same(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = componentOf(u) === componentOf(v);
        s.answer(answer);
        s.emit(`same(${u}, ${v}) = ${answer}`, "同じ連結成分か（ブロックの木が同じか）を調べます。", {active: mark([u, v])});
      },
      two_edge_connected(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const answer = blockOf(u) === blockOf(v);
        s.answer(answer);
        s.emit(`two_edge_connected(${u}, ${v}) = ${answer}`, "同じブロック（どの 1 本の辺を消しても連結なまま）かを調べます。", {active: mark([u, v])});
      },
    });
    return {steps: s.steps, answers: s.answers, result: {bridges, blocks: block.map((_, v) => peekBlock(v))}};
  }

  // ---- Offline Dynamic Connectivity（offline_query/offline_dynamic_connectivity.hpp） ---------------------
  function offlineDynamic(input) {
    const n = integer(input.n, 1, 10, "頂点数 n "), V = vertexOf(n), events = [], active = new Map(), queries = [];
    const s0 = session(() => ({state: {}, panels: []}));
    s0.run(input.ops, {
      add_edge(u, v) { V(u, "頂点 u "); V(v, "頂点 v "); const e = [Math.min(u, v), Math.max(u, v)], key = e.join(","); active.set(key, (active.get(key) || 0) + 1); events.push({type: 0, u: e[0], v: e[1], op: s0.op}); },
      remove_edge(u, v) {
        V(u, "頂点 u "); V(v, "頂点 v ");
        const e = [Math.min(u, v), Math.max(u, v)], key = e.join(",");
        if (!active.has(key)) { s0.answer(false); return; }
        if (active.get(key) === 1) active.delete(key); else active.set(key, active.get(key) - 1);
        events.push({type: 1, u: e[0], v: e[1], op: s0.op}); s0.answer(true);
      },
      add_query(u, v) { V(u, "頂点 u "); V(v, "頂点 v "); events.push({type: 2, u, v, op: s0.op, id: queries.length}); queries.push(s0.op); },
    });
    if (events.length > 16) fail("記録する出来事（失敗した remove_edge を除く操作）は 16 個までにしてください。");
    const q = events.length, open = new Map(), intervals = [];
    events.forEach((e, t) => {
      const key = `${e.u},${e.v}`;
      if (e.type === 0) { const x = open.get(key) || {count: 0, start: t}; if (x.count++ === 0) x.start = t; open.set(key, x); }
      else if (e.type === 1) { const x = open.get(key); if (--x.count === 0) { intervals.push({l: x.start, r: t, u: e.u, v: e.v}); open.delete(key); } }
    });
    [...open.entries()].sort(([a], [b]) => { const [a0, a1] = a.split(",").map(Number), [b0, b1] = b.split(",").map(Number); return a0 - b0 || a1 - b1; })
      .forEach(([key, x]) => { const [u, v] = key.split(",").map(Number); intervals.push({l: x.start, r: q, u, v}); });
    let base = 1;
    while (base < q) base *= 2;
    const buckets = Array.from({length: 2 * base}, () => []);
    intervals.forEach((e, id) => {
      for (let l = e.l + base, r = e.r + base; l < r; l >>= 1, r >>= 1) { if (l & 1) buckets[l++].push(id); if (r & 1) buckets[--r].push(id); }
    });
    const d = rollbackCore(n), answers = {...s0.answers}, solved = Array(queries.length);
    let node = 0;
    const nodeRange = k => { let l = k, r = k + 1; while (l < base) { l *= 2; r *= 2; } return [l - base, r - base]; };
    const levels = () => {
      const rows = [];
      for (let k = 1; k < 2 * base; ++k) {
        const depth = Math.floor(Math.log2(k)), [l, r] = nodeRange(k);
        (rows[depth] = rows[depth] || []).push({start: l, span: r - l, key: k, range: `[${l}, ${r})`, value: buckets[k].map(id => `${intervals[id].u}−${intervals[id].v}`).join(" ") || "—", small: true,
          state: `${k === node ? "now" : ""}${l >= q ? " outside" : ""}`});
      }
      return rows;
    };
    const s = session(() => ({state: d.state(), fig: d.fig(), panels: [
      {title: "時間軸のセグメント木（各ノードの区間の間ずっと有効な辺）", levels: {cols: base, rows: levels()}, place: "figure"},
      {title: "出来事（時刻 = 記録した順）", columns: ["時刻", "出来事", "操作"], rows: events.map((e, t) => [t, e.type === 0 ? `add_edge(${e.u}, ${e.v})` : e.type === 1 ? `remove_edge(${e.u}, ${e.v})` : `add_query(${e.u}, ${e.v})`, e.op + 1]), place: "details"},
      {title: "辺の有効期間 [l, r)", columns: ["辺", "l", "r"], rows: intervals.map(e => [`${e.u}−${e.v}`, e.l, e.r]), place: "details"}]}));
    s.emit("solve()：辺の有効期間を時間軸に置く", `操作を時刻 0〜${q - 1} の出来事として記録しました（失敗した remove_edge は記録しません）。各辺は追加から削除までの [l, r) の間有効で、その区間をセグメント木の O(log q) 個のノードに分けて置きます。ここから先は solve() の中の手順です。`);
    // solve() の手順は、DFS が向かっている時刻の出来事を記録した操作の下に並べる（時刻の順 = 操作の順なので単調）
    const ops = Array.isArray(input.ops) ? input.ops.length : 0;
    const emitAt = (at, ...args) => { s.emit(...args); last(s.steps).op = at; };
    const dfs = (k, l, r) => {
      if (l >= q) return;
      const saved = d.history.length;
      node = k;
      const merged = buckets[k].map(id => { const e = intervals[id]; return [e, d.merge(e.u, e.v)]; });
      emitAt(events[l].op, `ノード [${l}, ${r}) に入る${merged.length ? "：辺を merge" : ""}`, merged.length ? merged.map(([e, out]) => `${e.u}−${e.v}${out ? `（根 ${out[1]} を ${out[0]} の下へ）` : "（同じ成分）"}`).join("、") + "。この区間の時刻ではずっと有効な辺です。" : "このノードに置いた辺はありません。", {active: merged.flatMap(([, out]) => out || [])});
      if (r - l === 1) {
        const e = events[l];
        if (e.type === 2) {
          const answer = d.leader(e.u) === d.leader(e.v);
          solved[e.id] = answer; answers[e.op] = answer;
          emitAt(e.op, `時刻 ${l}：add_query(${e.u}, ${e.v}) の答え = ${answer}`, `この時刻に有効な辺だけを併合した状態で same(${e.u}, ${e.v}) を調べます。`, {active: [...d.path(e.u), ...d.path(e.v)], hot: [...edgesOf(d.path(e.u)), ...edgesOf(d.path(e.v))]});
        }
      } else { const m = l + (r - l) / 2; dfs(2 * k, l, m); dfs(2 * k + 1, m, r); }
      if (d.history.length > saved) {
        while (d.history.length > saved) d.undo();
        node = k;
        emitAt(events[Math.min(r, q) - 1].op, `ノード [${l}, ${r}) を出る：rollback`, "このノードで merge した分を取り消し、入る前の状態に戻します。");
      }
    };
    if (q) dfs(1, 0, base);
    node = 0;
    emitAt(Math.max(0, ops - 1), "solve() の答え", `問い合わせ ${queries.length} 件の答え：[${solved.join(", ")}]。`);
    s.steps[0].op = -1;
    return {steps: s.steps, answers, result: solved};
  }

  const MODES = {
    rollback, rollback_disjoint_set_union_with_data: rollbackWithData, partially_persistent_disjoint_set_union: partiallyPersistent,
    persistent_disjoint_set_union: persistent, aggregate_disjoint_set_union: aggregate, additive_disjoint_set_union: additive,
    bipartite_disjoint_set_union: bipartite, interval_disjoint_set_union: interval, merge_tree: mergeTree,
    dynamic_disjoint_set_union: dynamicDsu, group_potentialized_disjoint_set_union: groupPotential,
    fully_dynamic_connectivity: fullyDynamic, parallel_disjoint_set_union: parallel,
    incremental_bridge_connectivity: incrementalBridge, offline_dynamic_connectivity: offlineDynamic,
  };
  const api = {
    ids: Object.keys(MODES),
    run(id, input) {
      if (!MODES[id]) fail(`未知の図解 ${id}`);
      if (!input || typeof input !== "object" || Array.isArray(input)) fail("入力は JSON のオブジェクトで指定してください。");
      return MODES[id](input);
    },
    group: {op, inverse, E},
  };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.UnionFindVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
