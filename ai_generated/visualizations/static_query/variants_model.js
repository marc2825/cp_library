// 静的クエリ・順序統計・集合管理（static_query）のうち、旧ページから移した 16 件の教材用モデル。
// 描画から独立し、ブラウザと Node.js の両方で検証する。それぞれ static_query/*.hpp の C++ と同じ手順・返り値で動かす。
//
//   StaticQueryVariants.run(id, input) → {steps, answers, result?}
//   step = {title, detail, op（-1 は構築・初期状態）, state（C++ のメンバー名 → 値。変化の欄に出す）,
//           panels（図の部品：表・列・格子・段・木）, active（強調する添字）}
//   panel = {title, place?: "figure" | "details", hot?} と、次のどれか 1 つ
//     table: {columns, rows}  strip: {strip: [...], labels?}  grid: {grid: [[...]], rowLabels?, colLabels?}
//     levels: {levels: {cols, rows: [[{start, span, range, value, state}]]}}  tree: {tree: {n, labels, edges, top, sub, roots}}
// 図の操作の答えは answers[操作の番号]。結果は C++ の使用例と同じ形のときだけ返す。
(function (root) {
  "use strict";
  const clone = value => JSON.parse(JSON.stringify(value));
  const last = list => list[list.length - 1];
  const fail = message => { throw new Error(message); };
  const LIMIT = 1000000;
  function integer(x, lo, hi, name) {
    if (!Number.isInteger(x) || x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  function numbers(list, name, min, max, abs = LIMIT) {
    if (!Array.isArray(list) || list.length < min || list.length > max || list.some(x => !Number.isSafeInteger(x) || Math.abs(x) > abs))
      fail(`${name}は −${abs}〜${abs} の整数を ${min}〜${max} 個入れてください。`);
    return list.slice();
  }
  const range = (l, r) => Array.from({length: Math.max(0, r - l)}, (_, i) => l + i);
  const bitLength = x => (x <= 0 ? 0 : Math.floor(Math.log2(x)) + 1);
  const binary = (x, width) => x.toString(2).padStart(width, "0");
  function bounds(l, r, n) {
    integer(l, 0, n, "左端 l ");
    integer(r, 0, n, "右端 r ");
    if (l > r) fail(`l ≤ r にしてください（l = ${l}、r = ${r}）。`);
  }

  // 操作列を順に実行し、手順と答えを集める。snapshot() は {state, panels} を返す。
  function session(snapshot) {
    const steps = [], answers = {};
    let op = -1;
    return {
      steps, answers,
      get op() { return op; },
      emit(title, detail, {active = [], ...extra} = {}) {
        steps.push({title, detail, op, ...clone(snapshot(extra)), active: [...new Set(active)]});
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
  const strip = (title, values, {labels, hot = [], place} = {}) => ({title, strip: values.slice(), labels, hot, place});
  const table = (title, columns, rows, {hot = [], place} = {}) => ({title, columns, rows, hot, place});
  // 段（levels）の 1 マス。state は now・outside などの印
  const cellOf = (start, span, range, value, state = "") => ({start, span, range, value: value === undefined ? "" : value, state, small: String(value).length > 4});

  // ---- Disjoint Sparse Table（disjoint_sparse_table.hpp） ----------------------------------------------
  function disjointSparseTable(input) {
    const a = numbers(input.values, "値の列 values ", 1, 16), n = a.length, table_ = [];
    let hot = [], focus = null;
    const covers = (b, i) => { const mid = (i >> (b + 1) << (b + 1)) + (1 << b); return i < mid ? [i, Math.min(mid, n)] : [mid, i + 1]; };
    const s = session(() => {
      const state = {};
      table_.forEach((row, b) => row.forEach((x, i) => { state[`table_[${b}][${i}]`] = x; }));
      return {state, panels: [
        strip("配列 a_", a, {hot: focus ? range(focus[0], focus[1]) : []}),
        {title: "table_[b]（幅 2^(b+1) のブロックを中央 mid で分け、左は [i, mid) の和、右は [mid, i] の和）", levels: {cols: n,
          rows: table_.map((row, b) => row.map((x, i) => { const [l, r] = covers(b, i); return cellOf(i, 1, `[${l},${r})`, x, hot.some(([c, j]) => c === b && j === i) ? "now" : ""); }))}},
      ]};
    });
    s.emit("配列 a_ を受け取る", "演算は和（e() = 0）です。和は冪等ではないので、Sparse Table のように 2 区間を重ねて使うことはできません。");
    for (let b = 0; (1 << b) < n; ++b) {
      const half = 1 << b, row = a.slice();
      for (let l = 0; l < n; l += 2 * half) {
        const mid = Math.min(l + half, n), r = Math.min(l + 2 * half, n);
        for (let i = mid - 2; i >= l; --i) row[i] = a[i] + row[i + 1];
        for (let i = mid + 1; i < r; ++i) row[i] = row[i - 1] + a[i];
      }
      table_.push(row);
      s.emit(`b = ${b}：幅 ${2 * half} のブロックの中央から左右へ累積する`, `各ブロック [l, l + ${2 * half}) の中央 mid = l + ${half} から、左へは a[i] + row[i + 1]（[i, mid) の和）、右へは row[i − 1] + a[i]（[mid, i] の和）を求めます。`);
    }
    s.run(input.ops, {
      prod(l, r) {
        bounds(l, r, n);
        focus = [l, r]; hot = [];
        if (l === r) { s.answer(0); s.emit(`prod(${l}, ${r}) = 0（空区間）`, "空区間は単位元 e() = 0 を返します。"); return; }
        if (l + 1 === r) { s.answer(a[l]); s.emit(`prod(${l}, ${r}) = a_[${l}] = ${a[l]}`, "長さ 1 の区間は表を引かずに a_[l] を返します。", {active: [l]}); return; }
        const x = l ^ (r - 1), b = bitLength(x) - 1, answer = table_[b][l] + table_[b][r - 1];
        hot = [[b, l], [b, r - 1]];
        const mid = ((r - 1) >> b) << b;
        s.answer(answer);
        s.emit(`prod(${l}, ${r}) = table_[${b}][${l}] + table_[${b}][${r - 1}] = ${answer}`,
          `l ⊕ (r − 1) = ${binary(l, 4)} ⊕ ${binary(r - 1, 4)} = ${binary(x, 4)} の最上位ビットは b = ${b} です。l と r − 1 は b 段の同じブロックにあり、中央 mid = ${mid} の左右に分かれます。[${l}, ${mid}) と [${mid}, ${r}) は重ならないので、冪等でない演算でも 1 回の op で答えが出ます。`, {active: range(l, r)});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Sqrt Tree（sqrt_tree.hpp） ----------------------------------------------------------------------
  function sqrtTree(input) {
    const a = numbers(input.values, "値の列 values ", 1, 16), n = a.length;
    let base = 1, log = 0;
    while (base < n) { base *= 2; ++log; }
    const values = a.concat(Array(base - n).fill(0)), layers = [], lookup = Array(log).fill(-1);
    let hot = {}, focus = null;
    const s = session(() => {
      const state = {base_: base};
      layers.forEach((layer, k) => { state[`layers_[${k}]`] = `log ${layer.log}・half ${layer.half}・blocks ${layer.blocks}`; });
      lookup.forEach((x, bit) => { state[`lookup_[${bit}]`] = x; });
      const panels = [strip("values_（2 の冪 base_ まで e() = 0 で埋める）", values, {hot: focus ? range(focus[0], focus[1]) : [], labels: values.map((_, i) => (i < n ? i : `${i}（埋め草）`))})];
      layers.forEach((layer, k) => {
        const width = 1 << layer.half, mark = (name, i) => ((hot[name] || []).includes(i) && hot.layer === k ? "now" : "");
        panels.push({title: `layers_[${k}]：大きさ 2^${layer.log} の区間を幅 ${width} のブロック ${layer.blocks} 個に分ける（上の段 p[i] は prefix、下の段 s[i] は suffix）`, levels: {cols: base, rows: [
          values.map((_, i) => cellOf(i, 1, `p[${i}]`, layer.prefix[i], mark("prefix", i))),
          values.map((_, i) => cellOf(i, 1, `s[${i}]`, layer.suffix[i], mark("suffix", i))),
        ]}});
        const rows = [];
        for (let start = 0; start < base; start += 1 << layer.log) for (let l = 0; l < layer.blocks; ++l) for (let r = l; r < layer.blocks; ++r) {
          const at = start + l * layer.blocks + r;
          rows.push([at, `[${start + l * width}, ${start + (r + 1) * width})`, layer.between[at]]);
        }
        const hotRow = hot.layer === k && hot.between !== undefined ? [rows.findIndex(row => row[0] === hot.between)] : [];
        panels.push(table(`layers_[${k}].between（ブロック l〜r をまとめた積）`, ["添字", "区間", "値"], rows, {hot: hotRow, place: hotRow.length ? "figure" : "details"}));
      });
      return {state, panels};
    });
    s.emit("values_ を 2 の冪に広げる", `n = ${n} を base_ = ${base} まで単位元 e() = 0 で埋めます。演算は和です。`);
    for (let k = log; k > 1; k = Math.floor((k + 1) / 2)) {
      const half = Math.floor((k + 1) / 2), width = 1 << half, blocks = 1 << (k - half), index = layers.length;
      for (let bit = half; bit < k; ++bit) lookup[bit] = index;
      const layer = {log: k, half, blocks, prefix: Array(base).fill(0), suffix: Array(base).fill(0), between: Array(base).fill(0)};
      for (let start = 0; start < base; start += 1 << k) {
        for (let b = 0; b < blocks; ++b) {
          const l = start + b * width, r = l + width;
          let p = 0, q = 0;
          for (let i = l; i < r; ++i) layer.prefix[i] = p = p + values[i];
          for (let i = r - 1; i >= l; --i) layer.suffix[i] = q = values[i] + q;
        }
        for (let l = 0; l < blocks; ++l) {
          let p = 0;
          for (let r = l; r < blocks; ++r) layer.between[start + l * blocks + r] = p = p + layer.prefix[start + (r + 1) * width - 1];
        }
      }
      layers.push(layer);
      s.emit(`層 ${index}：大きさ 2^${k} を幅 2^${half} のブロックに分ける`, `ブロックごとに prefix（ブロックの先頭から i まで）と suffix（i からブロックの末尾まで）を、さらにブロック l〜r をまとめた between を求めます。lookup_ でビット ${half}〜${k - 1} の問い合わせをこの層に割り当てます。`);
    }
    s.run(input.ops, {
      prod(l, r) {
        bounds(l, r, n);
        focus = [l, r]; hot = {};
        if (l === r) { s.answer(0); s.emit(`prod(${l}, ${r}) = 0（空区間）`, "空区間は e() を返します。"); return; }
        if (r - l === 1) { s.answer(values[l]); s.emit(`prod(${l}, ${r}) = values_[${l}] = ${values[l]}`, "長さ 1 の区間はそのまま返します。", {active: [l]}); return; }
        const diff = l ^ (r - 1), bit = bitLength(diff) - 1;
        if (bit === 0) { const answer = values[l] + values[r - 1]; s.answer(answer); s.emit(`prod(${l}, ${r}) = values_[${l}] + values_[${r - 1}] = ${answer}`, `l ⊕ (r − 1) の最上位ビットが 0 なので、隣り合う 2 要素を直接まとめます。`, {active: [l, r - 1]}); return; }
        const k = lookup[bit], layer = layers[k], baseAt = (l >> layer.log) << layer.log;
        const x = (l - baseAt) >> layer.half, y = (r - 1 - baseAt) >> layer.half;
        let answer = layer.suffix[l], detail = `suffix[${l}] = ${layer.suffix[l]}`;
        hot = {layer: k, suffix: [l], prefix: [r - 1]};
        if (x + 1 < y) { const at = baseAt + (x + 1) * layer.blocks + y - 1; hot.between = at; answer += layer.between[at]; detail += ` + between[${at}] = ${layer.between[at]}（ブロック ${x + 1}〜${y - 1}）`; }
        answer += layer.prefix[r - 1]; detail += ` + prefix[${r - 1}] = ${layer.prefix[r - 1]}`;
        s.answer(answer);
        s.emit(`prod(${l}, ${r}) = ${answer}：層 ${k} の ${x + 1 < y ? 3 : 2} つの値で答える`, `l ⊕ (r − 1) の最上位ビット ${bit} から lookup_[${bit}] = 層 ${k} を選びます。l はブロック ${x}、r − 1 はブロック ${y} にあります。${detail}。`, {active: range(l, r)});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Linear RMQ（linear_rmq.hpp） ---------------------------------------------------------------------
  function linearRmq(input) {
    const a = numbers(input.values, "値の列 values ", 1, 32), n = a.length;
    let log = 0;
    for (let m = n; m > 1; m = Math.floor(m / 2)) ++log;
    const auto = Math.max(1, Math.floor(log / 2));
    const width = input.width === undefined || input.width === "auto" ? auto : integer(Number(input.width), 1, 8, "ブロック幅 ");
    const blocks = Math.ceil(n / width), masks = Array(n).fill(null), minima = Array(blocks).fill(-1), sparse = [];
    let hot = {}, focus = null;
    const better = (i, j) => (i < 0 ? j : j < 0 ? i : a[j] < a[i] ? j : a[i] < a[j] ? i : Math.min(i, j));
    const maskText = i => (masks[i] === null ? "" : binary(masks[i], width).split("").reverse().join(""));
    const s = session(() => {
      const state = {width_: width};
      masks.forEach((m, i) => { if (m !== null) state[`masks_[${i}]`] = maskText(i); });
      sparse.forEach((row, k) => row.forEach((x, i) => { state[`sparse_[${k}][${i}]`] = x; }));
      return {state, panels: [
        {title: `values_ とブロック（幅 width_ = ${width}）。下の文字は masks_（ブロック内の位置 0, 1, … の順に、まだ最小の候補なら 1）`, levels: {cols: n, rows: [
          a.map((x, i) => cellOf(i, 1, `${i}`, x, `${(hot.values || []).includes(i) ? "now" : ""}${focus && (i < focus[0] || i >= focus[1]) ? " outside" : ""}`)),
          a.map((_, i) => cellOf(i, 1, "mask", maskText(i), (hot.masks || []).includes(i) ? "now" : "")),
          Array.from({length: blocks}, (_, b) => cellOf(b * width, Math.min(width, n - b * width), `ブロック ${b}`, minima[b] < 0 ? "" : `最小 ${minima[b]}`, (hot.blocks || []).includes(b) ? "now" : "")),
        ]}},
        {title: "sparse_[k][b]（ブロック b から 2^k 個のブロックの最小の添字）", grid: sparse.map(row => row.slice()), rowLabels: sparse.map((_, k) => `k = ${k}`), colLabels: Array.from({length: blocks}, (_, b) => `b${b}`),
          hot: hot.sparse || []},
      ]};
    });
    s.emit("ブロックに分ける", `n = ${n} なので log = ${log}、C++ の幅は max(1, ⌊log / 2⌋) = ${auto} です。${width === auto ? "" : `図ではブロック幅を ${width} にしています（C++ の幅は ${auto}）。`}同じ値なら左の添字を答えます。`);
    for (let i = 0; i < n; ++i) {
      let mask = i % width ? masks[i - 1] : 0;
      const popped = [];
      while (mask) {
        const p = bitLength(mask) - 1, j = Math.floor(i / width) * width + p;
        if (!(a[i] < a[j])) break;
        popped.push(j); mask ^= 1 << p;
      }
      masks[i] = mask | (1 << (i % width));
      minima[Math.floor(i / width)] = better(minima[Math.floor(i / width)], i);
      hot = {values: [i, ...popped], masks: [i]};
      s.emit(`masks_[${i}] = ${maskText(i)}`, `${i % width ? `前の masks_[${i - 1}] から、a[${i}] = ${a[i]} より大きい候補を上位ビットから外します${popped.length ? `（${popped.join("・")}）` : "（外す候補はありません）"}。` : "ブロックの先頭なので空の mask から始めます。"}同じ値は外さないので、左の添字が残ります。最後に自分のビットを立てます。`, {active: [i]});
    }
    hot = {};
    sparse.push(minima.slice());
    for (let k = 1; (1 << k) <= blocks; ++k) {
      const prev = sparse[k - 1];
      sparse.push(Array.from({length: blocks - (1 << k) + 1}, (_, i) => better(prev[i], prev[i + (1 << (k - 1))])));
    }
    s.emit("ブロックの最小に Sparse Table を作る", `ブロック数 ${blocks} 個の最小の添字に Sparse Table を作ります。ブロック数は n / width_ なので、表の大きさは O(n / log n · log n) = O(n) です。`);
    const inside = (l, r) => {
      const bits = masks[r - 1] & (~0 << (l % width));
      return Math.floor(l / width) * width + (bitLength(bits & -bits) - 1);
    };
    s.run(input.ops, {
      argmin(l, r) {
        bounds(l, r, n);
        focus = [l, r]; hot = {};
        if (l === r) { s.answer(-1); s.emit(`argmin(${l}, ${r}) = −1（空区間）`, "空区間は −1 を返します。"); return; }
        if (Math.floor(l / width) === Math.floor((r - 1) / width)) {
          const answer = inside(l, r);
          hot = {masks: [r - 1], values: [answer]};
          s.answer(answer);
          s.emit(`argmin(${l}, ${r}) = ${answer}：同じブロックの中`, `masks_[${r - 1}] のうち位置 ${l % width} 以上で一番下のビットが、[${l}, ${r}) の最小です（ctz）。`, {active: range(l, r)});
          return;
        }
        const x = Math.floor(l / width) + 1, y = Math.floor((r - 1) / width);
        const left = inside(l, x * width), right = inside(y * width, r);
        let best = better(left, right), detail = `端のブロックから ${left}（[${l}, ${x * width})）と ${right}（[${y * width}, ${r})）を masks_ で求めます。`;
        hot = {masks: [x * width - 1, r - 1], values: [left, right]};
        if (x < y) {
          const k = bitLength(y - x) - 1, c = better(sparse[k][x], sparse[k][y - (1 << k)]);
          hot.sparse = [[k, x], [k, y - (1 << k)]]; hot.blocks = range(x, y);
          best = better(best, c);
          detail += `間のブロック ${x}〜${y - 1} は sparse_[${k}] の 2 マスから ${c} です。`;
        }
        hot.values.push(best);
        s.answer(best);
        s.emit(`argmin(${l}, ${r}) = ${best}`, `${detail}一番小さい値（同じなら左）の添字 ${best} を返します。`, {active: range(l, r)});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Wavelet Matrix（wavelet_matrix.hpp）と重み付き版（weighted_wavelet_matrix.hpp） -----------------------
  // 値を座標圧縮した順位を上位ビットから見て、各段で 0 の群 → 1 の群に安定に並べ替える。
  function waveletLevels(keys) {
    const values = [...new Set(keys)].sort((x, y) => x - y);
    let levels = 0;
    while ((1 << levels) < values.length) ++levels;
    let cur = keys.map(x => values.indexOf(x)), order = keys.map((_, i) => i);
    const rows = [];
    for (let b = levels - 1; b >= 0; --b) {
      const bits = cur.map(v => (v >> b) & 1), zeros = bits.filter(x => !x).length;
      const ones = bits.map((_, i) => bits.slice(0, i).reduce((s, x) => s + x, 0));
      rows.push({b, cur: cur.slice(), order: order.slice(), bits, zeros, rank: i => (i < bits.length ? ones[i] : bits.reduce((s, x) => s + x, 0))});
      const idx = [...cur.keys()].filter(i => !bits[i]).concat([...cur.keys()].filter(i => bits[i]));
      cur = idx.map(i => cur[i]); order = idx.map(i => order[i]);
    }
    return {values, levels, rows, cur, order};
  }
  function waveletPanels(w, keys, hot, extra = {}) {
    const rowsOf = w.rows.map((row, d) => row.cur.map((v, i) => cellOf(i, 1, extra.label ? extra.label(row, i) : `${w.values[v]}`, row.bits[i],
      `${hot.ranges && hot.ranges[d] && i >= hot.ranges[d][0] && i < hot.ranges[d][1] ? "now" : ""}`)));
    const n = keys.length;
    return [
      {title: "bits_[d]（段 d の列。上は値、マスの数字はその段で見るビット。0 の群 → 1 の群の順に次の段へ並べる）", levels: {cols: Math.max(1, n), rows: rowsOf}},
      table("各段の zeros_ と、問い合わせの区間", ["段 d", "見るビット", "zeros_[d]", "区間 [l, r)", "判断"],
        w.rows.map((row, d) => [d, `2^${row.b}`, row.zeros, hot.ranges && hot.ranges[d] ? `[${hot.ranges[d][0]}, ${hot.ranges[d][1]})` : "", hot.notes && hot.notes[d] || ""]), {hot: hot.level === undefined ? [] : [hot.level]}),
    ];
  }
  function waveletMatrix(input) {
    const keys = numbers(input.values, "値の列 values ", 1, 12), n = keys.length, w = waveletLevels(keys);
    let hot = {};
    const s = session(() => {
      const state = {levels_: w.levels};
      w.values.forEach((x, i) => { state[`values_[${i}]`] = x; });
      return {state, panels: [strip("values_（座標圧縮した値。添字が順位）", w.values, {}), ...waveletPanels(w, keys, hot)]};
    });
    s.emit("値を順位に圧縮し、上位ビットから段を作る", `異なる値は ${w.values.length} 個なので、段は levels_ = ${w.levels} 個です。各段で、見るビットが 0 の要素を前に、1 の要素を後ろに、それぞれ順序を保って並べます（安定分割）。rank は前計算した prefix で O(1) です。`);
    const kth = (l, r, k, label) => {
      const ranges = [], notes = [];
      if (k < 0 || k >= r - l) { hot = {}; s.emit(`${label} = nullopt`, `k = ${k} は 0 ≤ k < r − l = ${r - l} を満たさないので nullopt です。`); return null; }
      let x = 0;
      for (let d = 0; d < w.levels; ++d) {
        const row = w.rows[d], a = row.rank(l), b = row.rank(r), z = (r - l) - (b - a);
        ranges[d] = [l, r];
        x *= 2;
        if (k < z) { notes[d] = `0 の側（0 が ${z} 個 > k = ${k}）`; l -= a; r -= b; }
        else { notes[d] = `1 の側（k −= ${z}）`; k -= z; ++x; l = row.zeros + a; r = row.zeros + b; }
        hot = {ranges: ranges.slice(), notes: notes.slice(), level: d};
        s.emit(`${label}：段 ${d}`, `[${ranges[d][0]}, ${ranges[d][1]}) の中でビットが 0 の要素は ${z} 個です。${notes[d]}。次の段の区間は [${l}, ${r}) です。`);
      }
      return w.values[x];
    };
    const lessRank = (l, r, xr, label) => {
      if (xr >= w.values.length) { hot = {}; s.emit(`${label}：すべての値より大きい`, `順位 ${xr} 以上の値はないので r − l = ${r - l} です。`); return r - l; }
      let result = 0;
      const ranges = [], notes = [];
      for (let d = 0; d < w.levels; ++d) {
        const row = w.rows[d], a = row.rank(l), b = row.rank(r);
        ranges[d] = [l, r];
        if ((xr >> (w.levels - 1 - d)) & 1) { result += (r - l) - (b - a); notes[d] = `順位のビット 1：0 の ${(r - l) - (b - a)} 個を数える`; l = row.zeros + a; r = row.zeros + b; }
        else { notes[d] = "順位のビット 0：0 の側へ"; l -= a; r -= b; }
        hot = {ranges: ranges.slice(), notes: notes.slice(), level: d};
        s.emit(`${label}：段 ${d}（ここまで ${result} 個）`, `順位 ${xr} = ${binary(xr, Math.max(1, w.levels))}（2 進）のビットを上から見ます。${notes[d]}。`);
      }
      return result;
    };
    const lowerRank = x => w.values.filter(v => v < x).length, upperRank = x => w.values.filter(v => v <= x).length;
    const show = v => (v === null ? "nullopt" : v);
    s.run(input.ops, {
      access(p) {
        integer(p, 0, n - 1, "位置 p ");
        const v = kth(p, p + 1, 0, `access(${p})`);
        s.answer(v); s.emit(`access(${p}) = ${v}`, "長さ 1 の区間の 0 番目（kth_smallest(p, p + 1, 0)）として求めます。");
      },
      kth_smallest(l, r, k) {
        bounds(l, r, n); integer(k, -LIMIT, LIMIT, "順位 k ");
        const v = kth(l, r, k, `kth_smallest(${l}, ${r}, ${k})`);
        s.answer(show(v)); if (v !== null) s.emit(`kth_smallest(${l}, ${r}, ${k}) = ${v}`, "たどったビットを並べた順位の値です。");
      },
      count_less(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 x ");
        const c = lessRank(l, r, lowerRank(x), `count_less(${l}, ${r}, ${x})`);
        s.answer(c); s.emit(`count_less(${l}, ${r}, ${x}) = ${c}`, `x の順位（lower_bound）は ${lowerRank(x)} です。`);
      },
      count(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 x ");
        const hi = lessRank(l, r, upperRank(x), `count：順位 ${upperRank(x)} 未満`), lo = lessRank(l, r, lowerRank(x), `count：順位 ${lowerRank(x)} 未満`);
        s.answer(hi - lo); s.emit(`count(${l}, ${r}, ${x}) = ${hi} − ${lo} = ${hi - lo}`, "upper_bound と lower_bound の順位の差です。");
      },
      range_freq(l, r, lower, upper) {
        bounds(l, r, n); integer(lower, -LIMIT, LIMIT, "下限 lower "); integer(upper, -LIMIT, LIMIT, "上限 upper ");
        if (upper < lower) { s.answer(0); s.emit(`range_freq(${l}, ${r}, ${lower}, ${upper}) = 0`, "upper < lower なので 0 です。"); return; }
        const hi = lessRank(l, r, lowerRank(upper), `range_freq：${upper} 未満`), lo = lessRank(l, r, lowerRank(lower), `range_freq：${lower} 未満`);
        s.answer(hi - lo); s.emit(`range_freq(${l}, ${r}, ${lower}, ${upper}) = ${hi} − ${lo} = ${hi - lo}`, "[lower, upper) の値の個数は count_less の差です。");
      },
      predecessor(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 x ");
        const c = lessRank(l, r, lowerRank(x), `predecessor：${x} 未満を数える`), v = kth(l, r, c - 1, `predecessor：${c - 1} 番目`);
        s.answer(show(v)); s.emit(`predecessor(${l}, ${r}, ${x}) = ${show(v)}`, `x より小さい値は ${c} 個なので、kth_smallest(l, r, ${c - 1}) です。`);
      },
      successor(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 x ");
        const c = lessRank(l, r, lowerRank(x), `successor：${x} 未満を数える`), v = kth(l, r, c, `successor：${c} 番目`);
        s.answer(show(v)); s.emit(`successor(${l}, ${r}, ${x}) = ${show(v)}`, `x 以上で最小の値は kth_smallest(l, r, ${c}) です。`);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  function weightedWaveletMatrix(input) {
    const keys = numbers(input.keys, "キーの列 keys ", 1, 12), weights = numbers(input.weights, "重みの列 weights ", 1, 12);
    if (keys.length !== weights.length) fail(`keys と weights は同じ個数にしてください（${keys.length} 個と ${weights.length} 個）。`);
    const n = keys.length, w = waveletLevels(keys), original = [0];
    weights.forEach(x => original.push(last(original) + x));
    // prefix_[d]：段 d で並べ替えたあとの重みの累積和
    const prefix = w.rows.map((_, d) => {
      const order = d + 1 < w.rows.length ? w.rows[d + 1].order : w.order, p = [0];
      order.forEach(i => p.push(last(p) + weights[i]));
      return p;
    });
    if (!w.levels) prefix.push(original);
    let hot = {};
    const s = session(() => {
      const state = {levels_: w.levels};
      prefix.forEach((p, d) => { state[`prefix_[${d}]`] = p.join(" "); });
      return {state, panels: [
        strip("original_（元の順の重みの累積和）", original, {labels: original.map((_, i) => `[0,${i})`)}),
        ...waveletPanels(w, keys, hot, {label: (row, i) => `${keys[row.order[i]]}:${weights[row.order[i]]}`}),
        table("prefix_[d]（段 d で並べ替えたあとの重みの累積和）", ["段 d", "累積和"], prefix.map((p, d) => [d, p.join(" ")]), {hot: hot.level === undefined ? [] : [hot.level]}),
      ]};
    });
    s.emit("キーで並べ替えながら、重みの累積和も段ごとに持つ", `マスの上は「キー:重み」です。キーの異なる値は ${w.values.length} 個、段は ${w.levels} 個です。各段で並べ替えたあとの重みの累積和 prefix_[d] を持つので、0 の側にまとめて行く要素の重みの和を O(1) で足せます。`);
    const less = (l, r, xr, label) => {
      if (xr >= w.values.length) { hot = {}; const v = original[r] - original[l]; s.emit(`${label}：すべてのキーより大きい`, `original_ から [${l}, ${r}) の重みの和 ${v} を返します。`); return v; }
      let result = 0;
      const ranges = [], notes = [];
      for (let d = 0; d < w.levels; ++d) {
        const row = w.rows[d], a = row.rank(l), b = row.rank(r), zl = l - a, zr = r - b;
        ranges[d] = [l, r];
        if ((xr >> (w.levels - 1 - d)) & 1) { const add = prefix[d][zr] - prefix[d][zl]; result += add; notes[d] = `ビット 1：0 の側の重み ${add} を足す`; l = row.zeros + a; r = row.zeros + b; }
        else { notes[d] = "ビット 0：0 の側へ"; l = zl; r = zr; }
        hot = {ranges: ranges.slice(), notes: notes.slice(), level: d};
        s.emit(`${label}：段 ${d}（ここまで ${result}）`, `順位 ${xr} のビットを上から見ます。${notes[d]}。`);
      }
      return result;
    };
    const lowerRank = x => w.values.filter(v => v < x).length;
    s.run(input.ops, {
      sum_less(l, r, upper) {
        bounds(l, r, n); integer(upper, -LIMIT, LIMIT, "上限 upper ");
        const v = less(l, r, lowerRank(upper), `sum_less(${l}, ${r}, ${upper})`);
        s.answer(v); s.emit(`sum_less(${l}, ${r}, ${upper}) = ${v}`, "キーが upper 未満の要素の重みの和です。");
      },
      range_sum(l, r, lower, upper) {
        bounds(l, r, n); integer(lower, -LIMIT, LIMIT, "下限 lower "); integer(upper, -LIMIT, LIMIT, "上限 upper ");
        if (!(lower < upper)) { s.answer(0); s.emit(`range_sum(${l}, ${r}, ${lower}, ${upper}) = 0`, "lower < upper でないので 0 です。"); return; }
        const hi = less(l, r, lowerRank(upper), `range_sum：${upper} 未満`), lo = less(l, r, lowerRank(lower), `range_sum：${lower} 未満`);
        s.answer(hi - lo); s.emit(`range_sum(${l}, ${r}, ${lower}, ${upper}) = ${hi} − ${lo} = ${hi - lo}`, "キーが [lower, upper) の要素の重みの和です。");
      },
      sum_smallest(l, r, k) {
        bounds(l, r, n); integer(k, 0, r - l, "個数 k ");
        let result = 0;
        const ranges = [], notes = [];
        for (let d = 0; d < w.levels; ++d) {
          const row = w.rows[d], a = row.rank(l), b = row.rank(r), zl = l - a, zr = r - b, count = zr - zl;
          ranges[d] = [l, r];
          if (k < count) { notes[d] = `0 が ${count} 個 > k = ${k}：0 の側へ`; l = zl; r = zr; }
          else { const add = prefix[d][zr] - prefix[d][zl]; result += add; notes[d] = `0 の ${count} 個をすべて取り、重み ${add} を足す`; k -= count; l = row.zeros + a; r = row.zeros + b; }
          hot = {ranges: ranges.slice(), notes: notes.slice(), level: d};
          s.emit(`sum_smallest：段 ${d}（ここまで ${result}、残り ${k} 個）`, `${notes[d]}。`);
        }
        const tail = last(prefix)[l + k] - last(prefix)[l];
        result += tail;
        s.answer(result);
        s.emit(`sum_smallest = ${result}`, `最後の段で残りの ${k} 個（同じキー）の重み ${tail} を足します。キーが小さい順に k 個選んだ重みの和です（同じキーの中では元の位置が前のものから）。`);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Wavelet Tree（wavelet_tree.hpp） -------------------------------------------------------------------
  function waveletTree(input) {
    const a = numbers(input.values, "値の列 values ", 1, 12), n = a.length, values = [...new Set(a)].sort((x, y) => x - y), nodes = [];
    const build = (items, lo, hi, parent) => {
      const k = nodes.length, node = {lo, hi, items, prefix: [0], left: -1, right: -1, parent};
      nodes.push(node);
      if (hi - lo <= 1) return k;
      const mid = lo + Math.floor((hi - lo) / 2), left = [], right = [];
      for (const x of items) { (x < mid ? left : right).push(x); node.prefix.push(left.length); }
      node.left = build(left, lo, mid, k); node.right = build(right, mid, hi, k);
      return k;
    };
    build(a.map(x => values.indexOf(x)), 0, values.length, -1);
    let hot = {};
    const valueRange = node => (node.hi - node.lo <= 1 ? `値 ${values[node.lo]}` : `値 ${values[node.lo]}〜${values[node.hi - 1]}`);
    const s = session(() => ({
      state: Object.fromEntries(nodes.map((node, k) => [`nodes_[${k}].prefix`, node.prefix.join(" ")])),
      panels: [
        {title: "Wavelet Tree（節点の文字は担当する要素の列。上は担当する値の範囲）", tree: {n: nodes.length, labels: nodes.map(node => node.items.map(x => values[x]).join(" ") || "（空）"),
          edges: nodes.flatMap((node, k) => (node.left < 0 ? [] : [[k, node.left, "左"], [k, node.right, "右"]])), top: nodes.map(valueRange),
          sub: nodes.map((node, k) => (hot.ranges && hot.ranges[k] ? `[${hot.ranges[k][0]}, ${hot.ranges[k][1]})` : "")), roots: nodes.map(node => node.parent < 0)},
          active: hot.nodes || []},
        table("prefix（節点の列の先頭 i 個のうち左の子へ行く個数）", ["節点", "値の範囲", "列", "prefix"], nodes.map((node, k) => [k, valueRange(node), node.items.map(x => values[x]).join(" "), node.prefix.length > 1 ? node.prefix.join(" ") : "（葉）"]),
          {hot: hot.nodes || [], place: "details"}),
      ],
    }));
    s.emit("値の範囲を半分に分けて木を作る", `異なる値 ${values.length} 個の順位の範囲を半分ずつに分けます。各節点は、担当する要素を元の順のまま左右の子へ振り分け、先頭 i 個のうち左へ行く個数 prefix を持ちます。`);
    // 順位 xr 未満の個数。完全に含まれる節点は r − l、交わらない節点は 0 で打ち切る（C++ の less と同じ再帰）
    const less = (l, r, xr, label) => {
      const ranges = {}, visited = [], counted = [];
      const rec = (k, lo, hi, l, r) => {
        if (!values.length || xr <= lo || l === r) return 0;
        ranges[k] = [l, r]; visited.push(k);
        if (hi <= xr) { counted.push(`節点 ${k}：${r - l} 個`); return r - l; }
        const mid = lo + Math.floor((hi - lo) / 2), p = nodes[k].prefix[l], q = nodes[k].prefix[r];
        return rec(nodes[k].left, lo, mid, p, q) + rec(nodes[k].right, mid, hi, l - p, r - q);
      };
      const v = rec(0, 0, values.length, l, r);
      hot = {ranges, nodes: visited};
      s.emit(`${label}：${v} 個`, `順位 ${xr} 未満の値の範囲に完全に入る節点で区間の長さを数えます（${counted.join("、") || "数える節点はありません"}）。範囲の外の節点と空の区間では打ち切ります。`);
      return v;
    };
    s.run(input.ops, {
      kth_smallest(l, r, k) {
        bounds(l, r, n); integer(k, -LIMIT, LIMIT, "順位 k ");
        if (k < 0 || k >= r - l) { hot = {}; s.answer("nullopt"); s.emit(`kth_smallest(${l}, ${r}, ${k}) = nullopt`, `0 ≤ k < r − l = ${r - l} を満たさないので nullopt です。`); return; }
        let node = 0, rank = k;
        const ranges = {0: [l, r]}, path = [0];
        while (nodes[node].hi - nodes[node].lo > 1) {
          const x = nodes[node], p = x.prefix[l], q = x.prefix[r];
          const goLeft = rank < q - p;
          hot = {ranges: {...ranges}, nodes: path.slice()};
          s.emit(`kth_smallest：節点 ${node}`, `[${l}, ${r}) のうち左の子へ行くのは prefix[${r}] − prefix[${l}] = ${q - p} 個です。${goLeft ? `k = ${rank} < ${q - p} なので左へ。` : `k = ${rank} ≥ ${q - p} なので k −= ${q - p} として右へ。`}`, {});
          if (goLeft) { l = p; r = q; node = x.left; } else { rank -= q - p; l -= p; r -= q; node = x.right; }
          ranges[node] = [l, r]; path.push(node);
        }
        const v = values[nodes[node].lo];
        hot = {ranges: {...ranges}, nodes: path};
        s.answer(v); s.emit(`kth_smallest = ${v}`, `葉（${valueRange(nodes[node])}）に着きました。`);
      },
      count_less(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 x ");
        const v = less(l, r, values.filter(y => y < x).length, `count_less(${l}, ${r}, ${x})`);
        s.answer(v); s.emit(`count_less(${l}, ${r}, ${x}) = ${v}`, "");
      },
      range_freq(l, r, lower, upper) {
        bounds(l, r, n); integer(lower, -LIMIT, LIMIT, "下限 lower "); integer(upper, -LIMIT, LIMIT, "上限 upper ");
        if (upper < lower) { hot = {}; s.answer(0); s.emit(`range_freq(${l}, ${r}, ${lower}, ${upper}) = 0`, "upper < lower なので 0 です。"); return; }
        const hi = less(l, r, values.filter(y => y < upper).length, `range_freq：${upper} 未満`), lo = less(l, r, values.filter(y => y < lower).length, `range_freq：${lower} 未満`);
        s.answer(hi - lo); s.emit(`range_freq(${l}, ${r}, ${lower}, ${upper}) = ${hi} − ${lo} = ${hi - lo}`, "count_less の差です。");
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Succinct Bit Vector（succinct_bit_vector.hpp） ------------------------------------------------------
  const WORD = 8;   // 図の word の幅（C++ は 64 bit）
  function succinctBitVector(input) {
    const n = integer(input.n, 1, 48, "長さ n "), bits = Array(n).fill(0), words = Math.ceil(n / WORD), prefix = Array(words + 1).fill(0);
    if (input.ones !== undefined) for (const p of numbers(input.ones, "1 にする位置 ones ", 0, n, n)) { integer(p, 0, n - 1, "位置 "); bits[p] = 1; }
    let built = false, hot = {};
    const popcount = (w, upto = WORD) => bits.slice(w * WORD, Math.min(n, w * WORD + upto)).reduce((x, y) => x + y, 0);
    const s = session(() => {
      const state = {built_: built};
      for (let w = 0; w < words; ++w) state[`bits_[${w}]`] = bits.slice(w * WORD, (w + 1) * WORD).join("");
      prefix.forEach((x, i) => { state[`prefix_[${i}]`] = x; });
      return {state, panels: [
        {title: `bits_（${WORD} bit ずつの word。下は各 word より前の 1 の個数 prefix_）`, levels: {cols: n, rows: [
          bits.map((x, i) => cellOf(i, 1, `${i}`, x, `${(hot.bits || []).includes(i) ? "now" : ""}`)),
          Array.from({length: words}, (_, w) => cellOf(w * WORD, Math.min(WORD, n - w * WORD), `word ${w}`, built ? `prefix_ ${prefix[w]}` : "（未構築）", (hot.words || []).includes(w) ? "now" : "")),
        ]}},
      ]};
    });
    s.emit("bits_ を用意する", `長さ ${n} のビット列です。rank・select の前に build() で各 word より前の 1 の個数 prefix_ を求めます。`);
    const rank = (r, value) => {
      const ones = prefix[Math.floor(r / WORD)] + (r % WORD ? popcount(Math.floor(r / WORD), r % WORD) : 0);
      return value ? ones : r - ones;
    };
    const needBuild = () => { if (!built) fail("build() のあとに呼んでください（C++ では assert で止まります）。"); };
    s.run(input.ops, {
      set(p, value) {
        integer(p, 0, n - 1, "位置 p "); integer(value, 0, 1, "値 ");
        bits[p] = value; built = false; hot = {bits: [p]};
        s.emit(`set(${p}, ${value})`, "ビットを書きかえると built_ は false に戻ります。もう一度 build() が必要です。", {active: [p]});
      },
      build() {
        for (let w = 0; w < words; ++w) prefix[w + 1] = prefix[w] + popcount(w);
        built = true; hot = {words: range(0, words)};
        s.emit("build()：word ごとの 1 の個数を累積する", `prefix_[i + 1] = prefix_[i] + popcount(bits_[i])。word は ${words} 個です。`);
      },
      get(p) {
        integer(p, 0, n - 1, "位置 p ");
        hot = {bits: [p]}; s.answer(!!bits[p]); s.emit(`get(${p}) = ${!!bits[p]}`, "", {active: [p]});
      },
      rank(r, value) {
        integer(r, 0, n, "位置 r "); integer(value, 0, 1, "数える値 "); needBuild();
        const w = Math.floor(r / WORD), inside = r % WORD ? popcount(w, r % WORD) : 0, answer = rank(r, value);
        hot = {words: [w], bits: range(w * WORD, r)};
        s.answer(answer);
        s.emit(`rank(${r}, ${value}) = ${answer}`, `[0, ${r}) の 1 は prefix_[${w}] = ${prefix[w]} と、word ${w} の下位 ${r % WORD} bit の popcount ${inside} の和 ${prefix[w] + inside} 個です。${value ? "" : `0 の個数は r − (1 の個数) = ${answer} です。`}`);
      },
      select(k, value) {
        integer(k, -LIMIT, LIMIT, "順位 k "); integer(value, 0, 1, "探す値 "); needBuild();
        const total = rank(n, value);
        if (k < 0 || k >= total) { hot = {}; s.answer(-1); s.emit(`select(${k}, ${value}) = −1`, `値 ${value} は ${total} 個しかないので −1 です。`); return; }
        let l = 0, r = n;
        while (l < r) {
          const m = l + Math.floor((r - l) / 2), x = rank(m + 1, value);
          hot = {bits: range(l, r), words: [Math.floor(m / WORD)]};
          s.emit(`select の二分探索：[${l}, ${r}) の中央 ${m}`, `rank(${m + 1}, ${value}) = ${x} ${x > k ? `> ${k} なので答えは ${m} 以下` : `≤ ${k} なので答えは ${m} より右`}です。`);
          if (x > k) r = m; else l = m + 1;
        }
        hot = {bits: [l]};
        s.answer(l); s.emit(`select(${k}, ${value}) = ${l}`, `${k} 番目（0 始まり）の ${value} の位置です。rank を使った二分探索なので O(log n) です。`, {active: [l]});
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Binary Trie（binary_trie.hpp） ---------------------------------------------------------------------
  function binaryTrie(input) {
    const B = integer(input.bits, 1, 5, "ビット数 bits "), max = (1 << B) - 1, nodes = [{child: [-1, -1], count: 0}];
    let mask = 0, hot = [];
    const depthOf = [0], rawOf = [0];
    const s = session(() => {
      const state = {mask_: `${mask}（${binary(mask, B)}）`, "size()": nodes[0].count};
      nodes.forEach((node, k) => { state[`nodes_[${k}].count`] = node.count; });
      return {state, panels: [{title: `Binary Trie（辺の数字は格納したビット。葉の下は「格納した値 → いまの値 = 格納値 ⊕ mask_」）`, tree: {
        n: nodes.length, labels: nodes.map((node, k) => (k ? `${node.count}` : `根 ${node.count}`)),
        edges: nodes.flatMap((node, k) => [0, 1].filter(c => node.child[c] >= 0).map(c => [k, node.child[c], String(c), nodes[node.child[c]].count ? undefined : "dashed"])),
        sub: nodes.map((_, k) => (depthOf[k] === B ? `${binary(rawOf[k], B)} → ${rawOf[k] ^ mask}` : "")), roots: nodes.map((_, k) => k === 0)}, active: hot}]};
    });
    s.emit("空の Binary Trie", `値を ${B} bit の 2 進で上位ビットから格納します。節点の数字は、その節点の下にある値の個数（多重集合）です。xor_all は全体に掛ける mask_ を変えるだけです。`);
    const path = raw => { const list = [0]; let k = 0; for (let b = B - 1; b >= 0; --b) { k = nodes[k].child[(raw >> b) & 1]; if (k < 0) return list; list.push(k); } return list; };
    const countOf = x => { const p = path(x ^ mask); return p.length === B + 1 ? nodes[last(p)].count : 0; };
    const value = (x, name = "値 x ") => integer(x, 0, max, name);
    s.run(input.ops, {
      insert(x) {
        value(x);
        const raw = x ^ mask;
        let k = 0; ++nodes[0].count;
        for (let b = B - 1; b >= 0; --b) {
          const c = (raw >> b) & 1;
          if (nodes[k].child[c] < 0) { nodes.push({child: [-1, -1], count: 0}); nodes[k].child[c] = nodes.length - 1; depthOf.push(B - b); rawOf.push((raw >> b) << b); }
          k = nodes[k].child[c]; ++nodes[k].count;
        }
        hot = path(raw);
        s.emit(`insert(${x})：${binary(raw, B)} を格納`, `x ⊕ mask_ = ${x} ⊕ ${mask} = ${raw}（${binary(raw, B)}）の経路をたどり、なければ節点を作り、通った節点の個数を 1 増やします。`);
      },
      erase(x) {
        value(x);
        if (!countOf(x)) { hot = []; s.answer(false); s.emit(`erase(${x}) = false`, `${x} は入っていません。何も変えません。`); return; }
        const raw = x ^ mask, p = path(raw);
        p.forEach(k => { --nodes[k].count; });
        hot = p; s.answer(true);
        s.emit(`erase(${x}) = true`, `経路の個数を 1 ずつ減らします。個数が 0 になった節点も消さずに残します（点線）。`);
      },
      count(x) {
        value(x);
        const c = countOf(x); hot = path(x ^ mask);
        s.answer(c); s.emit(`count(${x}) = ${c}`, `x ⊕ mask_ = ${x ^ mask} の経路の末端の個数です。`);
      },
      xor_all(x) {
        value(x);
        mask ^= x; hot = [];
        s.emit(`xor_all(${x})：mask_ = ${mask}`, `格納した値は書きかえず、mask_ に ${x} を XOR するだけです（O(1)）。いまの値は 格納値 ⊕ mask_ です。`);
      },
      kth(k) { this.kth_xor(k, 0, true); },
      kth_xor(rank, x, plain) {
        integer(rank, -LIMIT, LIMIT, "順位 k "); value(x);
        const label = plain ? `kth(${rank})` : `kth_xor(${rank}, ${x})`;
        if (rank < 0 || rank >= nodes[0].count) { hot = []; s.answer("nullopt"); s.emit(`${label} = nullopt`, `0 ≤ k < size() = ${nodes[0].count} を満たしません。`); return; }
        const key = x ^ mask, list = [0];
        let k = 0, raw = 0;
        for (let b = B - 1; b >= 0; --b) {
          let c = (key >> b) & 1;
          const j = nodes[k].child[c], cnt = j < 0 ? 0 : nodes[j].count, before = rank;
          if (rank >= cnt) { rank -= cnt; c ^= 1; }
          raw |= c << b; k = nodes[k].child[c]; list.push(k); hot = list.slice();
          s.emit(`${label}：ビット ${b}`, `key = x ⊕ mask_ = ${key} のビットと同じ側（${(key >> b) & 1}）には ${cnt} 個あります。${before >= cnt ? `k = ${before} ≥ ${cnt} なので反対側へ（k = ${rank}）。` : `k = ${before} < ${cnt} なのでそちらへ。`}`);
        }
        s.answer(raw ^ mask);
        s.emit(`${label} = ${raw ^ mask}`, plain ? "いまの値（格納値 ⊕ mask_）で小さい方から k 番目（0 始まり）です。" : `いまの値 v のうち v ⊕ ${x} が k 番目に小さいもの（の v）を返します。`);
      },
      order_of_key(x) {
        value(x);
        let answer = 0, k = 0;
        const list = [0];
        for (let b = B - 1; b >= 0 && k !== -1; --b) {
          let c = (mask >> b) & 1, add = 0;
          if ((x >> b) & 1) { const j = nodes[k].child[c]; if (j !== -1) add = nodes[j].count; answer += add; c ^= 1; }
          k = nodes[k].child[c];
          if (k !== -1) list.push(k);
          hot = list.slice();
          s.emit(`order_of_key(${x})：ビット ${b}（ここまで ${answer}）`, (x >> b) & 1 ? `x のビットは 1 です。いまの値のビットが 0 の側（格納ビット ${(mask >> b) & 1}）の ${add} 個はすべて x より小さいので足し、反対側へ進みます。` : "x のビットは 0 です。いまの値のビットが 0 の側へ進みます。");
        }
        s.answer(answer); s.emit(`order_of_key(${x}) = ${answer}`, "x より小さい値の個数です。");
      },
      size() { hot = [0]; s.answer(nodes[0].count); s.emit(`size() = ${nodes[0].count}`, "根の個数です。"); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Persistent Binary Trie（persistent_binary_trie.hpp） ------------------------------------------------
  function persistentBinaryTrie(input) {
    const B = integer(input.bits, 1, 4, "ビット数 bits "), max = (1 << B) - 1;
    const nodes = [{child: [0, 0], count: 0}], versions = [{root: 0, made: "空（節点 0）"}];
    let view = 0, fresh = [], hot = [];
    const s = session(() => {
      const ids = [], edges = [], at = new Map();
      const visit = (k, depth) => { at.set(k, ids.length); ids.push({k, depth}); if (depth < B) for (const c of [0, 1]) { const j = nodes[k].child[c]; if (j) { visit(j, depth + 1); edges.push([at.get(k), at.get(j), String(c)]); } } };
      if (versions[view].root) visit(versions[view].root, 0);
      const state = {"版の数": versions.length, "節点の数": nodes.length};
      versions.forEach((v, i) => { state[`版 ${i} の根`] = v.root; });
      return {state, panels: [
        {title: `版 ${view}（根は節点 ${versions[view].root}）の木。節点の文字は節点番号、下は個数。太枠はこの版で作った節点`, tree: {n: ids.length, labels: ids.map(x => `#${x.k}`),
          edges, sub: ids.map(x => `個数 ${nodes[x.k].count}`), roots: ids.map(x => fresh.includes(x.k))}, active: ids.map((x, i) => (hot.includes(x.k) ? i : -1)).filter(i => i >= 0),
          empty: "この版は空です（根は空の節点 0）。"},
        table("版の一覧（C++ では根の節点番号で版を指定する）", ["版", "根の節点", "作った操作", "要素数"], versions.map((v, i) => [i, v.root, v.made, nodes[v.root].count]), {hot: [view]}),
      ]};
    });
    s.emit("版 0：空の木（節点 0）", `節点 0 は子が自分自身（0）の空の節点です。insert・erase は経路上の ${B + 1} 個の節点をコピーして新しい根を返し、元の版は変えません（path copying）。`);
    const version = v => integer(v, 0, versions.length - 1, "版 ");
    const value = (x, name = "値 x ") => integer(x, 0, max, name);
    const count = (root, x) => { let k = root; for (let b = B - 1; b >= 0; --b) k = nodes[k].child[(x >> b) & 1]; return nodes[k].count; };
    const change = (k, bit, x, erase, made) => {
      const next = nodes.length;
      nodes.push({child: nodes[k].child.slice(), count: nodes[k].count + (erase ? -1 : 1)});
      made.push(next);
      if (bit >= 0) { const side = (x >> bit) & 1; nodes[next].child[side] = change(nodes[k].child[side], bit - 1, x, erase, made); }
      return next;
    };
    const modify = (v, x, erase) => {
      const made = [], root = change(versions[v].root, B - 1, x, erase, made);
      versions.push({root, made: `${erase ? "erase" : "insert"}(版 ${v}, ${x})`});
      view = versions.length - 1; fresh = made; hot = made;
      return root;
    };
    s.run(input.ops, {
      insert(v, x) {
        version(v); value(x);
        const root = modify(v, x, false);
        s.answer(`${root}（版 ${versions.length - 1}）`);
        s.emit(`insert(版 ${v}, ${x}) → 版 ${versions.length - 1}（根 ${root}）`, `${binary(x, B)} の経路の節点 ${fresh.join("・")} を新しく作り、個数を 1 増やします。経路から外れた子は元の版の節点をそのまま指します。`);
      },
      erase(v, x) {
        version(v); value(x);
        if (!count(versions[v].root, x)) { view = v; fresh = []; hot = []; s.answer("nullopt"); s.emit(`erase(版 ${v}, ${x}) = nullopt`, `版 ${v} に ${x} はありません。新しい版は作りません。`); return; }
        const root = modify(v, x, true);
        s.answer(`${root}（版 ${versions.length - 1}）`);
        s.emit(`erase(版 ${v}, ${x}) → 版 ${versions.length - 1}（根 ${root}）`, `経路の節点 ${fresh.join("・")} をコピーし、個数を 1 減らします。個数 0 の節点も残ります。`);
      },
      count(v, x) {
        version(v); value(x);
        view = v; fresh = []; hot = [];
        const c = count(versions[v].root, x);
        let k = versions[v].root; hot.push(k);
        for (let b = B - 1; b >= 0; --b) { k = nodes[k].child[(x >> b) & 1]; if (k) hot.push(k); }
        s.answer(c); s.emit(`count(版 ${v}, ${x}) = ${c}`, `${binary(x, B)} の経路の末端の個数です。`);
      },
      size(v) {
        version(v); view = v; fresh = []; hot = [versions[v].root];
        s.answer(nodes[versions[v].root].count); s.emit(`size(版 ${v}) = ${nodes[versions[v].root].count}`, "根の個数です。");
      },
      kth(v, k, xmask) {
        version(v); integer(k, -LIMIT, LIMIT, "順位 k "); value(xmask, "xor_mask ");
        view = v; fresh = [];
        let root = versions[v].root;
        if (k < 0 || k >= nodes[root].count) { hot = []; s.answer("nullopt"); s.emit(`kth(版 ${v}, ${k}, ${xmask}) = nullopt`, `k は 0 以上 size = ${nodes[root].count} 未満にします。`); return; }
        let result = 0;
        const rank = k;
        hot = [root];
        for (let b = B - 1; b >= 0; --b) {
          let side = (xmask >> b) & 1;
          const count0 = nodes[nodes[root].child[side]].count, before = k;
          if (k >= count0) { k -= count0; side ^= 1; result |= 1 << b; }
          root = nodes[root].child[side]; hot.push(root);
          s.emit(`kth：ビット ${b}`, `xor_mask のビット ${(xmask >> b) & 1} と同じ側には ${count0} 個あります。${before >= count0 ? `k = ${before} ≥ ${count0} なので反対側へ（結果のビット 1）。` : `k = ${before} < ${count0} なのでそちらへ（結果のビット 0）。`}`);
        }
        s.answer(result);
        s.emit(`kth(版 ${v}, ${rank}, ${xmask}) = ${result}`, `版 ${v} の値 x を x ⊕ ${xmask} で小さい順に並べたときの ${rank} 番目（0 始まり）の x ⊕ ${xmask} です（C++ は XOR したあとの値を返します）。`);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Fast Set（fast_set.hpp） ----------------------------------------------------------------------------
  function fastSet(input) {
    const n = integer(input.n, 1, 64, "大きさ n "), W = integer(input.word === undefined ? 4 : Number(input.word), 2, 8, "語の幅 ");
    const levels = [];
    for (let words = Math.max(1, Math.ceil(n / W)); ; words = Math.ceil(words / W)) { levels.push(Array(words).fill(0)); if (words === 1) break; }
    const cols = levels[0].length * W, span = h => W ** h;
    let size = 0, hot = [];
    const s = session(() => {
      const state = {size_: size};
      levels.forEach((row, h) => row.forEach((word, w) => { state[`levels_[${h}][${w}]`] = binary(word, W); }));
      return {state, panels: [{title: `levels_（段 h の 1 ビットは、段 h − 1 の語 1 つが空でないこと。語は ${W} bit。灰色は n 以上）`, levels: {cols, rows: levels.map((row, h) => {
        const cells = [];
        for (let i = 0; i < row.length * W; ++i) {
          const start = i * span(h); if (start >= cols) break;
          const width = Math.min(span(h), cols - start), bit = (row[Math.floor(i / W)] >> (i % W)) & 1;
          cells.push(cellOf(start, width, h ? `段${h}[${i}]` : `${i}`, bit, hot.some(([a, b]) => a === h && b === i) ? "now" : h === 0 && i >= n ? "outside" : ""));
        }
        return cells;
      })}}]};
    });
    s.emit(`FastSet(${n})：${levels.length} 段`, `段 0 は ${levels[0].length} 語（${W} bit ずつ）、上の段は下の段の語が空でないかを 1 bit で持ちます。語の数が 1 になるまで段を積みます。`);
    const low = x => { let i = 0; while (!((x >> i) & 1)) ++i; return i; };
    const high = x => { let i = W - 1; while (!((x >> i) & 1)) --i; return i; };
    const contains = x => x >= 0 && x < n && ((levels[0][Math.floor(x / W)] >> (x % W)) & 1) === 1;
    const at = x => integer(x, 0, n - 1, "値 x ");
    s.run(input.ops, {
      insert(x) {
        at(x);
        if (contains(x)) { hot = [[0, x]]; s.answer(false); s.emit(`insert(${x}) = false`, "すでに入っています。"); return; }
        ++size;
        for (let h = 0; h < levels.length; ++h) {
          const w = Math.floor(x / W), nonempty = levels[h][w] !== 0;
          levels[h][w] |= 1 << (x % W); hot = [[h, x]];
          s.emit(`insert(${x})：段 ${h} の bit ${x} を立てる`, nonempty ? `この語はもともと空でなかったので、上の段はすでに 1 です。ここで止めます。` : (h + 1 < levels.length ? `この語は空だったので、上の段の bit ${Math.floor(x / W)} も立てます。` : "最上段まで来ました。"));
          if (nonempty) break;
          x = Math.floor(x / W);
        }
        s.answer(true);
      },
      erase(x) {
        at(x);
        if (!contains(x)) { hot = [[0, x]]; s.answer(false); s.emit(`erase(${x}) = false`, "入っていません。"); return; }
        --size;
        for (let h = 0; h < levels.length; ++h) {
          const w = Math.floor(x / W);
          levels[h][w] &= ~(1 << (x % W)); hot = [[h, x]];
          s.emit(`erase(${x})：段 ${h} の bit ${x} を消す`, levels[h][w] ? "この語にはまだ 1 が残るので、上の段は 1 のままです。ここで止めます。" : (h + 1 < levels.length ? `この語が空になったので、上の段の bit ${Math.floor(x / W)} も消します。` : "最上段まで来ました。"));
          if (levels[h][w]) break;
          x = Math.floor(x / W);
        }
        s.answer(true);
      },
      contains(x) { integer(x, -LIMIT, LIMIT, "値 x "); const c = contains(x); hot = x >= 0 && x < n ? [[0, x]] : []; s.answer(c); s.emit(`contains(${x}) = ${c}`, "段 0 の bit を見るだけです。範囲外は false です。"); },
      size() { hot = []; s.answer(size); s.emit(`size() = ${size}`, "入っている値の個数です。"); },
      next(x0) {
        integer(x0, -LIMIT, LIMIT, "値 x ");
        let x = Math.max(0, x0);
        if (x >= n) { hot = []; s.answer(n); s.emit(`next(${x0}) = ${n}（n 以上）`, "x ≥ n のときは n を返します。"); return; }
        for (let h = 0; h < levels.length; ++h) {
          if (Math.floor(x / W) >= levels[h].length) break;
          const word = levels[h][Math.floor(x / W)] >> (x % W);
          hot = [[h, x]];
          if (!word) { s.emit(`next(${x0})：段 ${h} の語に ${x} 以上の 1 がない`, `この語の bit ${x} 以上は 0 です。1 つ上の段で次の語（bit ${Math.floor(x / W) + 1}）から探します。`); x = Math.floor(x / W) + 1; continue; }
          x += low(word);
          const path = [[h, x]];
          for (let k = h - 1; k >= 0; --k) { x = x * W + low(levels[k][x]); path.push([k, x]); }
          hot = path;
          const answer = x < n ? x : n;
          s.answer(answer);
          s.emit(`next(${x0}) = ${answer}`, `段 ${h} で 1 が見つかったので、そこから下の段へ、各語の最下位の 1 をたどって降ります。`);
          return;
        }
        hot = []; s.answer(n); s.emit(`next(${x0}) = ${n}（なし）`, "最上段まで 1 が見つからなかったので n を返します。");
      },
      prev(x0) {
        integer(x0, -LIMIT, LIMIT, "値 x ");
        let x = Math.min(x0, n - 1);
        if (x < 0) { hot = []; s.answer(-1); s.emit(`prev(${x0}) = −1`, "x < 0 のときは −1 を返します。"); return; }
        for (let h = 0; h < levels.length; ++h) {
          if (x < 0) break;
          const w = Math.floor(x / W), word = levels[h][w] & ((1 << (x % W + 1)) - 1);
          hot = [[h, x]];
          if (!word) { s.emit(`prev(${x0})：段 ${h} の語に ${x} 以下の 1 がない`, `1 つ上の段で前の語（bit ${w - 1}）から探します。`); x = w - 1; continue; }
          x = w * W + high(word);
          const path = [[h, x]];
          for (let k = h - 1; k >= 0; --k) { x = x * W + high(levels[k][x]); path.push([k, x]); }
          hot = path; s.answer(x);
          s.emit(`prev(${x0}) = ${x}`, `段 ${h} で 1 が見つかったので、下の段へ各語の最上位の 1 をたどって降ります。`);
          return;
        }
        hot = []; s.answer(-1); s.emit(`prev(${x0}) = −1（なし）`, "1 が見つからなかったので −1 を返します。");
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Dynamic Bitset（dynamic_bitset.hpp） ----------------------------------------------------------------
  function dynamicBitset(input) {
    const n = integer(input.n, 1, 48, "大きさ n "), W = 8, words = Math.ceil(n / W), full = (1 << W) - 1;
    const trim = list => { if (n % W) list[words - 1] &= (1 << (n % W)) - 1; return list; };
    // 位置の列。図の操作欄からは「2,6,10」の形（空は「-」）で受け取る
    const fromList = (list, name) => {
      if (typeof list === "string") list = list === "-" || list === "" ? [] : list.split(",").map(Number);
      if (!Array.isArray(list) || list.some(p => !Number.isInteger(p) || p < 0 || p >= n)) fail(`${name}は 0〜${n - 1} の位置の列にしてください。`);
      const out = Array(words).fill(0); list.forEach(p => { out[Math.floor(p / W)] |= 1 << (p % W); }); return out;
    };
    let bits = fromList(input.ones || [], "最初に立てる位置 ones "), other = null, hotWords = [], hotBits = [];
    const test = p => (bits[Math.floor(p / W)] >> (p % W)) & 1;
    const listText = list => range(0, n).filter(p => (list[Math.floor(p / W)] >> (p % W)) & 1).join(", ");
    const s = session(() => {
      const state = {};
      bits.forEach((x, i) => { state[`bits_[${i}]`] = binary(x, W); });
      const panels = [
        strip("位置ごとのビット（添字の昇順。<< は添字が大きい方へずらす）", range(0, n).map(test), {hot: hotBits}),
        {title: `bits_（1 語 ${W} bit。行が語、列は語の中のビット番号で、上位を左に書く）`, grid: bits.map(x => range(0, W).map(c => ((x >> (W - 1 - c)) & 1))),
          rowLabels: bits.map((_, i) => `bits_[${i}]`), colLabels: range(0, W).map(c => W - 1 - c), hot: hotWords.flatMap(i => range(0, W).map(c => [i, c]))},
      ];
      if (other) panels.push({title: "相手のビット列 b（同じ語に分けて語ごとに演算する）", grid: other.map(x => range(0, W).map(c => ((x >> (W - 1 - c)) & 1))), rowLabels: other.map((_, i) => `b[${i}]`), colLabels: range(0, W).map(c => W - 1 - c)});
      return {state, panels};
    });
    const clear = () => { other = null; hotWords = []; hotBits = []; };
    s.emit(`DynamicBitset(${n})：${words} 語`, `${n} bit を ${W} bit ずつの語に分けて持ちます（C++ は 64 bit）。最後の語の n 以上のビットは trim で常に 0 にします。`);
    const pos = p => integer(p, 0, n - 1, "位置 p ");
    const shift = k => integer(k, 0, LIMIT, "ずらす量 ");
    s.run(input.ops, {
      set(p, v = 1) { pos(p); integer(v, 0, 1, "値 "); clear(); const m = 1 << (p % W); if (v) bits[Math.floor(p / W)] |= m; else bits[Math.floor(p / W)] &= ~m; hotWords = [Math.floor(p / W)]; hotBits = [p];
        s.emit(`set(${p}, ${v})`, `語 ${Math.floor(p / W)} の bit ${p % W} を ${v} にします（${v ? "OR" : "AND NOT"}）。`); },
      flip(p) { pos(p); clear(); bits[Math.floor(p / W)] ^= 1 << (p % W); hotWords = [Math.floor(p / W)]; hotBits = [p]; s.emit(`flip(${p})`, `語 ${Math.floor(p / W)} を bit ${p % W} だけ XOR します。`); },
      test(p) { pos(p); clear(); hotBits = [p]; hotWords = [Math.floor(p / W)]; s.answer(test(p) === 1); s.emit(`test(${p}) = ${test(p) === 1}`, `語 ${Math.floor(p / W)} を ${p % W} だけ右へずらした最下位ビットです。`); },
      reset() { clear(); bits.fill(0); s.emit("reset()", "すべての語を 0 にします。"); },
      count() { clear(); const c = bits.reduce((t, x) => t + range(0, W).filter(i => (x >> i) & 1).length, 0); hotWords = range(0, words); s.answer(c);
        s.emit(`count() = ${c}`, `語ごとの popcount（${bits.map(x => range(0, W).filter(i => (x >> i) & 1).length).join(" + ")}）の和です。`); },
      any() { clear(); const a = bits.some(x => x); s.answer(a); s.emit(`any() = ${a}`, "0 でない語が 1 つでもあれば true です。"); },
      and(list) { clear(); other = fromList(list, "相手の位置 "); bits = bits.map((x, i) => x & other[i]); hotWords = range(0, words); s.emit(`&= {${listText(other)}}`, "語ごとに AND します。"); },
      or(list) { clear(); other = fromList(list, "相手の位置 "); bits = bits.map((x, i) => x | other[i]); hotWords = range(0, words); s.emit(`|= {${listText(other)}}`, "語ごとに OR します。"); },
      xor(list) { clear(); other = fromList(list, "相手の位置 "); bits = bits.map((x, i) => x ^ other[i]); hotWords = range(0, words); s.emit(`^= {${listText(other)}}`, "語ごとに XOR します。"); },
      not() { clear(); bits = trim(bits.map(x => ~x & full)); hotWords = range(0, words); s.emit("~（反転）", `語ごとに反転し、最後の語の n 以上のビットを trim で 0 に戻します。`); },
      shl(k) {
        shift(k); clear();
        if (k >= n) { bits = Array(words).fill(0); s.emit(`<< ${k}`, `ずらす量が n = ${n} 以上なので、結果はすべて 0 です。`); return; }
        const q = Math.floor(k / W), sh = k % W, old = bits.slice(), r = Array(words).fill(0);
        for (let i = q; i < words; ++i) {
          r[i] = (old[i - q] << sh) & full;
          if (sh && i > q) r[i] |= old[i - q - 1] >> (W - sh);
        }
        bits = trim(r); hotWords = range(q, words); hotBits = range(0, n).filter(p => test(p));
        s.emit(`<< ${k}（添字が大きい方へ ${k}）`, `語単位で q = ${q} 語、語の中で s = ${sh} bit ずらします。r[i] = b[i − q] << s に、s > 0 なら下の語 b[i − q − 1] >> (${W} − s) からあふれた分を足し、最後に trim します。`);
      },
      shr(k) {
        shift(k); clear();
        if (k >= n) { bits = Array(words).fill(0); s.emit(`>> ${k}`, `ずらす量が n = ${n} 以上なので、結果はすべて 0 です。`); return; }
        const q = Math.floor(k / W), sh = k % W, old = bits.slice(), r = Array(words).fill(0);
        for (let i = 0; i + q < words; ++i) {
          r[i] = old[i + q] >> sh;
          if (sh && i + q + 1 < words) r[i] |= (old[i + q + 1] << (W - sh)) & full;
        }
        bits = r; hotWords = range(0, words - q); hotBits = range(0, n).filter(p => test(p));
        s.emit(`>> ${k}（添字が小さい方へ ${k}）`, `r[i] = b[i + q] >> s に、s > 0 なら上の語 b[i + q + 1] << (${W} − s) を足します（q = ${q}、s = ${sh}）。`);
      },
      find_next(p) {
        integer(p, 0, LIMIT, "位置 p "); clear();
        if (p >= n) { s.answer(n); s.emit(`find_next(${p}) = ${n}`, "p ≥ n なので size() を返します。"); return; }
        let i = Math.floor(p / W), x = bits[i] & ((full << (p % W)) & full);
        hotWords = [i];
        s.emit(`find_next(${p})：語 ${i} の bit ${p % W} 以上を見る`, `bits_[${i}] & (~0 << ${p % W}) = ${binary(x, W)}`);
        while (!x) {
          if (++i === words) { s.answer(n); s.emit(`find_next(${p}) = ${n}（なし）`, "最後の語まで 0 だったので size() を返します。"); return; }
          x = bits[i]; hotWords = [i];
          s.emit(`find_next(${p})：次の語 ${i}`, `bits_[${i}] = ${binary(x, W)}`);
        }
        const answer = i * W + Math.log2(x & -x);
        hotBits = [answer]; s.answer(answer);
        s.emit(`find_next(${p}) = ${answer}`, `語 ${i} の最下位の 1（ctz）の位置です。`);
      },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Priority Sum（priority_sum.hpp） --------------------------------------------------------------------
  function prioritySum(input) {
    const greater = input.order === "greater", before = (a, b) => (greater ? a > b : a < b);
    let k = integer(input.k, 0, 40, "k "), selected = [], rest = [], sum = 0, moved = [];
    const sort = list => list.sort((a, b) => (greater ? b - a : a - b));
    const s = session(() => ({state: {k_: k, sum_: sum, "selected_": `{${selected.join(", ")}}`, "rest_": `{${rest.join(", ")}}`}, panels: [
      strip(`selected_（${greater ? "大きい" : "小さい"}方から k 個。和を sum_ に持つ）`, selected, {hot: selected.map((x, i) => (moved.includes(x) ? i : -1)).filter(i => i >= 0), labels: selected.map((_, i) => i)}),
      strip("rest_（残り）", rest, {hot: rest.map((x, i) => (moved.includes(x) ? i : -1)).filter(i => i >= 0), labels: rest.map((_, i) => i)}),
    ]}));
    s.emit(`PrioritySum(k = ${k})`, `比較は ${greater ? "std::greater（大きい順）" : "std::less（小さい順）"} です。先頭 k 個を selected_、残りを rest_ の multiset に分け、selected_ の和 sum_ を保ちます。`);
    const balance = label => {
      const target = Math.min(k, selected.length + rest.length);
      while (selected.length > target) { const x = selected.pop(); sum -= x; rest.push(x); sort(rest); moved = [x]; s.emit(`${label}：${x} を rest_ へ`, `selected_ が ${target} 個を超えるので、selected_ の末尾（最も後ろの順位）を rest_ へ移します。sum_ = ${sum}`); }
      while (selected.length < target) { const x = rest.shift(); sum += x; selected.push(x); sort(selected); moved = [x]; s.emit(`${label}：${x} を selected_ へ`, `selected_ が ${target} 個に足りないので、rest_ の先頭を移します。sum_ = ${sum}`); }
      while (selected.length && rest.length && before(rest[0], last(selected))) {
        const x = selected.pop(), y = rest.shift();
        selected.push(y); rest.push(x); sort(selected); sort(rest); sum += y - x; moved = [x, y];
        s.emit(`${label}：${x} と ${y} を入れかえる`, `rest_ の先頭 ${y} が selected_ の末尾 ${x} より前に来るので交換します。sum_ = ${sum}`);
      }
      moved = [];
    };
    const value = x => integer(x, -LIMIT, LIMIT, "値 x ");
    s.run(input.ops, {
      insert(x) { value(x); rest.push(x); sort(rest); moved = [x]; s.emit(`insert(${x})：rest_ に入れる`, "いったん rest_ に入れてから balance() で整えます。"); balance(`insert(${x})`); },
      erase(x) {
        value(x);
        let i = selected.indexOf(x);
        if (i >= 0) { selected.splice(i, 1); sum -= x; moved = []; s.emit(`erase(${x})：selected_ から消す`, `selected_ にあるので消して sum_ から引きます。sum_ = ${sum}`); }
        else { i = rest.indexOf(x); if (i < 0) { moved = []; s.answer(false); s.emit(`erase(${x}) = false`, "どちらにもありません。"); return; } rest.splice(i, 1); s.emit(`erase(${x})：rest_ から消す`, "selected_ になく rest_ にあるので消します。"); }
        balance(`erase(${x})`); s.answer(true);
      },
      set_k(x) { k = integer(x, 0, 40, "k "); moved = []; s.emit(`set_k(${k})`, "k を変えて balance() します。"); balance(`set_k(${k})`); },
      sum() { moved = []; s.answer(sum); s.emit(`sum() = ${sum}`, `selected_ の和です（${selected.join(" + ") || "空"}）。`); },
      size() { moved = []; s.answer(selected.length + rest.length); s.emit(`size() = ${selected.length + rest.length}`, "selected_ と rest_ の大きさの和です。"); },
    });
    return {steps: s.steps, answers: s.answers};
  }

  // ---- Static Range Mex（static_range_mex.hpp） ------------------------------------------------------------
  function staticRangeMex(input) {
    const a = numbers(input.values, "値の列 values ", 1, 12), n = a.length;
    const nodes = [{left: 0, right: 0, last: -1}], roots = [0];
    let view = 0, fresh = [], path = [], focus = null;
    const update = (root, l, r, p, time) => {
      const k = nodes.length; nodes.push({...nodes[root]}); fresh.push(k);
      if (r - l === 1) { nodes[k].last = time; return k; }
      const m = l + Math.floor((r - l) / 2);
      if (p < m) nodes[k].left = update(nodes[k].left, l, m, p, time); else nodes[k].right = update(nodes[k].right, m, r, p, time);
      nodes[k].last = Math.min(nodes[nodes[k].left].last, nodes[nodes[k].right].last);
      return k;
    };
    const s = session(() => {
      const rows = [];
      const walk = (k, lo, hi, depth) => {
        (rows[depth] = rows[depth] || []).push(cellOf(lo, hi - lo, hi - lo === 1 ? `値 ${lo}` : `[${lo},${hi})`, nodes[k].last,
          path.includes(k) && k ? "now" : fresh.includes(k) ? "mark" : k ? "" : "outside"));
        if (hi - lo > 1) { const m = lo + Math.floor((hi - lo) / 2); walk(nodes[k].left, lo, m, depth + 1); walk(nodes[k].right, m, hi, depth + 1); }
      };
      walk(roots[view], 0, n + 1, 0);
      const state = {"節点の数": nodes.length - 1};
      roots.forEach((r, i) => { state[`roots_[${i}]`] = r; });
      return {state, panels: [
        strip("値の列 values", a, {hot: focus ? range(focus[0], focus[1]) : view ? [view - 1] : []}),
        {title: `版 roots_[${view}]（先頭 ${view} 個まで）の木。値 v の葉は v が最後に出た位置、内側の節点は子の最小。−1 は未出現、灰色は空の節点 0`, levels: {cols: n + 1, rows}},
      ]};
    });
    s.emit(`空の木（値 0〜${n} の葉）`, `値 0〜n = ${n} について「最後に出た位置」を持つ永続セグメント木を、先頭から 1 つずつ足して roots_[0..n] の版を作ります。n より大きい値と負の値は mex に関係しないので飛ばします。`);
    a.forEach((x, i) => {
      fresh = []; path = [];
      if (x >= 0 && x <= n) roots.push(update(roots[i], 0, n + 1, x, i)); else roots.push(roots[i]);
      view = i + 1;
      s.emit(`roots_[${i + 1}]：values[${i}] = ${x}`, x >= 0 && x <= n ? `値 ${x} の葉の last を ${i} にし、根までの節点 ${fresh.length} 個だけをコピーして最小を計算し直します（太枠が新しい節点）。` : `${x} は 0〜${n} の外なので、前の版の根をそのまま使います。`);
    });
    fresh = [];
    s.run(input.ops, {
      mex(l, r) {
        bounds(l, r, n);
        view = r; focus = [l, r];
        let k = roots[r], lo = 0, hi = n + 1;
        path = [k];
        while (hi - lo > 1) {
          const m = lo + Math.floor((hi - lo) / 2), leftLast = nodes[nodes[k].left].last;
          if (leftLast < l) { k = nodes[k].left; hi = m; } else { k = nodes[k].right; lo = m; }
          path.push(k);
          s.emit(`mex(${l}, ${r})：[${lo}, ${hi}) へ`, leftLast < l ? `左の子 [${lo}, ${m === hi ? m : hi}) の最小 last = ${leftLast} < l = ${l}。左に「区間 [l, r) に出ない値」があるので左へ。` : `左の子の値はすべて位置 ${l} 以上（last の最小 ${leftLast} ≥ l）に出ているので右へ。`);
        }
        s.answer(lo); s.emit(`mex(${l}, ${r}) = ${lo}`, `版 roots_[${r}] は先頭 ${r} 個を見ています。最後に出た位置が l = ${l} 未満の最小の値 ${lo} が [${l}, ${r}) に出ない最小の値です。`);
        path = []; focus = null;
      },
    });
    return {steps: s.steps, answers: s.answers, result: Object.values(s.answers)};
  }

  // ---- Range Majority（range_majority.hpp） ----------------------------------------------------------------
  function rangeMajority(input) {
    const a = numbers(input.values, "値の列 values ", 1, 16), n = a.length;
    let base = 1; while (base < n) base *= 2;
    const tree = Array.from({length: 2 * base}, () => ({index: -1, count: 0}));
    const positions = new Map();
    a.forEach((x, i) => { tree[base + i] = {index: i, count: 1}; if (!positions.has(x)) positions.set(x, []); positions.get(x).push(i); });
    const combine = (p, q) => {
      if (!p.count) return q; if (!q.count) return p;
      if (a[p.index] === a[q.index]) return {index: p.index, count: p.count + q.count};
      if (p.count > q.count) return {index: p.index, count: p.count - q.count};
      return {index: q.index, count: q.count - p.count};
    };
    const show = v => (v.count ? `${a[v.index]}×${v.count}` : "—");
    let hot = [], focus = null, side = {};
    const s = session(() => {
      const rows = [];
      for (let d = 0; (1 << d) <= base; ++d) {
        const width = base >> d, row = [];
        for (let j = 0; j < 1 << d; ++j) { const k = (1 << d) + j; if (j * width < n || d === 0) row.push(cellOf(j * width, width, `tree_[${k}]`, show(tree[k]), hot.includes(k) ? "now" : j * width >= n ? "outside" : "")); }
        rows.push(row);
      }
      return {state: {base_: base, ...side}, panels: [
        strip("値の列 values_", a, {hot: focus ? range(focus[0], focus[1]) : []}),
        {title: "tree_（投票：「候補 × 残りの票数」。同じ値なら足し、違えば多い方から少ない方を引く）", levels: {cols: base, rows}},
        table("positions_（値ごとの出現位置。頻度は二分探索で数える）", ["値", "位置"], [...positions.keys()].sort((x, y) => x - y).map(x => [x, positions.get(x).join(", ")])),
      ]};
    });
    s.emit(`葉に (i, 1) を置く（base_ = ${base}）`, "葉 base_ + i は「候補 values_[i]・票 1」です。");
    for (let k = base - 1; k >= 1; --k) tree[k] = combine(tree[2 * k], tree[2 * k + 1]);
    hot = range(1, base);
    s.emit("内側の節点を下から combine する", "Boyer–Moore の多数決投票を区間ごとに合わせます。区間に過半数の値があれば、その値が必ず候補として残ります（候補が過半数とは限りません）。");
    hot = [];
    const candidate = (l, r, label) => {
      let p = {index: -1, count: 0}, q = {index: -1, count: 0};
      for (let x = base + l, y = base + r; x < y; x = Math.floor(x / 2), y = Math.floor(y / 2)) {
        const used = [];
        if (x & 1) { used.push(x); p = combine(p, tree[x++]); }
        if (y & 1) { used.push(--y); q = combine(tree[y], q); }
        if (used.length) { hot = used; side = {"左の票 a": show(p), "右の票 b": show(q)}; s.emit(`${label}：節点 ${used.join("・")} を合わせる`, `左端は a = combine(a, 節点)、右端は b = combine(節点, b) です。`); }
      }
      const v = combine(p, q); hot = []; side = {"候補": show(v)};
      return v.count ? a[v.index] : null;
    };
    const frequency = (l, r, x) => (positions.get(x) || []).filter(p => l <= p && p < r).length;
    s.run(input.ops, {
      candidate(l, r) {
        bounds(l, r, n); focus = [l, r];
        const c = candidate(l, r, `candidate(${l}, ${r})`);
        s.answer(c === null ? "nullopt" : c); s.emit(`candidate(${l}, ${r}) = ${c === null ? "nullopt" : c}`, "combine(a, b) の候補です。過半数かどうかはまだ確かめていません。"); side = {};
      },
      majority(l, r) {
        bounds(l, r, n); focus = [l, r];
        const c = candidate(l, r, `majority(${l}, ${r})`);
        if (c === null) { s.answer("nullopt"); s.emit(`majority(${l}, ${r}) = nullopt`, "候補がありません（空区間など）。"); side = {}; return; }
        const f = frequency(l, r, c), ok = f > Math.floor((r - l) / 2);
        side = {"候補": c, "frequency": f, "(r − l) / 2": Math.floor((r - l) / 2)};
        s.answer(ok ? c : "nullopt");
        s.emit(`majority(${l}, ${r}) = ${ok ? c : "nullopt"}`, `候補 ${c} の出現数を positions_ の二分探索で数えると ${f} 回。${ok ? `${f} > ${Math.floor((r - l) / 2)} なので過半数です。` : `${f} ≤ ${Math.floor((r - l) / 2)} なので過半数の値はありません。`}`, {active: range(l, r).filter(i => a[i] === c)});
        side = {};
      },
      frequency(l, r, x) {
        bounds(l, r, n); integer(x, -LIMIT, LIMIT, "値 "); focus = [l, r];
        const f = frequency(l, r, x);
        s.answer(f); s.emit(`frequency(${l}, ${r}, ${x}) = ${f}`, `positions_[${x}] = {${(positions.get(x) || []).join(", ")}} で lower_bound(r) − lower_bound(l) を取ります。`, {active: range(l, r).filter(i => a[i] === x)});
      },
    });
    return {steps: s.steps, answers: s.answers, result: Object.values(s.answers)};
  }

  // ---- Static Range Mode（static_range_mode.hpp） ----------------------------------------------------------
  function staticRangeMode(input) {
    const a = numbers(input.values, "値の列 values ", 1, 16), n = a.length;
    const keys = [...new Set(a)].sort((x, y) => x - y), key = a.map(x => keys.indexOf(x));
    const block = input.block === undefined || input.block === "auto" ? Math.max(1, Math.floor(Math.sqrt(n + 1))) : integer(Number(input.block), 1, n, "ブロック幅 ");
    const blocks = Math.ceil(n / block), best = Array.from({length: blocks}, () => Array(blocks).fill(-1));
    const positions = keys.map((_, k) => range(0, n).filter(i => key[i] === k));
    const frequency = (k, l, r) => positions[k].filter(p => l <= p && p < r).length;
    let hotCells = [], focus = null, side = {}, active = [];
    const s = session(() => ({state: {block_: block, blocks_: blocks, ...side}, panels: [
      strip("a_（大きい数字は座標圧縮した番号。上は「位置：元の値」）", key, {hot: active, labels: a.map((x, i) => `${i}：${x}`)}),
      {title: "best_[b][c]：ブロック b〜c をつないだ区間の最頻値（同数なら小さい値）", grid: best.map(row => row.map(k => (k < 0 ? "" : keys[k]))),
        rowLabels: range(0, blocks).map(b => `b = ${b}`), colLabels: range(0, blocks).map(c => `c = ${c}`), hot: hotCells},
      table("ブロック", ["番号", "位置"], range(0, blocks).map(b => [b, `[${b * block}, ${Math.min(n, (b + 1) * block)})`]), {hot: focus ? range(0, blocks).filter(b => focus[0] <= b * block && (b + 1) * block <= focus[1]) : []}),
    ]}));
    s.emit(`ブロック幅 block_ = ${block}`, `値を 0〜${keys.length - 1} に座標圧縮し、${n} 個を幅 ${block} のブロック ${blocks} 個に分けます。`);
    for (let b = 0; b < blocks; ++b) {
      const count = Array(keys.length).fill(0);
      let top = -1;
      for (let i = b * block; i < n; ++i) {
        const x = key[i]; ++count[x];
        if (top === -1 || count[x] > count[top] || (count[x] === count[top] && x < top)) top = x;
        best[b][Math.floor(i / block)] = top;
      }
      hotCells = range(b, blocks).map(c => [b, c]);
      s.emit(`best_[${b}][・]：ブロック ${b} から右へ数える`, `位置 ${b * block} から末尾まで 1 つずつ数え、各ブロックの終わりまでの最頻値を記録します（O(n) を ${blocks} 回）。`);
    }
    hotCells = [];
    s.run(input.ops, {
      mode(l, r) {
        bounds(l, r, n); focus = [l, r]; active = range(l, r);
        if (l === r) { s.answer("nullopt"); s.emit(`mode(${l}, ${r}) = nullopt`, "空区間です。"); focus = null; active = []; return; }
        const first = Math.ceil(l / block), lastBlock = Math.floor(r / block);
        let winner = -1, count = 0;
        const consider = (k, why) => {
          const f = frequency(k, l, r), wins = f > count || (f === count && k < winner);
          if (wins) { winner = k; count = f; }
          side = {"いまの答え": winner < 0 ? "—" : `${keys[winner]}（${count} 回）`};
          s.emit(`mode(${l}, ${r})：${why} の値 ${keys[k]} を数える`, `positions_ の二分探索で [${l}, ${r}) の出現数は ${f} 回。${wins ? "答えを更新します。" : "いまの答えのままです。"}`);
        };
        if (first < lastBlock) {
          hotCells = [[first, lastBlock - 1]];
          consider(best[first][lastBlock - 1], `best_[${first}][${lastBlock - 1}]`);
          hotCells = [];
          for (let i = l; i < first * block; ++i) { active = [i]; consider(key[i], `左のはみ出し a_[${i}]`); }
          for (let i = lastBlock * block; i < r; ++i) { active = [i]; consider(key[i], `右のはみ出し a_[${i}]`); }
        } else for (let i = l; i < r; ++i) { active = [i]; consider(key[i], `a_[${i}]（まるごと入るブロックがない）`); }
        const answer = `(${keys[winner]}, ${count})`;
        active = range(l, r).filter(i => key[i] === winner);
        s.answer(answer); s.emit(`mode(${l}, ${r}) = ${answer}`, "最頻値は「中のブロック列の最頻値」か「両端のはみ出しに出る値」のどれかです。");
        focus = null; side = {}; active = [];
      },
    });
    return {steps: s.steps, answers: s.answers, result: Object.values(s.answers)};
  }

  // ---- Static Range LIS（static_range_lis.hpp） ------------------------------------------------------------
  function staticRangeLis(input) {
    const a = numbers(input.values, "値の列 values ", 1, 12), n = a.length;
    const order = range(0, n).sort((x, y) => (a[x] !== a[y] ? a[x] - a[y] : y - x)), perm = Array(n);
    order.forEach((i, rank) => { perm[i] = rank; });
    let hot = [], tails = [], focus = null;
    const s = session(() => ({state: {size_: n, "tails（図だけの計算）": tails.length ? `[${tails.join(", ")}]` : "—"}, panels: [
      strip("values", a, {hot: focus ? range(focus[0], focus[1]) : []}),
      strip("permutation（値の順位。同じ値は後ろの位置ほど小さい順位）", perm, {hot}),
    ]}));
    s.emit("値を順位の順列に直す", "同じ値は位置の逆順に順位を付けます。こうすると、順列の（狭義）増加部分列が元の列の狭義増加部分列とちょうど対応します。C++ はこの順列から seaweed（unit-Monge 積）で全区間の答えを持ち、1 回の問い合わせを O(log n) で返します。");
    s.run(input.ops, {
      query(l, r) {
        bounds(l, r, n); focus = [l, r]; tails = [];
        for (let i = l; i < r; ++i) {
          let p = 0; while (p < tails.length && tails[p] < perm[i]) ++p;
          tails[p] = perm[i]; hot = [i];
          s.emit(`query(${l}, ${r})：位置 ${i}`, `順位 ${perm[i]} を tails の ${p} 番目に置きます（tails[k] は長さ k + 1 の増加列の末尾の最小）。`);
        }
        hot = []; s.answer(tails.length);
        s.emit(`query(${l}, ${r}) = ${tails.length}`, l === r ? "空区間の LIS は 0 です。" : "tails の長さが LIS の長さです。この手順は図のための計算で、C++ は表を引くだけです。");
        focus = null; tails = [];
      },
    });
    return {steps: s.steps, answers: s.answers, result: Object.values(s.answers).map(String)};
  }

  const MODES = {
    disjoint_sparse_table: disjointSparseTable, sqrt_tree: sqrtTree, linear_rmq: linearRmq,
    succinct_bit_vector: succinctBitVector, wavelet: waveletMatrix, weighted_wavelet_matrix: weightedWaveletMatrix, wavelet_tree: waveletTree,
    fast_set: fastSet, dynamic_bitset: dynamicBitset, binary_trie: binaryTrie, persistent_binary_trie: persistentBinaryTrie, priority_sum: prioritySum,
    static_range_mex: staticRangeMex, range_majority: rangeMajority, static_range_mode: staticRangeMode, static_range_lis: staticRangeLis,
  };
  const api = {
    ids: Object.keys(MODES),
    run(id, input) { if (!MODES[id]) fail(`未知のモード ${id}`); return MODES[id](input || {}); },
  };
  if (typeof module === "object" && module.exports) module.exports = api;
  root.StaticQueryVariants = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
