/* 組合せ最適化：線形計画と集合関数の 6 件（linear_program・low_dimensional_lp・integer_program・fractional_programming・
 * base_polyhedron・submodular_optimization）。C++ の BigRational の計算は BigInt の有理数（CGKernel.Q）で同じ順に行う。
 *   COLinear.run(id, input) → {steps, result, raw}
 * fractional_programming だけは C++ が long double、図は double（分母が 2 の冪の入力なら同じ値になる）。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const H = node ? require("../number_theory_basic/modular_model.js").helpers : root.NTModular.helpers;
  const K = node ? require("../computational_geometry/kernel.js") : root.CGKernel;
  const {fail, thrown, recorder, table, vars} = H;
  const {Q, q, geo, gp, gs, gpoly} = K;
  const range = n => Array.from({length: n}, (_, i) => i);
  const ZERO = q(0), ONE = q(1);
  const INT = /^[-+]?\d+$/;
  const tokens = v => (Array.isArray(v) ? v.flat().map(String) : String(v === undefined ? "" : v).trim().split(/[\s,]+/)).filter(s => s !== "");
  const rowsOf = v => (Array.isArray(v) ? v.map(r => (Array.isArray(r) ? r.map(String) : tokens(r))) : String(v || "").split(/\n|;/).map(tokens)).filter(r => r.length);
  function small(s, lo, hi, name) {
    s = String(s === undefined ? "" : s).trim();
    if (/[A-Za-z0-9_]$/.test(name)) name += " ";  // 「max_pivots は」のように英字の名前の後ろは空ける
    if (!INT.test(s)) fail(`${name}は整数にしてください（「${s}」）。`);
    const x = Number(s);
    if (x < lo || x > hi) fail(`${name}は ${lo}〜${hi} の整数にしてください。`);
    return x;
  }
  // 有理数：整数・a/b・小数（3.5 は 7/2）
  function rat(s, name) {
    s = String(s).trim();
    let m;
    if ((m = /^([-+]?\d+)\/(\d+)$/.exec(s))) { if (BigInt(m[2]) === 0n) fail(`${name}の分母が 0 です。`); return q(BigInt(m[1].replace("+", "")), BigInt(m[2])); }
    if ((m = /^([-+]?)(\d*)\.(\d+)$/.exec(s)) && (m[2] || m[3])) return q(BigInt(`${m[1]}${m[2] || "0"}${m[3]}`), 10n ** BigInt(m[3].length));
    if (INT.test(s)) return q(BigInt(s.replace("+", "")));
    return fail(`${name}は整数・分数（a/b）・小数にしてください（「${s}」）。`);
  }
  const limited = (x, name) => { if (x.n < -(10n ** 6n) * x.d || x.n > 10n ** 6n * x.d) fail(`${name}は絶対値 10^6 以下にしてください。`); return x; };
  const qs = x => x.toString();
  const qraw = x => `${x.n}/${x.d}`;
  const vec = xs => `(${xs.map(qs).join(", ")})`;
  const STATUS = ["optimal", "infeasible", "unbounded", "iteration_limit", "numerical_failure"];

  // ---- linear_program（maximize c·x、Ax ≤ b、x ≥ 0。二段階・Bland の規則）------------------------------
  // emit が null なら手順を記録しない（integer_program・submodular_minimize の中で使う）
  function simplex(a, b, c, maxPivots, emit, names) {
    const m = a.length, n = c.length, columns = n + 2 * m;
    const t = range(m).map(() => Array(columns).fill(ZERO)), rhs = Array(m).fill(ZERO), basis = Array(m).fill(0);
    for (let i = 0; i < m; ++i) {
      const s = b[i].sign() < 0 ? q(-1) : ONE;
      rhs[i] = s.mul(b[i]);
      for (let j = 0; j < n; ++j) t[i][j] = s.mul(a[i][j]);
      t[i][n + i] = s;
      if (s.sign() > 0) basis[i] = n + i; else { basis[i] = n + m + i; t[i][n + m + i] = ONE; }
    }
    const out = {status: "iteration_limit", has_primal: false, value: ZERO, primal: [], dual: [], ray: [], pivots: 0};
    const label = j => (j < n ? (names ? names[j] : `x${j}`) : j < n + m ? `s${j - n}` : `a${j - n - m}`);
    const used = j => j < n + m || basis.includes(j) || t.some(r => r[j].sign());
    const tableau = (title, cost, hot = [], phase) => {
      const cols = range(columns).filter(used);
      const reduced = cols.map(j => { let r = cost[j]; for (let i = 0; i < t.length; ++i) r = r.sub(cost[basis[i]].mul(t[i][j])); return r; });
      return table(title, ["基底", ...cols.map(label), "右辺"], [...t.map((r, i) => [label(basis[i]), ...cols.map(j => qs(r[j])), qs(rhs[i])]),
        [phase === 1 ? "被約費用（第 1 段）" : "被約費用", ...reduced.map(qs), ""]], {hot});
    };
    const pivot = (row, col) => {
      if (out.pivots === maxPivots) return false;
      const divisor = t[row][col];
      t[row] = t[row].map(v => v.div(divisor)); rhs[row] = rhs[row].div(divisor); t[row][col] = ONE;
      for (let i = 0; i < t.length; ++i) if (i !== row) {
        const f = t[i][col];
        if (f.sign()) { for (let j = 0; j < columns; ++j) t[i][j] = t[i][j].sub(f.mul(t[row][j])); rhs[i] = rhs[i].sub(f.mul(rhs[row])); }
        t[i][col] = ZERO;
      }
      basis[row] = col; ++out.pivots;
      return true;
    };
    const optimize = (cost, allowed, phase, op) => {
      for (;;) {
        let entering = columns;
        for (let j = 0; j < allowed; ++j) if (!basis.includes(j)) {
          let reduced = cost[j];
          for (let i = 0; i < t.length; ++i) reduced = reduced.sub(cost[basis[i]].mul(t[i][j]));
          if (reduced.sign() > 0) { entering = j; break; }
        }
        if (entering === columns) return {status: "optimal", entering};
        let leaving = t.length, ratio = ZERO;
        for (let i = 0; i < t.length; ++i) {
          if (t[i][entering].sign() <= 0) continue;
          const next = rhs[i].div(t[i][entering]), cmp = next.cmp(ratio);
          if (leaving === t.length || cmp < 0 || (cmp === 0 && basis[i] < basis[leaving])) { leaving = i; ratio = next; }
        }
        if (leaving === t.length) return {status: "unbounded", entering};
        if (emit) emit(`第 ${phase} 段：${label(entering)} を入れ、${label(basis[leaving])} を出す`,
          `被約費用が正の列のうち番号が最小の ${label(entering)} を入れます（Bland の規則）。比 右辺/係数 が最小（同じなら基底の番号が小さい）の行 ${leaving} が出ます（比 ${qs(ratio)}）。`,
          {pivots: out.pivots + 1}, [tableau(`第 ${phase} 段の表（この手順の要の行）`, cost, [leaving], phase)], op);
        if (!pivot(leaving, entering)) return {status: "iteration_limit", entering};
      }
    };
    const dualOf = cost => range(m).map(j => { let y = ZERO; for (let i = 0; i < t.length; ++i) y = y.add(cost[basis[i]].mul(t[i][n + j])); return y; });
    const setPrimal = () => {
      out.primal = Array(n).fill(ZERO);
      for (let i = 0; i < t.length; ++i) if (basis[i] < n) out.primal[basis[i]] = rhs[i];
      out.value = range(n).reduce((s, j) => s.add(c[j].mul(out.primal[j])), ZERO);
      out.has_primal = true;
    };
    const cost = Array(columns).fill(ZERO);
    for (let j = n + m; j < columns; ++j) cost[j] = q(-1);
    if (emit) emit("初期の表", `スラック s を足して等式にします。右辺が負の行は −1 倍し、人工変数 a を基底にします。第 1 段は人工変数の和を 0 にする（−Σa を最大化する）問題です。${b.some(x => x.sign() < 0) ? "" : "右辺がすべて 0 以上なので、スラックだけで実行可能な基底があり、第 1 段は何もしません。"}`,
      {}, [tableau("初期の表", cost, [], 1)], 0);
    let r = optimize(cost, columns, 1, 0);
    if (r.status !== "optimal") { out.status = r.status === "unbounded" ? "numerical_failure" : r.status; return out; }
    const phaseValue = t.reduce((s, row, i) => s.add(cost[basis[i]].mul(rhs[i])), ZERO);
    if (phaseValue.sign() < 0) {
      out.status = "infeasible"; out.dual = dualOf(cost);
      if (emit) emit("実行不能", `第 1 段の最適値が ${qs(phaseValue)} < 0 なので、人工変数を 0 にできません。dual は Farkas の証拠（yᵀA ≥ 0 かつ yᵀb < 0 となる y ≥ 0 に対応）です。`, {status: "infeasible"},
        [tableau("第 1 段の最後の表", cost, [], 1)], 1);
      return out;
    }
    for (let i = 0; i < t.length;) {
      if (basis[i] < n + m) { ++i; continue; }
      rhs[i] = ZERO;
      let col = n + m;
      for (let j = 0; j < n + m; ++j) if (t[i][j].sign()) { col = j; break; }
      if (col === n + m) {
        if (emit) emit(`行 ${i} を消す`, `値 0 の人工変数 ${label(basis[i])} が基底に残り、その行は元の列がすべて 0（ほかの行の組み合わせ）なので消します。`, {}, [tableau("表", cost, [i], 1)], 1);
        t.splice(i, 1); rhs.splice(i, 1); basis.splice(i, 1);
      } else {
        if (emit) emit(`${label(basis[i])} を基底から出す`, `値 0 の人工変数が基底に残ったので、係数が 0 でない列 ${label(col)} と入れ替えます。`, {}, [tableau("表", cost, [i], 1)], 1);
        if (!pivot(i, col)) { out.status = "iteration_limit"; return out; }
        ++i;
      }
    }
    cost.fill(ZERO);
    for (let j = 0; j < n; ++j) cost[j] = c[j];
    if (emit) emit("第 2 段：元の目的 c·x にする", "実行可能な基底ができたので、人工変数の列を使わずに元の目的を最大化します。", {}, [tableau("第 2 段の表", cost, [], 2)], 2);
    r = optimize(cost, n + m, 2, 2);
    out.status = r.status;
    setPrimal();
    if (out.status === "optimal") out.dual = dualOf(cost);
    if (out.status === "unbounded") {
      out.ray = Array(n).fill(ZERO);
      if (r.entering < n) out.ray[r.entering] = ONE;
      for (let i = 0; i < t.length; ++i) if (basis[i] < n) out.ray[basis[i]] = t[i][r.entering].neg();
    }
    if (emit) emit(out.status === "optimal" ? "最適" : out.status === "unbounded" ? "非有界" : "ピボットの上限",
      out.status === "optimal" ? "被約費用に正のものがないので最適です。dual は各行の双対変数（bᵀy = 最適値）です。"
        : out.status === "unbounded" ? `${label(r.entering)} を入れると、どの行も出られない（係数がすべて 0 以下）ので、目的はいくらでも大きくなります。ray がその方向です。`
          : "max_pivots 回ピボットしたので止めました。", {status: out.status}, [tableau("最後の表", cost, [], 2)], 2);
    return out;
  }
  function readLP(input, maxRows, maxCols) {
    const a = rowsOf(input.A).map((r, i) => r.map((s, j) => limited(rat(s, `A の ${i} 行 ${j} 列`), `A の ${i} 行 ${j} 列`)));
    const b = tokens(input.b).map((s, i) => limited(rat(s, `b の ${i} 番目`), `b の ${i} 番目`));
    const c = tokens(input.c).map((s, j) => limited(rat(s, `c の ${j} 番目`), `c の ${j} 番目`));
    if (a.length > maxRows) fail(`制約は ${maxRows} 本までにしてください。`);
    if (c.length > maxCols) fail(`変数は ${maxCols} 個までにしてください。`);
    if (a.length !== b.length) thrown("invalid_argument", "A の行数と b の長さが違います（LP row count differs）");
    if (a.some(r => r.length !== c.length)) thrown("invalid_argument", "A の列数と c の長さが違います（LP column count differs）");
    return {a, b, c};
  }
  const pivotsOf = input => {
    const s = String(input.max_pivots === undefined ? "" : input.max_pivots).trim();
    return s === "" ? 100000 : small(s, 0, 100000, "max_pivots");
  };
  function linearProgram(input) {
    const {steps, emit} = recorder();
    const {a, b, c} = readLP(input, 5, 4);
    const free = String(input.variables || "nonnegative") === "free";
    const n = c.length;
    let rows = a, cost = c, names = null;
    if (free) {
      rows = a.map(r => [...r, ...r.map(x => x.neg())]);
      cost = [...c, ...c.map(x => x.neg())];
      names = [...range(n).map(j => `x${j}⁺`), ...range(n).map(j => `x${j}⁻`)];
    }
    emit("入力", `${a.length} 本の制約、${n} 個の変数。Ax ≤ b${free ? "（x は符号自由）" : "、x ≥ 0"} のもとで c·x を最大化します。` + (free ? "符号自由な変数は x = x⁺ − x⁻（x⁺, x⁻ ≥ 0）に分けて解きます（free_linear_program）。" : ""),
      {}, [table("制約", [...range(n).map(j => `x${j}`), "", "b"], a.map((r, i) => [...r.map(qs), "≤", qs(b[i])])), table("目的（最大化）", range(n).map(j => `x${j}`), [c.map(qs)])]);
    const out = simplex(rows, b, cost, pivotsOf(input), emit, names);
    if (free) for (const key of ["primal", "ray"]) if (out[key].length) out[key] = range(n).map(j => out[key][j].sub(out[key][n + j]));
    const result = {status: out.status};
    if (out.has_primal) { result.value = qs(out.value); result.primal = vec(out.primal); }
    if (out.dual.length) result.dual = vec(out.dual);
    if (out.ray.length) result.ray = vec(out.ray);
    result.pivots = String(out.pivots);
    emit("答え", `status = ${out.status}${out.has_primal ? `、値 ${qs(out.value)}、x = ${vec(out.primal)}` : ""}。ピボット ${out.pivots} 回。`, result,
      [vars("答え", Object.entries(result))], 3);
    return {steps, result, raw: [out.status, out.has_primal ? qraw(out.value) : "-", "|", ...out.primal.map(qraw), "|", ...out.dual.map(qraw), "|", ...out.ray.map(qraw), "|", out.pivots]};
  }

  // ---- low_dimensional_lp（1〜3 次元、記号の箱 [−M, M]^D の頂点を全部調べる）-------------------------------
  function solveSquare(matrix, rhs) {
    const d = matrix.length, a = matrix.map((r, i) => [...r, rhs[i]]);
    for (let col = 0, row = 0; col < d; ++col, ++row) {
      let p = row;
      while (p < d && !a[p][col].sign()) ++p;
      if (p === d) return null;
      [a[row], a[p]] = [a[p], a[row]];
      const inv = a[row][col];
      a[row] = a[row].map(x => x.div(inv));
      for (let i = 0; i < d; ++i) if (i !== row && a[i][col].sign()) { const f = a[i][col]; a[i] = a[i].map((x, j) => x.sub(f.mul(a[row][j]))); }
    }
    return a.map(r => r[d]);
  }
  function lowDimensional(input) {
    const {steps, emit} = recorder();
    const D = small(input.dimension, 1, 3, "次元 D");
    const a = rowsOf(input.A).map((r, i) => r.map((s, j) => limited(rat(s, `A の ${i} 行 ${j} 列`), `A の ${i} 行 ${j} 列`)));
    const b = tokens(input.b).map((s, i) => limited(rat(s, `b の ${i} 番目`), `b の ${i} 番目`));
    const c = tokens(input.c).map((s, j) => limited(rat(s, `c の ${j} 番目`), `c の ${j} 番目`));
    if (a.length > 6) fail("制約は 6 本までにしてください。");
    if (a.some(r => r.length !== D) || c.length !== D) fail(`A の各行と c は ${D} 個の数にしてください（C++ では std::array<BigRational, ${D}>）。`);
    if (a.length !== b.length) thrown("invalid_argument", "A の行数と b の長さが違います（low-dimensional LP row count differs）");
    const maxBasesText = String(input.max_bases === undefined ? "" : input.max_bases).trim();
    const maxBases = maxBasesText === "" ? 100000 : small(maxBasesText, 0, 100000, "max_bases");
    const rows = a.map(r => r.slice()), rhs = b.map(v => ({offset: v, slope: ZERO}));
    for (let j = 0; j < D; ++j) for (const s of [-1, 1]) { const row = Array(D).fill(ZERO); row[j] = q(s); rows.push(row); rhs.push({offset: ZERO, slope: ONE}); }
    const sign = v => (v.slope.sign() ? v.slope.sign() : v.offset.sign());
    const affine = (o, s) => (s.sign() ? (o.sign() ? `${qs(o)} ${s.sign() > 0 ? "+" : "−"} ${qs(s.abs())}M` : `${qs(s)}M`) : qs(o));
    const rowName = i => (i < a.length ? `制約 ${i}` : `箱 ${(i - a.length) % 2 ? "+" : "−"}x${((i - a.length) / 2) | 0} ≤ M`);
    let best = null, bases = 0, status = null, shown = 0;
    const indices = range(D);
    const plane = D === 2;
    const view2 = pts => { const xs = [0, ...pts.map(p => p[0])], ys = [0, ...pts.map(p => p[1])]; return [Math.min(...xs) - 1, Math.min(...ys) - 1, Math.max(...xs) + 1, Math.max(...ys) + 1]; };
    const finite2 = [];
    const picture = (title, point, extra = []) => {
      if (!plane) return null;
      const pts = [...finite2, ...(point ? [point] : [])];
      const view = view2(pts);
      const lines = a.map((r, i) => ({a: r[0].num(), b: r[1].num(), c: b[i].num(), label: `${i}`})).filter(l => l.a || l.b);
      return geo(title, view, {lines: lines.map(l => (l.b ? {x1: view[0], y1: (l.c - l.a * view[0]) / l.b, x2: view[2], y2: (l.c - l.a * view[2]) / l.b, label: `制約 ${l.label}`}
        : {x1: l.c / l.a, y1: view[1], x2: l.c / l.a, y2: view[3], label: `制約 ${l.label}`})),
        points: [...finite2.map(p => gp({x: p[0], y: p[1]}, "", "")), ...(point ? [gp({x: point[0], y: point[1]}, point[2] || "", "now")] : []), ...extra]});
    };
    emit("入力", `${D} 次元で Ax ≤ b のもと c·x を最大化します（変数は符号自由）。各変数に −M ≤ xⱼ ≤ M の箱を足し（M は「どんな数より大きい」記号）、制約 ${D} 本を等号にした頂点 u + Mv を全部調べます。比べるときは M の係数を先に見ます。`,
      {}, [table("制約", [...range(D).map(j => `x${j}`), "", "b"], a.map((r, i) => [...r.map(qs), "≤", qs(b[i])])), ...(plane ? [picture("制約の直線")] : [])]);
    for (let exhausted = false; !exhausted;) {
      if (bases === maxBases) { status = "iteration_limit"; break; }
      ++bases;
      const matrix = indices.map(i => rows[i]), u = solveSquare(matrix, indices.map(i => rhs[i].offset));
      let verdict = "連立方程式が一意に解けない（平行）", point = null, feasible = false, objective = null, better = false;
      if (u) {
        const v = solveSquare(matrix, indices.map(i => rhs[i].slope));
        feasible = true;
        let broken = -1;
        for (let i = 0; i < rows.length; ++i) {
          const residual = {offset: rhs[i].offset.neg(), slope: rhs[i].slope.neg()};
          for (let j = 0; j < D; ++j) { residual.offset = residual.offset.add(rows[i][j].mul(u[j])); residual.slope = residual.slope.add(rows[i][j].mul(v[j])); }
          if (sign(residual) > 0) { feasible = false; broken = i; break; }
        }
        const where = `(${range(D).map(j => affine(u[j], v[j])).join(", ")})`;
        if (!feasible) verdict = `点 ${where} は${rowName(broken)}を破る`;
        else {
          objective = {offset: range(D).reduce((s, j) => s.add(c[j].mul(u[j])), ZERO), slope: range(D).reduce((s, j) => s.add(c[j].mul(v[j])), ZERO)};
          better = !best || sign({offset: objective.offset.sub(best.objective.offset), slope: objective.slope.sub(best.objective.slope)}) > 0;
          if (better) best = {objective, u, v};
          verdict = `点 ${where} は実行可能、目的 ${affine(objective.offset, objective.slope)}${better ? "（今までで最大）" : ""}`;
          if (plane && !v.some(x => x.sign())) { point = [u[0].num(), u[1].num(), better ? "最良" : ""]; finite2.push(point.slice(0, 2)); }
        }
      }
      if (shown < 60 || better || (objective && objective.slope.sign() > 0)) {
        ++shown;
        const basisPanel = table("等号にする制約", ["行", ...range(D).map(j => `x${j}`), "右辺"], indices.map(i => [rowName(i), ...rows[i].map(qs), affine(rhs[i].offset, rhs[i].slope)]));
        emit(`基底 {${indices.map(rowName).join("、")}}`, `${verdict}。`, {bases}, plane ? [picture("調べた頂点（有限のものだけ）", point), basisPanel] : [basisPanel], bases);
      }
      if (feasible && objective.slope.sign() > 0) { status = "unbounded"; break; }
      let i = D;
      while (i && indices[i - 1] === rows.length - D + i - 1) --i;
      if (!i) exhausted = true;
      else { ++indices[i - 1]; for (let j = i; j < D; ++j) indices[j] = indices[j - 1] + 1; }
    }
    if (status === null) status = best ? "optimal" : "infeasible";
    const result = {status, bases: String(bases)};
    let primal = [], value = ZERO, ray = [];
    if (best) {
      let scale = ONE;
      for (let i = 0; i < a.length; ++i) {
        let offset = b[i].neg(), slope = ZERO;
        for (let j = 0; j < D; ++j) { offset = offset.add(a[i][j].mul(best.u[j])); slope = slope.add(a[i][j].mul(best.v[j])); }
        if (slope.sign() < 0) { const need = offset.div(slope.neg()); if (need.cmp(scale) > 0) scale = need; }
      }
      primal = range(D).map(j => best.u[j].add(scale.mul(best.v[j])));
      value = range(D).reduce((s, j) => s.add(c[j].mul(primal[j])), ZERO);
      if (status === "unbounded") ray = best.v.slice();
      result.value = qs(value); result.primal = vec(primal);
      if (ray.length) result.ray = vec(ray);
    }
    emit("答え", status === "optimal" ? `最大値 ${qs(value)}、x = ${vec(primal)}。調べた基底は ${bases} 個${bases > shown ? `（図は ${shown} 個）` : ""}です。`
      : status === "unbounded" ? `M の係数が正の頂点があるので非有界です（ray = ${vec(ray)}、primal は実行可能な点の 1 つ）。`
        : status === "infeasible" ? "実行可能な頂点がないので実行不能です。" : `max_bases（${maxBases}）個で止めました。`, result,
      [vars("答え", Object.entries(result)), ...(plane && best ? [picture("答え", best.v.some(x => x.sign()) ? null : [primal[0].num(), primal[1].num(), "答え"])] : [])]);
    return {steps, result, raw: [status, best ? qraw(value) : "-", "|", ...primal.map(qraw), "|", ...ray.map(qraw), "|", bases]};
  }

  // ---- integer_program（bounded_integer_program：LP 緩和の分枝限定）--------------------------------------
  const floorQ = x => { const f = x.n / x.d; return x.n < 0n && f * x.d !== x.n ? f - 1n : f; };
  function integerProgram(input) {
    const {steps, emit} = recorder();
    const {a, b, c} = readLP(input, 4, 3);
    const n = c.length;
    const bound = (key, name) => tokens(input[key]).map((s, j) => { const x = small(s, -1000, 1000, `${name}の ${j} 番目`); return BigInt(x); });
    const lower = bound("lower", "下限"), upper = bound("upper", "上限");
    if (lower.length !== n || upper.length !== n) thrown("invalid_argument", "上下限の個数が変数の数と違います（integer bounds dimension differs）");
    const maxNodesText = String(input.max_nodes === undefined ? "" : input.max_nodes).trim();
    const maxNodes = maxNodesText === "" ? 10000 : small(maxNodesText, 0, 10000, "max_nodes");
    const maxPivots = pivotsOf(input);
    const out = {status: "infeasible", has_solution: false, value: ZERO, solution: [], upper_bound: null, nodes: 0};
    const log = [];
    const logPanel = hot => table("節点", ["番号", "範囲", "LP 緩和", "扱い"], log.map(r => [r.id, r.box, r.lp, r.what]), {hot});
    const box = (lo, hi) => range(n).map(j => `${lo[j]}≤x${j}≤${hi[j]}`).join(" ");
    emit("入力", `Ax ≤ b、${box(lower, upper)}、x は整数、のもとで c·x を最大化します。LP 緩和の最適値を上界にして、分数の変数で ≤ ⌊v⌋ と ≥ ⌊v⌋ + 1 に分けます（深さ優先、≤ の側を先に）。`, {},
      [table("制約", [...range(n).map(j => `x${j}`), "", "b"], a.map((r, i) => [...r.map(qs), "≤", qs(b[i])]))]);
    const finish = () => {
      const result = {status: out.status, nodes: String(out.nodes)};
      if (out.has_solution) { result.value = qs(out.value); result.solution = `(${out.solution.join(", ")})`; }
      if (out.upper_bound) result.upper_bound = qs(out.upper_bound);
      emit("答え", out.status === "optimal" ? `最大値 ${qs(out.value)}、x = (${out.solution.join(", ")})。調べた節点は ${out.nodes} 個です。`
        : out.status === "infeasible" ? "整数の実行可能解がありません。" : `${out.status === "node_limit" ? "max_nodes" : "LP のピボットの上限"}で止めました。${out.upper_bound ? `上界 ${qs(out.upper_bound)}（残りの節点の上界と暫定解の最大）。` : "根の上界が分からないので upper_bound はありません。"}`,
        result, [logPanel([]), vars("答え", Object.entries(result))]);
      return {steps, result, raw: [out.status, out.has_solution ? qraw(out.value) : "-", "|", ...out.solution.map(String), "|", out.upper_bound ? qraw(out.upper_bound) : "-", "|", out.nodes]};
    };
    for (let j = 0; j < n; ++j) if (lower[j] > upper[j]) {
      emit("下限 > 上限", `x${j} の下限 ${lower[j]} が上限 ${upper[j]} より大きいので、すぐに infeasible を返します。`, {}, []);
      return finish();
    }
    const stack = [{lo: lower.slice(), hi: upper.slice(), bound: null}];
    while (stack.length) {
      const top = stack[stack.length - 1];
      if (out.has_solution && top.bound && top.bound.cmp(out.value) <= 0) {
        stack.pop();
        log.push({id: "—", box: box(top.lo, top.hi), lp: `親の上界 ${qs(top.bound)}`, what: "取り出す前に枝刈り（暫定解以下）"});
        emit("枝刈り（取り出す前）", `親の上界 ${qs(top.bound)} が暫定解 ${qs(out.value)} 以下なので、LP を解かずに捨てます。`, {}, [logPanel([log.length - 1])], out.nodes);
        continue;
      }
      if (out.nodes === maxNodes) { out.status = "node_limit"; break; }
      const nd = stack.pop();
      const id = ++out.nodes;
      const rows = a.map(r => r.slice()), rhs = b.slice();
      let constant = ZERO;
      for (let j = 0; j < n; ++j) constant = constant.add(c[j].mul(q(nd.lo[j])));
      for (let i = 0; i < a.length; ++i) for (let j = 0; j < n; ++j) rhs[i] = rhs[i].sub(a[i][j].mul(q(nd.lo[j])));
      for (let j = 0; j < n; ++j) { const row = Array(n).fill(ZERO); row[j] = ONE; rows.push(row); rhs.push(q(nd.hi[j] - nd.lo[j])); }
      const lp = simplex(rows, rhs, c, maxPivots, null);
      const entry = {id, box: box(nd.lo, nd.hi), lp: "", what: ""};
      log.push(entry);
      if (lp.status === "iteration_limit") {
        stack.push(nd); out.status = "lp_limit";
        entry.lp = "ピボットの上限"; entry.what = "止める";
        emit(`節点 ${id}：LP がピボットの上限`, "LP 緩和が max_pivots で止まったので、この節点を戻して終わります。", {}, [logPanel([log.length - 1])], id);
        break;
      }
      if (lp.status === "infeasible") {
        entry.lp = "実行不能"; entry.what = "捨てる";
        emit(`節点 ${id}：LP 緩和が実行不能`, "この範囲には実数解もないので捨てます。", {}, [logPanel([log.length - 1])], id);
        continue;
      }
      if (lp.status !== "optimal") thrown("logic_error", "上下限のある LP 緩和が解けません");
      const value = constant.add(lp.value), x = range(n).map(j => q(nd.lo[j]).add(lp.primal[j]));
      entry.lp = `${qs(value)}、x = ${vec(x)}`;
      if (out.has_solution && value.cmp(out.value) <= 0) {
        entry.what = "上界が暫定解以下で枝刈り";
        emit(`節点 ${id}：上界 ${qs(value)} で枝刈り`, `LP 緩和の値 ${qs(value)} が暫定解 ${qs(out.value)} 以下です。`, {}, [logPanel([log.length - 1])], id);
        continue;
      }
      const branch = x.findIndex(v => v.d !== 1n);
      if (branch < 0) {
        out.has_solution = true; out.value = value; out.solution = x.map(v => v.n);
        entry.what = "整数解（暫定解を更新）";
        emit(`節点 ${id}：整数解 ${qs(value)}`, `LP 緩和の解 ${vec(x)} がすべて整数なので、暫定解にします。`, {incumbent: qs(value)}, [logPanel([log.length - 1])], id);
        continue;
      }
      const split = floorQ(x[branch]);
      const right = {lo: nd.lo.slice(), hi: nd.hi.slice(), bound: value}, left = {lo: nd.lo.slice(), hi: nd.hi.slice(), bound: value};
      right.lo[branch] = split + 1n; left.hi[branch] = split;
      if (right.lo[branch] <= right.hi[branch]) stack.push(right);
      if (left.lo[branch] <= left.hi[branch]) stack.push(left);
      entry.what = `x${branch} = ${qs(x[branch])} で分ける（≤ ${split} / ≥ ${split + 1n}）`;
      emit(`節点 ${id}：x${branch} で分ける`, `LP 緩和の値 ${qs(value)}、x${branch} = ${qs(x[branch])} が分数なので、x${branch} ≤ ${split} と x${branch} ≥ ${split + 1n} の 2 つに分けます。`, {}, [logPanel([log.length - 1])], id);
    }
    if (!stack.length) {
      out.status = out.has_solution ? "optimal" : "infeasible";
      if (out.has_solution) out.upper_bound = out.value;
    } else {
      let known = true, ub = out.has_solution ? out.value : null;
      for (const s of stack) { if (!s.bound) { known = false; break; } if (!ub || s.bound.cmp(ub) > 0) ub = s.bound; }
      if (known) out.upper_bound = ub;
    }
    return finish();
  }

  // ---- fractional_programming（Dinkelbach・比の二分探索。long double の代わりに double）----------------
  function almostEqual(a, b, abs = 1e-12, rel = 1e-12) {
    if (a === b) return true;
    if (!Number.isFinite(a) || !Number.isFinite(b)) return false;
    const scale = Math.max(Math.abs(a), Math.abs(b));
    if (scale === 0) return true;
    const diff = Math.abs(a - b);
    if (Number.isFinite(diff)) return diff <= abs || diff / scale <= rel + abs / scale;
    return Math.abs(a / scale - b / scale) <= rel + abs / scale;
  }
  const midpoint = (a, b) => ((a < 0 || Object.is(a, -0)) === (b < 0 || Object.is(b, -0)) ? a + (b - a) / 2 : (a + b) / 2);
  const fma = (x, y, z) => x * y + z; // 図の入力（2 の冪の分母、小さい整数）では積が丸められないので fma と同じ値
  function fractional(input) {
    const {steps, emit} = recorder();
    const num = (s, name) => { const x = Number(String(s).trim()); if (String(s).trim() === "" || !Number.isFinite(x)) fail(`${name}は有限の数にしてください。`); return x; };
    const points = rowsOf(input.points).map((r, k) => {
      if (r.length !== 2) fail(`${k + 1} 行目は「分子 分母」の 2 個の数にしてください。`);
      return {numerator: num(r[0], `${k + 1} 行目の分子`), denominator: num(r[1], `${k + 1} 行目の分母`)};
    });
    if (points.length > 8) fail("点は 8 個までにしてください。");
    const method = String(input.method || "dinkelbach");
    if (!["dinkelbach", "bisection"].includes(method)) fail("方法は dinkelbach か bisection にしてください。");
    const dmin = num(input.denominator_lower_bound, "分母の下限");
    const maxIterations = small(input.max_iterations, 0, 200, "反復の上限");
    if (!(dmin > 0)) thrown("invalid_argument", "分母の下限が正ではありません（positive denominator lower bound required）");
    const out = {status: "iteration_limit", has_solution: false, point: null, ratio: 0, lower: -Infinity, upper: Infinity, evaluations: 0};
    const oracle = lambda => {
      ++out.evaluations;
      if (!points.length) return null;
      let best = points[0], index = 0;
      points.forEach((p, i) => { if (p.numerator - lambda * p.denominator > best.numerator - lambda * best.denominator) { best = p; index = i; } });
      return {...best, index};
    };
    class Stop extends Error {}
    const checked = x => { if (!Number.isFinite(x)) throw new Stop(); return x; };
    const check = (p, lambda) => {
      if (!Number.isFinite(p.numerator) || !Number.isFinite(p.denominator)) throw new Stop();
      if (p.denominator < dmin) thrown("invalid_argument", `点 ${p.index} の分母 ${p.denominator} が下限 ${dmin} より小さい（oracle violated denominator lower bound）`);
      return checked(fma(-lambda, p.denominator, p.numerator));
    };
    const incumbent = p => {
      const ratio = checked(p.numerator / p.denominator);
      if (!out.has_solution || ratio > out.ratio) { out.has_solution = true; out.point = p; out.ratio = ratio; out.lower = Math.max(out.lower, ratio); }
    };
    const fmt = x => (Number.isFinite(x) ? String(Number(x.toPrecision(15))) : x > 0 ? "∞" : "−∞");
    const pointTable = (lambda, hot) => table(`点（λ = ${fmt(lambda)} での 分子 − λ·分母）`, ["点", "分子", "分母", "比", "分子 − λ·分母"],
      points.map((p, i) => [i, fmt(p.numerator), fmt(p.denominator), fmt(p.numerator / p.denominator), fmt(p.numerator - lambda * p.denominator)]), {hot});
    const bounds = () => ({ratio: fmt(out.ratio), lower: fmt(out.lower), upper: fmt(out.upper), evaluations: out.evaluations});
    emit("入力", `比 分子/分母 を最大にする点を探します。オラクル(λ) は 分子 − λ·分母 を最大にする点（同じ値なら番号の小さい点）を返します。分母はどれも ${fmt(dmin)} 以上と約束します。`, {}, [pointTable(0, [])]);
    const finish = () => {
      const result = {status: out.status, ratio: fmt(out.ratio), lower: fmt(out.lower), upper: fmt(out.upper), evaluations: String(out.evaluations)};
      if (out.point) result.point = String(out.point.index);
      emit("答え", `status = ${out.status}、比 ${fmt(out.ratio)}（点 ${out.point ? out.point.index : "なし"}）、区間 [${fmt(out.lower)}, ${fmt(out.upper)}]、オラクル ${out.evaluations} 回。`, result, [vars("答え", Object.entries(result))]);
      return {steps, result, raw: [out.status, out.has_solution ? out.ratio : "-", out.lower, out.upper, out.evaluations]};
    };
    try {
      if (method === "dinkelbach") {
        const start = num(input.start, "開始の λ");
        let lambda = start;
        for (let i = 0; i < maxIterations; ++i) {
          const p = oracle(lambda);
          if (!p) { out.status = "infeasible"; emit("点がない", "オラクルが nullopt を返しました（実行可能な点がない）。", {}, [pointTable(lambda, [])], 0); return finish(); }
          const residual = check(p, lambda);
          incumbent(p);
          const bound = residual <= 0 ? lambda : lambda + residual / dmin;
          out.upper = Math.min(out.upper, bound);
          emit(`λ = ${fmt(lambda)}：点 ${p.index}（残差 ${fmt(residual)}）`, `残差 = 分子 − λ·分母 の最大。${residual <= 0 ? "0 以下なので、どの点の比も λ 以下（上界 λ）" : `正なので、比は高々 λ + 残差/分母の下限 = ${fmt(bound)}`}。`,
            bounds(), [pointTable(lambda, [p.index])], i);
          if (out.upper < out.lower) { out.status = "stagnation"; return finish(); }
          if (residual === 0 || almostEqual(out.lower, out.upper)) { out.status = "converged"; return finish(); }
          const next = p.numerator / p.denominator;
          if (next === lambda) { out.status = "stagnation"; return finish(); }
          lambda = next;
        }
        return finish();
      }
      const lowerStart = num(input.lower, "比の下限"), upperStart = num(input.upper, "比の上限");
      if (lowerStart > upperStart) thrown("invalid_argument", "比の下限が上限より大きい（reversed ratio bounds）");
      out.lower = lowerStart; out.upper = upperStart;
      for (let endpoint = 0; endpoint < 2; ++endpoint) {
        const lambda = endpoint ? upperStart : lowerStart, p = oracle(lambda);
        if (!p) { out.status = "infeasible"; return finish(); }
        const residual = check(p, lambda);
        incumbent(p);
        emit(`端 λ = ${fmt(lambda)}：残差 ${fmt(residual)}`, endpoint ? "上の端では残差が 0 以下（比 ≤ 上限）であるはずです。" : "下の端では残差が 0 以上（比 ≥ 下限）であるはずです。", bounds(), [pointTable(lambda, [p.index])], endpoint);
        if (residual === 0) { out.lower = out.upper = out.ratio; out.status = "converged"; return finish(); }
        if ((!endpoint && residual < 0) || (endpoint && residual > 0)) { out.status = "invalid_bracket"; return finish(); }
      }
      for (let i = 0; ; ++i) {
        if (out.upper < out.lower) { out.status = "stagnation"; return finish(); }
        if (almostEqual(out.lower, out.upper)) { out.status = "converged"; return finish(); }
        if (i === maxIterations) return finish();
        const mid = midpoint(out.lower, out.upper);
        if (mid === out.lower || mid === out.upper) { out.status = "stagnation"; return finish(); }
        const p = oracle(mid);
        if (!p) { out.status = "infeasible"; return finish(); }
        const residual = check(p, mid);
        incumbent(p);
        if (residual >= 0) out.lower = Math.max(out.lower, mid); else out.upper = mid;
        if (i < 60) emit(`中点 λ = ${fmt(mid)}：残差 ${fmt(residual)}`, residual >= 0 ? "残差 ≥ 0 なので、比 ≥ λ の点があります（下限を上げる）。" : "残差 < 0 なので、どの点の比も λ 未満です（上限を下げる）。", bounds(), [pointTable(mid, [p.index])], i + 2);
        if (residual === 0) { out.lower = out.upper = out.ratio; out.status = "converged"; return finish(); }
      }
    } catch (e) {
      if (!(e instanceof Stop)) throw e;
      out.status = "non_finite";
      return finish();
    }
  }

  // ---- 集合関数 F(S) = Σ_{e∈S} w_e + Σ_{辺 u–v} c·[u, v の片方だけが S] + |∪_{e∈S} cover_e| -----------------
  function setFunction(input, n) {
    const modular = tokens(input.modular).map((s, i) => limited(rat(s, `モジュラ項の ${i} 番目`), `モジュラ項の ${i} 番目`));
    if (modular.length && modular.length !== n) fail(`モジュラ項は ${n} 個（要素の数）にしてください。`);
    const edges = rowsOf(input.edges).map((r, k) => {
      if (r.length !== 3) fail(`${k + 1} 本目の辺は「u v 重み」の 3 個にしてください。`);
      return [small(r[0], 0, n - 1, `${k + 1} 本目の辺の u`), small(r[1], 0, n - 1, `${k + 1} 本目の辺の v`), limited(rat(r[2], `${k + 1} 本目の辺の重み`), `${k + 1} 本目の辺の重み`)];
    });
    const coverRows = Array.isArray(input.cover) ? input.cover.map(r => (Array.isArray(r) ? r.join(" ") : String(r))) : String(input.cover || "").split("\n");
    const cover = coverRows.map(s => s.trim()).filter((s, i, all) => s !== "" || all.slice(i).some(x => x.trim() !== "")).map((s, k) => (s === "-" || s === "" ? [] : tokens(s).map(x => small(x, 0, 30, `${k} 番目の要素が覆う点`))));
    if (cover.length && cover.length !== n) fail(`覆う点の行は ${n} 行（要素の数）にしてください（何も覆わない要素は「-」）。`);
    if (edges.length > 12) fail("辺は 12 本までにしてください。");
    const parts = [...(modular.length ? ["Σ w"] : []), ...(edges.length ? ["カット"] : []), ...(cover.length ? ["被覆"] : [])];
    const F = s => {
      const inside = Array(n).fill(false);
      for (const e of s) inside[e] = true;
      let value = ZERO;
      if (modular.length) for (const e of s) value = value.add(modular[e]);
      for (const [u, v, w] of edges) if (inside[u] !== inside[v]) value = value.add(w);
      if (cover.length) { const seen = new Set(); for (const e of s) for (const x of cover[e]) seen.add(x); value = value.add(q(seen.size)); }
      return value;
    };
    F.text = parts.length ? `F(S) = ${parts.join(" + ")}` : "F(S) = 0";
    return F;
  }
  function greedyBase(weights, F, maximize) {
    const order = range(weights.length).sort((a, b) => { const cmp = weights[a].cmp(weights[b]); return cmp ? (maximize ? -cmp : cmp) : a - b; });
    const prefix = [], base = Array(weights.length).fill(ZERO), chain = [F(prefix)];
    let value = ZERO, calls = 1;
    for (const e of order) {
      prefix.push(e);
      const next = F(prefix); ++calls;
      base[e] = next.sub(chain[chain.length - 1]);
      chain.push(next);
      value = value.add(weights[e].mul(base[e]));
    }
    return {base, order, chain, offset: chain[0], value, calls};
  }
  function basePolyhedron(input) {
    const {steps, emit} = recorder();
    const weights = tokens(input.weights).map((s, i) => limited(rat(s, `重みの ${i} 番目`), `重みの ${i} 番目`));
    if (weights.length > 8) fail("要素は 8 個までにしてください。");
    const n = weights.length, F = setFunction(input, n);
    const maximize = String(input.objective || "maximize") === "maximize";
    const g = greedyBase(weights, F, maximize);
    const panel = upto => table(`${maximize ? "重みの大きい順" : "重みの小さい順"}の接頭辞`, ["順", "要素", "重み", "F(接頭辞)", "基 b_e = 増分"],
      [["0", "—", "", qs(g.chain[0]), ""], ...g.order.slice(0, upto).map((e, k) => [k + 1, e, qs(weights[e]), qs(g.chain[k + 1]), qs(g.base[e])])], {hot: upto ? [upto] : []});
    emit("入力", `${F.text}（劣モジュラ）。基多面体 B(F − F(∅)) の上で、重み w と基 b の内積を${maximize ? "最大" : "最小"}にします。重みの${maximize ? "大きい" : "小さい"}順に要素を足し、F の増分を各要素の座標にする（Edmonds の貪欲法）と最適です。`,
      {}, [panel(0)]);
    g.order.forEach((e, k) => emit(`要素 ${e} を足す`, `F(接頭辞) = ${qs(g.chain[k + 1])}。増分 ${qs(g.base[e])} を b_${e} にします。`, {value: qs(g.order.slice(0, k + 1).reduce((s, x) => s.add(weights[x].mul(g.base[x])), ZERO))}, [panel(k + 1)], k));
    const lovasz = g.offset.add(g.value);
    const result = {value: qs(g.value), base: vec(g.base), order: g.order.join(" "), offset: qs(g.offset), lovasz: qs(lovasz), oracle_calls: String(g.calls)};
    emit("答え", `w·b の${maximize ? "最大" : "最小"}値 ${qs(g.value)}、b = ${vec(g.base)}。${maximize ? `w を点 x と見ると、F(∅) + w·b = ${qs(lovasz)} が Lovász 拡張 f̂(x)（lovasz_extension）です。` : ""}`, result, [panel(n), vars("答え", Object.entries(result))]);
    return {steps, result, raw: [qraw(g.value), qraw(g.offset), "|", ...g.base.map(qraw), "|", ...g.order, "|", ...g.chain.map(qraw), "|", g.calls]};
  }
  function submodular(input) {
    const method = String(input.method || "minimize");
    if (method === "greedy") return submodularGreedy(input);
    if (method !== "minimize") fail("方法は minimize か greedy にしてください。");
    const {steps, emit} = recorder();
    const n = small(input.n, -1, 6, "要素数 n");
    if (n < 0) thrown("invalid_argument", "要素数が負です（negative submodular ground size）");
    const F = setFunction(input, n);
    const maxIterations = small(input.max_iterations, 0, 1000, "反復の上限");
    const maxPivots = pivotsOf(input);
    const first = greedyBase(Array(n).fill(ZERO), F, true);
    let calls = first.calls, value = first.offset, selected = [], iterations = 0, status = "iteration_limit";
    const incumbent = g => g.chain.forEach((v, i) => { if (v.cmp(value) < 0) { value = v; selected = g.order.slice(0, i).sort((a, b) => a - b); } });
    incumbent(first);
    let shift = ZERO;
    for (const x of first.base) if (x.sign() < 0) shift = shift.add(x);
    let lower = first.offset.add(shift);
    const cuts = [first.base];
    const cutPanel = hot => table("集めた切除平面（基 b：θ ≥ b·x）", ["番号", ...range(n).map(j => `b${j}`)], cuts.map((b, k) => [k, ...b.map(qs)]), {hot});
    const state = () => ({value: qs(value), lower_bound: qs(lower), selected: `{${selected.join(", ")}}`});
    emit("入力", `${F.text} を最小にする集合を探します。min F は Lovász 拡張 f̂ の [0, 1]^n での最小と同じなので、f̂ − F(∅) を基 b·x（切除平面）の最大で下から近似し、LP で θ を最小化します。`, state(), [cutPanel([])]);
    emit("最初の基（重み 0 の貪欲）", `番号順の接頭辞 ${first.chain.map(qs).join(", ")} から暫定解 ${qs(value)} を、b の負の成分の和 ${qs(shift)} から下界 F(∅) + ${qs(shift)} = ${qs(lower)} を得ます。`, state(), [cutPanel([0])], 0);
    const finish = () => {
      const result = {status, value: qs(value), lower_bound: qs(lower), selected: `{${selected.join(", ")}}`, iterations: String(iterations), cuts: String(cuts.length), oracle_calls: String(calls)};
      emit("答え", status === "optimal" ? `最小値 ${qs(value)}（集合 {${selected.join(", ")}}）。下界と一致したので最適です。` : `${status === "lp_limit" ? "LP のピボットの上限" : "反復の上限"}で止めました。暫定解 ${qs(value)}、下界 ${qs(lower)}。`,
        result, [vars("答え", Object.entries(result))]);
      return {steps, result, raw: [status, qraw(value), qraw(lower), "|", ...selected, "|", iterations, cuts.length, calls]};
    };
    for (;;) {
      if (value.eq(lower)) { status = "optimal"; return finish(); }
      if (iterations === maxIterations) return finish();
      const a = [], b = [];
      for (let i = 0; i < n; ++i) { const row = Array(n + 1).fill(ZERO); row[i] = ONE; a.push(row); b.push(ONE); }
      for (const cut of cuts) { a.push([...cut, q(-1)]); b.push(shift); }
      const cost = Array(n + 1).fill(ZERO); cost[n] = q(-1);
      const lp = simplex(a, b, cost, maxPivots, null);
      ++iterations;
      if (lp.status === "iteration_limit") { status = "lp_limit"; return finish(); }
      if (lp.status !== "optimal") thrown("logic_error", "切除平面の LP が解けません（invalid submodular epigraph LP）");
      const theta = shift.add(lp.primal[n]);
      lower = first.offset.add(theta);
      const x = lp.primal.slice(0, n);
      const g = greedyBase(x, F, true);
      calls += g.calls;
      incumbent(g);
      emit(`反復 ${iterations}：LP の最適 x = ${vec(x)}、θ = ${qs(theta)}`, `下界は F(∅) + θ = ${qs(lower)}。x の大きい順の接頭辞（${g.order.join(", ")}）で F を調べ、f̂(x) − F(∅) = ${qs(g.value)} と新しい基を得ます。`, state(), [cutPanel([])], iterations);
      if (lower.cmp(value) > 0 || g.value.cmp(theta) < 0) thrown("invalid_argument", "オラクルが劣モジュラではありません（oracle is inconsistent or not submodular）");
      if (value.eq(lower)) { status = "optimal"; return finish(); }
      if (g.value.eq(theta)) thrown("invalid_argument", "オラクルが劣モジュラではありません（oracle is inconsistent or not submodular）");
      cuts.push(g.base);
      emit(`反復 ${iterations}：切除平面を足す`, `f̂(x) − F(∅) = ${qs(g.value)} > θ なので、今の近似は x で低すぎます。基 ${vec(g.base)} を切除平面に加えます。`, state(), [cutPanel([cuts.length - 1])], iterations);
    }
  }
  function submodularGreedy(input) {
    const {steps, emit} = recorder();
    const n = small(input.n, -1, 8, "要素数 n"), k0 = small(input.k, -1, 8, "個数 k");
    if (n < 0 || k0 < 0) thrown("invalid_argument", "要素数か個数が負です（negative cardinality）");
    const F = setFunction(input, n), k = Math.min(k0, n);
    let calls = 1, value = F([]);
    if (value.sign()) thrown("invalid_argument", "F(∅) が 0 ではありません（greedy maximum needs F(empty)=0）");
    const selected = [], used = Array(n).fill(false);
    emit("入力", `${F.text}（単調な劣モジュラ、F(∅) = 0 と約束）。増分が最大の要素を ${k} 回選びます（同じなら番号の小さい方）。最適の 1 − (1 − 1/k)^k 倍以上が保証されます。`, {},
      [table("要素ごとの F({e})", ["要素", "F({e})"], range(n).map(e => [e, qs(F([e]))]))]);
    for (let step = 0; step < k; ++step) {
      let best = -1, bestValue = value;
      const rows = [];
      for (let e = 0; e < n; ++e) if (!used[e]) {
        const score = F([...selected, e]); ++calls;
        rows.push([e, qs(score), qs(score.sub(value))]);
        if (best < 0 || score.cmp(bestValue) > 0) { best = e; bestValue = score; }
      }
      if (bestValue.cmp(value) < 0) thrown("invalid_argument", "F が単調ではありません（nonmonotone submodular oracle）");
      value = bestValue; selected.push(best); used[best] = true;
      emit(`${step + 1} 個目：要素 ${best}`, `増分が最大の要素 ${best} を選びます。F = ${qs(value)}。`, {value: qs(value)},
        [table("候補", ["要素", "F(S + e)", "増分"], rows, {hot: [rows.findIndex(r => r[0] === best)]})], step);
    }
    const sorted = selected.slice().sort((a, b) => a - b);
    const result = {value: qs(value), selected: `{${sorted.join(", ")}}`, oracle_calls: String(calls)};
    emit("答え", `F = ${qs(value)}、選んだ要素 {${sorted.join(", ")}}。`, result, [vars("答え", Object.entries(result))]);
    return {steps, result, raw: [qraw(value), "|", ...sorted, "|", calls]};
  }

  const MODELS = {linear_program: linearProgram, low_dimensional_lp: lowDimensional, integer_program: integerProgram, fractional_programming: fractional,
    base_polyhedron: basePolyhedron, submodular_optimization: submodular};
  const api = {MODES: Object.keys(MODELS), run(id, input) {
    if (!MODELS[id]) fail(`未知の図解 ${id} です。`);
    return MODELS[id](input || {});
  }, rat, simplex};
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.COLinear = api;
})(typeof window !== "undefined" ? window : globalThis);
