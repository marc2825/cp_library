/* 基本ユーティリティ：探索の 8 件。尺取り法・最大部分配列和・半分全列挙・単峰関数の探索（Fibonacci 探索・黄金分割探索）・
 * 分数の二分探索・Stern–Brocot 木・非単調関数の分枝限定法・部分永続配列と版の二分探索。
 * C++ は関数（ラムダ）を受け取るので、図では例と同じ形の関数をいくつかの型から選ぶ。比較・打ち切り・同点の選び方は C++ と同じ。
 * 黄金分割探索と Fibonacci 探索の値は long double（LongDouble）で計算し、C++ とビット単位で一致させる。
 *   BUSearch.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.BUCommon;
  const LD = node ? require("../numerical_analysis/long_double.js") : root.LongDouble;
  const {H, int, ints, pairs, text, raise, attempt, outcome, guard, PriorityQueue} = C;
  const {fail, recorder, table, vars, strip, range, gcd} = H;
  const U64 = (1n << 64n) - 1n, I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  const s = x => String(x);
  const min = (a, b) => (a < b ? a : b), max = (a, b) => (a < b ? b : a);

  // 擬似コード：C++ の処理の順に合わせる。手順の line はこの配列の 1 始まりの行番号（直前に emit した手順に付ける）
  const CODE = {
    two_pointers: ["r ← 0", "for l ← 0 to n − 1:", "  while r < n and can_add(r):", "    add(r); r++", "  right[l] ← r", "  if l < r: remove(l)", "  else: r++", "return right"],
    maximum_subarray: ["best ← allow_empty ? 空 : なし", "sum ← 0; left ← 0", "for i ← 0 to n − 1:", "  if sum < 0:", "    sum ← 0; left ← i", "  sum ← sum + a[i]", "  if sum が best より大きい:", "    best ← (sum, left, i + 1)", "return best"],
  };
  const mark = (steps, line) => { steps[steps.length - 1].line = line; };

  // ================================ two_pointers ================================
  const CONDITIONS = {sum: "区間の和 ≤ K（a は 0 以上）", distinct: "区間の値がすべて異なる", range: "区間の最大 − 最小 ≤ K"};
  function twoPointers(inp) {
    const cond = inp.condition;
    if (!CONDITIONS[cond]) fail("区間の条件を選んでください。");
    const a = ints(inp, "a", {min: 0, max: 20, lo: -(10n ** 12n), hi: 10n ** 12n, name: "a"}), K = int(inp, "K", -(10n ** 13n), 10n ** 13n, "K");
    if (cond === "sum" && a.some(x => x < 0n)) fail("和の条件では、部分区間でも条件が成り立つように a を 0 以上にしてください。");
    const n = a.length, right = [];
    let sum = 0n;
    const cnt = new Map(), win = [];
    const canAdd = r => {
      if (cond === "sum") return sum + a[r] <= K;
      if (cond === "distinct") return !cnt.get(s(a[r]));
      const all = [...win, a[r]];
      return all.reduce(max) - all.reduce(min) <= K;
    };
    const add = r => { sum += a[r]; cnt.set(s(a[r]), (cnt.get(s(a[r])) || 0) + 1); win.push(a[r]); };
    const remove = l => { sum -= a[l]; cnt.set(s(a[l]), cnt.get(s(a[l])) - 1); win.splice(win.indexOf(a[l]), 1); };
    const {steps, emit} = recorder();
    const panels = (l, r) => [strip("a（今の窓 [l, r) を強調）", a.map(s), {hot: range(l, r), empty: "空の列"}), strip("right[l]（l から始まる有効な区間は [l, r)、l < r ≤ right[l]）", right.map(s), {hot: right.length ? [right.length - 1] : []})];
    const stateText = () => (cond === "sum" ? `和 ${sum}` : cond === "distinct" ? `値 {${win.join(", ")}}` : win.length ? `最大 ${win.reduce(max)}・最小 ${win.reduce(min)}` : "空");
    emit("入力", `条件「${CONDITIONS[cond]}」${cond === "distinct" ? "" : `（K = ${K}）`}。部分区間をとっても条件が保たれる（空の区間は有効）ので、左端 l を 1 つ進めても右端 r は戻りません。C++ には can_add(r)（r を足しても有効か見るだけ）・add(r)・remove(l) の 3 つを渡します。`,
      {}, panels(0, 0));
    mark(steps, 1);
    let r = 0;
    for (let l = 0; l < n; ++l) {
      const added = [];
      while (r < n && canAdd(r)) { add(r); added.push(r); ++r; }
      right.push(r);
      const blocked = r < n ? `a[${r}] = ${a[r]} を足すと条件を満たさないので止まります` : "右端が n に達しました";
      emit(`l = ${l}`, `${added.length ? `a[${added.join("], a[")}] を足し、` : ""}${blocked}。right[${l}] = ${r}（今の窓は ${stateText()}）。${l < r ? `次へ進むため a[${l}] を remove します。` : `a[${l}] だけでも条件を満たさないので、有効な区間はありません（足していないので remove せず、r を 1 進めます）。`}`,
        {l, r}, panels(l, r));
      mark(steps, [...(added.length ? [4] : []), 5, l < r ? 6 : 7]);
      if (l < r) remove(l); else ++r;
    }
    let best = [0, 0], count = 0n;
    right.forEach((rr, l) => { if (rr - l > best[1] - best[0]) best = [l, rr]; count += BigInt(rr - l); });
    emit("結果", `longest() は最も長い [l, right[l])（同じ長さなら l が小さい方）= [${best[0]}, ${best[1]})、count() は有効な空でない区間の個数 Σ(right[l] − l) = ${count}。`, {}, panels(best[0], best[1]));
    mark(steps, 8);
    return {steps, result: {right: right.join(" ") || "（空）", longest: `[${best[0]}, ${best[1]})`, count: s(count)}, raw: `${right.join(",") || "-"} ${best[0]} ${best[1]} ${count}`};
  }

  // ================================ maximum_subarray ================================
  function maximumSubarray(inp) {
    const a = ints(inp, "a", {min: 0, max: 20, lo: I64_MIN, hi: I64_MAX, name: "a"}), allow = inp.allow_empty === "true" || inp.allow_empty === true;
    const {steps, emit} = recorder();
    let best = allow ? {sum: 0n, left: 0, right: 0} : null, sum = 0n, left = 0;
    const panels = i => [strip("a（今の区間 [left, i] を強調）", a.map(s), {hot: i < 0 ? [] : range(left, i + 1), states: a.map((_, k) => (best && k >= best.left && k < best.right ? "changed" : "")), empty: "空の列"}),
      vars("状態", [["sum（i で終わる最大の和）", s(sum)], ["left", s(left)], ["best", best ? `${best.sum}（[${best.left}, ${best.right})）` : "まだない"]])];
    emit("入力", `Kadane 法：i で終わる区間の最大の和 sum を左から更新します。sum が負になったら捨てて i から始め直します。${allow ? "allow_empty = true なので、空の区間（和 0、[0, 0)）を最初の best にします。" : "allow_empty = false なので、空の列なら nullopt です。"}同じ和なら (left, right) が辞書順で小さい区間を選びます。`,
      {}, panels(-1));
    mark(steps, [1, 2]);
    for (let i = 0; i < a.length; ++i) {
      const reset = sum < 0n;
      if (reset) { sum = 0n; left = i; }
      const next = sum + a[i];
      if (next < I64_MIN || next > I64_MAX) raise("overflow_error", `sum + a[${i}] = ${next} が long long に収まりません（maximum subarray sum overflow）`);
      sum = next;
      const better = !best || best.sum < sum || (!(sum < best.sum) && (left < best.left || (left === best.left && i + 1 < best.right)));
      if (better) best = {sum, left, right: i + 1};
      emit(`i = ${i}（a[i] = ${a[i]}）`, `${reset ? "前の sum が負なので捨て、left = i から始め直します。" : ""}sum = ${sum}（区間 [${left}, ${i + 1})）。${better ? "best を更新します。" : `best（${best.sum}）より良くないのでそのまま。`}`,
        {sum, left}, panels(i));
      mark(steps, [...(reset ? [5] : []), 6, ...(better ? [8] : [])]);
    }
    const res = best ? {sum: s(best.sum), left: s(best.left), right: s(best.right)} : {sum: "nullopt", left: "—", right: "—"};
    emit("結果", best ? `最大の和は ${best.sum}、区間は [${best.left}, ${best.right})。` : "空の列で allow_empty = false なので nullopt です。", {}, panels(-1));
    mark(steps, 9);
    return {steps, result: res, raw: best ? `${best.sum} ${best.left} ${best.right}` : "nullopt"};
  }

  // ================================ meet_in_the_middle ================================
  const lessSum = (x, y) => (x.sum !== y.sum ? x.sum < y.sum : x.mask < y.mask);
  function subsetSums(values, emit, label, offset) {
    let sums = [{sum: 0n, mask: 0n}];
    const rowsOf = list => list.map(x => [s(x.sum), x.mask.toString(2).padStart(Math.max(1, values.length), "0")]);
    values.forEach((v, bit) => {
      const next = [];
      let i = 0, j = 0;
      while (i < sums.length || j < sums.length) {
        if (j === sums.length) next.push(sums[i++]);
        else {
          const shifted = {sum: sums[j].sum + v, mask: sums[j].mask | (1n << BigInt(bit))};
          if (i < sums.length && lessSum(sums[i], shifted)) next.push(sums[i++]);
          else { next.push(shifted); ++j; }
        }
      }
      sums = next;
      emit(`${label}：要素 ${offset + bit}（${v}）を加える`, `今の列（昇順）と「全部に ${v} を足した列」を併合（merge）します。どちらも昇順なので、ソートせず O(長さ) で ${sums.length} 個の昇順の列になります。同じ和は mask の小さい方が先です。`,
        {}, [table(`${label}の部分和（昇順）`, ["和", "mask（下位ビット = 先頭の要素）"], rowsOf(sums))]);
    });
    return sums;
  }
  function meetInTheMiddle(inp) {
    const values = ints(inp, "values", {min: 0, max: 12, lo: I64_MIN, hi: I64_MAX, name: "values"});
    const target = int(inp, "target", -(1n << 70n), 1n << 70n, "target"), low = int(inp, "low", -(1n << 70n), 1n << 70n, "low"), high = int(inp, "high", -(1n << 70n), 1n << 70n, "high");
    const {steps, emit} = recorder(), split = Math.floor(values.length / 2);
    emit("MeetInTheMiddle(values)", `${values.length} 個を前半 ${split} 個と後半 ${values.length - split} 個に分け、それぞれの 2^k 個の部分和を昇順に並べます。2^n 通りを調べる代わりに、2·2^(n/2) 個の列 2 本を両端から照らし合わせます。`,
      {split}, [table("前半と後半", ["側", "要素"], [["前半", values.slice(0, split).join(" ") || "（空）"], ["後半", values.slice(split).join(" ") || "（空）"]])]);
    const L = subsetSums(values.slice(0, split), emit, "前半", 0), R = subsetSums(values.slice(split), emit, "後半", split);
    const both = () => [table("前半の部分和", ["和", "mask"], L.map(x => [s(x.sum), x.mask.toString(2)])), table("後半の部分和", ["和", "mask"], R.map(x => [s(x.sum), x.mask.toString(2)]))];
    const countBound = (t, inclusive) => {
      let result = 0n, j = R.length;
      for (const a of L) {
        while (j && (inclusive ? a.sum + R[j - 1].sum > t : a.sum + R[j - 1].sum >= t)) --j;
        result += BigInt(j);
      }
      return result;
    };
    // best_leq
    let best = null, j = R.length;
    const rows = [];
    for (const a of L) {
      while (j && a.sum + R[j - 1].sum > target) --j;
      if (!j) { rows.push([s(a.sum), "—", "これ以上は和が target を超える（打ち切り）"]); break; }
      while (j > 1 && R[j - 2].sum === R[j - 1].sum) --j;
      const cand = {sum: a.sum + R[j - 1].sum, mask: a.mask | (R[j - 1].mask << BigInt(split))};
      const better = !best || best.sum < cand.sum || (best.sum === cand.sum && cand.mask < best.mask);
      if (better) best = cand;
      rows.push([s(a.sum), s(R[j - 1].sum), `${cand.sum}（mask ${cand.mask}）${better ? " → best" : ""}`]);
    }
    emit(`best_leq(${target})`, `前半の和を小さい順に見て、後半の右端の位置 j を左へ動かし、「前半 + 後半 ≤ target」となる最大の後半を選びます（j は戻らないので全体で O(長さ)）。同じ後半の和が並ぶときは mask の最小のもの（左端）を取り、和が同じ候補は元の添字の mask が小さい方を残します。`,
      {}, [table("best_leq の走査", ["前半の和", "組む後半の和", "候補"], rows), ...both()]);
    const leq = countBound(target, true), eq = leq - countBound(target, false);
    emit(`count_leq(${target})・count_equal(${target})`, `同じ走査で、各前半について「和 ≤ target」となる後半の個数 j を足すと count_leq = ${leq}。count_equal は「≤ target」の個数から「< target」の個数を引いて ${eq}。`,
      {count_leq: leq, count_equal: eq}, both());
    const rg = attempt(() => { if (high < low) raise("invalid_argument", `high = ${high} < low = ${low} です（reversed subset sum range）`); return countBound(high, false) - countBound(low, false); });
    emit(`count_range(${low}, ${high})`, rg.ok ? `low ≤ 和 < high の個数は「< high」−「< low」= ${rg.value}（半開区間）。` : `${rg.why}。`, {count_range: outcome(rg)}, both());
    return {steps, result: {best_leq: best ? `和 ${best.sum}、mask ${best.mask}` : "nullopt", count_leq: s(leq), count_equal: s(eq), count_range: outcome(rg)},
      raw: `${best ? `${best.sum} ${best.mask}` : "nullopt"} | ${leq} ${eq} ${outcome(rg)}`};
  }

  // ================================ unimodal_search ================================
  const KINDS = {abs: "|x − c|", square: "(x − c)²", plateau: "max(|x − c| − w, 0)（幅 2w の平らな底）"};
  function unimodal(inp) {
    const kind = inp.kind;
    if (!KINDS[kind]) fail("関数の形を選んでください。");
    const num = (key, name) => { const v = LD.parse(String(inp[key] === undefined ? "" : inp[key])); if (!v) fail(`${name}は 10 進の数にしてください。`); return v; };
    const c = num("c", "c"), w = num("w", "w");
    const il = int(inp, "int_left", I64_MIN, I64_MAX, "整数の区間の左端"), ir = int(inp, "int_right", I64_MIN, I64_MAX, "整数の区間の右端");
    const rl = num("real_left", "実数の区間の左端"), rr = num("real_right", "実数の区間の右端"), iters = Number(int(inp, "iterations", -5n, 300n, "iterations"));
    const f = x => {
      const d = LD.abs(LD.sub(x, c));
      return kind === "abs" ? d : kind === "square" ? LD.mul(LD.sub(x, c), LD.sub(x, c)) : LD.max(LD.sub(d, w), LD.zero());
    };
    const S = LD.str, K = LD.key, N = LD.toNumber;
    const {steps, emit} = recorder();
    const plot = (lo, hi, pts, segs = []) => {
      const a = N(lo), b = N(hi), poly = [];
      if (Number.isFinite(a) && Number.isFinite(b) && b > a) for (let k = 0; k <= 120; ++k) { const x = a + (b - a) * k / 120; poly.push([x, N(f(LD.fromNumber(x)))]); }
      return {title: "関数と調べた点", geo: {free: true, polygons: poly.length ? [{points: poly, open: true, state: "muted"}] : [], points: pts, segments: segs}};
    };
    // Fibonacci 探索
    const fib = attempt(() => {
      if (il >= ir) raise("invalid_argument", `整数の区間 [${il}, ${ir}) が空です（empty Fibonacci-search domain）`);
      const length = ir - il, F = [0n, 1n, 1n, 2n];
      while (F[F.length - 1] < length + 1n) F.push(F[F.length - 1] + F[F.length - 2]);
      let k = F.length - 1, calls = 0, best = null, bestX = il;
      const probes = [];
      const evaluate = x => {
        if (x >= ir) return null;
        const v = f(LD.fromRational(x));
        ++calls;
        if (!LD.isFinite(v)) raise("domain_error", "f の値が有限ではありません（nonfinite objective value）");
        if (!best || LD.lt(v, best) || (!LD.lt(best, v) && x < bestX)) { best = v; bestX = x; }
        probes.push([x, v]);
        return v;
      };
      const pts = (hot = []) => probes.map(([x, v]) => ({x: Number(x), y: N(v), state: hot.includes(x) ? "now" : "muted"})).concat([{x: Number(bestX), y: best ? N(best) : 0, state: "changed", label: "best"}]);
      emit("fibonacci_search：準備", `整数の区間 [${il}, ${ir})（長さ ${length}）。長さ + 1 以上の Fibonacci 数 F[${k}] = ${F[k]} まで作り、区間を「右に +∞ の仮の点を足して」長さ F[k] − 1 に広げます（f は区間の中でだけ呼びます）。`,
        {}, [plot(LD.fromRational(il), LD.fromRational(ir - 1n), [])]);
      if (length === 1n) { evaluate(il); return {pos: bestX, value: best, calls}; }
      let a = il - 1n, x = a + F[k - 2], y = a + F[k - 1];
      let fx = evaluate(x), fy = evaluate(y);
      while (k > 3) {
        const takeLeft = !fy || (fx && !LD.lt(fy, fx));
        --k;
        const before = [x, y, fx, fy];
        if (takeLeft) { y = x; fy = fx; if (k > 3) { x = a + F[k - 2]; fx = evaluate(x); } }
        else { a = x; x = y; fx = fy; if (k > 3) { y = a + F[k - 1]; fy = evaluate(y); } }
        if (calls <= 40) emit(`fibonacci_search：k = ${k + 1} → ${k}`, `x = ${before[0]}（f = ${before[2] ? S(before[2]) : "+∞（区間の外）"}）、y = ${before[1]}（f = ${before[3] ? S(before[3]) : "+∞（区間の外）"}）。${takeLeft ? "f(x) ≤ f(y) なので右側 (y, …] を捨てます" : "f(x) > f(y) なので左側 […, x] を捨てます"}。残りの区間は (${a}, ${a + F[k]})。新しい点は 1 つだけ評価します（片方は前の点を使い回す）。`,
          {}, [plot(LD.fromRational(il), LD.fromRational(ir - 1n), pts([x, y]), [{x1: Number(a + 1n), y1: 0, x2: Number(min(a + F[k] - 1n, ir - 1n)), y2: 0, state: "now", label: "残りの区間"}])]);
      }
      return {pos: bestX, value: best, calls};
    });
    emit("fibonacci_search の結果", fib.ok ? `最小の位置 ${fib.value.pos}（最小が複数なら最も左）、値 ${S(fib.value.value)}、f の呼び出し ${fib.value.calls} 回。評価した点の中の最良を返します。` : `${fib.why}。`, {},
      [vars("fibonacci_search の結果", fib.ok ? [["位置", s(fib.value.pos)], ["値", S(fib.value.value)], ["f の呼び出し", s(fib.value.calls)]] : [["結果", fib.kind]])]);
    // 黄金分割探索
    const gold = attempt(() => {
      if (!LD.isFinite(rl) || !LD.isFinite(rr) || LD.gt(rl, rr) || !LD.isFinite(LD.sub(rr, rl)) || iters < 0)
        raise("invalid_argument", "実数の区間が有限でないか逆向き、または iterations が負です（invalid golden-section domain or iteration count）");
      let calls = 0, left = rl, right = rr;
      const evaluate = x => { ++calls; const v = f(x); if (!LD.isFinite(v)) raise("domain_error", "f の値が有限ではありません（nonfinite objective value）"); return v; };
      let bestX = left, bestY = evaluate(left);
      const probes = [[left, bestY]];
      const observe = x => { const y = evaluate(x); probes.push([x, y]); if (LD.lt(y, bestY) || (LD.eq(y, bestY) && LD.lt(x, bestX))) { bestX = x; bestY = y; } return y; };
      if (LD.eq(left, right)) return {pos: bestX, value: bestY, left, right, calls};
      observe(right);
      const ratio = LD.parse("0.61803398874989484820458683436563811772");
      let x = LD.sub(right, LD.mul(ratio, LD.sub(right, left))), y = LD.add(left, LD.mul(ratio, LD.sub(right, left)));
      let fx = observe(x), fy = observe(y);
      const view = () => plot(rl, rr, probes.slice(-8).map(([px, py], k, arr) => ({x: N(px), y: N(py), state: k >= arr.length - 2 ? "now" : "muted"})).concat([{x: N(bestX), y: N(bestY), state: "changed", label: "best"}]),
        [{x1: N(left), y1: 0, x2: N(right), y2: 0, state: "now", label: "[left, right]"}]);
      emit("golden_section_search：準備", `閉区間 [${S(rl)}, ${S(rr)}] の両端と、内分点 x = right − φ⁻¹(right − left)、y = left + φ⁻¹(right − left)（φ⁻¹ ≈ 0.618）を評価します。最良の点（同じ値なら左）を覚えておきます。`, {}, [view()]);
      for (let i = 0; i < iters && LD.lt(left, x) && LD.lt(x, y) && LD.lt(y, right); ++i) {
        const keepLeft = LD.le(fx, fy);
        if (keepLeft) { right = y; y = x; fy = fx; x = LD.sub(right, LD.mul(ratio, LD.sub(right, left))); fx = observe(x); }
        else { left = x; x = y; fx = fy; y = LD.add(left, LD.mul(ratio, LD.sub(right, left))); fy = observe(y); }
        if (i < 25) emit(`golden_section_search：${i + 1} 回目`, `${keepLeft ? "f(x) ≤ f(y) なので右端を y に縮め、古い x を新しい y に使い回します" : "f(x) > f(y) なので左端を x に縮め、古い y を新しい x に使い回します"}。区間は [${S(left)}, ${S(right)}]（毎回 約 0.618 倍）。`, {}, [view()]);
      }
      return {pos: bestX, value: bestY, left, right, calls};
    });
    emit("golden_section_search の結果", gold.ok ? `位置 ${S(gold.value.pos)}（std::fixed と setprecision(6) で ${fixed6(gold.value.pos)}）、値 ${S(gold.value.value)}、最後の区間 [${S(gold.value.left)}, ${S(gold.value.right)}]、f の呼び出し ${gold.value.calls} 回（iterations + 4 以下）。区間の幅が丸めで縮まなくなると早めに止まります。`
      : `${gold.why}。`, {}, [vars("golden_section_search の結果", gold.ok ? [["位置", S(gold.value.pos)], ["値", S(gold.value.value)], ["最後の区間", `[${S(gold.value.left)}, ${S(gold.value.right)}]`], ["f の呼び出し", s(gold.value.calls)]] : [["結果", gold.kind]])]);
    return {steps, result: {fibonacci_position: fib.ok ? s(fib.value.pos) : fib.kind, fibonacci_value: fib.ok ? S(fib.value.value) : "—", fibonacci_evaluations: fib.ok ? s(fib.value.calls) : "—",
      golden_position: gold.ok ? S(gold.value.pos) : gold.kind, golden_value: gold.ok ? S(gold.value.value) : "—", golden_interval: gold.ok ? `[${S(gold.value.left)}, ${S(gold.value.right)}]` : "—", golden_evaluations: gold.ok ? s(gold.value.calls) : "—"},
      raw: `${fib.ok ? `${fib.value.pos} ${K(fib.value.value)} ${fib.value.calls}` : fib.kind} | ${gold.ok ? `${K(gold.value.pos)} ${K(gold.value.value)} ${K(gold.value.left)} ${K(gold.value.right)} ${gold.value.calls}` : gold.kind}`};
  }
  // std::fixed << setprecision(6)（図の説明用）
  function fixed6(x) {
    const [n, d] = LD.rational(LD.abs(x));
    const scaled = n * 1000000n, q = scaled / d, r = scaled - q * d;
    const v = 2n * r > d || (2n * r === d && (q & 1n)) ? q + 1n : q;
    const t = v.toString().padStart(7, "0");
    return `${LD.signbit(x) ? "-" : ""}${t.slice(0, -6)}.${t.slice(-6)}`;
  }

  // ================================ fraction_binary_search ================================
  const PREDICATES = {sqrt: "p² ≤ k·q²（p/q ≤ √k）", cbrt: "p³ ≤ k·q³（p/q ≤ ∛k）", ratio: "p·b ≤ a·q（p/q ≤ a/b）"};
  function fractionBinarySearch(inp) {
    const kind = inp.predicate;
    if (!PREDICATES[kind]) fail("述語を選んでください。");
    const limit = int(inp, "limit", 0n, 10n ** 12n, "limit（図では 10^12 まで）"), k = int(inp, "k", 0n, 10n ** 6n, "k"), A = int(inp, "a", 0n, 10n ** 12n, "a"), B = int(inp, "b", 1n, 10n ** 12n, "b");
    if (!limit) raise("invalid_argument", "limit が 0 です（positive fraction limit required）");
    const pred = (p, q) => (kind === "sqrt" ? p * p <= k * q * q : kind === "cbrt" ? p * p * p <= k * q * q * q : p * B <= A * q);
    const {steps, emit} = recorder(), calls = [];
    const call = (p, q, why) => { const v = pred(p, q); calls.push([s(calls.length + 1), `${p}/${q}`, v ? "true" : "false", why]); return v; };
    let l = {n: 0n, d: 1n}, r = {n: 1n, d: 0n};
    const fr = x => (x.d ? `${x.n}/${x.d}` : "1/0（+∞）");
    const panels = () => [vars("境界", [["l（true の最大）", fr(l)], ["r（false の最小）", fr(r)]]), table("predicate の呼び出し", ["回", "p/q", "結果", "目的"], calls.slice(-24), {hot: calls.length ? [Math.min(calls.length, 24) - 1] : []})];
    emit("入力", `述語「${PREDICATES[kind]}」は p/q について true から false へ単調です。0/1 を true、1/0 を false とみなし、Stern–Brocot 木をたどって、分子・分母が limit = ${limit} 以下の分数のうち true の最大 l と false の最小 r を求めます。同じ向きに続けて進む回数を指数探索と二分探索でまとめて求めるので、呼び出しは O(log² limit) 回です。`,
      {}, panels());
    while (l.n <= limit - r.n && l.d <= limit - r.d) {
      const side = call(l.n + r.n, l.d + r.d, "中間数（mediant）の側");
      const a = side ? l : r, b = side ? r : l;
      let cap = limit;
      if (b.n) cap = min(cap, (limit - a.n) / b.n);
      if (b.d) cap = min(cap, (limit - a.d) / b.d);
      const same = t => call(a.n + t * b.n, a.d + t * b.d, `${side ? "l" : "r"} + ${t}·${side ? "r" : "l"} も同じ側か`) === side;
      let lo = 1n, hi = 1n;
      while (hi < cap && same(hi)) { lo = hi; hi = hi > cap / 2n ? cap : 2n * hi; }
      if (same(hi)) lo = hi;
      else while (hi - lo > 1n) { const m = lo + (hi - lo) / 2n; if (same(m)) lo = m; else hi = m; }
      const nx = {n: a.n + lo * b.n, d: a.d + lo * b.d};
      if (side) l = nx; else r = nx;
      emit(`${side ? "l" : "r"} を進める`, `中間数 ${fr({n: a.n + b.n, d: a.d + b.d})} は ${side ? "true" : "false"} なので、${side ? "l" : "r"} を ${side ? "r" : "l"} の方向へ動かします。分子・分母が limit を超えない最大の回数 cap = ${cap} の範囲で、${side ? "l" : "r"} + t·${side ? "r" : "l"} が同じ側にとどまる最大の t を、t = 1, 2, 4, … の指数探索と二分探索で求めると t = ${lo}。${side ? "l" : "r"} = ${fr(nx)}。`,
        {}, panels());
    }
    emit("結果", `中間数の分子か分母が limit を超えたので終わりです。true の最大 ${fr(l)}、false の最小 ${fr(r)}（predicate は ${calls.length} 回）。`, {}, panels());
    return {steps, result: {largest_true: fr(l), smallest_false: fr(r), calls: s(calls.length)}, raw: `${l.n}/${l.d} ${r.n}/${r.d} ${calls.length}`};
  }

  // ================================ stern_brocot_tree ================================
  function sternBrocot(inp) {
    const p0 = int(inp, "p", 0n, U64, "p"), q0 = int(inp, "q", 0n, U64, "q"), given = text(inp, "path", {max: 300, name: "経路"}).trim();
    const {steps, emit} = recorder();
    const path = attempt(() => {
      if (!p0 || !q0) raise("invalid_argument", "p と q は正でなければなりません（positive fraction required）");
      const g = gcd(p0, q0);
      let p = p0 / g, q = q0 / g;
      const runs = [], rows = [];
      emit(`stern_brocot_path(${p0}, ${q0})`, `gcd = ${g} で割って ${p}/${q}。根 1/1 から、目標が今の節より小さければ左（L）、大きければ右（R）へ進みます。同じ向きに続けて進む回数 k は割り算でまとめて求めます（連分数展開と同じ）。`, {},
        [vars("約分", [["p/q", `${p0}/${q0}`], ["gcd", s(g)], ["約分した分数", `${p}/${q}`]])]);
      while (p !== q) {
        if (p < q) { const k = (q - 1n) / p; runs.push(["L", k]); rows.push(["L", s(k), `${p}/${q} → ${p}/${q - k * p}`]); q -= k * p; }
        else { const k = (p - 1n) / q; runs.push(["R", k]); rows.push(["R", s(k), `${p}/${q} → ${p - k * q}/${q}`]); p -= k * q; }
        emit(`${runs[runs.length - 1][0]} を ${runs[runs.length - 1][1]} 回`, `${p0 / g}/${q0 / g} が今の節より${runs[runs.length - 1][0] === "L" ? "小さい" : "大きい"}ので ${runs[runs.length - 1][0]} に進みます。k = (大きい方 − 1) / 小さい方。残りの比は ${p}/${q}（1/1 になれば到着）。`,
          {}, [table("経路（L/R と回数）", ["向き", "回数 k", "残りの比"], rows, {hot: H.last(rows)})]);
      }
      return runs;
    });
    const pathText = runs => runs.map(([d, k]) => `${d}${k}`).join(" ") || "（空：根 1/1）";
    const toFraction = (runs, label) => {
      let a = 0n, b = 1n, c = 1n, d = 0n;
      const rows = [];
      for (const [dir, k] of runs) {
        if (dir !== "L" && dir !== "R") raise("invalid_argument", `向き「${dir}」は L か R でなければなりません（expected L or R）`);
        const addv = (x, y) => { if (y && k > (U64 - x) / y) raise("overflow_error", "途中の値が 2^64 − 1 を超えます（Stern-Brocot bound）"); return x + k * y; };
        if (dir === "L") { c = addv(c, a); d = addv(d, b); } else { a = addv(a, c); b = addv(b, d); }
        rows.push([`${dir}${k}`, `${a}/${b}`, d ? `${c}/${d}` : "1/0"]);
      }
      if (a > U64 - c || b > U64 - d) raise("overflow_error", "分数が 2^64 − 1 を超えます（Stern-Brocot fraction）");
      emit(`stern_brocot_fraction（${label}）`, `左の端 a/b = 0/1、右の端 c/d = 1/0 から始め、L k なら右の端に左の端を k 回足し（c/d ← (c + k·a)/(d + k·b)）、R k なら左の端に右の端を k 回足します。節は両端の中間数 (a + c)/(b + d) = ${a + c}/${b + d}。`,
        {}, [table("両端の更新", ["経路", "左の端 a/b", "右の端 c/d"], rows, {hot: H.last(rows)})]);
      return {n: a + c, d: b + d};
    };
    const frac = path.ok ? attempt(() => toFraction(path.value, "求めた経路")) : path;
    let parsed = null;
    if (given) {
      const tokens = given.replace(/,/g, " ").match(/[A-Za-z]\s*\d+|\S+/g) || [];
      parsed = tokens.map(t => { const m = /^([A-Za-z])\s*(\d+)$/.exec(t); if (!m) fail(`経路の「${t}」が読めません（L3 R2 のように書いてください）。`); const k = BigInt(m[2]); if (k > U64) fail("回数は 2^64 − 1 以下にしてください。"); return [m[1], k]; });
    }
    const gf = parsed ? attempt(() => toFraction(parsed, "入力した経路")) : null;
    if (!path.ok) emit("stern_brocot_path", `${path.why}。`, {}, [vars("stern_brocot_path", [["p/q", `${p0}/${q0}`], ["結果", path.kind]])]);
    return {steps, result: {path: path.ok ? pathText(path.value) : path.kind, fraction: frac.ok ? `${frac.value.n}/${frac.value.d}` : frac.kind, given_fraction: gf ? (gf.ok ? `${gf.value.n}/${gf.value.d}` : gf.kind) : "（経路の入力なし）"},
      raw: `${path.ok ? path.value.map(([d, k]) => `${d}${k}`).join(",") || "-" : path.kind} ${frac.ok ? `${frac.value.n}/${frac.value.d}` : frac.kind} ${gf ? (gf.ok ? `${gf.value.n}/${gf.value.d}` : gf.kind) : "-"}`};
  }

  // ================================ nonmonotone_search ================================
  const BOUNDS = {constant: "定数 c（c ≤ すべての値 のとき正しい）", exact: "区間の本当の最小値", loose: "区間の最小値 − (区間の長さ − 1)"};
  function nonmonotone(inp) {
    const a = ints(inp, "values", {min: 0, max: 32, lo: -(10n ** 12n), hi: 10n ** 12n, name: "f の値"}), kind = inp.bound;
    if (!BOUNDS[kind]) fail("下界の関数を選んでください。");
    const c = int(inp, "c", -(10n ** 13n), 10n ** 13n, "c");
    const lb = (x, y) => (kind === "constant" ? c : kind === "exact" ? a.slice(x, y).reduce(min) : a.slice(x, y).reduce(min) - BigInt(y - x - 1));
    const {steps, emit} = recorder();
    const pq = new PriorityQueue((x, y) => y.bound < x.bound), evaluated = [];
    let best = null, pops = 0;
    const panels = (hot = []) => [strip("f(i)（評価したものを強調）", a.map(s), {hot, states: a.map((_, i) => (evaluated.includes(i) ? "changed" : "")), empty: "空の区間"}),
      table("キュー（下界の小さい順に取り出す）", ["区間", "下界"], [...pq.a].sort((x, y) => (x.bound < y.bound ? -1 : x.bound > y.bound ? 1 : x.l - y.l)).map(q => [`[${q.l}, ${q.r})`, s(q.bound)]), {empty: "空"}),
      vars("最良", [["位置", best ? s(best[0]) : "まだない"], ["値", best ? s(best[1]) : "—"]])];
    if (a.length) pq.push({l: 0, r: a.length, bound: lb(0, a.length)});
    emit("入力", `[0, ${a.length}) の f(i) の最小（同じなら最も左）を、下界「${BOUNDS[kind]}」を使う分枝限定法で求めます。下界の小さい区間から取り出し、下界が今の最良より悪い区間は調べずに捨てます。下界が正しくない（本当の最小より大きい）と誤った答えになることがあります。`,
      {}, panels());
    while (pq.size) {
      const nd = pq.pop();
      ++pops;
      if (best && (best[1] < nd.bound || (!(nd.bound < best[1]) && nd.l >= best[0]))) {
        emit(`[${nd.l}, ${nd.r}) を捨てる`, `下界 ${nd.bound} ${best[1] < nd.bound ? `> 最良の値 ${best[1]}` : `= 最良の値で、左端 ${nd.l} ≥ 最良の位置 ${best[0]}`} なので、この区間からより良い答えは出ません。`, {}, panels());
        continue;
      }
      if (nd.r - nd.l === 1) {
        const v = a[nd.l];
        evaluated.push(nd.l);
        const better = !best || v < best[1] || (!(best[1] < v) && nd.l < best[0]);
        if (better) best = [nd.l, v];
        emit(`f(${nd.l}) を評価`, `長さ 1 の区間なので f(${nd.l}) = ${v} を評価します。${better ? "最良を更新します。" : "最良より良くありません。"}`, {}, panels([nd.l]));
      } else {
        const m = nd.l + Math.floor((nd.r - nd.l) / 2);
        pq.push({l: nd.l, r: m, bound: lb(nd.l, m)});
        pq.push({l: m, r: nd.r, bound: lb(m, nd.r)});
        emit(`[${nd.l}, ${nd.r}) を分ける`, `下界 ${nd.bound}。中央 ${m} で [${nd.l}, ${m})（下界 ${lb(nd.l, m)}）と [${m}, ${nd.r})（下界 ${lb(m, nd.r)}）に分けてキューに入れます。`, {}, panels());
      }
    }
    emit("結果", best ? `最小は f(${best[0]}) = ${best[1]}。f の評価は ${evaluated.length} 回（全部で ${a.length} 点）、キューからの取り出しは ${pops} 回。` : "空の区間なので nullopt。", {}, panels());
    return {steps, result: {position: best ? s(best[0]) : "nullopt", value: best ? s(best[1]) : "—", evaluations: s(evaluated.length)}, raw: best ? `${best[0]} ${best[1]} ${evaluated.length}` : "nullopt"};
  }

  // ================================ partial_persistent_search ================================
  function partialPersistent(inp) {
    const init = ints(inp, "initial", {min: 0, max: 10, lo: -(10n ** 12n), hi: 10n ** 12n, name: "配列の初期値"});
    const sets = pairs(inp, "sets", 2, {max: 16, lo: -(10n ** 12n), hi: 10n ** 12n, name: "set(i, v) の列"});
    const index = int(inp, "index", -100n, 100n, "調べる添字"), threshold = int(inp, "threshold", -(10n ** 13n), 10n ** 13n, "しきい値");
    const gt = int(inp, "get_time", -100n, 100n, "get の版"), gi = int(inp, "get_index", -100n, 100n, "get の添字");
    const n = Number(int(inp, "dsu_n", 0n, 10n, "DSU の頂点数")), merges = pairs(inp, "merges", 2, {max: 12, lo: 0n, hi: 100n, name: "merge(u, v) の列"});
    const u = Number(int(inp, "u", -100n, 100n, "u")), v = Number(int(inp, "v", -100n, 100n, "v"));
    const {steps, emit} = recorder();
    const hist = init.map(x => [[0, x]]);
    let time = 0;
    const histTable = hot => table("各添字の履歴（版, 値）", ["添字", "履歴"], hist.map((h, i) => [s(i), h.map(([t, x]) => `(${t}, ${x})`).join(" ")]), {hot, empty: "空の配列"});
    emit("PartiallyPersistentArray(initial)", `各添字に (版, 値) の履歴を持ちます。最初は版 0。set のたびに版を 1 進め、その添字の履歴の末尾に追加します（最新版だけを変更でき、過去の版は読むだけ）。`, {time}, [histTable([])]);
    for (const [i, x] of sets) {
      if (i < 0n || i >= BigInt(hist.length)) raise("out_of_range", `set の添字 ${i} が範囲外です（vector::at）`);
      hist[Number(i)].push([time + 1, x]);
      ++time;
      emit(`set(${i}, ${x})`, `版 ${time} を作り、添字 ${i} の履歴に (${time}, ${x}) を追加します。`, {time}, [histTable([Number(i)])]);
    }
    const get = (t, i) => {
      if (t < 0 || t > time) raise("out_of_range", `版 ${t} は 0〜${time} の外です（unknown array version）`);
      if (i < 0 || i >= hist.length) raise("out_of_range", `添字 ${i} が範囲外です（vector::at）`);
      const h = hist[i];
      let k = 0;
      while (k + 1 < h.length && h[k + 1][0] <= t) ++k;
      return h[k][1];
    };
    const ftv = attempt(() => {
      const rows = [];
      let first = 0, last = time + 1;
      const end = last;
      while (first < last) {
        const mid = first + Math.floor((last - first) / 2), val = get(mid, Number(index)), ok = val >= threshold;
        rows.push([`[${first}, ${last})`, s(mid), s(val), ok ? "true" : "false"]);
        if (ok) last = mid; else first = mid + 1;
      }
      emit(`first_true_version：get(t, ${index}) ≥ ${threshold}`, `版 t を [0, ${end}) で二分探索します（述語は false が続いた後 true が続く前提）。get(t, i) は履歴を upper_bound で探して、版 t の時点の値を返します。答えは ${first === end ? "nullopt（どの版でも false）" : `版 ${first}`}。`,
        {}, [table("二分探索", ["範囲", "中央 t", `get(t, ${index})`, "述語"], rows), histTable([Number(index)])]);
      return first === end ? null : first;
    });
    if (!ftv.ok) emit("first_true_version", `${ftv.why}。`, {}, [histTable([])]);
    const g = attempt(() => get(Number(gt), Number(gi)));
    emit(`get(${gt}, ${gi})`, g.ok ? `版 ${gt} の時点で添字 ${gi} の値は ${g.value}（履歴の中で版 ${gt} 以下の最後の記録）。` : `${g.why}。`, {}, [histTable(g.ok ? [Number(gi)] : [])]);
    // 部分永続 DSU
    const parent = range(0, n).map(() => -1), linked = range(0, n).map(() => Infinity), sizes = range(0, n).map(() => [[0, 1]]);
    let dt = 0;
    const leader = (t, x) => { while (parent[x] !== -1 && linked[x] <= t) x = parent[x]; return x; };
    const dsuTable = () => table("部分永続 DSU", ["頂点", "親", "つないだ時刻", "大きさの履歴"], parent.map((p, x) => [s(x), p < 0 ? "—" : s(p), linked[x] === Infinity ? "—" : s(linked[x]), sizes[x].map(([t, k]) => `(${t}, ${k})`).join(" ")]), {empty: "頂点がありません。"});
    emit("PartiallyPersistentDisjointSetUnion", "経路圧縮をせず、union by size でつなぎます。各頂点に「親とつないだ時刻」を残すので、時刻 t の代表は「つないだ時刻 ≤ t の親」だけをたどれば求まります。merge を呼ぶたびに時刻が 1 進みます（同じ組でも）。", {}, [dsuTable()]);
    for (const [x0, y0] of merges) {
      if (x0 >= BigInt(n) || y0 >= BigInt(n)) fail("merge の頂点は 0〜n − 1 にしてください（C++ では debug assert です）。");
      let x = leader(dt, Number(x0)), y = leader(dt, Number(y0));
      ++dt;
      if (x === y) { emit(`merge(${x0}, ${y0})`, `時刻 ${dt}：すでに同じ集合なので何もしません（false）。`, {}, [dsuTable()]); continue; }
      if (sizes[x][sizes[x].length - 1][1] < sizes[y][sizes[y].length - 1][1]) [x, y] = [y, x];
      parent[y] = x; linked[y] = dt;
      sizes[x].push([dt, sizes[x][sizes[x].length - 1][1] + sizes[y][sizes[y].length - 1][1]]);
      emit(`merge(${x0}, ${y0})`, `時刻 ${dt}：小さい方の代表 ${y} を大きい方の代表 ${x} の子にし、つないだ時刻 ${dt} を記録します。`, {}, [dsuTable()]);
    }
    const fcv = attempt(() => {
      if (u < 0 || v < 0 || u >= n || v >= n) raise("out_of_range", `頂点 ${u}, ${v} が範囲外です（DSU vertex）`);
      const rows = [];
      let first = 0, last = dt + 1;
      const end = last;
      while (first < last) {
        const mid = first + Math.floor((last - first) / 2), ok = leader(mid, u) === leader(mid, v);
        rows.push([`[${first}, ${last})`, s(mid), ok ? "同じ" : "違う"]);
        if (ok) last = mid; else first = mid + 1;
      }
      emit(`first_connected_version(dsu, ${u}, ${v})`, `same(t, ${u}, ${v}) は時刻について false → true と単調なので、時刻 [0, ${end}) を二分探索します。答えは ${first === end ? "nullopt（最後まで別の集合）" : `時刻 ${first}`}。`,
        {}, [table("二分探索", ["範囲", "中央 t", `時刻 t で ${u} と ${v} は`], rows), dsuTable()]);
      return first === end ? null : first;
    });
    if (!fcv.ok) emit("first_connected_version", `${fcv.why}。`, {}, [dsuTable()]);
    const show = r => (r.ok ? (r.value === null ? "nullopt" : s(r.value)) : r.kind);
    return {steps, result: {first_true_version: show(ftv), get: outcome(g), first_connected_version: show(fcv)}, raw: `${show(ftv)} ${outcome(g)} ${show(fcv)}`};
  }

  const MODELS = {two_pointers: twoPointers, maximum_subarray: maximumSubarray, meet_in_the_middle: meetInTheMiddle, unimodal_search: unimodal,
    fraction_binary_search: fractionBinarySearch, stern_brocot_tree: sternBrocot, nonmonotone_search: nonmonotone, partial_persistent_search: partialPersistent};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }, fixed6, code: CODE};
  if (node) module.exports = api;
  else root.BUSearch = api;
})(typeof window !== "undefined" ? window : globalThis);
