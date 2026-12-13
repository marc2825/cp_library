/* 基本ユーティリティ：ビット・列挙の 10 件。ビット操作・Gray code・部分集合の対・倍数の列挙・整数の分割・集合の分割・
 * 特別な整数の列挙（回文・使える数字・生成された積）・順列の演算・順列のランク・括弧列。
 * C++ と同じ順・同じ打ち切り（callback が false で止まる）で列挙し、手順を記録する。
 *   BUEnumeration.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.BUCommon;
  const {H, int, ints, text, raise, attempt, outcome, guard} = C;
  const {fail, recorder, table, vars, strip, grid, range} = H;
  const U64 = (1n << 64n) - 1n;
  const s = x => String(x);
  const bitlen = x => (x === 0n ? 0 : x.toString(2).length);
  // 下位 width ビットを上位から並べた帯（ラベルはビット番号、16 ビットで折り返す）
  const bitStrip = (title, v, width, hot = []) => ({...strip(title, range(0, width).map(i => s((v >> BigInt(width - 1 - i)) & 1n)),
    {labels: range(0, width).map(i => width - 1 - i), hot: hot.filter(b => b >= 0 && b < width).map(b => width - 1 - b)}), cols: Math.min(width, 16)});
  const bin = (v, w) => v.toString(2).padStart(w, "0");
  const LIMIT_NOTE = n => `（図では最初の ${n} 個まで）`;

  // ================================ bit_operations ================================
  const topbit = v => (v ? bitlen(v) - 1 : -1);
  const lowbit = v => { if (!v) return -1; let k = 0; while (!((v >> BigInt(k)) & 1n)) ++k; return k; };
  const popcount = v => { let c = 0; for (; v; v &= v - 1n) ++c; return c; };
  function nextSame(v) {
    if (!v) return {value: null};
    const lowest = v & ((~v + 1n) & U64), raised = (v + lowest) & U64;
    if (!raised) return {lowest, raised, value: null};
    const x = raised ^ v, y = x / lowest, z = y >> 2n;
    return {lowest, raised, x, y, z, value: raised | z};
  }
  function bitOperations(inp) {
    const v = int(inp, "value", 0n, U64, "value"), n = Number(int(inp, "n", -1000n, 1000n, "n")), k = Number(int(inp, "k", -1000n, 1000n, "k"));
    const {steps, emit} = recorder(), res = {};
    const w = Math.max(8, Math.ceil(Math.max(1, bitlen(v)) / 8) * 8);
    res.topbit = topbit(v); res.lowbit = lowbit(v); res.popcount = popcount(v);
    emit("topbit・lowbit・popcount", `value = ${v} の 2 進は ${v.toString(2)}。topbit は最上位の 1 の位置 ${res.topbit}（63 − clz）、lowbit は最下位の 1 の位置 ${res.lowbit}（ctz）、popcount は 1 の個数 ${res.popcount}。どれも位置（添字）で、0 なら topbit・lowbit は −1 です。`,
      {topbit: res.topbit, lowbit: res.lowbit, popcount: res.popcount}, [bitStrip("value のビット", v, w, [res.topbit, res.lowbit])]);
    const ns = nextSame(v);
    res.next_same_popcount = ns.value === null ? "nullopt" : ns.value;
    const nw = Math.max(w, ns.raised ? Math.ceil(bitlen(ns.raised) / 8) * 8 : w);
    emit("next_same_popcount(value)", !v ? "value = 0 には 1 のビットがないので nullopt。"
      : !ns.raised ? `lowest = value & −value = ${ns.lowest}、raised = value + lowest が 2^64 で 0 に戻る（1 の塊が最上位まで続く）ので、同じ個数の次の値はなく nullopt。`
        : `lowest = value & −value = ${ns.lowest}（最下位の 1）。raised = value + lowest = ${ns.raised}（最下位の 1 の塊を繰り上げる）。変わったビット raised ^ value = ${ns.x} を lowest で割って右へ詰め、さらに 2 ビット右へずらした ${ns.z} を raised に足すと、popcount が同じで value より大きい最小の値 ${ns.value}。`,
      {next: res.next_same_popcount}, ns.value === null ? [bitStrip("value", v, w)]
        : [bitStrip("value", v, nw, [lowbit(v)]), bitStrip("raised = value + lowest", ns.raised, nw), bitStrip("((raised ^ value) / lowest) >> 2", ns.z, nw), bitStrip("結果 raised | …", ns.value, nw)]);
    if (n < 0 || n > 64 || k < 0 || k > n) raise("invalid_argument", `FixedPopcountMasks(${n}, ${k}) は 0 ≤ k ≤ n ≤ 64 が必要です`);
    const masks = [], SHOW = 64, wn = Math.max(1, n);
    let cur = k === 64 ? U64 : (1n << BigInt(k)) - 1n, done = false;
    const rows = [];
    while (!done && masks.length < SHOW) {
      masks.push(cur);
      rows.push([s(masks.length - 1), s(cur), bin(cur, wn)]);
      if (masks.length <= 12) emit(`FixedPopcountMasks(${n}, ${k})：${masks.length} 個目`, masks.length === 1 ? `begin は下位 k ビットがすべて 1 の ${cur}。以後 next_same_popcount で次へ進み、2^n 以上（か nullopt）になったら終わりです。昇順に C(n, k) 個並びます。`
        : `next_same_popcount で ${cur}。`, {mask: cur}, [bitStrip("mask", cur, wn, []), table("列挙した mask", ["番号", "mask", "2 進"], rows, {hot: H.last(rows)})]);
      const nx = nextSame(cur).value;
      if (nx === null || (n < 64 && nx >= 1n << BigInt(n))) done = true;
      else cur = nx;
    }
    let total = 1n;
    for (let i = 0; i < k; ++i) total = total * BigInt(n - i) / BigInt(i + 1);
    res.masks = masks.join(" ") + (done ? "" : " …");
    res.count = total;
    emit("結果", `FixedPopcountMasks(${n}, ${k}) は C(${n}, ${k}) = ${total} 個${done ? "" : LIMIT_NOTE(SHOW)}：${res.masks}。`, {},
      [table("列挙した mask", ["番号", "mask", "2 進"], rows)]);
    return {steps, result: {topbit: s(res.topbit), lowbit: s(res.lowbit), popcount: s(res.popcount), next_same_popcount: s(res.next_same_popcount), masks: res.masks, count: s(total)},
      raw: `${res.topbit} ${res.lowbit} ${res.popcount} ${res.next_same_popcount} ${masks.join(" ")}${done ? "" : " more"}`};
  }

  // ================================ gray_code ================================
  const grayEncode = x => x ^ (x >> 1n);
  function grayCode(inp) {
    const bits = Number(int(inp, "bits", 0n, 6n, "bits（図では 0〜6）")), x = int(inp, "x", 0n, U64, "x");
    const {steps, emit} = recorder(), codes = [], rows = [];
    const w = Math.max(1, bits);
    const gridOf = hot => grid("for_each_gray_code の列（行 = i、列 = ビット）", codes.map(g => range(0, w).map(c => s((g >> BigInt(w - 1 - c)) & 1n))),
      {rowLabels: codes.map((_, i) => `i = ${i}`), colLabels: range(0, w).map(c => `bit ${w - 1 - c}`), hot, empty: "まだありません。"});
    emit("for_each_gray_code の準備", `i = 0, 1, …, 2^${bits} − 1 の順に gray_encode(i) = i ^ (i >> 1) を callback に渡します。隣どうしはちょうど 1 ビットだけ違います（bits = 0 なら 0 の 1 個だけ）。`, {}, [gridOf([])]);
    for (let i = 0n; i < 1n << BigInt(bits); ++i) {
      const g = grayEncode(i), prev = codes.length ? codes[codes.length - 1] : null;
      codes.push(g);
      const diff = prev === null ? -1 : lowbit(g ^ prev);
      rows.push([s(i), bin(i, w), bin(g, w), diff < 0 ? "—" : `bit ${diff}`]);
      emit(`i = ${i}`, `gray_encode(${i}) = ${bin(i, w)} ^ ${bin(i >> 1n, w)} = ${bin(g, w)}（${g}）。${diff < 0 ? "" : `前の値とは bit ${diff} だけが違います。`}`, {[`gray(${i})`]: g},
        [gridOf(diff < 0 ? range(0, w).map(c => [codes.length - 1, c]) : [[codes.length - 1, w - 1 - diff]])]);
    }
    const enc = grayEncode(x);
    let d = x;
    const drows = [];
    for (let shift = 1n; shift < 64n; shift *= 2n) { d ^= d >> shift; drows.push([s(shift), s(d)]); }
    emit("gray_encode(x)・gray_decode(x)", `gray_encode(${x}) = x ^ (x >> 1) = ${enc}。gray_decode は「上位からの累積 XOR」で、x ^= x >> 1, 2, 4, 8, 16, 32 の 6 回で求まります：gray_decode(${x}) = ${d}。`,
      {encode: enc, decode: d}, [table("gray_decode の 6 回", ["shift", "x ^= x >> shift の後"], drows, {hot: [drows.length - 1]})]);
    return {steps, result: {codes: codes.join(" "), encode: s(enc), decode: s(d)}, raw: `${codes.join(" ")} | ${enc} ${d}`};
  }

  // ================================ subset_pairs ================================
  function subsetPairs(inp) {
    const n = Number(int(inp, "n", 0n, 4n, "n（図では 0〜4）"));
    const {steps, emit} = recorder(), N = 1 << n, cells = range(0, N).map(() => range(0, N).map(() => "")), order = [];
    const gridOf = hot => grid("(S, T) の訪問順（行 S、列 T）", cells, {rowLabels: range(0, N).map(v => `S=${bin(BigInt(v), Math.max(1, n))}`), colLabels: range(0, N).map(v => bin(BigInt(v), Math.max(1, n))), hot});
    emit("for_each_subset_pair の準備", `S = 0, 1, …, 2^${n} − 1 の昇順に、S の部分集合 T を for_each_submask（T = S から T ← (T − 1) & S で降順、0 も含む）で列挙します。全部で 3^${n} = ${3 ** n} 組です（各要素が「S の外」「S にあり T の外」「T にある」の 3 通り）。`,
      {}, [gridOf([])]);
    for (let S = 0; S < N; ++S) {
      const ts = [];
      for (let t = S; ; t = (t - 1) & S) { ts.push(t); order.push(`${S}:${t}`); cells[S][t] = s(order.length); if (!t) break; }
      emit(`S = ${S}（${bin(BigInt(S), Math.max(1, n))}）`, `T を ${ts.join(" → ")} の順に列挙します（${ts.length} 個 = 2^popcount(S)）。数字は全体での訪問順です。`, {count: order.length},
        [gridOf(ts.map(t => [S, t]))]);
    }
    return {steps, result: {count: s(order.length), pairs: order.join(" ")}, raw: `${order.length} ${order.join(" ")}`};
  }

  // ================================ multiple_enumeration ================================
  function multipleEnumeration(inp) {
    const l = int(inp, "l", 0n, U64, "l"), r = int(inp, "r", 0n, U64, "r"), step = int(inp, "step", 0n, U64, "step");
    if (l > r || step === 0n) fail("C++ の前提条件は l ≤ r かつ step > 0 です（違反は debug assert で止まります）。");
    const {steps, emit} = recorder(), out = [], SHOW = 200;
    const first = (l + step - 1n) / step * step, total = first < r ? (r - 1n - first) / step + 1n : 0n;
    const listPanel = () => ({...strip("出力した倍数", out.slice(-48).map(s), {labels: out.slice(-48).map((_, i) => Math.max(0, out.length - 48) + i), hot: out.length ? [Math.min(out.length, 48) - 1] : [], empty: "まだありません。"}), cols: 12});
    emit("入力", `[${l}, ${r}) にある step = ${step} の倍数（0 も倍数）を昇順に列挙します。r − l などを先に比べて足し算をするので、2^64 − 1 の近くでも溢れません。`, {}, [listPanel()]);
    let cur = l, stopped = false;
    if (l === r) { emit("空の範囲", "l = r なので何もしません。", {}, [listPanel()]); stopped = true; }
    if (!stopped) {
      const rem = cur % step;
      if (rem) {
        const delta = step - rem;
        if (delta >= r - cur) { emit("最初の倍数", `l % step = ${rem}、次の倍数までの距離 ${delta} が範囲の長さ ${r - cur} 以上なので、倍数はありません。`, {}, [listPanel()]); stopped = true; }
        else { cur += delta; emit("最初の倍数", `l % step = ${rem} なので、距離 step − ${rem} = ${delta} 進めて ${cur} から始めます。`, {l: cur}, [listPanel()]); }
      } else emit("最初の倍数", `l は step の倍数なので、${cur} から始めます。`, {l: cur}, [listPanel()]);
    }
    while (!stopped && cur < r) {
      if (out.length < SHOW) out.push(cur);
      const last = step >= r - cur;
      if (out.length <= 15 || last) emit(`callback(${cur})`, last ? `残りの長さ r − l = ${r - cur} が step 以下なので、ここで終わります（l + step を計算しないので溢れません）。` : `l ← l + step = ${cur + step}。`, {l: cur}, [listPanel()]);
      if (last) break;
      cur += step;
      if (out.length >= SHOW) { emit("（途中で省略）", `倍数は全部で ${total} 個あります。図では最初の ${SHOW} 個までを示します。`, {}, [listPanel()]); break; }
    }
    return {steps, result: {multiples: out.join(" ") + (total > BigInt(out.length) ? " …" : ""), count: s(total)},
      raw: `${total} ${out.join(" ")}`};
  }

  // ================================ integer_partitions ================================
  function integerPartitions(inp) {
    const n = Number(int(inp, "n", 0n, 60n, "n（図では 0〜60）")), limit = Number(int(inp, "limit", 1n, 60n, "列挙する個数"));
    const {steps, emit} = recorder();
    const dp = range(0, n + 1).map(i => (i ? 0n : 1n));
    const dpPanel = hot => ({...strip("dp[total]（使える部分の大きさ ≤ part）", dp.map(s), {hot}), cols: Math.min(n + 1, 16)});
    emit("integer_partition_count：準備", `dp[0] = 1 から始め、part = 1, 2, …, n の順に「part を何個でも使ってよい」個数を dp[total] += dp[total − part] で足し込みます（硬貨の両替と同じ）。`, {}, [dpPanel([0])]);
    for (let part = 1; part <= n; ++part) {
      for (let total = part; total <= n; ++total) dp[total] += dp[total - part];
      if (part <= 12 || part === n) emit(`part = ${part} を使えるようにする`, `dp[total] += dp[total − ${part}]（total = ${part}〜${n}）。dp[${n}] = ${dp[n]}。`, {[`dp[${n}]`]: dp[n]}, [dpPanel([n])]);
    }
    const count = dp[n];
    const parts = n ? [n] : [], seen = [];
    const partsPanel = (hot = []) => strip("parts（非増加）", parts.map(s), {hot, empty: "空の分割（n = 0）"});
    const list = () => table("visit した分割", ["番号", "分割"], seen.map((p, i) => [s(i + 1), p]), {hot: H.last(seen)});
    let returned = null;
    for (;;) {
      seen.push(parts.length ? parts.join("+") : "（空）");
      const cont = seen.length < limit;
      emit(`visit：${seen[seen.length - 1]}`, `${seen.length} 個目の分割です。${cont ? "" : `callback が false を返したので、enumerate_integer_partitions は false を返して止まります。`}`, {visited: seen.length}, [partsPanel(), list()]);
      if (!cont) { returned = false; break; }
      let remainder = 0;
      while (parts.length && parts[parts.length - 1] === 1) { parts.pop(); ++remainder; }
      if (!parts.length) { returned = true; emit("終わり", "末尾の 1 を外したら空になったので、すべての分割を列挙し終えました（true を返します）。", {}, [partsPanel(), list()]); break; }
      --parts[parts.length - 1]; ++remainder;
      const from = parts.length - 1, cap = parts[from];
      while (remainder > cap) { parts.push(cap); remainder -= cap; }
      parts.push(remainder);
      if (seen.length <= 12) emit("次の分割を作る", `末尾の 1 をすべて外し（その合計を remainder に）、残りの最後の部分を 1 減らして remainder に足します。remainder を、その部分 ${cap} を超えないように ${cap} ずつ後ろに並べ、余りを最後に置きます。辞書順で 1 つ前（降順）の分割です。`,
        {}, [partsPanel(range(from, parts.length))]);
    }
    return {steps, result: {count: s(count), partitions: seen.join(" | "), returned: s(returned)}, raw: `${count} ${returned ? 1 : 0} ${seen.join(" ")}`};
  }

  // ================================ set_partitions ================================
  function partitionBlocks(rgs) {
    const blocks = [];
    rgs.forEach((b, i) => {
      if (b < 0 || b > blocks.length) raise("invalid_argument", `rgs[${i}] = ${b} は 0〜${blocks.length} でなければなりません（invalid restricted-growth string）`);
      if (b === blocks.length) blocks.push([]);
      blocks[b].push(i);
    });
    return blocks;
  }
  const blockText = bs => bs.map(b => `{${b.join(",")}}`).join("") || "{}";
  function setPartitions(inp) {
    const n = Number(int(inp, "n", 0n, 9n, "n（図では 0〜9）")), limit = Number(int(inp, "limit", 1n, 60n, "列挙する個数"));
    const given = ints(inp, "rgs", {min: 0, max: 12, lo: -100n, hi: 100n, name: "partition_blocks に渡す列"}).map(Number);
    const {steps, emit} = recorder();
    const st = range(0, n + 1).map(i => (i ? 0n : 1n));
    const stPanel = () => strip("stirling[blocks]（S(size, blocks)）", st.map(s));
    emit("set_partition_count：準備", "第 2 種 Stirling 数 S(size, blocks) を 1 行ずつ更新します：S(size, b) = S(size − 1, b)·b + S(size − 1, b − 1)（新しい要素を既存の b 個のどれかに入れるか、1 人で新しいブロックを作るか）。Bell 数は行の和です。",
      {}, [stPanel()]);
    for (let size = 1; size <= n; ++size) {
      for (let b = size; b; --b) st[b] = st[b] * BigInt(b) + st[b - 1];
      st[0] = 0n;
      emit(`size = ${size}`, `blocks を大きい方から更新します（同じ配列を上書きするため）。和は ${st.reduce((x, y) => x + y, 0n)}。`, {}, [stPanel()]);
    }
    const count = st.reduce((x, y) => x + y, 0n);
    const rgs = range(0, n).map(() => 0), prefix = range(0, n).map(() => 0), seen = [];
    const rgsPanel = (hot = []) => strip("rgs（制限成長列：rgs[i] ≤ max(rgs[0..i−1]) + 1）", rgs.map(s), {hot, empty: "空の集合"});
    const list = () => table("visit した分割", ["番号", "rgs", "ブロック"], seen.map((r, i) => [s(i + 1), r[0], r[1]]), {hot: H.last(seen)});
    let returned = null;
    for (;;) {
      seen.push([rgs.join("") || "（空）", blockText(partitionBlocks(rgs))]);
      const cont = seen.length < limit;
      emit(`visit：${seen[seen.length - 1][0]}`, `要素 i をブロック rgs[i] に入れる分割 ${seen[seen.length - 1][1]}。${cont ? "" : "callback が false を返したので、false を返して止まります。"}`, {visited: seen.length}, [rgsPanel(), list()]);
      if (!cont) { returned = false; break; }
      let pos = n - 1;
      while (pos > 0 && rgs[pos] === prefix[pos - 1] + 1) --pos;
      if (pos <= 0) { returned = true; emit("終わり", "どの位置も増やせない（rgs[i] = max(手前) + 1 が続く）ので、すべて列挙しました（true を返します）。", {}, [rgsPanel(), list()]); break; }
      ++rgs[pos];
      prefix[pos] = Math.max(prefix[pos - 1], rgs[pos]);
      for (let i = pos + 1; i < n; ++i) { rgs[i] = 0; prefix[i] = prefix[pos]; }
      if (seen.length <= 15) emit("次の rgs", `後ろから、まだ増やせる位置（rgs[pos] ≤ max(rgs[0..pos−1])）を探すと pos = ${pos}。そこを 1 増やし、後ろを 0 に戻します（辞書順で次）。`, {pos}, [rgsPanel([pos])]);
    }
    const pb = attempt(() => blockText(partitionBlocks(given)));
    emit(`partition_blocks(${given.join(" ") || "空"})`, pb.ok ? `rgs を左から読み、新しい番号が出たらブロックを作ります：${pb.value}。` : `${pb.why}。`, {blocks: outcome(pb)},
      [strip("partition_blocks に渡した列", given.map(s), {empty: "空の列（ブロックなし）"})]);
    return {steps, result: {count: s(count), partitions: seen.map(r => r[0]).join(" "), returned: s(returned), blocks: outcome(pb)},
      raw: `${count} ${returned ? 1 : 0} ${seen.map(r => r[0] === "（空）" ? "-" : r[0]).join(" ")} ${pb.ok ? pb.value : pb.kind}`};
  }

  // ================================ special_integer_enumeration ================================
  function mirror(prefix, odd) {
    let value = prefix, tail = odd ? prefix / 10n : prefix;
    while (tail) {
      const digit = tail % 10n;
      if (value > (U64 - digit) / 10n) return null;
      value = value * 10n + digit; tail /= 10n;
    }
    return value;
  }
  function specialIntegers(inp) {
    const fn = inp.function;
    if (!["palindromes", "digits", "products"].includes(fn)) fail("関数を選んでください。");
    const first = int(inp, "first", 0n, U64, "first"), last = int(inp, "last", 0n, U64, "last"), limit = Number(int(inp, "limit", 1n, 200n, "列挙する個数"));
    const {steps, emit} = recorder(), out = [], log = [];
    let stoppedByVisit = false;
    const visit = v => { out.push(v); if (out.length >= limit) { stoppedByVisit = true; return false; } return true; };
    const outPanel = () => ({...strip("visit した値", out.slice(-40).map(s), {labels: out.slice(-40).map((_, i) => Math.max(0, out.length - 40) + i), hot: out.length ? [Math.min(out.length, 40) - 1] : [], empty: "まだありません。"}), cols: 10});
    const logPanel = cols => table("探索の記録", cols, log.slice(-30), {hot: log.length ? [Math.min(log.length, 30) - 1] : [], empty: "まだありません。"});
    let returned = true;
    if (fn === "palindromes") {
      if (first > last) raise("invalid_argument", "first > last です（reversed integer range）");
      emit("enumerate_palindromic_integers", `[${first}, ${last}) の 10 進の回文を昇順に列挙します（0 を含む）。長さ L ごとに、前半 ⌈L/2⌉ 桁の prefix を鏡写しにした値を作ります。鏡写しは prefix について増加なので、first 以上になる最初の prefix を二分探索で見つけ、そこから last 未満の間だけ進みます。`,
        {}, [outPanel(), logPanel(["長さ", "prefix の範囲", "最初の prefix", "出した個数"])]);
      if (first !== last) {
        let power = 1n, quiet = false;
        outer: for (let length = 1; length <= 20; ++length) {
          if (length % 2 === 1) power *= 10n;
          let lo = length === 1 ? 0n : power / 10n, hi = power;
          const lo0 = lo;
          while (lo < hi) {
            const mid = lo + (hi - lo) / 2n, v = mirror(mid, length % 2 !== 0);
            if (v === null || v >= first) hi = mid; else lo = mid + 1n;
          }
          const before = out.length;
          let ended = false;
          for (let p = lo; p < power; ++p) {
            const v = mirror(p, length % 2 !== 0);
            if (v === null || v >= last) { ended = true; break; }
            if (!visit(v)) { returned = false; log.push([s(length), `${lo0}〜${power - 1n}`, s(lo), s(out.length - before)]); break outer; }
          }
          if (out.length > before || (lo < power && !quiet)) {
            if (out.length === before) quiet = true;
            log.push([s(length), `${lo0}〜${power - 1n}`, lo < power ? s(lo) : "なし", s(out.length - before)]);
            emit(`長さ ${length}`, `prefix は ${lo0}〜${power - 1n}（${(length + 1) >> 1} 桁）。二分探索で、鏡写しが first = ${first} 以上になる最初の prefix は ${lo < power ? lo : "なし"}。${out.length - before} 個を出しました${ended ? "（last 以上になったので、この長さは終わり）" : ""}。`,
              {}, [outPanel(), logPanel(["長さ", "prefix の範囲", "最初の prefix", "出した個数"])]);
            if (quiet) emit("残りの長さ", `長さ ${length} の最初の回文がもう last 以上なので、これより長い回文（長さ 20 まで調べます）も何も出しません。`, {}, [outPanel()]);
          }
        }
      }
    } else if (fn === "digits") {
      const digits0 = ints(inp, "digits", {min: 0, max: 10, lo: -100n, hi: 100n, name: "使える数字"}).map(Number);
      if (first > last) raise("invalid_argument", "first > last です（reversed integer range）");
      for (const d of digits0) if (d < 0 || d > 9) raise("invalid_argument", `数字 ${d} は 0〜9 ではありません（invalid decimal digit）`);
      const digits = [...new Set(digits0)].sort((a, b) => a - b);
      emit("enumerate_digit_restricted_integers", `使える数字 {${digits.join(", ")}}（並べて重複を除く）だけで書ける [${first}, ${last}) の整数を昇順に列挙します。先頭の 0 は作りません（0 は数字 0 が使えるときだけ）。桁数ごとに、上の桁から深さ優先で数字を付け、「この prefix で始まる数の範囲」が [first, last − 1] と交わらない枝は打ち切ります。`,
        {}, [outPanel(), logPanel(["prefix", "残りの桁", "判定"])]);
      const upper = last - 1n, powers = range(0, 20).map(i => 10n ** BigInt(i));
      const go = () => {
        if (first === last || !digits.length) return true;
        if (first === 0n && digits[0] === 0 && !visit(0n)) return false;
        const walk = (prefix, remaining) => {
          if (prefix < first / powers[remaining] || prefix > upper / powers[remaining]) { if (log.length < 400) log.push([s(prefix), s(remaining), "範囲の外なので打ち切り"]); return true; }
          if (remaining === 0) { log.push([s(prefix), "0", "visit"]); return visit(prefix); }
          for (const digit of digits) {
            const d = BigInt(digit);
            if (d > upper || prefix > (upper - d) / 10n) break;
            if (!walk(prefix * 10n + d, remaining - 1)) return false;
          }
          return true;
        };
        for (let length = 1; length <= 20 && powers[length - 1] <= upper; ++length) {
          const before = out.length;
          for (const digit of digits) if (digit !== 0 && !walk(BigInt(digit), length - 1)) return false;
          emit(`${length} 桁`, `${length} 桁の数を上の桁から作りました（${out.length - before} 個）。`, {}, [outPanel(), logPanel(["prefix", "残りの桁", "判定"])]);
        }
        return true;
      };
      returned = go();
    } else {
      const factors0 = ints(inp, "factors", {min: 0, max: 8, lo: 0n, hi: U64, name: "因数"});
      for (const f of factors0) if (f < 2n) raise("invalid_argument", `因数 ${f} は 2 以上でなければなりません（product factor must be >= 2）`);
      let factors = [...new Set(factors0.map(String))].map(BigInt).sort((a, b) => (a < b ? -1 : a > b ? 1 : 0));
      const go = () => {
        emit("enumerate_generated_products", `因数 {${factors.join(", ")}} の積で作れる [1, ${last}) の数を、重複なく昇順に列挙します（1 は空の積）。各因数 f について「次の候補 next[f] = sequence[index[f]]·f」を持ち、最小の候補を出して、その値を候補にしていた因数をすべて進めます（ハミング数の作り方）。`,
          {}, [outPanel()]);
        if (last <= 1n) return true;
        if (!visit(1n)) return false;
        factors = factors.filter(f => f < last);
        if (!factors.length) return true;
        const sequence = [1n], next = [...factors], index = factors.map(() => 0);
        const tab = () => table("因数ごとの候補", ["因数 f", "index[f]", "next[f]"], factors.map((f, i) => [s(f), s(index[i]), next[i] === last ? "last（もう無い）" : s(next[i])]));
        for (;;) {
          const value = next.reduce((a, b) => (b < a ? b : a));
          if (value === last) return true;
          sequence.push(value);
          if (!visit(value)) return false;
          const moved = [];
          factors.forEach((f, i) => {
            if (next[i] !== value) return;
            const x = sequence[++index[i]];
            next[i] = x > (last - 1n) / f ? last : x * f;
            moved.push(s(f));
          });
          if (out.length <= 20) emit(`visit(${value})`, `候補の最小値 ${value} を出し、それを候補にしていた因数 ${moved.join(", ")} を進めます（積が last を超えるなら last にして使わない）。`, {}, [outPanel(), tab()]);
        }
      };
      returned = go();
    }
    emit("結果", `${out.length} 個を visit しました${stoppedByVisit ? `。callback が false を返したので false を返します` : `。すべて列挙し終えたので true を返します`}：${out.join(" ")}。`, {}, [outPanel()]);
    return {steps, result: {values: out.join(" "), returned: s(returned)}, raw: `${returned ? 1 : 0} ${out.join(" ")}`};
  }

  // ================================ permutation ================================
  function validPerm(p) {
    const seen = p.map(() => false);
    for (const x of p) { if (x < 0 || x >= p.length || seen[x]) return false; seen[x] = true; }
    return true;
  }
  function cyclesOf(p) {
    const seen = p.map(() => false), cycles = [];
    for (let i = 0; i < p.length; ++i) if (!seen[i]) { const c = []; for (let x = i; !seen[x]; x = p[x]) { seen[x] = true; c.push(x); } cycles.push(c); }
    return cycles;
  }
  function permutation(inp) {
    const p = ints(inp, "p", {min: 0, max: 16, lo: -100n, hi: 100n, name: "p"}).map(Number), q = ints(inp, "q", {min: 0, max: 16, lo: -100n, hi: 100n, name: "q"}).map(Number);
    const e = int(inp, "exponent", -(1n << 63n), (1n << 63n) - 1n, "指数 e");
    if (!validPerm(p)) raise("invalid_argument", "p は 0〜n − 1 の並べ替えではありません（expected permutation of [0,n)）");
    const {steps, emit} = recorder(), res = {};
    const pStrip = (hot = []) => strip("p（i → p[i]）", p.map(s), {hot});
    const cycles = cyclesOf(p);
    emit("入力", `p = (${p.join(" ")})。i を p[i] に移す写像として扱います。`, {}, [pStrip()]);
    cycles.forEach((c, k) => emit(`permutation_cycles：巡回 ${k + 1}`, `まだ見ていない最小の ${c[0]} から p をたどると ${[...c, c[0]].join(" → ")}（長さ ${c.length}）。`, {}, [pStrip(c)]));
    res.cycles = cycles.map(c => `(${c.join(" ")})`).join("") || "（なし）";
    res.sign = (p.length - cycles.length) % 2 ? -1 : 1;
    emit("permutation_sign", `互換の個数の偶奇は (n − 巡回の個数) = ${p.length} − ${cycles.length} = ${p.length - cycles.length} の偶奇なので、符号は ${res.sign}。`, {sign: res.sign}, [pStrip()]);
    const inv = p.map(() => 0);
    p.forEach((x, i) => { inv[x] = i; });
    res.inverse = inv.join(" ");
    emit("permutation_inverse", `result[p[i]] = i。p で i が移る先 p[i] から i に戻す写像です：(${res.inverse})。`, {}, [pStrip(), strip("p の逆", inv.map(s))]);
    const comp = attempt(() => {
      if (!validPerm(q)) raise("invalid_argument", "q は 0〜n − 1 の並べ替えではありません（expected permutation of [0,n)）");
      if (q.length !== p.length) raise("invalid_argument", `p と q の長さ（${p.length} と ${q.length}）が違います（permutation size mismatch）`);
      return q.map(x => p[x]);
    });
    res.compose = outcome(comp, r => r.join(" "));
    emit("permutation_compose(p, q)", comp.ok ? `result[i] = p[q[i]]（先に q、次に p を適用）：(${res.compose})。` : `${comp.why}。`, {},
      [pStrip(), strip("q", q.map(s), {empty: "空"}), ...(comp.ok ? [strip("p ∘ q", comp.value.map(s))] : [])]);
    const pw = p.map(() => 0), prow = [];
    for (const c of cycles) {
      const L = BigInt(c.length);
      let shift = e % L;
      if (shift < 0n) shift += L;
      c.forEach((x, i) => { pw[x] = c[(i + Number(shift)) % c.length]; });
      prow.push([`(${c.join(" ")})`, s(c.length), `${e} mod ${c.length} = ${shift}`]);
    }
    res.power = pw.join(" ");
    emit(`permutation_power(p, ${e})`, "p を e 回適用した置換。巡回ごとに e を長さで割った余り（負なら長さを足す）だけ進めればよいので、e が大きくても負でも O(n) です。", {},
      [table("巡回ごとのずらし", ["巡回", "長さ", "ずらす量"], prow), strip(`p^${e}`, pw.map(s), {empty: "空"})]);
    return {steps, result: {cycles: res.cycles, sign: s(res.sign), inverse: res.inverse, compose: res.compose, power: res.power},
      raw: `${res.sign} [${res.inverse}] [${comp.ok ? res.compose : comp.kind}] [${res.power}] ${cycles.map(c => c.join(",")).join("|")}`};
  }

  // ================================ permutation_rank ================================
  function factorials(n) {
    if (n < 0 || n > 20) raise("invalid_argument", `順列の長さ ${n} は 0〜20 でなければなりません（permutation size must be 0..20）`);
    const f = [1n];
    for (let i = 1; i <= n; ++i) f.push(f[i - 1] * BigInt(i));
    return f;
  }
  function permutationRank(inp) {
    const n = Number(int(inp, "n", -5n, 25n, "n")), rank = int(inp, "rank", 0n, U64, "rank");
    const pText = text(inp, "p", {max: 100, name: "p"}).trim();
    const {steps, emit} = recorder(), res = {};
    const un = attempt(() => {
      const f = factorials(n);
      if (rank >= f[n]) raise("out_of_range", `rank = ${rank} が n! = ${f[n]} 以上です（permutation rank）`);
      const left = range(0, n), p = [];
      let r = rank;
      const rows = [];
      const panel = hot => [strip("まだ使っていない値（Fenwick 木で個数を持つ）", left.map(s), {hot, empty: "すべて使いました。"}), table("unrank の記録", ["i", "k = rank / i!", "rank % i!", "k 番目に小さい残り"], rows, {hot: H.last(rows)})];
      emit(`permutation_unrank(${n}, ${rank})：準備`, `0〜${n} の階乗 ${f.join(", ")} を求めます（20! < 2^64）。辞書順で rank 番目の順列は、先頭から「残りの中で k 番目に小さい値」（k = rank / (残りの長さ − 1)!）を選べば作れます。`, {}, panel([]));
      for (let i = n - 1; i >= 0; --i) {
        const k = Number(r / f[i]);
        r %= f[i];
        const x = left[k];
        rows.push([s(i), s(k), s(r), s(x)]);
        emit(`${n - i} 番目の値`, `k = ${k}（残りの順列は ${i}! = ${f[i]} 通りずつのまとまり）。残りの値の ${k} 番目（0 始まり）は ${x}。Fenwick 木の lower_bound(k + 1) で探します。`, {}, panel([k]));
        left.splice(k, 1);
        p.push(x);
      }
      return p;
    });
    res.unrank = outcome(un, p => p.join(" ") || "（空）");
    if (!un.ok) emit(`permutation_unrank(${n}, ${rank})`, `${un.why}。`, {}, [vars("permutation_unrank", [["n", s(n)], ["rank", s(rank)], ["結果", un.kind]])]);
    const p = pText ? ints(inp, "p", {min: 0, max: 22, lo: -100n, hi: 100n, name: "p"}).map(Number) : un.ok ? un.value : null;
    const rk = p === null ? null : attempt(() => {
      const m = p.length, f = factorials(m), used = range(0, m).map(() => false), rows = [];
      let result = 0n;
      const panel = hot => [strip("p", p.map(s), {hot}), table("rank の記録", ["i", "p[i]", "残りで p[i] より小さい個数", "× (n − 1 − i)!", "累計"], rows, {hot: H.last(rows)})];
      emit(`permutation_rank(${p.join(" ") || "空"})：準備`, "先頭から順に「まだ使っていない値のうち p[i] より小さいものの個数」c を数え、c·(n − 1 − i)! を足します（unrank の逆）。", {}, panel([]));
      for (let i = 0; i < m; ++i) {
        if (p[i] < 0 || p[i] >= m || used[p[i]]) raise("invalid_argument", `p[${i}] = ${p[i]} は範囲外か、すでに使われています（not a permutation）`);
        let c = 0;
        for (let x = 0; x < p[i]; ++x) if (!used[x]) ++c;
        result += BigInt(c) * f[m - 1 - i];
        used[p[i]] = true;
        rows.push([s(i), s(p[i]), s(c), s(f[m - 1 - i]), s(result)]);
        emit(`i = ${i}`, `p[${i}] = ${p[i]} より小さい未使用の値は ${c} 個（Fenwick 木の sum）。${c}·${f[m - 1 - i]} を足して ${result}。`, {rank: result}, panel([i]));
      }
      return result;
    });
    res.rank = rk === null ? "（unrank が失敗したので p がありません）" : outcome(rk);
    if (rk && !rk.ok) emit("permutation_rank", `${rk.why}。`, {}, [vars("permutation_rank", [["p", p ? p.join(" ") || "（空）" : "—"], ["結果", rk.kind]])]);
    return {steps, result: {unrank: s(res.unrank), rank: s(res.rank)}, raw: `[${un.ok ? un.value.join(" ") : un.kind}] ${rk === null ? "-" : rk.ok ? rk.value : rk.kind}`};
  }

  // ================================ parentheses ================================
  function balanced(t) {
    let depth = 0;
    for (const c of t) {
      if (c === "(") ++depth;
      else if (c === ")" && depth) --depth;
      else return false;
    }
    return depth === 0;
  }
  function parentheses(inp) {
    const pairs = Number(int(inp, "pairs", 0n, 12n, "括弧の組の数（図では 0〜12）"));
    const rankT = String(inp.rank === undefined ? "" : inp.rank).trim();
    if (!/^[-+]?\d+$/.test(rankT) || rankT.length > 40) fail("rank は 40 桁までの整数にしてください。");
    const rank = BigInt(rankT.replace(/^\+/, ""));
    const given = text(inp, "text", {max: 40, name: "括弧列"}).trim();
    const {steps, emit} = recorder(), res = {};
    const ways = range(0, pairs + 1).map(() => range(0, pairs + 1).map(() => 0n));
    for (let c = 0; c <= pairs; ++c) ways[0][c] = 1n;
    for (let o = 1; o <= pairs; ++o) for (let c = o; c <= pairs; ++c) ways[o][c] = ways[o - 1][c] + (c > o ? ways[o][c - 1] : 0n);
    const count = ways[pairs][pairs];
    const waysGrid = hot => grid("ways[残りの開き][残りの閉じ]（その状態から完成させる方法の数）", ways.map(r => r.map(s)), {rowLabels: range(0, pairs + 1).map(o => `開き ${o}`), colLabels: range(0, pairs + 1).map(c => `閉じ ${c}`), hot});
    emit(`ParenthesesTable(${pairs})`, `ways[open][close] = 「( をあと open 個、) をあと close 個置いて正しい括弧列にする方法の数」（close ≥ open のときだけ 0 でない）。ways[0][close] = 1、ways[open][close] = ways[open − 1][close]（( を置く）+ ways[open][close − 1]（) を置く、close > open のとき）。count() = ways[${pairs}][${pairs}] = ${count}（Catalan 数）。`,
      {count}, [waysGrid([[pairs, pairs]])]);
    res.count = count;
    const un = attempt(() => {
      if (rank < 0n || rank >= count) raise("out_of_range", `rank = ${rank} は 0〜count − 1 = ${count - 1n} の外です（parentheses rank）`);
      let r = rank, open = pairs, close = pairs, out = "";
      const path = [[open, close]];
      while (close) {
        const startsOpen = open ? ways[open - 1][close] : 0n;
        const choose = r < startsOpen;
        const was = r;
        if (choose) { out += "("; --open; } else { r -= startsOpen; out += ")"; --close; }
        path.push([open, close]);
        emit(`unrank：${out.length} 文字目`, `( で始まる続き方は ways[${open + (choose ? 1 : 0)} − 1][${close + (choose ? 0 : 1)}] = ${startsOpen} 通り。rank = ${was} ${choose ? `< ${startsOpen} なので ( を置きます` : `≥ ${startsOpen} なので ) を置き、rank から ${startsOpen} を引いて ${r}`}。ここまで「${out}」。`,
          {}, [waysGrid(path)]);
      }
      return out;
    });
    res.unrank = outcome(un);
    if (!un.ok) emit(`unrank(${rank})`, `${un.why}。`, {}, [waysGrid([])]);
    const t = given || (un.ok ? un.value : null);
    const rk = t === null ? null : attempt(() => {
      if (t.length !== pairs * 2 || !balanced(t)) raise("invalid_argument", `「${t}」は ${pairs} 組の正しい括弧列ではありません（invalid parentheses word）`);
      let result = 0n, open = pairs, close = pairs;
      const path = [[open, close]];
      for (const c of t) {
        if (c === "(") --open;
        else { if (open) result += ways[open - 1][close]; --close; }
        path.push([open, close]);
      }
      emit(`rank("${t}")`, `左から読み、) を置いた所では「そこに ( を置いていたら」の数 ways[open − 1][close] を足します（unrank の逆）。rank = ${result}。`, {rank: result}, [waysGrid(path)]);
      return result;
    });
    res.rank = rk === null ? "（括弧列がありません）" : outcome(rk);
    const tr = t === null ? null : attempt(() => {
      if (!balanced(t)) raise("invalid_argument", `「${t}」は正しい括弧列ではありません（unbalanced parentheses）`);
      const children = [[]], path = [0];
      for (const c of t) {
        if (c === "(") { const v = children.length; children.push([]); children[path[path.length - 1]].push(v); path.push(v); } else path.pop();
      }
      return children;
    });
    let back = null;
    if (tr && tr.ok) {
      const ch = tr.value;
      let out = "";
      const walk = v => { for (const w of ch[v]) { out += "("; walk(w); out += ")"; } };
      walk(0);
      back = out;
      emit("parentheses_to_tree・tree_to_parentheses", `( で新しい頂点を今の頂点の子として作って下り、) で親に戻ります（根 0 は括弧で囲みません。1 組の括弧が 1 本の辺）。頂点 ${ch.length} 個の順序木です。tree_to_parentheses で戻すと「${back}」。`,
        {size: ch.length}, [table("順序木（子の並び）", ["頂点", "子"], ch.map((c, v) => [s(v), c.join(", ") || "—"]))]);
    } else if (tr) emit("parentheses_to_tree", `${tr.why}。`, {}, [vars("parentheses_to_tree", [["括弧列", t || "（空）"], ["結果", tr.kind]])]);
    res.tree = tr === null ? "—" : tr.ok ? tr.value.map((c, v) => `${v}:[${c.join(",")}]`).join(" ") : tr.kind;
    res.round_trip = back === null ? "—" : back || "（空）";
    return {steps, result: {count: s(count), unrank: s(res.unrank), rank: s(res.rank), tree: res.tree, round_trip: res.round_trip},
      raw: `${count} ${un.ok ? un.value || "-" : un.kind} ${rk === null ? "-" : rk.ok ? rk.value : rk.kind} ${tr === null ? "-" : tr.ok ? tr.value.length : tr.kind} ${back === null ? "-" : back || "-"}`};
  }

  const MODELS = {bit_operations: bitOperations, gray_code: grayCode, subset_pairs: subsetPairs, multiple_enumeration: multipleEnumeration, integer_partitions: integerPartitions,
    set_partitions: setPartitions, special_integer_enumeration: specialIntegers, permutation, permutation_rank: permutationRank, parentheses};
  const api = {MODES: Object.keys(MODELS), run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.BUEnumeration = api;
})(typeof window !== "undefined" ? window : globalThis);
