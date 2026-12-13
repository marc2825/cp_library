/* 基本ユーティリティ：ハッシュ・メモリ・入出力の 6 件。seed を明示するハッシュ（SeededHash）・ハッシュ表（HashMap）・
 * 集合と多重集合のハッシュ（CollectionHash）・Arena・グリッドの道具（grid.hpp と grid_bfs）・高速入出力（FastScanner・FastPrinter）。
 * どれも C++ と同じ手順を BigInt で再現する（SplitMix64・線形探索の位置・strtod と printf の丸め）。
 *   BUMemory.run(id, input) → {steps, result, raw}
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("./common_model.js") : root.BUCommon;
  const LD = node ? require("../numerical_analysis/long_double.js") : root.LongDouble;
  const {H, int, ints, text, raise, attempt, guard, readOps, opText} = C;
  const {fail, recorder, table, vars, strip, grid, range} = H;
  const s = x => String(x);
  const M64 = (1n << 64n) - 1n, GAMMA = 0x9e3779b97f4a7c15n;
  const I64_MIN = -(1n << 63n), I64_MAX = (1n << 63n) - 1n;
  const hex = x => "0x" + x.toString(16).padStart(16, "0");
  const short = (v, n = 8) => { const t = s(v); return t.length > n ? t.slice(0, n - 1) + "…" : t; };
  const bitlen = x => (x === 0n ? 0 : x.toString(2).length);

  // SplitMix64 の 1 回（Random(x)() と同じ）。途中の値も返す
  function splitmix(x) {
    const z0 = (x + GAMMA) & M64;
    const z1 = ((z0 ^ (z0 >> 30n)) * 0xbf58476d1ce4e5b9n) & M64;
    const z2 = ((z1 ^ (z1 >> 27n)) * 0x94d049bb133111ebn) & M64;
    return {x, z0, z1, z2, out: z2 ^ (z2 >> 31n)};
  }
  const mix = x => splitmix(x).out;
  const mixPanel = m => vars("最後の mix(x)（SplitMix64 の 1 回 = Random(x)()）", m ? [
    ["x", hex(m.x)], ["z = x + 0x9e3779b97f4a7c15", hex(m.z0)], ["z = (z ^ (z >> 30)) · 0xbf58476d1ce4e5b9", hex(m.z1)],
    ["z = (z ^ (z >> 27)) · 0x94d049bb133111eb", hex(m.z2)], ["z ^ (z >> 31)", hex(m.out)]] : [], {empty: "まだ mix を呼んでいません。"});

  // ================================ seeded_hash ================================
  // キーの書き方：整数（long long・unsigned long long）・'c'（char）・"abc"（std::string）・true / false・
  // i128(…)・u128(…)（__int128）・( … )（tuple・pair・array）・[ … ]（vector）
  function parseKey(src, name) {
    let i = 0, nodes = 0;
    const ws = () => { while (i < src.length && /\s/.test(src[i])) ++i; };
    const bad = what => fail(`${name}の ${i + 1} 文字目：${what}`);
    const count = k => { nodes += k; if (nodes > 48) fail(`${name}の要素（文字列の文字を含む）は 48 個までにしてください。`); };
    function value(depth) {
      if (depth > 6) bad("入れ子は 6 段までにしてください。");
      count(1);
      ws();
      const c = src[i], rest = src.slice(i);
      if (c === "(" || c === "[") {
        const close = c === "(" ? ")" : "]", items = [];
        ++i; ws();
        if (src[i] === close) ++i;
        else for (;;) {
          items.push(value(depth + 1)); ws();
          if (src[i] === ",") { ++i; continue; }
          if (src[i] === close) { ++i; break; }
          bad(`「,」か「${close}」が要ります。`);
        }
        const x = {kind: c === "(" ? "tuple" : "seq", items};
        if (x.kind === "seq" && items.some(y => !sameType(typeOf(y), typeOf(items[0])))) fail(`${name}：[ ] の要素は同じ型にしてください（C++ の vector）。`);
        return x;
      }
      if (c === '"') {
        const j = src.indexOf('"', i + 1);
        if (j < 0) bad("文字列を「\"」で閉じてください。");
        const t = src.slice(i + 1, j);
        if (/[^ -~]/.test(t)) bad("文字列は ASCII の印字可能な文字にしてください。");
        count(t.length);
        i = j + 1;
        return {kind: "str", text: t, items: [...t].map(ch => ({kind: "char", code: ch.charCodeAt(0)}))};
      }
      if (c === "'") {
        if (src[i + 2] !== "'" || !/^[ -~]$/.test(src[i + 1] || "")) bad("文字は 'a' のように 1 文字を「'」で囲んでください。");
        const code = src.charCodeAt(i + 1);
        i += 3;
        return {kind: "char", code};
      }
      let m = /^(i128|u128)\(\s*([-+]?\d+)\s*\)/.exec(rest);
      if (m) {
        const v = BigInt(m[2].replace(/^\+/, "")), lo = m[1] === "i128" ? -(1n << 127n) : 0n, hi = m[1] === "i128" ? (1n << 127n) - 1n : (1n << 128n) - 1n;
        if (v < lo || v > hi) bad(`${m[1]} の値は ${C.bound(lo)}〜${C.bound(hi)} にしてください。`);
        i += m[0].length;
        return {kind: m[1], v};
      }
      m = /^(true|false)\b/.exec(rest);
      if (m) { i += m[0].length; return {kind: "bool", v: m[1] === "true" ? 1n : 0n}; }
      m = /^[-+]?\d+/.exec(rest);
      if (!m) bad("値が読めません（整数・'文字'・\"文字列\"・true・( )・[ ]・i128(…)）。");
      const v = BigInt(m[0].replace(/^\+/, ""));
      if (v < I64_MIN || v > M64) bad("整数は −2^63〜2^64 − 1（long long か unsigned long long）にしてください。それより大きい値は i128(…)・u128(…) で書きます。");
      i += m[0].length;
      return {kind: "int", v};
    }
    ws();
    if (i >= src.length) fail(`${name}が空です。`);
    const v = value(0);
    ws();
    if (i < src.length) bad("余分な文字があります。");
    return v;
  }
  function typeOf(x) {
    if (x.kind === "int") return "int";
    if (x.kind === "tuple") return `(${x.items.map(typeOf).join(",")})`;
    if (x.kind === "seq") return `[${x.items.length ? typeOf(x.items[0]) : "?"}]`;
    return x.kind;
  }
  function sameType(a, b) { // "?"（空の vector の要素）はどの型とも合う
    if (a === b) return true;
    const pa = [], pb = [];
    const tok = t => t.match(/\?|[a-z0-9]+|[()[\],]/g);
    const ta = tok(a), tb = tok(b);
    if (!ta || !tb) return false;
    let x = 0, y = 0;
    const skip = (arr, k) => { // arr[k] から 1 つの型を読み飛ばす
      if (arr[k] === "(" || arr[k] === "[") { let d = 0; do { if (arr[k] === "(" || arr[k] === "[") ++d; else if (arr[k] === ")" || arr[k] === "]") --d; ++k; } while (d > 0); return k; }
      return k + 1;
    };
    while (x < ta.length && y < tb.length) {
      if (ta[x] === "?") { x += 1; y = skip(tb, y); pa.push(1); continue; }
      if (tb[y] === "?") { y += 1; x = skip(ta, x); pb.push(1); continue; }
      if (ta[x] !== tb[y]) return false;
      ++x; ++y;
    }
    return x === ta.length && y === tb.length;
  }
  const render = (x, max = 40) => {
    const r = x => (x.kind === "int" || x.kind === "bool" ? (x.kind === "bool" ? (x.v ? "true" : "false") : s(x.v)) : x.kind === "char" ? `'${String.fromCharCode(x.code)}'`
      : x.kind === "str" ? `"${x.text}"` : x.kind === "i128" || x.kind === "u128" ? `${x.kind}(${x.v})` : x.kind === "tuple" ? `(${x.items.map(r).join(", ")})` : `[${x.items.map(r).join(", ")}]`);
    const t = r(x);
    return t.length > max ? t.slice(0, max - 1) + "…" : t;
  };
  const TYPE_TEXT = {int: "整数", bool: "bool", char: "char（unsigned char に直す）", i128: "__int128", u128: "unsigned __int128", str: "std::string（char の列）", tuple: "tuple（pair・array も）", seq: "列（vector など）"};

  function seededHash(inp) {
    const seed = int(inp, "seed", 0n, M64, "seed");
    const key = parseKey(text(inp, "key", {max: 300, name: "キー"}), "キー");
    const key2Text = text(inp, "key2", {max: 300, name: "比べるキー"}).trim();
    const seed2 = key2Text ? int(inp, "seed2", 0n, M64, "比べる seed") : null;
    const key2 = key2Text ? parseKey(key2Text, "比べるキー") : null;
    const {steps, emit} = recorder();
    let rows = [], last = null;
    const panels = () => [table("hash64 の計算（後ろの 24 行）", ["部分", "計算", "値（16 進）"], rows.slice(-24), {hot: rows.length ? [Math.min(rows.length, 24) - 1] : [], empty: "まだありません。"}), mixPanel(last)];
    const M = x => { last = splitmix(x); return last.out; };
    function hash(x, sd, inString) {
      const r = render(x);
      if (x.kind === "int" || x.kind === "bool" || x.kind === "char") {
        const u = x.kind === "char" ? BigInt(x.code) : x.v & M64, h = M(u ^ sd);
        rows.push([r, x.kind === "char" ? `mix(${x.code} ^ seed)` : x.v < 0n ? `mix((${x.v} + 2^64) ^ seed)` : `mix(${short(u, 20)} ^ seed)`, hex(h)]);
        if (!inString) emit(`${r}：${TYPE_TEXT[x.kind]}`, x.kind === "char" ? `char は unsigned char（${x.code}）に直してから、seed と XOR して mix します。整数 ${x.code} と同じハッシュ値です。`
          : x.v < 0n ? `uint64_t に直す（負の数は 2^64 を足した値になる）と ${hex(u)}。seed と XOR して mix します。int でも long long でも同じ値です。` : `uint64_t に直した ${hex(u)} を seed と XOR して mix します。`, {}, panels());
        return h;
      }
      if (x.kind === "i128" || x.kind === "u128") {
        const bits = x.v & ((1n << 128n) - 1n), lo = bits & M64, hi = bits >> 64n, a = M(lo ^ sd), h = M(a ^ hi);
        rows.push([r, `mix(mix(下位 ^ seed) ^ 上位)`, hex(h)]);
        emit(`${r}：128 ビット`, `下位 64 ビット ${hex(lo)} を seed と XOR して mix し、その結果と上位 64 ビット ${hex(hi)} を XOR してもう一度 mix します。小さな値でも 64 ビット整数とは違うハッシュ値になります。`, {}, panels());
        return h;
      }
      const tuple = x.kind === "tuple", tag = tuple ? 0x7465706c65n : 0x736571n;
      let state = M(sd ^ tag);
      rows.push([`${r} の開始`, `mix(seed ^ ${tuple ? "0x7465706c65" : "0x736571"})`, hex(state)]);
      if (x.kind !== "str") emit(`${r}：${TYPE_TEXT[x.kind]}`, tuple ? "tuple・pair・array（tuple_size を持つ型）は、seed と定数 0x7465706c65 を mix した値から始めます。std::array も tuple として扱うので、同じ要素の vector とは別のハッシュ値になります。"
        : "列（begin・end を持つ型）は、seed と定数 0x736571 を mix した値から始めます。", {}, panels());
      x.items.forEach((y, k) => {
        const child = hash(y, sd, inString || x.kind === "str");
        state = M(state ^ child);
        rows.push([`  ${r} に要素 ${k} を混ぜる`, "mix(state ^ hash(要素))", hex(state)]);
        if (x.kind !== "str" && !inString) emit(`要素 ${k} を混ぜる`, "状態に要素のハッシュ値を XOR して mix します。順番に混ぜるので、要素を入れ替えるとハッシュ値が変わります。", {}, panels());
      });
      const h = M(state ^ BigInt(x.items.length));
      rows.push([r, `mix(state ^ ${x.items.length})（${tuple ? "要素数" : "長さ"}）`, hex(h)]);
      if (!inString) emit(`${r} の完成`, `最後に${tuple ? "要素数" : "長さ"} ${x.items.length} を XOR して mix します。${x.kind === "str" ? "文字列は char の列なので、各文字を unsigned char の整数としてハッシュし、順に混ぜています（同じ並びの vector<int> と同じ値）。" : "空の列や、末尾の要素が違う列を区別できます。"}`, {}, panels());
      return h;
    }
    emit("SeededHash(seed)", `seed = ${seed}（${hex(seed)}）。状態を持たず、同じ seed なら同じキーにいつも同じ値を返します。mix(x) は SplitMix64 の 1 回で、暗号用ではありません。`, {}, panels());
    const h1 = hash(key, seed, false);
    let h2 = null;
    if (key2) {
      rows = [];
      emit("比べる SeededHash(seed)", `seed = ${seed2} で、もう 1 つのキー ${render(key2)} のハッシュ値を求めます。`, {}, panels());
      h2 = hash(key2, seed2, false);
      rows = [[render(key), `seed ${seed}`, hex(h1)], [render(key2), `seed ${seed2}`, hex(h2)]];
      emit(h1 === h2 ? "同じハッシュ値" : "違うハッシュ値", h1 === h2 ? (seed === seed2 && render(key, 1e9) === render(key2, 1e9) ? "同じ seed・同じキーなので、いつでも同じ値です（C++ の使用例の hash と replay）。" : "seed かキーが違うのに同じ値です。char と同じ値の整数、std::string と同じ並びの整数の列などは、同じハッシュ値になります。")
        : "seed かキーが違うので、ハッシュ値も（ほぼ確実に）違います。", {}, [table("2 つのハッシュ値", ["キー", "seed", "hash64"], rows, {hot: [0, 1]})]);
    }
    return {steps, result: {seed: s(seed), hash: `${h1}（${hex(h1)}）`, hash2: h2 === null ? "（なし）" : `${h2}（${hex(h2)}）`, equal: h2 === null ? "（なし）" : h1 === h2 ? "true" : "false"},
      raw: `${seed} ${h1} ${h2 === null ? "-" : h2} ${h2 === null ? "-" : h1 === h2 ? 1 : 0}`};
  }

  // ================================ hash_map ================================
  function hashMap(inp) {
    if (inp.hash !== "seeded" && inp.hash !== "std") fail("ハッシュ関数を選んでください。");
    const seeded = inp.hash === "seeded", seed = seeded ? int(inp, "seed", 0n, M64, "seed") : 0n;
    const ops = readOps(inp, {set: 2, try_emplace: 2, insert_or_assign: 2, find: 1, at: 1, erase: 1, contains: 1, reserve: 1, rehash: 1, clear: 0}, 24, I64_MIN, I64_MAX);
    for (const o of ops) {
      if (o[0] === "reserve" && (o[1] < 0n || o[1] > 32n)) fail(`${opText(o)}：図では reserve は 0〜32 にしてください。`);
      if (o[0] === "rehash" && (o[1] < 0n || o[1] > 64n)) fail(`${opText(o)}：図では rehash は 0〜64 にしてください。`);
    }
    const hashOf = k => (seeded ? mix((k & M64) ^ seed) : k & M64);
    let slots = [], size = 0, used = 0;
    const out = [], {steps, emit} = recorder();
    const fresh = n => range(0, n).map(() => ({e: null, h: 0n, d: false}));
    const fig = (hot = [], path = [], k = null) => {
      const n = slots.length, h = k === null ? null : hashOf(k);
      return [{...strip(`枠（容量 ${n}、生きている要素 ${size}）`, slots.map(q => (q.e ? `${short(q.e.k)}:${short(q.e.v)}` : q.d ? "削除済み" : "")),
        {labels: range(0, n), hot, states: slots.map(q => (!q.e && q.d ? "outside" : "")), empty: "まだ枠がありません（容量 0）。"}), cols: Math.min(Math.max(n, 1), 16)},
      table("探した枠（この操作）", ["枠", "中身", "判定"], path.map(([at, why]) => [s(at), slots[at] && slots[at].e ? `${slots[at].e.k}:${slots[at].e.v}` : slots[at] && slots[at].d ? "削除済み" : "空き", why]),
        {hot: path.length ? [path.length - 1] : [], empty: "探していません。"}),
      vars("状態", [["size()（生きている要素）", s(size)], ["使用中の枠（生きている + 削除済み）", s(used)], ["capacity()", s(n)],
        ...(h === null ? [] : [[`hash(${k})`, hex(h)], ["最初に見る枠 hash & (capacity − 1)", n ? s(Number(h & BigInt(n - 1))) : "（枠なし）"]])])];
    };
    function locate(k, h, path) {
      if (!slots.length) return -1;
      const n = slots.length;
      let at = Number(h & BigInt(n - 1));
      for (let seen = 0; seen < n; ++seen) {
        const q = slots[at];
        if (q.e) {
          if (q.h === h && q.e.k === k) { path.push([at, "キーが一致"]); return at; }
          path.push([at, q.h === h ? "ハッシュ値は同じでキーが違う → 次へ" : "別のキー → 次へ"]);
        } else if (!q.d) { path.push([at, "空き → キーはない"]); return -1; }
        else path.push([at, "削除済み → 探し続ける"]);
        at = (at + 1) & (n - 1);
      }
      return -1;
    }
    const vacancy = (arr, h) => { const n = arr.length; let at = Number(h & BigInt(n - 1)); while (arr[at].e) at = (at + 1) & (n - 1); return at; };
    function rehash(req) {
      let count = 8;
      while (count < req || count / 2 < size) count *= 2;
      const next = fresh(count);
      for (const o of slots) if (o.e) { const at = vacancy(next, o.h); next[at].e = {...o.e}; next[at].h = o.h; }
      slots = next; used = size;
      return count;
    }
    function prepare() {
      if (!slots.length) return `枠がないので rehash(8) で 8 個の枠を作り、`;
      if (size === slots.length / 2) return `生きている要素が容量の半分（${size}）なので rehash(${slots.length * 2}) で倍にし、`;
      if (used >= slots.length - Math.floor(slots.length / 4)) return `削除済みを含む使用中の枠が容量の 3/4 以上（${used}）なので、同じ容量で rehash(${slots.length}) して削除済みを掃除し、`;
      return "";
    }
    function tryEmplace(k, v, path) {
      const h = hashOf(k), old = locate(k, h, path);
      if (old >= 0) return {at: old, inserted: false, why: ""};
      const why = prepare();
      if (!slots.length) rehash(8);
      else if (size === slots.length / 2) rehash(slots.length * 2);
      else if (used >= slots.length - Math.floor(slots.length / 4)) rehash(slots.length);
      const at = vacancy(slots, h), q = slots[at];
      q.e = {k, v};
      if (!q.d) ++used;
      q.d = false; q.h = h; ++size;
      return {at, inserted: true, why};
    }
    const find = (k, path) => locate(k, hashOf(k), path);
    emit(`HashMap<long long, long long>(${seeded ? `SeededHash(${seed})` : "std::hash"})`, `開番地法（線形探索）のハッシュ表です。キー k は hash(k) & (容量 − 1) の枠から右へ探します。消した枠には「削除済み」の印を残し、後ろにある要素への道を切らないようにします。生きている要素は容量の半分までに保ちます。${seeded ? "" : "std::hash<long long> は libstdc++ ではキーそのものなので、容量の倍数だけ違うキーはすべて同じ枠から探し始めます（ぶつかる）。"}`,
      {}, fig());
    for (const o of ops) {
      const [name, a, b] = o, path = [];
      const r = attempt(() => {
        if (name === "set") {
          const t = tryEmplace(a, 0n, path);
          slots[t.at].e.v = b;
          return {hot: [t.at], text: t.inserted ? `operator[] はキーがないので、${t.why}空きの枠 ${t.at} に値 0 で入れます。それから値を ${b} にします。` : `キーは枠 ${t.at} にあるので、値を ${b} に書き換えます。`};
        }
        if (name === "try_emplace") {
          const t = tryEmplace(a, b, path), v = slots[t.at].e.v;
          return {hot: [t.at], ans: `${v},${t.inserted ? 1 : 0}`, text: t.inserted ? `キーがないので、${t.why}空きの枠 ${t.at}（削除済みの枠も使える）に入れます。{&値, true} を返します。` : `キーは枠 ${t.at} にあるので何も変えず、{&値（${v}）, false} を返します。`};
        }
        if (name === "insert_or_assign") {
          const at = find(a, path);
          if (at >= 0) { slots[at].e.v = b; return {hot: [at], ans: `${b},0`, text: `キーは枠 ${at} にあるので値を ${b} に書き換え、false を返します。`}; }
          const t = tryEmplace(a, b, []);
          return {hot: [t.at], ans: `${b},1`, text: `キーがないので、${t.why}空きの枠 ${t.at} に入れ、true を返します。`};
        }
        if (name === "find" || name === "contains" || name === "at") {
          const at = find(a, path);
          if (name === "at" && at < 0) raise("out_of_range", `キー ${a} がありません（HashMap key not found）`);
          const v = at >= 0 ? slots[at].e.v : null;
          return {hot: at >= 0 ? [at] : [], ans: name === "contains" ? (at >= 0 ? "1" : "0") : at >= 0 ? s(v) : "null",
            text: at >= 0 ? `枠 ${at} で見つかりました（値 ${v}）。` : name === "find" ? "見つからないので nullptr を返します。" : "見つからないので false を返します。"};
        }
        if (name === "erase") {
          const at = find(a, path);
          if (at < 0) return {hot: [], ans: "0", text: "キーがないので false を返します。"};
          slots[at].e = null; slots[at].d = true; --size;
          return {hot: [at], ans: "1", text: `枠 ${at} の要素を消し、「削除済み」の印を残します（使用中の枠の数 ${used} は減りません）。true を返します。`};
        }
        if (name === "reserve") {
          const n = Number(a);
          if (n <= slots.length / 2) return {hot: [], text: `${n} 個は今の容量 ${slots.length} の半分以内なので、何もしません。`};
          const c = rehash(2 * n);
          return {hot: [], text: `rehash(${2 * n}) で容量を ${c} にします。生きている要素だけを新しい枠に入れ直すので、削除済みの印は消えます。`};
        }
        if (name === "rehash") {
          const c = rehash(Number(a));
          return {hot: [], text: `8 から倍にしていき、${a} 以上かつ size の 2 倍以上になる最小の容量 ${c} にします。生きている要素を枠の順に入れ直します。`};
        }
        for (const q of slots) { q.e = null; q.d = false; }
        size = used = 0;
        return {hot: [], text: "すべての要素と削除済みの印を消します。容量はそのままです。"};
      });
      if (r.ok && r.value.ans !== undefined) out.push(r.value.ans);
      if (!r.ok) out.push(r.kind);
      emit(opText(o), r.ok ? r.value.text : `${r.why}。`, {}, fig(r.ok ? r.value.hot : [], path, name === "clear" || name === "reserve" || name === "rehash" ? null : a));
    }
    const each = slots.filter(q => q.e).map(q => `${q.e.k}:${q.e.v}`);
    return {steps, result: {answers: out.join(" ") || "（なし）", for_each: each.join(" ") || "（空）", size: s(size), capacity: s(slots.length)},
      raw: `${out.join(" ")} | ${each.join(" ")} | ${size} ${slots.length}`};
  }

  // ================================ collection_hash ================================
  function collectionHash(inp) {
    if (inp.kind !== "multiset" && inp.kind !== "set") fail("集合か多重集合かを選んでください。");
    const multi = inp.kind === "multiset", seed = int(inp, "seed", 0n, M64, "seed"), seed2 = seed ^ GAMMA;
    const defs = {insert: 1, erase: 1, count: 1, size: 0, distinct_size: 0, clear: 0};
    const opsA = readOps(inp, defs, 16, I64_MIN, I64_MAX, "ops_a"), opsB = readOps(inp, defs, 16, I64_MIN, I64_MAX, "ops_b");
    const h1 = k => mix((k & M64) ^ seed), h2 = k => mix((k & M64) ^ seed2);
    const make = name => ({name, counts: new Map(), size: 0n, a: 0n, b: 0n, out: []});
    const A = make("a"), B = make("b"), {steps, emit} = recorder();
    const sorted = c => [...c.counts.entries()].map(([k, n]) => [BigInt(k), n]).sort((x, y) => (x[0] < y[0] ? -1 : x[0] > y[0] ? 1 : 0));
    const fp = c => [seed, c.size, c.a, c.b];
    const fig = (cur, hotKey = null) => [A, B].flatMap(c => [
      table(`${c.name} の中身（std::map）`, ["キー", "個数", "h1 = hash(キー)", "h2 = hash'(キー)"], sorted(c).map(([k, n]) => [s(k), s(n), hex(h1(k)), hex(h2(k))]),
        {hot: c === cur && hotKey !== null ? [sorted(c).findIndex(([k]) => k === hotKey)].filter(x => x >= 0) : [], empty: "空"}),
      vars(`${c.name}.fingerprint()`, [["seed", s(seed)], ["size", s(c.size)], ["first（h1 の" + (multi ? "和 mod 2^64）" : "XOR）"), hex(c.a)], ["second（h2 の" + (multi ? "和 mod 2^64）" : "XOR）"), hex(c.b)]])]);
    emit(`${multi ? "MultisetHash" : "SetHash"}<long long>(${seed}) を 2 つ`, `ハッシュ関数を 2 つ使います：h1 は SeededHash(${seed})、h2 は SeededHash(seed ^ 0x9e3779b97f4a7c15)。${multi ? "多重集合は要素ごとの値を mod 2^64 で足し（消すときは引き）、" : "集合は要素ごとの値を XOR し、"}入れた順番によらない fingerprint = {seed, size, first, second} を作ります。個数は std::map で数えます（同じ要素の 2 回目の insert を${multi ? "数える" : "断る"}ため）。`, {}, fig(null));
    for (const [c, ops] of [[A, opsA], [B, opsB]]) for (const o of ops) {
      const [name, k] = o, key = k === undefined ? null : s(k);
      let msg;
      if (name === "insert") {
        if (!multi && c.counts.has(key)) { c.out.push("0"); msg = `${k} はもう入っているので何もせず false を返します（集合）。`; }
        else {
          c.counts.set(key, (c.counts.get(key) || 0n) + 1n); ++c.size;
          if (multi) { c.a = (c.a + h1(k)) & M64; c.b = (c.b + h2(k)) & M64; } else { c.a ^= h1(k); c.b ^= h2(k); }
          c.out.push("1"); msg = `${k} を入れて true。first に h1(${k}) = ${hex(h1(k))} を${multi ? "足し" : "XOR し"}、second に h2(${k}) を${multi ? "足し" : "XOR し"}ます。`;
        }
      } else if (name === "erase") {
        if (!c.counts.has(key)) { c.out.push("0"); msg = `${k} は入っていないので false を返します。`; }
        else {
          if (multi) { c.a = (c.a - h1(k)) & M64; c.b = (c.b - h2(k)) & M64; } else { c.a ^= h1(k); c.b ^= h2(k); }
          --c.size;
          const n = c.counts.get(key) - 1n;
          if (n === 0n) c.counts.delete(key); else c.counts.set(key, n);
          c.out.push("1"); msg = `${k} を 1 つ消して true。${multi ? "first から h1(k) を引き（mod 2^64）、second から h2(k) を引きます" : "もう一度 XOR すると元に戻ります"}。`;
        }
      } else if (name === "count") { const n = c.counts.get(key) || 0n; c.out.push(s(n)); msg = `${k} は ${n} 個です。`; }
      else if (name === "size") { c.out.push(s(c.size)); msg = `重複も数えて ${c.size} 個です。`; }
      else if (name === "distinct_size") { c.out.push(s(c.counts.size)); msg = `違う値は ${c.counts.size} 種類です。`; }
      else { c.counts.clear(); c.size = c.a = c.b = 0n; msg = "空にします（fingerprint は {seed, 0, 0, 0}）。"; }
      emit(`${c.name}.${opText(o)}`, msg, {}, fig(c, k === undefined ? null : k));
    }
    const eq = fp(A).every((v, i) => v === fp(B)[i]);
    emit(`a.fingerprint() ${eq ? "==" : "!="} b.fingerprint()`, eq ? "seed・size・first・second がすべて等しいので、2 つの" + (multi ? "多重集合" : "集合") + "は（ほぼ確実に）同じです。入れた順番や、途中の insert と erase の組は関係ありません。"
      : "どこかが違うので、2 つは違う中身です（fingerprint が違えば必ず違う。等しいときだけ確率的な判定です）。", {}, fig(null));
    return {steps, result: {answers_a: A.out.join(" ") || "（なし）", answers_b: B.out.join(" ") || "（なし）", fingerprint_a: `{${seed}, ${A.size}, ${hex(A.a)}, ${hex(A.b)}}`, fingerprint_b: `{${seed}, ${B.size}, ${hex(B.a)}, ${hex(B.b)}}`, equal: eq ? "true" : "false"},
      raw: `${A.out.join(" ")} | ${B.out.join(" ")} | ${fp(A).join(" ")} | ${fp(B).join(" ")} | ${eq ? 1 : 0}`};
  }

  // ================================ arena ================================
  function arena(inp) {
    const Bsz = Number(int(inp, "block", 1n, 8n, "BlockSize"));
    const ops = readOps(inp, {emplace: 2, get: 1, size: 0, capacity: 0, clear: 0}, 24, -(1n << 31n), (1n << 31n) - 1n);
    const nodes = [], out = [], {steps, emit} = recorder();
    let blocks = 0;
    const fig = (hot = -1) => {
      const depth = [];
      nodes.forEach((q, i) => { depth[i] = q.p < 0 ? 0 : depth[q.p] + 1; });
      return [grid(`ブロック（行）とスロット（列）：BlockSize = ${Bsz}`, range(0, blocks).map(b => range(0, Bsz).map(j => (b * Bsz + j < nodes.length ? `${b * Bsz + j}:${nodes[b * Bsz + j].v}` : ""))),
        {rowLabels: range(0, blocks).map(b => `block ${b}`), colLabels: range(0, Bsz), hot: hot >= 0 ? [[Math.floor(hot / Bsz), hot % Bsz]] : [], empty: "ブロックがありません（capacity 0）。"}),
      {title: "previous のつながり（ID と value）", geo: {free: true, points: nodes.map((q, i) => ({x: i, y: -depth[i], label: s(i), sub: s(q.v), state: i === hot ? "now" : ""})),
        segments: nodes.map((q, i) => (q.p < 0 ? null : {x1: i, y1: -depth[i], x2: q.p, y2: -depth[q.p], state: i === hot ? "now" : ""})).filter(Boolean), empty: "ノードがありません。"}},
      vars("状態", [["size()", s(nodes.length)], ["capacity()", s(blocks * Bsz)], ["ブロックの数", s(blocks)]])];
    };
    emit(`Arena<Node, ${Bsz}>`, `Node = {int value; size_t previous}。${Bsz} 個ずつのブロックを必要になったときに 1 つずつ確保し、ノードを置いた場所は clear まで動かしません。vector と違って再確保で動かないので、ID も参照（ポインタ）も最後まで使えます。`, {}, fig());
    for (const o of ops) {
      const [name, a, b] = o;
      if (name === "emplace" && !(b === -1n || (b >= 0n && b < BigInt(nodes.length)))) fail(`${opText(o)}：図では previous は −1（nil）か、今ある ID にしてください。`);
      if (name === "get" && a < 0n) fail(`${opText(o)}：ID は 0 以上です（size_t）。`);
      const r = attempt(() => {
        if (name === "emplace") {
          const id = nodes.length, grew = id === blocks * Bsz;
          if (grew) ++blocks;
          nodes.push({v: a, p: Number(b)});
          return {hot: id, ans: s(id), text: `${grew ? `空きがないので ${Bsz} 個分のブロック ${blocks - 1} を確保し、` : ""}ブロック ${Math.floor(id / Bsz)} のスロット ${id % Bsz} に Node{${a}, ${b < 0n ? "nil" : b}} を作ります。ID ${id} を返します。前に置いたノードは動きません。`};
        }
        if (name === "get") {
          const id = Number(a);
          if (a >= BigInt(nodes.length)) raise("out_of_range", `ID ${a} は size ${nodes.length} 以上です（Arena id out of range）`);
          return {hot: id, ans: s(nodes[id].v), text: `ID ${id} はブロック ${Math.floor(id / Bsz)} のスロット ${id % Bsz}（置いたときと同じ場所）。value = ${nodes[id].v}、previous = ${nodes[id].p < 0 ? "nil" : nodes[id].p}。`};
        }
        if (name === "size") return {hot: -1, ans: s(nodes.length), text: `size() = ${nodes.length}。`};
        if (name === "capacity") return {hot: -1, ans: s(blocks * Bsz), text: `capacity() = ブロックの数 × ${Bsz} = ${blocks * Bsz}。`};
        nodes.length = 0; blocks = 0;
        return {hot: -1, text: "後ろのノードから順にデストラクタを呼び、ブロックをすべて解放します。今までの ID と参照は使えなくなります。"};
      });
      if (r.ok && r.value.ans !== undefined) out.push(r.value.ans);
      if (!r.ok) out.push(r.kind);
      emit(opText(o), r.ok ? r.value.text : `${r.why}。`, {}, fig(r.ok ? r.value.hot : -1));
    }
    return {steps, result: {answers: out.join(" ") || "（なし）", size: s(nodes.length), capacity: s(blocks * Bsz)}, raw: `${out.join(" ")} | ${nodes.length} ${blocks * Bsz}`};
  }

  // ================================ grid ================================
  const DIR4 = [[0, 1], [1, 0], [0, -1], [-1, 0]], DIR8 = [[0, 1], [1, 1], [1, 0], [1, -1], [0, -1], [-1, -1], [-1, 0], [-1, 1]];
  function gridMode(inp) {
    const src = text(inp, "grid", {max: 100, name: "グリッド"}).trim(), rows = src ? src.split(/[\s,]+/) : [];
    if (rows.length > 8) fail("グリッドは 8 行までにしてください。");
    rows.forEach((row, i) => { if (row.length > 8 || /[^!-~]/.test(row)) fail(`${i + 1} 行目：各行は 8 文字までの ASCII 文字（空白と「,」以外）にしてください。`); });
    const op = inp.operation;
    if (!["rotate", "transpose", "bfs"].includes(op)) fail("操作を選んでください。");
    const turns = op === "rotate" ? int(inp, "turns", -(10n ** 9n), 10n ** 9n, "turns") : 0n;
    const r = Number(int(inp, "row", -100n, 100n, "行 r")), c = Number(int(inp, "col", -100n, 100n, "列 c"));
    const eight = inp.neighbors === "8";
    if (op === "bfs" && eight) fail("grid_bfs は上下左右（4 近傍）だけです。近傍は 4 を選んでください。");
    const {steps, emit} = recorder();
    const h = rows.length, w = h ? rows[0].length : 0;
    const cells = g => g.map(row => [...row]);
    if (rows.some(row => row.length !== w)) raise("invalid_argument", "行の長さがそろっていません（ragged grid）");
    const contains = (y, x, hh = h, ww = w) => y >= 0 && y < hh && x >= 0 && x < ww;
    const nb = attempt(() => {
      if (!contains(r, c)) raise("out_of_range", `(${r}, ${c}) はグリッドの外です（grid coordinate out of range）`);
      return (eight ? DIR8 : DIR4).map(([dr, dc]) => [r + dr, c + dc]).filter(([y, x]) => contains(y, x));
    });
    const gridPanel = (title, g, hot = []) => grid(title, cells(g), {hot, empty: "空のグリッドです。"});
    emit(`grid_shape(grid) = ${h} × ${w}`, `行の数 ${h}、列の数 ${w}（すべての行が同じ長さか確かめます）。座標は (行, 列)。neighbors${eight ? 8 : 4}(${r}, ${c}) は${eight ? "右から時計回りに 8 方向" : "右・下・左・上の順"}に見て、グリッドの外を除きます。`
      + (nb.ok ? `結果は ${nb.value.length} 個：${nb.value.map(([y, x]) => `(${y}, ${x})`).join("、") || "なし"}。` : `(${r}, ${c}) が外なので out_of_range を投げます。`), {}, [gridPanel("grid", rows, nb.ok ? nb.value : [])]);
    let outRows = null, dist = null, opErr = null;
    if (op === "rotate" || op === "transpose") {
      const transpose = g => { const hh = g.length, ww = hh ? g[0].length : 0; return range(0, ww).map(x => range(0, hh).map(y => g[y][x]).join("")); };
      let g = rows.slice();
      if (op === "transpose") {
        g = transpose(g);
        emit("grid_transpose", `result[c][r] = grid[r][c]。${h} × ${w} から ${w} × ${h} になります。`, {}, [gridPanel("grid", rows), gridPanel("転置", g)]);
      } else {
        const t = Number(((turns % 4n) + 4n) % 4n);
        emit(`turns = ${turns} → ${t} 回`, `(turns % 4 + 4) % 4 で 0〜3 回にします（負なら反時計回り）。時計回りの 90 度の回転は「転置して各行を反転」です。`, {}, [gridPanel("grid", rows)]);
        for (let k = 0; k < t; ++k) {
          g = transpose(g);
          emit(`${k + 1} 回目：転置`, "行と列を入れ替えます。", {}, [gridPanel("grid", rows), gridPanel("いまの盤面", g)]);
          g = g.map(row => [...row].reverse().join(""));
          emit(`${k + 1} 回目：各行を反転`, "各行を左右反転すると、時計回りに 90 度回したことになります。", {}, [gridPanel("grid", rows), gridPanel("いまの盤面", g)]);
        }
      }
      outRows = g;
    } else {
      const res = attempt(() => {
        const d = range(0, h).map(() => range(0, w).map(() => -1));
        if (w === 0) return {d, note: "列がないので、空の距離表を返します。"};
        if (!contains(r, c)) raise("out_of_range", `始点 (${r}, ${c}) がグリッドの外です（grid BFS source out of range）`);
        if (rows[r][c] === "#") return {d, note: "始点が壁「#」なので、すべて −1 のまま返します。"};
        const show = (title, detail, cur, queue) => emit(title, detail, {}, [grid("距離 dist（−1 は未到達）", d.map((row, y) => row.map((v, x) => (rows[y][x] === "#" ? "#" : s(v)))), {hot: cur ? [cur] : []}),
          strip("キュー（先頭から）", queue.map(([y, x]) => `(${y},${x})`), {empty: "空"})]);
        d[r][c] = 0;
        let queue = [[r, c]];
        show("始点", `dist[${r}][${c}] = 0 にしてキューに入れます。「#」は通れません。`, [r, c], queue);
        while (queue.length) {
          const [y, x] = queue[0];
          queue = queue.slice(1);
          const added = [];
          for (const [dr, dc] of DIR4) {
            const ny = y + dr, nx = x + dc;
            if (!contains(ny, nx) || d[ny][nx] !== -1 || rows[ny][nx] === "#") continue;
            d[ny][nx] = d[y][x] + 1; queue.push([ny, nx]); added.push([ny, nx]);
          }
          show(`(${y}, ${x}) を取り出す`, `距離 ${d[y][x]}。右・下・左・上のうち、まだ来ていない通れるマス ${added.map(([a, b]) => `(${a}, ${b})`).join("、") || "（なし）"} を距離 ${d[y][x] + 1} にしてキューに入れます。`, [y, x], queue);
        }
        return {d, note: ""};
      });
      if (res.ok) {
        dist = res.value.d;
        if (res.value.note) emit("grid_bfs", res.value.note, {}, [grid("距離 dist", dist.map(row => row.map(s)), {empty: "空のグリッドです。"})]);
      } else opErr = res;
    }
    if (opErr) emit("grid_bfs", `${opErr.why}。`, {}, [gridPanel("grid", rows)]);
    const nbText = nb.ok ? nb.value.map(([y, x]) => `(${y}, ${x})`).join(" ") || "（なし）" : nb.kind;
    const res = op === "bfs" ? (opErr ? opErr.kind : dist.map(row => row.join(" ")).join(" / ") || "（空）") : outRows.join(" / ") || "（空）";
    const rawRes = op === "bfs" ? (opErr ? opErr.kind : dist.map(row => row.join(",")).join("/")) : outRows.join("/");
    return {steps, result: {neighbors: nbText, count: nb.ok ? s(nb.value.length) : nb.kind, result: res},
      raw: `${nb.ok ? nb.value.map(([y, x]) => `${y}:${x}`).join(" ") : nb.kind} | ${rawRes}`};
  }

  // ================================ fast_io ================================
  const INT_TYPES = {int8: [8, true], uint8: [8, false], int16: [16, true], uint16: [16, false], int32: [32, true], uint32: [32, false],
    int64: [64, true], uint64: [64, false], int128: [128, true], uint128: [128, false]};
  const C_TYPE = {int8: "int8_t", uint8: "uint8_t", int16: "int16_t", uint16: "uint16_t", int32: "int", uint32: "unsigned", int64: "long long", uint64: "unsigned long long",
    int128: "__int128", uint128: "unsigned __int128", char: "char", string: "std::string", double: "double"};
  const rhe = (a, b) => { const m = a / b, r = a - m * b; return {m: 2n * r > b || (2n * r === b && (m & 1n)) ? m + 1n : m, exact: r === 0n}; };
  // strtod と同じ：10 進の字句 → double（最近接偶数丸め）。errno = ERANGE か非有限なら out_of_range
  function strtod(tok) {
    if (/^[+-]?0[xX]/.test(tok)) fail(`「${tok}」：16 進の浮動小数点数は図では扱いません。`);
    if (/^[+-]?(inf|infinity|nan)$/i.test(tok) || /^[+-]?nan\([0-9A-Za-z_]*\)$/i.test(tok)) raise("out_of_range", `「${tok}」は ∞ か NaN なので有限の値ではありません（floating token out of range）`);
    const m = /^([+-]?)(\d+\.?\d*|\.\d+)(?:[eE]([+-]?\d+))?$/.exec(tok);
    if (!m) raise("invalid_argument", `「${tok}」は最後まで浮動小数点数として読めません（strtod が途中で止まる：invalid floating token）`);
    const neg = m[1] === "-", [ip, fp = ""] = m[2].split("."), digits = (ip + fp).replace(/^0+/, "");
    if (!digits) return {neg, m: 0n, e: 0};
    const e10 = Number(m[3] || 0) - fp.length, top = e10 + digits.length;
    if (top > 330) raise("out_of_range", `「${tok}」は double の最大値を超えます（strtod が ERANGE）`);
    if (top < -340) raise("out_of_range", `「${tok}」は小さすぎて 0 に丸められます（strtod が ERANGE）`);
    const N = e10 >= 0 ? BigInt(digits) * 10n ** BigInt(e10) : BigInt(digits), D = e10 >= 0 ? 1n : 10n ** BigInt(-e10);
    const scaled = e => (e >= 0 ? [N, D << BigInt(e)] : [N << BigInt(-e), D]);
    let e = bitlen(N) - bitlen(D) - 52;
    for (;;) { const [a, b] = scaled(e), q = a / b; if (q < (1n << 52n)) --e; else if (q >= (1n << 53n)) ++e; else break; }
    let {m: mant, exact} = rhe(...scaled(e)), eu = e;
    if (mant === 1n << 53n) { mant = 1n << 52n; ++eu; }
    if (eu + 52 > 1023) raise("out_of_range", `「${tok}」は double の最大値を超えます（strtod が ERANGE）`);
    if (e < -1074) {
      ({m: mant, exact} = rhe(...scaled(-1074)));
      eu = -1074;
      if (!exact) raise("out_of_range", `「${tok}」は正規化数の最小値 2^−1022 より小さく、正確に表せません（strtod が ERANGE）`);
    }
    return {neg, m: mant, e: eu};
  }
  const toLD = d => (d.m === 0n ? LD.zero(d.neg) : d.e >= 0 ? LD.fromRational((d.neg ? -1n : 1n) * (d.m << BigInt(d.e))) : LD.fromRational((d.neg ? -1n : 1n) * d.m, 1n << BigInt(-d.e)));
  function fixed(x, digits) { // printf("%.*Lf")
    const [n, den] = x.m === 0n ? [0n, 1n] : LD.rational(LD.abs(x)), {m} = rhe(n * 10n ** BigInt(digits), den);
    let t = s(m);
    if (digits > 0) { t = t.padStart(digits + 1, "0"); t = t.slice(0, -digits) + "." + t.slice(-digits); }
    return (x.neg ? "-" : "") + t;
  }
  const visible = ch => (ch === " " ? "␣" : ch === "\n" ? "↵" : ch === "\t" ? "⇥" : ch === "\r" ? "␍" : ch);
  function fastIO(inp) {
    const given = text(inp, "input", {max: 300, name: "入力"});
    let src = "";
    for (let i = 0; i < given.length; ++i) {
      const ch = given[i];
      if (ch === "\\") {
        const nx = given[++i];
        if (nx === "n") src += "\n"; else if (nx === "t") src += "\t"; else if (nx === "r") src += "\r"; else if (nx === "\\") src += "\\";
        else fail("入力の「\\」の後は n・t・r・\\ のどれかにしてください（改行は \\n と書きます）。");
      } else {
        if (!/^[ -~]$/.test(ch)) fail("入力は ASCII の印字可能な文字にしてください（改行は \\n、タブは \\t）。");
        src += ch;
      }
    }
    if (src.length > 120) fail("入力は 120 文字までにしてください。");
    const types = text(inp, "types", {max: 200, name: "読む型"}).trim().split(/[\s,]+/).filter(Boolean);
    if (!types.length || types.length > 12) fail("読む型は 1〜12 個にしてください。");
    types.forEach(t => { if (!C_TYPE[t]) fail(`型「${t}」は使えません（${Object.keys(C_TYPE).join("・")}）。`); });
    const fixedText = text(inp, "fixed", {max: 10, name: "write_fixed の桁数"}).trim();
    const digits = fixedText ? Number(int(inp, "fixed", 0n, 30n, "write_fixed の桁数")) : null;
    const layout = ints(inp, "layout", {min: 0, max: 12, lo: 1n, hi: 12n, name: "1 行に書く個数"}).map(Number);
    if (layout.reduce((a, b) => a + b, 0) > types.length) fail("1 行に書く個数の合計は、読む型の数以下にしてください。");
    const buf = {"4": 4, "8": 8, "16": 16, "65536": 65536}[inp.buffer];
    if (!buf) fail("バッファの大きさを選んでください。");
    const cols = buf > 64 ? 16 : buf;
    const {steps, emit} = recorder();
    let pos = 0;
    const vals = [];
    const peek = () => (pos < src.length ? src.charCodeAt(pos) : -1);
    const space = c => c >= 0 && c <= 32;
    const skip = () => { while (space(peek())) ++pos; return peek() !== -1; };
    const chunk = at => Math.floor(at / buf) + 1;
    const fig = (hot = []) => [{...strip(`ファイルの中身（1 行 = ${buf > 64 ? "16 文字。バッファは既定の 65536 バイトなので 1 回の read で全部入る" : `バッファ ${buf} バイト = read 1 回分`}）`, [...src].map(visible),
      {labels: range(0, src.length), hot, states: [...src].map((_, i) => (i < pos && !hot.includes(i) ? "outside" : "")), empty: "空のファイル"}), cols},
    table("読んだ値", ["#", "型", "字句", "値"], vals.map((v, k) => [s(k + 1), C_TYPE[v.t], v.tok, v.show]), {hot: vals.length ? [vals.length - 1] : [], empty: "まだありません。"})];
    emit(`FastScanner（BasicFastScanner<${buf}>）`, `ファイルの中身を ${buf} バイトずつバッファに読み（Linux では read(2)。届いた分だけ返るので対話型でも止まらない）、1 文字ずつ見ます。文字コード 0〜32（空白・改行・タブなど）は区切りです。`
      + `read(${types.map(t => C_TYPE[t]).join(", ")}) は左から順に読み、どれかが EOF で false なら残りは読みません。`, {}, fig());
    let status = "true";
    for (const t of types) {
      const r = attempt(() => {
        if (!skip()) return null;
        const at = pos;
        if (t === "char") { ++pos; return {tok: src[at], show: src[at], at, text: `空白を飛ばし、次の 1 文字「${visible(src[at])}」を読みます（数字でもそのまま 1 文字）。`}; }
        if (t === "string" || t === "double") {
          while (peek() !== -1 && !space(peek())) ++pos;
          const tok = src.slice(at, pos);
          if (t === "string") return {tok, show: tok, at, text: `空白の手前まで「${tok}」を読みます。`};
          const d = toLD(strtod(tok)), g = LD.g(d, 17);
          return {tok, show: g, ld: d, at, text: `字句「${tok}」を strtod で最も近い double ${g}（printf の %.17g）にします。最後まで読めない・∞・NaN・範囲外なら例外です。`};
        }
        const [bits, signed] = INT_TYPES[t];
        const neg = peek() === 45;
        if (neg || peek() === 43) ++pos;
        let limit = signed ? (1n << BigInt(bits - 1)) - 1n : (1n << BigInt(bits)) - 1n;
        if (signed && neg) ++limit;
        let mag = 0n, any = false, invalid = neg && !signed, overflow = false;
        while (peek() !== -1 && !space(peek())) {
          const ch = peek();
          ++pos;
          if (ch < 48 || ch > 57) { invalid = true; continue; }
          any = true;
          const dg = BigInt(ch - 48);
          if (mag > (limit - dg) / 10n) overflow = true;
          if (!overflow) mag = mag * 10n + dg;
        }
        const tok = src.slice(at, pos);
        if (!any || invalid) raise("invalid_argument", `字句「${tok}」は${neg && !signed ? "符号なしの型に「-」が付いています" : !any ? "数字がありません" : "数字以外の文字を含みます"}（invalid integer token。字句は最後まで読み進めます）`);
        if (overflow) raise("out_of_range", `字句「${tok}」は ${C_TYPE[t]} の範囲 ${signed ? C.bound(-(1n << BigInt(bits - 1))) : "0"}〜${C.bound(signed ? (1n << BigInt(bits - 1)) - 1n : (1n << BigInt(bits)) - 1n)} を超えます（integer token out of range）`);
        const v = neg && signed ? -mag : mag;
        return {tok, show: s(v), at, text: `符号を見てから、数字を 1 つずつ magnitude = magnitude·10 + 数字 で読みます。溢れそうなら（magnitude > (上限 − 数字) / 10）溢れの印を付けます。値は ${v}。`};
      });
      if (!r.ok) { status = r.kind; emit(`${C_TYPE[t]} を読む → 例外`, `${r.why}。例外は read の外へ出るので、残りの型は読みません。`, {}, fig(range(Math.max(0, pos - 1), pos))); break; }
      if (r.value === null) { status = "false"; emit(`${C_TYPE[t]} を読む → EOF`, "空白を飛ばすとファイルの終わり（EOF）なので false を返します。残りの型は読みません。", {}, fig()); break; }
      const v = r.value;
      vals.push({t, tok: v.tok, show: v.show, ld: v.ld});
      emit(`${C_TYPE[t]} を読む：${v.show}`, `${v.text}${chunk(v.at) !== chunk(pos - 1) ? `この字句は ${chunk(v.at)} 回目と ${chunk(pos - 1)} 回目の read にまたがりますが、位置だけを持つので続けて読めます。` : ""}`, {}, fig(range(v.at, pos)));
    }
    let echo = "";
    if (status === "true") {
      const groups = [];
      let k = 0;
      for (const n of layout) { groups.push(vals.slice(k, k + n)); k += n; }
      if (k < vals.length) groups.push(vals.slice(k));
      const lines = groups.map(gr => gr.map(v => (v.t === "double" ? (digits === null ? LD.g(v.ld, 17) : fixed(v.ld, digits)) : v.show)).join(" "));
      echo = lines.map(l => l + "\n").join("");
      emit("FastPrinter で書く", `読めたので、1 行に ${groups.map(gr => gr.length).join("・")} 個ずつ、空白で区切って書きます（writeln）。整数は 10 進、char と文字列はそのまま、double は${digits === null ? " write(x) = printf の %.17g（読み直すと同じ値に戻る桁数）" : ` write_fixed(x, ${digits}) = printf の %.${digits}Lf（小数点以下 ${digits} 桁、最近接偶数丸め）`}。`,
        {}, [table("出力（flush で書き出す）", ["行", "内容"], lines.map((l, i) => [s(i + 1), l]), {empty: "空"}), fig()[1]]);
    }
    return {steps, result: {values: vals.map(v => v.show).join(" ") || "（なし）", read: status, output: echo ? echo.replace(/\n$/, "").replace(/\n/g, " ⏎ ") : "（書かない）"},
      raw: `${vals.map(v => v.show).join(",")}|${status}|${echo.replace(/\n/g, "~")}`};
  }

  const MODELS = {seeded_hash: seededHash, hash_map: hashMap, collection_hash: collectionHash, arena, grid: gridMode, fast_io: fastIO};
  const api = {MODES: Object.keys(MODELS), MODELS, splitmix, parseKey, strtod, run(id, inp) {
    if (!MODELS[id]) fail("内部エラー：モードが分かりません。");
    return guard(MODELS[id])(inp);
  }};
  if (node) module.exports = api;
  else root.BUMemory = api;
})(typeof window !== "undefined" ? window : globalThis);
