/* 開発・検証ツール（development）の図解：デバッグ出力（debug）・対話の中継（interactive）・複数 seed の評価（benchmark）。
 *   DevRuntime.run(id, input) → {steps, result, raw}
 * debug は basic_utility/debug.hpp の debug_string と CP_DEBUG、interactive は tools/cp_tools/interactive.py の run_session、
 * benchmark は tools/cp_tools/benchmark.py の load_config・run_case・summarize を追う。
 * debug の文字列はバイト列（0〜255 の文字の JS 文字列）で持ち、表示するときだけ UTF-8 として読む。
 * interactive は実際のプロセスの代わりに「誰が何をしたか」の台本を順に再生する（時間は wait の行だけ進む）。
 * raw は検証用に、C++ / Python で同じ入力を実行した結果と同じ形に並べた文字列。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("../basic_utility/common_model.js") : root.BUCommon;
  const B = node ? require("./build_model.js") : root.DevBuild;
  const {H, int, text} = C;
  const {fail, recorder, table, vars} = H;
  const {pyRepr} = B;
  const s = x => String(x);
  const utf8 = t => String.fromCharCode(...new TextEncoder().encode(t));
  const shown = bytes => new TextDecoder("utf-8").decode(Uint8Array.from(bytes, c => c.charCodeAt(0)));

  // ================================ 浮動小数点数の表記 ================================
  // double の正確な値 = m × 2^exp（m は符号付きの BigInt）
  function decompose(x) {
    const dv = new DataView(new ArrayBuffer(8));
    dv.setFloat64(0, x);
    const hi = dv.getUint32(0), lo = dv.getUint32(4), e = (hi >>> 20) & 0x7ff;
    let m = (BigInt(hi & 0xfffff) << 32n) | BigInt(lo);
    if (e) m |= 1n << 52n;
    return {m: hi >>> 31 ? -m : m, exp: e ? e - 1075 : -1074};
  }
  // 正の double の正確な 10 進表記：digits × 10^pow
  function exactDecimal(x) {
    const {m, exp} = decompose(x);
    return exp >= 0 ? {digits: (m << BigInt(exp)).toString(), pow: 0} : {digits: (m * 5n ** BigInt(-exp)).toString(), pow: exp};
  }
  // 有効数字 p 桁に偶数丸め（printf と同じ）。X は先頭の桁の 10 の指数
  function roundSig(x, p) {
    const {digits, pow} = exactDecimal(x), X = digits.length - 1 + pow;
    if (digits.length <= p) return {d: digits.padEnd(p, "0"), X};
    let head = BigInt(digits.slice(0, p));
    const rest = digits.slice(p);
    if (rest[0] > "5" || (rest[0] === "5" && (/[1-9]/.test(rest.slice(1)) || head & 1n))) head += 1n;
    const d = head.toString();
    return d.length > p ? {d: d.slice(0, p), X: X + 1} : {d, X};
  }
  // operator<< の既定（%g、有効数字 6 桁）
  function formatG(v) {
    const x = v.value;
    if (Number.isNaN(x)) return v.negNaN ? "-nan" : "nan";
    if (!Number.isFinite(x)) return x < 0 ? "-inf" : "inf";
    if (x === 0) return Object.is(x, -0) ? "-0" : "0";
    const {d, X} = roundSig(Math.abs(x), 6), sign = x < 0 ? "-" : "";
    const trim = t => t.replace(/0+$/, "").replace(/\.$/, "");
    if (X < -4 || X >= 6) return `${sign}${trim(d[0] + "." + d.slice(1))}e${X < 0 ? "-" : "+"}${String(Math.abs(X)).padStart(2, "0")}`;
    return sign + (X >= 0 ? trim(d.slice(0, X + 1) + "." + d.slice(X + 1)) : trim("0." + "0".repeat(-X - 1) + d));
  }
  // Python の repr(float)
  function pyFloat(x) {
    if (Number.isNaN(x)) return "nan";
    if (!Number.isFinite(x)) return x < 0 ? "-inf" : "inf";
    if (x === 0) return Object.is(x, -0) ? "-0.0" : "0.0";
    const [mant, e] = x.toExponential().split("e"), exp = Number(e), digits = mant.replace("-", "").replace(".", ""), sign = x < 0 ? "-" : "";
    if (exp < -4 || exp >= 16) return `${sign}${digits[0]}${digits.length > 1 ? "." + digits.slice(1) : ""}e${exp < 0 ? "-" : "+"}${String(Math.abs(exp)).padStart(2, "0")}`;
    if (exp >= 0) return `${sign}${digits.slice(0, exp + 1).padEnd(exp + 1, "0")}.${digits.slice(exp + 1) || "0"}`;
    return `${sign}0.${"0".repeat(-exp - 1)}${digits}`;
  }
  const bitlen = x => x.toString(2).length;
  // 分数 p / q（q > 0）に最も近い double（偶数丸め。Python の int / int と同じ）
  function ratioToDouble(p, q) {
    if (p === 0n) return 0;
    const neg = p < 0n;
    if (neg) p = -p;
    let e = bitlen(p) - bitlen(q) - 53;
    const scaled = () => (e >= 0 ? [p, q << BigInt(e)] : [p << BigInt(-e), q]);
    let [a, b] = scaled();
    if (a / b >= 1n << 53n) { ++e; [a, b] = scaled(); } else if (a / b < 1n << 52n) { --e; [a, b] = scaled(); }
    if (e < -1074) { e = -1074; [a, b] = scaled(); }
    let qt = a / b;
    const r2 = 2n * (a % b);
    if (r2 > b || (r2 === b && qt & 1n)) qt += 1n;
    return (neg ? -1 : 1) * Number(qt) * 2 ** e;
  }

  // ================================ debug ================================
  const HEX = "0123456789abcdef";
  function quoted(t, q, limit) {
    let out = q;
    const count = Math.min(t.length, limit);
    for (let i = 0; i < count; ++i) {
      const c = t.charCodeAt(i);
      if (c === 10) out += "\\n";
      else if (c === 13) out += "\\r";
      else if (c === 9) out += "\\t";
      else if (c === 92 || c === q.charCodeAt(0)) out += "\\" + t[i];
      else if (c < 32 || c === 127) out += "\\x" + HEX[c >> 4] + HEX[c & 15];
      else out += t[i];
    }
    if (count < t.length) out += "...";
    return out + q;
  }
  const KIND_NAME = {int: "整数", bool: "bool", char: "char", string: "string", chararray: "char 配列", cstr: "const char*", double: "double", vector: "vector", array: "array",
    tuple: "tuple", pair: "pair", optional: "optional", variant: "variant", monostate: "monostate", queue: "queue", stack: "stack"};
  // 値の書き方：3、-5、2.5、1e-9、inf、nan、true、'c'、"str"、null、cstr("…")、chars[N]("…")、vector{…}、array{…}、
  // tuple(…)、pair(a, b)、optional(x)、nullopt、variant[i](x)、monostate、queue{…}、stack{…}
  function parseValue(src, where) {
    let i = 0, count = 0;
    const err = why => fail(`${where}：${why}（${i + 1} 文字目のあたり）`);
    const ws = () => { while (i < src.length && /\s/.test(src[i])) ++i; };
    const peek = () => { ws(); return src[i]; };
    const expect = ch => { if (peek() !== ch) err(`「${ch}」が必要です`); ++i; };
    const ident = () => { ws(); const m = /^[A-Za-z_][A-Za-z0-9_]*/.exec(src.slice(i)); if (!m) return null; i += m[0].length; return m[0]; };
    const natural = () => { ws(); const m = /^\d+/.exec(src.slice(i)); if (!m) err("0 以上の整数が必要です"); i += m[0].length; return Number(m[0]); };
    const literal = q => {
      ws();
      if (src[i] !== q) err(`${q} で始まる文字列が必要です`);
      ++i;
      let bytes = "";
      for (;;) {
        if (i >= src.length) err("閉じる引用符がありません");
        const cp = src.codePointAt(i), ch = String.fromCodePoint(cp);
        i += ch.length;
        if (ch === q) break;
        if (ch !== "\\") { bytes += utf8(ch); continue; }
        const e = src[i++];
        if (e === "n") bytes += "\n";
        else if (e === "t") bytes += "\t";
        else if (e === "r") bytes += "\r";
        else if (e === "0") bytes += "\0";
        else if (e === "\\" || e === '"' || e === "'") bytes += e;
        else if (e === "x") {
          const h = /^[0-9a-fA-F]{2}/.exec(src.slice(i));
          if (!h) err("\\x の後ろは 16 進 2 桁にしてください");
          bytes += String.fromCharCode(parseInt(h[0], 16));
          i += 2;
        } else err(`「\\${e === undefined ? "" : e}」は使えないエスケープです（\\n \\t \\r \\0 \\\\ \\" \\' \\xHH）`);
      }
      return bytes;
    };
    const list = close => {
      const items = [];
      if (peek() === close) { ++i; return items; }
      for (;;) {
        items.push(value(false));
        const c = peek();
        if (c === ",") { ++i; continue; }
        if (c === close) { ++i; return items; }
        err(`「,」か「${close}」が必要です`);
      }
    };
    const same = (kind, items) => {
      const sig = v => (v.kind === "array" || v.kind === "tuple" ? `${v.kind}${v.children.length}` : v.kind === "chararray" ? "string" : v.kind === "cstr" ? "cstr" : v.kind);
      for (const v of items) if (sig(v) !== sig(items[0])) err(`${kind} の要素は同じ型にしてください（${KIND_NAME[items[0].kind]} と ${KIND_NAME[v.kind]}）`);
    };
    function value(top) {
      if (++count > 60) err("値の要素は 60 個までにしてください");
      const c = peek();
      if (c === undefined) err("値が必要です");
      if (c === '"') return {kind: "string", bytes: literal('"')};
      if (c === "'") {
        const b = literal("'");
        if (b.length !== 1) err("char は 1 バイトの文字にしてください（'a' や '\\n'）");
        return {kind: "char", bytes: b};
      }
      if (/[-+0-9.]/.test(c)) {
        const m = /^[-+]?(?:inf(?![A-Za-z0-9_])|nan(?![A-Za-z0-9_])|(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)/.exec(src.slice(i));
        if (!m) err("数が読めません");
        i += m[0].length;
        const t = m[0];
        if (/inf|nan/.test(t)) return {kind: "double", value: t.includes("nan") ? NaN : t[0] === "-" ? -Infinity : Infinity, negNaN: t.includes("nan") && t[0] === "-"};
        if (/[.eE]/.test(t)) return {kind: "double", value: Number(t), negNaN: false};
        const v = BigInt(t.replace(/^\+/, ""));
        if (v < -(1n << 127n) || v >= 1n << 128n) err("整数は −2^127〜2^128 − 1 にしてください（__int128 と unsigned __int128 の範囲）");
        return {kind: "int", value: v};
      }
      const id = ident();
      switch (id) {
        case "true": case "false": return {kind: "bool", value: id === "true"};
        case "null": return {kind: "cstr", bytes: null};
        case "nullopt": return {kind: "optional", children: []};
        case "monostate": return {kind: "monostate"};
        case "inf": return {kind: "double", value: Infinity, negNaN: false};
        case "nan": return {kind: "double", value: NaN, negNaN: false};
        case "cstr": { expect("("); const b = literal('"'); expect(")"); return {kind: "cstr", bytes: b}; }
        case "chars": {
          if (!top) err("char 配列（chars[N](\"…\")）は一番外側にだけ書けます");
          expect("["); const n = natural(); expect("]"); expect("("); const b = literal('"'); expect(")");
          if (n < 1 || n > 300 || b.length > n - 1) err("chars[N](\"…\") は 1 ≤ N ≤ 300、文字列のバイト数 ≤ N − 1 にしてください（残りは \\0 で埋めます）");
          return {kind: "chararray", bytes: b + "\0".repeat(n - b.length)};
        }
        case "vector": case "array": case "queue": case "stack": { expect("{"); const items = list("}"); same(id, items); return {kind: id, children: items}; }
        case "tuple": { expect("("); return {kind: "tuple", children: list(")")}; }
        case "pair": { expect("("); const items = list(")"); if (items.length !== 2) err("pair は 2 つの値です"); return {kind: "pair", children: items}; }
        case "optional": { expect("("); const v = value(false); expect(")"); return {kind: "optional", children: [v]}; }
        case "variant": { expect("["); const k = natural(); expect("]"); expect("("); const v = value(false); expect(")"); if (k > 31) err("variant の添字は 31 まで"); return {kind: "variant", index: k, children: [v]}; }
        default: err(id === null ? "値が読めません" : `「${id}」は分かりません`);
      }
      return null;
    }
    const v = value(true);
    if (peek() !== undefined) err("値の後ろに余分な文字があります");
    return v;
  }
  // debug_detail::write。on(node, depth, what, out) で手順を知らせる
  function debugString(root0, opt, on = () => {}) {
    let out = "";
    const write = (v, depth) => {
      if (depth > opt.maxDepth) { out += "..."; on(v, depth, "depth", out); return; }
      switch (v.kind) {
        case "string": out += quoted(v.bytes, '"', opt.maxString); break;
        case "chararray": { const size = v.bytes.endsWith("\0") ? v.bytes.length - 1 : v.bytes.length; out += quoted(v.bytes.slice(0, size), '"', opt.maxString); break; }
        case "cstr": if (v.bytes === null) out += "null"; else { const k = v.bytes.indexOf("\0"); out += quoted(k < 0 ? v.bytes : v.bytes.slice(0, k), '"', opt.maxString); } break;
        case "char": out += quoted(v.bytes, "'", 1); break;
        case "bool": out += v.value ? "true" : "false"; break;
        case "int": out += v.value.toString(); break;
        case "double": out += formatG(v); break;
        case "monostate": out += "monostate"; break;
        case "optional":
          if (!v.children.length) { out += "nullopt"; break; }
          out += "optional(";
          on(v, depth, "open", out);
          write(v.children[0], depth + 1);
          out += ")";
          return;
        case "variant":
          out += `variant[${v.index}](`;
          on(v, depth, "open", out);
          write(v.children[0], depth + 1);
          out += ")";
          return;
        case "tuple": case "pair": case "array": {
          out += "(";
          on(v, depth, "open", out);
          v.children.forEach((c, i) => { if (i < opt.maxItems) { if (i) out += ", "; write(c, depth + 1); } });
          if (v.children.length > opt.maxItems) { out += opt.maxItems ? ", ..." : "..."; on(v, depth, "items", out); }
          out += ")";
          return;
        }
        case "vector": {
          out += "[";
          on(v, depth, "open", out);
          let k = 0;
          for (; k < v.children.length && k < opt.maxItems; ++k) { if (k) out += ", "; write(v.children[k], depth + 1); }
          if (k < v.children.length) { out += k ? ", ..." : "..."; on(v, depth, "items", out); }
          out += "]";
          return;
        }
        default: out += "<unprintable>";
      }
      on(v, depth, "leaf", out);
    };
    write(root0, 0);
    return out;
  }
  const short = (t, n = 10) => (t.length > n ? t.slice(0, n - 1) + "…" : t);
  function treeOf(rootNode) {
    const nodes = [], edges = [];
    const walk = (v, parent, depth) => {
      const id = nodes.length;
      v.id = id;
      nodes.push({v, depth});
      if (parent >= 0) edges.push([parent, id]);
      for (const c of v.children || []) walk(c, id, depth + 1);
    };
    walk(rootNode, -1, 0);
    const label = v => (v.kind === "int" ? short(v.value.toString(), 8) : v.kind === "bool" ? s(v.value) : v.kind === "double" ? short(formatG(v), 8)
      : v.kind === "char" ? short(shown(quoted(v.bytes, "'", 1)), 8) : v.kind === "string" || v.kind === "chararray" ? short(shown(`"${v.bytes.replace(/\0+$/, "")}"`), 8)
        : v.kind === "cstr" ? (v.bytes === null ? "null" : short(shown(`"${v.bytes}"`), 8)) : v.kind === "variant" ? `variant[${v.index}]` : v.kind === "optional" && !v.children.length ? "nullopt" : v.kind);
    return {nodes, edges, labels: nodes.map(x => label(x.v))};
  }
  const DEFINES = ["CP_ENABLE_DEBUG", "CP_DISABLE_DEBUG", "ONLINE_JUDGE"];
  function debugMode(inp) {
    const opt = {maxDepth: Number(int(inp, "max_depth", 0n, 1000n, "max_depth")), maxItems: Number(int(inp, "max_items", 0n, 1000n, "max_items")), maxString: Number(int(inp, "max_string", 0n, 1000n, "max_string"))};
    const defs = String(inp.defines === undefined ? "" : inp.defines).trim().split(/[\s,]+/).filter(Boolean);
    for (const d of defs) if (!DEFINES.includes(d)) fail(`定義するマクロは ${DEFINES.join("・")} から選んでください（「${d}」）。`);
    const enabled = defs.includes("CP_ENABLE_DEBUG") && !defs.includes("CP_DISABLE_DEBUG") && !defs.includes("ONLINE_JUDGE");
    const lines = text(inp, "values", {max: 1500, name: "値"}).split("\n").map(l => l.trim()).filter(Boolean);
    if (lines.length < 1 || lines.length > 4) fail("値は 1〜4 行（「名前 = 値」）にしてください。");
    const items = lines.map((l, k) => {
      const m = /^([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.*)$/.exec(l);
      if (!m) fail(`${k + 1} 行目は「名前 = 値」にしてください（例：v = vector{3, 1, 4}）。`);
      return {name: m[1], value: parseValue(m[2], `${k + 1} 行目（${m[1]}）`)};
    });
    const {steps, emit} = recorder();
    emit("設定", `debug_string(value, DebugOptions{${opt.maxDepth}, ${opt.maxItems}, ${opt.maxString}}) で各値を文字列にします。max_depth は入れ子の深さ（一番外側が 0）、max_items は各コンテナ・tuple の要素数、max_string は文字列のバイト数の上限で、超えた分は ... にします。CP_DEBUG は ${defs.join("・") || "どれも定義しない"} なので${enabled ? "有効です" : "無効です（引数を評価せず、何も出力しません）"}。`,
      {enabled}, [vars("DebugOptions", [["max_depth", s(opt.maxDepth)], ["max_items", s(opt.maxItems)], ["max_string", s(opt.maxString)], ["CP_DEBUG", enabled ? "有効" : "無効"]])]);
    const outputs = [];
    for (const it of items) {
      const tree = treeOf(it.value), visited = new Set(), cut = new Set();
      let shownSteps = 0, skipped = 0;
      const panel = (cur, out) => [
        {title: `${it.name} の値の木（太字：いま書く値、色：書き終えた値、点線：深さの上限で … にした値）`, graph: {n: tree.nodes.length, edges: tree.edges, tree: true, labels: tree.labels, sub: tree.nodes.map(x => `深さ ${x.depth}`),
          active: cur === null ? [] : [cur], classes: tree.nodes.map((x, i) => (cut.has(i) ? "red" : visited.has(i) ? "changed" : ""))}},
        vars("出力（ここまで）", [["debug_string", shown(out) || "（空）"]])];
      const res = debugString(it.value, opt, (v, depth, what, out) => {
        if (what === "depth") cut.add(v.id);
        else visited.add(v.id);
        if (shownSteps >= 40) { ++skipped; return; }
        ++shownSteps;
        const kind = KIND_NAME[v.kind];
        const why = what === "depth" ? `深さ ${depth} が max_depth = ${opt.maxDepth} を超えるので、中身を見ずに ... と書きます。`
          : what === "items" ? `要素が ${v.children.length} 個で max_items = ${opt.maxItems} を超えるので、残りを ${opt.maxItems ? ", ..." : "..."} にします。`
            : what === "open" ? (v.kind === "vector" ? `vector は反復できるので [ … ] で囲み、要素を順に書きます（深さ ${depth + 1}）。` : v.kind === "array" ? "std::array は tuple_size があるので、tuple と同じく ( … ) で書きます（反復できることより先に判定します）。"
              : v.kind === "optional" ? "値があるので optional( … ) と書きます。" : v.kind === "variant" ? `いまの候補の添字 ${v.index} を書き、その値を std::visit で書きます。` : `${kind} は ( … ) で囲み、要素を順に書きます（深さ ${depth + 1}）。`)
              : v.kind === "string" || v.kind === "chararray" || v.kind === "cstr" ? `${kind}：${v.kind === "chararray" ? "固定長の配列で、最後の \\0 だけを除きます（途中の \\0 は \\x00）。" : v.kind === "cstr" ? (v.bytes === null ? "null ポインタなので null と書きます。" : "\\0 の手前までを読みます。") : ""}二重引用符で囲み、改行・タブ・制御文字・引用符・\\ をエスケープします${v.kind === "cstr" && v.bytes === null ? "" : `（max_string = ${opt.maxString} バイトを超えたら ...）`}。`
                : v.kind === "char" ? "char は引用符 ' で囲んだ 1 文字です（整数としては書きません）。" : v.kind === "bool" ? "bool は true / false と書きます。" : v.kind === "int" ? "整数は 10 進で書きます（128 ビットも同じ）。"
                  : v.kind === "double" ? "対応する規則がないので operator<< で書きます（既定の有効数字 6 桁、%g と同じ）。" : v.kind === "monostate" ? "monostate と書きます。" : v.kind === "optional" ? "値がないので nullopt と書きます。"
                    : `${kind} は反復も tuple_size もなく operator<< もないので <unprintable> と書きます。`;
        emit(`${it.name}：${what === "depth" ? "深さの上限" : what === "items" ? "要素数の上限" : kind}（深さ ${depth}）`, why, {name: it.name, depth}, panel(v.id, out));
      });
      outputs.push(res);
      emit(`debug_string(${it.name}) = ${short(shown(res), 40)}`, `${it.name} を書き終えました（${res.length} バイト）。${skipped ? `途中の ${skipped} 手順は省きました。` : ""}`, {name: it.name, output: shown(res)}, panel(null, res));
    }
    const names = items.map(it => it.name).join(", ");
    const tie = {kind: "tuple", children: items.map(it => it.value)};
    const logLine = `[main.cpp:12] ${names} = ${debugString(tie, {maxDepth: 8, maxItems: 32, maxString: 256})}\n`;
    emit(`CP_DEBUG(${names})`, enabled ? `std::cerr に「[ファイル:行] 引数の文字列 = 値」を書きます。値は std::tie(${names}) を既定の DebugOptions{8, 32, 256} で書いたもので、tuple の分だけ 1 段深くなります（各値は深さ 1 から）。flush はしません。`
      : `${defs.includes("CP_ENABLE_DEBUG") ? `${defs.includes("ONLINE_JUDGE") ? "ONLINE_JUDGE" : "CP_DISABLE_DEBUG"} が定義されているので` : "CP_ENABLE_DEBUG が定義されていないので"}、CP_DEBUG(...) は ((void)0) になります。引数は評価も型検査もされません。`,
      {enabled}, [vars("std::cerr", [["出力", enabled ? shown(logLine.trimEnd()) : "（何も出力しない）"]])]);
    const result = {};
    items.forEach((it, k) => { result[`v${k}`] = `${it.name} → ${shown(outputs[k])}`; });
    result.log = enabled ? shown(logLine.trimEnd()) : "（無効）";
    return {steps, result, raw: [...outputs, enabled ? logLine.trimEnd() : "disabled"].join("\n")};
  }

  // ================================ interactive ================================
  const unescape = t => t.replace(/\\(.)/g, (_, c) => ({n: "\n", t: "\t", r: "\r", "\\": "\\", s: " "}[c] ?? fail(`「\\${c}」は使えないエスケープです（\\n \\t \\r \\s \\\\ が使えます）。`)));
  const esc = t => t.replace(/\\/g, "\\\\").replace(/\n/g, "\\n").replace(/\t/g, "\\t").replace(/\r/g, "\\r");
  const num = (inp, key, name, lo, hi) => {
    const t = String(inp[key] === undefined ? "" : inp[key]).trim();
    if (!/^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/.test(t)) fail(`${name}は数にしてください。`);
    const x = Number(t);
    if (!(x >= lo && x <= hi)) fail(`${name}は ${lo}〜${hi} にしてください。`);
    return x;
  };
  function interactiveMode(inp) {
    const timeout = num(inp, "timeout", "timeout", 0.001, 1000), idle = num(inp, "idle_timeout", "idle_timeout", 0.001, 1000);
    const maxBytes = Number(int(inp, "max_bytes", 1n, 10000000n, "max_bytes"));
    const lines = text(inp, "script", {max: 3000, name: "台本"}).split("\n").map(l => l.trim()).filter(Boolean);
    if (lines.length < 1 || lines.length > 40) fail("台本は 1〜40 行にしてください。");
    const script = lines.map((l, k) => {
      let m;
      if ((m = /^wait\s+(\S+)$/.exec(l))) {
        const x = Number(m[1]);
        if (!/^(\d+\.?\d*|\.\d+)$/.test(m[1]) || !(x > 0 && x <= 1000)) fail(`${k + 1} 行目：wait の秒数は 0 より大きく 1000 以下にしてください。`);
        return {type: "wait", seconds: x, line: l};
      }
      if ((m = /^(solver|judge)(\s+err)?:\s?(.*)$/.exec(l))) return {type: m[2] ? "stderr" : "stdout", who: m[1], data: unescape(m[3]) + "\n", line: l};
      if ((m = /^(solver|judge)\s+exit\s+(-?\d+)$/.exec(l))) {
        const code = Number(m[2]);
        if (code < -64 || code > 255) fail(`${k + 1} 行目：終了コードは −64〜255 にしてください（負はシグナル）。`);
        return {type: "exit", who: m[1], code, line: l};
      }
      if ((m = /^(solver|judge)\s+(close|closein)$/.exec(l))) return {type: m[2], who: m[1], line: l};
      return fail(`${k + 1} 行目「${l}」が読めません（「judge: 5」「solver err: log」「solver exit 0」「judge close」「judge closein」「wait 1.5」）。`);
    });
    const peer = {solver: "judge", judge: "solver"}, P = ["solver", "judge"];
    const proc = {};
    for (const p of P) proc[p] = {alive: true, code: null, stdout: true, stderr: true, stdinHarness: true, stdinProc: true, eof: false};
    const transcript = [];
    let t = 0, last = 0, total = 0, status = "ok", detail = "";
    const {steps, emit} = recorder();
    const fmt = x => s(Math.round(x * 1000) / 1000);
    const procRows = () => P.map(p => {
      const q = proc[p];
      return [p, q.alive ? "実行中" : `終了（${q.code}）`, q.stdout ? "開いている" : "EOF", !q.stdinHarness ? "harness が閉じた" : !q.stdinProc ? "プロセスが閉じた" : "開いている", q.code === null ? "—" : s(q.code)];
    });
    const panels = () => [table("やりとりの記録（transcript.jsonl）", ["秒", "from", "stream", "バイト列"], transcript.slice(-10).map(r => [fmt(r[0]), r[1], r[2], esc(r[3])]), {hot: transcript.length ? [Math.min(10, transcript.length) - 1] : [], empty: "まだ何も届いていません。"}),
      table("プロセス", ["プロセス", "状態", "stdout", "stdin", "終了コード"], procRows()),
      vars("harness", [["経過", `${fmt(t)} 秒 / timeout ${timeout}`], ["最後に転送してから", `${fmt(t - last)} 秒 / idle_timeout ${idle}`], ["転送したバイト数", `${total} / max_bytes ${maxBytes}`]])];
    emit("2 つのプロセスを起動", `solver と judge を新しいプロセスグループで起動し、solver の stdout を judge の stdin へ、judge の stdout を solver の stdin へ中継します。stderr は記録だけします。どちらの stdout・stderr も合わせて max_bytes = ${maxBytes} バイトまで。全体の時間は ${timeout} 秒、バイトが 1 つも動かない時間は ${idle} 秒までです。`, {}, panels());
    const closeInput = p => { proc[p].stdinHarness = false; };
    const eofOf = p => {
      if (!proc[p].stdout) return "";
      proc[p].stdout = false;
      proc[peer[p]].eof = true;
      if (proc[peer[p]].stdinHarness) { closeInput(peer[p]); return `${p} の stdout が EOF になったので、${peer[p]} の stdin を閉じます（送るものが残っていないので）。`; }
      return "";
    };
    const waitUntil = (until, why) => {
      const tIdle = last + idle, fire = Math.min(timeout, tIdle);
      if (fire <= until) {
        t = Math.max(t, fire);
        if (timeout <= tIdle) { status = "timeout"; detail = "wall-clock limit"; } else { status = "idle_timeout"; detail = "no bytes transferred"; }
        return `${why}${fmt(t)} 秒で${status === "timeout" ? `全体の時間 ${timeout} 秒` : `最後の転送から ${idle} 秒（idle_timeout）`}に達しました。`;
      }
      t = until;
      return null;
    };
    for (const ev of script) {
      if (status !== "ok") break;
      let why = "";
      if (ev.type === "wait") {
        const msg = waitUntil(t + ev.seconds, `${ev.seconds} 秒、どちらも何も書きません。`);
        why = msg || `${ev.seconds} 秒たちました（バイトが動いていないので、idle の時計は進みます）。`;
      } else if (ev.type === "stdout" || ev.type === "stderr") {
        const q = proc[ev.who];
        if (!q.alive) fail(`「${ev.line}」：${ev.who} はもう終了しています。`);
        if (ev.type === "stdout" ? !q.stdout : !q.stderr) fail(`「${ev.line}」：${ev.who} の ${ev.type} はもう閉じています。`);
        const allowed = ev.data.slice(0, Math.max(0, maxBytes - total));
        total += allowed.length;
        if (allowed.length) transcript.push([t, ev.who, ev.type, allowed]);
        last = t;
        if (allowed.length !== ev.data.length) { status = "output_limit"; detail = "combined stdout/stderr exceeded max_bytes"; why = `${ev.data.length} バイトのうち ${allowed.length} バイトで max_bytes に達したので、output_limit で止めます。`; }
        else if (ev.type === "stderr") why = `${ev.who} の stderr の ${ev.data.length} バイトを記録します（相手には送りません）。`;
        else {
          const dest = peer[ev.who];
          if (!proc[dest].stdinHarness) { status = "broken_pipe"; detail = `${dest} stdin already closed`; why = `${dest} の stdin は harness がもう閉じているので（${ev.who} の相手の出力が EOF になった後）、broken_pipe で止めます。`; }
          else if (!proc[dest].stdinProc) { status = "broken_pipe"; detail = `${dest} closed stdin`; why = `${dest} は stdin を閉じている（か終了している）ので、書き込みが BrokenPipeError になり、broken_pipe で止めます。`; }
          else why = `${ev.who} の stdout の ${ev.data.length} バイト「${esc(ev.data)}」を記録し、${dest} の stdin へそのまま書きます。`;
        }
      } else if (ev.type === "close") {
        if (!proc[ev.who].alive) fail(`「${ev.line}」：${ev.who} はもう終了しています。`);
        why = eofOf(ev.who) || `${ev.who} の stdout が EOF になりました。`;
      } else if (ev.type === "closein") {
        if (!proc[ev.who].alive) fail(`「${ev.line}」：${ev.who} はもう終了しています。`);
        proc[ev.who].stdinProc = false;
        why = `${ev.who} が自分の stdin を閉じました。この後 ${ev.who} へ書くと BrokenPipeError になります。`;
      } else {
        const q = proc[ev.who];
        if (!q.alive) fail(`「${ev.line}」：${ev.who} はもう終了しています。`);
        q.alive = false; q.code = ev.code; q.stdinProc = false; q.stderr = false;
        const eofMsg = eofOf(ev.who);
        if (ev.code !== 0) { status = `${ev.who}_exit`; detail = s(ev.code); why = `${ev.who} が終了コード ${ev.code} で終わりました。0 以外なので、残りの出力を読んでから ${ev.who}_exit で止めます。`; }
        else why = `${ev.who} が終了コード 0 で終わりました。${eofMsg}`;
      }
      emit(ev.line, why, {status}, panels());
    }
    if (status === "ok") {
      const running = P.filter(p => proc[p].alive || proc[p].stdout);
      if (running.length) {
        const msg = waitUntil(Infinity, `台本が終わっても ${running.join(" と ")} が終わらないので、harness は待ち続けます。`);
        emit(`待つ（${status}）`, msg, {status}, panels());
      }
    }
    const natural = {}, codes = {};
    for (const p of P) { natural[p] = proc[p].alive ? null : proc[p].code; codes[p] = proc[p].alive ? -9 : proc[p].code; }
    if (status === "ok") for (const p of P) if (natural[p] !== 0) { status = `${p}_exit`; detail = s(natural[p]); break; }
    const ok = status === "ok";
    emit(`終了：${status}`, `${P.filter(p => proc[p].alive).length ? `まだ動いている ${P.filter(p => proc[p].alive).join(" と ")} をプロセスグループごと SIGKILL で止めます（終了コード −9）。` : ""}result.json に status = ${status}${detail ? `、detail = ${detail}` : ""}、転送したバイト数 ${total} を書きます。終了コードは ${ok ? 0 : 1} です。`, {status},
      [...panels(), vars("result.json", [["status", status], ["detail", detail || "（空）"], ["natural_returncodes", P.map(p => `${p}: ${natural[p] === null ? "None" : natural[p]}`).join(", ")], ["returncodes", P.map(p => `${p}: ${codes[p]}`).join(", ")]])]);
    return {steps, result: {status, detail: detail || "（空）", bytes: s(total), elapsed: `${fmt(t)} 秒`, natural: P.map(p => `${p}: ${natural[p] === null ? "None" : natural[p]}`).join(", ")},
      raw: `${status} | ${detail} | ${total} | ${P.map(p => natural[p] === null ? "None" : natural[p]).join(" ")}`};
  }

  // ================================ benchmark ================================
  // Python の正規表現のうち、図で使える書き方だけを JS に直す（\s・\d・\w は Python の意味、. は改行以外、$ は末尾か末尾の改行の前）
  const PS_IN = "\\t\\n\\v\\f\\r \\x1c-\\x1f\\x85\\xa0\\u1680\\u2000-\\u200a\\u2028\\u2029\\u202f\\u205f\\u3000";
  const CLS = {s: PS_IN, d: "\\p{Nd}", w: "\\p{L}\\p{N}_"};
  const SIMPLE = {n: "\\n", t: "\\t", r: "\\r", f: "\\f", v: "\\v"};
  function pyRegex(src) {
    let out = "", i = 0, groups = 0;
    const bad = why => fail(`score_regex：${why}`);
    while (i < src.length) {
      const c = src[i];
      if (c === "\\") {
        const e = src[i + 1];
        if (e === undefined) bad("最後の \\ の後ろに文字がありません。");
        if (CLS[e]) out += `[${CLS[e]}]`;
        else if ("SDW".includes(e)) out += `[^${CLS[e.toLowerCase()]}]`;
        else if (SIMPLE[e]) out += SIMPLE[e];
        else if (/[.^$*+?()[\]{}|\\/]/.test(e)) out += "\\" + e;
        else if (!/[A-Za-z0-9]/.test(e)) out += e;
        else bad(`図では \\${e} は使えません（\\s \\d \\w \\S \\D \\W \\n \\t と記号のエスケープが使えます）。`);
        i += 2;
      } else if (c === "[") {
        let j = i + 1, body = "";
        if (src[j] === "^") { body += "^"; ++j; }
        if (src[j] === "]") { body += "\\]"; ++j; }
        for (;; ++j) {
          if (j >= src.length) bad("[ に対応する ] がありません。");
          const d = src[j];
          if (d === "]") break;
          if (d === "\\") {
            const e = src[++j];
            if (e === undefined) bad("最後の \\ の後ろに文字がありません。");
            if (CLS[e]) body += CLS[e];
            else if (SIMPLE[e]) body += SIMPLE[e];
            else if (/[A-Za-z0-9]/.test(e)) bad(`図では [ ] の中の \\${e} は使えません。`);
            else body += /[.^$*+?()[\]{}|\\/-]/.test(e) ? "\\" + e : e;
          } else body += d === "[" || d === "/" ? "\\" + d : d;
        }
        out += `[${body}]`;
        i = j + 1;
      } else if (c === "(") {
        if (src[i + 1] === "?") {
          if (src.startsWith("(?:", i)) { out += "(?:"; i += 3; } else bad("図では (? で始まる書き方は (?: だけ使えます。");
        } else { ++groups; out += "("; ++i; }
      } else if (c === ".") { out += "[^\\n]"; ++i; }
      else if (c === "$") { out += "(?=\\n?(?![\\s\\S]))"; ++i; }
      else if (c === "{") {
        const m = /^\{(\d*)(?:(,)(\d*))?\}/.exec(src.slice(i));
        if (m && (m[1] || (m[2] && m[3]))) { out += m[1] ? m[0] : `{0,${m[3]}}`; i += m[0].length; } else { out += "\\{"; ++i; }
      } else if (c === "}" || c === "]" || c === "/") { out += "\\" + c; ++i; }
      else { out += c; ++i; }
    }
    let re;
    try { re = new RegExp(out, "gu"); } catch (e) { bad(`正規表現として読めません（${e.message}）。`); }
    return {re, groups};
  }
  // Python の float(str)。前後の空白は ASCII の 6 種と ASCII 以外の空白だけ落とす（\x1c〜\x1f は落とさない。str.strip() とは違う）
  const FLOAT_SPACE = "[ \\t\\n\\r\\v\\f\\x85\\xa0\\u1680\\u2000-\\u200a\\u2028\\u2029\\u202f\\u205f\\u3000]";
  const FLOAT_STRIP = new RegExp(`^${FLOAT_SPACE}+|${FLOAT_SPACE}+$`, "g");
  function parseFloatPy(raw) {
    let t = raw.replace(FLOAT_STRIP, "");
    // Unicode の 10 進数字は ASCII の数字として読む（Python の float と同じ）
    t = t.replace(/\p{Nd}/gu, ch => {
      let cp = ch.codePointAt(0), k = 0;
      while (k < 100 && /\p{Nd}/u.test(String.fromCodePoint(cp - 1))) { --cp; ++k; }
      return String((ch.codePointAt(0) - cp) % 10);
    });
    const D = "\\d(?:_?\\d)*";
    if (new RegExp(`^[+-]?(?:(?:${D})?\\.${D}|${D}\\.?)(?:[eE][+-]?${D})?$`).test(t)) return Number(t.replace(/_/g, ""));
    const m = /^([+-]?)(inf|infinity|nan)$/i.exec(t);
    if (m) return /nan/i.test(m[2]) ? NaN : m[1] === "-" ? -Infinity : Infinity;
    return {error: `could not convert string to float: ${pyRepr(raw)}`};
  }
  function benchmarkMode(inp) {
    const goal = inp.goal;
    if (goal !== "maximize" && goal !== "minimize") fail("goal を選んでください。");
    const regexText = String(inp.regex === undefined ? "" : inp.regex);
    const seedText = String(inp.seeds === undefined ? "" : inp.seeds).trim(), seedParts = seedText ? seedText.split(/\s+/) : [];
    if (seedParts.length < 1 || seedParts.length > 8) fail("seeds は 1〜8 個の整数にしてください。");
    const seeds = seedParts.map(p => { if (!/^[-+]?\d+$/.test(p)) fail(`seeds の「${p}」は整数ではありません。`); const x = BigInt(p); if (x < -(10n ** 9n) || x > 10n ** 9n) fail("seeds は −10^9〜10^9 にしてください。"); return Number(x); });
    const genFailText = String(inp.generator_failures === undefined ? "" : inp.generator_failures).trim();
    const genFail = new Set(genFailText ? genFailText.split(/[\s,]+/).map(p => { if (!/^[-+]?\d+$/.test(p)) fail(`generator が失敗する seed「${p}」は整数ではありません。`); return Number(p); }) : []);
    const lines = text(inp, "runs", {max: 3000, name: "設定ごとの scorer の出力"}).split("\n").map(l => l.trim()).filter(Boolean);
    if (lines.length < 1 || lines.length > 4) fail("設定（configurations）は 1〜4 行にしてください。");
    const configs = lines.map((l, k) => {
      const parts = l.split(/(?<!\\)\|/).map(x => x.trim());
      if (parts.length !== seeds.length + 1) fail(`${k + 1} 行目は「名前 | seed ごとの scorer の出力」を seed の数（${seeds.length} 個）だけ並べてください（| で区切る。出力の中の | は \\|）。`);
      return {name: parts[0], outs: parts.slice(1).map(o => (o === "!solver" || o === "!scorer" ? {fail: o.slice(1)} : {text: unescape(o.replace(/\\\|/g, "|").replace(/\\\\(?=\|)/g, "\\"))}))};
    });
    const {steps, emit} = recorder();
    const exit2 = (msg, why) => {
      emit("エラー（終了コード 2）", `${why}標準エラーに「benchmark: ${msg}」と書き、終了コード 2 で止まります。`, {error: msg}, [vars("エラー", [["メッセージ", `benchmark: ${msg}`]])]);
      return {steps, result: {status: "終了コード 2", error: `benchmark: ${msg}`}, raw: `exit 2 | benchmark: ${msg}`};
    };
    const names = configs.map(c => c.name);
    emit("load_config", `goal = ${goal}（平均が${goal === "maximize" ? "大きい" : "小さい"}ほどよい）、score_regex = ${regexText}。設定 ${names.length} 個と seed ${seeds.join(" ")} を評価します。generator は seed ごとに 1 回だけ実行し、同じ入力をすべての設定へ渡します。`, {},
      [vars("設定", [["goal", goal], ["score_regex", regexText || "（空）"], ["seeds", seeds.join(" ")], ["configurations", names.join(" ")]])]);
    if (names.some(n => !/^[A-Za-z0-9_-]+$/.test(n)) || new Set(names).size !== names.length) return exit2("configuration names must be distinct simple identifiers", "設定の名前は英数字・_・- だけで、重複してはいけません。");
    const {re, groups} = pyRegex(regexText);
    if (groups !== 1) return exit2("score_regex must have exactly one capture group", `score_regex の ( ) の組（キャプチャ）が ${groups} 個です。ちょうど 1 個にします。`);
    if (new Set(seeds).size !== seeds.length) return exit2("seeds must be distinct integers and jobs must be positive", "seed が重複しています。");
    emit("generator を seed ごとに実行", `${seeds.map(sd => `seed ${sd}：${genFail.has(sd) ? "失敗" : "成功"}`).join("、")}。失敗した seed は、どの設定でも generator_failed になります。`, {},
      [table("generator", ["seed", "結果"], seeds.map(sd => [s(sd), genFail.has(sd) ? "失敗（generator_failed）" : "成功"]))]);
    const results = [];
    for (const c of configs) {
      const rows = [];
      c.outs.forEach((o, k) => {
        const seed = seeds[k], r = {name: c.name, seed, status: "ok", score: null, detail: ""};
        let matches = [];
        if (genFail.has(seed)) r.status = "generator_failed";
        else if (o.fail) r.status = `${o.fail}_failed`;
        else {
          matches = [...o.text.matchAll(re)].map(m => (m[1] === undefined ? "" : m[1]));
          if (matches.length !== 1) { r.status = "invalid_score"; r.detail = "scorer must produce exactly one score match"; }
          else {
            const x = parseFloatPy(matches[0]);
            if (typeof x === "object") { r.status = "invalid_score"; r.detail = x.error; }
            else if (!Number.isFinite(x)) { r.status = "invalid_score"; r.detail = "score must be finite"; }
            else r.score = x;
          }
        }
        results.push(r);
        rows.push([s(seed), o.fail ? `（${o.fail} が失敗）` : genFail.has(seed) ? "（実行しない）" : esc(o.text) || "（空）", o.fail || genFail.has(seed) ? "—" : matches.length ? matches.map(x => `「${x}」`).join(" ") : "なし",
          r.score === null ? "—" : pyFloat(r.score), r.status + (r.detail ? `：${r.detail}` : "")]);
      });
      emit(`設定 ${c.name} を評価`, `seed ごとに solver（入力は generator の出力）、scorer の順に実行し、scorer の stdout から score_regex に一致する所を探します。一致がちょうど 1 つで、float() で読めて有限なら score です。`, {name: c.name},
        [table(`${c.name} の結果`, ["seed", "scorer の stdout", "一致", "score", "状態"], rows)]);
    }
    const rowsOut = [];
    for (const name of names) {
      const sel = seeds.map(sd => results.find(r => r.name === name && r.seed === sd)), scores = sel.filter(r => r.status === "ok").map(r => r.score);
      const ordered = [...scores].sort((a, b) => a - b);
      let mean = null, median = null;
      if (scores.length) {
        const parts = scores.map(decompose), lo = Math.min(...parts.map(p => p.exp));
        const sum = parts.reduce((acc, p) => acc + (p.m << BigInt(p.exp - lo)), 0n);
        const toRat = (num, den) => (lo >= 0 ? [num << BigInt(lo), den] : [num, den << BigInt(-lo)]);
        mean = ratioToDouble(...toRat(sum, BigInt(scores.length)));
        const a = decompose(ordered[(scores.length - 1) >> 1]), b = decompose(ordered[scores.length >> 1]);
        median = ratioToDouble(...toRat((a.m << BigInt(a.exp - lo)) + (b.m << BigInt(b.exp - lo)), 2n));
      }
      let mn = null, mx = null;
      for (const x of scores) { if (mn === null || x < mn) mn = x; if (mx === null || x > mx) mx = x; }
      rowsOut.push({name, success: scores.length, failed: seeds.length - scores.length, mean, median, min: mn, max: mx, eligible: scores.length === seeds.length});
    }
    let best = null;
    for (const r of rowsOut) if (r.eligible && (best === null || (goal === "minimize" ? r.mean < best.mean : r.mean > best.mean))) best = r;
    const f = x => (x === null ? "null" : pyFloat(x));
    emit("summarize", "成功した seed の score だけで、平均と中央値を Fraction（正確な有理数）で計算してから double にします（大きな値でも足し算があふれません）。すべての seed が成功した設定だけが best の候補（eligible）です。", {},
      [table("summary.json の configurations", ["名前", "成功", "失敗", "平均", "中央値", "最小", "最大", "eligible"], rowsOut.map(r => [r.name, s(r.success), s(r.failed), f(r.mean), f(r.median), f(r.min), f(r.max), r.eligible ? "true" : "false"]),
        {hot: best ? [rowsOut.indexOf(best)] : []})]);
    const code = rowsOut.some(r => r.failed) ? 1 : 0;
    emit(`best = ${best ? best.name : "null"}`, `${best ? `eligible な設定のうち、平均が${goal === "maximize" ? "最大" : "最小"}の最初のもの ${best.name} が best です。` : "eligible な設定がないので best は null です。"}失敗した seed が${code ? "ある" : "ない"}ので終了コードは ${code} です。`, {best: best ? best.name : null},
      [vars("結果", [["best", best ? best.name : "null"], ["終了コード", s(code)]])]);
    const json = `{"goal": "${goal}", "seeds": [${seeds.join(", ")}], "configurations": [${rowsOut.map(r => `{"name": "${r.name}", "success": ${r.success}, "failed": ${r.failed}, "mean": ${f(r.mean)}, "median": ${f(r.median)}, "min": ${f(r.min)}, "max": ${f(r.max)}, "eligible": ${r.eligible}}`).join(", ")}], "best": ${best ? `"${best.name}"` : "null"}}`;
    const statuses = results.map(r => `${r.name}/${r.seed}=${r.status}${r.detail ? `(${r.detail})` : ""}`).join(" ");
    return {steps, result: {best: best ? best.name : "null", exit: s(code), summary: rowsOut.map(r => `${r.name}: 平均 ${f(r.mean)}、成功 ${r.success}/${seeds.length}`).join("；")}, raw: `${json} | exit ${code} | ${statuses}`};
  }

  const MODELS = {debug: debugMode, interactive: interactiveMode, benchmark: benchmarkMode};
  const run = (id, input) => {
    if (!MODELS[id]) fail(`モード ${id} はありません。`);
    return MODELS[id](input);
  };
  const api = {MODES: Object.keys(MODELS), formatG, pyFloat, ratioToDouble, parseValue, debugString, pyRegex, parseFloatPy, run};
  if (node) module.exports = api;
  root.DevRuntime = api;
})(typeof window === "undefined" ? globalThis : window);
