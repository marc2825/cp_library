/* 開発・検証ツール（development）の図解：提出用バンドラ（bundle）と CI の流れ（ci）。
 *   DevBuild.run(id, input) → {steps, result, raw}
 * tools/cp_tools/bundle.py と tools/verify_ci.py の手順をそのまま追う。ファイルは欄に書いた仮のファイルで、
 * bundle は /work（作業フォルダ = cwd）、ci は /repo（リポジトリの根 = ROOT）の下に置く。
 * 正規表現は Python の re と同じ意味になるように書き直してある（\s は Python の空白、\w は文字・数字・_）。
 * raw は検証用に、Python で同じファイルを置いて実行した結果と同じ形に並べた文字列。
 */
(function (root) {
  "use strict";
  const node = typeof module !== "undefined" && module.exports;
  const C = node ? require("../basic_utility/common_model.js") : root.BUCommon;
  const {H, text} = C;
  const {fail, recorder, table, vars} = H;
  const s = x => String(x);

  // ================================ SHA-256（UTF-8 のバイト列）================================
  const K = new Uint32Array([
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2]);
  const ror = (x, n) => (x >>> n) | (x << (32 - n));
  function sha256(str) {
    const msg = new TextEncoder().encode(str), len = msg.length, total = ((len + 9 + 63) >> 6) << 6;
    const buf = new Uint8Array(total);
    buf.set(msg); buf[len] = 0x80;
    const dv = new DataView(buf.buffer);
    dv.setUint32(total - 4, (len * 8) >>> 0); dv.setUint32(total - 8, Math.floor(len / 2 ** 29));
    const h = new Uint32Array([0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19]), w = new Uint32Array(64);
    for (let off = 0; off < total; off += 64) {
      for (let i = 0; i < 16; ++i) w[i] = dv.getUint32(off + 4 * i);
      for (let i = 16; i < 64; ++i) {
        const a = w[i - 15], b = w[i - 2];
        w[i] = w[i - 16] + (ror(a, 7) ^ ror(a, 18) ^ (a >>> 3)) + w[i - 7] + (ror(b, 17) ^ ror(b, 19) ^ (b >>> 10));
      }
      let [a, b, c, d, e, f, g, k] = h;
      for (let i = 0; i < 64; ++i) {
        const t1 = (k + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i]) | 0;
        const t2 = ((ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c))) | 0;
        k = g; g = f; f = e; e = (d + t1) | 0; d = c; c = b; b = a; a = (t1 + t2) | 0;
      }
      h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += k;
    }
    return Array.from(h, x => x.toString(16).padStart(8, "0")).join("").toUpperCase();
  }

  // ================================ Python の文字列・正規表現 ================================
  const PS = "[\\t\\n\\v\\f\\r \\x1c-\\x1f\\x85\\xa0\\u1680\\u2000-\\u200a\\u2028\\u2029\\u202f\\u205f\\u3000]";
  const PW = "[\\p{L}\\p{N}_]";
  const STRIP = new RegExp(`^${PS}+|${PS}+$`, "gu");
  const pyStrip = t => t.replace(STRIP, "");
  // repr(str)：' を含み " を含まないときだけ " で囲む。印字できない文字は \xHH・\uHHHH
  function pyRepr(t) {
    const q = t.includes("'") && !t.includes('"') ? '"' : "'";
    let out = q;
    for (const ch of t) {
      const c = ch.codePointAt(0);
      if (ch === q || ch === "\\") out += "\\" + ch;
      else if (ch === "\t") out += "\\t";
      else if (ch === "\n") out += "\\n";
      else if (ch === "\r") out += "\\r";
      else if (ch !== " " && /[\p{C}\p{Z}]/u.test(ch)) out += c < 0x100 ? `\\x${c.toString(16).padStart(2, "0")}` : c < 0x10000 ? `\\u${c.toString(16).padStart(4, "0")}` : `\\U${c.toString(16).padStart(8, "0")}`;
      else out += ch;
    }
    return out + q;
  }
  const pyList = xs => `[${xs.map(pyRepr).join(", ")}]`;

  // bundle.py の TOKENS・DIRECTIVE。^（MULTILINE）は「先頭か \n の直後」、\w+\b は \w の最長一致と同じ
  const TOKENS = /\/\/[^\n]*|\/\*[\s\S]*?\*\/|(?:u8|u|U|L)?R"([^ ()\\\t\r\n]{0,16})\([\s\S]*?\)\1"|"(?:\\[\s\S]|[^"\\])*"|(?<![0-9A-Za-z_])'(?:\\[^\n]|[^'\\\n])*'/g;
  const DIRECTIVE = new RegExp(`(?<![^\\n])[ \\t]*#[ \\t]*(${PW}+)([^\\n]*)`, "gu");
  const COMMENTS = /\/\/[^\n]*|\/\*[\s\S]*?\*\//g;
  const CLASSIC = new RegExp(`^${PS}*#${PS}*ifndef${PS}+(${PW}+)${PS}*\\n${PS}*#${PS}*define${PS}+\\1(?!${PW})`, "u");
  const INCLUDE = /^([<"])([^>"\n]+)[>"][ \t]*(?:\/\/[^\n]*|\/\*[^\n]*?\*\/[ \t]*)?$/;
  const IFS = new Set(["if", "ifdef", "ifndef"]);

  // 行頭の指令のうち、コメント・文字列・raw string の中にないもの（skipped は中にあって無視したもの）
  function directives(source) {
    const spans = [...source.matchAll(TOKENS)].map(m => [m.index, m.index + m[0].length]);
    const matches = [], skipped = [];
    for (const m of source.matchAll(DIRECTIVE)) {
      const pos = source.indexOf("#", m.index);
      let lo = 0, hi = spans.length;
      while (lo < hi) { const mid = (lo + hi) >> 1; if (spans[mid][0] <= pos) lo = mid + 1; else hi = mid; }
      const d = {index: m.index, end: m.index + m[0].length, key: m[1], arg: m[2], line: source.slice(0, m.index).split("\n").length};
      if (lo - 1 >= 0 && pos < spans[lo - 1][1]) skipped.push(d);
      else matches.push(d);
    }
    return {matches, skipped};
  }

  // ================================ 仮のファイル ================================
  const norm = p => {
    const out = [];
    for (const part of p.split("/")) {
      if (part === "" || part === ".") continue;
      if (part === "..") out.pop();
      else out.push(part);
    }
    return "/" + out.join("/");
  };
  const dirname = p => p.slice(0, p.lastIndexOf("/")) || "/";
  const basename = p => p.slice(p.lastIndexOf("/") + 1);
  const resolve = (base, name) => {
    if (name.startsWith("//")) fail(`「//」で始まるパス ${name} は図では扱いません（POSIX では // が特別な意味を持つことがあります）。`);
    return norm(name.startsWith("/") ? name : `${base}/${name}`);
  };
  // 「=== パス」の行で区切ったファイル。各ファイルは末尾の空行を除き、改行 1 つで終える
  function parseFiles(inp, rootDir) {
    const t = text(inp, "files", {max: 4000, name: "ファイル"}).replace(/\r\n?/g, "\n");
    if (/[\u0000-\u0008\u000b-\u001f\u007f]/.test(t)) fail("ファイルには制御文字（改行とタブ以外）を入れないでください。");
    const files = new Map(), order = [];
    let cur = null;
    const close = () => {
      if (!cur) return;
      while (cur.lines.length && !cur.lines[cur.lines.length - 1].trim()) cur.lines.pop();
      files.set(cur.path, cur.lines.length ? cur.lines.join("\n") + "\n" : "");
    };
    for (const line of t.split("\n")) {
      const m = /^===[ \t]+(.*?)[ \t]*$/.exec(line);
      if (m) {
        close();
        const rel = m[1];
        if (!rel || rel.startsWith("/") || /(^|\/)\.\.?(\/|$)/.test(rel) || rel.endsWith("/") || rel.includes("//")) fail(`ファイル名「${rel}」は ${rootDir} からの相対パス（. や .. を含まない）にしてください。`);
        const path = `${rootDir}/${rel}`;
        if (files.has(path)) fail(`ファイル ${rel} が 2 回あります。`);
        cur = {path, lines: []};
        files.set(path, "");
        order.push(path);
      } else if (cur) cur.lines.push(line);
      else if (line.trim()) fail("最初の行は「=== ファイル名」にしてください。");
    }
    close();
    if (!order.length) fail("ファイルを 1 つ以上書いてください（「=== main.cpp」の行のあとに中身）。");
    if (order.length > 10) fail("ファイルは 10 個までにしてください。");
    const dirs = new Set();
    for (const p of order) for (let d = dirname(p); d !== "/"; d = dirname(d)) dirs.add(d);
    for (const p of order) if (dirs.has(p)) fail(`${p.slice(rootDir.length + 1)} はフォルダにも使われています。`);
    return {files, order, dirs, rootDir, rel: p => (p.startsWith(rootDir + "/") ? p.slice(rootDir.length + 1) : p)};
  }

  class BundleError extends Error {}
  class OSErrorPy extends Error {}
  const LIMIT = 60;
  const readFile = (fs, path) => {
    if (fs.files.has(path)) return fs.files.get(path);
    if (fs.dirs.has(path) || path === "/" || path === fs.rootDir) throw new OSErrorPy(`[Errno 21] Is a directory: ${pyRepr(path)}`);
    throw new OSErrorPy(`[Errno 2] No such file or directory: ${pyRepr(path)}`);
  };

  // bundle.py の Bundler。on(type, data) で手順を知らせる
  class Bundler {
    constructor(fs, includeDirs, on = () => {}) {
      this.fs = fs; this.includeDirs = includeDirs; this.on = on;
      this.unconditional = new Set(); this.active = new Set(); this.dependencies = new Set(); this.edges = []; this.info = new Map(); this.calls = 0;
    }
    find(name, parent, quoted) {
      for (const dir of (quoted ? [parent] : []).concat(this.includeDirs)) {
        const cand = resolve(dir, name);
        if (this.fs.files.has(cand)) return cand;
      }
      return null;
    }
    expand(path, unconditional = true) {
      if (++this.calls > LIMIT) fail(`展開が ${LIMIT} 回を超えました（図ではここまで）。guard のないヘッダの繰り返しを減らしてください。`);
      const raw = readFile(this.fs, path).replace(/\r\n?/g, "\n"), splices = (raw.match(/\\\r?\n/g) || []).length;
      const source = raw.replace(/\\\r?\n/g, "");
      const {matches, skipped} = directives(source);
      const once = matches.some(m => m.key === "pragma" && pyStrip(m.arg) === "once");
      const classic = CLASSIC.exec(source.replace(COMMENTS, ""));
      let wholeGuard = false;
      if (classic) {
        let nesting = 0;
        for (const m of matches) {
          if (IFS.has(m.key)) ++nesting;
          else if (m.key === "endif" && --nesting === 0) { wholeGuard = !pyStrip(source.slice(m.end).replace(COMMENTS, "")); break; }
        }
      }
      const guarded = once || wholeGuard;
      this.dependencies.add(path);
      this.info.set(path, {once, classic: classic ? classic[1] : null, wholeGuard, guarded});
      this.on("read", {path, source, splices, matches, skipped, once, classic: classic ? classic[1] : null, wholeGuard, unconditional});
      if (guarded && this.unconditional.has(path)) { this.on("already", {path}); return `// already included: ${basename(path)}\n`; }
      if (this.active.has(path)) {
        if (guarded) { this.on("cycle", {path}); return `// guarded cycle: ${basename(path)}\n`; }
        throw new BundleError(`unguarded include cycle: ${path}`);
      }
      if (guarded && unconditional) this.unconditional.add(path);
      this.active.add(path);
      const guard = "CP_BUNDLE_" + sha256(path), output = [`// begin: ${basename(path)}\n`];
      if (once) output.push(`#ifndef ${guard}\n#define ${guard}\n`);
      this.on("begin", {path, guard, once, unconditional: guarded && unconditional});
      let cursor = 0, depth = 0;
      for (const m of matches) {
        const key = m.key, argument = pyStrip(m.arg);
        let replacement = null;
        if (IFS.has(key)) ++depth;
        else if (key === "endif") --depth;
        else if (key === "pragma" && argument === "once") replacement = "// pragma once replaced by bundle guard";
        else if (key === "include" || key === "include_next") {
          const inc = INCLUDE.exec(argument);
          if (key !== "include" || !inc) throw new BundleError(`only literal #include is supported: ${path}: ${argument}`);
          const local = this.find(inc[2], dirname(path), inc[1] === '"');
          if (local !== null) {
            this.edges.push([path, local]);
            // ファイル全体を囲む guard の #ifndef は条件に数えない（bundle.py の depth == int(whole_guard)）
            const base = wholeGuard ? 1 : 0;
            this.on("include", {path, line: m.line, name: inc[2], quoted: inc[1] === '"', local, depth, base, unconditional: unconditional && depth === base});
            replacement = this.expand(local, unconditional && depth === base);
            this.on("back", {path, local});
          } else if (inc[1] === '"') throw new BundleError(`missing quoted include ${pyRepr(inc[2])} in ${path}`);
          else this.on("system", {path, line: m.line, name: inc[2]});
        }
        if (replacement !== null) { output.push(source.slice(cursor, m.index), replacement); cursor = m.end; }
      }
      output.push(source.slice(cursor));
      if (once) output.push(`\n#endif // ${guard}\n`);
      output.push(`\n// end: ${basename(path)}\n`);
      this.active.delete(path);
      const result = output.join("");
      this.on("end", {path, text: result});
      return result;
    }
  }

  // ================================ 図の部品 ================================
  const short = t => t.replace(/CP_BUNDLE_([0-9A-F]{8})[0-9A-F]{56}/g, "CP_BUNDLE_$1…");
  const lineRows = (t, max) => {
    const ls = t.split("\n");
    if (ls.length && ls[ls.length - 1] === "") ls.pop();
    const rows = ls.slice(0, max).map((l, i) => [s(i + 1), short(l).replace(/\t/g, "    ") || " "]);
    if (ls.length > max) rows.push(["…", `（残り ${ls.length - max} 行）`]);
    return rows;
  };
  function graphOf(fs, edges, active, current) {
    const idx = new Map(fs.order.map((p, i) => [p, i])), uniq = [], seen = new Map();
    for (const [a, b] of edges) { const k = `${a}\n${b}`; if (!seen.has(k)) { seen.set(k, uniq.length); uniq.push([idx.get(a), idx.get(b)]); } }
    const cur = current ? seen.get(`${current[0]}\n${current[1]}`) : undefined;
    return {n: fs.order.length, edges: uniq, directed: true, labels: fs.order.map(fs.rel), active: [...active].map(p => idx.get(p)), activeEdges: cur === undefined ? [] : [cur]};
  }
  const guardKind = i => (!i ? "（まだ読んでいない）" : i.once ? "#pragma once" : i.wholeGuard ? `#ifndef ${i.classic}` : i.classic ? `#ifndef ${i.classic}（全体ではない）` : "なし");

  // ================================ bundle ================================
  function bundleMode(inp) {
    const fs = parseFiles(inp, "/work");
    const srcName = String(inp.source === undefined ? "" : inp.source).trim();
    if (!srcName) fail("展開するファイルを入れてください。");
    const extra = String(inp.include === undefined ? "" : inp.include).trim();
    const dirsIn = extra ? extra.split(/\s+/) : [];
    if (dirsIn.length > 4) fail("-I は 4 個までにしてください。");
    const includeDirs = ["/work", ...dirsIn.map(d => resolve("/work", d))];
    const {steps, emit} = recorder();
    let current = null;
    const b = new Bundler(fs, includeDirs, (type, d) => {
      const name = fs.rel(d.path);
      const state = (hot, edge) => [
        {title: "include の関係（矢印は include する向き、太い頂点は展開中）", graph: graphOf(fs, b.edges, b.active, edge)},
        table("ファイルの状態", ["ファイル", "guard", "無条件に展開済み", "展開中"], fs.order.map(p => [fs.rel(p), guardKind(b.info.get(p)), b.unconditional.has(p) ? "済" : "", b.active.has(p) ? "中" : ""]),
          {hot: hot === undefined ? [] : [fs.order.indexOf(hot)]})];
      if (type === "read") {
        const rows = [...d.matches.map(m => [m.line, m, ""]), ...d.skipped.map(m => [m.line, m, "skip"])].sort((x, y) => x[0] - y[0]).map(([line, m, how]) => {
          const a = pyStrip(m.arg);
          const what = how ? "コメント・文字列の中なので無視" : IFS.has(m.key) ? "条件の始まり（深さ +1）" : m.key === "endif" ? "条件の終わり（深さ −1）" : m.key === "pragma" && a === "once" ? "bundle の guard に置き換える"
            : m.key === "include" || m.key === "include_next" ? "include を調べる" : "そのまま残す";
          return [s(line), `#${m.key}`, short(a) || " ", what];
        });
        const kind = d.once ? "#pragma once があるので、bundle が CP_BUNDLE_<パスの SHA-256> の guard で囲みます" : d.wholeGuard ? `先頭の #ifndef ${d.classic} / #define ${d.classic} がファイル全体を囲む guard なので、そのまま残します`
          : d.classic ? `#ifndef ${d.classic} で始まりますが、対応する #endif の後ろにも中身があるので全体の guard ではありません` : "guard がありません（include するたびに展開します）";
        emit(`${name} を読む`, `${d.splices ? `行末の \\ による行の継続を ${d.splices} か所つなぎ、` : ""}行頭の指令を ${d.matches.length} 個見つけました${d.skipped.length ? `（コメント・文字列の中の ${d.skipped.length} 個は無視）` : ""}。${kind}。${d.unconditional ? "" : "条件（#if など）の中からの include です。"}`,
          {file: name}, [table(`${name} の指令（行の継続をつないだ後の行番号）`, ["行", "指令", "引数", "扱い"], rows, {empty: "指令がありません。"}), ...state(d.path)]);
      } else if (type === "already") {
        emit(`${name} は展開済み`, `guard 付きで、条件の外ですでに展開したので、中身の代わりに「// already included: ${basename(d.path)}」とだけ書きます。`, {file: name}, state(d.path, current));
      } else if (type === "cycle") {
        emit(`${name} は展開中（循環）`, `${name} の展開の途中で、また ${name} を include しました。guard 付きなので「// guarded cycle: ${basename(d.path)}」と書いて止めます（guard がなければエラーです）。`, {file: name}, state(d.path, current));
      } else if (type === "begin") {
        emit(`${name} を展開し始める`, `「// begin: ${basename(d.path)}」を書きます。${d.once ? `#pragma once の代わりに #ifndef / #define ${short(d.guard)} で囲みます（パスごとに決まる名前なので、2 回目以降の本文はコンパイラが読み飛ばします）。` : ""}${d.unconditional ? "条件の外で guard 付きなので、無条件に展開済みとして記録します（次からは中身を書きません）。" : ""}`,
          {file: name}, state(d.path, current));
      } else if (type === "include") {
        current = [d.path, d.local];
        emit(`${name} ${d.line} 行目：#include ${d.quoted ? `"${d.name}"` : `<${d.name}>`}`, `${d.quoted ? `"…" なので ${fs.rel(dirname(d.path)) || "."}（このファイルのフォルダ）、cwd、-I の順に` : "<…> なので cwd と -I の順に"}探し、${fs.rel(d.local)} が見つかりました。この行をその展開に置き換えます。${d.depth > d.base ? `条件の深さ ${d.depth - d.base} の中なので、展開しても「無条件に展開済み」にはしません（先の #if 0 で消えても、後の include で本文が残るように）。` : d.base ? "ファイル全体を囲む guard の #ifndef の中ですが、これは条件に数えません（このファイルの本文が読まれるなら、この include も読まれます）。" : ""}`,
          {file: name, include: fs.rel(d.local)}, state(d.path, current));
      } else if (type === "system") {
        emit(`${name} ${d.line} 行目：#include <${d.name}>`, `cwd と -I に ${d.name} がないので、システムのヘッダとしてそのまま残します。`, {file: name}, state(d.path));
      } else if (type === "back") {
        current = null;
      } else if (type === "end") {
        emit(`${name} の展開が終わる`, `「// end: ${basename(d.path)}」を書いて、${b.active.size ? "include した側へ戻ります" : "終わります"}。${name} の展開は ${d.text.split("\n").length - 1} 行です。`, {file: name},
          [table(`${name} の展開`, ["行", "内容"], lineRows(d.text, 40)), ...state(d.path)]);
      }
    });
    emit("bundle の設定", `cwd は /work です。${srcName} を展開します。"…" の include はそのファイルのフォルダ → cwd → -I、<…> は cwd → -I の順に探します（-I：${dirsIn.join(" ") || "なし"}）。条件（#if）は評価せず、すべての分岐のローカルヘッダを展開します。`,
      {source: srcName}, [vars("設定", [["展開するファイル", srcName], ["検索するフォルダ", includeDirs.join(" ")]]),
        table("ファイル", ["ファイル", "行数"], fs.order.map(p => [fs.rel(p), s(fs.files.get(p).split("\n").length - 1)]))]);
    let out;
    try {
      out = b.expand(resolve("/work", srcName));
    } catch (e) {
      if (!(e instanceof BundleError || e instanceof OSErrorPy)) throw e;
      const msg = `bundle: ${e.message}`;
      emit("エラー（終了コード 2）", `${e instanceof BundleError ? "BundleError" : "OSError"} を受けて、標準エラーに「${short(msg)}」と書き、終了コード 2 で止まります。出力は書きません。`, {error: msg},
        [vars("エラー", [["メッセージ", short(msg)]]), {title: "include の関係（矢印は include する向き、太い頂点は展開中）", graph: graphOf(fs, b.edges, b.active, current)}]);
      return {steps, result: {status: "終了コード 2", error: short(msg), dependencies: s(b.dependencies.size)}, raw: `exit 2 | ${msg}`};
    }
    const lines = out.split("\n").length - 1;
    emit("出力", `展開した結果は ${lines} 行です。システムのヘッダの include だけが残っているので、ローカルの include パスなしでコンパイルできます。--check を付けると、この出力を一時フォルダで C++17 としてコンパイルしてから書きます。`, {},
      [table(`出力（${lines} 行）`, ["行", "内容"], lineRows(out, 150))]);
    return {steps, result: {status: "終了コード 0", lines: s(lines), expanded: s(b.calls), dependencies: [...b.dependencies].map(fs.rel).sort().join(" ")}, raw: `exit 0\n${out}`};
  }

  // ================================ ci（verify_ci.py）================================
  const words = (inp, key, name, max) => {
    const t = String(inp[key] === undefined ? "" : inp[key]).trim(), xs = t ? t.split(/[\s,]+/) : [];
    if (xs.length > max) fail(`${name}は ${max} 個までにしてください。`);
    return xs;
  };
  function ciMode(inp) {
    const fs = parseFiles(inp, "/repo");
    const local = words(inp, "local", "local", 6), online = words(inp, "online", "online", 6);
    const how = inp.run;
    if (!["full", "offline", "resolve_only"].includes(how)) fail("実行のしかたを選んでください。");
    const untracked = new Set(words(inp, "untracked", "追跡していないファイル", 10)), noverify = new Set(words(inp, "noverify", "verification が空の対象", 10));
    const verify = inp.verify, docs = inp.docs;
    if (!["pass", "fail", "no_result"].includes(verify)) fail("verify の結果を選んでください。");
    if (!["ok", "fail"].includes(docs)) fail("docs の結果を選んでください。");
    const {steps, emit} = recorder();
    const flag = how === "offline" ? " --offline" : how === "resolve_only" ? " --resolve-only" : "";
    const targets = local.concat(how === "offline" ? [] : online);
    emit("targets.json を読む", `python3 tools/verify_ci.py${flag}。.competitive-verifier/targets.json の local ${local.length} 個${how === "offline" ? "だけ（--offline なので online は使いません）" : ` と online ${online.length} 個`}が対象です。出力先 build/verifier/ を作ります。`,
      {targets: targets.join(" ")}, [table("対象", ["種類", "ファイル"], [...local.map(t => ["local", t]), ...online.map(t => [how === "offline" ? "online（使わない）" : "online", t])], {empty: "対象がありません。"})]);
    const sources = new Set(), allEdges = [];
    const fsPanel = (hot, edges) => ({title: "include の関係（対象から集めた依存）", graph: {...graphOf(fs, edges, new Set(), null), active: hot.map(p => fs.order.indexOf(p)).filter(i => i >= 0)}});
    const thrown = (kind, msg, why) => {
      emit(`${kind}（失敗）`, why, {error: kind}, [vars("エラー", [["種類", kind], ["メッセージ", msg || "（なし）"]])]);
      return {steps, result: {status: `${kind} で終了（終了コード 1）`, sources: [...sources].sort().join(" ") || "（なし）", written: "（なし）"}, raw: `throw ${kind}${msg ? " " + msg : ""}`};
    };
    for (const t of targets) {
      const b = new Bundler(fs, ["/repo"]);
      try {
        b.expand(resolve("/repo", t));
      } catch (e) {
        if (e instanceof BundleError) return thrown("BundleError", e.message, `${t} の依存を集める途中で bundle.py が BundleError を送出しました：${e.message}。verify_ci.py は受け止めないので、ここで止まります。`);
        if (e instanceof OSErrorPy) { const kind = e.message.startsWith("[Errno 21]") ? "IsADirectoryError" : "FileNotFoundError"; return thrown(kind, e.message, `対象 ${t} を読めません（${e.message}）。`); }
        throw e;
      }
      const deps = [...b.dependencies].map(fs.rel).sort();
      deps.forEach(d => sources.add(d));
      allEdges.push(...b.edges);
      emit(`依存を集める：${t}`, `Bundler([ROOT]).expand(ROOT / ${t}) で展開し、読んだファイル ${deps.length} 個（${deps.join(" ")}）を ROOT からの相対パスで sources に加えます。展開した文字列は使いません。`,
        {target: t}, [fsPanel([resolve("/repo", t)], allEdges), table("sources", ["ファイル"], [...sources].sort().map(x => [x]), {hot: [...sources].sort().map((x, i) => (deps.includes(x) ? i : -1)).filter(i => i >= 0)})]);
    }
    const sorted = [...sources].sort();
    const files = new Set(sorted.filter(x => !untracked.has(x)));
    emit("oj-resolve", `competitive-verifier の oj-resolve に --no-bundle --include ${sorted.join(" ") || "（なし）"} を渡し、問題の設定と依存を解決します。上流の resolver は Git で追跡しているファイルだけを読みます。`, {},
      [table("resolver の結果", ["ファイル", "追跡", "verification"], sorted.map(x => [x, files.has(x) ? "○" : "×（未コミット）", !files.has(x) ? "—" : targets.includes(x) ? (noverify.has(x) ? "空" : "あり") : "（対象ではない）"]), {empty: "ファイルがありません。"})]);
    const missing = sorted.filter(x => !files.has(x));
    if (missing.length || targets.some(t => noverify.has(t))) {
      const msg = `unresolved/untracked source or empty verification: ${pyList(missing)}; commit files before running CI`;
      return thrown("RuntimeError", msg, `${missing.length ? `resolver の結果にない（追跡していない）ファイル ${missing.join(" ")} があります` : `verification が空の対象 ${targets.filter(t => noverify.has(t)).join(" ")} があります`}。空の成功結果を作らないよう RuntimeError で止まります。`);
    }
    const written = ["resolved.json"];
    emit("resolved.json を書く", `依存がすべて resolver の結果にあり、どの対象にも verification があるので、build/verifier/resolved.json に書きます。${how === "resolve_only" ? "--resolve-only なので、ここで終了コード 0 で終わります。" : ""}`, {}, [vars("書いたもの", [["ファイル", written.join(" ")]])]);
    if (how === "resolve_only") return {steps, result: {status: "終了コード 0", sources: sorted.join(" ") || "（なし）", written: written.join(" ")}, raw: `exit 0 | ${sorted.join(" ")} | ${written.join(" ")}`};
    const code = verify === "pass" ? 0 : 1;
    if (verify !== "no_result") written.push("result.json");
    emit("verify", `古い result.json を消してから（失敗したときに前の成功結果を使わないため）、verify --check-error --timeout 600 --tle 10 を実行します。${verify === "pass" ? "すべて通り、result.json を書きました（終了コード 0）。" : verify === "fail" ? "失敗した検証があり、result.json は書きましたが終了コードは 1 です。" : "result.json を書く前に失敗しました（終了コード 1）。"}`,
      {verify}, [vars("verify", [["終了コード", s(code)], ["result.json", verify === "no_result" ? "なし" : "あり"]])]);
    if (verify !== "no_result") {
      if (docs === "fail") return thrown("CalledProcessError", "", `result.json があるので docs を実行しましたが、失敗しました。check=True なので CalledProcessError で止まります。`);
      written.push("docs");
      emit("docs", `result.json があるので docs を実行し、build/verifier/docs/ に Jekyll の文書を作ります（sources と docs/basic_utility・docs/union_find・docs/range_query・docs/string_algorithm を含める）。`, {}, [vars("書いたもの", [["ファイル", written.join(" ")]])]);
    }
    emit("終了", `verify の終了コード ${code} をそのまま返します。${code ? "検証の失敗が CI の失敗になります。" : ""}`, {}, [vars("結果", [["終了コード", s(code)], ["書いたもの", written.join(" ")]])]);
    return {steps, result: {status: `終了コード ${code}`, sources: sorted.join(" ") || "（なし）", written: written.join(" ")}, raw: `exit ${code} | ${sorted.join(" ")} | ${written.join(" ")}`};
  }

  const MODELS = {bundle: bundleMode, ci: ciMode};
  const run = (id, input) => {
    if (!MODELS[id]) fail(`モード ${id} はありません。`);
    return MODELS[id](input);
  };
  const api = {MODES: Object.keys(MODELS), sha256, pyRepr, pyStrip, directives, Bundler, run};
  if (node) module.exports = api;
  root.DevBuild = api;
})(typeof window === "undefined" ? globalThis : window);
