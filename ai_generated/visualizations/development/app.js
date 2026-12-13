/* 開発・検証ツール（development）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * テストデータの生成と差分テストの 2 件は generation_model.js（DevGeneration）、提出用バンドラと CI の 2 件は build_model.js（DevBuild）、
 * デバッグ出力・対話の中継・複数 seed の評価の 3 件は runtime_model.js（DevRuntime）。
 * どのモデルも tools/ の Python・basic_utility/debug.hpp を実際に動かした結果との乱択の突き合わせで、出力が一致することを確かめている。
 */
/* global Viewer, Figures, DevGeneration, DevBuild, DevRuntime */
(function () {
  "use strict";
  const F = Figures;
  const range = n => Array.from({length: n}, (_, i) => i);

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.graph) {
        const g = panel.graph;
        if (!g.n) { empty(panel.empty || "頂点がありません。"); continue; }
        F.graph(target, {n: g.n, edges: g.edges, tree: !!g.tree, undirected: !g.directed && !g.tree, circle: !g.tree, labels: g.labels || range(g.n).map(String), sublabels: g.sub,
          activeVertices: g.active || [], activeEdges: g.activeEdges || [], nodeClasses: g.classes}, null, {title: panel.title});
      } else if (panel.geo) {
        F.geo(target, {...panel.geo, title: panel.title, empty: panel.geo.empty || panel.empty || "描くものがありません。"});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "値がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title, cols: panel.cols,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND = [["now", "いま見ている行・値"], ["changed", "この手順で変わった値"]];
  const LEGEND_GRAPH = [["now", "いま見ている頂点"], ["edge-now", "いま足した辺"], ["edge", "辺"]];
  const MODELS = {G: () => DevGeneration, B: () => DevBuild, R: () => DevRuntime};
  const mode = (id, model, menuGroup, def) => ({legend: LEGEND, ...def, id, menuGroup, run: input => MODELS[model]().run(id, input), draw: drawPanels});
  const str = (key, label, hint) => ({key, label, type: "string", hint});
  const choice = (key, label, options, hint) => ({key, label, type: "choice", options, hint});
  const textField = (key, label, hint, rows = 8) => ({key, label, type: "text", hint, rows});
  const BOOL = [["false", "False"], ["true", "True"]];
  const PYTHON = "tools/ の Python を実際に動かした結果との乱択の突き合わせで、出力が一致することを確かめています。";

  const G1 = "テスト生成・差分テスト", G2 = "提出・CI", G3 = "実行・観察";

  // ================================ bundle・ci の例のファイル ================================
  const DIAMOND = `=== main.cpp
#include <iostream>
#include "lib/a.hpp"
#include "lib/b.hpp"
int main() { std::cout << f() + g() << '\\n'; }
=== lib/a.hpp
#pragma once
#include "common.hpp"
inline int f() { return K; }
=== lib/b.hpp
#ifndef B_HPP
#define B_HPP
#include "common.hpp"
inline int g() { return 2 * K; }
#endif
=== lib/common.hpp
#pragma once
constexpr int K = 7;`;
  const CONDITIONAL = `=== main.cpp
#if 0
#include "a.hpp"
#endif
#include "a.hpp"
int main() { return value(); }
=== a.hpp
#pragma once
inline int value() { return 0; }`;
  const GUARD_BODY = `=== main.cpp
#include "a.hpp"
#include "b.hpp"
int main() { return a + b; }
=== a.hpp
#ifndef A_HPP
#define A_HPP
#include "b.hpp"
const int a = 1;
#endif
=== b.hpp
#ifndef B_HPP
#define B_HPP
const int b = 2;
#endif`;
  const CYCLE = `=== main.cpp
#include "a.hpp"
int main() { return a() + b(); }
=== a.hpp
#pragma once
#include "b.hpp"
inline int a() { return 1; }
=== b.hpp
#pragma once
#include "a.hpp"
inline int b() { return 2; }`;
  const CYCLE_BAD = `=== main.cpp
#include "a.hpp"
int main() {}
=== a.hpp
#include "b.hpp"
=== b.hpp
#include "a.hpp"`;
  const XMACRO = `=== main.cpp
enum Color {
#define X(name) name,
#include "colors.def"
#undef X
};
const char* names[] = {
#define X(name) #name,
#include "colors.def"
#undef X
};
int main() {}
=== colors.def
X(red)
X(green)`;
  const TRICKY = `=== main.cpp
// #include "missing.hpp" はコメントの中
const char* s = "#include \\"missing.hpp\\"";
const char* r = R"x(
#include "missing.hpp"
)x";
int big = 1'000'000;
#inc\\
lude "a.hpp"
int main() {}
=== a.hpp
#pragma once
int a = 1;`;
  const MISSING = `=== main.cpp
#include <vector>
#include "util.hpp"
int main() {}`;
  const ANGLE = `=== main.cpp
#include <a.hpp>
#include <vector>
int main() {}
=== lib/a.hpp
#pragma once
int a;`;
  const MACRO = `=== main.cpp
#define HEADER "a.hpp"
#include HEADER
int main() {}
=== a.hpp
int a;`;
  const CI_FILES = `=== verify/unionfind.test.cpp
#define PROBLEM "https://judge.yosupo.jp/problem/unionfind"
#include "union_find/union_find.hpp"
int main() {}
=== union_find/union_find.hpp
#pragma once
#include <vector>
#include "basic_utility/fast_io.hpp"
struct UnionFind {};
=== basic_utility/fast_io.hpp
#pragma once
#include <cstdio>
=== verify/smoke.test.cpp
#define STANDALONE
#include "basic_utility/fast_io.hpp"
int main() {}`;
  const ci = (over = {}) => ({files: CI_FILES, local: "verify/smoke.test.cpp", online: "verify/unionfind.test.cpp", run: "full", untracked: "", noverify: "", verify: "pass", docs: "ok", ...over});
  const rnd = (over = {}) => ({kind: "tree", seed: "1", n: "8", components: "", m: "0", multi: "false", loops: "false", bound: "5", ...over});
  const stress = (runs, over = {}) => ({compare: "tokens", seed: "1", timeout: "2", runs, ...over});
  const dbg = (values, over = {}) => ({values, defines: "CP_ENABLE_DEBUG", max_depth: "8", max_items: "32", max_string: "256", ...over});
  const inter = (script, over = {}) => ({script, timeout: "10", idle_timeout: "2", max_bytes: "1048576", ...over});
  const bench = (runs, over = {}) => ({goal: "maximize", regex: "Score\\s*=\\s*([-+0-9.eE]+)", seeds: "0 1 2", generator_failures: "", runs, ...over});

  const modes = [
    // ================================ テスト生成・差分テスト ================================
    mode("random", "G", G1, {
      title: "再現できるテストデータ random_data", legend: LEGEND_GRAPH, keywords: "random random_data 乱数 seed SplitMix64 below shuffle sample 木 森 グラフ DAG 多角形 テストデータ 生成",
      doc: "../../docs/development/random_data.md", source: "../../tools/cp_tools/random_data.py",
      fields: [choice("kind", "生成するもの", [["tree", "tree（木）"], ["forest", "forest（森）"], ["undirected_graph", "undirected_graph（無向グラフ）"], ["dag", "dag（DAG）"], ["simple_polygon", "simple_polygon（単純多角形）"]]),
        str("seed", "seed", "整数（負でもよい。64 ビットに丸める）"), str("n", "n（頂点の数）", "0〜24"), str("components", "components（森・無向グラフの成分の数）", "無向グラフでは空なら None（指定しない）"),
        str("m", "m（無向グラフ・DAG の辺の数）"), choice("multi", "multi（多重辺を許す）", BOOL), choice("loops", "loops（自己ループを許す）", BOOL), str("bound", "bound（多角形の |x| の上限）", "1〜100")],
      stageNote: "SplitMix64 の next_u64 と、偏りのない below(n)。同じ seed なら Python と同じ列",
      resultLabels: {n: "頂点の数", m: "辺の数", edges: "辺（並び順のまま）", points: "頂点（反時計回り）", calls: "next_u64 を呼んだ回数"},
      examples: [{name: "木（seed 1、n = 8）", input: rnd()},
        {name: "森（成分 3 個）", input: rnd({kind: "forest", n: "9", components: "3", seed: "7"})},
        {name: "無向グラフ（成分 2 個、m = 9）", input: rnd({kind: "undirected_graph", n: "8", m: "9", components: "2", seed: "3"})},
        {name: "無向グラフ（多重辺と自己ループ、components = None）", input: rnd({kind: "undirected_graph", n: "4", m: "8", multi: "true", loops: "true", seed: "11"})},
        {name: "DAG（n = 6、m = 7）", input: rnd({kind: "dag", n: "6", m: "7", seed: "5"})},
        {name: "単純多角形（放物線の上の 7 点）", input: rnd({kind: "simple_polygon", n: "7", bound: "5", seed: "2"})},
        {name: "負の seed（2 の補数で 64 ビットに丸める）", input: rnd({seed: "-1", n: "6"})},
        {name: "作れない辺の数（ValueError）", input: rnd({kind: "undirected_graph", n: "4", m: "7", seed: "1"})},
        {name: "成分の数が多すぎる（ValueError）", input: rnd({kind: "forest", n: "3", components: "4"})}],
      points: ["Random は SplitMix64 です。状態に 0x9E3779B97F4A7C15 を足し、xor・シフト・掛け算で混ぜた 64 ビットを返します。seed は 2^64 で割った余り（負なら 2 の補数）が初めの状態です。",
        "below(n) は 0〜n − 1 を一様に返します。2^64 − (2^64 mod n) 以上の値を捨てて引き直すので、余りの偏りがありません（棄却した回数も表に出します）。shuffle は Fisher–Yates、sample は先頭から 1 つずつ残りから選ぶ非復元抽出です。",
        "tree は頂点の番号を shuffle し、i 番目を前の頂点 below(i) につなぎます。forest はその木の辺から n − components 本を sample します。dag は shuffle した順を位相順にし、前から後ろへの組から m 本を sample します。",
        "undirected_graph は components を指定すると、大きな塊 1 つと 1 頂点の塊に分け、塊の中の木（required）を先に入れてから残りを選びます。一様な分布ではありません（docstring の注意）。simple_polygon は放物線 y = x² の上の点なので狭義凸で単純です。"],
      omissions: ["図は n ≤ 24 です。integer・bits・randbelow・choice・weighted_choice・Graph.text（入力形式の文字列）は図にしていません。", PYTHON],
    }),
    mode("stress", "G", G1, {
      title: "差分テスト stress", keywords: "stress 差分テスト ストレステスト brute naive fast generator 比較 tokens exact 失敗 保存 replay seed",
      doc: "../../docs/development/stress.md", source: "../../tools/cp_tools/stress.py",
      fields: [choice("compare", "compare（比べ方）", [["tokens", "tokens（空白で区切った字句）"], ["exact", "exact（バイト列そのまま）"]]), str("seed", "--seed（最初の seed）", "−10^9〜10^9"),
        str("timeout", "timeout（秒）", "有限の正の数"),
        textField("runs", "各 seed の実行結果（1 行 = 1 seed）", "「generator の出力 | fast の出力 | naive の出力」。改行は \\n、タブは \\t、空白は \\s、| は \\|。末尾に !exit=N か !timeout で失敗", 6)],
      stageNote: "seed ごとに generator → fast・naive。最初の失敗で止めて .stress-failures/ に保存",
      resultLabels: {message: "標準出力", status: "結果", executed: "実行した seed の数", saved: "保存したファイル"},
      examples: [{name: "すべて一致（tokens）", input: stress("3\\n1 2 3 | 6 | 6\n2\\n5 5 | 10\\n | 10\n1\\n7 | 7 | 7")},
        {name: "出力が違う（mismatch）", input: stress("2\\n1 2 | 3 | 3\n3\\n1 1 1 | 2 | 3\n1\\n5 | 5 | 5")},
        {name: "exact では末尾の改行も区別する", input: stress("1 | 5\\n | 5", {compare: "exact"})},
        {name: "tokens は \\t \\v \\f も区切りにする", input: stress("1 | 1\\t2 | 1\\s\\s2\\n")},
        {name: "fast が終了コード 1（fast_failed）", input: stress("1 | 0 !exit=1 | 0", {seed: "10"})},
        {name: "naive が時間切れ（naive_failed）", input: stress("1 | 0 | 0 !timeout", {seed: "-3"})},
        {name: "generator が失敗（generator_failed）", input: stress("1 | 1 | 1\nbad !exit=2 | | ")},
        {name: "timeout が 0（ValueError）", input: stress("1 | 1 | 1", {timeout: "0"})}],
      points: ["generator の argv の {seed} を各 seed に置き換えて実行し、その標準出力をそのまま fast と naive の標準入力に渡します。各プロセスは新しいプロセスグループで動き、timeout で止めるときはグループごと SIGKILL します。",
        "fast が失敗（0 以外の終了・時間切れ）なら fast_failed、そうでなく naive が失敗なら naive_failed、どちらも成功して出力が違えば mismatch です。generator が失敗したら fast と naive は実行しません。",
        "tokens は bytes.split()（ASCII の空白 6 種で区切り、空の字句を捨てる）の列を比べるので、空白の量や末尾の改行の違いは無視します。exact はバイト列をそのまま比べます。",
        "最初に失敗した seed で止め、.stress-failures/seed-S-（一時名）/ に input.txt、各プロセスの stdout・stderr、case.json（設定と記録）を保存して終了コード 1 を返します。--replay でそのフォルダを渡すと保存した入力で実行し直せます。"],
      omissions: ["図は実際のプロセスを動かす代わりに、各 seed の出力と終了のしかたを欄に書きます。--replay は文章だけです。", PYTHON],
    }),
    // ================================ 提出・CI ================================
    mode("bundle", "B", G2, {
      title: "提出用バンドラ bundle", keywords: "bundle バンドラ bundler include 展開 提出 pragma once include guard 循環 cycle raw string 行継続 X-macro",
      doc: "../../docs/development/bundle.md", source: "../../tools/cp_tools/bundle.py",
      fields: [textField("files", "ファイル（/work の下）", "「=== パス」の行の後に中身。各ファイルの末尾には改行を 1 つ付けます", 12), str("source", "展開するファイル", "/work からの相対パス"),
        str("include", "-I（追加の検索フォルダ、空白区切り）", "空でもよい。cwd（/work）は常に先に探します")],
      stageNote: "\"…\" は自分のフォルダ → cwd → -I、<…> は cwd → -I。見つからない <…> はそのまま残す",
      resultLabels: {status: "結果", lines: "出力の行数", expanded: "展開を呼んだ回数", dependencies: "読んだファイル", error: "標準エラー"},
      examples: [{name: "ひし形の依存（common.hpp は 1 回だけ展開）", input: {files: DIAMOND, source: "main.cpp", include: ""}},
        {name: "#if 0 の中の include（後の include でもう一度展開）", input: {files: CONDITIONAL, source: "main.cpp", include: ""}},
        {name: "guard の中の include（ファイル全体の guard は条件に数えない）", input: {files: GUARD_BODY, source: "main.cpp", include: ""}},
        {name: "guard 付きの循環（guarded cycle）", input: {files: CYCLE, source: "main.cpp", include: ""}},
        {name: "X-macro（guard のないヘッダは毎回展開）", input: {files: XMACRO, source: "main.cpp", include: ""}},
        {name: "コメント・文字列・raw string の中の偽の include と行継続", input: {files: TRICKY, source: "main.cpp", include: ""}},
        {name: "-I lib で <a.hpp> を展開", input: {files: ANGLE, source: "main.cpp", include: "lib"}},
        {name: "guard のない循環（エラー）", input: {files: CYCLE_BAD, source: "main.cpp", include: ""}},
        {name: "見つからない \"…\"（エラー）", input: {files: MISSING, source: "main.cpp", include: ""}},
        {name: "マクロによる include 名（エラー）", input: {files: MACRO, source: "main.cpp", include: ""}}],
      points: ["行末の \\ による行の継続を先につなぎ、コメント・文字列・raw string・文字リテラルの中を除いた行頭の指令だけを見ます。桁区切りの 1'000'000 は文字リテラルと見なしません。",
        "#pragma once のヘッダは CP_BUNDLE_<パスの SHA-256> の #ifndef / #define で囲み、ファイル全体を囲む通常の #ifndef / #define guard はそのまま残します。guard 付きのヘッダは、条件の外で一度展開したら次からは「// already included」とだけ書きます。",
        "#if などの中の include も展開しますが、「展開済み」にはしません。先の分岐が #if 0 でも、後の include で本文が残るようにするためです（本文は複数回現れますが、guard でコンパイルは 1 回）。ファイル全体を囲む guard の #ifndef は条件に数えません。",
        "展開中のファイルをまた include したら、guard 付きなら「// guarded cycle」で止め、guard がなければ BundleError です。マクロによる include 名・include_next・見つからない \"…\" も BundleError で、CLI は終了コード 2 になります。"],
      omissions: ["図は 10 個までの仮のファイル（合わせて 4000 文字）で、/work を cwd にします。--check（展開した結果のコンパイル）・-o・--dependencies は図にしていません。", PYTHON],
    }),
    mode("ci", "B", G2, {
      title: "CI の検証の流れ verify_ci", keywords: "ci verify_ci competitive-verifier oj-resolve verify docs targets.json resolved.json result.json offline resolve-only GitHub Actions",
      doc: "../../docs/development/ci.md", source: "../../tools/verify_ci.py",
      fields: [textField("files", "リポジトリのファイル（/repo の下）", "「=== パス」の行の後に中身", 10), str("local", "targets.json の local", "空白区切り"), str("online", "targets.json の online", "空白区切り"),
        choice("run", "実行のしかた", [["full", "python3 tools/verify_ci.py"], ["offline", "--offline（local だけ）"], ["resolve_only", "--resolve-only（依存の解決まで）"]]),
        str("untracked", "Git で追跡していないファイル", "空白区切り。resolver の結果に出ない"), str("noverify", "verification が空の対象", "空白区切り"),
        choice("verify", "verify の結果", [["pass", "成功（終了コード 0）"], ["fail", "失敗した検証がある（終了コード 1）"], ["no_result", "result.json を書く前に失敗"]]),
        choice("docs", "docs の結果", [["ok", "成功"], ["fail", "失敗"]])],
      stageNote: "対象ごとに Bundler で依存を集める → oj-resolve → verify → docs",
      resultLabels: {status: "結果", sources: "依存として渡したファイル", written: "build/verifier/ に書いたもの"},
      examples: [{name: "local と online をすべて検証", input: ci()},
        {name: "--offline（standalone の smoke test だけ）", input: ci({run: "offline"})},
        {name: "--resolve-only（依存の解決だけ）", input: ci({run: "resolve_only"})},
        {name: "未コミットのヘッダがある（RuntimeError）", input: ci({untracked: "union_find/union_find.hpp"})},
        {name: "verification が空の対象（RuntimeError）", input: ci({noverify: "verify/unionfind.test.cpp"})},
        {name: "検証の失敗（終了コード 1、docs は作る）", input: ci({verify: "fail"})},
        {name: "result.json がない（docs を作らない）", input: ci({verify: "no_result"})},
        {name: "docs の失敗（CalledProcessError）", input: ci({docs: "fail"})},
        {name: "対象のファイルがない（FileNotFoundError）", input: ci({online: "verify/missing.test.cpp"})}],
      points: [".competitive-verifier/targets.json の local（standalone の smoke test）と online（問題のテストケースを取得して実行）が対象です。--offline は local だけを使います。",
        "対象ごとに Bundler([ROOT]).expand で include をたどり、読んだファイルを ROOT からの相対パスで集めます。これを oj-resolve の --include に渡すので、依存のヘッダも検証の記録に入ります。",
        "上流の resolver は Git で追跡しているファイルだけを読みます。依存が resolver の結果にないか、対象の verification が空なら、空の成功結果を作らないよう RuntimeError で止めます。",
        "古い result.json を消してから verify を実行し、result.json ができたときだけ docs で Jekyll の文書を作ります。終了コードは verify のものをそのまま返すので、検証の失敗が CI の失敗になります。"],
      omissions: ["図は competitive-verifier（oj-resolve・verify・docs）を実際には動かさず、結果を欄で選びます。GitHub Actions の workflow の各 job は解説を見てください。", PYTHON],
    }),
    // ================================ 実行・観察 ================================
    mode("debug", "R", G3, {
      title: "デバッグ出力 debug_string / CP_DEBUG", legend: [["now", "いま書く値"], ["changed", "書き終えた値"], ["red", "深さの上限で … にした値"]],
      keywords: "debug CP_DEBUG debug_string DebugOptions max_depth max_items max_string デバッグ 出力 cerr ONLINE_JUDGE tuple vector optional variant",
      doc: "../../docs/basic_utility/debug.md", source: "../../basic_utility/debug.hpp",
      fields: [textField("values", "値（1 行に「名前 = 値」、4 行まで）", "3、2.5、'c'、\"str\"、true、null、cstr(\"…\")、chars[N](\"…\")、vector{…}、array{…}、tuple(…)、pair(a, b)、optional(x)、nullopt、variant[i](x)、monostate、queue{…}", 4),
        str("defines", "定義するマクロ（空白区切り）", "CP_ENABLE_DEBUG・CP_DISABLE_DEBUG・ONLINE_JUDGE"),
        str("max_depth", "max_depth", "0〜1000（既定 8）"), str("max_items", "max_items", "0〜1000（既定 32）"), str("max_string", "max_string", "0〜1000（既定 256）")],
      stageNote: "formatter → 文字列 → char → bool → 整数 → optional → variant → tuple → 反復 → operator<< の順に判定",
      resultLabels: {v0: "debug_string（1 行目）", v1: "debug_string（2 行目）", v2: "debug_string（3 行目）", v3: "debug_string（4 行目）", log: "CP_DEBUG の出力（std::cerr）"},
      examples: [{name: "C++ の使用例（vector と tuple）", input: dbg("values = vector{3, 1, 4}\nt = tuple(\"state\", vector{3, 1, 4}, true)")},
        {name: "C++ の使用例（DebugOptions{8, 2, 256} で打ち切る）", input: dbg("values = vector{3, 1, 4}", {max_items: "2"})},
        {name: "深さの上限（max_depth = 1）", input: dbg("g = vector{vector{1, 2}, vector{3}}\np = pair(1, pair(2, pair(3, 4)))", {max_depth: "1"})},
        {name: "文字列のエスケープと max_string", input: dbg("s = \"tab\\tnew\\nquote\\\"\\\\ \\x01\"\nc = '\\''\nlong = \"abcdefghij\"", {max_string: "5"})},
        {name: "char 配列は最後の \\0 だけ除く", input: dbg("a = chars[6](\"ab\")\np = cstr(\"a\\0b\")\nn = null")},
        {name: "array は tuple と同じ ( )、vector<bool> は true / false", input: dbg("a = array{true, false}\nv = vector{true, false}\nq = queue{1, 2}")},
        {name: "optional・variant・monostate", input: dbg("o = vector{optional(5), nullopt}\nv = variant[1](\"x\")\nm = variant[0](monostate)")},
        {name: "double は operator<<（有効数字 6 桁）", input: dbg("d = vector{0.1, 1234565.0, 0.00001, 1e20, -0.0, inf, nan}")},
        {name: "128 ビットの整数", input: dbg("x = 170141183460469231731687303715884105727\ny = -170141183460469231731687303715884105728")},
        {name: "ONLINE_JUDGE では CP_DEBUG が無効", input: dbg("values = vector{3, 1, 4}", {defines: "CP_ENABLE_DEBUG ONLINE_JUDGE"})}],
      points: ["debug_string(value, DebugOptions) は型ごとの規則で文字列にします。DebugFormatter<T> の特殊化が最優先で、次に文字列・char・bool・整数・optional・variant・tuple（pair・std::array を含む）・反復できるコンテナ、最後に operator<< です。どれもなければ <unprintable> です。",
        "深さが max_depth を超えた値は ...、コンテナ・tuple は max_items 個まで書いて残りを ...、文字列は max_string バイトまで書いて残りを ... にします。一番外側の深さは 0 です。",
        "文字列は二重引用符、char は ' で囲み、改行・タブ・制御文字・引用符・\\ をエスケープします。char 配列は固定長で最後の \\0 だけを除くので、途中の \\0 は \\x00 と出ます。C 文字列は \\0 の手前までです。",
        "CP_DEBUG(a, b) は CP_ENABLE_DEBUG が定義され、CP_DISABLE_DEBUG と ONLINE_JUDGE がどちらも未定義のときだけ、std::cerr に「[ファイル:行] a, b = (…)」を書きます。値は std::tie を既定の設定で書くので 1 段深くなります。無効なら引数を評価しません。"],
      omissions: ["図は値を書き方の決まった式で入れます（型は値から決め、整数はどの型でも 10 進）。float・long double・map・set・独自の DebugFormatter は図にしていません。", "C++ の debug_string を実際に動かした結果との乱択の突き合わせで、出力が一致することを確かめています。"],
    }),
    mode("interactive", "R", G3, {
      title: "対話型のローカルジャッジ interactive", keywords: "interactive 対話 インタラクティブ judge solver 中継 pipe transcript timeout idle_timeout max_bytes broken pipe",
      doc: "../../docs/development_runtime/interactive.md", source: "../../tools/cp_tools/interactive.py",
      fields: [textField("script", "台本（1 行 = 1 つの出来事）", "「judge: 5」（stdout に 5 と改行）・「solver err: log」・「solver exit 0」・「judge close」（stdout を閉じる）・「judge closein」（stdin を閉じる）・「wait 1.5」（秒）", 8),
        str("timeout", "timeout（全体の秒数）"), str("idle_timeout", "idle_timeout（バイトが動かない秒数）"), str("max_bytes", "max_bytes（stdout・stderr の合計）", "1〜10^7")],
      stageNote: "solver の stdout → judge の stdin、judge の stdout → solver の stdin。stderr は記録だけ",
      resultLabels: {status: "status", detail: "detail", bytes: "転送したバイト数", elapsed: "経過時間", natural: "止める前の終了コード"},
      examples: [{name: "数当て（正常に終わる）", input: inter("judge: 100\nsolver: ? 50\njudge: >\nsolver: ? 75\njudge: <\nsolver: ! 62\njudge: AC\njudge exit 0\nsolver exit 0")},
        {name: "solver が答えずに待つ（idle_timeout）", input: inter("judge: 5\nsolver: ? 3\nwait 3")},
        {name: "judge が WA で終了（judge_exit）", input: inter("judge: 5\nsolver: ! 4\njudge err: wrong answer\njudge exit 1")},
        {name: "終わった judge へ書く（broken_pipe）", input: inter("judge: 5\njudge exit 0\nsolver: ? 3")},
        {name: "judge の stdout が閉じたら solver の stdin も閉じる", input: inter("judge: 5\njudge close\nsolver: 5\nsolver exit 0\njudge exit 0")},
        {name: "出力が多すぎる（output_limit）", input: inter("judge: 12345678\nsolver: 1", {max_bytes: "6"})},
        {name: "全体の時間切れ（timeout）", input: inter("judge: q\nwait 1.5\nsolver: r\nwait 1.5\njudge: s\nwait 1.5", {timeout: "4"})}],
      points: ["solver と judge を新しいプロセスグループで起動し、片方の stdout をもう片方の stdin へそのまま中継します。stderr は相手に送らず、すべてのバイトを transcript.jsonl に時刻つきで記録します。",
        "片方の stdout が EOF になり、相手へ送るものが残っていなければ、相手の stdin を閉じます。閉じた stdin へさらに送ろうとしたら、また相手が stdin を閉じていたら broken_pipe です。",
        "0 以外で終了したプロセスがあれば、残りの出力を読んでから solver_exit / judge_exit で止めます。全体の時間が timeout、バイトが動かない時間が idle_timeout、stdout と stderr の合計が max_bytes を超えたら、それぞれ timeout・idle_timeout・output_limit です。",
        "止めるときはまだ動いているプロセスをグループごと SIGKILL し、止める前の終了コード（natural_returncodes）と止めた後の終了コードの両方を result.json に書きます。"],
      omissions: ["図は実際のプロセスの代わりに台本を順に再生します。時間は wait の行だけ進み（他の出来事は 0 秒）、書いた分はすぐ相手に届くとします。",
        "実際の harness で同じ時刻の並びを再生した結果と、status・detail・バイト数・終了コードが一致することを確かめています。"],
    }),
    mode("benchmark", "R", G3, {
      title: "複数 seed のスコア比較 benchmark", keywords: "benchmark ベンチマーク スコア score seed 平均 中央値 Fraction best eligible scorer regex マラソン AHC",
      doc: "../../docs/development_runtime/benchmark.md", source: "../../tools/cp_tools/benchmark.py",
      fields: [choice("goal", "goal", [["maximize", "maximize（大きいほどよい）"], ["minimize", "minimize（小さいほどよい）"]]),
        str("regex", "score_regex（Python の正規表現）", "キャプチャ ( ) はちょうど 1 個"), str("seeds", "--seeds（空白区切り）", "1〜8 個の整数"),
        str("generator_failures", "generator が失敗する seed", "空白区切り。空でもよい"),
        textField("runs", "設定ごとの scorer の出力（1 行 = 1 設定）", "「名前 | seed ごとの scorer の stdout」。改行は \\n、| は \\|。!solver・!scorer はそのプロセスの失敗", 5)],
      stageNote: "seed ごとに generator を 1 回 → 各設定の solver → scorer。平均・中央値は Fraction で正確に",
      resultLabels: {best: "best", exit: "終了コード", summary: "設定ごとの平均", status: "結果", error: "標準エラー"},
      examples: [{name: "2 つの設定を 3 seed で比べる", input: bench("greedy | Score = 120 | Score = 98 | Score = 143\nbeam | Score = 131 | Score = 97 | Score = 150")},
        {name: "失敗した seed のある設定は best にならない", input: bench("greedy | Score = 120 | Score = 98 | Score = 143\nbeam | Score = 131 | !solver | Score = 150")},
        {name: "スコアが読めない（invalid_score）", input: bench("a | Score = 1 Score = 2 | no score | Score = 1e400\nb | Score = 5 | Score = 1.2.3 | Score = e5")},
        {name: "正規表現を変える（Score = (\\S+)。1_000 は float() で読める）", input: bench("a | Score = 1_000 | Score = 0x10 | Score = inf", {regex: "Score = (\\S+)"})},
        {name: "minimize（小さいほどよい）", input: bench("fast | Score = 0.1 | Score = 0.2\nslow | Score = 0.15 | Score = 0.15", {goal: "minimize", seeds: "0 1"})},
        {name: "generator の失敗はすべての設定で失敗", input: bench("a | Score = 1 | Score = 2 | Score = 3\nb | Score = 4 | Score = 5 | Score = 6", {generator_failures: "1"})},
        {name: "キャプチャのない正規表現（終了コード 2）", input: bench("a | Score = 1 | Score = 2 | Score = 3", {regex: "Score = \\d+"})},
        {name: "seed の重複（終了コード 2）", input: bench("a | Score = 1 | Score = 2", {seeds: "4 4"})}],
      points: ["generator は seed ごとに 1 回だけ実行し、同じ入力をすべての設定の solver に渡します。各 seed・設定で solver、scorer の順に実行し、どれかが失敗したらその段階の失敗（generator_failed・solver_failed・scorer_failed）です。",
        "scorer の出力（既定は stdout）から score_regex の一致を探し、ちょうど 1 つで、float() で読めて有限な値だけを score にします。そうでなければ invalid_score です（1.2.3 や e5 は float() で読めず、1e400 は無限大）。",
        "成功した seed の score だけで平均と中央値を求めます。Fraction（正確な有理数）で足してから double にするので、大きな値でもあふれず、丸めは 1 回だけです。",
        "すべての seed が成功した設定（eligible）のうち、平均が最もよい最初の設定が best です。失敗した seed が 1 つでもあれば終了コードは 1 です。"],
      omissions: ["図はプロセスを動かす代わりに、scorer の出力を欄に書きます。正規表現は Python の書き方のうち、文字クラス・グループ・量指定子・\\s \\d \\w など基本的なものだけ使えます。--jobs・--replay は図にしていません。", PYTHON],
    }),
  ];
  Viewer.start({folder: "development", category: "development", categoryName: "開発補助・テスト・検証", groupId: "foundation", groupName: "基盤・開発ツール", defaultMode: "random", modes});
})();
