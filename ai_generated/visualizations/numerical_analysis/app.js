/* 数値解析（numerical_analysis）の図解。共通の枠は ../assets/viewer.js、図は ../assets/figures.js。
 * 値はすべて long_double.js（LongDouble：x87 の long double を BigInt で再現）で C++ と同じ丸めで計算する。共通の部品は common_model.js（NACommon）。
 * 二次方程式・二分法・Brent 法・Newton 法・多項式の実根の 5 件は roots_model.js（NARoots）、Simpson 則 2 件は integration_model.js（NAIntegration）、
 * 補償和・log-sum-exp・許容誤差・三重対角の 4 件は arithmetic_model.js（NAArithmetic）。どのモデルも C++ ヘッダとの乱択の突き合わせで、
 * 値（ビット単位）と status と例外の種類が一致することを確かめている（exp・log1p を使う所だけ glibc と 1 ulp 違うことがある）。
 */
/* global Viewer, Figures, NARoots, NAIntegration, NAArithmetic */
(function () {
  "use strict";
  const F = Figures;
  const code = name => `../../numerical_analysis/${name}.hpp`;
  const doc = name => `../../docs/numerical_analysis/${name}.md`;

  function drawPanels(el, step, prev, context) {
    for (const panel of step.panels || []) {
      const target = panel.place === "details" ? context.details : el, old = prev && (prev.panels || []).find(q => q.title === panel.title);
      const hot = panel.hot || [], empty = text => target.append(F.block(panel.title, context.h("p", {class: "figure-empty"}, text)));
      if (panel.geo) {
        F.geo(target, {...panel.geo, title: panel.title, empty: panel.empty || "描くものがありません。"});
      } else if (panel.strip) {
        if (!panel.strip.length) empty(panel.empty || "値がありません。");
        else F.strip(target, {values: panel.strip, prev: old && old.strip, active: i => hot.includes(i), title: panel.title,
          label: i => (panel.labels ? panel.labels[i] : i), state: i => (panel.states ? panel.states[i] || "" : "")});
      } else if (panel.grid) {
        if (!panel.grid.length || !panel.grid[0].length) empty(panel.empty || "行列が空です。");
        else F.grid(target, {rows: panel.grid, prev: old && old.grid, active: (r, c) => hot.some(([a, b]) => a === r && b === c), title: panel.title,
          rowLabel: r => (panel.rowLabels ? panel.rowLabels[r] : r), colLabel: c => (panel.colLabels ? panel.colLabels[c] : c)});
      } else if (panel.columns) {
        if (!panel.rows.length) empty(panel.empty || "まだありません。");
        else F.table(target, {columns: panel.columns, rows: panel.rows, prev: old, title: panel.title, hot});
      }
    }
  }
  const LEGEND_PLOT = [["now", "いま見ている点・区間・接線"], ["changed", "この手順で求めた点・区間・結果"], ["geo-line", "関数のグラフ"]];
  const LEGEND_AREA = [["now", "いま見ている点・小区間"], ["changed", "この手順で足した面積"], ["geo-shape", "Simpson の放物線で囲んだ面積"], ["geo-line", "関数のグラフ"]];
  const LEGEND_TABLE = [["now", "この手順で使う値・成分"], ["changed", "前の手順から変わった値"]];
  const MODELS = {roots: () => NARoots, integration: () => NAIntegration, arithmetic: () => NAArithmetic};
  const mode = (id, model, menuGroup, docPath, source, def) => ({legend: model === "arithmetic" ? LEGEND_TABLE : model === "integration" ? LEGEND_AREA : LEGEND_PLOT, ...def, id, menuGroup, doc: docPath, source: code(source),
    run: input => MODELS[model]().run(id, input), draw: drawPanels});
  const str = (key, label, hint) => ({key, label, type: "string", hint});
  const choice = (key, label, options, hint) => ({key, label, type: "choice", options, hint});

  // ---- 共通の欄 ----------------------------------------------------------------------------------
  const NUM = "10 進の数（例：-2、0.5、1e-12）。いちばん近い long double に丸めて使います。";
  const KIND = choice("kind", "関数の形", [["poly", "多項式 p(x)"], ["rational", "有理関数 p(x) / q(x)"], ["sqrt", "平方根 √p(x)"], ["exp", "指数関数 exp(p(x))"]],
    "C++ では任意の関数（ラムダ）を渡します。図では係数で決まる 4 つの形から選びます。");
  const P = str("p", "p(x) の係数（昇べき：定数項から、空白区切り）", "1〜9 個。例：-2 0 1 は x² − 2。");
  const Q = str("q", "q(x) の係数（有理関数のとき）", "1〜9 個。例：1 0 25 は 1 + 25x²。");
  const FN = [KIND, P, Q];
  const XTOL = [str("x_absolute", "x_tolerance の absolute", "0 以上（既定 1e-12）。区間 a, b が almost_equal なら止まる。"), str("x_relative", "x_tolerance の relative", "0 以上（既定 1e-12）")];
  const VTOL = str("value_tolerance", "value_tolerance", "0 以上（既定 0）。|f(x)| ≤ これで止まる。0 なら f(x) がちょうど 0 のときだけ。");
  const LIMITS = [str("max_iterations", "max_iterations", "既定 128。図では反復 400 回まで。"), str("max_evaluations", "max_evaluations", "既定 512（f の呼び出し回数）")];
  const TOL = (what, def = "1e-12") => [str("absolute", `${what}の absolute`, `0 以上（既定 ${def}）`), str("relative", `${what}の relative`, `0 以上（既定 ${def}）`)];
  const ROOT_RESULT = {status: "status", criterion: "criterion", root: "root", value: "value（f(root)）", lower: "lower", upper: "upper", iterations: "iterations", evaluations: "evaluations", bracketed: "bracketed"};
  const fn = (kind, p, q = "1") => ({kind, p, q});
  const sq2 = o => ({...fn("poly", "-2 0 1"), lower: "0", upper: "2", x_absolute: "1e-12", x_relative: "1e-12", value_tolerance: "1e-12", max_iterations: "128", max_evaluations: "512", ...o});
  const nt = o => ({...fn("poly", "-2 0 1"), start: "1", value_tolerance: "1e-12", max_iterations: "128", max_evaluations: "512", ...o});
  const simp = o => ({...fn("poly", "0 0 0 1"), lower: "0", upper: "1", subdivisions: "8", ...o});
  const ada = o => ({...fn("exp", "0 1"), lower: "0", upper: "1", absolute: "1e-12", relative: "1e-12", max_evaluations: "100000", max_depth: "50", ...o});
  const LD_NOTE = "long double は x86-64 の 80 ビット拡張倍精度（仮数 64 ビット、有効数字 約 19 桁）です。図はこれを BigInt で再現し、C++ とビット単位で同じ値を出します。";
  const EXP_NOTE = "exp と log1p は正しく丸めた値で計算します。C++ の glibc（x87 命令）とは、まれに最後の 1 ulp が違います（その場合は後の判定や回数が変わることもあります）。";

  const G1 = "方程式の根", G2 = "数値積分", G3 = "誤差を抑える計算", G4 = "連立一次方程式";

  const modes = [
    // ================================ 方程式の根 ================================
    mode("quadratic", "roots", G1, doc("quadratic"), "quadratic", {
      title: "安定な二次方程式 quadratic_roots", keywords: "二次方程式 quadratic 判別式 桁落ち 解の公式 根 q/a c/q 重根 long double",
      fields: [str("a", "a（x² の係数）", NUM), str("b", "b（x の係数）", NUM), str("c", "c（定数項）", NUM)],
      stageNote: "判別式の符号は入力の二進値から有理数で正確に。根は q = −(b + sign(b)√D)/2 から q/a と c/q",
      resultLabels: {status: "status", all_real: "all_real（すべての実数が解）", roots: "roots（昇順）"},
      examples: [{name: "C++ の使用例（x² − 5x + 6）", input: {a: "1", b: "-5", c: "6"}},
        {name: "桁落ちする例（x² + 10^15 x + 1）", input: {a: "1", b: "1e15", c: "1"}},
        {name: "重根（x² − 2x + 1）", input: {a: "1", b: "-2", c: "1"}},
        {name: "実根なし（x² + 1）", input: {a: "1", b: "0", c: "1"}},
        {name: "二進で割り切れない係数（0.1x² − 0.3x + 0.2）", input: {a: "0.1", b: "-0.3", c: "0.2"}},
        {name: "一次式（a = 0）", input: {a: "0", b: "2", c: "-3"}},
        {name: "すべての実数（0 = 0）", input: {a: "0", b: "0", c: "0"}},
        {name: "正規化でアンダーフロー（non_finite）", input: {a: "1e-4940", b: "1e4930", c: "1"}},
        {name: "無限大の係数（invalid_argument）", input: {a: "inf", b: "1", c: "1"}}],
      points: ["判別式 D = b² − 4ac の符号は、入力の long double の二進の値を有理数（BigRational）に直して誤差なく決めます。b² と 4ac が近くても、根の個数（0・1・2）を誤りません。",
        "根は q = −(b + sign(b)√D) / 2 を作り、q / a と c / q で求めます。b と sign(b)√D が同じ符号なので足し算で桁が落ちません（素朴な (−b ± √D) / 2a は小さい方の根で桁落ちします）。",
        "a, b, c を最大の絶対値 scale で割ってから計算するので、b² が溢れません。D / scale² は有理数から rational_to_long_double（上位 61 ビットの比）で long double に直します。",
        "a = 0 なら一次式（b = 0 なら c = 0 のとき all_real）、c = 0 なら根は 0 と −b/a です。重根は 1 回だけ返します。根そのものは近似値です。"],
      omissions: [LD_NOTE, "根が表せないほど大きい・小さい（正規化で 0 になる、商が溢れる）ときは non_finite を返し、roots は空です。"],
    }),
    mode("bisection", "roots", G1, doc("bisection"), "root_finding", {
      title: "二分法 bisection", keywords: "二分法 bisection 求根 根 区間 符号 中点 root finding RootOptions RootResult",
      fields: [...FN, str("lower", "lower（区間の左端）", NUM), str("upper", "upper（区間の右端）", NUM), ...XTOL, VTOL, ...LIMITS],
      stageNote: "符号（signbit）の違う端点 a, b を保ち、中点で区間を半分にする",
      resultLabels: ROOT_RESULT,
      examples: [{name: "C++ の使用例（x² − 2 を [0, 2] で）", input: sq2()},
        {name: "端点の符号が同じ（invalid_bracket）", input: sq2({lower: "-2"})},
        {name: "極に収束する（1/x を [−1, 2] で）", input: sq2({kind: "rational", p: "1", q: "0 1", lower: "-1"})},
        {name: "許容誤差 0（丸めで止まる stagnation）", input: sq2({x_absolute: "0", x_relative: "0", value_tolerance: "0"})},
        {name: "反復の上限（max_iterations = 10）", input: sq2({max_iterations: "10"})},
        {name: "根のない関数（exp(x²) で invalid_bracket）", input: sq2({kind: "exp", p: "0 0 1", lower: "-1", upper: "1"})},
        {name: "区間が逆向き（invalid_argument）", input: sq2({lower: "2", upper: "0"})}],
      points: ["f(lower) と f(upper) の符号（signbit）が違えば、連続関数なら間に根があります（bracketed）。|f| の小さい端を b、反対側を a とし、毎回中点を取って符号の違う側を残します。",
        "止まる順は：|f(b)| ≤ value_tolerance（0 なら f(b) = 0 のとき、exact か residual）→ a と b が almost_equal（interval）→ 反復 max_iterations → 中点が端点と同じ値（stagnation）。評価が max_evaluations に達したら max_evaluations です。",
        "中点は a と b の符号が同じなら a + (b − a)/2、違えば (a + b)/2 で、どちらも溢れません。返す区間 [lower, upper] では f の符号が違います。",
        "連続でない関数でも符号の変わる点に縮むので、1/x のような極に収束することがあります（root の f は大きくなります）。"],
      omissions: [LD_NOTE, EXP_NOTE, "x_tolerance は ErrorTolerance（作るときに負・非有限を invalid_argument）です。図では反復 400 回までです。"],
    }),
    mode("brent", "roots", G1, doc("brent"), "root_finding", {
      title: "Brent 法 brent", keywords: "brent 法 求根 逆二次補間 割線法 二分法 root finding inverse quadratic secant",
      fields: [...FN, str("lower", "lower（区間の左端）", NUM), str("upper", "upper（区間の右端）", NUM), ...XTOL, VTOL, ...LIMITS],
      stageNote: "逆二次補間か割線の候補が十分に良ければ使い、だめなら二分する",
      resultLabels: ROOT_RESULT,
      examples: [{name: "C++ の使用例（x² − 2 を [0, 2] で）", input: sq2()},
        {name: "Wallis の例（x³ − 2x − 5 を [2, 3] で）", input: sq2({p: "-5 -2 0 1", lower: "2", upper: "3"})},
        {name: "平らな根（(x − 1)⁵ を [0, 3] で）", input: sq2({p: "-1 5 -10 10 -5 1", lower: "0", upper: "3"})},
        {name: "極に収束する（1/x を [−1, 2] で）", input: sq2({kind: "rational", p: "1", q: "0 1", lower: "-1"})},
        {name: "評価の上限（max_evaluations = 5）", input: sq2({max_evaluations: "5"})},
        {name: "端点がちょうど根（f(lower) = 0）", input: sq2({p: "0 -1 1", lower: "0", upper: "0.5"})}],
      points: ["区間の保ち方は二分法と同じで、候補 s だけを賢く選びます。3 点 (a, f(a))、(b, f(b))、(c, f(c)) の f の値が互いに違えば逆二次補間、そうでなければ a と b の割線の x 切片が候補です。",
        "候補は、(3a + b)/4 と b の間にあり、|s − b| / 2 が前の歩幅の半分より小さく、前の歩幅が x_tolerance より大きいときだけ使います。どれかが外れたら中点（二分）にします。",
        "f の値は 3 つの |f| の最大で割ってから補間に使うので、途中で溢れません。根の近くで関数が滑らかなら、補間が続いて二分法より速く縮みます。",
        "c は前の b、d は前の c です。前の反復が二分なら前の歩幅は |b − c| / 2、補間なら |c − d| / 2 です。"],
      omissions: [LD_NOTE, EXP_NOTE, "図では反復 400 回までです。"],
    }),
    mode("newton", "roots", G1, doc("newton"), "root_finding", {
      title: "Newton 法 newton", keywords: "newton 法 ニュートン法 求根 接線 微分 zero_derivative stagnation 二次収束 root finding",
      fields: [...FN, str("start", "start（初期値）", NUM), VTOL, ...LIMITS],
      stageNote: "x ← x − f(x) / f′(x)。接線と x 軸の交点へ移る",
      resultLabels: ROOT_RESULT,
      examples: [{name: "C++ の使用例（x² − 2、start = 1）", input: nt()},
        {name: "微分が 0（start = 0、zero_derivative）", input: nt({start: "0"})},
        {name: "0 と 1 を行き来する（x³ − 2x + 2、start = 0）", input: nt({p: "2 -2 0 1", start: "0", max_iterations: "10"})},
        {name: "value_tolerance 0（丸めで止まる stagnation）", input: nt({value_tolerance: "0"})},
        {name: "遠くへ飛ぶ（x / (1 + x²)、start = 2）", input: nt({kind: "rational", p: "0 1", q: "1 0 1", start: "2", max_iterations: "12"})},
        {name: "重根で収束が遅い（(x − 1)²、start = 2）", input: nt({p: "1 -2 1", start: "2"})}],
      points: ["f(x) と f′(x) から接線の x 切片 x − f/f′ へ移ります。単純な根の近くでは正しい桁数が毎回ほぼ 2 倍になります（二次収束）。重根では 1 次収束に落ちます。",
        "区間の保証はありません。f′ = 0 なら zero_derivative、次の点が丸めで今の点と同じなら stagnation、値が有限でなくなれば non_finite で止まり、失敗を status で返します。",
        "評価の回数は f と f′ の呼び出しを合わせて数えます（1 反復で f′ と f の 2 回）。lower と upper は今の点と同じです。",
        "値の止まる条件は |f(x)| ≤ value_tolerance だけで、x_tolerance は使いません（検査はします）。"],
      omissions: [LD_NOTE, EXP_NOTE, "図の f′ は係数から作った式（多項式なら係数の微分、有理関数なら (p′q − pq′) / q²）を long double で計算します。図では反復 400 回までです。"],
    }),
    mode("polynomial_roots", "roots", G1, doc("polynomial_roots"), "polynomial_roots", {
      title: "多項式の実根の分離 real_polynomial_roots（Sturm 列）", keywords: "多項式 実根 sturm 列 分離 区間 有理数 重根 平方因子 cauchy polynomial roots isolate",
      fields: [str("coefficients", "係数（昇べき：定数項から、空白区切り）", "0〜11 個。例：0 -2 1 1 は x³ + x² − 2x。"), ...TOL("区間の幅の許容"),
        str("max_subdivisions", "max_subdivisions", "既定 100000。図では分割 1000 回まで。"), str("max_degree", "max_degree", "既定 64。次数がこれを超えたら length_error。")],
      stageNote: "Sturm 列の符号変化の数の差が (a, b] の実根の数。根が 1 個になるまで区間を半分にする",
      resultLabels: {status: "status", all_real: "all_real", distinct_roots: "distinct_roots（相異なる実根の数）", subdivisions: "subdivisions", intervals: "intervals（(lower, upper]、{r} は根そのもの）", values: "各区間の value（中点の近似）"},
      examples: [{name: "C++ の使用例（x³ + x² − 2x）", input: {coefficients: "0 -2 1 1", absolute: "1e-12", relative: "1e-12", max_subdivisions: "100000", max_degree: "64"}},
        {name: "重根（(x − 1)²(x + 2)）", input: {coefficients: "2 -3 0 1", absolute: "1e-12", relative: "1e-12", max_subdivisions: "100000", max_degree: "64"}},
        {name: "無理数の根（x² − 2、幅 10^−3 まで）", input: {coefficients: "-2 0 1", absolute: "0.001", relative: "0", max_subdivisions: "100000", max_degree: "64"}},
        {name: "分割の上限で塊が残る（max_subdivisions = 2）", input: {coefficients: "0 -2 1 1", absolute: "1e-12", relative: "1e-12", max_subdivisions: "2", max_degree: "64"}},
        {name: "実根なし（x² + 1）", input: {coefficients: "1 0 1", absolute: "1e-12", relative: "1e-12", max_subdivisions: "100000", max_degree: "64"}},
        {name: "零多項式（all_real）", input: {coefficients: "0 0", absolute: "1e-12", relative: "1e-12", max_subdivisions: "100000", max_degree: "64"}},
        {name: "次数の上限（length_error）", input: {coefficients: "0 -2 1 1", absolute: "1e-12", relative: "1e-12", max_subdivisions: "100000", max_degree: "2"}}],
      points: ["係数の long double の値を有理数に直し、gcd(f, f′) で割って重根を 1 回ずつにした p で数えます。count は相異なる根の数です。",
        "Sturm 列 p0 = p、p1 = p′、p_{k+1} = −(p_{k−1} mod p_k) の、x での符号変化の数を V(x) とすると、(a, b] の相異なる実根の数は V(a) − V(b) です。",
        "すべての根は Cauchy の上界の内側にあります（端は根になりません）。根が 1 個で幅が absolute + relative·max(|a|, |b|) 以下になるか、右端がちょうど根になるまで、中点で割ります。",
        "区間の端は有理数で正確です。value は中点を long double に直した近似値で、根の保証は区間の方です。分割が上限に達したら、残りを count > 1 の塊のまま返します（max_iterations）。"],
      omissions: [LD_NOTE, "C++ には有理数の係数を直接渡す isolate_real_roots もあります。図は real_polynomial_roots（long double の係数）です。図では分割 1000 回までです。"],
    }),
    // ================================ 数値積分 ================================
    mode("simpson", "integration", G2, doc("simpson"), "integration", {
      title: "合成 Simpson 則 simpson", keywords: "simpson シンプソン 数値積分 積分 放物線 合成 等間隔 integration",
      fields: [...FN, str("lower", "a（積分の下端）", NUM), str("upper", "b（積分の上端）", NUM), str("subdivisions", "分割数 n", "正の偶数。図では 128 まで。")],
      stageNote: "2 つの小区間ごとに端・中点・端を通る放物線を積分する（重み h/3 · 1, 4, 2, 4, …, 1）",
      resultLabels: {status: "status", value: "value", evaluations: "evaluations", panels: "panels（放物線の数）"},
      examples: [{name: "C++ の使用例（x³ を [0, 1]、n = 8）", input: simp()},
        {name: "exp(x) を [0, 1]、n = 4", input: simp({kind: "exp", p: "0 1", subdivisions: "4"})},
        {name: "Runge の関数 1/(1 + 25x²) を [−1, 1]、n = 8", input: simp({kind: "rational", p: "1", q: "1 0 25", lower: "-1", subdivisions: "8"})},
        {name: "√x を [0, 1]、n = 16（端で滑らかでない）", input: simp({kind: "sqrt", p: "0 1", subdivisions: "16"})},
        {name: "向きが逆（[1, 0]、値の符号が変わる）", input: simp({lower: "1", upper: "0"})},
        {name: "分割数が奇数（invalid_argument）", input: simp({subdivisions: "3"})}],
      points: ["幅 h = (b − a) / n の n 個（偶数）の小区間を 2 つずつ組にし、端・中点・端の 3 点を通る放物線の積分 h/3 · (f₀ + 4f₁ + f₂) を足します。3 次以下の多項式なら（丸めを除き）正確です。",
        "節点は x_i = fma(h, i, a)（最後だけ b）で、丸めで節点が増えなくなったら stagnation です。各項 h·f·重み/3 は仮数どうしを掛けてから指数を戻し（途中で溢れない）、Neumaier の補償和で足します。",
        "a > b でもかまいません（h が負になり、値の符号が逆）。a = b なら 0 です。"],
      omissions: [LD_NOTE, EXP_NOTE],
    }),
    mode("adaptive_simpson", "integration", G2, doc("adaptive_simpson"), "integration", {
      title: "適応 Simpson 則 adaptive_simpson", keywords: "適応 simpson adaptive 数値積分 誤差推定 優先度付きキュー 区間分割 richardson integration",
      fields: [...FN, str("lower", "a（積分の下端）", NUM), str("upper", "b（積分の上端）", NUM), ...TOL("全体の許容誤差"),
        str("max_evaluations", "max_evaluations", "既定 100000。図では評価 4000 回まで。"), str("max_depth", "max_depth", "既定 50。これ以上深い区間は割らない。")],
      stageNote: "推定誤差 |fine − coarse| / 15 の最も大きい区間から 2 つに割り、全体の推定誤差が許容以下になるまで続ける",
      resultLabels: {status: "status", value: "value", error_estimate: "error_estimate", evaluations: "evaluations", panels: "panels"},
      examples: [{name: "C++ の使用例（exp(x) を [0, 1]）", input: ada()},
        {name: "Runge の関数 1/(1 + 25x²) を [−1, 1]（10^−6）", input: ada({kind: "rational", p: "1", q: "1 0 25", lower: "-1", absolute: "1e-6", relative: "1e-6"})},
        {name: "√x を [0, 1]（0 の近くを細かく）", input: ada({kind: "sqrt", p: "0 1", absolute: "1e-7", relative: "1e-7"})},
        {name: "深さの上限（max_depth = 2）", input: ada({kind: "sqrt", p: "0 1", max_depth: "2"})},
        {name: "評価の上限（max_evaluations = 20）", input: ada({max_evaluations: "20"})},
        {name: "3 次式は 1 区間で正確（x³ − x を [0, 2]）", input: ada({kind: "poly", p: "0 -1 0 1", upper: "2"})},
        {name: "極を含む（1/x を [−1, 1]、non_finite）", input: ada({kind: "rational", p: "1", q: "0 1", lower: "-1"})}],
      points: ["区間ごとに Simpson（端・中点・端、coarse）と、半分ずつの Simpson（4 等分点も使う、fine）を作り、δ = (fine − coarse) / 15 を足した fine + δ を値、|δ| を推定誤差にします（Richardson の補外）。",
        "全区間の値と推定誤差を補償和で持ち、推定誤差の合計が absolute + relative·|値| 以下なら止めます。そうでなければ推定誤差の最も大きい区間（std::priority_queue の top）を 2 つに割ります。親の点を使い回すので評価は 4 回です。",
        "深さ max_depth の区間はキューに入れません。キューが空になれば max_depth（丸めで 4 等分点が重なる区間を外したなら stagnation）、評価の残りが 4 回未満なら max_evaluations です。",
        "推定誤差は厳密な上界ではありません。滑らかでない所（√x の 0 など）ほど細かく割られます。"],
      omissions: [LD_NOTE, EXP_NOTE, "図では評価 4000 回まで、手順は最初の 200 回の反復まで記録します。推定誤差が同じ区間の順も libstdc++ のヒープと同じにしています。"],
    }),
    // ================================ 誤差を抑える計算 ================================
    mode("summation", "arithmetic", G3, doc("summation"), "stable_arithmetic", {
      title: "補償和 KahanSum / CompensatedSum（Neumaier）", keywords: "kahan 補償和 neumaier compensated sum 丸め誤差 足し算 桁落ち summation",
      fields: [str("values", "足す値（空白区切り）", "0〜40 個。inf は invalid_argument。")],
      stageNote: "足し算で失った下位の桁を別の変数に取っておき、次の足し算や最後に戻す",
      resultLabels: {kahan: "KahanSum::value()", compensated: "CompensatedSum::value()", plain: "比較：通常の和（そのまま足す）"},
      examples: [{name: "C++ の使用例（10^30 + 1 − 10^30）", input: {values: "1e30 1 -1e30"}},
        {name: "1 に 10^−20 を 10 回", input: {values: "1 1e-20 1e-20 1e-20 1e-20 1e-20 1e-20 1e-20 1e-20 1e-20 1e-20"}},
        {name: "Kahan が外れる（1 + 10^100 + 1 − 10^100）", input: {values: "1 1e100 1 -1e100"}},
        {name: "0.1 を 10 回", input: {values: "0.1 0.1 0.1 0.1 0.1 0.1 0.1 0.1 0.1 0.1"}},
        {name: "溢れる（overflow_error）", input: {values: "1.1e4932 1.1e4932"}},
        {name: "無限大（invalid_argument）", input: {values: "1 inf"}}],
      points: ["Kahan は y = x − c、next = sum + y、c = (next − sum) − y として、足し算で失った分 c を次の値から引きます。値が今の和より十分小さい間は、ほぼ 2 倍の精度で足せます。",
        "Neumaier（CompensatedSum）は失った分を |sum| ≥ |x| なら (sum − next) + x、そうでなければ (x − next) + sum として補正の変数に足し、value() = sum + 補正 を返します。新しい値が今の和より大きいときも正しく拾えます。",
        "どちらも、値が有限でなければ invalid_argument、和か補正が溢れたら overflow_error を投げます（値は変わりません）。"],
      omissions: [LD_NOTE, "C++ の使用例は 1 つのループで KahanSum と CompensatedSum の両方に足します。図も同じ順で、比較に通常の和と正確な和を並べます。"],
    }),
    mode("log_sum_exp", "arithmetic", G3, doc("log_sum_exp"), "stable_arithmetic", {
      title: "log-sum-exp log_sum_exp", keywords: "log sum exp logsumexp 対数 指数 溢れ softmax 最大値を引く log1p",
      fields: [str("values", "値 x_i（空白区切り。inf・-inf も可）", "0〜40 個。nan は invalid_argument。")],
      stageNote: "最大値 M を引いて M + log1p(Σ_{最大以外} exp(x_i − M))",
      resultLabels: {log_sum_exp: "log_sum_exp"},
      examples: [{name: "C++ の使用例（{1000, 1000}）", input: {values: "1000 1000"}},
        {name: "0 −1 −2 −3", input: {values: "0 -1 -2 -3"}},
        {name: "とても小さい項（{0, −50}）", input: {values: "0 -50"}},
        {name: "−inf を含む", input: {values: "-inf 0 1"}},
        {name: "空（−inf）", input: {values: ""}},
        {name: "+inf を含む", input: {values: "3 inf"}},
        {name: "NaN（invalid_argument）", input: {values: "1 nan"}}],
      points: ["log(Σ exp(x_i)) は exp(1000) のように溢れます。最大値 M を引けば exp(x_i − M) ≤ 1 なので溢れません。",
        "最大の項（ちょうど 1）を 1 つ飛ばして残りを補償和で足し、M + log1p(和) とします。和が小さいときも log1p で精度を保てます。",
        "NaN があれば invalid_argument。M が有限でなければ M をそのまま返します（空・すべて −inf なら −inf、+inf があれば +inf）。"],
      omissions: [LD_NOTE, EXP_NOTE],
    }),
    mode("tolerance", "arithmetic", G3, doc("tolerance"), "common", {
      title: "許容誤差での比較 almost_equal / ErrorTolerance", keywords: "許容誤差 almost_equal 比較 絶対誤差 相対誤差 tolerance 浮動小数点 等しい",
      fields: [str("a", "a", NUM + " inf・nan も可。"), str("b", "b", NUM + " inf・nan も可。"), ...TOL("ErrorTolerance")],
      stageNote: "|a − b| ≤ absolute + relative · max(|a|, |b|) を、溢れないように割り算の形で調べる",
      resultLabels: {almost_equal: "almost_equal"},
      examples: [{name: "C++ の使用例（1 と 1.0000001、{1e-8, 1e-6}）", input: {a: "1", b: "1.0000001", absolute: "1e-8", relative: "1e-6"}},
        {name: "相対誤差で外れる（{1e-8, 1e-8}）", input: {a: "1", b: "1.0000001", absolute: "1e-8", relative: "1e-8"}},
        {name: "0 の近く（absolute が効く）", input: {a: "0", b: "1e-13", absolute: "1e-12", relative: "0"}},
        {name: "差が溢れる（10^4932 と −10^4932）", input: {a: "1e4932", b: "-1e4932", absolute: "0", relative: "3"}},
        {name: "同じ無限大は等しい", input: {a: "inf", b: "inf", absolute: "0", relative: "0"}},
        {name: "NaN は等しくない", input: {a: "nan", b: "nan", absolute: "1", relative: "1"}},
        {name: "負の許容誤差（invalid_argument）", input: {a: "1", b: "1", absolute: "-1", relative: "0"}}],
      points: ["a == b なら true（同じ無限大も等しい）、どちらかが無限大か NaN なら false です。",
        "scale = max(|a|, |b|) として、|a − b| ≤ absolute か、|a − b| / scale ≤ relative + absolute / scale なら true。absolute + relative·scale を直接作らないので溢れません。",
        "a − b 自体が溢れるときは、先に scale で割った |a/scale − b/scale| を比べます。ErrorTolerance は作るときと使うときに、負・非有限の許容誤差を invalid_argument にします。"],
      omissions: [LD_NOTE, "ErrorTolerance::threshold(scale) = absolute + relative·|scale| は適応 Simpson の止める条件に使います（図は almost_equal）。"],
    }),
    // ================================ 連立一次方程式 ================================
    mode("tridiagonal", "arithmetic", G4, doc("tridiagonal"), "tridiagonal", {
      title: "三重対角の連立一次方程式 TridiagonalFactorization / solve_tridiagonal", keywords: "三重対角 tridiagonal thomas 法 lu 分解 ピボット 連立一次方程式 帯行列 solve",
      fields: [str("lower", "lower（下の対角、n − 1 個）", "空白区切り"), str("diagonal", "diagonal（対角、n 個）", "0〜12 個"), str("upper", "upper（上の対角、n − 1 個）", "空白区切り"),
        str("rhs", "右辺 b（n 個）", "空白区切り"), ...TOL("pivot_tolerance", "0")],
      stageNote: "隣の行との部分ピボット選択つきの LU 分解（帯は 3 本のまま）。前進代入と後退代入は fma",
      resultLabels: {status: "status（solve）", solution: "solution", row_swaps: "row_swaps()", singular_index: "singular_index()"},
      examples: [{name: "C++ の使用例（対角の先頭が 0）", input: {lower: "1 1", diagonal: "0 2 2", upper: "1 1", rhs: "2 8 8", absolute: "0", relative: "0"}},
        {name: "対角優位（交換なし）", input: {lower: "-1 -1 -1", diagonal: "4 4 4 4", upper: "-1 -1 -1", rhs: "3 2 2 3", absolute: "0", relative: "0"}},
        {name: "特異（singular）", input: {lower: "1", diagonal: "1 1", upper: "1", rhs: "1 2", absolute: "0", relative: "0"}},
        {name: "小さいピボットを特異とみなす（relative 1e-12）", input: {lower: "1e-15", diagonal: "1e-15 1", upper: "1", rhs: "1 1", absolute: "0", relative: "1e-12"}},
        {name: "1 × 1", input: {lower: "", diagonal: "4", upper: "", rhs: "2", absolute: "0", relative: "0"}},
        {name: "次元が違う（invalid_argument）", input: {lower: "1", diagonal: "1 2 3", upper: "1 1", rhs: "1 2 3", absolute: "0", relative: "0"}}],
      points: ["列 i を消すとき、|対角| ≥ |下| なら係数 ℓ = 下 / 対角 で行 i + 1 から引きます。下の方が大きければ 2 行を入れ替えてから消します（隣の行との部分ピボット選択）。",
        "行を入れ替えると行 i に 2 つ右の成分が生じますが、帯は 3 本（対角・上・2 つ上）に収まります。分解は O(n) で、係数を残すので右辺を変えて何度も solve できます。",
        "ピボットが 0 か |x| / scale ≤ relative + absolute / scale（scale は成分の最大の絶対値）なら singular で止め、singular_index に行を記録します。solve は status を返し、解は空です。",
        "前進代入（行の交換と ℓ）と後退代入の引き算は fma で計算します。"],
      omissions: [LD_NOTE, "図は solve_tridiagonal(lower, diagonal, upper, rhs, pivot_tolerance) と同じく、分解してから 1 回 solve します。n は 12 までです。"],
    }),
  ];
  Viewer.start({folder: "numerical_analysis", category: "numerical_analysis", categoryName: "数値解析", groupId: "math", groupName: "数学", defaultMode: "quadratic", modes});
})();
