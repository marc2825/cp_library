# 3.17 多項式・形式的冪級数（FPS）

多項式の四則演算・微積分、FPS の inv・log・exp・pow・sqrt と疎な FPS・オンライン FPS・多変数 FPS・微分方程式、合成と逆関数、Bostan–Mori・Power Projection、多点評価・補間・部分分数、有限体の多項式（GCD・終結式・因数分解・根）を `fps/` に 32 ページでまとめています。

C++17・`namespace cp`。[all.hpp](../../fps/all.hpp)でまとめて、個別ヘッダでも使えます。3.16 の NTT を再利用し、外部ライブラリ・modint の実行依存はありません。

[操作できる図解：33 件](../../visualizations/fps/index.html) / [使用例](../../examples/fps/) / [一次資料・設計判断](references.md)

## 一覧

分け方は図解のメニューと同じです（図解は多項式の基本演算を「和・差・積」と「微分・積分・先頭 n 項」の 2 件に分けています）。

### 多項式の基本演算

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 和・差・積・微積分・一点評価 | [polynomial](polynomial.md) | 積は NTT（短い方が 32 以下なら素朴な積）。和・差・積は末尾 0 を残す |
| 商と余り | [polynomial_divmod / quotient / remainder](division.md) | 末尾 0 を除く。b が零なら domain_error |
| f(x + c) | [taylor_shift](taylor_shift.md) | 長さ n ≤ Mod。c は long long |
| 不定和分 S(x+1) − S(x) = f(x) | [polynomial_prefix_sum](polynomial_prefix_sum.md) | S(0) = 0。次数 + 1 < Mod、NTT なし |

### FPS の Newton 法・係数の漸化式

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 1/f | [fps_inv](inv.md) | f₀ ≠ 0。ちょうど n 項 |
| log f | [fps_log](log.md) | f₀ = 1 |
| exp f | [fps_exp](exp.md) | f₀ = 0 |
| f^k | [fps_pow](pow.md) | k は uint64。0^0 = 1 |
| √f | [fps_sqrt](sqrt.md) | 平方根がなければ nullopt |
| 項の少ない f の inv・log・exp・pow | [sparse_fps_*](sparse_fps.md) | O(nk)、NTT なし。log・exp・pow は精度 ≤ Mod |
| a を 1 項ずつ受け取る inv・exp | [OnlineFPSInverse / OnlineFPSExp](online_fps.md) | Relaxed 畳み込み。容量 terms ≤ fps_max_size |
| f(g) = x となる g | [fps_compositional_inverse](compositional_inverse.md) | f₀ = 0、f₁ ≠ 0 |
| y′ = a·y + b、y′ = Σ c_j·y^j | [fps_solve_linear_ode / fps_solve_polynomial_ode](differential_equation.md) | y(0) を指定。ちょうど n 項 |
| F[x_0, …]/(x_i^s_i) の演算 | [MultivariateFPS](multivariate_fps.md) | 積は ∏(2s_i − 1) ≤ ntt_max_size |

### 係数の取り出し・合成・変数変換

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| P/Q の第 k 項・線形漸化式の第 n 項 | [bostan_mori / linear_recurrence_nth](bostan_mori.md) | Q₀ ≠ 0。k は uint64 |
| Σ w_i [x^i] g^k（k < count） | [power_projection](power_projection.md) | n ≥ 2、count ≥ 2 なら 6n − 3 ≤ ntt_max_size |
| f(g(x)) mod x^n（g₀ ≠ 0 も可） | [fps_compose](composition.md) | baby-step/giant-step |
| f(g(x)) mod x^n（g₀ = 0） | [fps_compose_fast](fast_composition.md) | O(n log² n)。容量は power_projection と同じ |
| f(x/(1 − cx)) | [fps_fractional_linear_transform](fractional_linear_transform.md) | O(n²)、NTT なし |
| 重みごとの部分集合の個数 | [sharp_p_subset_sum](sharp_p_subset_sum.md) | limit < Mod かつ limit < fps_max_size |

### 多点評価・補間・部分分数

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 多数の点での値 | [multipoint_evaluation](multipoint_evaluation.md) | 点の数 < fps_max_size。重複点も可 |
| 点と値から係数 | [polynomial_interpolation](interpolation.md) | 法で相異なる点 |
| 積木を使い回す評価・補間 | [SubproductTree](subproduct_tree.md) | 構築 1 回で評価・補間を繰り返す |
| P/∏(x − r_i)^m_i の分解 | [partial_fraction_decomposition](partial_fraction.md) | 相異なる根、Σm_i < fps_max_size |
| 多項式行列の行列式・M(start + count − 1)…M(start) | [polynomial_matrix_*](polynomial_matrix.md) | 行列式は Bareiss（任意の素数）、値の積は多点評価 |

### 有限体の多項式（GCD・終結式・因数分解）

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| monic な gcd | [polynomial_gcd](polynomial_gcd.md) | 入力の長さ ≤ fps_max_size |
| 拡張 GCD・剰余逆元 | [polynomial_extended_gcd / polynomial_mod_inverse](polynomial_extended_gcd.md) | NTT なし、小さい標数でも可 |
| a^k mod m | [polynomial_mod_pow](polynomial_mod_pow.md) | k は uint64。m が零なら domain_error |
| 終結式・判別式 | [polynomial_resultant / polynomial_discriminant](polynomial_resultant.md) | NTT なし。判別式は標数が次数を割る場合も根の差積と一致 |
| 因数分解（無平方・次数ごと・Cantor–Zassenhaus） | [polynomial_factorization](polynomial_factorization.md) | seed で再現できる Las Vegas 法 |
| 根の列挙 | [polynomial_roots](polynomial_roots.md) | gcd(f, x^p − x) の一次因子だけを分ける |
| 根の和・積の多項式 | [polynomial_composed_sum / product](composed_polynomial.md) | deg a·deg b < fps_max_size |

## 規約

- 係数は定数項から昇冪順の `vector<int>`。全 API は入力を変えず、係数・点を [0, Mod) に直します（INT_MIN / INT_MAX も可）。
- NTT を使う API のテンプレート引数は `<Mod, Root>`（既定 998244353, 3）で、Root が原始根であることもコンパイル時に確かめます（[NTT の仕様](../convolution/ntt.md)と同じ。例：`<17,3>`、`<97,5>`、`<1224736769,3>`）。和・差・微積分・切り詰め・一点評価、疎な FPS、一次分数変換、拡張 GCD・終結式・因数分解・根・不定和分、多項式行列の行列式は `<Mod>` だけで、NTT を使わず小さい標数でも動きます。Mod は 2 以上 2×10^9 以下の素数です。
- `fps_max_size<Mod,Root>()` は精度の共通上限 L で、NTT の容量 C の半分です（既定 2^22、法 17 では 8、法 97 では 16）。全長の積を作ってから切り詰める Newton 法の作業容量のため、NTT 自体の容量より小さくしています。超えると length_error です。
- 2 変数・多次元の積を 1 本の列に詰める power_projection・fps_compose_fast・MultivariateFPS は、L より短くても NTT の容量を超えることがあります（法 17・97 では n = 3〜6 程度）。条件は各ページにあります。
- inv・log・exp・pow・sqrt は出力項数 n を指定し、ちょうど n 項を返します。足りない入力は 0、n 次以上は無視、n = 0 は条件を調べず空です。
- 和・差・積と Taylor Shift は末尾 0 を残し、除算・GCD などの多項式の結果は末尾 0 を除きます（零多項式は空）。`fps_truncate` は不足分を 0 で補い、`polynomial_trim` は長さを縮めます。
- 例外：代数的な条件の違反は domain_error、長さ・容量の超過は length_error、入力の個数・形の不一致は invalid_argument です（部分分数の重複した根、DDF の入力、剰余逆元の定数の法も invalid_argument）。どの検査が先かは各ページにあります。

## 選び方

| 必要な処理 | 使う API・注意 |
|---|---|
| a/b の低次 n 項 | a·fps_inv(b, n) を n 項で切る。b₀ ≠ 0 |
| 多項式としての商・余り | polynomial_divmod。b が非零なら b₀ = 0 も可 |
| 一点での値 | polynomial_evaluate。Horner 法 O(n) |
| 同じ点の集合で何度も評価・補間 | SubproductTree |
| f(g(x)) | g₀ = 0 で長いなら fps_compose_fast、g₀ ≠ 0 や小さい法なら fps_compose |
| 小さい法・長い入力の gcd | polynomial_extended_gcd（NTT の容量の制限なし） |
| 既知の線形漸化式の遠い項 | linear_recurrence_nth。係数順は直前の項から |

行列累乗・Kitamasa・Berlekamp–Massey による推定との比較は[3.18 線形漸化式・母関数](../linear_recurrence/README.md)にまとめています。Bostan–Mori は両カテゴリの入口から同じ実装を使えます。

## 検証

```sh
python3 verify/run_fps.py
python3 verify/run_fps.py --sanitize
node verify/visualizations/fps_model_test.js
node verify/visualizations/fps_variants_model_test.js
node verify/visualizations/fps_browser_test.mjs --browser /path/to/chromium
```

`--compiler clang++` でコンパイラを変更できます。全図解モデルは `make verify-visualizations`。Python/npm の追加パッケージは不要です。

`fps/` の全 36 ヘッダ（all.hpp・detail を含む）の単独／逆順／混在 include と複数翻訳単位を検証します。32 個の解説のコードが使用例と同じであること、使用例 32 個の出力が解説の出力と同じであること、解説の中のリンク先があることも確かめます。

基本の 11 件（polynomial・inv・log・exp・pow・sqrt・division・multipoint_evaluation・interpolation・taylor_shift・bostan_mori）は、10 ジャッジ形式・480 ケースと Python 任意精度 4,352 クエリを検証します。逆数の係数漸化式、exp の微分方程式、二分累乗、Horner、直接 Lagrange、階乗を使わない平行移動、特性多項式の剰余と比較します。小さい系列の全探索、ランダム、65,536 項、8,192 点、4,096 次の漸化式を含みます。

ほかの 21 件は [random_test.cpp](../../verify/fps/random_test.cpp) で、素朴な別実装と乱択で比べます。

- NTT を使う関数は法 17・97・998244353 で、fps_max_size・NTT の容量の境目をまたぐ長さを選び、投げる例外の種類まで確かめます。
- 体の演算だけの関数は法 2・3・5・7 でも比べます。標数が次数を割る場合（微分で次数が落ちる、p 乗の因子）を含めます。
- 終結式は Sylvester 行列の行列式、判別式は f′ の次数を n − 1 とみた Sylvester 行列、因数分解の因子は Rabin の既約判定、合成の和・積は各点での終結式、行列式は順列の和と比べます。

B 項目（3.16〜3.20）と Q 追加項目は、[b_16_20](../b_16_20/README.md)・[polynomial_extensions](../polynomial_extensions/README.md) の runner でも使用例と比較検証を確かめます。

[検証入口](../../verify/run_fps.py)：通常／ASan・UBSan、debug/release。オンライン AC は未確認です。
