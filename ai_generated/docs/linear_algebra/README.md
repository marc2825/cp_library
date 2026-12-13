# 3.20 線形代数

[ライブラリ一覧](../../README.md) / [全図解](../../visualizations/index.html) / [一次資料・設計判断](references.md)

S項目を独立した`linear_algebra/`にまとめています。[all.hpp](../../linear_algebra/all.hpp)が入口です。

| S項目 | API・usage | 条件・出力 | 図解 |
|---|---|---|---|
| Matrix | [Matrix<T>](matrix.md) | 長方形・行優先、0行／0列も次元を保持 | [転置と保存順](../../visualizations/linear_algebra/index.html#matrix) |
| 行列積 | [matrix_multiply / matrix_vector_multiply](matrix_product.md) | 内側の次元を一致、列ベクトル、整数・独自mod型・実数等 | [行と列の内積](../../visualizations/linear_algebra/index.html#product) |
| 行列累乗 | [matrix_power](matrix_power.md) | 正方行列、uint64指数、0乗は単位行列 | [二分累乗](../../visualizations/linear_algebra/index.html#power) |
| Gauss–Jordan | [gauss_jordan / gauss_jordan_mod](gauss_jordan.md) | 厳密な体／実数／素数法、特解と零空間の基底 | [行基本変形と解空間](../../visualizations/linear_algebra/index.html#gauss) |
| XOR基底 | [XorBasis](xor_basis.md) | 符号なし整数、挿入・所属・min/max・merge | [ビット消去](../../visualizations/linear_algebra/index.html#xor) |

## 共通仕様と選び方

- C++17、namespace cp、標準ライブラリと明示したリポジトリ内includeだけで使えます（ただし任意の法・整数の行列式、Smith・Hermite標準形、GF(2)多項式はBigIntを使うのでBoostヘッダが必要です）。各ヘッダは単独include可能。旧行列はリポジトリ直下の `depricated/matrix/matrix_basic.hpp` に保存し、3.18のAPIは引き続き利用できます。
- Matrix<T>は形と行優先のvector<T>を保持します。要素は`A(row,col)`、0始まり。0×mとn×0も区別。次元の容量超過はlength_error、形の違反はinvalid_argumentです。
- 行列積と累乗はT(0)、積・加算、累乗ではT(1)が必要。独自mod型なら合成数法・法1も可。標準整数は各積・部分和の範囲超過を検出します。標準浮動小数点では非有限値を検出し、有限の誤差やアンダーフローは許容します。独自型の演算条件は利用者が管理します。boolは未対応です。
- Gauss–Jordanは除算できる体専用で、整数の通常の割り算は拒否。実数版は部分ピボットと絶対epsilon、`gauss_jordan_mod<Mod>`は素数法2〜2×10^9です。積・累乗が合成数法でも使えることと、方程式の解法の条件を区別してください。
- 解はno_solution / unique / multiple。解があれば`particular + Σ t[j]*nullspace_basis[j]`で全てを表し、rank・pivot列・拡大行列の簡約結果も返します。0方程式では全ての変数が自由です。
- XOR基底はGF(2)上のビットベクトルを扱います。既定uint64全域、0と重複は挿入しません。min/maxはseed XOR spanの符号なし数値順で、0も含む空の選択を許します。
- [3.18 線形漸化式](../linear_recurrence/README.md)のmatrix_power_mod / matrix_power_applyは、vector<vector<int>>を入力とする既存の用途別APIです。一般の行列と方程式はこちらを使います。

## ローカル検証

```sh
python3 verify/run_linear_algebra.py
python3 verify/run_linear_algebra.py --sanitize
node verify/visualizations/linear_algebra_model_test.js
node verify/visualizations/linear_algebra_variants_model_test.js
node verify/visualizations/linear_algebra_browser_test.mjs --browser /path/to/chromium
```

`--compiler clang++`で切り替えられます。`linear_algebra/`以下の全ヘッダ（単独include・標準ヘッダのinclude漏れ・素数でない法のコンパイルエラー）、全27ページの使用例とその出力、A・B・Lの21 APIの乱択テスト282,966検査、4ジャッジ形式・256ケース、Python任意精度1,361クエリ。500長方形積・1,950反復累乗比較、有限体5,915系の解の全列挙、実数160系・有理数・複素数・法1・合成数法、65,536 int8積、37,449 XOR系列・100全幅系列を確認します。128変数の消去、256自由変数の出力、32×32巡回行列のuint64最大乗、64個の独立pivotと100,000回の挿入、整数超過と非有限値を含みます。通常・サニタイザのdebug/releaseを実行します。オンラインACは未確認です。

[図解](../../visualizations/linear_algebra/index.html)は、下の A・B・L の 21 件も含めて 26 モードです（行列木定理は[グラフの組合せ構造の図解](../../visualizations/graph_combinatorics/index.html#trees)）。行優先の保存と転置、内積の各項と部分和、二分累乗の不変条件、pivot・行交換・正規化・消去、特解と零空間、64ビットの基底に加え、逆行列・行列式・Pfaffian・標準形・特性多項式・ブラックボックス法の途中の行列や列を一段ずつ追えます。基本の 5 件は 2,413入力・27,172スナップショット・17拒否条件を独立に検証します。移してきた 21 件は C++ と同じ値・同じ例外の条件になるように作り、作業中に乱択入力 4 万件以上で C++ の出力と一致を確かめ、テストでは C++ の出力・ページの例と、順列の展開・完全マッチングの列挙・全探索などの素朴な計算と比べます。

## 逆行列・GF(2)のGauss消去・線形空間の交差・特性多項式

- [逆行列](inverse.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#inverse)
- [GF(2)上のBitset Gauss](gf2_gauss.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#gf2_gauss)
- [線形空間の交差](space_intersection.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#space_intersection)
- [特性多項式](characteristic_polynomial.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#characteristic_polynomial)

[追加分のAPI条件・使用例・検証範囲](../transform_a/README.md)。`python3 verify/run_transform_a.py` / `--sanitize` / `make verify-transform-a`。

## 3.16〜3.20 B項目

- [Sparse Matrix](sparse_matrix.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#sparse_matrix)
- [Black-Box Linear Algebra](black_box.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#black_box)
- [Wiedemann Algorithm](wiedemann.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#wiedemann)
- [行列の最小多項式](minimal_polynomial.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#minimal_polynomial)
- [Matrix Tree Theorem（共通入口）](matrix_tree.md) / [操作できる図解](../../visualizations/graph_combinatorics/index.html#trees)
- [Low-Rank Update](low_rank_update.md) / [操作できる図解](../../visualizations/linear_algebra/index.html#low_rank_update)

[全31項目のAPI・条件・比較検証](../b_16_20/README.md)。`python3 verify/run_b_16_20.py` / `--sanitize` / `make verify-b-16-20`。

## 行列式・Pfaffian・標準形・有限体（L-01〜L-08・L-20〜L-22）

[12公開ヘッダ・API条件・検証](../linear_algebra_extensions/README.md)。既存Matrixと体演算を共有します。

- L-01 [任意modの行列式](determinant_any_mod.md) / [図解](../../visualizations/linear_algebra/index.html#determinant_any_mod)
- L-02 [整数行列の厳密行列式](determinant_integer.md) / [図解](../../visualizations/linear_algebra/index.html#determinant_integer)
- L-03 [半環行列](semiring_matrix.md) / [図解](../../visualizations/linear_algebra/index.html#semiring_matrix)
- L-04 [Pfaffian](pfaffian.md) / [図解](../../visualizations/linear_algebra/index.html#pfaffian)
- L-05 [Permanent](permanent.md) / [図解](../../visualizations/linear_algebra/index.html#permanent)
- L-06 [Smith標準形・整数／合同線形系](smith_normal_form.md) / [図解](../../visualizations/linear_algebra/index.html#smith_normal_form)
- L-07 [Hermite標準形](hermite_normal_form.md) / [図解](../../visualizations/linear_algebra/index.html#hermite_normal_form)
- L-08 [GF(2)多項式](gf2_polynomial.md) / [図解](../../visualizations/linear_algebra/index.html#gf2_polynomial)
- L-08 [汎用拡大有限体](finite_extension_field.md) / [図解](../../visualizations/linear_algebra/index.html#finite_extension_field)
- L-20 [Frobenius標準形](frobenius_normal_form.md) / [図解](../../visualizations/linear_algebra/index.html#frobenius_normal_form)
- L-21 [Hafnian](hafnian.md) / [図解](../../visualizations/linear_algebra/index.html#hafnian)
- L-22 [高速経路付き特性多項式](characteristic_polynomial_fast.md) / [図解](../../visualizations/linear_algebra/index.html#characteristic_polynomial_fast)
