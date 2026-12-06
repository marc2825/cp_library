# 3.18 線形漸化式・母関数

定数係数の線形漸化式の第 N 項（行列累乗・Kitamasa・Bostan–Mori・連続する項）、観測からの漸化式の推定（Berlekamp–Massey・合成数の法の Reeds–Sloane）、多項式係数の漸化式（P-recursive・Holonomic）、母関数の演算（有理母関数・係数抽出・多項式重みの等比和・EGF・SET/SEQ/CYC）を `linear_recurrence/` に 14 ページでまとめています。

C++17・`namespace cp`。[all.hpp](../../linear_recurrence/all.hpp)でまとめて、個別ヘッダでも使えます。Bostan–Mori は [3.17 FPS](../fps/README.md) の実装を共有し、どちらの入口からも同じ API を使えます。NTT を使う関数は 3.17 と同じ fps_max_size（NTT の容量の半分。法 998244353 では 2^22、法 97 では 16、法 17 では 8）を長さの上限にします。

[ライブラリ一覧](../../README.md) / [操作できる図解：14 件](../../visualizations/linear_recurrence/index.html) / [使用例](../../examples/linear_recurrence/) / [一次資料・設計判断](references.md)

## 一覧

分け方は図解のメニューと同じです。d は漸化式の次数、M(n) は長さ n の NTT 多項式積の時間です。

### 定数係数の漸化式の第 N 項

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| 行列累乗・一般の状態遷移 | [linear_recurrence_matrix / matrix_power_mod / matrix_power_apply](matrix_recurrence.md) | O(d³ log(n+1)) | 法 1〜2×10^9（合成数・1 も可） |
| X^n mod 特性多項式 | [kitamasa / kitamasa_coefficients](kitamasa.md) | O(d² log(n+1)) | 法 1〜2×10^9（合成数・1 も可） |
| P/Q の遠い係数 | [bostan_mori / linear_recurrence_nth](bostan_mori.md) | O(M(d) log(n+1)) | NTT の素数。Q[0] ≠ 0 |
| a[start..start+count) | [linear_recurrence_slice](recurrence_slice.md) | O(d² log(start+1) + M(d+count)) | max(count, d+1) ≤ fps_max_size。count = 0 は空 |

### 観測からの推定

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| 最短の漸化式 | [berlekamp_massey](berlekamp_massey.md) | O(S² + S log Mod) | 素数の法。末尾 0 の係数も残す |
| 推定して第 N 項 | [linear_recurrence_from_prefix](infer_nth.md) | O(S² + d² log(n+1)) | 素数の法。観測の範囲は観測そのもの |
| 合成数の法での最短の漸化式 | [reeds_sloane](reeds_sloane.md) | O(S²·Σe + √modulus) | 法は実行時の int 1〜2×10^9 |

### 多項式係数の漸化式

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| 先頭 count 項 | [p_recursive_prefix](p_recursive.md) | O(count·(D + r + log Mod)) | 素数の法。先頭の係数が 0 になると domain_error |
| 式の推定・大きな添字 | [infer_holonomic / holonomic_nth](holonomic.md) | 掃き出し / O(r³·M(√(count·D))·log count) | 解がなければ nullopt。budget と容量を超えると length_error |

### 母関数

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| P/Q の約分・和・積・係数 | [RationalGeneratingFunction](rational_generating_function.md) | 約分は互除法 | Q[0] ≠ 0。分母の定数項を 1 にそろえる |
| P/Q の先頭 n 項・積の 1 係数 | [generating_function_coefficients / product_coefficient](coefficient_extraction.md) | O(M(n)) | n ≤ fps_max_size、degree < fps_max_size |
| Σ P(k)·r^k | [polynomial_geometric_sum](polynomial_geometric_sum.md) | O(d² + M(d) log(count+1)) | 次数 + 3 ≤ fps_max_size。count は uint64 |
| 指数型母関数の積・inv・log・exp | [egf_*](egf.md) | O(M(n)) | inv・log・exp は定数項の条件 |
| SET・SEQ・CYC | [labelled_generating_function_compose](combinatorial_composition.md) | O(M(n)) | f[0] = 0（空の成分なし） |

## 共通仕様（行列累乗・Kitamasa・Berlekamp–Massey・Bostan–Mori）

- C++17、namespace cp、vector<int>、入力不変。既定法998244353。全入力を法で正規化し、係数の負数・INT_MIN/MAXを扱います。内部の乗算はlong longの範囲内、和はその都度剰余を取ります。
- 既知の漸化式は `a[t]=Σ_(j=0..d−1)c[j]*a[t−1−j]` (t≥d)。initialはa[0]から昇順、c[0]は直前の項です。全手法で同じ順序です。既知の漸化式のinitialとcは同じ非空長が必要です。
- 項番号／回数は0始まりのuint64_tで、最大値2^64−1も扱います。負数を符号なし引数へ渡さないでください。n<dの既知漸化式は初期項だけを正規化して返します。
- 行列累乗・Kitamasaの法は1〜2×10^9。逆元を使わず、合成数法・法1に対応。BMは2〜2×10^9の素数、Bostan–Moriはさらに原始根とNTT作業容量を要求します。不適切な法はコンパイル時に拒否します。
- BMの戻り値は最短の**長さ**L。末尾0も保持します。空・全0観測の次数0と、{1,0,0,…}の次数1を区別します。観測の先頭2d項から将来を再現するには、真の無限列が次数d以下の線形漸化式に従う前提が必要です。
- 形や長さの違反はinvalid_argument、Bostan–Moriの零分母定数項はdomain_error、作業長の超過はlength_error。メモリ確保そのものの失敗は通常のbad_alloc等です。

## 母関数との対応

A(x)=Σa[t]x^t、Q(x)=1−c[0]x−…−c[d−1]x^dとすると、

```text
P(x) = (initial(x) * Q(x)) mod x^d
A(x) = P(x)/Q(x)
```

同じ規則を状態遷移として扱うのが行列、X^n mod Fから初期項の重みを得るのがKitamasa、観測から最短の規則を求めるのがBM、P/Qから遠い係数を直接抽出するのがBostan–Moriです。BMから延長する補助APIはKitamasaを使うため、法1000000007でも使えます。

## 検証

```sh
python3 verify/run_linear_recurrence.py
python3 verify/run_linear_recurrence.py --sanitize
node verify/visualizations/linear_recurrence_model_test.js
node verify/visualizations/linear_recurrence_variants_model_test.js
node verify/visualizations/linear_recurrence_browser_test.mjs --browser /path/to/chromium
```

`--compiler clang++`で切り替えられます。`run_linear_recurrence.py` は次を確かめます。

- 16 ヘッダの単独・重複 include（debug/release）と、使う標準ヘッダを各ヘッダが自分で include していること。不正な法 4 通りがコンパイル時に拒否されること
- 14 ページのコードと出力が使用例とその出力に一致すること、ローカルのリンク
- 5 ジャッジ形式・320 ケース、Python 任意精度 3,504 クエリ。BM の 9,233 列を連立方程式で、600 漸化式と 160 任意行列を逐次計算で比較し、各 Kitamasa の重みを初期値を単位ベクトルにした数列で照合します
- 拡張 10 件の[素朴な別実装との乱択比較](../../verify/linear_recurrence/random_test.cpp)（約 14.6 万回）。法 17・97・998244353 で容量の境目と例外の種類まで比べ、体の演算だけの関数は法 2・3・5・7 でも比べます。Reeds–Sloane は全探索の最短の長さと比べます

大きな次数、uint64 の最大値、法 1・合成数・NTT でない素数、空・遅い不一致・末尾 0・整数の極値を含みます。旧 matrix ヘッダと 3.17 API の互換性も確かめます。オンラインの AC は未確認です。

[図解](../../visualizations/linear_recurrence/index.html)の 14 件は C++ と同じ値・同じ例外の条件で動きます。基本の 4 件は 3,446 入力・55,104 スナップショット・15 の拒否条件を素朴な計算と比べ（`linear_recurrence_model_test.js`）、14 件すべてを C++ の出力・ページの全例・素朴な別実装と比べます（`linear_recurrence_variants_model_test.js`）。

一般の長方形 Matrix、行列積・累乗、Gauss–Jordan・XOR 基底は [3.20 線形代数](../linear_algebra/README.md)を参照してください。

## B・Q 項目との対応

推定と第 N 項・P-recursive・EGF・係数抽出・有理母関数・等比和の 6 件は [3.16〜3.20 B 項目](../b_16_20/README.md)（`python3 verify/run_b_16_20.py`）、Holonomic・Reeds–Sloane・SET/SEQ/CYC・連続する項の 4 件（Q-36〜Q-39）は [Q 全31項目](../polynomial_extensions/README.md)（`python3 verify/run_polynomial_extensions.py`）でも一覧・検証しています。
