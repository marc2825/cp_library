# 3.19 集合関数・Bitmask変換

部分集合・上位集合の列挙、SOS DP とゼータ・メビウス変換（部分集合・上位集合・要素数別・Hadamard）、AND/OR/XOR 畳み込み、部分集合畳み込み（素数 mod 版・交差の大きさ別・オンライン）、集合冪級数（inv・exp・log・合成・集合分割・Power Projection）を `set_function/` に 18 ページでまとめています。

C++17・`namespace cp`。[all.hpp](../../set_function/all.hpp)でまとめて、個別ヘッダでも使えます。長さ N = 2^n の配列の添字 S を、ビット i が 1 なら要素 i を含む集合とみなします（添字 0 が空集合、N − 1 が全体集合）。[3.14 の約数／倍数変換](../number_theory_convolution/README.md)とは添字の関係が異なります。

[ライブラリ一覧](../../README.md) / [操作できる図解：16 件](../../visualizations/set_function/index.html) / [使用例](../../examples/set_function/) / [一次資料・設計判断](references.md)

## 一覧

分け方は図解のメニューと同じです。FWHT と AND/OR/XOR 畳み込みの図解は[畳み込みの図解](../../visualizations/convolution/index.html#fwht)にあります。

### 部分集合・上位集合の列挙

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| mask の部分集合 | [for_each_submask](submask_enumeration.md) | O(2^popcount(mask)) | 数値の降順。既定で空集合も含む |
| mask を含む集合 | [for_each_supermask](supermask_enumeration.md) | O(2^(bits−popcount(mask))) | 下位 bits ビット（0〜64）の全体集合の中で昇順 |

### ゼータ・メビウス変換

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| 全部分集合の和・集約 | [sos_dp](sos_dp.md) | O(nN) | 和、または可換・結合的な merge（min・max・OR など） |
| F[S] = Σ_(T⊆S) f[T] とその逆 | [subset_zeta_transform](subset_zeta_transform.md) / [subset_mobius_transform](subset_mobius_transform.md) | O(nN) | 加法群の型ならどれでも。整数は途中の超過を検査 |
| F[S] = Σ_(T⊇S) f[T] とその逆 | [superset_zeta_transform](superset_zeta_transform.md) / [superset_mobius_transform](superset_mobius_transform.md) | O(nN) | 同上 |
| 要素数ごとの部分集合の和 | [ranked_zeta_transform / ranked_mobius_transform](ranked_zeta_transform.md) | O(n²N) | 結果は [n+1][N] |
| Hadamard 変換（XOR） | [fwht](fwht.md) | O(nN) | 逆は各段で 2 で割る。整数は割り切れを検査 |
| AND・OR・XOR 畳み込み | [bitwise_and/or/xor_convolution](bitwise_convolution.md) | O(nN) | 同じ長さ。XOR は 2 で割れる係数 |

### 部分集合畳み込み

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| h[S] = Σ_(T⊆S) a[T]·b[S∖T] | [subset_convolution](subset_convolution.md) | O(n²N) | 環の型ならどれでも。整数は途中の超過を検査 |
| 同じ（素数 mod の int 配列） | [subset_convolution_mod](fast_subset_convolution.md) | O(n²N) | 素数の法 |
| 交差の大きさ別 | [intersection_size_convolution](intersection_convolution.md) | O(n²N) | 法 1〜2·10^9（合成数・1 も可）。結果は [n+1][N] |
| 1 項ずつ入れる | [OnlineSubsetConvolution](online_subset_convolution.md) | 全体で O(n³N) | 素数の法、n ≤ 24。次の入力が前の答えに依存してよい |

### 集合冪級数（SPS）

| 用途 | 実装・説明 | 時間 | 条件・結果 |
|---|---|---|---|
| inv・exp・log | [sps_inv / sps_exp / sps_log](set_power_series.md) | O(n²N) | 素数の法。f[∅] が ≠ 0・= 0・= 1 |
| 多項式との合成 | [sps_compose](sps_composition.md) | O(d·n + n³N) | 素数の法。inner[∅] ≠ 0 も可 |
| 集合分割 | [set_partition_sum / set_partition_by_blocks](set_partition.md) | O(n²N) / O(n·3^n) | 和は素数の法、ブロック数別は法 1〜2·10^9 |
| Σ_S w[S]·(f^k)[S] | [sps_power_projection](sps_power_projection.md) | O(n³N + n·count) | 素数の法。f[∅] ≠ 0 も可 |

素数の法が要る関数に合成数の法を渡すと、コンパイルエラー（static_assert）になります。長さが 2 冪でない・長さがそろわないときは invalid_argument、SPS の f[∅] の条件を外すと domain_error、OnlineSubsetConvolution の容量は length_error です。

## 共通仕様（列挙・SOS・4 変換）

- C++17、namespace cp。マスクの列挙はuint64_t、変換の配列はvector<T>でin-placeです。添字0は空集合、長さN=2^nならN−1が全体集合。
- 列挙APIは結果をcallbackへ逐次渡し、内部に蓄積しません。Submaskは0も既定で含み、Supermaskは指定された下位bitsビットの全体集合だけを扱います。0〜64ビットと終端を検査し、1<<64や終端からの折り返しを避けます。callbackの戻り値による打切りはありません。
- 4変換とSOSは**正の2冪長**を要求します。空・非2冪は変更前にinvalid_argument。長さ1（n=0）はそのままです。固定のビット数上限は設けず、メモリとO(n2^n)の処理が収まる範囲で使います。
- ゼータは可換・結合的な加算+=、メビウスは可換な加法群の減算-=が必要です。独自mod型なら合成数法・法1も可で、除算・逆元は使いません。boolは未対応です。
- bool以外の標準整数は中間の加減算を検査し、超過でoverflow_error。符号なし減算も負になる場合は拒否します。途中の例外では以前の更新が残ります。独自型・汎用SOSのmerge内の算術は利用者が管理します。
- SOSの引数1個の版は部分集合ゼータと同じ和。merge指定版はmin/max/OR等も使えます。単位元やT(0)を要求しません。非可換・非結合のmergeに数学的な全部分集合の集約は保証しません。
- 3.12の[dp_optimization/subset_dp.hpp](../../dp_optimization/subset_dp.hpp)にあったfor_each_submask・subset_zeta_transform・subset_mobius_transformの本体を移動しました。旧includeと関数名は保持し、旧ヘッダは新しい3ヘッダを明示includeします。TSPは3.12に残します。整数の超過検査と逆変換のビット降順処理が追加された点は、旧入口にも適用されます。

## 計算量と選び方

- 1つのSubmask列挙はO(2^popcount(mask))、Supermask列挙はO(2^(bits−popcount(mask)))。callbackの費用は別、追加空間O(1)。全maskと全submaskの組は3^nです。
- 変換・SOSはN=2^nとしてO(nN)時間、追加空間O(1)。加減算／mergeは正確にnN/2回です。型の演算費用を掛けます。
- 1つの集合だけ調べる場合は列挙、全ての集合について同じ和・集約を求める場合はSOS／ゼータを使います。集計済みの加法データから元を復元する場合は、同じ向きのメビウスを使います。

## ローカル検証

```sh
python3 verify/run_set_function.py
python3 verify/run_set_function.py --sanitize
python3 verify/run_dp_optimization.py
python3 verify/run_dp_optimization.py --sanitize
node verify/visualizations/set_function_model_test.js
node verify/visualizations/set_function_variants_model_test.js
node verify/visualizations/set_function_browser_test.mjs --browser /path/to/chromium
```

`--compiler clang++`で変更できます。`run_set_function.py` は次を確かめます。

- 20 ヘッダの単独・重複・逆順・混在 include（debug/release）と複数翻訳単位、使う標準ヘッダを各ヘッダが自分で include していること。素数の法が要る 8 通りの呼び出しが法 12 でコンパイルエラーになること
- 18 ページのコードと出力が使用例とその出力に一致すること、ローカルのリンク
- 基本 7 件：4 ジャッジ形式・256 ケース、Python 任意精度 2,428 クエリ。2,047 基準 mask・177,146 組、6,654 三値表・180 ランダム表、全 int8 加減算、mod12・複素数・単位元不要の型、2^20 項の全出力と演算回数
- 拡張 11 件：[素朴な別実装との乱択比較](../../verify/set_function/random_test.cpp)（約 15 万回）。素数の法 8 通り、合成数の法と法 1、long long・unsigned long long・素数体の型・法 12 の型・double で、定義どおりの和・集合分割の列挙・exp と log の式などと比べ、例外の種類と、例外のとき入力を書き換えないことも確かめます

旧 DP カテゴリも通常・サニタイザの debug/release で回帰確認します。オンライン AC は未確認です。

[図解](../../visualizations/set_function/index.html)は、拡張 9 件も含めて 16 モードです。ビット列、列挙の次のmask、各ビット段階の配列、読み取り元と更新先、注目する集合への途中の寄与を表示します。表は4ビット、列挙は64ビット・自由ビット8個まで。基本 7 件は2,853入力・50,838スナップショットを、処理済みビットを制限した集合の定義から独立に照合します。拡張 9 件は C++ の出力と 2 万件の乱択入力で比べ、値と例外の種類が一致することを確かめています。

## 追加の経緯

基本 7 件のほかは、次の作業で追加し、ここへまとめました。それぞれの一覧と検証も残っています。

- 高度なアルゴリズムの追加：Subset Convolution（[対応表](../advanced/README.md)、`python3 verify/run_advanced.py`）
- 3.16〜3.20 A 項目の補完：FWHT・AND/OR/XOR 畳み込み・Ranked Zeta（[補完一覧](../transform_a/README.md)、`python3 verify/run_transform_a.py`）
- 3.16〜3.20 B 項目：SPS の inv/exp/log・合成・集合分割・素数 mod の部分集合畳み込み（[全 31 項目](../b_16_20/README.md)、`python3 verify/run_b_16_20.py`）
- Q 追加項目：Q-40 SPS Power Projection・Q-41 オンライン集合関数畳み込み・Q-42 交差サイズ別の集合畳み込み（[Q 全 31 項目](../polynomial_extensions/README.md)、`python3 verify/run_polynomial_extensions.py`）
