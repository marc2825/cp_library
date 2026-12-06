# 3.16 畳み込み・高速変換

NTT・FFT（任意長のBluestein、素数長のRaderを含む）と、mod素数・任意mod・64ビット整数・mod 2^64・GF(2^64)・実数／複素数の畳み込み、巨大な長さ・オンライン・多次元・中間積・ビット演算の添字・GCD/LCM・Min-Plusの畳み込みをまとめます。

C++17・`namespace cp`。[all.hpp](../../convolution/all.hpp)でまとめて、個別ヘッダでも使えます。

[操作できる図解：28 件](../../visualizations/convolution/index.html) / [使用例](../../examples/convolution/) / [一次資料・設計判断](references.md)

## 一覧

分け方は図解のメニューと同じです。

### NTT と mod の畳み込み

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 有限体で変換 | [ntt / ntt_max_size](ntt.md) | 既定998244353、素数と原始根を検査。2冪長 |
| 通常のmod畳み込み | [convolution](convolution.md) | 整数入力を正規化し、NTTで正確に計算 |
| 通常の整数畳み込み | [convolution_ll](convolution_ll.md) | 3法CRT、64ビット整数。絶対値の十分条件を検査 |
| 任意の法の畳み込み | [convolution_mod](convolution_mod.md) | 法1〜2×10^9（合成数も可）。3素数のCRT |
| mod 2^64 の畳み込み | [convolution_u64](convolution_u64.md) | uint64_tの積を2^64で折り返した正確な値 |
| 64ビットのNTT | [ntt64 / convolution_ntt64](ntt64.md) | 法2^64−2^32+1。GCC/Clang |
| AVX2のNTT | [ntt_avx2](ntt_avx2.md) | nttと同じ結果。AVX2がなければ通常の計算 |
| NTTの長さの倍化 | [ntt_doubling](ntt_doubling.md) | 長さnの変換値から、0埋めした長さ2nの変換値 |
| NTTの上限を超える畳み込み | [convolution_large](convolution_large.md) | ブロックに分けて積を足す |

### FFT（浮動小数点）

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 実数・複素数のFFT | [fft / fft_real](fft.md) | float/double/long double、全スペクトル、近似値 |
| 実数・複素数の畳み込み | [convolution_fft](convolution_fft.md) | 自動0埋め、実数または複素数の近似値 |
| 素数長のDFT | [rader_fft](rader_fft.md) | 長さn−1の巡回畳み込みへ帰着 |
| 任意長のDFT | [bluestein_fft](bluestein_fft.md) | chirp列との畳み込みへ帰着 |

### 中間積・転置・オンライン・等比点

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 中間積 | [middle_product](middle_product.md) | 全長の積の中央の\|a\|−\|b\|+1個 |
| 中間積（短い変換） | [fast_middle_product](fast_middle_product.md) | 長さ\|a\|の切上げ2冪の巡回積 |
| 転置原理 | [TransposedConvolutionPlan](transposed_convolution.md) | 固定した核の畳み込みと、その転置 |
| オンライン畳み込み | [RelaxedConvolution](relaxed_convolution.md) | 係数を1項ずつ受け取り、その時点の積の係数を返す |
| 等比点での評価 | [chirp_z](chirp_z.md) | f(start·ratio^k)、k<count |

### 係数の環・添字を変えた畳み込み

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| 原始根のない環の積 | [convolution_karatsuba](karatsuba.md) | O(N^1.585)、整数の途中超過は例外 |
| GF(2^64)の畳み込み | [convolution_nimber](convolution_nimber.md) | nimberの和（XOR）と積 |
| 添字の積 | [multiplicative_convolution](multiplicative_convolution.md) | 素数pでi·j mod pに集計 |
| 多次元 | [multidimensional_convolution](multidimensional_convolution.md) | 各軸で添字を足す通常の積 |
| 多次元の巡回 | [multidimensional_cyclic_convolution](multidimensional_cyclic_convolution.md) | 各軸で添字を軸の長さで割った余りに足す |
| GCD・LCM | [gcd_convolution / lcm_convolution](gcd_lcm_convolution.md) | 3.14の実装を共有 |
| Min-Plus | [min_plus_convolution_*](min_plus_convolution.md) | 3.12の実装を共有。凸・凹の形を使う |

### ビット演算の添字（集合関数）

| 用途 | 実装・説明 | 条件・結果 |
|---|---|---|
| Walsh–Hadamard変換 | [fwht](fwht.md) | 2冪長、逆変換は割り切れないとdomain_error |
| AND・OR・XORの畳み込み | [bitwise_and/or/xor_convolution](bitwise_convolution.md) | 3.19と同じ公開関数 |

## 規約

通常の畳み込みは **c[k]=Σ_(i+j=k) a[i]b[j]** で、係数は定数項から昇冪順です。空を含む場合は空、それ以外は|a|+|b|−1個を返し、末尾の0も残します。畳み込み関数は自動0埋めです。ntt・fft・ntt64・ntt_avx2は2冪長を利用者が用意します（bluestein_fftは任意長、rader_fftは素数長）。

NTTとFFTはどちらも順変換に正の指数、逆変換に負の指数と1/nを使い、自然順→自然順です。FFTを他ライブラリと比較するときは符号と正規化を確認してください。

mod版はNTTに適した素数が対象です。任意法への高速CRT版は[convolution_mod](convolution_mod.md)を使います。整数版は保守的な絶対値上限を満たす場合に正確な値を返し、打ち消しで上限を超える入力も明示的に拒否します。実数・複素数版は近似値なので、整数の正確さが必要な場合と使い分けます。

3.14の[約数・倍数による畳み込み](../number_theory_convolution/README.md)は添字のgcd・lcm・約数で集計する別カテゴリで、ここの[GCD / LCM Convolution](gcd_lcm_convolution.md)はその実装を共有する入口です。Boostなどの外部ライブラリには依存しません。ただし[ntt64](ntt64.md)は`unsigned __int128`（GCC/Clangの拡張）を使うため、ntt64.hppとall.hppはGCC/Clangが前提です。[ntt_avx2](ntt_avx2.md)はx86のGCC/Clangでだけ`<immintrin.h>`・`target("avx2")`・`__builtin_cpu_supports`を使い、それ以外では通常のnttで計算します。

## 検証

```sh
python3 verify/run_convolution.py
python3 verify/run_convolution.py --sanitize
node verify/visualizations/convolution_model_test.js
node verify/visualizations/convolution_variants_model_test.js
node verify/visualizations/convolution_browser_test.mjs --browser /path/to/chromium
```

`make verify-convolution`、全図解モデルは`make verify-visualizations`。Python/npmの追加パッケージは不要です。

`convolution/`の全29ヘッダ（all.hpp・detailを含む）の単独／逆順／混在includeと複数翻訳単位を検証します。27個の解説のコードが使用例と同じであること、使用例27個の出力が解説の出力と同じであることも確かめます。

基本の5件（ntt・convolution・convolution_ll・fft・convolution_fft）は、5ジャッジ形式・360ケースを検証します。14,641組の三値配列、8組の法／根、直接の有限体DFT・複素DFT、400ランダム整数積・300複素数積、Python任意精度858組・2,838出力と比較します。空・1要素・2冪境界・符号付き／符号なし極値・CRTの符号・保守的上限・NaN/Inf・非有限の途中値も含みます。

2^20点NTT、10万×10万の整数／mod積、65,537×65,537の実数FFTも確認します。doubleの大きい実数例では全出力の絶対誤差を測定しますが、この試験の誤差を一般の保証値とはしません。

ほかの22件は[random_test.cpp](../../verify/convolution/random_test.cpp)で、素朴な別実装と乱択で比べます（14,674回）。

- 法998244353・97・17で、NTTの容量の境界をまたぐ長さを選びます。
- nim積は、mexの定義から作った表と体の公理で確かめた別実装と比べます。
- Rader・Bluesteinはlong doubleの直接DFTと、ntt64は直接の有限体DFTと比べます。
- 投げる例外の種類も確かめます。

[検証入口](../../verify/run_convolution.py)：通常／ASan・UBSan、debug/release。オンラインACは未確認です。

各項目を追加したときの検証入口も、それぞれ動かせます。任意mod畳み込みは`python3 verify/run_advanced.py`、Karatsuba・FWHT・AND/OR/XORは[A補完の一覧](../transform_a/README.md)（`python3 verify/run_transform_a.py`）、B項目7件は[B項目の一覧](../b_16_20/README.md)（`python3 verify/run_b_16_20.py`）、Q項目11件は[Q項目の一覧](../polynomial_extensions/README.md)（`python3 verify/run_polynomial_extensions.py`）。
