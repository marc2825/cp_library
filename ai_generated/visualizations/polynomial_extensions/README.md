# 多項式・変換・母関数の図解（Q全31モード）

[開く](index.html) / [API・使用例・検証](../../docs/polynomial_extensions/README.md) / [図解一覧](../README.md)

> 畳み込みの 11 件（[wrap_convolution → convolution_u64](../convolution/index.html#convolution_u64)・[nimber_convolution → convolution_nimber](../convolution/index.html#convolution_nimber)・[transpose → transposed_convolution](../convolution/index.html#transposed_convolution)・[doubling → ntt_doubling](../convolution/index.html#ntt_doubling)・[rader → rader_fft](../convolution/index.html#rader_fft)・[bluestein → bluestein_fft](../convolution/index.html#bluestein_fft)・[ntt64](../convolution/index.html#ntt64)・[avx2 → ntt_avx2](../convolution/index.html#ntt_avx2)・[cyclic_tensor → multidimensional_cyclic_convolution](../convolution/index.html#multidimensional_cyclic_convolution)・[multiplicative → multiplicative_convolution](../convolution/index.html#multiplicative_convolution)・[middle → fast_middle_product](../convolution/index.html#fast_middle_product)）は、新しい UI の[畳み込みの図解](../convolution/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 多項式・形式的冪級数の 13 件（[extended_gcd → polynomial_extended_gcd](../fps/index.html#polynomial_extended_gcd)・[resultant → polynomial_resultant](../fps/index.html#polynomial_resultant)・[factorization → polynomial_factorization](../fps/index.html#polynomial_factorization)・[subset_sum → sharp_p_subset_sum](../fps/index.html#sharp_p_subset_sum)・[prefix_sum → polynomial_prefix_sum](../fps/index.html#polynomial_prefix_sum)・[projection → power_projection](../fps/index.html#power_projection)・[roots → polynomial_roots](../fps/index.html#polynomial_roots)・[composition → fast_composition](../fps/index.html#fast_composition)・[fractional → fractional_linear_transform](../fps/index.html#fractional_linear_transform)・[multivariate → multivariate_fps](../fps/index.html#multivariate_fps)・[ode → differential_equation](../fps/index.html#differential_equation)・[polynomial_matrix](../fps/index.html#polynomial_matrix)・[composed → composed_polynomial](../fps/index.html#composed_polynomial)）は、新しい UI の[多項式・形式的冪級数の図解](../fps/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 線形漸化式・母関数の 4 件（[holonomic](../linear_recurrence/index.html#holonomic)・[reeds_sloane](../linear_recurrence/index.html#reeds_sloane)・[labelled → combinatorial_composition](../linear_recurrence/index.html#combinatorial_composition)・[recurrence_slice](../linear_recurrence/index.html#recurrence_slice)）は、新しい UI の[線形漸化式・母関数の図解](../linear_recurrence/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 集合関数の 3 件（[sps_projection → sps_power_projection](../set_function/index.html#sps_power_projection)・[online_subset → online_subset_convolution](../set_function/index.html#online_subset_convolution)・[intersection → intersection_convolution](../set_function/index.html#intersection_convolution)）は、新しい UI の[集合関数の図解](../set_function/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> これでこのページの図解はすべて分野ごとのページへ移りました。[このページ](index.html)は移した先の一覧を表示します。

入力JSONを変更して実行し、前後移動・先頭/最後・再生で係数表を追います。外部通信・CDNなしでローカルHTMLから動きます。整数modはBigIntを経由し、uint64の入力は10進文字列です。通常は係数32個、集合表64個以下に制限しています。

これは小規模の説明モデルです。FFT/NTTは直接DFT、mod2^64/GF畳み込みは定義の積、因数分解は小素数での試し割り、根は全走査、合成はHorner、Power Projectionは逐次冪、行列式は順列和、prefixとHolonomicは逐次評価、Reeds–Sloaneは最小長の全探索、集合演算は部分集合列挙を使います。C++のSIMD命令・乱択分割・高速block処理の実行トレースではありません。各ステップでその差を説明します。Holonomic図解は既知の式の生成を示し、推定APIはC++の比較テストで検証します。

31サンプルの出力を実C++使用例と共有し、独立のランダム比較も置いています。FFT表示は実部・虚部を10^6倍して丸めます。図の長い数字は省略し、下の表で全桁を表示します。

```sh
node verify/visualizations/polynomial_extensions_model_test.js
node verify/visualizations/polynomial_extensions_browser_test.mjs --browser /path/to/chromium
```
