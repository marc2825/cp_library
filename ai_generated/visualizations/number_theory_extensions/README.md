# 数論の追加項目の図解

[図解を開く](index.html) / [API・検証](../../docs/number_theory_extensions/README.md) / [全図解](../README.md)

> 基本数論の 12 件（[segmented_sieve](../number_theory_basic/index.html#segmented_sieve)・[multiplicative_order](../number_theory_basic/index.html#multiplicative_order)・[min_mod_linear](../number_theory_basic/index.html#min_mod_linear)・[floor_sum_polynomial](../number_theory_basic/index.html#floor_sum_polynomial)・[batch_inversion](../number_theory_basic/index.html#batch_inversion)・[discrete_log_table](../number_theory_basic/index.html#discrete_log_table)・[mod_kth_root](../number_theory_basic/index.html#mod_kth_root)・[gaussian_integer](../number_theory_basic/index.html#gaussian_integer)・[continued_fraction](../number_theory_basic/index.html#continued_fraction)・[pell_equation](../number_theory_basic/index.html#pell_equation)・[sum_two_squares](../number_theory_basic/index.html#sum_two_squares)・[mod_sum_polynomial](../number_theory_basic/index.html#mod_sum_polynomial)）は、新しい UI の[基本数論の図解](../number_theory_basic/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 高度な数論の 5 件（[dirichlet_prefix_product](../number_theory_convolution/index.html#dirichlet_prefix_product)・[dirichlet_inverse](../number_theory_convolution/index.html#dirichlet_inverse)・[prime_sum](../number_theory_convolution/index.html#prime_sum)・[min25_sieve](../number_theory_convolution/index.html#min25_sieve)・[multiplicative_summatory](../number_theory_convolution/index.html#multiplicative_summatory)）は、新しい UI の[高度な数論の図解](../number_theory_convolution/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 組合せ論の 2 件（[prime_power_binomial](../combinatorics/index.html#prime_power_binomial)・[large_factorial](../combinatorics/index.html#large_factorial)）は、新しい UI の[組合せ論の図解](../combinatorics/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> これでこのページの図解はすべて分野ごとのページへ移りました。[このページ](index.html)は移した先の一覧を表示します。

JSONを編集し、実行・先頭/前/次/最後・再生を操作できます。区間の残り因子、剰余の点、累積積、BSGSの共通表、商prefix、Gaussianの剰余、連分数の収束値を表示します。計算結果は19個のC++使用例と照合します。390px幅で操作できるレイアウトです。

図解は小入力の説明モデルです。Floor Sumとmod最小値/総和は点ごとに表示し、C++はEuclidを使います。巨大階乗はブロック積を直接計算して表示し、C++は多点評価を使います。mod根、二平方数和、有理数の分母制限近似は独立した全探索を含みます。素数和とMin_25の表更新、固定BSGSの再利用、GaussianとPellの状態遷移は対応する手順を表示します。Min_25の素数初期表は図解では小さい素数を直接列挙します。

入力上限は各モードのエラーに表示します。剰余の法は正、根・階乗は素数、PellのDは非平方数です。画面のplot座標はNumberによる表示、出力の大きな整数はBigIntの文字列です。

```sh
node verify/visualizations/number_theory_extensions_model_test.js
node verify/visualizations/number_theory_extensions_browser_test.mjs --browser /path/to/chromium
```

モデルは5,386件の独立比較、ブラウザは19モード・8編集入力・再生・不正入力・リンク・390px表示を検査します。実行結果は[検証記録](../../docs/number_theory_extensions/README.md#検証)に記載します。
