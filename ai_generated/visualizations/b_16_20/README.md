# 3.16〜3.20 B項目の図解

[図解を開く](index.html) / [API・使用例・検証](../../docs/b_16_20/README.md) / [一次資料](../../docs/b_16_20/references.md) / [図解一覧](../index.html)。ローカルのHTMLを直接開けます。外部通信・追加パッケージは不要です。

> 畳み込みの 7 件（[relaxed_convolution](../convolution/index.html#relaxed_convolution)・[gcd_lcm_convolution](../convolution/index.html#gcd_lcm_convolution)・[min_plus_convolution](../convolution/index.html#min_plus_convolution)・[multidimensional_convolution](../convolution/index.html#multidimensional_convolution)・[convolution_large](../convolution/index.html#convolution_large)・[middle_product](../convolution/index.html#middle_product)・[chirp_z](../convolution/index.html#chirp_z)）は、新しい UI の[畳み込みの図解](../convolution/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 多項式・形式的冪級数の 8 件（[composition](../fps/index.html#composition)・[compositional_inverse](../fps/index.html#compositional_inverse)・[sparse_fps](../fps/index.html#sparse_fps)・[online_fps](../fps/index.html#online_fps)・[polynomial_gcd](../fps/index.html#polynomial_gcd)・[polynomial_mod_pow](../fps/index.html#polynomial_mod_pow)・[subproduct_tree](../fps/index.html#subproduct_tree)・[partial_fraction](../fps/index.html#partial_fraction)）は、新しい UI の[多項式・形式的冪級数の図解](../fps/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 線形漸化式・母関数の 6 件（[infer_nth](../linear_recurrence/index.html#infer_nth)・[p_recursive](../linear_recurrence/index.html#p_recursive)・[egf](../linear_recurrence/index.html#egf)・[coefficient_extraction](../linear_recurrence/index.html#coefficient_extraction)・[rational_generating_function](../linear_recurrence/index.html#rational_generating_function)・[polynomial_geometric_sum](../linear_recurrence/index.html#polynomial_geometric_sum)）は、新しい UI の[線形漸化式・母関数の図解](../linear_recurrence/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 集合関数の 4 件（[set_power_series](../set_function/index.html#set_power_series)・[sps_composition](../set_function/index.html#sps_composition)・[set_partition](../set_function/index.html#set_partition)・[fast_subset_convolution](../set_function/index.html#fast_subset_convolution)）は、新しい UI の[集合関数の図解](../set_function/index.html)へ移しました。このページの古い URL で開くと移動先へ転送します。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> 線形代数の 5 件（[sparse_matrix](../linear_algebra/index.html#sparse_matrix)・[black_box](../linear_algebra/index.html#black_box)・[wiedemann](../linear_algebra/index.html#wiedemann)・[minimal_polynomial](../linear_algebra/index.html#minimal_polynomial)・[low_rank_update](../linear_algebra/index.html#low_rank_update)）は、新しい UI の[線形代数の図解](../linear_algebra/index.html)へ移しました。行列木定理の [matrix_tree → trees](../graph_combinatorics/index.html#trees) は、グラフの組合せ構造の図解の全域木の数へ移しました（linear_algebra/matrix_tree.hpp は graph_combinatorics/matrix_tree.hpp の転送です）。このページの古い URL で開くと移動先へ転送します（名前の変わったモードは新しい名前へ）。下の記述のうちこれらのモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

> これでこのページの図解はすべて分野ごとのページへ移りました。[このページ](index.html)は移した先の一覧を表示します。

JSONの入力を変えて「入力を反映」を押し、最初・戻る・次へ・最後・再生で係数や内部状態を追います。表とセル図を連動させ、行列木では入力グラフも表示します。右下から個別のAPIへ辿れます。

## 図の範囲と簡略化

全31項目に独立したモードがあります。modは101以下の素数、通常の係数は最大16項、観測は24項、集合関数は4変数まで、正方行列は4次までです。各モードは入力時に追加の形状・次数・零条件を検査します。入力係数は絶対値100万以下で正規化し、Numberの正確な整数範囲内で演算します。多項式剰余冪の指数は10進文字列でuint64まで、ビット操作にBigIntを使います。図の直接積はC++のNTT作業容量制約を再現しません。例えば法17のC++ FPS精度上限は8ですが、図ではより多い小入力を直接計算できます。

- Relaxed/Onlineは既知係数の寄与を直接表示し、予約ブロックのNTT処理やキャッシュは図にしません。Sparseもdenseな小配列へまとめ、係数漸化式を追います。Sparse powは小さい指数の繰り返し積です。
- ブロック積は各ブロック対の加算、tensorは座標とflat index、Middleは窓内積、Chirp-Zは等比点とHornerを表示。GCD/LCMとMin-Plusは全組の定義計算で、C++の変換・凸列mergeを再現しません。Min-Plusモードは凸列同士です。
- 合成はHorner法を表示し、C++のbaby-step/giant-stepと異なります。合成逆はNewtonの誤差・微分・補正を表示。積木は構築を表示し、評価はHornerを使用します。部分分数は重根ごとの局所Taylor係数と主部を表示します。
- 推定はBMを表示し第N項への延長は80項までの逐次計算。P-recursiveは30項まで、EGFは直接二項和、有理係数は係数漸化式、重み付き等比和は40項までの直接和です。C++の遠い項計算やuint64の高速性を図の処理時間から推測しないでください。
- SPS inv/log/expは高位変数の分割と部分集合積。SPS合成はHorner、集合分割は最小要素で重複除去、Subset Convolutionはranked-zeta・rank積・Möbiusを表示します。
- CSRは重複も保持する行境界と積、Black-BoxはKrylov列と剰余多項式の重み、Wiedemannは射影列とBMを表示。行列最小多項式はI,A,…のベクトル化による依存探索で、C++の各eᵢのKrylov依存のlcmとは独立な確認方法です。
- Low-RankはAを入力して初期逆を計算します。C++APIは既知のA^-1を受け取ります。核行列KとWoodbury補正、特異更新を表示します。Matrix TreeはLaplacianと余因子です。

## 検証

```sh
node verify/visualizations/b_16_20_model_test.js
node verify/visualizations/b_16_20_browser_test.mjs --browser /path/to/chromium
```

モデルの最終値と途中状態、拒否条件を独立な小入力の定義計算と照合します。ブラウザでは31モードの入力編集・履歴・再生・拒否・モード切替・ローカルリンクと390px幅を検査します。C++の速度・例外発生後の内部状態を再現する検証ではありません。
