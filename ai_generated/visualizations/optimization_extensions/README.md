# O/Bの操作できる図解

[開く](index.html) / [API・検証](../../docs/optimization_extensions/README.md) / [図解一覧](../index.html)

> Q(ω) の [omega_rational](../game_theory/index.html#omega_rational) は、新しい UI の[ゲーム理論の図解](../game_theory/index.html)へ移しました。新しいページは C++ と同じ BigRational（BigInt の分数）で計算し、C++ の出力と比べています。これで 9 モードすべてを移したので、このページは移した先の一覧だけを出します。古い URL で開くと移動先へ転送します。下の記述は移す前の記録です。

> 組合せ最適化の 8 件（[linear_program](../combinatorial_optimization/index.html#linear_program)・[low_dimensional_lp](../combinatorial_optimization/index.html#low_dimensional_lp)・[matroid_union](../combinatorial_optimization/index.html#matroid_union)・[fractional_programming](../combinatorial_optimization/index.html#fractional_programming)・[weighted_matroid_intersection](../combinatorial_optimization/index.html#weighted_matroid_intersection)・[base_polyhedron](../combinatorial_optimization/index.html#base_polyhedron)・[submodular_optimization](../combinatorial_optimization/index.html#submodular_optimization)・[integer_program](../combinatorial_optimization/index.html#integer_program)）は、新しい UI の[組合せ最適化の図解](../combinatorial_optimization/index.html)へ移しました。新しいページは C++ と同じ BigRational（BigInt の分数）で計算し、C++ の出力と比べています。古い URL で開くと移動先へ転送します。下の記述のうち移したモードの部分は、移す前の記録です。移動先の「図で省略していること」が最新です。

O全8項目・B-20を9モードで追います。JSONを編集し、予算や制約、重みを変えて再実行できます。前後移動・先頭／最後・自動再生で、pivot表、分配の交換路、要素数別の重み、貪欲基、cutting-planeの上下界、整数分枝、Q(ω)の約分を表示します。

図解のLP・低次元LP・分枝限定はJavaScript Numberと小さいepsilonを用いる説明モデルです。C++のBigRationalによる証明を再現するものではありません。通常の整数係数・有理入力を小規模で比較する教材として使います。分数計画もNumberです。Q(ω)の多項式だけは既存の[BigInt有理数モデル](../computational_geometry/model.js)を共有します。

LPは変数6・制約16、低次元LPは2Dのみ、マトロイド・集合関数は8要素まで。LP/整数計画/集合関数の一般係数は絶対値1000以下、反復・候補・ノード予算は0〜256です。図の多角形は表示窓で切ったもので、そこから非有界性を判定しません。C++の低次元LPは1〜3Dを扱います。

マトロイドの図解oracleはグループ容量、基多面体は被覆関数、劣モジュラ最小化は無向カット＋モジュラ項に限定しています。C++は独立性・集合関数の一般oracleを受けます。整数計画は2変数の図表示を中心とし、有限上下限のLP緩和と分枝を追います。Q(ω)は整数係数・次数6以下を入力し、約分結果とω+1との比較、1/ωと0の比較、1+1/ωの標準部分を表示します。

[サンプル参照値](../../verify/optimization_extensions/visualization_expected.json)をC++の実行例と共用し、モデルとChromiumで照合します。全モードの入力変更・移動・再生・エラー復帰・リンク・390px表示も検証します。

```sh
node verify/visualizations/optimization_extensions_model_test.js
node verify/visualizations/optimization_extensions_browser_test.mjs --browser /path/to/chromium --screenshot /tmp/optimization.png
```
