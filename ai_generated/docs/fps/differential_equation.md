---
title: FPSの微分方程式（Q-33）
documentation_of: //fps/differential_equation.hpp
---

# FPSの微分方程式（Q-33）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/differential_equation.hpp) / [操作できる図解](../../visualizations/fps/index.html#differential_equation)

## API・使用条件

`fps_solve_linear_ode<Mod,Root>(a,b,int initial,size_t n)` はy′=a(x)y+b(x)、`fps_solve_polynomial_ode<Mod,Root>(coefficients,int initial,size_t n)` はy′=Σ_j c_j(x)·y^j（c_j=coefficients[j]）を、y(0)=initialでmod x^nまで解きます。

n≤fps_max_size（超えると`length_error`。n≤Modはこれで自動的に満たされます）。n=0なら空、結果はちょうどn項。初期値を指定する一階方程式。特異なy'係数や連立方程式はこのAPIの範囲外。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTTの素数と原始根）。

## 原理・計算量

積分因子による線形解とNewton線形化。補正δ'=F_yδ+F−y'、δ(0)=0を倍増精度で解く。

線形はO(M(n))、y次数dの多項式右辺は保守的にO(d M(n) log n)、領域O(dn+n)。 M(n) はNTTによる長さnの積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/fps/differential_equation.cpp)。

```cpp
#include "fps/differential_equation.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::fps_solve_polynomial_ode({{}, {}, {1}}, 1, 6)); }
```

出力:

```text
1 1 1 1 1 1
```

## 使用する問題・検証範囲

漸化式から得た生成関数、Riccati型方程式。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#differential_equation)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
