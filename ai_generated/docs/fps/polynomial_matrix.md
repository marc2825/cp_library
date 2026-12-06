---
title: 多項式行列式・評価行列Prefix Product（Q-24）
documentation_of: //fps/polynomial_matrix.hpp
---

# 多項式行列式・評価行列Prefix Product（Q-24）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_matrix.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_matrix)

## API・使用条件

`PolynomialMatrix=vector<vector<vector<int>>>`、`polynomial_matrix_determinant<Mod>(a)`、`polynomial_matrix_prefix_product<Mod,Root>(a,start,count,max_block_degree=65536)`。

正方行列。空行列式1。prefixはM(start+count−1)…M(start)の順序、count0は単位行列。引数は体へ還元して評価。非正方は`invalid_argument`。行列式は任意の素数でNTTを使わず、特異なら空。prefixは成分の最大次数をD、b=max(1,⌊√(count/D)⌋)として、b·D≤max_block_degree、b·D<Mod、b·D+1≤fps_max_size、⌊count/b⌋≤max_block_degreeかつ⌊count/b⌋<fps_max_sizeでなければ`length_error`。D=0（定数行列）は二分累乗で制限なし。

C++17、namespace `cp`。行列式のテンプレート引数は `Mod` だけ、値の積は `Mod, Root`（既定998244353, 3）。行列式は末尾0を除いた多項式、値の積はF_pのn×n行列を返します。

## 原理・計算量

係数の多項式そのものを保持した分数なし消去と、連続評価点のbaby-step/giant-step積。単なる一地点評価のAPIではない。

行列式はBareiss、行列サイズr・途中次数Dで保守的O(r³D²)。prefixはb≈√(count/degree)、多項式block構築とr²回の多点評価、O(r³count/b)の行列積。定数行列は二分累乗。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_matrix.cpp)。

```cpp
#include "fps/polynomial_matrix.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    cp::PolynomialMatrix a{{{0, 1}, {1}}, {{1}, {0, 1}}};
    print(cp::polynomial_matrix_determinant(a));
    auto p = cp::polynomial_matrix_prefix_product(a, 0, 3);
    for (const auto &row : p)
        print(row);
}
```

出力:

```text
998244352 0 1
3 3
3 3
```

## 使用する問題・検証範囲

多項式行列の特異性、P-recursiveの大きな添字。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_matrix)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
