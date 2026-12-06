---
title: Composed Sum / Product（Q-34）
documentation_of: //fps/composed_polynomial.hpp
---

# Composed Sum / Product（Q-34）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/composed_polynomial.hpp) / [操作できる図解](../../visualizations/fps/index.html#composed_polynomial)

## API・使用条件

`polynomial_composed_sum<Mod,Root>(a,b)`、`polynomial_composed_product<Mod,Root>(a,b)`。

非零多項式。根の重複込みで∏(x−α−β)または∏(x−αβ)。出力monic、入力の先頭係数は捨てる。定数との演算は1。零多項式は`domain_error`（長さの検査より先）。出力次数D=deg(a)deg(b)はfps_max_size未満が必要で、超えると`length_error`（法17ではD≤7、法97ではD≤15）。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTTの素数と原始根）。結果は長さD+1のmonic多項式です。

## 原理・計算量

逆順多項式の対数微分から根の冪和を取得。和は二項畳み込み、積は冪和の点ごとの積。expで多項式へ戻す。

O(M(D))時間・O(D)領域。 M(n) はNTTによる長さnの積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/fps/composed_polynomial.cpp)。

```cpp
#include "fps/composed_polynomial.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    print(cp::polynomial_composed_sum({2, -3, 1}, {-3, 1}));
    print(cp::polynomial_composed_product({2, -3, 1}, {-3, 1}));
}
```

出力:

```text
20 998244344 1
18 998244344 1
```

## 使用する問題・検証範囲

根集合の加法・乗法、代数的数の消去。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#composed_polynomial)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
