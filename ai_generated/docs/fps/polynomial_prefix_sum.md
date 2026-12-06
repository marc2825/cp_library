---
title: 多項式の不定和分（Q-09）
documentation_of: //fps/polynomial_prefix_sum.hpp
---

# 多項式の不定和分（Q-09）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_prefix_sum.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_prefix_sum)

## API・使用条件

`polynomial_prefix_sum<Mod>(f)` → Sの昇冪係数。

S(0)=0、S(x+1)-S(x)=f(x)。次数(f)+1<Modを要求（満たさなければ`domain_error`）。ゼロ多項式は空、それ以外は末尾0を除いたfの長さ+1項。離散和であり連続積分とは異なる。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。

## 原理・計算量

Pascal係数による差分作用は次数を1下げる三角行列。高次から解いて定数0を指定する。

O(D²)時間・O(D²)領域。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_prefix_sum.cpp)。

```cpp
#include "fps/polynomial_prefix_sum.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::polynomial_prefix_sum<17>({0, 1})); }
```

出力:

```text
0 8 9
```

## 使用する問題・検証範囲

多項式重みのprefix和・Faulhaber型の和。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_prefix_sum)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
