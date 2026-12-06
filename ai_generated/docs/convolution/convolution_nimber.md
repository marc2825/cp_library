---
documentation_of: //convolution/convolution_nimber.hpp
---

# GF(2^64) 畳み込み（Q-05）

係数をnimber（GF(2^64)）として、XORを和・nim積を積とする畳み込みを求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/convolution_nimber.hpp) / [操作できる図解](../../visualizations/convolution/index.html#convolution_nimber)

## API・使用条件

`convolution_nimber(const vector<uint64_t>& a, const vector<uint64_t>& b) -> vector<uint64_t>`。

既存Conway nimber基底。加算はXOR、乗算はnim_product。整数mod 2^64とは異なる。空は空。

C++17・`namespace cp`。係数は昇冪で、末尾の0も残して|a|+|b|−1個を返します。Karatsuba法で計算し、NTTや法は使いません。例外は長さ超過のlength_errorだけです。

## 原理・計算量

既存Nimberと環上Karatsubaを共有し、公開入口を整数の係数表現へ接続する。

KaratsubaでO(N^log2(3))体演算、領域O(N)。nim_product自体のコストを含めた定数は大きい。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/convolution_nimber.cpp)。

```cpp
#include "convolution/convolution_nimber.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::convolution_nimber({1, 2, 3}, {2, 1})); }
```

出力:

```text
2 2 3 3
```

## 使用する問題・検証範囲

GF(2^64)上の多項式積・符号理論の計算に使用します。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#convolution_nimber)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
