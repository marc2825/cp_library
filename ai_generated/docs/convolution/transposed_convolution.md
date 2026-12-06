---
documentation_of: //convolution/transposed_convolution.hpp
---

# 転置原理・固定畳み込みの共有前計算（Q-06）

固定した核との畳み込みとその転置写像を、核の変換を共有して求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/transposed_convolution.hpp) / [操作できる図解](../../visualizations/convolution/index.html#transposed_convolution)

## API・使用条件

`TransposedConvolutionPlan<Mod,Root>(kernel,input_size,output_size)`、`apply(x)`、`transpose(weights)`、`input_size()`、`output_size()`。

kernelと入力長は非零、出力長は0〜全積長。applyとtransposeは正確なサイズを要求する。通常の係数内積で転置し、複素共役ではない。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`。kernelが空・input_sizeが0・output_sizeが全積長を超える場合と、apply/transposeへの長さ違いはinvalid_argument。全積長の切上げ2冪がNTT容量を超えるとlength_error。出力は[0,Mod)で、末尾の0も残します。

## 原理・計算量

切り詰めToeplitz作用と、その転置の相関計算を、周波数添字の反転で実装。内積〈Ax,w〉=〈x,Aᵀw〉を検証する。

構築・各作用O(N log N)、保存O(N)。kernelのNTT値を両方向で共有。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/transposed_convolution.cpp)。

```cpp
#include "convolution/transposed_convolution.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    cp::TransposedConvolutionPlan<> plan({1, 2}, 3, 3);
    print(plan.apply({3, 4, 5}));
    print(plan.transpose({7, 8, 9}));
}
```

出力:

```text
3 10 13
23 26 9
```

## 使用する問題・検証範囲

重み付き係数集約、逆伝播、線形変換の双対。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#transposed_convolution)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
