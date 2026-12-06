---
documentation_of: //convolution/fast_middle_product.hpp
---

# 高速中間積（Q-35）

中間積c[k]=Σ_i a[k+i]b[i]を、全長の積より短い巡回積で求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/fast_middle_product.hpp) / [操作できる図解](../../visualizations/convolution/index.html#fast_middle_product)

## API・使用条件

`fast_middle_product<Mod,Root>(a,b)` → c[k]=Σ_i a[k+i]b[i]。

0<|b|≤|a|、|a|≤NTT容量。結果長|a|−|b|+1。[middle_product](middle_product.md)と同じ値を、長さ|a|の切上げ2冪の巡回積で求めます。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`。|b|=0または|a|<|b|はinvalid_argument、|a|がNTT容量を超えるとlength_error。|a|−|b|+1と|b|の小さい方が16以下なら直接和で求めます。

## 原理・計算量

反転bとの巡回積で折返しが起こるのは採用範囲より前だけ。必要な中央区間は汚染されない。

O(N log N)時間・O(N)領域、N=ceil_pow2(|a|)。全積のceil_pow2(|a|+|b|−1)を避ける。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/fast_middle_product.cpp)。

```cpp
#include "convolution/fast_middle_product.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::fast_middle_product({1, 2, 3, 4, 5}, {2, 1})); }
```

出力:

```text
4 7 10 13
```

## 使用する問題・検証範囲

相関、転置畳み込み、Power Projectionの逆作用。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#fast_middle_product)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
