---
documentation_of: //convolution/multidimensional_cyclic_convolution.hpp
---

# 多変数巡回畳み込み（Q-25）

各軸の添字をその軸の長さで割った余りで足す、多次元の巡回畳み込みを求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/multidimensional_cyclic_convolution.hpp) / [操作できる図解](../../visualizations/convolution/index.html#multidimensional_cyclic_convolution)

## API・使用条件

`multidimensional_cyclic_convolution<Mod,Root>(a,b,shape)`。

最後の軸が最速、shapeの各軸は正。a,bの長さは形状の積と一致。0次元は長さ1のscalar。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`。配列長と形状の積の不一致・長さ0の軸はinvalid_argument。内部で通常の多次元積を取るため、全積の体積∏(2s_i−1)がNTT容量（既定2^23）を超えるとlength_error。

## 原理・計算量

既存tensor通常積を共有し、各軸を指定周期で還元。任意の軸長を扱う。

パディング体積V=∏(2s_i−1)に対しO(V log V)、領域O(V)。次元によって入力体積から大きく膨らむ。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/multidimensional_cyclic_convolution.cpp)。

```cpp
#include "convolution/multidimensional_cyclic_convolution.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::multidimensional_cyclic_convolution({1, 2, 3, 4}, {1, 0, 0, 1}, {2, 2})); }
```

出力:

```text
5 5 5 5
```

## 使用する問題・検証範囲

多次元トーラス上の遷移・周期境界付き畳み込み。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#multidimensional_cyclic_convolution)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
