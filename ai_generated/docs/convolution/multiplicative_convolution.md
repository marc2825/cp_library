---
documentation_of: //convolution/multiplicative_convolution.hpp
---

# 乗法剰余添字の畳み込み（Q-26）

素数pについて、添字の積i·j mod pで集計する畳み込みを求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/multiplicative_convolution.hpp) / [操作できる図解](../../visualizations/convolution/index.html#multiplicative_convolution)

## API・使用条件

`multiplicative_convolution<Mod,Root>(a,b)`。

添字法p=a.size()=b.size()は素数（pが素数でない・長さが違うときはinvalid_argument）。係数法Modとは独立です。内部で長さp−1同士の通常積を取るため2p−3がNTT容量（既定2^23、p≲4.19×10^6）以下である必要があり、超えるとlength_error。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`で、出力は長さpの[0,Mod)の値です。

## 原理・計算量

非零添字を原始根の離散対数順に並べ、指数の巡回積を取る。添字0の寄与は別途集計。

O(p log p)時間・O(p)領域、原始根の探索を除く。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/multiplicative_convolution.cpp)。

```cpp
#include "convolution/multiplicative_convolution.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::multiplicative_convolution({1, 2, 3, 4, 5}, {0, 1, 0, 0, 0})); }
```

出力:

```text
1 2 3 4 5
```

## 使用する問題・検証範囲

[Multiplicative Convolution](https://judge.yosupo.jp/problem/mul_modp_convolution)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#multiplicative_convolution)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
