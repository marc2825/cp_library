---
title: FPSの一次分数変数変換（Q-30）
documentation_of: //fps/fractional_linear_transform.hpp
---

# FPSの一次分数変数変換（Q-30）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/fractional_linear_transform.hpp) / [操作できる図解](../../visualizations/fps/index.html#fractional_linear_transform)

## API・使用条件

`fps_fractional_linear_transform<Mod>(f,c,n)`。

f(x/(1−cx)) mod x^nをちょうどn項返します（cはlong long）。一般の(ax+b)/(cx+d)は扱いません。逆変換はcを−cに置換。除算がなく小標数でも可。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。

例外は投げません。

## 原理・計算量

`[x^k](x/(1−cx))^j=C(k−1,j−1)c^(k−j)`。Pascal行を更新する。

O(n²)時間・O(n)領域。

## 使用例

[コンパイルして動かすソース](../../examples/fps/fractional_linear_transform.cpp)。

```cpp
#include "fps/fractional_linear_transform.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::fps_fractional_linear_transform({1, 2, 3}, 1, 5)); }
```

出力:

```text
1 2 5 8 11
```

## 使用する問題・検証範囲

一次分数置換、二項係数型の級数変換。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#fractional_linear_transform)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
