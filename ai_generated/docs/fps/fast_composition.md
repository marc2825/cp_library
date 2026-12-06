---
title: 高速FPS合成（Q-29）
documentation_of: //fps/fast_composition.hpp
---

# 高速FPS合成（Q-29）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/fast_composition.hpp) / [操作できる図解](../../visualizations/fps/index.html#fast_composition)

## API・使用条件

`fps_compose_fast<Mod,Root>(outer,inner,n)` → `outer(inner)` mod x^n。

inner[0]≠0は`domain_error`（ほかの検査より先、n=0でも）。outerは先頭n項だけを参照し、outerが空ならn個の0を返します。inner[0]≠0の有限多項式の合成は[fps_compose](composition.md)を使います。outerが空でなければn≤fps_max_size、さらにouterが2項以上かつn≥2なら最初の段の2変数の積（長さ6n−3）がntt_max_size以下である必要があり、超えると`length_error`（既定の法ではn≤1,398,101、法97ではn≤5、法17ではn≤3）。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTTの素数と原始根）。結果はちょうどn項です。

例外は上の`domain_error`と`length_error`だけです。

## 原理・計算量

Power Projectionの各線形作用を逆順に転置するKinoshita–Li型の構成。

O(n log² n)時間・O(n log n)領域。

## 使用例

[コンパイルして動かすソース](../../examples/fps/fast_composition.cpp)。

```cpp
#include "fps/fast_composition.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::fps_compose_fast({1, 2, 3}, {0, 1, 2}, 6)); }
```

出力:

```text
1 2 7 12 12 0
```

## 使用する問題・検証範囲

[Composition of Formal Power Series](https://judge.yosupo.jp/problem/composition_of_formal_power_series)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#fast_composition)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
