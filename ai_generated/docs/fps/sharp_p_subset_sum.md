---
title: Sharp P Subset Sum（Q-08）
documentation_of: //fps/sharp_p_subset_sum.hpp
---

# Sharp P Subset Sum（Q-08）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/sharp_p_subset_sum.hpp) / [操作できる図解](../../visualizations/fps/index.html#sharp_p_subset_sum)

## API・使用条件

`sharp_p_subset_sum<Mod,Root>(vector<size_t> weights,limit)` → limit+1項。

非負重み。0は結果全体を2倍、limitを超える重みは結果に影響しません。limit<Modかつlimit<fps_max_size（法17ではlimit≤7、既定の法では2^22未満）が必要で、満たさなければ`length_error`。

C++17、namespace `cp`。既定は `Mod=998244353, Root=3`（NTTの素数と原始根）。結果はちょうどlimit+1項で、末尾の0も残します。

## 原理・計算量

重み頻度を作り、Σ log(1+x^s)の係数を約数倍の走査で集計してexpする。

O(items+limit log limit+M(limit))時間、O(limit)領域。 M(n) はNTTによる長さnの積の時間です。

## 使用例

[コンパイルして動かすソース](../../examples/fps/sharp_p_subset_sum.cpp)。

```cpp
#include "fps/sharp_p_subset_sum.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::sharp_p_subset_sum({0, 1, 2, 2}, 5)); }
```

出力:

```text
2 2 4 4 2 2
```

## 使用する問題・検証範囲

[Sharp P Subset Sum](https://judge.yosupo.jp/problem/sharp_p_subset_sum)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#sharp_p_subset_sum)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
