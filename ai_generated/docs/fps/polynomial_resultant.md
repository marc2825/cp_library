---
title: 終結式・判別式（Q-02）
documentation_of: //fps/polynomial_resultant.hpp
---

# 終結式・判別式（Q-02）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_resultant.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_resultant)

## API・使用条件

`polynomial_resultant<Mod>(a,b)`、`polynomial_discriminant<Mod>(f)` → int。

素数Mod。ゼロ入力の終結式は0、非零定数同士は1。判別式はゼロ多項式0、非零定数・一次1。判別式はf′の次数を形式的にd−1とみた(−1)^(d(d−1)/2)·Res(f,f′)/lc(f)で、標数pがdを割りf′の次数が落ちる場合も、根の差積lc(f)^(2d−2)∏(α_i−α_j)²と一致します（標数2も同じ）。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。

例外は投げません。

## 原理・計算量

剰余への置換時に先頭係数の冪と交換符号を掛ける。判別式は(-1)^(d(d-1)/2) Res(f,f')/lc(f)。

通常の多項式除算によるEuclid法、O(D²)時間・O(D)領域。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_resultant.cpp)。

```cpp
#include "fps/polynomial_resultant.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    std::cout << cp::polynomial_resultant({2, -3, 1}, {-3, 1}) << "\n";
    std::cout << cp::polynomial_discriminant({2, -3, 1}) << "\n";
}
```

出力:

```text
2
1
```

## 使用する問題・検証範囲

共通根、重根の検出。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_resultant)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
