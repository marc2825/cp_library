---
title: 有限体の根の列挙（Q-28）
documentation_of: //fps/polynomial_roots.hpp
---

# 有限体の根の列挙（Q-28）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_roots.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_roots)

## API・使用条件

`polynomial_roots<Mod>(f,seed=0)` → 昇順の相異なる根。

ゼロ多項式はdomain_error、非零定数は空。重複度は返さない。Modの全要素を走査しない。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。

例外は零多項式の`domain_error`だけです。

## 原理・計算量

Frobeniusの固定点だけをGCDで抽出し、その一次因子のみを分割。非線形既約因子の全分解を避ける。

gcd(f,x^p−x)の構築はO(D² log p)程度、一次因子分割はLas Vegasで試行回数に依存。領域O(D²)以下。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_roots.cpp)。

```cpp
#include "fps/polynomial_roots.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::polynomial_roots<17>({15, 5, 13, 1})); }
```

出力:

```text
1 2
```

## 使用する問題・検証範囲

[Polynomial Root Finding](https://judge.yosupo.jp/problem/polynomial_root_finding)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_roots)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
