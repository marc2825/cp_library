---
title: 多項式拡張GCD・剰余逆元（Q-01）
documentation_of: //fps/polynomial_extended_gcd.hpp
---

# 多項式拡張GCD・剰余逆元（Q-01）

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../fps/polynomial_extended_gcd.hpp) / [操作できる図解](../../visualizations/fps/index.html#polynomial_extended_gcd)

## API・使用条件

`polynomial_extended_gcd<Mod>(a,b)` → {gcd,first,second}、`polynomial_mod_inverse<Mod>(a,m)` → `optional<vector<int>>`。

Modは2〜2×10^9の素数。gcdはmonic、(0,0)は3つとも空。剰余法mが零・定数なら`invalid_argument`。互いに素でなければnullopt。小標数でも可。

C++17、namespace `cp`。テンプレート引数は `Mod`（既定998244353、2〜2×10^9の素数）だけです。NTTを使わないのでfps_max_sizeの上限はなく、小さい標数でも動きます。係数は[0,Mod)に直し、結果の末尾の0を除きます（零多項式は空）。

例外は polynomial_mod_inverse の法の次数が0以下のときの `invalid_argument` だけです。

## 原理・計算量

a*u+b*v=gcdを保ちながらEuclid法を進める。定数倍を最後に正規化する。

次数上限Dに対して基本除算O(D²)、拡張Euclidの保守的上限O(D³)、領域O(D)。33項以上の積は任意modの畳み込みを使います。

## 使用例

[コンパイルして動かすソース](../../examples/fps/polynomial_extended_gcd.cpp)。

```cpp
#include "fps/polynomial_extended_gcd.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    auto r = cp::polynomial_extended_gcd({2, -3, 1}, {-1, 1});
    print(r.gcd);
    print(*cp::polynomial_mod_inverse({0, 1}, {1, 0, 1}));
}
```

出力:

```text
998244352 1
0 998244352
```

## 使用する問題・検証範囲

多項式合同式、剰余環の除算。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。`python3 verify/run_fps.py`でも、[素朴な別実装との乱択比較](../../verify/fps/random_test.cpp)（法17・97・998244353と容量の境目、例外の種類）を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/fps/index.html#polynomial_extended_gcd)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
