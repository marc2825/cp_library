---
documentation_of: //convolution/ntt_avx2.hpp
---

# AVX2 NTT（Q-23）

AVX2命令で8個ずつ計算するNTTです。AVX2を使えない環境では通常の計算に切り替えます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/ntt_avx2.hpp) / [操作できる図解](../../visualizations/convolution/index.html#ntt_avx2)

## API・使用条件

`ntt_avx2<Mod,Root>(a,inverse=false,force_scalar=false)`、`ntt_avx2_available()`。

自然順・長さ・根は既存NTTと同じ。x86 GCC/Clang、AVX2対応CPU、Mod<2^30でSIMD。それ以外はscalarへ自動切替。global -mavx2不要。

C++17・`namespace cp`。既定は`Mod=998244353, Root=3`。非2冪はinvalid_argument、容量超過はlength_errorで、どちらも配列を変えずに投げます。結果は`ntt<Mod,Root>`と一致します。

## 原理・計算量

target属性とCPU検出で命令対応を確認。force_scalarは比較検証や環境選択用。

O(N log N)時間・O(N)領域。8 laneのMontgomery積・加減算。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/ntt_avx2.cpp)。

```cpp
#include "convolution/ntt_avx2.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() {
    std::vector<int> a{1, 2, 3, 4};
    cp::ntt_avx2<17, 3>(a);
    print(a);
}
```

出力:

```text
10 6 15 7
```

## 使用する問題・検証範囲

既存NTTを用いる畳み込みの高速化。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#ntt_avx2)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
