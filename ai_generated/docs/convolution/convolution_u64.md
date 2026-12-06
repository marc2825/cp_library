---
documentation_of: //convolution/convolution_u64.hpp
---

# mod 2^64 畳み込み（Q-04）

係数をuint64_tとして、2^64を法とする畳み込みを正確に求めます。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/convolution_u64.hpp) / [操作できる図解](../../visualizations/convolution/index.html#convolution_u64)

## API・使用条件

`convolution_u64(const vector<uint64_t>& a, const vector<uint64_t>& b) -> vector<uint64_t>`。

空入力は空。結果長≤2^24。負整数の入力APIではなくuint64のwraparound環。

C++17・`namespace cp`。係数は昇冪で2^64を法として折り返し、末尾の0も残して|a|+|b|−1個を返します。短い側が32項以下なら直接積です。結果長が2^24を超えるとlength_error。

## 原理・計算量

16bitの4分割。次数和が4未満のlimb対だけを集約し、2素数CRTで整数復元後に64bitへ折り返す。容量内では各対角和がCRTの積未満。

O(N log N)時間・O(N)領域。Nは結果長を覆う2冪。4 limb・2素数の変換を共有。

2素数 `469762049`・`754974721` の積は、最大長での各桁対角和の上界 `4 × 2^23 × 65535^2` より大きいため、CRTで整数値を一意に復元できます。この条件と両NTTの容量をコンパイル時にも検査します。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/convolution_u64.cpp)。

```cpp
#include "convolution/convolution_u64.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::convolution_u64({UINT64_MAX, 2}, {2, 3})); }
```

出力:

```text
18446744073709551614 1 6
```

## 使用する問題・検証範囲

[Convolution (Mod 2^64)](https://judge.yosupo.jp/problem/convolution_mod_2_64)。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#convolution_u64)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
