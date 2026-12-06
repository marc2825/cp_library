---
documentation_of: //convolution/ntt64.hpp
---

# Goldilocks 64bit NTT（Q-22）

素数2^64−2^32+1（Goldilocks素数）を法とする64ビットのNTTと畳み込みです。

[カテゴリ](README.md) / [Q全31項目](../polynomial_extensions/README.md) / [実装](../../convolution/ntt64.hpp) / [操作できる図解](../../visualizations/convolution/index.html#ntt64)

## API・使用条件

`ntt64(vector<uint64_t>& a, bool inverse=false)`、`convolution_ntt64(vector<uint64_t> a, vector<uint64_t> b) -> vector<uint64_t>`、定数`ntt64_modulus`。

固定素数p=2^64−2^32+1、原始根7、長さ2冪≤2^32（実メモリ上限も適用）。GCC/Clangの128bit拡張。入力はpで正規化。

C++17・`namespace cp`。非2冪はinvalid_argument、2^32を超える長さはlength_error。convolution_ntt64は空を含めば空、それ以外は|a|+|b|−1個（末尾の0も残す）を返します。`unsigned __int128`を使うためGCC/Clangが必要です。

## 原理・計算量

Goldilocks素数専用reducerと段ごとの単位根cache。任意の64bit法には対応しない。

O(N log N)時間・O(N)領域。乗算の剰余は整数除算を使わず、2^64≡2^32−1で還元。

## 使用例

[コンパイルして動かすソース](../../examples/convolution/ntt64.cpp)。

```cpp
#include "convolution/ntt64.hpp"
#include <iostream>

template <class T> void print(const std::vector<T> &a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        std::cout << (i ? " " : "") << a[i];
    std::cout << '\n';
}
int main() { print(cp::convolution_ntt64({cp::ntt64_modulus - 1, 2}, {2, 3})); }
```

出力:

```text
18446744069414584319 1 6
```

## 使用する問題・検証範囲

64bit素数上の多項式積。高性能は専用還元の設計を指し、全環境での速度優位を保証しない。

[Qの比較検証](../polynomial_extensions/README.md#検証)で、通常のDebug/Release、libstdc++ debug mode、ASan/UBSanの対象にしています。使用例の出力・単独/重複include・全カテゴリ混在・複数翻訳単位・図解モデルの参照値を同じrunnerで確認します。数学的な比較対象と境界条件は検証索引に記載しています。オンライン提出ACは未確認です。

`python3 verify/run_convolution.py`でも、[素朴な別実装との乱択比較](../../verify/convolution/random_test.cpp)を debug/release・ASan/UBSan で実行します。

[一次資料と設計判断](../polynomial_extensions/references.md)。[図解](../../visualizations/convolution/index.html#ntt64)は C++ と同じ値・同じ例外の条件で動きます。図で省略していることは、図解の「図で省略していること」に書いています。
