# 一次資料・設計判断

2026-10-20確認、2026-12-06に台帳の11レコードに合わせて更新。[一覧](README.md)。出典の固定版・ローカルハッシュは [JSON台帳](../../verification/provenance.json) に保存します。

- [GCC libstdc++ Debug Mode: Using](https://gcc.gnu.org/onlinedocs/libstdc++/manual/debug_mode_using.html)：`_GLIBCXX_DEBUG`、翻訳単位間の標準コンテナABI、一部コンテナの検査範囲。
- [ACLの取り込み版LICENSE](https://github.com/atcoder/ac-library/blob/864245a00b00dd008d1abfdc239618fdb7d139da/LICENSE)：既存記録の固定commitとCC0原文。同梱原文は [ACL-LICENSE.txt](../range_query/ACL-LICENSE.txt)。
- [KACTL ManhattanMSTの今回確認版](https://github.com/kth-competitive-programming/kactl/blob/b3548e973f8772010c1ef84e6d427c749733fd2c/content/geometry/ManhattanMST.h)：chilli / Takanori MAEHARA、ファイル単位のCC0表記。同じ版の[EdgeColoring.h](https://github.com/kth-competitive-programming/kactl/blob/b3548e973f8772010c1ef84e6d427c749733fd2c/content/graph/EdgeColoring.h)（Vizingの辺彩色）も同じCC0表記です。
- [Luzhiledの今回確認版LICENSE](https://github.com/ei1333/library/blob/088b4c8b49f85194099305d998e7113dc3d5dd2e/LICENSE)：Unlicense。三重辺連結成分と[lazy-top-tree.hpp](https://github.com/ei1333/library/blob/088b4c8b49f85194099305d998e7113dc3d5dd2e/structure/dynamic-tree/lazy-top-tree.hpp)（Top Tree）に適用します。[同梱コピー](../../verification/licenses/Unlicense.txt)。
- [noshi91/Libraryの今回確認版README](https://github.com/noshi91/Library/blob/991c68f07261b88f1fb90abe1d588844d710ec38/README.md)：CC0表記。取り込み時のcommitは残っていません。
- [iwiwi/radix-heapの取り込み版](https://github.com/iwiwi/radix-heap/blob/f54eba0a19782c67a9779c28263a7ce680995eda/README.md#licence)：`radix_heap.h` の取り込みcommitとMIT表記。[同梱コピー](../../verification/licenses/iwiwi-radix-heap-MIT.txt)。
- [hitonanode/cplib-cppのLICENSE](https://raw.githubusercontent.com/hitonanode/cplib-cpp/master/LICENSE)：Permutation TreeのMIT表記。取り込み版のcommitは残っていません。[同梱コピー](../../verification/licenses/hitonanode-MIT.txt)。
- [tko919/libraryの取り込み版LICENSE](https://github.com/tko919/library/blob/3925f75892c0705fb22d6e3f892ae1b5b4fac32d/LICENSE)：静的区間LIS（`DataStructure/rangelis.hpp`）のCC0表記。[同梱コピー](../../verification/licenses/tko919-CC0.txt)。
- [Boost Software License 1.0](https://www.boost.org/LICENSE_1_0.txt)：多倍長整数のBoost.Multiprecisionは外部ヘッダ依存で、ソースは同梱しません。重み付き一般マッチングは[Boost.Graphのmaximum_weighted_matching.hpp](https://github.com/boostorg/graph/blob/54a94911e68dccf5812b32d018566566700499f3/include/boost/graph/maximum_weighted_matching.hpp)の移植で、[同梱コピー](../../verification/licenses/Boost-1.0.txt)を置いています。

上流リポジトリのcommitと元コードのSHA-256は公式GitHub API / rawファイルから読み取り取得しました。元の取り込み版が不明なもの（KACTL ManhattanMST・Luzhiledの三重辺連結成分・noshi91・hitonanode）は `imported_revision` をnullとし、理由を `revision_note` に残しています。
