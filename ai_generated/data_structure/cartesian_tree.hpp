#pragma once
// 旧パスの互換入口。実装と説明は static_query/cartesian_tree.hpp（namespace cp）。
// 以前と同じくグローバル名前空間の名前でも使えるようにする。
#include "../static_query/cartesian_tree.hpp"
using cp::CartesianTree;
using cp::CartesianTreeTieBreak;
using cp::MaxCartesianTree;
using cp::MinCartesianTree;
