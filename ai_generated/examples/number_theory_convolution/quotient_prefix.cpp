#include <cstdint>
#include <iostream>
#include "number_theory_convolution/quotient_prefix.hpp"
int main() {
    // f(i)=i の累積和 F(x)=x(x+1)/2 を、x=⌊10/j⌋ の形の 5 点だけで持つ
    cp::QuotientPrefix<long long> table(10, [](std::uint64_t x) { return static_cast<long long>(x * (x + 1) / 2); });
    for (auto q : table.quotients()) std::cout << q << ':' << table.sum(q) << ' ';
    std::cout << '\n';
    std::cout << table.total() << ' ' << table.root() << '\n';
    table.set(3, 100); // F(3) を書き換える
    std::cout << table.sum(3) << ' ' << table.sum(0) << '\n';
}
