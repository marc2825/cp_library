#pragma once
#include <utility>
#include <vector>
#include "detail/finite_field_polynomial.hpp"
namespace cp {
// Zero input -> 0; two nonzero constants -> 1.
template <int Mod = 998244353> int polynomial_resultant(std::vector<int> a, std::vector<int> b) {
    using A = finite_polynomial_detail::Algebra<Mod>;
    using F = typename A::F;
    a = A::trim(std::move(a));
    b = A::trim(std::move(b));
    int result = 1;
    if (a.empty() || b.empty())
        return 0;
    while (b.size() > 1) {
        auto n = a.size() - 1, m = b.size() - 1;
        if (n < m) {
            if ((n & 1) && (m & 1))
                result = F::sub(0, result);
            std::swap(a, b);
            continue;
        }
        auto r = A::mod(a, b);
        if (r.empty())
            return 0;
        result = F::mul(result, F::power(b.back(), n - (r.size() - 1)));
        if ((n & 1) && (m & 1))
            result = F::sub(0, result);
        a = std::move(b);
        b = std::move(r);
    }
    return F::mul(result, F::power(b[0], a.size() - 1));
}
// Zero -> 0, nonzero constant/linear -> 1. (-1)^(n(n-1)/2)/lc * Res(a, a') with a' of formal degree n-1,
// so it equals lc^(2n-2) * prod (r_i - r_j)^2 in every characteristic, including p | n.
template <int Mod = 998244353> int polynomial_discriminant(const std::vector<int> &polynomial) {
    using A = finite_polynomial_detail::Algebra<Mod>;
    using F = typename A::F;
    auto a = A::trim(polynomial);
    if (a.empty())
        return 0;
    if (a.size() <= 2)
        return 1;
    auto n = a.size() - 1;
    auto derivative = A::trim(polynomial_derivative<Mod>(a));
    if (derivative.empty())
        return 0;
    // When p | n the derivative loses degree; Res with the formal degree n-1 has lc^(n-1-deg a') more.
    int r = F::mul(polynomial_resultant<Mod>(a, derivative), F::power(a.back(), n - derivative.size()));
    r = F::mul(r, F::inv(a.back()));
    return (n % 4 == 2 || n % 4 == 3) ? F::sub(0, r) : r;
}
} // namespace cp
