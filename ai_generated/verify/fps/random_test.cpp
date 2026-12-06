// fps/ の拡張ヘッダ（3.17 の基本 11 件以外の 21 件）を、素朴な別実装と乱択で比べる。
// NTT を使う関数は法 17・97・998244353（fps_max_size は 8・16・2^22）で、容量の境目と例外の種類も確かめる。
// 体の演算だけの関数は法 2・3・5・7 でも比べ、標数が次数以下になる場合（微分で次数が落ちる、逆元が足りない）を含める。
// verify/run_fps.py が debug/release（と --sanitize）で実行する。
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include "fps/all.hpp"

namespace {
using ll = long long;
using u64 = std::uint64_t;
using V = std::vector<int>;
std::mt19937_64 rng(317);
std::size_t checks = 0;

void check(bool ok, const std::string& what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAILED: " << what << "\n";
        std::exit(1);
    }
}
template <class E, class F> void expect_throw(F&& f, const std::string& what) {
    try {
        f();
    } catch (const E&) {
        ++checks;
        return;
    } catch (const std::exception& e) {
        check(false, what + " threw another exception: " + e.what());
    }
    check(false, what + " did not throw");
}
// 例外の種類を文字で返す（"" は例外なし）。期待する種類と比べるときに使う。
template <class F> std::string thrown(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return "invalid_argument";
    } catch (const std::domain_error&) {
        return "domain_error";
    } catch (const std::length_error&) {
        return "length_error";
    } catch (const std::exception& e) {
        return std::string("other: ") + e.what();
    }
    return "";
}
ll uniform(ll lo, ll hi) { return std::uniform_int_distribution<ll>(lo, hi)(rng); }
std::size_t size_up_to(std::size_t n) { return std::size_t(uniform(0, ll(n))); }
int any_int() {
    static const int edge[] = {INT_MIN, INT_MAX, -1, 0, 1, 998244353, -998244353};
    return uniform(0, 4) ? int(uniform(INT_MIN, INT_MAX)) : edge[uniform(0, 6)];
}
ll any_ll() {
    static const ll edge[] = {LLONG_MIN, LLONG_MAX, -1, 0, 1, 998244353, -998244353};
    return uniform(0, 3) ? uniform(LLONG_MIN, LLONG_MAX) : edge[uniform(0, 6)];
}
u64 any_exponent() {
    static const u64 edge[] = {0, 1, 2, 3, 5, 16, 17, 96, 97, 998244352, 998244353, ~u64(0)};
    return uniform(0, 2) ? edge[uniform(0, 11)] : u64(rng());
}
V ints(std::size_t n) {
    V a(n);
    for (auto& x : a) x = any_int();
    return a;
}

// ---- 素朴な F_p の多項式・形式的冪級数 ----------------------------------------------------------------
template <int P> struct Naive {
    static int norm(ll x) { x %= P; return int(x < 0 ? x + P : x); }
    static int mul(int a, int b) { return int(ll(a) * b % P); }
    static int power(int a, u64 e) {
        int r = 1 % P;
        for (a = norm(a); e; e >>= 1, a = mul(a, a))
            if (e & 1) r = mul(r, a);
        return r;
    }
    static int inv(int a) { return power(a, P - 2); }
    static int element() { return int(uniform(0, P - 1)); }
    static int nonzero() { return int(uniform(1, P - 1)); }
    static V prefix(const V& a, std::size_t n) {
        V b(n);
        for (std::size_t i = 0; i < std::min(n, a.size()); ++i) b[i] = norm(a[i]);
        return b;
    }
    static V trim(V a) {
        for (auto& x : a) x = norm(x);
        while (!a.empty() && !a.back()) a.pop_back();
        return a;
    }
    static V elements(std::size_t n) {
        V a(n);
        for (auto& x : a) x = element();
        return a;
    }
    static V add(const V& a, const V& b) {
        V c(std::max(a.size(), b.size()));
        for (std::size_t i = 0; i < c.size(); ++i) c[i] = norm(ll(i < a.size() ? norm(a[i]) : 0) + (i < b.size() ? norm(b[i]) : 0));
        return c;
    }
    static V scale(const V& a, int c) {
        V b(a.size());
        for (std::size_t i = 0; i < a.size(); ++i) b[i] = mul(norm(a[i]), norm(c));
        return b;
    }
    static V sub(const V& a, const V& b) { return add(a, scale(b, P - 1)); }
    static V multiply(const V& a, const V& b) {
        if (a.empty() || b.empty()) return {};
        V c(a.size() + b.size() - 1);
        for (std::size_t i = 0; i < a.size(); ++i)
            for (std::size_t j = 0; j < b.size(); ++j) c[i + j] = norm(c[i + j] + ll(norm(a[i])) * norm(b[j]));
        return c;
    }
    static V multiply(const V& a, const V& b, std::size_t n) { return prefix(multiply(prefix(a, std::min(n, a.size())), prefix(b, std::min(n, b.size()))), n); }
    static int evaluate(const V& a, int x) {
        int r = 0;
        for (std::size_t i = a.size(); i-- > 0;) r = norm(ll(mul(r, norm(x))) + norm(a[i]));
        return r;
    }
    static V derivative(const V& a) {
        V d(a.empty() ? 0 : a.size() - 1);
        for (std::size_t i = 1; i < a.size(); ++i) d[i - 1] = mul(norm(ll(i)), norm(a[i]));
        return d;
    }
    static std::pair<V, V> divmod(V a, V b) {
        a = trim(a), b = trim(b);
        if (a.size() < b.size()) return {{}, a};
        V q(a.size() - b.size() + 1);
        const int c = inv(b.back());
        for (std::size_t i = q.size(); i-- > 0;) {
            q[i] = mul(a[i + b.size() - 1], c);
            for (std::size_t j = 0; j < b.size(); ++j) a[i + j] = norm(a[i + j] - ll(mul(q[i], b[j])));
        }
        return {trim(q), trim(a)};
    }
    static V mod(const V& a, const V& b) { return divmod(a, b).second; }
    static V monic(V a) {
        a = trim(a);
        return a.empty() ? a : scale(a, inv(a.back()));
    }
    static V gcd(V a, V b) {
        a = trim(a), b = trim(b);
        while (!b.empty()) {
            auto r = mod(a, b);
            a = b, b = r;
        }
        return monic(a);
    }
    static V power_mod(V a, u64 e, const V& m) {
        V r = mod({1}, m);
        for (a = mod(a, m); e; e >>= 1, a = mod(multiply(a, a), m))
            if (e & 1) r = mod(multiply(r, a), m);
        return r;
    }
    // 形式的冪級数（mod x^n）
    static V series_inv(const V& a, std::size_t n) {
        V b(n);
        if (!n) return b;
        const int c = inv(norm(a[0]));
        for (std::size_t i = 0; i < n; ++i) {
            ll s = i ? 0 : 1;
            for (std::size_t j = 1; j <= i && j < a.size(); ++j) s -= ll(norm(a[j])) * b[i - j] % P;
            b[i] = mul(norm(s), c);
        }
        return b;
    }
    static V series_exp(const V& a, std::size_t n) {  // a[0] = 0, n - 1 < P
        V b(n);
        if (!n) return b;
        b[0] = 1;
        for (std::size_t i = 1; i < n; ++i) {
            ll s = 0;
            for (std::size_t j = 1; j <= i && j < a.size(); ++j) s += ll(mul(norm(ll(j)), norm(a[j]))) * b[i - j] % P;
            b[i] = mul(norm(s), inv(norm(ll(i))));
        }
        return b;
    }
    static V series_log(const V& a, std::size_t n) {  // a[0] = 1, n - 1 < P
        if (!n) return {};
        auto q = multiply(derivative(prefix(a, n)), series_inv(a, n), n - 1);
        V b(n);
        for (std::size_t i = 1; i < n; ++i) b[i] = mul(q[i - 1], inv(norm(ll(i))));
        return b;
    }
    static V series_pow(V a, u64 e, std::size_t n) {
        V r = prefix({1}, n);
        for (a = prefix(a, n); e; e >>= 1, a = multiply(a, a, n))
            if (e & 1) r = multiply(r, a, n);
        return r;
    }
    static V compose(const V& f, const V& g, std::size_t n) {  // f(g(x)) mod x^n（Horner）
        V r(n);
        for (std::size_t i = f.size(); i-- > 0;) {
            r = multiply(r, g, n);
            if (n) r[0] = norm(ll(r[0]) + norm(f[i]));
        }
        return r;
    }
    static V from_roots(const V& roots, int lead) {
        V f{norm(lead)};
        for (int r : roots) f = multiply(f, {norm(-ll(r)), 1});
        return trim(f);
    }
    static int det(std::vector<V> m) {
        const auto n = m.size();
        int d = 1 % P;
        for (std::size_t c = 0; c < n; ++c) {
            std::size_t p = c;
            while (p < n && !m[p][c]) ++p;
            if (p == n) return 0;
            if (p != c) std::swap(m[p], m[c]), d = norm(-ll(d));
            d = mul(d, m[c][c]);
            const int ic = inv(m[c][c]);
            for (std::size_t r = c + 1; r < n; ++r) {
                const int f = mul(m[r][c], ic);
                for (std::size_t k = c; k < n; ++k) m[r][k] = norm(m[r][k] - ll(mul(f, m[c][k])));
            }
        }
        return d;
    }
    // Sylvester 行列の行列式。a・b の次数は da・db とみなす（足りない上の係数は 0）
    static int sylvester(const V& a, const V& b, std::size_t da, std::size_t db) {
        const auto n = da + db;
        std::vector<V> m(n, V(n));
        for (std::size_t i = 0; i < db; ++i)
            for (std::size_t k = 0; k <= da; ++k) m[i][i + k] = k <= da && da - k < a.size() ? norm(a[da - k]) : 0;
        for (std::size_t i = 0; i < da; ++i)
            for (std::size_t k = 0; k <= db; ++k) m[db + i][i + k] = db - k < b.size() ? norm(b[db - k]) : 0;
        return det(m);
    }
    static int resultant(const V& a0, const V& b0) {  // 実際の次数で。0 なら 0
        const auto a = trim(a0), b = trim(b0);
        if (a.empty() || b.empty()) return 0;
        return sylvester(a, b, a.size() - 1, b.size() - 1);
    }
    // f が既約か（Rabin の判定）：x^(p^d) ≡ x (mod f) で、d の素因数 q ごとに gcd(x^(p^(d/q)) − x, f) = 1
    static bool irreducible(const V& f) {
        const auto d = trim(f).size() - 1;
        if (d < 1) return false;
        std::vector<V> frob{{0, 1}};
        for (std::size_t i = 1; i <= d; ++i) frob.push_back(power_mod(frob.back(), P, f));
        if (trim(sub(frob[d], mod({0, 1}, f))) != V{} ) return false;
        for (std::size_t q = 2; q <= d; ++q) {
            if (d % q) continue;
            bool prime = true;
            for (std::size_t r = 2; r * r <= q; ++r) prime &= q % r != 0;
            if (prime && gcd(sub(frob[d / q], {0, 1}), f).size() > 1) return false;
        }
        return true;
    }
};

std::string at(const char* what, int p) { return std::string(what) + " (mod " + std::to_string(p) + ")"; }

// ---- NTT を使う関数（法 17・97・998244353）------------------------------------------------------------
template <int P, int R> struct NttTests {
    using N = Naive<P>;
    static constexpr std::size_t cap = cp::ntt_max_size<P, R>(), fmax = cp::fps_max_size<P, R>();
    static constexpr bool small = P < 1000;
    static std::size_t up_to(std::size_t n) { return size_up_to(std::min(n, fmax)); }

    static void composition() {
        for (int t = 0; t < 200; ++t) {
            const auto n = up_to(24);
            const auto f = ints(size_up_to(20)), g = ints(size_up_to(20));
            check(cp::fps_compose<P, R>(f, g, n) == N::compose(f, g, n), at("fps_compose", P));
        }
        expect_throw<std::length_error>([] { cp::fps_compose<P, R>({1}, {0, 1}, fmax + 1); }, at("fps_compose n > fps_max_size", P));
        // 逆関数：f(g) = g(f) = x
        for (int t = 0; t < 150; ++t) {
            const auto n = up_to(20);
            auto f = ints(2 + size_up_to(12));
            f[0] = t % 3 ? 0 : (t % 2 ? P : -P);
            f[1] = N::nonzero() + (t % 5 ? 0 : P);
            const auto g = cp::fps_compositional_inverse<P, R>(f, n);
            const auto x = N::prefix({0, 1}, n);
            check(g.size() == n && N::compose(f, g, n) == x && N::compose(g, f, n) == x, at("fps_compositional_inverse", P));
        }
        expect_throw<std::domain_error>([] { cp::fps_compositional_inverse<P, R>({0, 0, 1}, 3); }, at("reversion f[1] = 0", P));
        expect_throw<std::domain_error>([] { cp::fps_compositional_inverse<P, R>({1, 1}, 2); }, at("reversion f[0] != 0", P));
        expect_throw<std::domain_error>([] { cp::fps_compositional_inverse<P, R>({0}, 1); }, at("reversion |f| < 2", P));
        check(cp::fps_compositional_inverse<P, R>({1}, 0).empty(), at("reversion n = 0 ignores f", P));
        expect_throw<std::length_error>([] { cp::fps_compositional_inverse<P, R>({1}, fmax + 1); }, at("reversion precision before f", P));
    }

    // power_projection・fps_compose_fast の 2 変数の積が NTT の容量に収まるか（Engine の段の形をたどる）
    static bool projection_fits(std::size_t n, std::size_t count) {
        if (!n || !count) return true;
        if (std::max(n, count) > fmax) return false;
        std::size_t x = n, y = std::min<std::size_t>(2, count), target = n - 1;
        while (target) {
            const auto stride = 2 * x - 1, length = (y - 1) * stride + x;
            if (2 * length - 1 > cap) return false;
            y = std::min(count, 2 * y - 1);
            target /= 2;
            x = target + 1;
        }
        return true;
    }
    static void projection() {
        for (int t = 0; t < 250; ++t) {
            const auto n = size_up_to(small ? 9 : 40), count = size_up_to(small ? 9 : 40);
            const auto w = ints(n), g = ints(size_up_to(n + 3));
            V want(count), power = N::prefix({1}, n);
            for (std::size_t k = 0; k < count; ++k) {
                ll s = 0;
                for (std::size_t i = 0; i < n; ++i) s += ll(N::norm(w[i])) * power[i] % P;
                want[k] = N::norm(s);
                power = N::multiply(power, g, n);
            }
            const auto kind = thrown([&] { check(cp::power_projection<P, R>(w, g, count) == want, at("power_projection", P)); });
            check(kind == (projection_fits(n, count) ? "" : "length_error"), at("power_projection capacity", P) + " n=" + std::to_string(n) + " count=" + std::to_string(count) + " " + kind);
        }
        for (int t = 0; t < 250; ++t) {
            const auto n = size_up_to(small ? 9 : 40);
            const auto f = ints(size_up_to(small ? 9 : 40));
            auto g = ints(size_up_to(n + 3));
            if (!g.empty() && t % 6) g[0] = t % 2 ? 0 : P;
            const bool inner_zero = g.empty() || !N::norm(g[0]);
            const auto kind = thrown([&] { check(cp::fps_compose_fast<P, R>(f, g, n) == N::compose(f, g, n), at("fps_compose_fast", P)); });
            const char* want = !inner_zero ? "domain_error" : projection_fits(n, std::min(n, f.size())) ? "" : "length_error";
            check(kind == want, at("fps_compose_fast exception", P) + " n=" + std::to_string(n) + " " + kind);
        }
        if (small) {
            // 2 変数の積は幅 2x − 1 で詰めるので、法 17・97 では fps_max_size より短くても length_error になる
            expect_throw<std::length_error>([] { cp::power_projection<P, R>(V(6, 1), {0, 1}, 4); }, at("power_projection packed product", P));
            expect_throw<std::length_error>([] { cp::fps_compose_fast<P, R>(V(6, 1), {0, 1}, 6); }, at("fps_compose_fast packed product", P));
        }
    }

    static void online() {
        for (int t = 0; t < 250; ++t) {
            const auto terms = up_to(40), m = size_up_to(terms + 2);
            const bool exponential = t % 2;
            auto a = ints(m);
            if (m) a[0] = exponential ? (t % 7 ? 0 : 1) : (t % 7 ? N::nonzero() : 0);
            cp::OnlineFPSInverse<P, R> inverse(terms);
            cp::OnlineFPSExp<P, R> exp(terms);
            for (std::size_t i = 0; i < m; ++i) {
                const auto append = [&] { return exponential ? exp.append(a[i]) : inverse.append(a[i]); };
                if (i == terms) {
                    expect_throw<std::length_error>(append, at("online append beyond capacity", P));
                    break;
                }
                if (!i && (exponential ? N::norm(a[0]) != 0 : N::norm(a[0]) == 0)) {
                    expect_throw<std::domain_error>(append, at("online constant", P));
                    break;
                }
                const auto known = N::prefix(a, i + 1);
                const int want = (exponential ? N::series_exp(known, i + 1) : N::series_inv(known, i + 1))[i];
                check(append() == want, at(exponential ? "OnlineFPSExp" : "OnlineFPSInverse", P));
            }
        }
        expect_throw<std::length_error>([] { cp::OnlineFPSInverse<P, R> x(fmax + 1); }, at("OnlineFPSInverse capacity", P));
        expect_throw<std::length_error>([] { cp::OnlineFPSExp<P, R> x(fmax + 1); }, at("OnlineFPSExp capacity", P));
    }

    static void subset_sum() {
        for (int t = 0; t < 150; ++t) {
            const auto limit = size_up_to(std::min<std::size_t>({fmax - 1, std::size_t(P) - 1, 40}));
            std::vector<std::size_t> weights(size_up_to(12));
            for (auto& w : weights) w = size_up_to(limit + 3);
            V dp(limit + 1);
            dp[0] = 1;
            for (auto w : weights)
                for (std::size_t s = limit + 1; s-- > w;) dp[s] = N::norm(ll(dp[s]) + dp[s - w]);
            check(cp::sharp_p_subset_sum<P, R>(weights, limit) == dp, at("sharp_p_subset_sum", P));
        }
        if (small) check(cp::sharp_p_subset_sum<P, R>({1, 1}, fmax - 1).size() == fmax, at("subset sum at fps_max_size - 1", P));
        expect_throw<std::length_error>([] { cp::sharp_p_subset_sum<P, R>({1}, fmax); }, at("subset sum limit = fps_max_size", P));
    }

    static void ode() {
        for (int t = 0; t < 120; ++t) {
            const auto n = up_to(30);
            const auto a = ints(size_up_to(n + 2)), b = ints(size_up_to(n + 2));
            const int initial = any_int();
            const auto y = cp::fps_solve_linear_ode<P, R>(a, b, initial, n);
            check(y.size() == n, at("fps_solve_linear_ode size", P));
            if (n) {
                const auto rhs = N::add(N::multiply(a, y, n - 1), N::prefix(b, n - 1));
                check(y[0] == N::norm(initial) && N::derivative(y) == rhs, at("fps_solve_linear_ode", P));
            }
            std::vector<V> c(size_up_to(4));
            for (auto& p : c) p = ints(size_up_to(6));
            const auto z = cp::fps_solve_polynomial_ode<P, R>(c, initial, n);
            check(z.size() == n, at("fps_solve_polynomial_ode size", P));
            if (n) {
                V value(n - 1), power = N::prefix({1}, n - 1);
                for (const auto& p : c) {
                    value = N::add(value, N::multiply(p, power, n - 1));
                    power = N::multiply(power, z, n - 1);
                }
                check(z[0] == N::norm(initial) && N::derivative(z) == value, at("fps_solve_polynomial_ode", P));
            }
        }
        expect_throw<std::length_error>([] { cp::fps_solve_linear_ode<P, R>({1}, {1}, 0, fmax + 1); }, at("linear ode capacity", P));
        expect_throw<std::length_error>([] { cp::fps_solve_polynomial_ode<P, R>({{1}}, 0, fmax + 1); }, at("polynomial ode capacity", P));
    }

    static void multivariate() {
        for (int t = 0; t < 120; ++t) {
            std::vector<std::size_t> shape(size_up_to(3));
            std::size_t volume = 1, total = 0, full = 1;
            for (auto& s : shape) s = 1 + size_up_to(small ? 3 : 4), volume *= s, total += s - 1, full *= 2 * s - 1;
            const bool fits = full <= cap;
            cp::MultivariateFPS<P, R> ring(shape);
            check(ring.size() == volume, at("MultivariateFPS size", P));
            // 添字の和が各軸の長さを超える項を捨てる積
            const auto product = [&](const V& a, const V& b) {
                V c(volume);
                for (std::size_t i = 0; i < volume; ++i)
                    for (std::size_t j = 0; j < volume; ++j) {
                        std::size_t x = i, y = j, target = 0, stride = 1;
                        bool inside = true;
                        for (std::size_t d = shape.size(); d-- > 0; x /= shape[d], y /= shape[d]) {
                            const auto v = x % shape[d] + y % shape[d];
                            inside &= v < shape[d];
                            target += v * stride, stride *= shape[d];
                        }
                        if (inside) c[target] = N::norm(c[target] + ll(N::norm(a[i])) * N::norm(b[j]));
                    }
                return c;
            };
            V one(volume);
            one[0] = 1;
            auto a = ints(volume), b = ints(volume);
            const auto run = [&](auto f) { return thrown(f); };
            check(run([&] { check(ring.multiply(a, b) == product(a, b), at("multivariate multiply", P)); }) == (fits ? "" : "length_error"), at("multivariate multiply capacity", P));
            const u64 e = any_exponent() % 70;
            V want = one, base = a;
            for (u64 k = e; k; k >>= 1, base = product(base, base))
                if (k & 1) want = product(want, base);
            check(run([&] { check(ring.power(a, e) == want, at("multivariate power", P)); }) == (fits || !e ? "" : "length_error"), at("multivariate power capacity", P));
            a[0] = N::nonzero();
            check(run([&] { check(product(a, ring.inverse(a)) == one, at("multivariate inverse", P)); }) == (fits || !total ? "" : "length_error"), at("multivariate inverse capacity", P));
            // exp(c) = Σ c^k/k!、log(1 + c) = Σ (−1)^(k+1) c^k/k（全次数 total を超える冪は 0）
            a[0] = 0;
            V exp_want = one, log_want(volume), power = one;
            int factorial = 1;
            for (std::size_t k = 1; k <= total && k < std::size_t(P); ++k) {
                power = product(power, a);
                factorial = N::mul(factorial, N::norm(ll(k)));
                exp_want = N::add(exp_want, N::scale(power, N::inv(factorial)));
                log_want = N::add(log_want, N::scale(power, k % 2 ? N::inv(N::norm(ll(k))) : N::norm(-ll(N::inv(N::norm(ll(k)))))));
            }
            const char* field = total >= std::size_t(P) ? "domain_error" : fits || !total ? "" : "length_error";
            check(run([&] { check(ring.exponential(a) == exp_want, at("multivariate exp", P)); }) == field, at("multivariate exp exception", P));
            auto log_input = a;
            log_input[0] = 1;
            check(run([&] { check(ring.logarithm(log_input) == log_want, at("multivariate log", P)); }) == field, at("multivariate log exception", P));
            if (volume > 1 || t % 2) {
                auto bad = a;
                bad[0] = 2 % P;
                expect_throw<std::domain_error>([&] { ring.logarithm(bad); }, at("multivariate log constant", P));
                bad[0] = 1;
                if (P > 2) expect_throw<std::domain_error>([&] { ring.exponential(bad); }, at("multivariate exp constant", P));
                bad[0] = 0;
                expect_throw<std::domain_error>([&] { ring.inverse(bad); }, at("multivariate inverse constant", P));
            }
            expect_throw<std::invalid_argument>([&] { ring.multiply(V(volume + 1), V(volume + 1)); }, at("multivariate storage", P));
        }
        expect_throw<std::invalid_argument>([] { cp::MultivariateFPS<P, R>({2, 0}); }, at("multivariate zero axis", P));
    }

    static void gcd_and_pow() {
        for (int t = 0; t < 200; ++t) {
            const auto g = ints(size_up_to(4));
            const auto a = N::add(N::multiply(g, ints(size_up_to(small ? 7 : 20))), t % 3 ? V{} : ints(2));
            const auto b = N::multiply(g, ints(size_up_to(small ? 7 : 20)));
            const bool fits = std::max(N::trim(a).size(), N::trim(b).size()) <= fmax;
            const auto kind = thrown([&] { check(cp::polynomial_gcd<P, R>(a, b) == N::gcd(a, b), at("polynomial_gcd", P)); });
            check(kind == (fits ? "" : "length_error"), at("polynomial_gcd capacity", P) + " " + kind);
        }
        expect_throw<std::length_error>([] { cp::polynomial_gcd<P, R>(V(fmax + 1, 1), {1}); }, at("polynomial_gcd length", P));
        for (int t = 0; t < 200; ++t) {
            const auto a = ints(size_up_to(small ? 9 : 24));
            auto m = ints(size_up_to(small ? 7 : 16));
            if (t % 4 == 0) m.assign(size_up_to(2), 0);
            const auto e = any_exponent();
            const auto d = N::trim(m).size();
            std::string kind;
            if (!d)
                kind = thrown([&] { cp::polynomial_mod_pow<P, R>(a, e, m); }), check(kind == "domain_error", at("mod_pow zero modulus", P));
            else {
                // 剰余を取る前の長さが fps_max_size を超えると length_error。積は高々 2d − 3 項
                kind = thrown([&] { check(cp::polynomial_mod_pow<P, R>(a, e, m) == N::power_mod(a, e, m), at("polynomial_mod_pow", P)); });
                const bool sure = std::max(N::trim(a).size(), d) <= fmax && (e == 0 || 2 * d <= fmax + 3);
                const bool over = std::max(N::trim(a).size(), d) > fmax;
                check(over ? kind == "length_error" : sure ? kind.empty() : kind.empty() || kind == "length_error", at("polynomial_mod_pow exception", P) + " " + kind);
            }
        }
    }

    static void subproduct_and_fractions() {
        for (int t = 0; t < 150; ++t) {
            const auto count = size_up_to(std::min<std::size_t>(fmax, 20));
            V points = N::elements(count);
            if (t % 3 == 0 && count > 1) points[1] = points[0] + (t % 2 ? P : 0);
            std::set<int> residues;
            for (int x : points) residues.insert(N::norm(x));
            const auto distinct = residues.size() == count;
            if (count >= fmax) {
                expect_throw<std::length_error>([&] { cp::SubproductTree<P, R> tree(points); }, at("SubproductTree too many points", P));
                continue;
            }
            cp::SubproductTree<P, R> tree(points);
            check(tree.size() == count && tree.product() == N::from_roots(points, 1), at("SubproductTree product", P));
            const auto f = ints(size_up_to(std::min<std::size_t>(fmax + 2, 24)));
            const auto kind = thrown([&] {
                const auto values = tree.evaluate(f);
                check(values.size() == count, at("SubproductTree evaluate size", P));
                for (std::size_t i = 0; i < count; ++i) check(values[i] == N::evaluate(f, points[i]), at("SubproductTree evaluate", P));
            });
            check(kind == (count && N::trim(f).size() > fmax ? "length_error" : ""), at("SubproductTree evaluate length", P));
            const auto values = ints(count);
            if (!distinct) {
                expect_throw<std::domain_error>([&] { tree.interpolate(values); }, at("SubproductTree interpolate repeated points", P));
                continue;
            }
            V want(count);  // Lagrange
            for (std::size_t i = 0; i < count; ++i) {
                V basis{1};
                int denominator = 1;
                for (std::size_t j = 0; j < count; ++j)
                    if (j != i) basis = N::multiply(basis, {N::norm(-ll(points[j])), 1}), denominator = N::mul(denominator, N::norm(ll(points[i]) - points[j]));
                want = N::add(want, N::scale(basis, N::mul(N::norm(values[i]), N::inv(denominator))));
            }
            check(tree.interpolate(values) == N::prefix(want, count), at("SubproductTree interpolate", P));
            expect_throw<std::invalid_argument>([&] { tree.interpolate(V(count + 1)); }, at("SubproductTree value count", P));
        }
        for (int t = 0; t < 150; ++t) {
            std::vector<int> roots(size_up_to(4));
            std::vector<std::size_t> multiplicities(roots.size());
            for (auto& r : roots) r = N::element();
            for (auto& m : multiplicities) m = 1 + size_up_to(small ? 2 : 4);
            if (t % 9 == 0 && !roots.empty()) multiplicities.push_back(1);
            if (t % 9 == 1 && !multiplicities.empty()) multiplicities[0] = 0;
            const auto numerator = ints(size_up_to(small ? fmax + 2 : 16));
            // C++ と同じ順に条件を確かめた、期待する例外
            std::string want;
            std::set<int> used;
            std::size_t degree = 0;
            if (roots.size() != multiplicities.size()) want = "invalid_argument";
            for (std::size_t i = 0; want.empty() && i < roots.size(); ++i) {
                if (!multiplicities[i] || !used.insert(roots[i]).second) want = "invalid_argument";
                else if (multiplicities[i] >= fmax - degree) want = "length_error";
                degree += multiplicities[i];
            }
            if (want.empty() && N::trim(numerator).size() > fmax) want = "length_error";
            const auto kind = thrown([&] {
                const auto r = cp::partial_fraction_decomposition<P, R>(numerator, roots, multiplicities);
                V q{1};
                for (std::size_t i = 0; i < roots.size(); ++i)
                    for (std::size_t j = 0; j < multiplicities[i]; ++j) q = N::multiply(q, {N::norm(-ll(roots[i])), 1});
                check(r.polynomial_part == N::divmod(numerator, q).first && r.coefficients.size() == roots.size(), at("partial fraction polynomial part", P));
                V sum = N::multiply(r.polynomial_part, q);
                for (std::size_t i = 0; i < roots.size(); ++i) {
                    check(r.coefficients[i].size() == multiplicities[i], at("partial fraction coefficient count", P));
                    for (std::size_t j = 1; j <= multiplicities[i]; ++j) {
                        V rest{1};  // q/(x − r_i)^j
                        for (std::size_t k = 0; k < roots.size(); ++k)
                            for (std::size_t l = 0; l < multiplicities[k] - (k == i ? j : 0); ++l) rest = N::multiply(rest, {N::norm(-ll(roots[k])), 1});
                        sum = N::add(sum, N::scale(rest, r.coefficients[i][j - 1]));
                    }
                }
                check(N::trim(sum) == N::trim(numerator), at("partial fraction recombination", P));
            });
            check(kind == want, at("partial fraction exception", P) + " got " + kind + " want " + want);
        }
    }

    static void composed() {
        for (int t = 0; t < 150; ++t) {
            auto a = ints(1 + size_up_to(small ? 4 : 6)), b = ints(1 + size_up_to(small ? 4 : 6));
            if (t % 11 == 0) a.assign(a.size(), 0);
            const auto ta = N::trim(a), tb = N::trim(b);
            for (bool sum : {true, false}) {
                const auto run = [&] { return sum ? cp::polynomial_composed_sum<P, R>(a, b) : cp::polynomial_composed_product<P, R>(a, b); };
                if (ta.empty() || tb.empty()) {
                    expect_throw<std::domain_error>(run, at("composed zero input", P));
                    continue;
                }
                const auto m = ta.size() - 1, n = tb.size() - 1;
                if (!m || !n) {
                    check(run() == V{1}, at("composed with a constant", P));
                    continue;
                }
                if (m > (std::size_t(P) - 1) / n || m * n >= fmax) {
                    expect_throw<std::length_error>(run, at("composed degree", P));
                    continue;
                }
                const auto c = run();
                check(c.size() == m * n + 1 && c.back() == 1, at("composed monic degree", P));
                // Res_y(a(y), b(t − y)) = lc(a)^n lc(b)^m Π(t − α − β)、Res_y(a(y), y^n b(t/y)) = lc(a)^deg lc(b)^m Π(t − αβ)
                for (int s = 0; s < (small ? P : 6); ++s) {
                    const int x = small ? s : N::element();
                    V g(n + 1);
                    if (sum) {
                        V shifted{1};  // (t − y)^k
                        for (std::size_t k = 0; k <= n; ++k) {
                            g = N::add(g, N::scale(shifted, tb[k]));
                            shifted = N::multiply(shifted, {x, P - 1});
                        }
                    } else
                        for (std::size_t k = 0; k <= n; ++k) g[n - k] = N::mul(tb[k], N::power(x, k));
                    const auto h = N::trim(g);
                    const int scale = N::mul(N::power(ta.back(), h.size() ? h.size() - 1 : 0), N::power(tb.back(), m));
                    check(N::mul(N::evaluate(c, x), scale) == N::resultant(ta, h), at(sum ? "composed sum vs resultant" : "composed product vs resultant", P));
                }
            }
        }
    }

    static void matrix_product() {
        for (int t = 0; t < 120; ++t) {
            const auto n = size_up_to(3);
            cp::PolynomialMatrix a(n, std::vector<V>(n));
            for (auto& row : a)
                for (auto& p : row) p = ints(size_up_to(3));
            const u64 start = t % 2 ? u64(rng()) : u64(size_up_to(50));
            const u64 count = size_up_to(t % 5 ? 60 : 400);
            const std::size_t budget = t % 4 ? std::size_t(65536) : std::size_t(1) << size_up_to(4);
            std::size_t degree = 0;
            for (auto& row : a)
                for (auto& p : row) degree = std::max(degree, N::trim(p).empty() ? 0 : N::trim(p).size() - 1);
            // 予算の条件（C++ と同じ式で B を決める）
            std::string want;
            if (count && n && degree) {
                const auto block = std::max<u64>(1, u64(std::sqrt(static_cast<long double>(count) / degree)));
                if (block > budget / degree || block * degree >= u64(P) || block * degree + 1 > fmax || count / block > budget || count / block >= fmax)
                    want = "length_error";
            }
            const auto kind = thrown([&] {
                const auto got = cp::polynomial_matrix_prefix_product<P, R>(a, start, count, budget);
                std::vector<V> r(n, V(n));
                for (std::size_t i = 0; i < n; ++i) r[i][i] = 1;
                for (u64 k = 0; k < count; ++k) {
                    const int x = N::norm(ll((start % P + k % P) % P));
                    std::vector<V> next(n, V(n));
                    for (std::size_t i = 0; i < n; ++i)
                        for (std::size_t j = 0; j < n; ++j) {
                            ll s = 0;
                            for (std::size_t l = 0; l < n; ++l) s += ll(N::evaluate(a[i][l], x)) * r[l][j] % P;
                            next[i][j] = N::norm(s);
                        }
                    r = next;
                }
                check(got == r, at("polynomial_matrix_prefix_product", P));
            });
            check(kind == want, at("prefix product exception", P) + " got " + kind + " want " + want);
        }
        expect_throw<std::invalid_argument>([] { cp::polynomial_matrix_prefix_product<P, R>({{{1}, {2}}}, 0, 1); }, at("prefix product non-square", P));
    }

    static void run() {
        composition();
        projection();
        online();
        subset_sum();
        ode();
        multivariate();
        gcd_and_pow();
        subproduct_and_fractions();
        composed();
        matrix_product();
    }
};

// ---- 体の演算だけの関数（任意の素数）--------------------------------------------------------------------
template <int P> struct FieldTests {
    using N = Naive<P>;
    static constexpr bool small = P < 1000;

    static void sparse() {
        for (int t = 0; t < 300; ++t) {
            const auto n = size_up_to(small ? std::min(P + 3, 24) : 24);
            cp::SparseFPS terms;
            for (std::size_t k = size_up_to(6); k-- > 0;) terms.emplace_back(size_up_to(n + 2), any_int());
            if (t % 5 == 0) terms.emplace_back(0, 1);
            if (t % 7 == 0 && !terms.empty()) terms.emplace_back(terms[0].first, N::norm(-ll(terms[0].second)));  // 打ち消し合う同じ次数
            V dense(n);
            for (auto [d, v] : terms)
                if (d < n) dense[d] = N::norm(ll(dense[d]) + N::norm(v));
            const auto op = t % 4;
            std::string want;
            V expected;
            if (n) {
                if (op == 0) {
                    if (!dense[0]) want = "domain_error";
                    else expected = N::series_inv(dense, n);
                } else if (op == 1) {
                    if (dense[0] || n - 1 >= std::size_t(P)) want = "domain_error";
                    else expected = N::series_exp(dense, n);
                } else if (op == 2) {
                    if (dense[0] != 1 || n - 1 >= std::size_t(P)) want = "domain_error";
                    else expected = N::series_log(dense, n);
                }
            }
            const u64 e = any_exponent();
            if (op == 3 && n) {
                std::size_t first = 0;
                while (first < n && !dense[first]) ++first;
                if (e && first < n && !(first && e > (n - 1) / first) && n - first * e - 1 >= std::size_t(P)) want = "domain_error";
                else expected = N::series_pow(dense, e, n);
            }
            const auto kind = thrown([&] {
                const auto got = op == 0 ? cp::sparse_fps_inv<P>(terms, n) : op == 1 ? cp::sparse_fps_exp<P>(terms, n) : op == 2 ? cp::sparse_fps_log<P>(terms, n) : cp::sparse_fps_pow<P>(terms, e, n);
                check(got == expected, at("sparse fps", P) + " op " + std::to_string(op) + " n=" + std::to_string(n));
            });
            check(kind == want, at("sparse fps exception", P) + " op " + std::to_string(op) + " got " + kind + " want " + want);
        }
    }

    static void fractional_linear() {
        for (int t = 0; t < 150; ++t) {
            const auto n = size_up_to(25);
            const auto f = ints(size_up_to(25));
            const ll c = any_ll();
            V inner(n);
            for (std::size_t k = 1; k < n; ++k) inner[k] = N::power(N::norm(c), k - 1);
            const auto got = cp::fps_fractional_linear_transform<P>(f, c, n);
            check(got == N::compose(f, inner, n), at("fps_fractional_linear_transform", P));
            check(cp::fps_fractional_linear_transform<P>(got, ll(N::norm(-N::norm(c))), n) == N::prefix(f, n), at("fractional linear inverse", P));
        }
    }

    static void euclid() {
        for (int t = 0; t < 200; ++t) {
            const auto g = ints(size_up_to(3));
            const auto a = N::add(N::multiply(g, ints(size_up_to(8))), t % 3 ? V{} : ints(2));
            const auto b = N::multiply(g, ints(size_up_to(8)));
            const auto r = cp::polynomial_extended_gcd<P>(a, b);
            check(r.gcd == N::gcd(a, b), at("polynomial_extended_gcd gcd", P));
            check(N::trim(N::add(N::multiply(r.first, a), N::multiply(r.second, b))) == r.gcd, at("polynomial_extended_gcd Bezout", P));
            auto m = ints(size_up_to(6));
            if (N::trim(m).size() < 2) {
                expect_throw<std::invalid_argument>([&] { cp::polynomial_mod_inverse<P>(a, m); }, at("polynomial_mod_inverse modulus degree", P));
                continue;
            }
            const auto inverse = cp::polynomial_mod_inverse<P>(a, m);
            check(inverse.has_value() == (N::gcd(a, m) == V{1}), at("polynomial_mod_inverse existence", P));
            if (inverse) check(N::mod(N::multiply(*inverse, a), m) == V{1} && inverse->size() < N::trim(m).size(), at("polynomial_mod_inverse", P));
        }
        const auto zero = cp::polynomial_extended_gcd<P>({0}, {});
        check(zero.gcd.empty() && zero.first.empty() && zero.second.empty(), at("extended gcd (0, 0)", P));
    }

    static void resultant() {
        for (int t = 0; t < 200; ++t) {
            const auto a = ints(size_up_to(7)), b = ints(size_up_to(7));
            check(cp::polynomial_resultant<P>(a, b) == N::resultant(a, b), at("polynomial_resultant", P));
            // 判別式は (−1)^(n(n−1)/2)/lc · Res(a, a′)。a′ の次数は形式的に n − 1 とみる（標数 p | n でも）
            auto f = N::trim(a);
            if (f.size() > 2 && t % 2 && small) {  // 次数を p の倍数にして a′ の次数を落とす
                f.resize(std::size_t(P) * (1 + size_up_to(small && P <= 3 ? 2 : 1)) + 1);
                f.back() = N::nonzero();
                for (std::size_t i = 1; i + 1 < f.size(); ++i) f[i] = t % 3 ? f[i] : 0;
            }
            int want = 1;
            if (f.empty()) want = 0;
            else if (f.size() > 2) {
                const auto n = f.size() - 1;
                want = N::mul(N::sylvester(f, N::derivative(f), n, n - 1), N::inv(f.back()));
                if (n % 4 == 2 || n % 4 == 3) want = N::norm(-ll(want));
            }
            check(cp::polynomial_discriminant<P>(f) == want, at("polynomial_discriminant", P) + " degree " + std::to_string(f.size() - 1));
        }
        // 2x^5 + x^3 + 1 の判別式は整数で 50216。法 5 では f′ = 3x^2 と次数が 2 下がる
        if (P == 5 || P == 998244353) check(cp::polynomial_discriminant<P>({1, 0, 0, 1, 0, 2}) == 50216 % P, at("discriminant of 2x^5 + x^3 + 1", P));
        check(cp::polynomial_resultant<P>({}, {1}) == 0 && cp::polynomial_resultant<P>({1}, {P - 1}) == 1 && cp::polynomial_resultant<P>({P}, {0, 1}) == 0, at("resultant edge cases", P));
    }

    static void factor() {
        for (int t = 0; t < (small ? 150 : 60); ++t) {
            // 既知の根・重複・p 乗の部分（標数で微分が 0 になる）を混ぜる
            V f = N::from_roots(N::elements(size_up_to(3)), N::nonzero());
            const auto extra = N::trim(ints(1 + size_up_to(small ? 5 : 4)));
            f = N::multiply(f, extra.empty() ? V{1} : extra);
            if (t % 3 == 0) f = N::multiply(f, N::from_roots({N::element()}, 1)), f = N::multiply(f, f);
            if (t % 5 == 0 && small && P <= 7) {
                V p_power(static_cast<std::size_t>(P) + 1);
                p_power[0] = N::element(), p_power[P] = 1;  // x^p + c = (x + c)^p
                f = N::multiply(f, p_power);
            }
            f = N::trim(f);
            if (f.empty()) {
                expect_throw<std::domain_error>([&] { cp::polynomial_factorization<P>(f); }, at("factorization zero", P));
                expect_throw<std::domain_error>([&] { cp::polynomial_roots<P>(f); }, at("roots zero", P));
                continue;
            }
            const u64 seed = rng();
            const auto r = cp::polynomial_factorization<P>(f, seed);
            V product{r.leading_coefficient};
            for (std::size_t i = 0; i < r.factors.size(); ++i) {
                const auto& [g, m] = r.factors[i];
                check(m >= 1 && g.back() == 1 && N::irreducible(g), at("factor is monic irreducible", P));
                if (i) {
                    const auto& h = r.factors[i - 1].polynomial;
                    check(h.size() < g.size() || (h.size() == g.size() && h < g), at("factors sorted and distinct", P));
                }
                for (std::size_t k = 0; k < m; ++k) product = N::multiply(product, g);
            }
            check(r.leading_coefficient == f.back() && N::trim(product) == f, at("factorization product", P));
            // 根：小さい法は全探索、大きい法は gcd(f, x^p − x) の次数と比べる
            const auto roots = cp::polynomial_roots<P>(f, seed);
            check(std::is_sorted(roots.begin(), roots.end()) && std::adjacent_find(roots.begin(), roots.end()) == roots.end(), at("roots sorted distinct", P));
            for (int x : roots) check(N::evaluate(f, x) == 0, at("root", P));
            if (small) {
                V all;
                for (int x = 0; x < P; ++x)
                    if (!N::evaluate(f, x)) all.push_back(x);
                check(roots == all, at("roots by exhaustion", P));
            } else
                check(roots.size() + 1 == N::gcd(f, N::sub(N::power_mod({0, 1}, P, f), {0, 1})).size(), at("root count", P));
            // 無平方分解と次数ごとの分解
            V square_free{1};
            const auto parts = cp::polynomial_square_free_factorization<P>(f);
            for (std::size_t i = 0; i < parts.size(); ++i) {
                const auto& [g, m] = parts[i];
                check(g.back() == 1 && N::gcd(g, N::derivative(g)) == V{1} && (!i || parts[i - 1].multiplicity < m), at("square-free part", P));
                for (std::size_t k = 0; k < m; ++k) square_free = N::multiply(square_free, g);
                V dd{1};
                for (const auto& [h, d] : cp::polynomial_distinct_degree_factorization<P>(g)) {
                    for (const auto& factor : cp::polynomial_factorization<P>(h).factors) check(factor.polynomial.size() == d + 1, at("distinct-degree part", P));
                    dd = N::multiply(dd, h);
                }
                check(N::trim(dd) == g, at("distinct-degree product", P));
            }
            check(N::trim(square_free) == N::monic(f), at("square-free product", P));
        }
        expect_throw<std::invalid_argument>([] { cp::polynomial_distinct_degree_factorization<P>({0, 0, 1}); }, at("distinct-degree square", P));
        if (P > 2) expect_throw<std::invalid_argument>([] { cp::polynomial_distinct_degree_factorization<P>({1, 2}); }, at("distinct-degree monic", P));
    }

    static void prefix_sum() {
        for (int t = 0; t < 150; ++t) {
            const auto a = ints(size_up_to(small ? std::min(P + 1, 12) : 12));
            const auto f = N::trim(a);
            if (f.size() >= std::size_t(P)) {
                expect_throw<std::domain_error>([&] { cp::polynomial_prefix_sum<P>(a); }, at("prefix sum degree", P));
                continue;
            }
            const auto s = cp::polynomial_prefix_sum<P>(a);
            V shifted;  // s(x + 1)
            for (std::size_t i = s.size(); i-- > 0;) shifted = N::add(N::multiply(shifted, {1, 1}), {s[i]});
            check(s.size() == (f.empty() ? 0 : f.size() + 1) && (s.empty() || s[0] == 0) && N::trim(N::sub(shifted, s)) == f, at("polynomial_prefix_sum", P));
        }
    }

    static void determinant() {
        for (int t = 0; t < 150; ++t) {
            const auto n = size_up_to(4);
            cp::PolynomialMatrix a(n, std::vector<V>(n));
            for (auto& row : a)
                for (auto& p : row) p = t % 4 ? ints(size_up_to(3)) : V(size_up_to(2), P);
            if (t % 6 == 0 && n > 1) a[1] = a[0];  // 特異
            std::vector<std::size_t> perm(n);
            for (std::size_t i = 0; i < n; ++i) perm[i] = i;
            V want;
            do {
                int sign = 1;
                for (std::size_t i = 0; i < n; ++i)
                    for (std::size_t j = i + 1; j < n; ++j)
                        if (perm[i] > perm[j]) sign = -sign;
                V term{sign > 0 ? 1 : P - 1};
                for (std::size_t i = 0; i < n; ++i) term = N::multiply(term, a[i][perm[i]]);
                want = N::add(want, term);
            } while (std::next_permutation(perm.begin(), perm.end()));
            check(cp::polynomial_matrix_determinant<P>(a) == N::trim(want), at("polynomial_matrix_determinant", P));
        }
        expect_throw<std::invalid_argument>([] { cp::polynomial_matrix_determinant<P>({{{1}, {2}}}); }, at("determinant non-square", P));
    }

    static void run() {
        sparse();
        fractional_linear();
        euclid();
        resultant();
        factor();
        prefix_sum();
        determinant();
    }
};
}  // namespace

int main() {
    NttTests<17, 3>::run();
    NttTests<97, 5>::run();
    NttTests<998244353, 3>::run();
    FieldTests<2>::run();
    FieldTests<3>::run();
    FieldTests<5>::run();
    FieldTests<7>::run();
    FieldTests<17>::run();
    FieldTests<97>::run();
    FieldTests<998244353>::run();
    std::cout << "fps extensions: " << checks << " checks against naive oracles passed (mod 17/97/998244353 with capacity edges, "
              << "field-only APIs also mod 2/3/5/7)\n";
}
