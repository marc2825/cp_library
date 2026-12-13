// Randomized oracle checks for numerical_analysis/*.hpp (issue #3 review).
// The runner already compares a few hundred cases with Python Decimal/Fraction and unit_test covers
// fixed boundaries. This file adds exact (BigRational) and invariant oracles on random inputs:
// - almost_equal: |a - b| <= absolute + relative * max(|a|, |b|) evaluated exactly (away from ties),
//   identical values, infinities, NaN and differences that overflow;
// - KahanSum / CompensatedSum / compensated_sum: the exact sum of the inputs; Neumaier within
//   2u|S| + O(nu^2) sum|x|, Kahan within (2u + O(nu^2)) sum|x|; overflow keeps the old state;
// - log_sum_exp: a reference in __float128 (own exp / log1p), the empty / -inf / +inf / NaN rules;
// - quadratic_roots: the exact roots (-b +- sqrt(D)) / 2a located by exact comparisons (relative
//   error <= 2^-56), the root count from the exact discriminant, the linear / c == 0 cases;
// - bisection / brent: the returned bracket (signs re-evaluated, almost_equal width, root is the
//   endpoint with the smaller |f|), the true root inside it for functions whose computed sign is
//   monotone, the number of calls, every stopping reason, and a naive bisection replay;
// - newton: a naive replay (same iterates, calls and status) and sqrt(c) within 2 ulp;
// - isolate_real_roots / real_polynomial_roots: polynomials built from known rational roots (with
//   multiplicities) and x^2 + s / x^2 - t factors; every interval holds exactly the roots it
//   claims, widths obey the tolerance, max_subdivisions keeps the pending pieces, max_degree;
// - simpson: exact BigRational Simpson sums at the same nodes, exact integrals of cubics on dyadic
//   grids, counts, a > b, a == b, stagnation, odd n;
// - adaptive_simpson: exact integrals of polynomials and exp within the tolerance, evaluation and
//   panel counts, reversed limits give exactly the negated result, max_depth / max_evaluations;
// - TridiagonalFactorization / solve_tridiagonal: exact Gaussian elimination on the full matrix
//   decides singularity; the residual b - Ax computed exactly is a small backward error; no swaps
//   for column diagonally dominant matrices; several right-hand sides; dimension errors.
#include "numerical_analysis/all.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using namespace cp;
using namespace cp::numerical;
using LD = long double;
using std::vector;
__extension__ typedef __float128 Quad;
std::mt19937_64 rng(20261214);
long long checks = 0, skipped_ties = 0;
#define CHECK(x)                                                                                             \
    do {                                                                                                     \
        ++checks;                                                                                            \
        if (!(x))                                                                                            \
            throw std::runtime_error(std::string("check line ") + std::to_string(__LINE__) + ": " #x);       \
    } while (false)
template <class E, class F> void throws_at(int line, F f) {
    bool thrown = false;
    try {
        f();
    } catch (const E &) {
        thrown = true;
    }
    ++checks;
    if (!thrown)
        throw std::runtime_error("no exception at line " + std::to_string(line));
}
#define THROWS(E, ...) throws_at<E>(__LINE__, __VA_ARGS__)
const LD inf = std::numeric_limits<LD>::infinity(), nan = std::numeric_limits<LD>::quiet_NaN(),
         big = std::numeric_limits<LD>::max();
int rand_int(int lo, int hi) { return lo + int(rng() % std::uint64_t(hi - lo + 1)); }
bool chance(int percent) { return int(rng() % 100) < percent; }
// Full 64-bit mantissa, magnitude in [2^lo, 2^(hi+1)).
LD random_ld(int lo, int hi) {
    const LD x = std::ldexp(LD(rng() | (1ULL << 63)), rand_int(lo, hi) - 63);
    return chance(50) ? -x : x;
}
BigRational Q(LD x) { return rational_from_binary(x); }
BigRational pow2(int e) { return Q(std::ldexp(1.0L, e)); }
const BigRational U = pow2(-64); // unit roundoff of the 64-bit significand
BigRational ulp(LD x) {
    const LD a = std::abs(x);
    return Q(std::nextafter(a, inf)) - Q(a);
}

// ---------------- almost_equal ----------------
void tolerance() {
    for (int it = 0; it < 20000; ++it) {
        LD a, b;
        const int kind = rand_int(0, 5);
        switch (kind) {
        case 0:
            a = random_ld(-30, 30), b = random_ld(-30, 30);
            break;
        case 1:
            a = random_ld(-30, 30), b = a * (1 + random_ld(-60, -1));
            break;
        case 2:
            a = random_ld(-30, 30), b = a + random_ld(-80, -20);
            break;
        case 3:
            a = random_ld(16300, 16383), b = random_ld(16300, 16383); // a - b may overflow
            break;
        case 4:
            a = random_ld(-16440, -16380), b = random_ld(-16440, -16380); // subnormal neighbourhood
            break;
        default: // opposite signs near the maximum: a - b overflows, the scaled comparison decides
            a = std::abs(random_ld(16383, 16383)), b = -std::abs(random_ld(16383, 16383));
        }
        if (chance(5))
            b = a;
        LD absolute = chance(30) ? 0 : std::abs(chance(20) ? random_ld(16300, 16382) : random_ld(-70, 0)),
           relative = chance(30) ? 0 : std::abs(random_ld(-70, 0));
        if (kind == 5)
            absolute = chance(20) ? 0 : std::abs(random_ld(16381, 16383)), relative = LD(rand_int(0, 200)) / 100;
        if (!std::isfinite(a) || !std::isfinite(b))
            continue;
        const ErrorTolerance t(absolute, relative);
        const bool got = almost_equal(a, b, t);
        if (a == b) {
            CHECK(got);
            continue;
        }
        const auto diff = abs(Q(a) - Q(b)), rhs = Q(absolute) + Q(relative) * std::max(abs(Q(a)), abs(Q(b)));
        if (abs(rhs - diff) <= pow2(-50) * (rhs + diff)) {
            ++skipped_ties;
            continue;
        }
        CHECK(got == (diff <= rhs));
        CHECK(almost_equal(b, a, t) == got);
    }
    for (LD x : {LD(0), LD(-0.0L), LD(1), big, -big, std::numeric_limits<LD>::denorm_min()}) {
        CHECK(almost_equal(x, x, {0, 0}));
        CHECK(!almost_equal(x, nan, {1, 1}));
        CHECK(!almost_equal(x, inf, {1, 1}) || x == inf);
    }
    CHECK(almost_equal(inf, inf, {0, 0}) && almost_equal(-inf, -inf, {0, 0}));
    CHECK(!almost_equal(inf, -inf, {1, 1}) && !almost_equal(nan, nan, {1, 1}));
    CHECK(almost_equal(0.0L, -0.0L, {0, 0}));
    CHECK(almost_equal(big, -big, {0, 2}) && !almost_equal(big, -big, {0, 1.99L}));
    THROWS(std::invalid_argument, [] { ErrorTolerance(-1, 0); });
    THROWS(std::invalid_argument, [] { ErrorTolerance(0, nan); });
    THROWS(std::invalid_argument, [] { ErrorTolerance(inf, 0); });
    ErrorTolerance broken;
    broken.relative = -1;
    THROWS(std::invalid_argument, [&] { almost_equal(1, 1, broken); });
}

// ---------------- KahanSum / CompensatedSum ----------------
void sums() {
    for (int it = 0; it < 4000; ++it) {
        const int n = rand_int(0, 50), kind = rand_int(0, 3);
        vector<LD> xs;
        for (int i = 0; i < n; ++i) {
            if (kind == 0)
                xs.push_back(random_ld(-40, 40));
            else if (kind == 1)
                xs.push_back(LD(rand_int(-1000000, 1000000)) * (chance(50) ? 1 : 1LL << 30));
            else if (kind == 2) // cancellation: big +- pairs around small terms
                xs.push_back(i % 3 == 2 ? -xs[i - 2] : i % 3 == 1 ? random_ld(-60, -10) : random_ld(30, 80));
            else
                xs.push_back(chance(80) ? random_ld(-20, 0) : random_ld(60, 64));
        }
        std::shuffle(xs.begin(), xs.end(), rng);
        KahanSum kahan;
        CompensatedSum comp;
        BigRational exact, mass;
        for (LD x : xs) {
            kahan.add(x);
            comp.add(x);
            exact += Q(x);
            mass += abs(Q(x));
        }
        CHECK(comp.value() == compensated_sum(xs.begin(), xs.end()));
        const BigRational nn(n + 1), second = BigRational(8) * nn * U * U * mass;
        CHECK(abs(Q(comp.value()) - exact) <= BigRational(2) * U * abs(exact) + second);
        CHECK(abs(Q(kahan.value()) - exact) <= BigRational(2) * U * mass + second);
        if (kind == 1) { // integers below 2^51: every partial sum is exact
            CHECK(Q(comp.value()) == exact && Q(kahan.value()) == exact);
        }
        kahan.clear();
        comp.clear();
        CHECK(kahan.value() == 0 && comp.value() == 0);
    }
    // Overflow and non-finite input keep the previous state.
    for (int it = 0; it < 200; ++it) {
        KahanSum kahan;
        CompensatedSum comp;
        const LD x = std::abs(random_ld(16383, 16383)); // x + x overflows
        kahan.add(x);
        comp.add(x);
        THROWS(std::overflow_error, [&] { kahan.add(x); });
        THROWS(std::overflow_error, [&] { comp.add(x); });
        CHECK(kahan.value() == x && comp.value() == x);
        THROWS(std::invalid_argument, [&] { kahan.add(inf); });
        THROWS(std::invalid_argument, [&] { comp.add(-inf); });
        THROWS(std::invalid_argument, [&] { comp.add(nan); });
        CHECK(kahan.value() == x && comp.value() == x);
        kahan.add(-x);
        comp.add(-x);
        CHECK(kahan.value() == 0 && comp.value() == 0);
    }
    // Neumaier keeps a term larger than the running sum; Kahan's classic failure case.
    CompensatedSum comp;
    for (LD x : {1.0L, 1e100L, 1.0L, -1e100L})
        comp.add(x);
    CHECK(comp.value() == 2);
}

// ---------------- log_sum_exp ----------------
Quad q_ln2() {
    static const Quad value = [] {
        const Quad z = Quad(1) / 3, z2 = z * z;
        Quad term = z, s = 0;
        for (int k = 0; k < 90; ++k, term *= z2)
            s += term / (2 * k + 1);
        return 2 * s;
    }();
    return value;
}
Quad q_pow2(long long e) {
    Quad p = 1, base = e >= 0 ? Quad(2) : Quad(0.5);
    for (auto k = e >= 0 ? e : -e; k; k >>= 1, base *= base)
        if (k & 1)
            p *= base;
    return p;
}
Quad q_exp(Quad x) { // x <= 0
    if (x < -12000)
        return 0;
    const auto k = (long long)std::nearbyint((LD)(x / q_ln2()));
    Quad r = (x - Quad(k) * q_ln2()) / 1024, term = 1, s = 1;
    for (int i = 1; i < 25; ++i)
        s += term *= r / i;
    for (int i = 0; i < 10; ++i)
        s *= s;
    return s * q_pow2(k);
}
Quad q_log1p(Quad s) { // s >= 0
    const Quad y = 1 + s;
    int e;
    std::frexp((LD)y, &e);
    Quad m = y * q_pow2(-e); // [0.5, 1)
    if (m < Quad(0.75L))
        m *= 2, --e;
    const Quad z = (m - 1) / (m + 1), z2 = z * z;
    Quad term = z, sum = 0;
    for (int k = 0; k < 60; ++k, term *= z2)
        sum += term / (2 * k + 1);
    return Quad(e) * q_ln2() + 2 * sum;
}
void log_sum_exp_test() {
    for (int it = 0; it < 6000; ++it) {
        const int n = rand_int(1, 30);
        vector<LD> v;
        const LD base = chance(20) ? random_ld(10, 13000) : 0;
        for (int i = 0; i < n; ++i) {
            if (chance(5))
                v.push_back(-inf);
            else if (chance(10) && i)
                v.push_back(v[rand_int(0, i - 1)]); // duplicates, possibly of the maximum
            else
                v.push_back(base + random_ld(-20, 6));
        }
        const LD got = log_sum_exp(v);
        LD largest = -inf;
        for (LD x : v)
            largest = std::max(largest, x);
        if (largest == -inf) {
            CHECK(got == -inf);
            continue;
        }
        Quad s = 0;
        bool skipped = false;
        for (LD x : v) {
            if (!skipped && x == largest) {
                skipped = true;
                continue;
            }
            if (x != -inf)
                s += q_exp(Quad(x) - Quad(largest));
        }
        const Quad ref = Quad(largest) + q_log1p(s), diff = Quad(got) - ref;
        const Quad bound = (std::abs((LD)ref) * 2 + 5 * n + 8) * Quad(std::ldexp(1.0L, -64));
        CHECK(diff <= bound && -diff <= bound);
        CHECK(got >= largest);
        CHECK(got <= largest + std::log(LD(n)) + std::ldexp(std::abs(largest) + 8, -60));
    }
    CHECK(log_sum_exp({}) == -inf);
    CHECK(log_sum_exp({-inf, -inf}) == -inf);
    CHECK(log_sum_exp({1, inf, -inf}) == inf);
    CHECK(log_sum_exp({5}) == 5 && log_sum_exp({-inf, 3}) == 3);
    CHECK(std::abs(log_sum_exp({0, 0}) - std::log(2.0L)) <= 1e-19L);
    CHECK(log_sum_exp({big, big}) == big);
    THROWS(std::invalid_argument, [] { log_sum_exp({1, nan}); });
    THROWS(std::invalid_argument, [] { log_sum_exp({inf, nan}); });
}

// ---------------- quadratic_roots ----------------
// sign(q - sigma * sqrt(D)) for D >= 0.
int compare_sqrt(const BigRational &q, const BigRational &D, int sigma) {
    if (sigma < 0)
        return -compare_sqrt(-q, D, 1);
    if (q.sign() < 0)
        return -1;
    return (q * q - D).sign();
}
// Is the root (-b + sigma sqrt(D)) / 2a inside [lo, hi]?
bool root_inside(const BigRational &a, const BigRational &b, const BigRational &D, int sigma,
                 const BigRational &lo, const BigRational &hi) {
    // sign(t - x) = -sign(2ax + b - sigma sqrt(D)) * sign(a)
    auto side = [&](const BigRational &x) { return -compare_sqrt(BigRational(2) * a * x + b, D, sigma) * a.sign(); };
    return side(lo) >= 0 && side(hi) <= 0;
}
void quadratic() {
    for (int it = 0; it < 20000; ++it) {
        LD a, b, c;
        const int kind = rand_int(0, 5);
        if (kind == 0) {
            a = random_ld(-40, 40), b = random_ld(-40, 40), c = random_ld(-40, 40);
        } else if (kind == 1) { // from roots
            const LD r = random_ld(-30, 30), s = random_ld(-30, 30);
            a = random_ld(-10, 10), b = -a * (r + s), c = a * r * s;
        } else if (kind == 2) { // nearly double root
            const LD r = random_ld(-20, 20);
            a = random_ld(-5, 5), b = -2 * a * r, c = a * r * r * (1 + random_ld(-63, -30));
        } else if (kind == 3) { // small integers, exact double roots and D < 0 happen
            a = rand_int(-6, 6), b = rand_int(-12, 12), c = rand_int(-6, 6);
        } else if (kind == 4) { // b^2 >> 4ac: cancellation in the naive formula
            a = random_ld(-10, 10), b = random_ld(30, 60), c = random_ld(-10, 10);
        } else {
            a = chance(50) ? 0 : random_ld(-20, 20), b = chance(30) ? 0 : random_ld(-20, 20), c = chance(30) ? 0 : random_ld(-20, 20);
        }
        const auto r = quadratic_roots(a, b, c);
        CHECK(r.status == Status::converged);
        CHECK(std::is_sorted(r.roots.begin(), r.roots.end()));
        const auto A = Q(a), B = Q(b), C = Q(c);
        if (!a) {
            if (!b) {
                CHECK(r.roots.empty() && r.all_real == !c);
            } else {
                CHECK(r.roots.size() == 1 && !r.all_real);
                CHECK(abs(Q(r.roots[0]) + C / B) <= U * abs(C / B)); // one correctly rounded division
            }
            continue;
        }
        CHECK(!r.all_real);
        if (!c) {
            const auto other = -B / A;
            if (!b) {
                CHECK(r.roots.size() == 1 && r.roots[0] == 0);
            } else {
                CHECK(r.roots.size() == 2);
                const LD o = other.sign() < 0 ? r.roots[0] : r.roots[1], z = other.sign() < 0 ? r.roots[1] : r.roots[0];
                CHECK(z == 0 && abs(Q(o) - other) <= U * abs(other));
            }
            continue;
        }
        const auto D = B * B - BigRational(4) * A * C;
        if (D.sign() < 0) {
            CHECK(r.roots.empty());
            continue;
        }
        if (!D) {
            const auto root = -B / (BigRational(2) * A);
            CHECK(r.roots.size() == 1 && abs(Q(r.roots[0]) - root) <= pow2(-59) * abs(root));
            continue;
        }
        CHECK(r.roots.size() == 2 && r.roots[0] < r.roots[1]);
        const int small = A.sign() > 0 ? -1 : 1; // sigma of the smaller root
        for (int k = 0; k < 2; ++k) {
            const auto x = Q(r.roots[k]), slack = pow2(-56) * abs(x);
            CHECK(root_inside(A, B, D, k ? -small : small, x - slack, x + slack));
        }
    }
    // Overflow / underflow become non_finite.
    CHECK(quadratic_roots(0, std::numeric_limits<LD>::denorm_min(), 1).status == Status::non_finite);
    CHECK(quadratic_roots(1e-4000L, 1e4000L, 0).status == Status::non_finite);
    for (LD x : {inf, -inf, nan}) {
        THROWS(std::invalid_argument, [&] { quadratic_roots(x, 1, 1); });
        THROWS(std::invalid_argument, [&] { quadratic_roots(1, x, 1); });
        THROWS(std::invalid_argument, [&] { quadratic_roots(1, 1, x); });
    }
}

// ---------------- bisection / brent ----------------
struct Counted {
    std::function<LD(LD)> f;
    long long *calls;
    vector<std::pair<LD, LD>> *points = nullptr;
    LD operator()(LD x) const {
        ++*calls;
        const LD y = f(x);
        if (points)
            points->push_back({x, y});
        return y;
    }
};
// Brent's documented step rule, checked on the evaluated points: rebuild the bracket (a = the other end,
// b = the end with the smaller |f|, c and d = the previous two b) and require every point that is not the
// midpoint to be a candidate strictly between (3a + b) / 4 and b with |s - b| below half of |b - c| (after
// a bisection) or |c - d| (after an interpolation), while those two points are not within x_tolerance.
void check_brent_steps(const vector<std::pair<LD, LD>> &points, const RootResult &r, const RootOptions &o) {
    if (!r.bracketed)
        return;
    LD a = points[0].first, fa = points[0].second, b = points[1].first, fb = points[1].second;
    if (std::abs(fa) < std::abs(fb))
        std::swap(a, b), std::swap(fa, fb);
    LD c = a, d = c;
    // A candidate can coincide with the midpoint (e.g. the secant of a +-1 jump), so the previous step's kind is
    // a set: possible[1] = it may have been a bisection, possible[0] = it may have been an interpolation.
    bool possible[2] = {false, true};
    for (std::size_t k = 2; k < points.size(); ++k) {
        const auto [s, fs] = points[k];
        const LD m = cp::numerical::detail::midpoint(a, b), guard = a * 0.75L + b * 0.25L;
        CHECK(std::min(a, b) < s && s < std::max(a, b));
        auto candidate = [&](LD x, bool bisected) {
            const LD previous = bisected ? std::abs(b / 2 - c / 2) : std::abs(c / 2 - d / 2);
            return x > std::min(guard, b) && x < std::max(guard, b) && std::abs(x / 2 - b / 2) < previous / 2 &&
                   !almost_equal(bisected ? b : c, bisected ? c : d, o.x_tolerance);
        };
        const bool accepted = (possible[0] && candidate(s, false)) || (possible[1] && candidate(s, true));
        if (s != m)
            CHECK(accepted);
        possible[0] = accepted, possible[1] = s == m;
        d = c, c = b;
        if (!std::isfinite(fs))
            break;
        if (std::signbit(fa) != std::signbit(fs))
            b = s, fb = fs;
        else
            a = s, fa = fs;
        if (std::abs(fa) < std::abs(fb))
            std::swap(a, b), std::swap(fa, fb);
    }
}
RootOptions random_options() {
    RootOptions o;
    const LD choices[] = {0, 1e-6L, 1e-12L, 1e-18L, 0};
    o.x_tolerance = ErrorTolerance(choices[rand_int(0, 4)], choices[rand_int(0, 4)]);
    o.value_tolerance = chance(25) ? 1e-10L : 0;
    if (chance(20))
        o.max_iterations = rand_int(0, 20);
    if (chance(20))
        o.max_evaluations = rand_int(0, 25);
    return o;
}
// The algorithm of root_finding.hpp with Brent's candidate removed, written as plainly as possible.
RootResult replay_bisection(const std::function<LD(LD)> &f, LD a, LD b, const RootOptions &o) {
    RootResult r;
    r.lower = a, r.upper = b, r.root = a;
    auto stop_value = [&] {
        if (r.value == 0 || std::abs(r.value) <= o.value_tolerance) {
            r.status = Status::converged;
            r.criterion = r.value == 0 ? RootCriterion::exact : RootCriterion::residual;
            return true;
        }
        return false;
    };
    auto call = [&](LD x, LD &y) {
        if (r.evaluations == o.max_evaluations) {
            r.status = Status::max_evaluations;
            return false;
        }
        ++r.evaluations;
        y = f(x);
        if (!std::isfinite(y)) {
            r.status = Status::non_finite;
            return false;
        }
        return true;
    };
    LD fa, fb;
    if (!call(a, fa))
        return r;
    r.value = fa;
    if (stop_value())
        return r;
    if (!call(b, fb))
        return r;
    r.root = b, r.value = fb;
    if (stop_value())
        return r;
    if (std::signbit(fa) == std::signbit(fb)) {
        r.status = Status::invalid_bracket;
        return r;
    }
    r.bracketed = true;
    if (std::abs(fa) < std::abs(fb))
        std::swap(a, b), std::swap(fa, fb);
    for (;;) {
        r.root = b, r.value = fb, r.lower = std::min(a, b), r.upper = std::max(a, b);
        if (stop_value())
            return r;
        if (almost_equal(a, b, o.x_tolerance)) {
            r.status = Status::converged;
            r.criterion = RootCriterion::interval;
            return r;
        }
        if (r.iterations == o.max_iterations)
            return r;
        const LD s = std::signbit(a) == std::signbit(b) ? a + (b - a) / 2 : (a + b) / 2;
        if (s == a || s == b) {
            r.status = Status::stagnation;
            return r;
        }
        LD fs;
        if (!call(s, fs))
            return r;
        ++r.iterations;
        if (std::signbit(fa) != std::signbit(fs))
            b = s, fb = fs;
        else
            a = s, fa = fs;
        if (std::abs(fa) < std::abs(fb))
            std::swap(a, b), std::swap(fa, fb);
    }
}
bool same(const RootResult &x, const RootResult &y) {
    auto eq = [](LD p, LD q) { return p == q || (std::isnan(p) && std::isnan(q)); };
    return x.status == y.status && x.criterion == y.criterion && eq(x.root, y.root) && eq(x.value, y.value) &&
           x.lower == y.lower && x.upper == y.upper && x.iterations == y.iterations &&
           x.evaluations == y.evaluations && x.bracketed == y.bracketed;
}
void brackets() {
    for (int it = 0; it < 12000; ++it) {
        const int kind = rand_int(0, 4);
        const LD r1 = random_ld(-10, 10), c = std::abs(random_ld(-20, 20));
        std::function<LD(LD)> f;
        // root_test(lo, hi): the true root of f lies in [lo, hi] (only for monotone computed signs).
        std::function<bool(LD, LD)> root_test;
        const BigRational wide = pow2(-61);
        auto widen_lo = [&](LD x) { return Q(x) - wide * abs(Q(x)) - pow2(-16400); };
        auto widen_hi = [&](LD x) { return Q(x) + wide * abs(Q(x)) + pow2(-16400); };
        if (kind == 0) {
            f = [r1](LD x) { return x - r1; }; // exact sign
            root_test = [&](LD lo, LD hi) { return Q(lo) <= Q(r1) && Q(r1) <= Q(hi); };
        } else if (kind == 1) {
            f = [c](LD x) { return x * x * x - c; }; // computed cube is monotone
            root_test = [&](LD lo, LD hi) {
                const auto L = widen_lo(lo), H = widen_hi(hi), C = Q(c);
                return L * L * L <= C && C <= H * H * H;
            };
        } else if (kind == 2) {
            f = [c](LD x) { return std::exp(x) - c; };
        } else if (kind == 3) {
            const LD r2 = random_ld(-10, 10), r3 = random_ld(-10, 10);
            f = [r1, r2, r3](LD x) { return (x - r1) * (x - r2) * (x - r3); };
        } else {
            f = [c](LD x) { return x > c ? 1.0L : -1.0L; }; // a jump, no zero
            root_test = [&](LD lo, LD hi) { return Q(lo) <= Q(c) && Q(c) <= Q(hi); };
        }
        LD lo = random_ld(-12, 12), hi = random_ld(-12, 12);
        if (lo > hi)
            std::swap(lo, hi);
        if (chance(10))
            lo = hi;
        const auto o = random_options();
        for (int method = 0; method < 2; ++method) {
            long long calls = 0;
            vector<std::pair<LD, LD>> points;
            const auto r = method ? brent(Counted{f, &calls, &points}, lo, hi, o) : bisection(Counted{f, &calls}, lo, hi, o);
            if (method)
                check_brent_steps(points, r, o);
            CHECK(r.evaluations == std::size_t(calls) && r.evaluations <= o.max_evaluations);
            CHECK(r.iterations <= o.max_iterations);
            CHECK(lo <= r.lower && r.lower <= r.upper && r.upper <= hi);
            if (!method)
                CHECK(same(r, replay_bisection(f, lo, hi, o)));
            if (r.status == Status::max_evaluations)
                CHECK(r.evaluations == o.max_evaluations);
            if (r.status == Status::max_iterations)
                CHECK(r.iterations == o.max_iterations && r.bracketed);
            if (r.status == Status::invalid_bracket) {
                CHECK(!r.bracketed && r.evaluations == 2 && std::signbit(f(lo)) == std::signbit(f(hi)));
                CHECK(f(lo) != 0 && f(hi) != 0);
            }
            if (r.status == Status::converged) {
                CHECK(r.value == f(r.root));
                if (r.criterion == RootCriterion::exact)
                    CHECK(r.value == 0);
                else if (r.criterion == RootCriterion::residual)
                    CHECK(r.value != 0 && std::abs(r.value) <= o.value_tolerance);
                else
                    CHECK(r.criterion == RootCriterion::interval && almost_equal(r.lower, r.upper, o.x_tolerance));
            }
            if (r.status == Status::stagnation) {
                const LD m = cp::numerical::detail::midpoint(r.lower, r.upper);
                CHECK(r.bracketed && (m == r.lower || m == r.upper));
            }
            if (r.bracketed && r.status != Status::non_finite) {
                const LD fl = f(r.lower), fu = f(r.upper);
                CHECK(std::signbit(fl) != std::signbit(fu) || fl == 0 || fu == 0 ||
                      (r.status == Status::converged && r.criterion == RootCriterion::residual));
                CHECK(r.root == r.lower || r.root == r.upper);
                const LD other = r.root == r.lower ? fu : fl;
                CHECK(std::abs(r.value) <= std::abs(other));
                if (root_test && std::signbit(fl) != std::signbit(fu))
                    CHECK(root_test(r.lower, r.upper));
            }
        }
    }
    // Brent's interpolation pays off on smooth functions: far fewer iterations than bisection in total
    // (a single case can take more).
    long long bisection_steps = 0, brent_steps = 0;
    for (int it = 0; it < 3000; ++it) {
        const LD c = std::ldexp(LD(rand_int(1, 1000000)), -rand_int(0, 27)); // roots inside [-20, 120]
        std::function<LD(LD)> f;
        if (it % 2)
            f = [c](LD x) { return x * x * x - c; };
        else
            f = [c](LD x) { return std::exp(x) - c; };
        const auto x = bisection(f, -20, 120), y = brent(f, -20, 120);
        CHECK(x.status == Status::converged && y.status == Status::converged);
        bisection_steps += x.iterations, brent_steps += y.iterations;
    }
    CHECK(brent_steps * 10 <= bisection_steps * 6);
    // Bisection halves: with an absolute tolerance only, at most ceil(log2(width / eps)) + 1 steps.
    for (int it = 0; it < 500; ++it) {
        RootOptions o;
        const int k = rand_int(4, 60);
        o.x_tolerance = ErrorTolerance(std::ldexp(1.0L, -k), 0);
        const LD r = random_ld(-3, 0);
        const auto res = bisection([r](LD x) { return x - r; }, -2, 2, o);
        CHECK(res.status == Status::converged);
        CHECK(res.iterations <= std::size_t(k + 3));
    }
    long long calls = 0;
    auto f = Counted{[](LD x) { return x * x - 2; }, &calls};
    CHECK(bisection(f, 0, 2, {}).status == Status::converged);
    RootOptions zero;
    zero.x_tolerance = {0, 0};
    const auto s = bisection(f, 0, 2, zero);
    CHECK(s.status == Status::stagnation && std::nextafter(s.lower, inf) == s.upper);
    CHECK(brent(f, 0, 2, zero).status == Status::stagnation);
    CHECK(bisection([](LD x) { return x < 1 ? -1.0L : nan; }, 0, 2, {}).status == Status::non_finite);
    CHECK(brent([](LD x) { return x < 1 ? -1.0L : inf; }, 0, 2, {}).status == Status::non_finite);
    THROWS(std::invalid_argument, [] { bisection([](LD x) { return x; }, 1, 0, {}); });
    THROWS(std::invalid_argument, [] { brent([](LD x) { return x; }, nan, 0, {}); });
    RootOptions negative;
    negative.value_tolerance = -1;
    THROWS(std::invalid_argument, [&] { brent([](LD x) { return x; }, -1, 1, negative); });
}

// ---------------- newton ----------------
RootResult replay_newton(const std::function<LD(LD)> &f, const std::function<LD(LD)> &d, LD x, const RootOptions &o) {
    RootResult r;
    r.root = r.lower = r.upper = x;
    auto call = [&](const std::function<LD(LD)> &g, LD at, LD &y) {
        if (r.evaluations == o.max_evaluations) {
            r.status = Status::max_evaluations;
            return false;
        }
        ++r.evaluations;
        y = g(at);
        if (!std::isfinite(y)) {
            r.status = Status::non_finite;
            return false;
        }
        return true;
    };
    if (!call(f, x, r.value))
        return r;
    for (;;) {
        if (r.value == 0 || std::abs(r.value) <= o.value_tolerance) {
            r.status = Status::converged;
            r.criterion = r.value == 0 ? RootCriterion::exact : RootCriterion::residual;
            return r;
        }
        if (r.iterations == o.max_iterations)
            return r;
        LD df;
        if (!call(d, r.root, df))
            return r;
        if (df == 0) {
            r.status = Status::zero_derivative;
            return r;
        }
        const LD next = r.root - r.value / df;
        if (!std::isfinite(next)) {
            r.status = Status::non_finite;
            return r;
        }
        if (next == r.root) {
            r.status = Status::stagnation;
            return r;
        }
        LD value;
        if (!call(f, next, value))
            return r;
        ++r.iterations;
        r.root = r.lower = r.upper = next;
        r.value = value;
    }
}
void newton_test() {
    for (int it = 0; it < 12000; ++it) {
        const LD c = std::abs(random_ld(-30, 30));
        const int kind = rand_int(0, 2);
        std::function<LD(LD)> f, d;
        if (kind == 0)
            f = [c](LD x) { return x * x - c; }, d = [](LD x) { return 2 * x; };
        else if (kind == 1)
            f = [c](LD x) { return x * x * x - c; }, d = [](LD x) { return 3 * x * x; };
        else
            f = [c](LD x) { return std::atan(x - c); }, d = [c](LD x) { return 1 / (1 + (x - c) * (x - c)); };
        const LD start = chance(5) ? 0 : random_ld(-15, 15);
        const auto o = random_options();
        long long fc = 0, dc = 0;
        const auto r = newton(Counted{f, &fc}, Counted{d, &dc}, start, o);
        CHECK(same(r, replay_newton(f, d, start, o)));
        CHECK(r.evaluations == std::size_t(fc + dc));
        if (r.status != Status::max_evaluations && r.status != Status::non_finite) // every accepted step: f once, f' once
            CHECK(fc == 1 + (long long)r.iterations && dc == (long long)r.iterations + (r.status == Status::zero_derivative || r.status == Status::stagnation));
        CHECK(r.lower == r.root && r.upper == r.root && !r.bracketed);
        if (kind == 0 && start > 0 && r.iterations >= 6 && o.value_tolerance == 0 &&
            (r.status == Status::converged || r.status == Status::stagnation || r.status == Status::max_iterations) &&
            r.iterations < o.max_iterations + (r.status != Status::max_iterations)) {
            const auto x = Q(r.root), delta = BigRational(2) * ulp(r.root), C = Q(c);
            CHECK((x - delta) * (x - delta) <= C && C <= (x + delta) * (x + delta));
        }
    }
    CHECK(newton([](LD x) { return x * x - 2; }, [](LD x) { return 2 * x; }, 0, {}).status == Status::zero_derivative);
    CHECK(newton([](LD x) { return x * x - 2; }, [](LD) { return nan; }, 1, {}).status == Status::non_finite);
    CHECK(newton([](LD x) { return x * x - 2; }, [](LD) { return 1e-4930L; }, 1e10L, {}).status == Status::non_finite);
    THROWS(std::invalid_argument, [] { newton([](LD x) { return x; }, [](LD) { return 1.0L; }, inf, {}); });
}

// ---------------- polynomial roots ----------------
using Poly = vector<BigRational>;
Poly multiply(const Poly &p, const Poly &q) {
    Poly r(p.size() + q.size() - 1);
    for (std::size_t i = 0; i < p.size(); ++i)
        for (std::size_t j = 0; j < q.size(); ++j)
            r[i + j] += p[i] * q[j];
    return r;
}
void polynomial_roots_test() {
    for (int it = 0; it < 700; ++it) {
        vector<BigRational> roots;
        Poly p{BigRational(rand_int(1, 9)) / BigRational(rand_int(1, 5)) * BigRational(chance(50) ? 1 : -1)};
        const int k = rand_int(0, 5);
        for (int i = 0; i < k; ++i) {
            const BigRational root = BigRational(rand_int(-40, 40)) / BigRational(rand_int(1, 9));
            if (std::find(roots.begin(), roots.end(), root) != roots.end())
                continue;
            roots.push_back(root);
            for (int m = rand_int(1, 3); m > 0; --m)
                p = multiply(p, {-root, 1});
        }
        long long t = 0; // x^2 - t adds +-sqrt(t) when t is not a square
        if (chance(30)) {
            t = rand_int(2, 50);
            const long long s = std::llround(std::sqrt(double(t)));
            if (s * s == t)
                t = 0;
            else
                p = multiply(p, {BigRational(-t), 0, 1});
        }
        if (chance(30))
            p = multiply(p, {BigRational(rand_int(1, 20)) / BigRational(rand_int(1, 7)), 0, 1}); // no real roots
        PolynomialRootOptions o;
        const LD tolerances[] = {1e-12L, 1e-3L, 0, 1e-20L};
        o.tolerance = ErrorTolerance(tolerances[rand_int(0, 3)], tolerances[rand_int(0, 3)]);
        if (o.tolerance.absolute == 0 && o.tolerance.relative == 0)
            o.tolerance.absolute = 1e-9L;
        if (chance(20))
            o.max_subdivisions = rand_int(0, 30);
        const auto r = isolate_real_roots(p, o);
        const std::size_t distinct = roots.size() + (t ? 2 : 0);
        CHECK(!r.all_real && r.distinct_roots == distinct && r.subdivisions <= o.max_subdivisions);
        auto inside = [&](const BigRational &lo, const BigRational &hi) { // roots in (lo, hi], or {lo} when lo == hi
            std::size_t count = 0;
            for (const auto &x : roots)
                count += lo == hi ? x == lo : lo < x && x <= hi;
            if (t && lo != hi) {
                const BigRational T(t);
                auto above = [&](const BigRational &x, int sigma) { return compare_sqrt(x, T, sigma) < 0; }; // x < sigma sqrt(t)
                for (int sigma : {-1, 1})
                    count += above(lo, sigma) && !above(hi, sigma); // lo < sigma sqrt(t) <= hi
            }
            return count;
        };
        std::size_t total = 0;
        for (std::size_t i = 0; i < r.intervals.size(); ++i) {
            const auto &iv = r.intervals[i];
            CHECK(iv.count >= 1 && iv.lower <= iv.upper && inside(iv.lower, iv.upper) == iv.count);
            if (i) { // disjoint and sorted; a singleton {x} may precede (x, upper]
                const auto &prev = r.intervals[i - 1];
                CHECK(prev.upper <= iv.lower && (prev.lower < iv.lower || prev.lower == prev.upper));
            }
            const auto mid = (iv.lower + iv.upper) / BigRational(2);
            CHECK(abs(Q(iv.value) - mid) <= pow2(-59) * abs(mid));
            total += iv.count;
        }
        CHECK(total == distinct);
        if (r.status == Status::converged) {
            CHECK(r.intervals.size() == distinct);
            for (const auto &iv : r.intervals)
                CHECK(iv.count == 1 && (iv.lower == iv.upper ||
                                        iv.upper - iv.lower <= Q(o.tolerance.absolute) + Q(o.tolerance.relative) * std::max(abs(iv.lower), abs(iv.upper))));
        } else {
            CHECK(r.status == Status::max_iterations && r.subdivisions == o.max_subdivisions);
        }
        // Long double coefficients are converted exactly.
        if (it % 5 == 0) {
            vector<LD> coefficients;
            for (int i = rand_int(1, 6); i > 0; --i)
                coefficients.push_back(LD(rand_int(-20, 20)) / 10);
            vector<BigRational> exact;
            for (LD x : coefficients)
                exact.push_back(Q(x));
            const auto x = real_polynomial_roots(coefficients), y = isolate_real_roots(exact);
            CHECK(x.status == y.status && x.all_real == y.all_real && x.distinct_roots == y.distinct_roots &&
                  x.subdivisions == y.subdivisions && x.intervals.size() == y.intervals.size());
            for (std::size_t i = 0; i < x.intervals.size(); ++i)
                CHECK(x.intervals[i].lower == y.intervals[i].lower && x.intervals[i].upper == y.intervals[i].upper &&
                      x.intervals[i].count == y.intervals[i].count && x.intervals[i].value == y.intervals[i].value);
        }
    }
    CHECK(isolate_real_roots({}).all_real && isolate_real_roots({0, 0}).all_real);
    const auto constant = isolate_real_roots({5});
    CHECK(!constant.all_real && constant.distinct_roots == 0 && constant.intervals.empty());
    PolynomialRootOptions small;
    small.max_degree = 2;
    THROWS(std::length_error, [&] { isolate_real_roots({1, 0, 0, 1}, small); });
    CHECK(isolate_real_roots({-1, 0, 1, 0, 0}, small).distinct_roots == 2); // trailing zeros are trimmed first
    THROWS(std::invalid_argument, [] { real_polynomial_roots({1, inf}); });
}

// ---------------- simpson ----------------
LD horner(const vector<LD> &c, LD x) {
    LD r = 0;
    for (auto i = c.size(); i > 0; --i)
        r = r * x + c[i - 1];
    return r;
}
BigRational horner_exact(const vector<LD> &c, const BigRational &x) {
    BigRational r;
    for (auto i = c.size(); i > 0; --i)
        r = r * x + Q(c[i - 1]);
    return r;
}
BigRational integral_exact(const vector<LD> &c, const BigRational &a, const BigRational &b) {
    BigRational r, pa = a, pb = b;
    for (std::size_t i = 0; i < c.size(); ++i, pa *= a, pb *= b)
        r += Q(c[i]) * (pb - pa) / BigRational(i + 1);
    return r;
}
vector<LD> random_poly(int degree, int range) {
    vector<LD> c;
    for (int i = 0; i <= degree; ++i)
        c.push_back(rand_int(-range, range));
    return c;
}
void simpson_test() {
    for (int it = 0; it < 3000; ++it) {
        const bool dyadic = chance(60);
        const std::size_t n = dyadic ? std::size_t(1) << rand_int(1, 7) : 2 * rand_int(1, 40);
        LD a, b;
        if (dyadic)
            a = LD(rand_int(-16, 16)) / 4, b = a + LD(rand_int(-16, 16)) / 4;
        else
            a = random_ld(-4, 2), b = random_ld(-4, 2);
        const auto c = random_poly(rand_int(0, 6), 9);
        long long calls = 0;
        const auto r = simpson(Counted{[&](LD x) { return horner(c, x); }, &calls}, a, b, n);
        CHECK(r.status == Status::converged);
        if (a == b) {
            CHECK(r.value == 0 && r.evaluations == 0 && r.panels == 0 && calls == 0);
            continue;
        }
        CHECK(r.evaluations == n + 1 && r.panels == n / 2 && calls == (long long)n + 1 && !r.error_estimate);
        // The same nodes, summed exactly.
        const LD h = (b - a) / n;
        BigRational sum, mass;
        for (std::size_t i = 0; i <= n; ++i) {
            const LD x = i == n ? b : std::fma(h, LD(i), a);
            const auto w = BigRational(i == 0 || i == n ? 1 : i % 2 ? 4 : 2) / BigRational(3);
            const auto term = Q(h) * w * horner_exact(c, Q(x));
            sum += term;
            mass += abs(term);
        }
        CHECK(abs(Q(r.value) - sum) <= pow2(-58) * mass + pow2(-16000));
        if (dyadic && c.size() <= 4) // Simpson integrates cubics exactly
            CHECK(abs(Q(r.value) - integral_exact(c, Q(a), Q(b))) <= pow2(-58) * mass + pow2(-16000));
        const auto back = simpson([&](LD x) { return horner(c, x); }, b, a, n);
        if (dyadic)
            CHECK(abs(Q(back.value) + sum) <= pow2(-57) * mass + pow2(-16000));
    }
    auto one = [](LD) { return 1.0L; };
    CHECK(simpson(one, 1, std::nextafter(1.0L, 2.0L), 4).status == Status::stagnation);
    CHECK(simpson(one, 0, std::numeric_limits<LD>::denorm_min(), 2).status == Status::stagnation);
    CHECK(simpson([](LD x) { return x > 0.5L ? inf : 1.0L; }, 0, 1, 4).status == Status::non_finite);
    CHECK(simpson(one, -big, big, 2).status == Status::non_finite); // (b - a) / n overflows
    for (std::size_t n : {0, 1, 3, 7})
        THROWS(std::invalid_argument, [&] { simpson(one, 0, 1, n); });
    THROWS(std::invalid_argument, [&] { simpson(one, 0, nan, 2); });
}

// ---------------- adaptive_simpson ----------------
void adaptive_test() {
    for (int it = 0; it < 1500; ++it) {
        const int kind = rand_int(0, 2);
        const LD a = LD(rand_int(-12, 12)) / 4, b = a + LD(rand_int(-12, 12)) / 4;
        const auto c = random_poly(kind == 0 ? rand_int(0, 3) : rand_int(4, 8), 5);
        std::function<LD(LD)> f = kind == 2 ? std::function<LD(LD)>([](LD x) { return std::exp(x); })
                                            : std::function<LD(LD)>([&c](LD x) { return horner(c, x); });
        IntegrationOptions o;
        const LD tolerances[] = {1e-6L, 1e-9L, 1e-12L, 0}; // the libstdc++ debug heap checks make deep refinements slow
        o.tolerance = ErrorTolerance(tolerances[rand_int(0, 3)], tolerances[rand_int(0, 3)]);
        if (o.tolerance.absolute == 0 && o.tolerance.relative == 0)
            o.tolerance.relative = 1e-12L;
        long long calls = 0;
        const auto r = adaptive_simpson(Counted{f, &calls}, a, b, o);
        CHECK(r.evaluations == std::size_t(calls) && r.error_estimate && *r.error_estimate >= 0);
        const auto back = adaptive_simpson(f, b, a, o);
        CHECK(back.status == r.status && back.value == -r.value && back.evaluations == r.evaluations &&
              back.panels == r.panels && *back.error_estimate == *r.error_estimate);
        if (a == b) {
            CHECK(r.status == Status::converged && r.value == 0 && *r.error_estimate == 0 && r.evaluations == 0);
            continue;
        }
        CHECK(r.status == Status::converged);
        CHECK(r.evaluations == 5 + 4 * (r.panels - 1));
        CHECK(*r.error_estimate <= o.tolerance.threshold(r.value));
        if (kind == 0)
            CHECK(r.panels == 1);
        // S2 + (S2 - S) / 15 is exact for degree <= 5 on every panel, so only rounding remains.
        const bool quintic = kind == 1 && c.size() <= 6;
        BigRational exact, mass;
        if (kind == 2) {
            exact = Q(std::exp(b)) - Q(std::exp(a));
            mass = abs(Q(std::exp(b))) + abs(Q(std::exp(a)));
        } else {
            exact = integral_exact(c, Q(a), Q(b));
            for (int i = 0; i <= 16; ++i)
                mass += abs(horner_exact(c, Q(a) + (Q(b) - Q(a)) * BigRational(i) / BigRational(16)));
            mass *= abs(Q(b) - Q(a)) / BigRational(16);
        }
        CHECK(abs(Q(r.value) - exact) <= BigRational(4) * Q(o.tolerance.threshold(r.value)) + pow2(-56) * mass);
        if (quintic)
            CHECK(abs(Q(r.value) - exact) <= pow2(-54) * mass);
    }
    auto quartic = [](LD x) { return x * x * x * x; };
    IntegrationOptions depth;
    depth.max_depth = 0;
    const auto d = adaptive_simpson(quartic, 0, 1, depth);
    CHECK(d.status == Status::max_depth && d.panels == 1 && d.evaluations == 5);
    CHECK(std::abs(d.value - 0.2L) <= 1e-18L && std::abs(*d.error_estimate - 0.0078125L / 15) <= 1e-18L);
    for (std::size_t limit = 0; limit < 5; ++limit) {
        IntegrationOptions o;
        o.max_evaluations = limit;
        const auto r = adaptive_simpson(quartic, 0, 1, o);
        CHECK(r.status == Status::max_evaluations && r.panels == 0 && r.value == 0 && *r.error_estimate == inf);
    }
    for (std::size_t limit = 5; limit < 40; ++limit) {
        IntegrationOptions o;
        o.max_evaluations = limit;
        o.tolerance = {0, 1e-15L};
        const auto r = adaptive_simpson([](LD x) { return std::exp(x); }, 0, 3, o);
        CHECK(r.evaluations <= limit && r.panels >= 1);
        CHECK(r.status == Status::converged || (r.status == Status::max_evaluations && limit - r.evaluations < 4));
    }
    CHECK(adaptive_simpson([](LD x) { return 1 / x; }, -1, 1, {}).status == Status::non_finite);
    const auto same_point = adaptive_simpson(quartic, 2, 2, {});
    CHECK(same_point.status == Status::converged && same_point.value == 0 && *same_point.error_estimate == 0);
    THROWS(std::invalid_argument, [&] { adaptive_simpson(quartic, inf, 1, {}); });
}

// ---------------- tridiagonal ----------------
// Exact Gaussian elimination with any nonzero pivot; empty if singular.
vector<BigRational> exact_solve(vector<vector<BigRational>> m) {
    const std::size_t n = m.size();
    for (std::size_t j = 0; j < n; ++j) {
        std::size_t p = j;
        while (p < n && !m[p][j])
            ++p;
        if (p == n)
            return {};
        std::swap(m[p], m[j]);
        for (std::size_t i = 0; i < n; ++i)
            if (i != j && m[i][j]) {
                const auto factor = m[i][j] / m[j][j];
                for (std::size_t k = j; k <= n; ++k)
                    m[i][k] -= factor * m[j][k];
            }
    }
    vector<BigRational> x(n);
    for (std::size_t i = 0; i < n; ++i)
        x[i] = m[i][n] / m[i][i];
    return x;
}
void tridiagonal_test() {
    for (int it = 0; it < 6000; ++it) {
        const std::size_t n = rand_int(1, 9);
        const int kind = rand_int(0, 2); // 0: small integers, 1: column diagonally dominant, 2: random reals
        vector<LD> l(n - 1), d(n), u(n - 1), rhs(n);
        auto value = [&] { return kind == 2 ? (chance(10) ? 0 : random_ld(-6, 6)) : LD(rand_int(-4, 4)); };
        for (auto &x : l)
            x = value();
        for (auto &x : u)
            x = value();
        for (auto &x : rhs)
            x = value();
        for (std::size_t j = 0; j < n; ++j) {
            d[j] = value();
            if (kind == 1)
                d[j] = (std::abs(j + 1 < n ? l[j] : 0) + std::abs(j ? u[j - 1] : 0) + rand_int(1, 3)) * (chance(50) ? 1 : -1);
        }
        const ErrorTolerance tol(0, kind == 0 ? std::ldexp(1.0L, -50) : 0);
        TridiagonalFactorization factor(l, d, u, tol);
        vector<vector<BigRational>> m(n, vector<BigRational>(n + 1));
        for (std::size_t i = 0; i < n; ++i) {
            m[i][i] = Q(d[i]);
            if (i + 1 < n)
                m[i][i + 1] = Q(u[i]), m[i + 1][i] = Q(l[i]);
            m[i][n] = Q(rhs[i]);
        }
        const auto exact = exact_solve(m);
        const auto r = factor.solve(rhs);
        CHECK(factor.size() == n);
        if (kind == 1)
            CHECK(factor.row_swaps() == 0 && r.status == Status::converged);
        if (kind == 0)
            CHECK(exact.empty() == (factor.status() == Status::singular));
        if (factor.status() == Status::singular) {
            CHECK(factor.singular_index() < n && r.status == Status::singular && r.solution.empty());
            continue;
        }
        CHECK(factor.singular_index() == n && factor.status() == Status::converged);
        CHECK(r.status == Status::converged && r.solution.size() == n);
        // Backward error: |b - Ax| <= 32 n u (|A| |x| + |b|) in the max norm.
        BigRational residual, norm_a, norm_x, norm_b;
        for (std::size_t i = 0; i < n; ++i) {
            BigRational row = m[i][n], row_abs;
            for (std::size_t j = 0; j < n; ++j) {
                row -= m[i][j] * Q(r.solution[j]);
                row_abs += abs(m[i][j]);
            }
            residual = std::max(residual, abs(row));
            norm_a = std::max(norm_a, row_abs);
            norm_x = std::max(norm_x, abs(Q(r.solution[i])));
            norm_b = std::max(norm_b, abs(m[i][n]));
        }
        CHECK(residual <= BigRational(32 * (long long)n) * U * (norm_a * norm_x + norm_b));
        if (kind == 1) { // well conditioned: forward error too
            BigRational err, size;
            for (std::size_t i = 0; i < n; ++i) {
                err = std::max(err, abs(Q(r.solution[i]) - exact[i]));
                size = std::max(size, abs(exact[i]));
            }
            CHECK(err <= pow2(-56) * BigRational(long(n)) * size);
        }
        // The factors are reusable and solve_tridiagonal is the same computation.
        auto other = rhs;
        std::shuffle(other.begin(), other.end(), rng);
        const auto again = factor.solve(other), direct = solve_tridiagonal(l, d, u, other, tol);
        CHECK(again.status == direct.status && again.solution == direct.solution);
        if (n == 1)
            CHECK(Q(r.solution[0]) == Q(rhs[0] / d[0]));
    }
    TridiagonalFactorization empty({}, {}, {});
    CHECK(empty.status() == Status::converged && empty.size() == 0 && empty.solve({}).solution.empty());
    TridiagonalFactorization zero({}, {0}, {});
    CHECK(zero.status() == Status::singular && zero.singular_index() == 0);
    CHECK(solve_tridiagonal({}, {2}, {}, {1}).solution == vector<LD>{0.5L});
    CHECK(solve_tridiagonal({big}, {big, big}, {big}, {1, 2}).status == Status::singular);
    TridiagonalFactorization overflow({0.5L}, {1, -big}, {big}); // -big - big / 2 in the elimination
    CHECK(overflow.status() == Status::non_finite && overflow.singular_index() == 2 && overflow.solve({1, 1}).solution.empty());
    CHECK(solve_tridiagonal({}, {1e-4900L}, {}, {1e100L}).status == Status::non_finite); // overflow in the substitution
    THROWS(std::invalid_argument, [] { TridiagonalFactorization({1, 1}, {1, 1}, {1}); });
    THROWS(std::invalid_argument, [] { TridiagonalFactorization({1}, {1, nan}, {1}); });
    THROWS(std::invalid_argument, [] { TridiagonalFactorization({1}, {1, 1}, {1}, {-1, 0}); });
    THROWS(std::invalid_argument, [] { solve_tridiagonal({1}, {1, 1}, {1}, {1}); });
    THROWS(std::invalid_argument, [] { solve_tridiagonal({1}, {2, 2}, {1}, {1, inf}); });
}
} // namespace

int main() {
    tolerance();
    sums();
    log_sum_exp_test();
    quadratic();
    brackets();
    newton_test();
    polynomial_roots_test();
    simpson_test();
    adaptive_test();
    tridiagonal_test();
    std::cout << checks << " random oracle checks passed (" << skipped_ties << " almost_equal ties skipped)\n";
}
