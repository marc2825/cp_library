// Randomized oracle checks for heuristic_search/*.hpp (issue #3 review).
// The existing tests already compare SplitMix64, local/beam/annealing searches, IndexSet,
// TSP deltas, alias masses, delta beam search and parallel multi-start with independent code.
// This file adds naive re-implementations for the rules that were only spot-checked:
// - UndoManager: random programs of set / snapshot / rollback / undo / nested transactions
//   (committed or aborted by an exception) / clear, against full copies of the array and
//   revision ids for snapshot validity;
// - weighted_sample_without_replacement: keys recomputed from a copy of the generator and
//   sorted, including the number of random draws;
// - MultiArmedBandit: UCB1 as the first maximum of mean + c * sqrt(ln N / n), epsilon-greedy
//   replayed with a copy of the generator, and the running means against sums / pulls;
// - NeighborhoodManager::adapt_weights: (improved + prior) / (attempts + 2 prior), floor, and
//   disabled neighborhoods kept at zero;
// - AcceptanceTemperatureController: log T += gain * (target - accepted / attempts), clamped;
//   calibrate_annealing_temperature: the mean acceptance exp(-loss / T) hits the target;
// - parameter_grid (odometer order) and tune_parameters (running means, first best on ties);
// - tabu_search, beam_search_unique and chokudai_search: straightforward simulations with
//   plain vectors (linear scans instead of hash maps and priority queues).
#include "heuristic_search/all.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using std::vector;
using u64 = std::uint64_t;
std::mt19937_64 rng(20261213);
long long checks = 0;
int rand_int(int lo, int hi) { return lo + int(rng() % u64(hi - lo + 1)); }
bool chance(int percent) { return int(rng() % 100) < percent; }
void require(bool ok, const char *what, int line) {
    if (!ok) throw std::runtime_error(std::string("check failed: ") + what + " (line " + std::to_string(line) + ")");
    ++checks;
}
#define CHECK(x) require((x), #x, __LINE__)
template <class E, class F> void expect_throw(F f, int line) {
    bool thrown = false;
    try { f(); } catch (const E &) { thrown = true; }
    require(thrown, "expected exception", line);
}
#define THROWS(E, body) expect_throw<E>([&] { body; }, __LINE__)
bool close(long double a, long double b, long double relative) {
    return std::fabs(a - b) <= relative * std::max({1.0L, std::fabs(a), std::fabs(b)});
}
bool better(long long a, long long b, cp::SearchGoal goal) { return goal == cp::SearchGoal::minimize ? a < b : a > b; }

// ---------------------------------------------------------------- UndoManager
// Naive model: the array after every history entry, a revision id per entry and the
// depths where open transactions began.
struct NaiveUndo {
    vector<vector<int>> states; // states[d] = array with d entries applied
    vector<u64> ids;            // ids[d - 1] = revision of entry d
    vector<std::size_t> guards;
    u64 next_id = 1, epoch = 0;
};
struct NaiveSnapshot { std::size_t depth; u64 tail, epoch; };

struct UndoProgram {
    cp::UndoManager &manager;
    vector<int> &array;
    NaiveUndo &naive;
    vector<std::pair<cp::UndoManager::Snapshot, NaiveSnapshot>> &snapshots;
    int budget;
    struct Abort {};

    bool valid(const NaiveSnapshot &s) const {
        return s.epoch == naive.epoch && s.depth < naive.states.size() && (!s.depth || naive.ids[s.depth - 1] == s.tail) &&
               (naive.guards.empty() || s.depth >= naive.guards.back());
    }
    void truncate(std::size_t depth) { naive.states.resize(depth + 1); naive.ids.resize(depth); }
    void step(int nesting) {
        const int kind = rand_int(0, 9);
        if (kind <= 3) { // set
            const auto i = std::size_t(rand_int(0, int(array.size()) - 1));
            const int v = rand_int(-5, 5);
            manager.set(array[i], v);
            auto next = naive.states.back();
            next[i] = v;
            naive.states.push_back(next);
            naive.ids.push_back(naive.next_id++);
        } else if (kind == 4) { // snapshot
            NaiveSnapshot s{naive.states.size() - 1, naive.ids.empty() ? 0 : naive.ids.back(), naive.epoch};
            snapshots.emplace_back(manager.snapshot(), s);
        } else if (kind == 5) { // rollback to a remembered (maybe stale) snapshot
            if (snapshots.empty()) return;
            const auto &[real, model] = snapshots[std::size_t(rand_int(0, int(snapshots.size()) - 1))];
            if (valid(model)) {
                manager.rollback(real);
                truncate(model.depth);
            } else THROWS(std::invalid_argument, manager.rollback(real));
        } else if (kind == 6) { // undo the last entry of this transaction
            const bool possible = naive.states.size() > 1 && (naive.guards.empty() || naive.states.size() - 1 > naive.guards.back());
            if (possible) {
                manager.undo_last();
                truncate(naive.states.size() - 2);
            } else THROWS(std::out_of_range, manager.undo_last());
        } else if (kind <= 8) { // nested transaction: commit, or abort by throwing
            if (nesting >= 3) return;
            const bool abort = chance(40);
            const auto depth = naive.states.size() - 1;
            naive.guards.push_back(depth);
            try {
                manager.transaction([&](cp::UndoManager &) {
                    const int inner = rand_int(0, 5);
                    for (int t = 0; t < inner && budget > 0; ++t, --budget) step(nesting + 1);
                    if (abort) throw Abort{};
                });
                CHECK(!abort);
            } catch (const Abort &) {
                CHECK(abort);
                truncate(depth);
            }
            naive.guards.pop_back();
        } else { // clear_history: only outside transactions
            if (naive.guards.empty()) {
                manager.clear_history();
                naive.states = {naive.states.back()};
                naive.ids.clear();
                ++naive.epoch;
            } else THROWS(std::logic_error, manager.clear_history());
        }
        CHECK(array == naive.states.back());
        CHECK(manager.history_size() == naive.states.size() - 1);
    }
};

void undo_manager() {
    for (int trial = 0; trial < 3000; ++trial) {
        cp::UndoManager manager;
        vector<int> array(std::size_t(rand_int(1, 6)));
        for (auto &x : array) x = rand_int(-5, 5);
        NaiveUndo naive;
        naive.states = {array};
        vector<std::pair<cp::UndoManager::Snapshot, NaiveSnapshot>> snapshots;
        UndoProgram program{manager, array, naive, snapshots, 60};
        while (program.budget-- > 0) program.step(0);
        // a forward callback must not touch the history
        int x = 0;
        THROWS(std::logic_error, manager.perform([&] { manager.undo_last(); }, [&]() noexcept { x = 0; }));
        CHECK(array == naive.states.back());
        // a throwing forward callback leaves nothing behind
        const auto before = manager.history_size();
        THROWS(std::runtime_error, manager.perform([&] { x = 1; throw std::runtime_error("forward"); }, [&]() noexcept { x = 0; }));
        CHECK(x == 0 && manager.history_size() == before);
        // a snapshot of another manager is rejected
        cp::UndoManager other;
        THROWS(std::invalid_argument, manager.rollback(other.snapshot()));
    }
}

// ---------------------------------------------------------------- sampling without replacement
void without_replacement() {
    for (int trial = 0; trial < 20000; ++trial) {
        const int n = rand_int(0, 12);
        vector<double> weights(static_cast<std::size_t>(n));
        int positive = 0;
        for (auto &w : weights) {
            const int kind = rand_int(0, 5);
            w = kind == 0 ? 0.0 : kind == 1 ? 1.0 : kind == 2 ? 1e-300 : kind == 3 ? 1e300 : double(rand_int(1, 9)) / double(rand_int(1, 4));
            positive += w > 0;
        }
        const auto count = std::size_t(rand_int(0, positive + 1));
        const u64 seed = rng();
        cp::Random random(seed), copy(seed);
        if (int(count) > positive) {
            THROWS(std::invalid_argument, cp::weighted_sample_without_replacement(weights, count, random));
            continue;
        }
        const auto got = cp::weighted_sample_without_replacement(weights, count, random);
        vector<std::pair<double, std::size_t>> keys;
        if (count)
            for (std::size_t i = 0; i < weights.size(); ++i)
                if (weights[i] > 0) {
                    const double u = (double(copy() >> 12) + 0.5) * 0x1.0p-52;
                    keys.push_back({std::log(-std::log(u)) - std::log(weights[i]), i});
                }
        std::sort(keys.begin(), keys.end());
        vector<std::size_t> want;
        for (std::size_t k = 0; k < count; ++k) want.push_back(keys[k].second);
        CHECK(got == want);
        CHECK(random() == copy()); // same number of draws
    }
    cp::Random random;
    THROWS(std::invalid_argument, cp::weighted_sample_without_replacement({1.0, -1.0}, 0, random));
    THROWS(std::invalid_argument, cp::weighted_sample_without_replacement({1.0, std::nan("")}, 1, random));
}

// ---------------------------------------------------------------- bandit
void bandit() {
    for (int trial = 0; trial < 3000; ++trial) {
        const auto arms = std::size_t(rand_int(1, 6));
        const long double c = chance(20) ? 0.0L : chance(30) ? 1e6L : (long double)(rand_int(1, 40)) / 10;
        cp::MultiArmedBandit bandit(arms, c);
        vector<long double> sums(arms);
        vector<u64> pulls(arms);
        u64 total = 0;
        const u64 seed = rng();
        cp::Random random(seed), copy(seed);
        for (int step = 0; step < 80; ++step) {
            const auto chosen = bandit.select_ucb1();
            std::size_t unpulled = arms;
            for (std::size_t i = 0; i < arms; ++i)
                if (!pulls[i]) { unpulled = i; break; }
            if (unpulled < arms) CHECK(chosen == unpulled);
            else {
                // first maximum of mean + c * sqrt(ln N / n), using the header's running means
                // (their rounding is checked against sums / pulls below). For c > 1 the header
                // compares mean / c + bonus, so only a tie within rounding is allowed there.
                const auto &means = bandit.means();
                vector<long double> value(arms);
                std::size_t first = 0;
                for (std::size_t i = 0; i < arms; ++i) {
                    value[i] = means[i] + c * std::sqrt(std::log(static_cast<long double>(total)) / static_cast<long double>(pulls[i]));
                    if (value[i] > value[first]) first = i;
                }
                if (c <= 1) CHECK(chosen == first);
                else CHECK(close(value[chosen], value[first], 1e-15L));
            }
            const long double epsilon = (long double)(rand_int(0, 4)) / 4;
            const auto greedy = bandit.select_epsilon_greedy(random, epsilon);
            std::size_t want = unpulled;
            if (want == arms) {
                if (copy.real() < epsilon) want = std::size_t(copy.uniform(arms));
                else {
                    want = 0;
                    for (std::size_t i = 1; i < arms; ++i)
                        if (bandit.means()[i] > bandit.means()[want]) want = i;
                }
            }
            CHECK(greedy == want);
            const std::size_t arm = chance(50) ? chosen : greedy;
            const long double reward = chance(30) ? (long double)(rand_int(0, 1)) : (long double)(rand_int(0, 8)) / 8;
            bandit.update(arm, reward);
            sums[arm] += reward;
            ++pulls[arm];
            ++total;
            CHECK(bandit.total_pulls() == total && bandit.pulls() == pulls);
            for (std::size_t i = 0; i < arms; ++i)
                if (pulls[i]) CHECK(close(bandit.means()[i], sums[i] / pulls[i], 1e-15L));
        }
        THROWS(std::out_of_range, bandit.update(arms, 0));
        THROWS(std::invalid_argument, bandit.update(0, 1.5L));
        THROWS(std::invalid_argument, bandit.select_epsilon_greedy(random, -0.1L));
    }
}

// ---------------------------------------------------------------- neighborhood weights
void neighborhood_weights() {
    for (int trial = 0; trial < 5000; ++trial) {
        const auto n = std::size_t(rand_int(1, 7));
        vector<long double> weights(n);
        for (auto &w : weights) w = chance(25) ? 0.0L : (long double)(rand_int(1, 50)) / 10;
        cp::NeighborhoodManager manager(weights);
        vector<u64> attempts(n), improved(n);
        const int observations = rand_int(0, 40);
        for (int k = 0; k < observations; ++k) {
            const auto id = std::size_t(rand_int(0, int(n) - 1));
            const bool accepted = chance(50), better_move = accepted && chance(40);
            manager.observe(id, accepted, better_move);
            ++attempts[id];
            improved[id] += better_move;
        }
        const long double prior = (long double)(rand_int(1, 30)) / 10, floor = (long double)(rand_int(0, 10)) / 20;
        manager.adapt_weights(prior, floor);
        long double total = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const long double want = weights[i] > 0 ? std::max(floor, (improved[i] + prior) / (attempts[i] + 2 * prior)) : 0.0L;
            CHECK(close(manager.weights()[i], want, 1e-15L));
            total += manager.weights()[i];
        }
        CHECK(close(manager.total_weight(), total, 1e-15L));
        THROWS(std::invalid_argument, manager.observe(0, false, true));
        THROWS(std::invalid_argument, manager.adapt_weights(0, floor));
        THROWS(std::invalid_argument, manager.adapt_weights(prior, 1.5L));
    }
}

// ---------------------------------------------------------------- temperatures
void temperatures() {
    for (int trial = 0; trial < 3000; ++trial) {
        const long double minimum = (long double)(rand_int(1, 10)) / 10, maximum = minimum * rand_int(1, 1000);
        long double temperature = std::clamp(minimum + (maximum - minimum) * rand_int(0, 10) / 10, minimum, maximum);
        const long double target = (long double)(rand_int(1, 99)) / 100, gain = (long double)(rand_int(0, 40)) / 10;
        cp::AcceptanceTemperatureController controller(temperature, target, gain, minimum, maximum);
        for (int round = 0; round < 12; ++round) {
            u64 attempts = 0, accepted = 0;
            const int observations = rand_int(0, 20);
            for (int k = 0; k < observations; ++k) {
                const bool worsening = chance(70), ok = chance(40);
                controller.observe(worsening, ok);
                attempts += worsening;
                accepted += worsening && ok;
            }
            CHECK(controller.observations() == attempts);
            if (attempts) {
                const long double shifted = std::log(temperature) + gain * (target - (long double)accepted / attempts);
                temperature = std::clamp(std::exp(std::clamp(shifted, std::log(minimum), std::log(maximum))), minimum, maximum);
            }
            CHECK(close(controller.update(), temperature, 1e-15L));
            temperature = controller.temperature();
            CHECK(controller.observations() == 0);
        }
    }
    for (int trial = 0; trial < 1500; ++trial) {
        vector<long double> losses(std::size_t(rand_int(1, 8)));
        const long double scale = std::pow(10.0L, rand_int(-30, 30));
        for (auto &loss : losses) loss = scale * rand_int(1, 1000) / 100;
        const long double target = (long double)(rand_int(1, 999)) / 1000;
        const long double temperature = cp::calibrate_annealing_temperature(losses, target);
        long double mean = 0;
        for (auto loss : losses) mean += std::exp(-loss / temperature) / losses.size();
        CHECK(close(mean, target, 1e-12L));
        // a slightly lower temperature accepts less often (the search is on a monotone function)
        long double lower = 0;
        for (auto loss : losses) lower += std::exp(-loss / (temperature * 0.999L)) / losses.size();
        CHECK(lower < mean);
    }
    THROWS(std::invalid_argument, cp::calibrate_annealing_temperature({}, 0.5L));
    THROWS(std::invalid_argument, cp::calibrate_annealing_temperature({1}, 1));
    THROWS(std::invalid_argument, cp::AcceptanceTemperatureController(0.5L, 0.3L, 1, 1, 2));
}

// ---------------------------------------------------------------- parameter grid / tuning
void tuning() {
    for (int trial = 0; trial < 5000; ++trial) {
        vector<vector<int>> axes(std::size_t(rand_int(0, 4)));
        for (auto &axis : axes) {
            axis.resize(std::size_t(chance(8) ? 0 : rand_int(1, 3)));
            for (auto &x : axis) x = rand_int(-9, 9);
        }
        const auto grid = cp::parameter_grid(axes);
        // odometer: the last axis changes fastest
        vector<vector<int>> want;
        bool empty = false;
        for (auto &axis : axes) empty |= axis.empty();
        if (!empty) {
            vector<std::size_t> digit(axes.size());
            for (;;) {
                vector<int> row;
                for (std::size_t a = 0; a < axes.size(); ++a) row.push_back(axes[a][digit[a]]);
                want.push_back(row);
                std::size_t a = axes.size();
                while (a > 0 && ++digit[a - 1] == axes[a - 1].size()) digit[--a] = 0;
                if (a == 0) break;
            }
        }
        CHECK(grid == want);

        const auto configs = std::size_t(rand_int(1, 6)), seeds = std::size_t(rand_int(1, 5));
        vector<int> config_values(configs);
        for (auto &x : config_values) x = rand_int(-3, 3);
        vector<u64> seed_values(seeds);
        for (auto &s : seed_values) s = u64(rand_int(0, 4));
        const auto goal = chance(50) ? cp::SearchGoal::minimize : cp::SearchGoal::maximize;
        const auto score = [](int config, u64 seed) { return (long long)(config * config) - (long long)(seed % 3) * config; };
        const auto result = cp::tune_parameters(config_values, seed_values, score, goal);
        std::size_t best = 0;
        vector<long double> means;
        for (std::size_t i = 0; i < configs; ++i) {
            long long sum = 0;
            vector<long long> row;
            for (auto s : seed_values) row.push_back(score(config_values[i], s)), sum += row.back();
            CHECK(result.scores[i] == row);
            means.push_back((long double)sum / seeds);
            CHECK(close(result.mean_scores[i], means.back(), 1e-15L));
        }
        for (std::size_t i = 1; i < configs; ++i)
            if (goal == cp::SearchGoal::minimize ? result.mean_scores[i] < result.mean_scores[best] : result.mean_scores[i] > result.mean_scores[best]) best = i;
        CHECK(result.best_index == best);
    }
}

// ---------------------------------------------------------------- tabu search
// States are vertices of a random digraph; key = vertex % keys (so different states can share a key).
void tabu() {
    for (int trial = 0; trial < 20000; ++trial) {
        const int n = rand_int(1, 9), keys = rand_int(1, n);
        vector<vector<int>> adjacency(static_cast<std::size_t>(n));
        for (auto &row : adjacency) {
            row.resize(std::size_t(rand_int(0, 4)));
            for (auto &v : row) v = rand_int(0, n - 1);
        }
        vector<long long> score(static_cast<std::size_t>(n));
        for (auto &s : score) s = rand_int(-4, 4);
        cp::TabuSearchOptions options;
        options.max_iterations = std::size_t(rand_int(0, 15));
        options.tenure = chance(10) ? std::numeric_limits<std::size_t>::max() : std::size_t(rand_int(0, 5));
        options.goal = chance(50) ? cp::SearchGoal::minimize : cp::SearchGoal::maximize;
        const int start = rand_int(0, n - 1);
        const auto result = cp::tabu_search(
            start, [&](int v) { return score[std::size_t(v)]; }, [&](int v) { return adjacency[std::size_t(v)]; },
            [&](int v) { return v % keys; }, options);
        // naive: until[key] = first step at which the key is free again (0 = never tabu)
        vector<std::size_t> until(std::size_t(keys), 0);
        const auto end_of = [&](std::size_t step) {
            const auto max = std::numeric_limits<std::size_t>::max();
            return options.tenure >= max - step ? max : step + options.tenure + 1;
        };
        if (options.tenure) until[std::size_t(start % keys)] = options.tenure;
        int current = start, best = start;
        std::size_t iterations = 0, evaluations = 1, accepted = 0;
        auto termination = cp::SearchTermination::iteration_limit;
        for (std::size_t step = 0; step < options.max_iterations; ++step) {
            int chosen = -1;
            for (int v : adjacency[std::size_t(current)]) {
                ++evaluations;
                const bool is_tabu = until[std::size_t(v % keys)] > step;
                if (is_tabu && !better(score[std::size_t(v)], score[std::size_t(best)], options.goal)) continue;
                if (chosen < 0 || better(score[std::size_t(v)], score[std::size_t(chosen)], options.goal)) chosen = v;
            }
            ++iterations;
            if (chosen < 0) { termination = cp::SearchTermination::exhausted; break; }
            current = chosen;
            ++accepted;
            if (better(score[std::size_t(current)], score[std::size_t(best)], options.goal)) best = current;
            if (options.tenure) until[std::size_t(current % keys)] = end_of(step);
        }
        CHECK(result.current_state == current && result.best_state == best);
        CHECK(result.current_score == score[std::size_t(current)] && result.best_score == score[std::size_t(best)]);
        CHECK(result.iterations == iterations && result.evaluations == evaluations && result.accepted == accepted);
        CHECK(result.termination == termination);
    }
}

// ---------------------------------------------------------------- beam search with keys
void beam_unique() {
    for (int trial = 0; trial < 20000; ++trial) {
        const int keys = rand_int(1, 12);
        vector<int> moves(std::size_t(rand_int(0, 4)));
        for (auto &m : moves) m = rand_int(-5, 5);
        cp::BeamSearchOptions options;
        options.width = std::size_t(rand_int(1, 5));
        options.max_depth = std::size_t(rand_int(0, 6));
        options.goal = chance(50) ? cp::SearchGoal::minimize : cp::SearchGoal::maximize;
        const int target = rand_int(-10, 10), start = rand_int(-10, 10);
        const auto evaluate = [&](int v) { return (long long)(v - target) * (v - target) - (v % 3 == 0 ? 2 : 0); };
        const auto key_of = [&](int v) { return ((v % keys) + keys) % keys; };
        const auto result = cp::beam_search_unique(start, evaluate, [&](int v) {
            vector<int> children;
            for (int m : moves) children.push_back(v + m);
            return children;
        }, key_of, options);
        vector<std::pair<int, long long>> frontier{{start, evaluate(start)}};
        std::size_t depth = 0, evaluations = 1;
        auto termination = cp::SearchTermination::depth_limit;
        for (std::size_t d = 0; d < options.max_depth; ++d) {
            vector<std::pair<int, long long>> next;
            for (auto &[v, s] : frontier)
                for (int m : moves) next.push_back({v + m, evaluate(v + m)}), ++evaluations;
            if (next.empty()) { termination = cp::SearchTermination::exhausted; break; }
            // the best of each key (earliest on ties), then the best `width` keys (earliest on ties)
            vector<std::pair<int, long long>> unique;
            vector<bool> used(next.size());
            while (unique.size() < options.width) {
                std::size_t pick = next.size();
                for (std::size_t i = 0; i < next.size(); ++i)
                    if (!used[i] && (pick == next.size() || better(next[i].second, next[pick].second, options.goal))) pick = i;
                if (pick == next.size()) break;
                unique.push_back(next[pick]);
                for (std::size_t i = 0; i < next.size(); ++i)
                    if (key_of(next[i].first) == key_of(next[pick].first)) used[i] = true;
            }
            frontier = unique;
            ++depth;
        }
        CHECK(result.depth == depth && result.evaluations == evaluations && result.termination == termination);
        CHECK(result.frontier.size() == frontier.size());
        for (std::size_t i = 0; i < frontier.size(); ++i)
            CHECK(result.frontier[i].state == frontier[i].first && result.frontier[i].score == frontier[i].second);
    }
}

// ---------------------------------------------------------------- chokudai search
void chokudai() {
    for (int trial = 0; trial < 20000; ++trial) {
        vector<int> moves(std::size_t(rand_int(0, 3)));
        for (auto &m : moves) m = rand_int(-4, 4);
        cp::ChokudaiOptions options;
        options.max_depth = std::size_t(rand_int(0, 6));
        options.expansions_per_depth = std::size_t(rand_int(1, 3));
        options.max_expansions = std::size_t(rand_int(0, 30));
        options.max_nodes = std::size_t(rand_int(1, 80));
        options.goal = chance(50) ? cp::SearchGoal::minimize : cp::SearchGoal::maximize;
        const int target = rand_int(-8, 8), start = rand_int(-8, 8);
        const auto evaluate = [&](int v) { return (long long)(v - target) * (v - target); };
        const auto result = cp::chokudai_search(start, evaluate, [&](int v) {
            vector<int> children;
            for (int m : moves) children.push_back(v + m);
            return children;
        }, options);
        // naive: plain vectors of (value, score, serial); pop the best score, then the smallest serial
        struct Item { int value; long long score; std::size_t serial; };
        vector<vector<Item>> queues(options.max_depth);
        vector<std::optional<std::pair<int, long long>>> best(options.max_depth + 1);
        best[0] = std::pair{start, evaluate(start)};
        std::size_t deepest = 0, expansions = 0, evaluations = 1, queued = 0, serial = 1;
        auto termination = cp::ChokudaiTermination::expansion_limit;
        if (options.max_depth) queues[0].push_back({start, evaluate(start), 0}), queued = 1;
        bool done = false;
        while (!done) {
            bool progressed = false;
            for (std::size_t d = 0; d < options.max_depth && !done; ++d)
                for (std::size_t k = 0; k < options.expansions_per_depth && !queues[d].empty() && !done; ++k) {
                    if (expansions == options.max_expansions) { done = true; break; }
                    std::size_t pick = 0;
                    for (std::size_t i = 1; i < queues[d].size(); ++i) {
                        const auto &a = queues[d][i], &b = queues[d][pick];
                        if (better(a.score, b.score, options.goal) || (a.score == b.score && a.serial < b.serial)) pick = i;
                    }
                    const Item parent = queues[d][pick];
                    queues[d].erase(queues[d].begin() + std::ptrdiff_t(pick));
                    --queued, ++expansions, progressed = true;
                    for (int m : moves) {
                        if (evaluations == options.max_nodes) { termination = cp::ChokudaiTermination::node_limit; done = true; break; }
                        const int v = parent.value + m;
                        const long long s = evaluate(v);
                        ++evaluations;
                        if (!best[d + 1] || better(s, best[d + 1]->second, options.goal)) best[d + 1] = std::pair{v, s};
                        deepest = std::max(deepest, d + 1);
                        if (d + 1 < options.max_depth) queues[d + 1].push_back({v, s, serial++}), ++queued;
                    }
                }
            if (!done && !progressed) termination = cp::ChokudaiTermination::exhausted, done = true;
        }
        CHECK(result.deepest == deepest && result.expansions == expansions && result.evaluations == evaluations);
        CHECK(result.queued == queued && result.termination == termination);
        CHECK(result.best_at_depth.size() == best.size());
        for (std::size_t d = 0; d < best.size(); ++d) {
            CHECK(bool(result.best_at_depth[d]) == bool(best[d]));
            if (best[d]) CHECK(result.best_at_depth[d]->state == best[d]->first && result.best_at_depth[d]->score == best[d]->second);
        }
        CHECK(result.reached_target() == (deepest == options.max_depth));
    }
}
} // namespace

int main() {
    undo_manager();
    without_replacement();
    bandit();
    neighborhood_weights();
    temperatures();
    tuning();
    tabu();
    beam_unique();
    chokudai();
    std::cout << checks << " random oracle checks passed\n";
}
