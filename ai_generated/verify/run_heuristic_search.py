#!/usr/bin/env python3
"""3.25: deterministic RNG, exact integer ranges, independent search simulations,
own standard includes, documented usage/output and local links of all 22 heuristic_search pages."""
import argparse
import math
import os
from pathlib import Path
import random
import re
import shlex
import subprocess
import tempfile
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
# Every documented heuristic_search header: (doc, example). The usage block must equal the example,
# and the example must print the doc's 出力 block.
DOCS = [(f'heuristic_search/{name}.md', f'heuristic_search/{example}.cpp') for name, example in [
    ('random', 'random'), ('timer', 'timer'), ('simulated_annealing', 'simulated_annealing'), ('beam_search', 'beam_search'),
    ('local_search', 'local_search'), ('zobrist_hash', 'zobrist_hash'), ('tabu_search', 'tabu_search'),
    ('beam_search_unique', 'beam_search_unique'), ('incremental_score', 'incremental_score'), ('multi_start_sa', 'multi_start_sa_b'),
    ('temperature_control', 'temperature_control_b'), ('parameter_tuning', 'parameter_tuning_b'),
    ('multi_armed_bandit', 'multi_armed_bandit_b'), ('neighborhood_manager', 'neighborhood_manager_b')]]
DOCS += [(f'search_parsing_extensions/{name}.md', f'search_parsing_extensions/{name}.cpp') for name in [
    'undo_manager', 'index_set', 'tsp_neighborhood', 'fast_annealing_acceptance', 'delta_beam_search', 'chokudai_search',
    'parallel_search', 'distribution_sampling']]
# Standard headers a header must include itself when it names these (no reliance on transitive includes).
STANDARD = {
    'algorithm': r'std::(min|max|minmax|sort|stable_sort|unique|max_element|min_element|fill|reverse|find|find_if|lower_bound|upper_bound|nth_element|rotate|remove_if|all_of|any_of|none_of|count|count_if|equal|copy|partition|clamp|next_permutation|binary_search|merge|is_sorted|minmax_element|iter_swap)\b',
    'array': r'std::array\b',
    'atomic': r'std::atomic\b',
    'chrono': r'std::chrono\b',
    'cmath': r'std::(sqrt|abs|fabs|atan2|hypot|acos|asin|cos|sin|fma|isfinite|isnan|isinf|nextafter|floor|ceil|round|ldexp|frexp|copysign|signbit|llround|trunc|pow|fmax|fmin|exp|expm1|log|log1p)\b',
    'cstddef': r'std::(size_t|ptrdiff_t|nullptr_t)\b', 'cstdint': r'std::u?int(8|16|32|64)_t\b',
    'deque': r'std::deque\b',
    'exception': r'std::(current_exception|exception_ptr|rethrow_exception)\b',
    'functional': r'std::(function|less|greater|hash|equal_to)\b',
    'iterator': r'std::(prev|next|advance|distance|back_inserter|iterator_traits)\b',
    'limits': r'std::numeric_limits\b', 'map': r'std::(multi)?map\b', 'memory': r'std::(make_unique|unique_ptr|shared_ptr|make_shared)\b',
    'mutex': r'std::(mutex|lock_guard|unique_lock)\b', 'numeric': r'std::(iota|accumulate|gcd|lcm|partial_sum)\b',
    'optional': r'std::(optional|nullopt)\b', 'queue': r'std::(queue|priority_queue)\b', 'set': r'std::(multi)?set\b',
    'stdexcept': r'std::(invalid_argument|out_of_range|length_error|logic_error|overflow_error|domain_error|runtime_error)\b',
    'string': r'std::(string|to_string)\b(?!_view)', 'thread': r'std::thread\b', 'tuple': r'std::(tuple|tie|make_tuple)\b',
    'type_traits': r'std::(enable_if_t|enable_if|is_integral_v|is_same_v|is_signed_v|is_unsigned_v|is_floating_point_v|is_arithmetic_v|make_unsigned_t|common_type_t|decay_t|invoke_result_t|is_nothrow_invocable_v|is_nothrow_swappable_v)\b',
    'unordered_map': r'std::unordered_map\b', 'unordered_set': r'std::unordered_set\b',
    'utility': r'std::(move|pair|swap|make_pair|exchange|forward|as_const)\b', 'vector': r'std::vector\b',
}

def run(command, **kwargs):
    result = subprocess.run(command, text=True, capture_output=True, **kwargs)
    if result.returncode:
        raise RuntimeError(f'{shlex.join(map(str, command))}\n{result.stdout}{result.stderr}')
    return result.stdout

class SplitMix:
    def __init__(self, seed): self.state = seed
    def raw(self):
        mask = 2**64-1
        self.state = (self.state + 0x9e3779b97f4a7c15) & mask
        z = self.state
        z = ((z ^ (z >> 30)) * 0xbf58476d1ce4e5b9) & mask
        z = ((z ^ (z >> 27)) * 0x94d049bb133111eb) & mask
        return z ^ (z >> 31)
    def uniform(self, bound):
        threshold = 2**64 % bound
        while True:
            value = self.raw()
            if value >= threshold: return value % bound
    def integer(self, lo, hi):
        span = hi-lo+1
        return lo + (self.raw() if span == 2**64 else self.uniform(span))
    def real(self): return (self.raw() >> 11) / 2**53

def independent(binary):
    rng = random.Random(325025)
    cases = []
    for i in range(450):
        seed = rng.getrandbits(64)
        kind = 'RUIX'[i % 4]
        oracle = SplitMix(seed)
        if kind == 'R':
            command = f'R {seed} 24'; want = [oracle.raw() for _ in range(24)]
        elif kind == 'U':
            bound = rng.choice([1, 3, 7, 2**63, 2**63+1, 2**64-1, rng.randrange(1,2**64)])
            command = f'U {seed} {bound} 24'; want = [oracle.uniform(bound) for _ in range(24)]
        else:
            low, high = (-2**63, 2**63-1) if kind == 'I' else (0,2**64-1)
            if i % 7:
                lo, hi = sorted([rng.randint(low, high), rng.randint(low, high)])
            else: lo, hi = low, high
            command = f'{kind} {seed} {lo} {hi} 24'; want = [oracle.integer(lo,hi) for _ in range(24)]
        cases.append((command, want))
    for i in range(700):
        n = rng.randrange(1,16); start = rng.randrange(n); goal = rng.randrange(2)
        scores = [rng.choice([-2**63, 2**63-1, 2**63-2, rng.randint(-100,100)]) for _ in range(n)]
        graph = [[rng.randrange(n) for _ in range(rng.randrange(7))] for _ in range(n)]
        cap = rng.randrange(12); width_or_mode = rng.randrange(1,9) if i % 2 else rng.randrange(2)
        kind = 'B' if i % 2 else 'L'
        command = f'{kind} {n} {start} {goal} {width_or_mode} {cap} ' + ' '.join(map(str,scores))
        command += ' ' + ' '.join(str(len(row))+' '+' '.join(map(str,row)) for row in graph)
        better = (lambda a,b: a>b) if goal else (lambda a,b: a<b)
        if kind == 'L':
            current = start; scans = accepted = 0; evaluations = 1; termination = 0
            for _ in range(cap):
                chosen = current
                for child in graph[current]:
                    evaluations += 1
                    if better(scores[child],scores[chosen]):
                        chosen = child
                        if width_or_mode == 0: break
                scans += 1
                if chosen == current: termination = 2; break
                current = chosen; accepted += 1
            want = [current, scans, evaluations, accepted, termination]
        else:
            frontier = [start]; depth = 0; evaluations = 1; termination = 1
            for _ in range(cap):
                children = [child for parent in frontier for child in graph[parent]]
                evaluations += len(children)
                if not children: termination = 3; break
                frontier = sorted(children,key=lambda x:scores[x],reverse=bool(goal))[:width_or_mode]
                depth += 1
            want = [depth, evaluations, termination, len(frontier), *frontier]
        cases.append((command,want))
    for i in range(400):
        n = rng.randrange(1,16); start = rng.randrange(n); goal = rng.randrange(2); cap = rng.randrange(60)
        cooling = rng.randrange(2); seed = rng.getrandbits(64); oracle = SplitMix(seed)
        scores = [rng.randint(-100,100) for _ in range(n)]
        proposals = [rng.randrange(n) for _ in range(cap)]
        command = f'S {n} {start} {goal} {cap} 12 0.125 {cooling} {seed} ' + ' '.join(map(str,scores+proposals))
        current = best = start; accepted = 0
        for step, candidate in enumerate(proposals):
            progress = step/(cap-1) if cap > 1 else 0
            temperature = 12*(1-progress)+0.125*progress if cooling else 12*(0.125/12)**progress
            gain = (scores[candidate]-scores[current])*(1 if goal else -1)
            if gain >= 0 or oracle.real() < math.exp(gain/temperature):
                current = candidate; accepted += 1
                if (scores[current]-scores[best])*(1 if goal else -1) > 0: best = current
        cases.append((command, [best,current,cap,cap+1,accepted,0]))
    lines = run([str(binary)], input='\n'.join(command for command,_ in cases)+'\n').splitlines()
    assert len(lines) == len(cases)
    for line,(command,want) in zip(lines,cases):
        actual = list(map(int,line.split()))
        assert actual == want, (command,actual,want)
    return len(cases)

def check_includes(headers):
    """Each header includes the standard headers for the std:: names it uses."""
    for header in headers:
        text = (ROOT/header).read_text(encoding='utf-8')
        code = re.sub(r'"(?:[^"\\\n]|\\.)*"', '""', re.sub(r'//[^\n]*', '', text))
        for name, pattern in STANDARD.items():
            if re.search(pattern, code):
                assert f'#include <{name}>' in text, f'{header}: uses {pattern} without #include <{name}>'

def same_lines(actual, shown): return [line.rstrip() for line in actual.splitlines()] == [line.rstrip() for line in shown.splitlines()]

def check_links():
    """Local links of the 22 pages, the category index/references and the visualization page resolve to files."""
    docs = [ROOT/'docs'/doc for doc, _ in DOCS] + [ROOT/p for p in ['docs/heuristic_search/README.md', 'docs/heuristic_search/references.md',
                                                                  'visualizations/heuristic_search/index.html']]
    count = 0
    for doc in docs:
        content = re.sub(r'```.*?```', '', doc.read_text(encoding='utf-8'), flags=re.S)
        for pair in re.findall(r'\]\(([^)]+)\)|(?:href|src)="([^"]+)"', content):
            target = next(x for x in pair if x).split('#')[0]
            if not target or re.match(r'[a-z]+:', target): continue
            assert (doc.parent/unquote(target)).exists(), (doc, target); count += 1
    return count

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compiler', default=os.environ.get('CXX','g++'))
    parser.add_argument('--sanitize', action='store_true')
    args = parser.parse_args(); compiler = shlex.split(args.compiler)
    flags = ['-std=c++17','-Wall','-Wextra','-Wpedantic','-Werror','-I',str(ROOT)]
    runtime = ['-O2','-g'] if not args.sanitize else ['-O1','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer','-fno-sanitize-recover=all','-fno-pie','-no-pie']
    headers = sorted(str(p.relative_to(ROOT)) for p in (ROOT/'heuristic_search').rglob('*.hpp'))
    for header in headers:
        for extra in [[],['-DNDEBUG']]:
            run(compiler+flags+extra+['-fsyntax-only','-x','c++','-'],input=f'#include "{header}"\n#include "{header}"\nint main(){{}}\n')
    for source, message in [
        ('cp::Random r; r.integer(true,false);','Random::integer needs'),
        ('cp::Random r; r.integer(0.0,1.0);','Random::integer needs'),
        ('cp::local_search(0,[](int){return true;},[](int){return std::vector<int>{};});','Search needs a numeric score'),
    ]:
        rejected = subprocess.run(compiler+flags+['-fsyntax-only','-x','c++','-'],input='#include "heuristic_search/all.hpp"\nint main(){'+source+'}\n',text=True,capture_output=True)
        assert rejected.returncode and message in rejected.stderr
    check_includes(headers)
    print(f'{len(headers)} standalone/repeated headers (debug/release) with their own standard includes, invalid types rejected',flush=True)
    print(f'{check_links()} local document links passed',flush=True)
    with tempfile.TemporaryDirectory(prefix='cp-heuristic-search-') as directory:
        temp = Path(directory)
        def compile(source, suffix='', extra=()):
            binary = temp/(source.stem+suffix)
            run(compiler+flags+list(extra)+runtime+[str(source),'-o',str(binary)])
            return binary
        includes = ''.join(f'#include "{h}"\n' for h in reversed(headers))
        includes += '#include "game_theory/all.hpp"\n#include "combinatorial_optimization/all.hpp"\n#include "string_algorithm/all.hpp"\n'
        (temp/'one.cpp').write_text(includes+'int one(){return cp::Random::min();}\n')
        (temp/'two.cpp').write_text('#include "game_theory/all.hpp"\n'+includes+'int one();int main(){return one();}\n')
        run(compiler+flags+runtime+[str(temp/'one.cpp'),str(temp/'two.cpp'),'-o',str(temp/'multi')]);run([str(temp/'multi')])
        for doc, example in DOCS:
            text = (ROOT/'docs'/doc).read_text(encoding='utf-8'); source = ROOT/'examples'/example
            assert re.search(r'```cpp\n(.*?)```', text, re.S).group(1) == source.read_text(encoding='utf-8'), (doc, 'usage block differs from', example)
            shown = re.search(r'\n出力:\n\n```text\n(.*?)```', text, re.S); assert shown, (doc, 'no 出力 block')
            actual = run([str(compile(source))]); assert same_lines(actual, shown.group(1)), (doc, actual, shown.group(1))
        print(f'mixed/reversed includes, multiple TUs, {len(DOCS)} doc usage blocks equal their examples and print the shown output',flush=True)
        for suffix,extra in [('_debug',[]),('_release',['-DNDEBUG'])]:
            count = independent(compile(ROOT/'verify/heuristic_search/query_driver.cpp',suffix,extra))
            print(f'{suffix[1:]}: {count} independent Python RNG/full-64-bit/search cases passed',flush=True)
            print(run([str(compile(ROOT/'verify/heuristic_search/unit_test.cpp',suffix,extra))]),end='',flush=True)
            print(f'{suffix[1:]}: '+run([str(compile(ROOT/'verify/heuristic_search/random_test.cpp',suffix,extra))]),end='',flush=True)

if __name__ == '__main__': main()
