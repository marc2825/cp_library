"""Shared check: each header includes the standard headers for the std:: names it uses (no reliance on transitive includes).

Used by the reviewed runners (issue #3). The table lists the names the library actually uses; comments are ignored.
"""
import re
from pathlib import Path

STANDARD = {
    'algorithm': r'std::(min|max|minmax|min_element|max_element|swap_ranges|copy|copy_n|fill|fill_n|reverse|rotate|sort|stable_sort|nth_element|partial_sort|unique|lower_bound|upper_bound|equal_range|binary_search|find|find_if|count|count_if|equal|all_of|any_of|none_of|remove|remove_if|transform|merge|next_permutation|prev_permutation|clamp|mismatch|lexicographical_compare|is_sorted|max_element|for_each|generate|shuffle)\b',
    'array': r'std::array\b',
    'bitset': r'std::bitset\b',
    'cassert': r'(?<![A-Za-z_])assert\s*\(',
    'climits': r'\b(INT_MAX|INT_MIN|LLONG_MAX|LLONG_MIN|UINT_MAX|ULLONG_MAX|CHAR_BIT)\b',
    'cmath': r'std::(abs|fabs|sqrt|cbrt|pow|exp|log|log2|log10|sin|cos|tan|atan|atan2|acos|asin|hypot|floor|ceil|round|llround|lround|isfinite|isnan|isinf|fmod|nextafter|signbit)\b',
    'complex': r'std::(complex|polar|conj|arg|norm)\b',
    'cstddef': r'std::(size_t|ptrdiff_t|nullptr_t|byte)\b',
    'cstdint': r'std::u?int(8|16|32|64)_t\b|std::u?intmax_t\b',
    'deque': r'std::deque\b',
    'functional': r'std::(function|less|greater|hash|reference_wrapper|ref|cref|invoke|plus|multiplies)\b',
    'iterator': r'std::(prev|next|advance|distance|back_inserter|begin|end|rbegin|rend|make_reverse_iterator)\b',
    'limits': r'std::numeric_limits\b',
    'map': r'std::(map|multimap)\b',
    'memory': r'std::(unique_ptr|shared_ptr|make_unique|make_shared|addressof)\b',
    'numeric': r'std::(iota|accumulate|gcd|lcm|inner_product|partial_sum|adjacent_difference|reduce|exclusive_scan|inclusive_scan)\b',
    'optional': r'std::(optional|nullopt|make_optional)\b',
    'queue': r'std::(queue|priority_queue)\b',
    'random': r'std::(mt19937|mt19937_64|uniform_int_distribution|uniform_real_distribution|random_device|minstd_rand|normal_distribution|bernoulli_distribution|discrete_distribution|default_random_engine)\b',
    'set': r'std::(set|multiset)\b',
    'stack': r'std::stack\b',
    'stdexcept': r'std::(invalid_argument|domain_error|length_error|out_of_range|logic_error|overflow_error|underflow_error|runtime_error|range_error)\b',
    'string': r'std::(string|to_string|stoi|stol|stoll|stoull|getline)\b(?!_view)',
    'string_view': r'std::string_view\b',
    'tuple': r'std::(tie|tuple|make_tuple|get<|apply)\b',
    'type_traits': r'std::(is_same_v|is_same|is_integral_v|is_integral|is_signed_v|is_unsigned_v|is_floating_point_v|is_arithmetic_v|enable_if_t|enable_if|conditional_t|make_unsigned_t|make_signed_t|decay_t|remove_cv_t|remove_reference_t|common_type_t|invoke_result_t|is_trivially_copyable_v|integral_constant|true_type|false_type|void_t)\b',
    'unordered_map': r'std::unordered_map\b',
    'unordered_set': r'std::unordered_set\b',
    'utility': r'std::(move|pair|make_pair|swap|exchange|forward|declval|as_const|index_sequence|make_index_sequence)\b',
    'vector': r'std::vector\b',
}
# The standard also declares std::begin/std::end in the container headers ([iterator.range]); every other name must come
# from its own header (std::swap is in <utility> since C++11, not only <algorithm>).
ALSO = {'iterator': ('vector', 'array', 'string', 'string_view', 'deque', 'map', 'set')}


def missing_includes(root, headers):
    """[(header, standard header, the matched name)] for every gap."""
    gaps = []
    for header in headers:
        text = (Path(root)/header).read_text(encoding='utf-8')
        code = re.sub(r'//[^\n]*', '', re.sub(r'/\*.*?\*/', '', text, flags=re.S))
        code = re.sub(r'"(?:\\.|[^"\\\n])*"', '""', code)  # string literals
        included = set(re.findall(r'#include\s*<([a-z_]+)>', text))
        for name, pattern in STANDARD.items():
            found = re.search(pattern, code)
            if found and name not in included and not (name in ALSO and included & set(ALSO[name]) and found.group(0).split('::')[1] in ('begin', 'end', 'rbegin', 'rend')):
                gaps.append((header, name, found.group(0)))
    return gaps


def check_includes(root, headers):
    gaps = missing_includes(root, headers)
    assert not gaps, 'missing standard includes:\n' + '\n'.join(f'  {h}: {name} for {what}' for h, name, what in gaps)
    return len(headers)
