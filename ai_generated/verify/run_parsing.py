#!/usr/bin/env python3
"""Parsing: expression parser, DFA/NFA operations and regex to NFA (headers, docs, oracle test)."""
import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
# The parsing pages live with the E/X batch docs and examples.
DOCS = ['expression_parser', 'automata', 'regex_nfa']
# Standard headers a parsing header must include itself when it names these (no reliance on transitive includes).
STANDARD = {
    'algorithm': r'std::(min|max|sort|unique|max_element|fill|reverse|find)\b',
    'array': r'std::array\b',
    'climits': r'\b(INT_MAX|INT_MIN)\b',
    'cstddef': r'std::size_t\b',
    'cstdint': r'std::u?int(8|16|32|64)_t\b',
    'functional': r'std::function\b',
    'map': r'std::map\b',
    'numeric': r'std::(iota|accumulate)\b',
    'queue': r'std::queue\b',
    'stdexcept': r'std::(invalid_argument|out_of_range|length_error|logic_error|overflow_error)\b',
    'string': r'std::(string|to_string)\b(?!_view)',
    'string_view': r'std::string_view\b',
    'utility': r'std::(move|pair|swap)\b',
    'vector': r'std::vector\b',
}


def run(command, **kwargs):
    result = subprocess.run(command, text=True, capture_output=True, **kwargs)
    if result.returncode:
        raise RuntimeError(f'{shlex.join(map(str, command))}\n{result.stdout}{result.stderr}')
    return result.stdout


def check_includes(headers):
    """Each header includes the standard headers for the std:: names it uses."""
    for header in headers:
        text = (ROOT/header).read_text(encoding='utf-8')
        code = re.sub(r'//[^\n]*', '', text)
        for name, pattern in STANDARD.items():
            if re.search(pattern, code):
                assert f'#include <{name}>' in text, f'{header}: uses {pattern} without #include <{name}>'


def documented_examples():
    """Each doc's single cpp block must be its example; return (example, the output shown in the doc)."""
    pairs = []
    for name in DOCS:
        doc = ROOT/f'docs/search_parsing_extensions/{name}.md'
        text = doc.read_text(encoding='utf-8')
        assert f'documentation_of: //parsing/{name}.hpp' in text, name
        blocks = re.findall(r'```cpp\n(.*?)```', text, re.S)
        example = ROOT/f'examples/search_parsing_extensions/{name}.cpp'
        assert len(blocks) == 1 and blocks[0] == example.read_text(encoding='utf-8'), f'{name}: doc block differs from {example.name}'
        outputs = re.findall(r'^出力:\n\n```text\n(.*?)```', text, re.S | re.M)
        assert len(outputs) == 1, f'{name}: the doc must show the example output once'
        pairs.append((example, outputs[0]))
    return pairs


def check_links():
    """Local links in the parsing docs (outside code) must point at existing files."""
    count = 0
    for doc in [ROOT/'docs/parsing/README.md'] + [ROOT/f'docs/search_parsing_extensions/{name}.md' for name in DOCS]:
        prose = re.sub(r'`[^`\n]*`', '', re.sub(r'```.*?```', '', doc.read_text(encoding='utf-8'), flags=re.S))
        for target in re.findall(r'\]\(([^)\s]+)\)', prose):
            target = target.split('#')[0]
            if not target or re.match(r'[a-z]+:', target):
                continue
            assert (doc.parent/unquote(target)).exists(), (doc.name, target)
            count += 1
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compiler', default=os.environ.get('CXX', 'g++'))
    parser.add_argument('--sanitize', action='store_true')
    args = parser.parse_args()
    compiler = shlex.split(args.compiler)
    flags = ['-std=c++17', '-Wall', '-Wextra', '-Wpedantic', '-Werror', '-I', str(ROOT)]
    runtime = ['-O2', '-g'] if not args.sanitize else ['-O1', '-g', '-fsanitize=address,undefined', '-fno-omit-frame-pointer', '-fno-sanitize-recover=all', '-fno-pie', '-no-pie']
    headers = sorted(str(p.relative_to(ROOT)) for p in (ROOT/'parsing').glob('*.hpp'))
    for header in headers:
        for extra in [[], ['-DNDEBUG']]:
            run(compiler+flags+extra+['-fsyntax-only', '-x', 'c++', '-'], input=f'#include "{header}"\n#include "{header}"\nint main(){{}}\n')
    check_includes(headers)
    print(f'{len(headers)} standalone headers (debug/release) with their own standard includes passed', flush=True)
    print(f'{check_links()} local document links passed', flush=True)
    with tempfile.TemporaryDirectory(prefix='cp-parsing-') as directory:
        temp = Path(directory)

        def compile(source, suffix='', extra=()):
            binary = temp/(source.stem+suffix)
            run(compiler+flags+list(extra)+runtime+[str(source), '-o', str(binary)])
            return binary
        includes = ''.join(f'#include "{h}"\n' for h in reversed(headers))+'#include "dp_optimization/all.hpp"\n#include "string_algorithm/all.hpp"\n'
        (temp/'first.cpp').write_text(includes+'int first(){return int(cp::evaluate_integer_expression(cp::parse_expression("1+2"))!=3);}\n')
        (temp/'second.cpp').write_text('#include "parsing/regex_nfa.hpp"\n'+includes+'int first();int main(){return first()+!cp::regex_full_match(cp::regex_to_nfa("a*"),"aa");}\n')
        run(compiler+flags+runtime+[str(temp/'first.cpp'), str(temp/'second.cpp'), '-o', str(temp/'multi')])
        run([str(temp/'multi')])
        print('mixed includes and multiple TUs passed', flush=True)
        examples = documented_examples()
        for example, want in examples:
            actual = run([str(compile(example))])
            assert [line.rstrip() for line in actual.splitlines()] == want.splitlines(), (example.name, actual, want)
        print(f'{len(examples)} doc blocks equal their examples; {len(examples)} example outputs match the docs', flush=True)
        for suffix, extra in [('_debug', []), ('_release', ['-DNDEBUG'])]:
            print(f'{suffix[1:]}: '+run([str(compile(ROOT/'verify/parsing/random_test.cpp', suffix, extra))]), end='', flush=True)


if __name__ == '__main__':
    main()
