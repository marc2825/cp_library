#!/usr/bin/env python3
"""3.24: complete game trees, independent mex sets and product games, plus random oracle checks for all ten headers; no extra packages (omega_rational needs Boost headers)."""
import argparse
from functools import lru_cache
import os
from pathlib import Path
import random
import re
import shlex
import subprocess
import tempfile
from urllib.parse import unquote
ROOT=Path(__file__).resolve().parents[1]
# Each page's usage block must equal its example, and the example must print the page's 出力 block.
DOCS=[('game_theory/nim.md','game_theory/nim.cpp'),('game_theory/misere_nim.md','game_theory/misere_nim.cpp'),('game_theory/grundy.md','game_theory/grundy.cpp'),
 ('game_theory/dag_game.md','game_theory/dag_game.cpp'),('game_theory/nim_product.md','game_theory/nim_product.cpp'),('game_theory/periodic_grundy.md','game_theory/periodic_grundy.cpp'),
 ('game_theory/nimber.md','game_theory/nimber_b.cpp'),('game_theory/graph_game.md','game_theory/graph_game_b.cpp'),('game_theory/partizan_game.md','game_theory/partizan_game_b.cpp'),
 ('optimization_extensions/omega_rational.md','optimization_extensions/omega_rational.cpp')]
# Standard headers a header must include itself when it names these (no reliance on transitive includes).
STANDARD={
 'algorithm':r'std::(min|max|minmax|sort|stable_sort|unique|max_element|min_element|fill|reverse|find|find_if|lower_bound|upper_bound|nth_element|rotate|remove_if|all_of|any_of|none_of|count|count_if|equal|copy|partition|clamp|next_permutation|binary_search|merge|is_sorted|minmax_element)\b',
 'array':r'std::array\b','cmath':r'std::(sqrt|abs|fabs|atan2|hypot|acos|asin|cos|sin|fma|isfinite|isnan|nextafter|floor|ceil|round|ldexp|frexp|copysign|signbit|llround|trunc|pow|fmax|fmin)\b',
 'cstddef':r'std::(size_t|ptrdiff_t|nullptr_t)\b','cstdint':r'std::u?int(8|16|32|64)_t\b','functional':r'std::(function|less|greater|hash)\b','limits':r'std::numeric_limits\b',
 'map':r'std::(multi)?map\b','set':r'std::(multi)?set\b','unordered_map':r'std::unordered_map\b','unordered_set':r'std::unordered_set\b','numeric':r'std::(iota|accumulate|gcd|lcm|partial_sum)\b',
 'queue':r'std::(queue|priority_queue)\b','deque':r'std::deque\b','optional':r'std::(optional|nullopt)\b',
 'stdexcept':r'std::(invalid_argument|out_of_range|length_error|logic_error|overflow_error|domain_error|runtime_error)\b','string':r'std::(string|to_string)\b(?!_view)',
 'tuple':r'std::(tuple|tie|make_tuple)\b','utility':r'std::(move|pair|swap|make_pair|exchange|forward)\b','vector':r'std::vector\b','iterator':r'std::(prev|next|advance|distance|back_inserter)\b',
 'random':r'std::(mt19937(_64)?|uniform_int_distribution|uniform_real_distribution|shuffle)\b',
 'type_traits':r'std::(enable_if_t|enable_if|is_integral_v|is_same_v|is_signed_v|is_unsigned_v|is_floating_point_v|make_unsigned_t|common_type_t|decay_t)\b',
}
def run(command,**kwargs):
 r=subprocess.run(command,text=True,capture_output=True,**kwargs)
 if r.returncode:raise RuntimeError(f'{shlex.join(map(str,command))}\n{r.stdout}{r.stderr}')
 return r.stdout

def canonical(a):return tuple(sorted(x for x in a if x))
@lru_cache(None)
def tree(state,misere=False):
 if not state:return misere
 return any(not tree(canonical(state[:i]+(x,)+state[i+1:]),misere)for i,pile in enumerate(state)for x in range(pile))
def formula(a,misere=False):
 total=0
 for x in a:total^=x
 return sum(x==1 for x in a)%2==0 if misere and all(x<=1 for x in a)else total!=0

def grundy(moves):
 @lru_cache(None)
 def solve(v):
  options={solve(u)for u in moves[v]};g=0
  while g in options:g+=1
  return g
 return [solve(v)for v in range(len(moves))]
def product_game(moves):
 @lru_cache(None)
 def solve(state):return any(not solve(tuple(sorted(state[:i]+(u,)+state[i+1:])))for i,v in enumerate(state)for u in moves[v])
 return solve

def parse_move(tokens):return None if tokens==['NONE']else tuple(map(int,tokens))
def arbitrary_precision(binary):
 rng=random.Random(324024);cases=[]
 for i in range(520):
  large=i>=370;a=[rng.choice([0,1,2**64-1,1<<63,rng.getrandbits(64)])if large else rng.randrange(7)for _ in range(rng.randrange(7))]
  cases.append(('N '+str(len(a))+' '+' '.join(map(str,a)),('N',a,large)))
 for _ in range(280):
  a=[rng.choice([2**31-1,rng.randrange(90)])for _ in range(rng.randrange(80))];want=0
  while want in a:want+=1
  cases.append(('X '+str(len(a))+' '+' '.join(map(str,a)),('E',str(want))))
 for _ in range(220):
  n=rng.randrange(11);order=list(range(n));rng.shuffle(order);edges=[]
  for i in range(n):
   for j in range(i+1,n):
    if rng.randrange(4)==0:edges.extend([(order[i],order[j])]*(1+rng.randrange(2)))
  moves=[[]for _ in range(n)]
  for u,v in edges:moves[u].append(v)
  queries=[[rng.randrange(n)for _ in range(rng.randrange(4))]if n else []for _ in range(8)]
  cmd=f'D {n} {len(edges)} {len(queries)} '+' '.join(f'{u} {v}'for u,v in edges)+' '+' '.join(str(len(q))+' '+' '.join(map(str,q))for q in queries)
  cases.append((cmd,('D',moves,queries)))
 for command,want in [('S 2 1 -1','INVALID'),('S 1 -9223372036854775808','INVALID'),('X 2 0 -1','INVALID'),('D 1 1 0 0 0','INVALID'),('D 3 2 1 1 2 2 1 1 0','INVALID'),('D 1 1 0 0 1','RANGE'),('D 1 1 0 0 -1','RANGE'),('D 2 1 1 1 0 2 1 -1','RANGE')]:cases.append((command,('E',want)))
 actual=run([str(binary)],input='\n'.join(c[0]for c in cases)+'\n').splitlines();assert len(actual)==len(cases),(len(actual),len(cases))
 for i,(line,(command,spec))in enumerate(zip(actual,cases)):
  try:
   if spec[0]=='E':assert line==spec[1]
   elif spec[0]=='N':
    _,a,large=spec;normal,misere=line.split('|');sum_,win,*move=normal.split();total=0
    for x in a:total^=x
    assert int(sum_)==total
    for kind,tokens in [(False,[win]+move),(True,misere.split())]:
     want=formula(a,kind)if large else tree(canonical(a),kind);assert int(tokens[0])==want
     m=parse_move(tokens[1:]);assert bool(m)==(want and any(a))
     if m:
      pile,left,removed=m;assert 0<=pile<len(a)and 0<=left<a[pile]and removed==a[pile]-left;b=a.copy();b[pile]=left;assert not (formula(b,kind)if large else tree(canonical(b),kind))
   else:
    _,moves,queries=spec;parts=line.split('|');g=list(map(int,parts[0].split()));order=list(map(int,parts[1].split()));assert g==grundy(moves)and sorted(order)==list(range(len(moves)));rank={v:i for i,v in enumerate(order)};assert all(rank[u]<rank[v]for u,row in enumerate(moves)for v in row);oracle=product_game(moves);assert len(parts)==2+len(queries)
    for q,raw in zip(queries,parts[2:]):
     sum_,win,*tokens=raw.split();want=oracle(tuple(sorted(q)));total=0
     for v in q:total^=g[v]
     assert int(sum_)==total and int(win)==want;m=parse_move(tokens);assert bool(m)==want
     if m:
      component,u,v=m;assert 0<=component<len(q)and q[component]==u and v in moves[u];b=q.copy();b[component]=v;assert not oracle(tuple(sorted(b)))
  except AssertionError as e:raise AssertionError((i,command,line,spec))from e
 return len(cases)

def protocol(name,binary):
 rng=random.Random(324024)
 for trial in range(64):
  if name=='dag_game':
   k=rng.randrange(1,70);allowed=sorted(set(rng.randrange(1,k+1)for _ in range(1+rng.randrange(10))));win=[False]*(k+1)
   for v in range(1,k+1):win[v]=any(not win[v-x]for x in allowed if x<=v)
   actual=run([str(binary)],input=f'{len(allowed)} {k}\n'+' '.join(map(str,allowed))+'\n').strip();assert actual==('First'if win[k]else 'Second')
  else:
   data=[];expected=[]
   for _ in range(5):
    a=[rng.randrange(1,7 if name!='grundy'else 25)for _ in range(1+rng.randrange(6))];data.extend([str(len(a)),' '.join(map(str,a))])
    if name=='grundy':
     moves=[list(range(max(0,x-3),x))for x in range(max(a)+1)];g=grundy(moves);total=0
     for x in a:total^=g[x]
     win=total!=0
    else:win=tree(canonical(a),name=='misere_nim')
    expected.append(('First'if win else 'Second')if name=='misere_nim'else ('first'if win else 'second'))
   assert run([str(binary)],input='5\n'+'\n'.join(data)+'\n').split()==expected
 if name=='dag_game':assert run([str(binary)],input='1 100000\n1\n')=='Second\n'

def check_includes(headers):
 """Each header includes the standard headers for the std:: names it uses."""
 for header in headers:
  text=(ROOT/header).read_text(encoding='utf-8');code=re.sub(r'"(?:[^"\\\n]|\\.)*"','""',re.sub(r'//[^\n]*','',text))
  for name,pattern in STANDARD.items():
   if re.search(pattern,code):assert f'#include <{name}>' in text,f'{header}: uses {pattern} without #include <{name}>'

def same_lines(actual,shown):return [line.rstrip() for line in actual.splitlines()]==[line.rstrip() for line in shown.splitlines()]

def check_links():
 """Local links of the category docs and the visualization page resolve to files."""
 docs=[ROOT/'docs'/d for d,_ in DOCS]+[ROOT/p for p in ['docs/game_theory/README.md','docs/game_theory/references.md','visualizations/game_theory/index.html']]
 count=0
 for doc in docs:
  content=re.sub(r'```.*?```','',doc.read_text(encoding='utf-8'),flags=re.S)
  for pair in re.findall(r'\]\(([^)]+)\)|(?:href|src)="([^"]+)"',content):
   target=next(x for x in pair if x).split('#')[0]
   if not target or re.match(r'[a-z]+:',target):continue
   assert (doc.parent/unquote(target)).exists(),(doc,target);count+=1
 return count

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--compiler',default=os.environ.get('CXX','g++'));parser.add_argument('--sanitize',action='store_true');args=parser.parse_args();compiler=shlex.split(args.compiler)
 flags=['-std=c++17','-Wall','-Wextra','-Wpedantic','-Werror','-I',str(ROOT)];runtime=['-O2','-g']if not args.sanitize else ['-O1','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer','-fno-sanitize-recover=all','-fno-pie','-no-pie']
 headers=sorted(str(p.relative_to(ROOT))for p in (ROOT/'game_theory').rglob('*.hpp'))
 for header in headers:
  for extra in [[],['-DNDEBUG']]:run(compiler+flags+extra+['-fsyntax-only','-x','c++','-'],input=f'#include "{header}"\n#include "{header}"\nint main(){{}}\n')
 for invalid in ['std::vector<bool>{true}','std::vector<double>{1.0}']:
  rejected=subprocess.run(compiler+flags+['-fsyntax-only','-x','c++','-'],input=f'#include "game_theory/nim.hpp"\nint main(){{cp::nim_sum({invalid});}}\n',text=True,capture_output=True);assert rejected.returncode and 'Nim needs integer piles'in rejected.stderr
 check_includes(headers)
 print(f'{len(headers)} standalone headers (debug/release) with their own standard includes, bool/real pile compile-time rejection passed',flush=True)
 print(f'{check_links()} local document links passed',flush=True)
 with tempfile.TemporaryDirectory(prefix='cp-game-theory-')as directory:
  temp=Path(directory)
  def compile(source,suffix='',extra=()):
   binary=temp/(source.stem+suffix);run(compiler+flags+list(extra)+runtime+[str(source),'-o',str(binary)]);return binary
  includes=''.join(f'#include "{h}"\n'for h in reversed(headers))+'#include "graph_basic/all.hpp"\n#include "combinatorial_optimization/all.hpp"\n'
  (temp/'one.cpp').write_text(includes+'int one(){return cp::DAGGame().size();}\n');(temp/'two.cpp').write_text('#include "graph_basic/all.hpp"\n'+includes+'int one();int main(){return one();}\n');run(compiler+flags+runtime+[str(temp/'one.cpp'),str(temp/'two.cpp'),'-o',str(temp/'multi')]);run([str(temp/'multi')])
  for doc,example in DOCS:
   text=(ROOT/'docs'/doc).read_text(encoding='utf-8');source=ROOT/'examples'/example
   assert re.search(r'```cpp\n(.*?)```',text,re.S).group(1)==source.read_text(encoding='utf-8'),(doc,'usage block differs from',example)
   shown=re.search(r'\n出力:\n\n```text\n(.*?)```',text,re.S);assert shown,(doc,'no 出力 block')
   got=run([str(compile(source))]);assert same_lines(got,shown.group(1)),(doc,got,shown.group(1))
  for source in sorted((ROOT/'verify/game_theory').glob('*.test.cpp')):protocol(source.name.removesuffix('.test.cpp'),compile(source))
  print(f'mixed includes, multiple TUs, {len(DOCS)} doc usage blocks equal their examples and print the shown output, 4 judge wrappers / 256 inputs and 100000-stone protocol passed',flush=True)
  for suffix,extra in [('_debug',[]),('_release',['-DNDEBUG'])]:
   count=arbitrary_precision(compile(ROOT/'verify/game_theory/query_driver.cpp',suffix,extra));print(f'{suffix[1:]}: {count} independent Python game/64-bit/mex/DAG cases passed',flush=True)
   print(run([str(compile(ROOT/'verify/game_theory/unit_test.cpp',suffix,extra))]),end='',flush=True)
   print(f'{suffix[1:]}: '+run([str(compile(ROOT/'verify/game_theory/random_test.cpp',suffix,extra))]),end='',flush=True)
if __name__=='__main__':main()
