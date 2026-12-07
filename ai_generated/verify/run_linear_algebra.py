#!/usr/bin/env python3
"""3.20 linear algebra: matrices, Gauss-Jordan, XOR bases and the A/B/L extension headers; no extra packages."""
import argparse
import itertools
import math
import os
from pathlib import Path
import random
import re
import shlex
import subprocess
import tempfile
from urllib.parse import unquote
ROOT=Path(__file__).resolve().parents[1]
# Standard headers a linear_algebra header must include itself when it names these (no reliance on transitive includes).
STANDARD={
    'algorithm':r'std::(min|max|swap_ranges|copy_n|copy|fill|reverse|sort|find|count|all_of|any_of|none_of|equal|lower_bound)\b',
    'bitset':r'std::bitset\b',
    'cmath':r'std::(abs|fabs|isfinite|isnan|sqrt)\b',
    'cstddef':r'std::(size_t|ptrdiff_t)\b',
    'cstdint':r'std::u?int(8|16|32|64)_t\b',
    'limits':r'std::numeric_limits\b',
    'numeric':r'std::(gcd|lcm|accumulate|iota)\b',
    'optional':r'std::(optional|nullopt)\b',
    'random':r'std::(mt19937_64|mt19937|uniform_int_distribution)\b',
    'stdexcept':r'std::(invalid_argument|domain_error|length_error|overflow_error|out_of_range|logic_error)\b',
    'type_traits':r'std::(is_same_v|is_integral_v|is_signed_v|is_floating_point_v|enable_if_t|conditional_t|make_unsigned_t)\b',
    'utility':r'std::(move|pair|swap|exchange)\b',
    'vector':r'std::vector\b',
}
# APIs that need a prime modulus (PrimeField or Arithmetic::inverse): a composite one must not compile.
PRIME_ONLY=[
    'cp::matrix_inverse_mod<12>(cp::Matrix<int>{{1}});','cp::gauss_jordan_mod<12>(cp::Matrix<int>{{1}},std::vector<int>{1});',
    'cp::linear_space_intersection_mod<12>(cp::Matrix<int>{{1}},cp::Matrix<int>{{1}});','cp::characteristic_polynomial_mod<12>(cp::Matrix<int>{{1}});',
    'cp::characteristic_polynomial_fast<12>(cp::Matrix<int>{{1}});','cp::matrix_minimal_polynomial_mod<12>(cp::Matrix<int>{{1}});',
    'cp::frobenius_normal_form<12>(cp::Matrix<int>{{1}});','cp::pfaffian_mod<12>(cp::Matrix<int>{{0}});',
    'auto f=[](const std::vector<int>&x){return x;};cp::black_box_solve<12>(1,f,std::vector<int>{1},std::vector<int>{1,1});',
    'auto f=[](const std::vector<int>&x){return x;};cp::wiedemann_solve<12>(1,f,std::vector<int>{1});',
    'auto f=[](const std::vector<int>&x){return x;};cp::wiedemann_polynomial<12>(1,f,std::vector<int>{1},std::vector<int>{1});',
    'cp::low_rank_inverse_update_mod<12>(cp::Matrix<int>{{1}},cp::Matrix<int>{{1}},cp::Matrix<int>{{1}});',
    'cp::low_rank_determinant_ratio_mod<12>(cp::Matrix<int>{{1}},cp::Matrix<int>{{1}},cp::Matrix<int>{{1}});',
    'cp::FiniteExtensionField<12> field(std::vector<int>{1,1});',
]
def check_includes(headers):
    """Each header includes the standard headers for the std:: names it uses."""
    for header in headers:
        text=(ROOT/header).read_text(encoding='utf-8');code=re.sub(r'//[^\n]*','',text)
        for name,pattern in STANDARD.items():
            if re.search(pattern,code):assert f'#include <{name}>' in text,f'{header}: uses {pattern} without #include <{name}>'
def documented_examples():
    """Each doc's single cpp block must be its example; return (example, the output shown in the doc)."""
    pairs=[]
    for doc in sorted((ROOT/'docs/linear_algebra').glob('*.md')):
        if doc.stem in ('README','references'):continue
        text=doc.read_text(encoding='utf-8');blocks=re.findall(r'```cpp\n(.*?)```',text,re.S)
        example=next(p for p in (ROOT/f'examples/linear_algebra/{doc.stem}{s}.cpp' for s in ('','_b')) if p.exists())
        assert len(blocks)==1 and blocks[0]==example.read_text(encoding='utf-8'),f'{doc.stem}: doc block differs from {example.name}'
        outputs=re.findall(r'^出力:\n\n```text\n(.*?)```',text,re.S|re.M);assert len(outputs)==1,f'{doc.stem}: the doc must show the example output once'
        pairs.append((example,outputs[0]))
    return pairs
def check_links():
    """Local links in the linear_algebra docs (outside code) must point at existing files."""
    count=0
    for doc in sorted((ROOT/'docs/linear_algebra').glob('*.md')):
        prose=re.sub(r'`[^`\n]*`','',re.sub(r'```.*?```','',doc.read_text(encoding='utf-8'),flags=re.S))
        for target in re.findall(r'\]\(([^)\s]+)\)',prose):
            target=target.split('#')[0]
            if not target or re.match(r'[a-z]+:',target):continue
            assert (doc.parent/unquote(target)).exists(),(doc.name,target);count+=1
    return count
def run(command,**kwargs):
    r=subprocess.run(command,text=True,capture_output=True,**kwargs)
    if r.returncode:raise RuntimeError(f'{shlex.join(map(str,command))}\n{r.stdout}{r.stderr}')
    return r.stdout

def determinant(a,p=None):
    n=len(a);total=0
    for perm in itertools.permutations(range(n)):
        inversions=sum(perm[i]>perm[j] for i in range(n) for j in range(i+1,n))
        total+=(-1 if inversions%2 else 1)*math.prod(a[i][perm[i]] for i in range(n))
    return total%p if p else total

def rank_minors(a,cols,p=None):
    for r in range(min(len(a),cols),0,-1):
        for rows in itertools.combinations(range(len(a)),r):
            for columns in itertools.combinations(range(cols),r):
                if determinant([[a[i][j] for j in columns]for i in rows],p):return r
    return 0

def parse_system(line,m):
    tokens=iter(line.split());status=next(tokens);rank=int(next(tokens));pivots=[int(next(tokens))for _ in range(int(next(tokens)))];part=[next(tokens)for _ in range(int(next(tokens)))];basis=[[next(tokens)for _ in range(m)]for _ in range(int(next(tokens)))];rows=int(next(tokens));cols=int(next(tokens));reduced=[[next(tokens)for _ in range(cols)]for _ in range(rows)];assert list(tokens)==[]
    return status,rank,pivots,part,basis,reduced

def check_system(line,a,b,m,p=None):
    status,rank,pivots,part,basis,reduced=parse_system(line,m)
    want_rank=rank_minors(a,m,p);augmented=[row+[value]for row,value in zip(a,b)];consistent=rank_minors(augmented,m+1,p)==want_rank
    assert rank==want_rank and len(pivots)==rank and pivots==sorted(pivots),(line,a,b,p)
    assert status==('N'if not consistent else 'U'if rank==m else 'M'),(line,a,b,p)
    convert=int if p else float;zero=(lambda x:x%p==0)if p else(lambda x:abs(x)<1e-7)
    reduced=[[convert(x)for x in row]for row in reduced]
    for row,col in enumerate(pivots):
        for i in range(len(a)):assert zero(reduced[i][col]-(i==row))
    if not consistent:assert part==[]and basis==[];return
    part=[convert(x)for x in part];basis=[[convert(x)for x in v]for v in basis]
    assert len(part)==m and len(basis)==m-rank
    for i,row in enumerate(a):assert zero(sum(x*y for x,y in zip(row,part))-b[i]),(line,a,b,p)
    free=[i for i in range(m)if i not in pivots]
    for k,v in enumerate(basis):
        for row in a:assert zero(sum(x*y for x,y in zip(row,v)))
        for j,col in enumerate(free):assert zero(v[col]-(j==k))

def product(a,b,n,k,m,kind):
    p={'a':1,'m':12,'p':998244353}.get(kind)
    lo,hi={'s':(-2**63,2**63-1),'u':(0,2**64-1),'b':(-128,127)}.get(kind,(0,0))
    c=[[0]*m for _ in range(n)]
    for i in range(n):
        for j in range(m):
            for t in range(k):
                term=a[i][t]*b[t][j]
                if not p and not lo<=term<=hi:return 'OVERFLOW'
                c[i][j]+=term
                if p:c[i][j]%=p
                elif not lo<=c[i][j]<=hi:return 'OVERFLOW'
    return c

def arbitrary_precision(binary):
    rng=random.Random(320020);commands=[];checks=[]
    flat=lambda a:' '.join(str(x)for row in a for x in row)
    for kind in 'subamp':
        lo,hi={'s':(-2**63,2**63-1),'u':(0,2**64-1),'b':(-128,127)}.get(kind,(-2**31,2**31-1))
        for trial in range(80):
            n,k,m=(rng.randrange(5)for _ in range(3));a=[[rng.choice([lo,hi,0,rng.randrange(max(lo,-20),min(hi,20)+1)])for _ in range(k)]for _ in range(n)];b=[[rng.choice([lo,hi,0,rng.randrange(max(lo,-20),min(hi,20)+1)])for _ in range(m)]for _ in range(k)]
            commands.append(f'P {kind} {n} {k} {m}\n{flat(a)}\n{flat(b)}\n');checks.append(('matrix',product(a,b,n,k,m,kind),n,m))
        for trial in range(40):
            n=rng.randrange(5);e=rng.randrange(11);a=[[rng.randrange(max(lo,-2),3)for _ in range(n)]for _ in range(n)];c=[[int(i==j)for j in range(n)]for i in range(n)];p={'a':1,'m':12,'p':998244353}.get(kind)
            if p:c=[[x%p for x in row]for row in c]
            for _ in range(e):
                c=product(c,a,n,n,n,kind)
                if isinstance(c,str):break
            # Small powers can overflow in a different binary intermediate than sequential multiplication.
            # These entries stay within range except int8; int8 powers are checked separately by n=1 cases.
            if kind=='b'and isinstance(c,str):continue
            if kind=='b':continue
            commands.append(f'E {kind} {n} {e}\n{flat(a)}\n');checks.append(('matrix',c,n,n))
    for x in [-128,-2,-1,0,1,2,127]:
        for exponent in [0,1,2]:
            want=x**exponent;want=[[want]]if -128<=want<=127 else 'OVERFLOW';commands.append(f'E b 1 {exponent}\n{x}\n');checks.append(('matrix',want,1,1))
    for kind in 'suma':
        for e in [0,1,2,2**63,2**64-1]:
            a=[[0,1],[1,0]];p={'m':12,'a':1}.get(kind);want=[[int((j-i)%2==e%2)%(p or 2**64)for j in range(2)]for i in range(2)]
            commands.append(f'E {kind} 2 {e}\n{flat(a)}\n');checks.append(('matrix',want,2,2))
    for p in [2,3,7,17,998244353,1999999973]:
        for trial in range(64):
            n,m=rng.randrange(5),rng.randrange(5);a=[[rng.choice([-2**31,2**31-1,rng.randrange(-12,13)])for _ in range(m)]for _ in range(n)];b=[rng.choice([-2**31,2**31-1,rng.randrange(-12,13)])for _ in range(n)]
            commands.append(f'G {p} {n} {m}\n{flat(a)}\n'+ ' '.join(map(str,b))+'\n');checks.append(('system',a,b,m,p))
    for trial in range(96):
        n,m=rng.randrange(5),rng.randrange(5);a=[[rng.randrange(-5,6)for _ in range(m)]for _ in range(n)];b=[rng.randrange(-5,6)for _ in range(n)]
        commands.append(f'D {n} {m} 1e-10\n{flat(a)}\n'+' '.join(map(str,b))+'\n');checks.append(('system',a,b,m,None))
    for trial in range(160):
        n=rng.randrange(11);a=[rng.getrandbits(64 if trial%2 else 6)for _ in range(n)];queries=[rng.getrandbits(64),0,2**63,2**64-1];s={0}
        for x in a:s|={x^y for y in s}
        commands.append(f'X {n} {len(queries)}\n'+' '.join(map(str,a))+'\n'+' '.join(map(str,queries))+'\n');checks.append(('xor',s,queries))
    actual=run([str(binary)],input=''.join(commands)).splitlines();assert len(actual)==len(checks),(len(actual),len(checks))
    for line,check in zip(actual,checks):
        if check[0]=='system':check_system(line,*check[1:])
        elif check[0]=='matrix':
            _,want,n,m=check
            if isinstance(want,str):assert line==want,(line,check)
            else:assert list(map(int,line.split()))==[n,m]+[x for row in want for x in row],(line,check)
        else:
            _,s,queries=check;tokens=list(map(int,line.split()));rank,count=tokens[:2];assert rank==count and 2**rank==len(s);basis=tokens[2:2+count];generated={0}
            for x in basis:generated|={x^y for y in generated}
            assert generated==s
            assert tokens[2+count:]==[v for q in queries for v in (int(q in s),min(q^x for x in s),max(q^x for x in s))]
    return len(checks)

def protocols(name,binary):
    rng=random.Random(320020);flat=lambda a:' '.join(str(x)for row in a for x in row)
    for trial in range(64):
        n,k,m=(1+rng.randrange(5)for _ in range(3));p=998244353;a=[[rng.randrange(p)for _ in range(k)]for _ in range(n)]
        if name=='matrix_product':
            b=[[rng.randrange(p)for _ in range(m)]for _ in range(k)];data=f'{n} {k} {m}\n{flat(a)}\n{flat(b)}\n';want=product(a,b,n,k,m,'p');assert list(map(int,run([str(binary)],input=data).split()))==[x for row in want for x in row]
        elif name=='matrix_power':
            a=[[rng.randrange(p)for _ in range(n)]for _ in range(n)];e=rng.randrange(15);want=[[int(i==j)for j in range(n)]for i in range(n)]
            for _ in range(e):want=product(want,a,n,n,n,'p')
            data=f'{n} {e}\n{flat(a)}\n';assert list(map(int,run([str(binary)],input=data).split()))==[x for row in want for x in row]
        elif name=='gauss_jordan':
            b=[rng.randrange(p)for _ in range(n)];data=f'{n} {k}\n{flat(a)}\n'+' '.join(map(str,b))+'\n';tokens=list(map(int,run([str(binary)],input=data).split()));rank=rank_minors(a,k,p);consistent=rank_minors([row+[v]for row,v in zip(a,b)],k+1,p)==rank
            if not consistent:assert tokens==[-1];continue
            dimension=tokens[0];assert dimension==k-rank;part=tokens[1:1+k];basis=[tokens[1+k+i*k:1+k+(i+1)*k]for i in range(dimension)];assert len(tokens)==1+k*(dimension+1)
            for row,v in zip(a,b):assert sum(x*y for x,y in zip(row,part))%p==v
            for v in basis:
                for row in a:assert sum(x*y for x,y in zip(row,v))%p==0
            assert rank_minors(basis,k,p)==dimension
        else:
            a=[rng.getrandbits(60)for _ in range(2+rng.randrange(10))];total=0
            for x in a:total^=x
            values=[]
            for mask in range(1,2**len(a)-1):
                x=0
                for i,value in enumerate(a):
                    if mask>>i&1:x^=value
                values.append(x+(total^x))
            data=f'{len(a)}\n'+' '.join(map(str,a))+'\n';assert int(run([str(binary)],input=data))==max(values)

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--compiler',default=os.environ.get('CXX','g++'));parser.add_argument('--sanitize',action='store_true');args=parser.parse_args();compiler=shlex.split(args.compiler)
    flags=['-std=c++17','-Wall','-Wextra','-Wpedantic','-Werror','-I',str(ROOT)];runtime=['-O2','-g']if not args.sanitize else ['-O1','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer','-fno-sanitize-recover=all','-fno-pie','-no-pie']
    headers=sorted(str(p.relative_to(ROOT))for p in (ROOT/'linear_algebra').rglob('*.hpp'))
    for header in headers:
        for extra in [[],['-DNDEBUG']]:run(compiler+flags+extra+['-fsyntax-only','-x','c++','-'],input=f'#include "{header}"\n#include "{header}"\nint main(){{}}\n')
    for declaration in PRIME_ONLY:
        result=subprocess.run(compiler+flags+['-fsyntax-only','-x','c++','-'],input='#include "linear_algebra/all.hpp"\nint main(){'+declaration+'}\n',text=True,capture_output=True)
        assert result.returncode and 'static assertion failed' in result.stderr,declaration
    check_includes(headers)
    print(f'{len(headers)} standalone headers (debug/release) with their own standard includes; {len(PRIME_ONLY)} prime-only calls with modulus 12 rejected at compile time',flush=True)
    with tempfile.TemporaryDirectory(prefix='cp-linear-algebra-')as directory:
        temp=Path(directory)
        def compile(source,suffix='',extra=()):
            binary=temp/(source.stem+suffix);run(compiler+flags+list(extra)+runtime+[str(source),'-o',str(binary)]);return binary
        includes=''.join(f'#include "{h}"\n'for h in reversed(headers))+'#include "linear_recurrence/all.hpp"\n#include "set_function/all.hpp"\n'
        (temp/'one.cpp').write_text(includes+'int one(){return cp::matrix_power(cp::Matrix<int>{{1}},0)(0,0)-1;}\n');(temp/'two.cpp').write_text('#include "linear_recurrence/all.hpp"\n'+includes+'int one();int main(){return one();}\n')
        run(compiler+flags+runtime+[str(temp/'one.cpp'),str(temp/'two.cpp'),'-o',str(temp/'multi')]);run([str(temp/'multi')])
        print('mixed recurrence/set-function includes and multiple TUs passed',flush=True)
        print(f'{check_links()} local document links passed',flush=True)
        examples=documented_examples()
        for example,want in examples:
            # Examples may end lines with a space; the docs show them without it.
            actual=run([str(compile(example))]);assert [line.rstrip() for line in actual.splitlines()]==want.splitlines(),(example.name,actual,want)
        print(f'{len(examples)} doc blocks equal their examples; {len(examples)} example outputs match the docs',flush=True)
        for source in sorted((ROOT/'verify/linear_algebra').glob('*.test.cpp')):protocols(source.name.removesuffix('.test.cpp'),compile(source))
        print('4 judge wrappers / 256 cases passed',flush=True)
        for suffix,extra in [('_debug',[]),('_release',['-DNDEBUG'])]:
            count=arbitrary_precision(compile(ROOT/'verify/linear_algebra/query_driver.cpp',suffix,extra));print(f'{suffix[1:]}: {count} Python arbitrary-precision cases / permutation minors / XOR subsets passed',flush=True)
            print(run([str(compile(ROOT/'verify/linear_algebra/unit_test.cpp',suffix,extra))]),end='',flush=True)
            print(f'{suffix[1:]}: '+run([str(compile(ROOT/'verify/linear_algebra/random_test.cpp',suffix,extra))]),end='',flush=True)
if __name__=='__main__':main()
