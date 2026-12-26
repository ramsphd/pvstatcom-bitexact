import sys
from run_case import run_file
bad=0
for f in sys.argv[1:]:
    ok,n,c,a=run_file(f,verbose=False)
    print(f.split('/')[-1], 'MATCH' if ok else 'MISMATCH', flush=True); bad+=not ok
print('mismatches',bad)
