import sys,glob
from run_case import run_file
prof={}
for f in sys.argv[1:]: run_file(f,verbose=False,prof=prof)
import pickle; pickle.dump(prof,open('prof.pkl','wb'))
wa=max(v[0] for v in prof.values()); wb=max(v[1] for v in prof.values()); wp=max(v[2] for v in prof.values())
print('static muls',len(prof),'max A bits',wa,'max B bits',wb,'max prod bits',wp)
from collections import Counter
print('A-bits hist',sorted(Counter(v[0] for v in prof.values()).items()))
print('B-bits hist',sorted(Counter(v[1] for v in prof.values()).items()))
big=[(k,v) for k,v in prof.items() if v[0]>35 or v[1]>35]
print('wide:',sorted(big,key=lambda x:-max(x[1][0],x[1][1]))[:15])
