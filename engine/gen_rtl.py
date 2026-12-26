"""Emit prog_pkg.vhd (program ROM + sine ROM), regmap.txt, and per-case init/expected files for the VHDL engine testbench."""
import sys, os
from vm import OPS
from prog import build
from run_case import load, SINT
M64=1<<64
def word(c):
    op,d,a,b,imm,sh=c
    return (OPS.index(op)<<95)|(d<<87)|(a<<79)|(b<<71)|(sh<<64)|(imm & (M64-1))
def emit_pkg(asm,path):
    n=len(asm.code)
    with open(path,'w') as f:
        f.write("library ieee; use ieee.std_logic_1164.all; use ieee.numeric_std.all;\npackage prog_pkg is\n")
        f.write("  constant PROG_LEN : natural := %d;\n"%n)
        f.write("  type prog_t is array (0 to %d) of std_logic_vector(99 downto 0);\n"%(n-1))
        f.write("  type sine_t is array (0 to 4096) of std_logic_vector(31 downto 0);\n")
        f.write("  constant PROG : prog_t := (\n")
        for i,c in enumerate(asm.code):
            f.write('    x"%025x"%s\n'%(word(c), ',' if i<n-1 else ''))
        f.write("  );\n  constant SINE : sine_t := (\n")
        for i,v in enumerate(SINT):
            f.write('    x"%08x"%s\n'%(v&0xFFFFFFFF, ',' if i<4096 else ''))
        f.write("  );\n")
        f.write("  type nat8_t is array (0 to 7) of natural;\n  constant RES_REGS : nat8_t := (%s);\n"%", ".join(str(asm.regs[k]) for k in RES))
        f.write("end package;\n")
RES=['maxI2','w_max','trip_i','trip_v','accP','accM','Spre','Plast']
def emit_case(asm,cf,outdir,name):
    d=load(cf); init=dict(d); init['vm']=d['last_vm']
    with open(os.path.join(outdir,name+'.init'),'w') as f:
        for k,v in init.items():
            if k in asm.regs: f.write('%03d %016x\n'%(asm.regs[k], v & (M64-1)))
    with open(os.path.join(outdir,name+'.exp'),'w') as f:
        for k in RES: f.write('%s %d\n'%(k,d['r_'+{'maxI2':'maxI2','w_max':'wmax','trip_i':'trip_i','trip_v':'trip_v','accP':'accP','accM':'accM','Spre':'Spre','Plast':'Plast'}[k]]))
if __name__=='__main__':
    asm=build(); out=sys.argv[1]; os.makedirs(out,exist_ok=True)
    emit_pkg(asm,os.path.join(out,'prog_pkg.vhd'))
    with open(os.path.join(out,'regmap.txt'),'w') as f:
        for k,v in asm.regs.items(): f.write('%s %d\n'%(k,v))
    with open(os.path.join(out,'resregs.txt'),'w') as f:
        for k in RES: f.write('%d\n'%asm.regs[k])
    for cf in sys.argv[2:]:
        emit_case(asm,cf,out,os.path.basename(cf)[:-4])
    print('program',len(asm.code),'regs',len(asm.regs))
