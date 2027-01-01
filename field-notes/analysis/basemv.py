from load import *
from load import frames,Bits
def base_moving(path):
    arp=None; ep={}; arps={}
    for m in frames(open(path,'rb').read()):
        b=Bits(m); t=b.u(12)
        if t in(1005,1006):
            b.u(22); x=b.s(38)*1e-4;b.u(2);y=b.s(38)*1e-4;b.u(2);z=b.s(38)*1e-4
            h=b.u(16)*1e-4 if t==1006 else 0; arp=(np.array([x,y,z]),h)
        elif t in(1074,1094):
            con='G' if t==1074 else 'E'; b.u(12); tow=b.u(30)/1000; b.u(19)
            sats=[i for i in range(1,65) if b.u(1)]; sig=[i for i in range(1,33) if b.u(1)]
            cells=[(s,g) for s in range(len(sats)) for g in range(len(sig)) if b.u(1)]
            ri=[b.u(8) for _ in sats]; rm=[b.u(10) for _ in sats]
            pr=[b.s(15) for _ in cells]; cp=[b.s(22) for _ in cells]; lt=[b.u(4) for _ in cells]; hc=[b.u(1) for _ in cells]; cn=[b.u(6) for _ in cells]
            for k,(s,g) in enumerate(cells):
                sg=sig[g]; band=1 if 2<=sg<=6 else 5 if 22<=sg<=24 else 0
                if con=='G' and sg not in(2,3,4,30,31,32,22,23,24): band=0
                if not band or ri[s]==255 or pr[k]==-16384: continue
                r=ri[s]+rm[s]/1024
                P=(r+pr[k]*2**-24)*C*1e-3
                L=(r+cp[k]*2**-29)*C*1e-3 if cp[k]!=-2097152 else np.nan
                arps[tow]=arp[0] if arp else None
                ep.setdefault(tow,{})[(con,sats[s],band)]=(P,L,lt[k],hc[k],cn[k])
    return arps,ep
