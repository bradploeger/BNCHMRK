import os
"""Decode phone raw log + RTCM base stream + TLE orbits into single-difference channels."""
import csv,sys,json,math
import numpy as np
from sgp4.api import Satrec,jday
from scan import frames
C=299792458.0; OM=7.2921151467e-5
F={1:1575.42e6,5:1176.45e6}
UP='./'
H="Raw,utcTimeMillis,TimeNanos,LeapSecond,TimeUncertaintyNanos,FullBiasNanos,BiasNanos,BiasUncertaintyNanos,DriftNanosPerSecond,DriftUncertaintyNanosPerSecond,HardwareClockDiscontinuityCount,Svid,TimeOffsetNanos,State,ReceivedSvTimeNanos,ReceivedSvTimeUncertaintyNanos,Cn0DbHz,PseudorangeRateMetersPerSecond,PseudorangeRateUncertaintyMetersPerSecond,AccumulatedDeltaRangeState,AccumulatedDeltaRangeMeters,AccumulatedDeltaRangeUncertaintyMeters,CarrierFrequencyHz,CarrierCycles,CarrierPhase,CarrierPhaseUncertainty,MultipathIndicator,SnrInDb,ConstellationType,AgcDb,BasebandCn0DbHz".split(',')
WK=604800*10**9
class Bits:
    def __init__(s,b): s.v=int.from_bytes(b,'big'); s.n=len(b)*8; s.p=0
    def u(s,k): s.p+=k; return (s.v>>(s.n-s.p))&((1<<k)-1)
    def s(s,k):
        x=s.u(k); return x-(1<<k) if x>>(k-1) else x
def base(path):
    arp=None; ep={}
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
                ep.setdefault(tow,{})[(con,sats[s],band)]=(P,L,lt[k],hc[k],cn[k])
    return arp,ep
def phone(path):
    out={}
    for l in csv.reader(open(path)):
        if not l or l[0]!='Raw': continue
        r=dict(zip(H,l)); con={'1':'G','6':'E'}.get(r['ConstellationType'])
        if not con: continue
        st=int(r['State'])
        if not st&(8|16384): continue
        f=float(r['CarrierFrequencyHz'] or 1.57542e9); band=1 if abs(f-F[1])<2e6 else 5 if abs(f-F[5])<2e6 else 0
        if not band: continue
        if not r['FullBiasNanos']: continue
        full=int(r['TimeNanos'])-int(r['FullBiasNanos']); w=full//WK
        tr=full-w*WK; off=-float(r['BiasNanos'] or 0)+float(r['TimeOffsetNanos'] or 0)
        d=tr-int(r['ReceivedSvTimeNanos'])
        if d>WK/2:d-=WK
        if d<-WK/2:d+=WK
        dt=(d+off)*1e-9
        if not .05<dt<.12: continue
        ad=int(r['AccumulatedDeltaRangeState']); unc=float(r['AccumulatedDeltaRangeUncertaintyMeters'])
        ok=ad&1 and not(ad&8 and not ad&16) and unc<.2   # same gate as GnssCollector.kt
        e=out.setdefault(int(r['TimeNanos']),dict(week=w,tow=tr*1e-9-float(r['BiasNanos'] or 0)*1e-9,ert=int(l[-1]),ch={}))
        e['ch'][(con,int(r['Svid']),band)]=dict(P=dt*C,Pu=float(r['ReceivedSvTimeUncertaintyNanos'])*1e-9*C,cn=float(r['Cn0DbHz']),
            D=float(r['PseudorangeRateMetersPerSecond']),Du=float(r['PseudorangeRateUncertaintyMetersPerSecond']),
            L=float(r['AccumulatedDeltaRangeMeters']) if ok else np.nan,Lu=unc,slip=bool(ad&6),mp=int(r['MultipathIndicator'] or 0))
    return [out[k] for k in sorted(out)]
def tles():
    T={}
    for c,f in(('G','gps'),('E','galileo')):
        L=[x.rstrip() for x in open(os.path.join(os.path.dirname(os.path.abspath(__file__)),f'tle-{f}.txt')) if x.strip()]
        for i in range(0,len(L),3):
            n=L[i]; k=('G',int(n.split('PRN')[1].strip(' )'))) if c=='G' else ('E?',n.split()[0])
            T[k]=Satrec.twoline2rv(L[i+1],L[i+2])
    return T
def satpos(s,week,tow):
    d=week*7+tow/86400-18/86400      # UTC days since GPS epoch 1980-01-06
    jd0=2444244.5; jd=jd0+math.floor(d); fr=d-math.floor(d)
    e,r,v=s.sgp4(jd,fr); assert e==0
    T=(jd-2451545+fr)/36525
    g=67310.54841+(876600*3600+8640184.812866)*T+.093104*T*T-6.2e-6*T**3
    th=math.radians((g%86400)/240); c,si=math.cos(th),math.sin(th)
    return np.array([c*r[0]+si*r[1],-si*r[0]+c*r[1],r[2]])*1e3
def rho(s,week,tow,p):
    tau=.075
    for _ in range(3):
        x=satpos(s,week,tow-tau); a=OM*tau; q=np.array([x[0]*math.cos(a)+x[1]*math.sin(a),-x[0]*math.sin(a)+x[1]*math.cos(a),x[2]])
        d=np.linalg.norm(q-p); tau=d/C
    return d,(q-p)/d
def enu(p):
    lon=math.atan2(p[1],p[0]); lat=math.atan2(p[2],math.hypot(p[0],p[1])*(1-.00669438))
    return np.array([[-math.sin(lon),math.cos(lon),0],[-math.sin(lat)*math.cos(lon),-math.sin(lat)*math.sin(lon),math.cos(lat)],[math.cos(lat)*math.cos(lon),math.cos(lat)*math.sin(lon),math.sin(lat)]])
