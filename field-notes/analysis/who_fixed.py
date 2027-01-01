"""Who made the satellite wobble? Rules fixed before the 2027-01-01 afternoon run.
wobble = SD of 20 s medians of L5 code error (phone - base - geometry - median of reference satellites), line removed.
WOBBLES if > 1.5 m; CALM if < 1.0 m; else unclear. A step counts only if the other satellites' median wobble is < 1.0 m.
him: over WOBBLES, both clear CALM. fixed: all three WOBBLE. neither: all CALM."""
import sys,json
from load import *
import load
from static import ec
from basemv import base_moving
T=tles();P0=ec(40.738937,-73.95997,-29);R=enu(P0)
import re
exec(re.search(r'^G=\{.*\}$',open(__file__.rsplit('/',1)[0]+'/galileo_ids.py' if '/' in __file__ else 'galileo_ids.py').read(),re.M).group(0));G.update({2:'GSAT0211',3:'GSAT0212',5:'GSAT0214',8:'GSAT0208',25:'GSAT0216',32:'GSAT0234'})
mark=P0+R.T@(R@(ec(40.73893924473614,-73.95999463523727,-29.)-P0)+np.array([.61,-1.10,.1]))
def run(d,steps,target):
    W=phone(d+'/gnss_raw.txt');AR,B=base_moving(d+'/base.rtcm3');tb=np.array(sorted(B));res={}
    for name,a,b in steps:
        acc={}
        for w in W:
            if not a<=w['ert']<=b: continue
            t=tb[np.argmin(abs(tb-w['tow']))]
            if abs(t-w['tow'])>1.5: continue
            for k,c in w['ch'].items():
                if k[2]!=5 or k not in B[t]: continue
                sv=T.get(k[:2]) if k[0]=='G' else T.get(('E?',G.get(k[1])))
                if sv is None: continue
                r1,u=rho(sv,w['week'],w['tow'],mark);r2,_=rho(sv,w['week'],t,AR[t]);acc.setdefault(k,{})[w['tow']]=((c['P']-r1)-(B[t][k][0]-r2),c['cn'],*(R@u))
        out={}
        # Epoch clock from every strong high satellite of both systems, each with its own median removed first
        good=[j for j in acc if len(acc[j])>=100 and np.mean([x[4] for x in acc[j].values()])>.34 and np.median([x[1] for x in acc[j].values()])>34]
        ser={j:{t:x[0] for t,x in acc[j].items()} for j in acc}
        gc={}
        for sy in 'GE':
            g=[j for j in good if j[0]==sy]
            for t in {t for j in g for t in ser[j]}: gc.setdefault(t,{})[sy]=[ser[j][t] for j in g if t in ser[j]]
        isb=np.median([np.median(v['E'])-np.median(v['G']) for v in gc.values() if len(v.get('E',[]))>=2 and len(v.get('G',[]))>=2] or [0])
        off={j:0. for j in good}
        for _ in range(4):
            ck={t:np.median([ser[j][t]-off[j]-(isb if j[0]=='E' else 0) for j in good if t in ser[j]]) for t in gc}
            off={j:np.median([y-ck[t]-(isb if j[0]=='E' else 0) for t,y in ser[j].items() if t in ck]) for j in good}
        for k,v in acc.items():
            ref=[j for j in good if j!=k and j!=target];i_=isb if k[0]=='E' else 0
            s=np.array([(t,x[0]-i_-np.median([ser[j][t]-off[j]-(isb if j[0]=='E' else 0) for j in ref if t in ser[j]])) for t,x in v.items() if sum(t in ser[j] for j in ref)>=4])
            if len(s)<100: continue
            bins=np.floor((s[:,0]-s[0,0])/20);m=np.array([(np.median(s[bins==i,0]),np.median(s[bins==i,1])) for i in np.unique(bins) if (bins==i).sum()>=8])
            if len(m)<8: continue
            out[k]=(np.std(m[:,1]-np.polyval(np.polyfit(m[:,0]-m[0,0],m[:,1],1),m[:,0]-m[0,0]),ddof=2),np.median(s[:,1]),np.median([x[1] for x in v.values()]),len(ref))
        oth=[x[0] for k,x in out.items() if k!=target and x[2]>34];res[name]=out.get(target,(np.nan,)*4)[0];print('%-8s target wobble %.2f m  others median %.2f m (n %d)'%(name,res[name],np.median(oth) if oth else np.nan,len(oth)));print('    ',{k[0]+str(k[1]):(round(float(x[0]),2),round(float(x[1]),1),round(float(x[2]))) for k,x in sorted(out.items())})
    return res
if __name__=='__main__':
    if len(sys.argv)>1:
        d=sys.argv[1];L=[json.loads(l) for l in open(d+'/procedure.jsonl')];t={x['step']:x for x in L};run(d,[(k,t[k]['startedAtNanos'],t[k]['startedAtNanos']+int(t[k]['plannedSeconds']*1e9)) for k in('clear_1','over','clear_2')],(sys.argv[2][0],int(sys.argv[2][1:]),5) if len(sys.argv)>2 else ('E',34,5))
    else:
        for d,a,b in(('q1test/20261231-214620','S1','S5'),('q1test-2/20261231-235132','S1','S3'),('q1test-2/20270101-000139','S2','S5')):
            S={s['name']:s for s in map(json.loads,open(UP+d+'/stations.jsonl'))};run(UP+d,[(d[-6:],S[a]['startedAtNanos'],S[b]['endedAtNanos'])],('G',20,5))
