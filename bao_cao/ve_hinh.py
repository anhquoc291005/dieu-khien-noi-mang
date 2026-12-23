# Ve lai hinh cho kho giay A4 tu cung code mo phong (model.py, run_all.py)
# Chay: ../.venv/bin/python ve_hinh.py  (dat trong thu muc bao_cao/)
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'code'))
import numpy as np, run_all as ra
from run_all import *
from graphs import *
from concurrent.futures import ProcessPoolExecutor as P
OUT = os.path.join(HERE, 'hinh', '')
plt.rcParams.update({"font.family":"Liberation Serif","mathtext.fontset":"stix","font.size":10.5,"axes.titlesize":11,"legend.fontsize":9.5})
from matplotlib.ticker import ScalarFormatter as SF
_o=SF.__call__
def _c(self,x,pos=None):
    r=_o(self,x,pos); return r.replace('.','{,}') if '$' in r else r.replace('.',',')
SF.__call__=_c; plt.rcParams['axes.axisbelow']=True
def leg(ax,**k):
    h,l=ax.get_legend_handles_labels(); ax.legend(h,[x.replace('d*=','$d^*$ = ').replace('.',',') for x in l],**k)
def sv(f,n): f.savefig(OUT+n+'.pdf'); plt.close(f)
def dist(ax,t,s,R,lv,**k):
    draw_distances(ax,t,s,R,lv,title=k.get('title','(c) Khoảng cách trên các cạnh'))
    ax.set_ylabel(r'$\Vert r_i-r_j\Vert$')
    if len(lv)==3: ax.set_ylim(top=24); leg(ax,loc='upper right',borderaxespad=0.1)
    else: ax.set_title(ax.get_title(),loc='left'); ax.set_title(''); leg(ax,loc='lower right',bbox_to_anchor=(1,1),ncol=2,borderaxespad=0.1)
    ax.set_xlabel('Thời gian $t$')
def legd(ax):
    ax.legend(loc='upper left',bbox_to_anchor=(1.0,1.0),handlelength=1,borderaxespad=0.2)
def pent(c):
    name,g,r0,v0,T=c; A,D=build(PENTAGON,PENTA_GRAPHS[g]); s=FormationSystem(A,D)
    t,R,V=s.simulate(r0,v0,T,n_out=3000)
    f=plt.figure(figsize=(6.6,4.7)); gs=f.add_gridspec(2,2,height_ratios=[1.35,1])
    a=f.add_subplot(gs[0,0]); b=f.add_subplot(gs[0,1]); d=f.add_subplot(gs[1,:])
    draw_agents(a,R[0],V[0],title='(a) Trạng thái đầu, $t=0$',legend=False)
    draw_agents(b,R[-1],V[-1],A,title=f'(b) Trạng thái tại $t={T}$',legend=False); legd(b)
    dist(d,t,s,R,{k:v for k,v in PENTA_LEVELS.items() if k=='side' or g!='b_nonrigid'})
    f.tight_layout(); sv(f,name)
def deca(a):
    k,T,name=a; A,D=build(DECAGON,DECA_EDGES); s=FormationSystem(A,D,k=k)
    t,R,V=s.simulate(R0_10,V0_10,T,n_out=6000 if k==0 else 3000,rtol=1e-9,atol=1e-11)
    f,ax=plt.subplots(1,2,figsize=(6.6,3.1))
    draw_agents(ax[0],R[-1],V[-1],A,title=f'(a) $t={T}$, $k={k}$',legend=False); legd(ax[0])
    ax[0].ticklabel_format(useOffset=False)
    if k==0:
        m=t<=400; t2,R2,_=s.simulate(R0_10,V0_10,200,n_out=3000,rtol=1e-9,atol=1e-11)
        dist(ax[1],t2,s,R2,DECA_LEVELS,title='(b) Khoảng cách, $t\\leq200$')
        ax[0].locator_params(nbins=4)
    else: dist(ax[1],t,s,R,DECA_LEVELS,title='(b) Khoảng cách trên các cạnh')
    f.tight_layout(); sv(f,name)
    Ep,Ek=s.energy(R,V); return k,t,Ep+Ek,5*(V.mean(1)**2).sum(1),R[-1].mean(0),float(np.linalg.norm(V[-1].mean(0)))
def go(x): return pent(x[1]) if x[0]=='p' else deca(x[1])
if __name__=='__main__':
    jobs=[('d',(0,15000,'fig5_9')),('d',(5,400,'fig5_11')),('d',(1,200,'fig5_10'))]+[('p',c) for c in CASES_5]
    with P(4) as p: res=[r for r in p.map(go,jobs) if r]
    f,ax=plt.subplots(1,2,figsize=(6.6,3))
    for (k,t,E,Ec,rc,sp),c in zip(sorted(res,key=lambda r:r[0]),CAT):
        print(k,'E0 %.6f Eend %.6f drift %.2e maxinc %.2e center'%(E[0],E[-1],abs(E-E[0]).max(),np.diff(E).max()),rc,sp,'pred k0 speed',np.sqrt(2*(E[0]-18)/10))
        ax[0].plot(t,E,color=c,lw=1.6,label=f'$k={k}$'); ax[1].plot(t,np.maximum(E-18-Ec,1e-14),color=c,lw=1.6,label=f'$k={k}$')
    ax[1].set_yscale('log')
    for a,ti in zip(ax,('(a) Năng lượng $E(t)$',r'(b) Năng lượng nội $E-18-\frac{N}{2}\Vert\bar{v}\Vert^2$')):
        a.set_xscale('symlog',linthresh=10); a.set_xlim(0,2e4); a.set_title(ti); a.set_xlabel('Thời gian $t$ (thang symlog)'); a.legend()
    f.tight_layout(); sv(f,'nang_luong')
    # ham the
    d=np.linspace(.3,25,600); f,ax=plt.subplots(1,2,figsize=(6.6,2.7))
    ax[0].plot(d,potential(d,5.),color=CAT[0],lw=2); ax[0].set_ylim(0,8); ax[0].set_title('(a) Hàm thế $P(d)$')
    ax[0].annotate('cực tiểu tại $d=d^*$',(5,1),(9,4),arrowprops=dict(arrowstyle='->',color=INK2))
    ax[1].plot(d,-dpotential(d,5.),color=CAT[1],lw=2); ax[1].axhline(0,color=AXIS,lw=1); ax[1].set_ylim(-1,3)
    ax[1].set_title("(b) Lực $-P'(d)$: dương là đẩy, âm là hút")
    for a in ax: a.axvline(5,color=INK2,ls=':',lw=1); a.set_xlabel('Khoảng cách $d$')
    f.tight_layout(); sv(f,'ham_the')
    # do thi
    f,ax=plt.subplots(1,5,figsize=(6.6,1.75)); full=[(i,j) for i in range(1,6) for j in range(i+1,6)]
    for a,(e,ti,ds) in zip(ax,[(full,'(a) Mục tiêu',1)]+[(PENTA_GRAPHS[g],n,0) for g,n in (('b_nonrigid','(b)'),('c_rigid','(c)'),('d_global','(d)'),('e_global','(e)'))]):
        for i,j in e: a.plot(*np.c_[PENTAGON[i-1],PENTAGON[j-1]],ls='--' if ds else '-',lw=1.1,color='#999999' if ds else INK)
        a.plot(*PENTAGON.T,'o',color=INK,ms=4)
        for i,q in enumerate(PENTAGON): a.text(*(q*1.27),str(i+1),ha='center',va='center')
        a.set_title(ti,pad=14); a.set_aspect('equal'); a.axis('off')
    f.tight_layout(); sv(f,'do_thi_ngu_giac')
    # thap giac
    A,D=build(DECAGON,DECA_EDGES); f,ax=plt.subplots(1,2,figsize=(6.6,3.4)); seen=set()
    for i,j in zip(*np.nonzero(np.triu(A))):
        kd=edge_kind(D[i,j],DECA_LEVELS); ax[0].plot(*np.c_[DECAGON[i],DECAGON[j]],lw=1.2,color=EDGE_COLOR[kd],label=None if kd in seen else f"{kind_label[kd]} ({DECA_LEVELS[kd]:.3f})".replace('.',',')); seen.add(kd)
    ax[0].plot(*DECAGON.T,'o',color=INK,ms=5)
    for i,q in enumerate(DECAGON): ax[0].text(*(q*1.15),str(i+1),ha='center',va='center')
    ax[0].legend(loc='upper center',bbox_to_anchor=(.5,.02),ncol=2,handlelength=1.2,columnspacing=1); ax[0].set_aspect('equal'); ax[0].axis('off'); ax[0].set_title('(a) Đồ thị kề 18 cạnh',pad=14)
    draw_agents(ax[1],R0_10,V0_10,title='(b) Trạng thái đầu, $t=0$',legend=False); legd(ax[1]); f.tight_layout(); sv(f,'fig5_8')
    # quet k, monte carlo: tu results.json
    J=json.load(open(os.path.join(HERE, '..', 'figures', 'results.json')))
    ks=[float(x) for x in J['k_sweep']]; tc=np.array(list(J['k_sweep'].values()),float)
    f,ax=plt.subplots(figsize=(5,3)); ax.plot(ks,tc,'-o',color=CAT[0],lw=1.8,ms=5,mec='white')
    b=[k for k,v in zip(ks,tc) if np.isnan(v)]; ax.plot(b,[700]*len(b),'x',color=CAT[7],ms=8,mew=2,label='kẹt ở cân bằng sai')
    ax.set_xscale('log'); ax.set_yscale('log'); ax.set_ylim(25,1200); ax.set_xlabel('Hệ số $k$ (thang log)'); ax.set_ylabel('Thời điểm hội tụ (thang log)'); ax.legend(loc='lower right')
    sv(f,'quet_k')
    M=J['monte_carlo']['counts']; f,ax=plt.subplots(figsize=(6.2,2.5)); y=np.arange(4)[::-1]; left=np.zeros(4)
    for cat,col in zip(('đạt đội hình','đúng cạnh, sai hình','kẹt cân bằng sai'),(CAT[2],CAT[3],CAT[7])):
        v=np.array([M[g][cat] for g in M])/2; ax.barh(y,v,left=left,color=col,height=.6,label=cat,edgecolor='white',lw=1.5)
        for yi,l,x in zip(y,left,v):
            if x>=5: ax.text(l+x/2,yi,f'{x:g} %'.replace('.',','),ha='center',va='center',color=INK)
        left+=v
    ax.set_yticks(y,['(b) không cứng','(c) cứng','(d) cứng toàn cục','(e) cứng toàn cục']); ax.set_xlim(0,100); ax.set_xlabel('Tỉ lệ trong 200 điều kiện đầu (%)'); ax.grid(axis='y',visible=False); ax.legend(loc='lower center',bbox_to_anchor=(.45,1),ncol=3); sv(f,'monte_carlo')
