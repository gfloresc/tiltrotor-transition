import numpy as np
rng=np.random.default_rng(0)
def consts(b1,b2,b3,b4,d):
    r1=b1*(b3-d)-4*d**2/b1; r2=b2*(b3-d); r3=b2*b4
    e1=2*b3+1.5*b1**2; e2=b4+1.5*b2**2
    w1=min(r1/(2*np.sqrt(e1)), np.sqrt(b1*r1)/2, r2/(2*np.sqrt(e2)))
    w2=min(r2/(2*e1), r3/e2, b2/2)
    return w1,w2
def check(b1,b2,b3,b4,d,n=200000):
    w1,w2=consts(b1,b2,b3,b4,d)
    s1=rng.uniform(-1,1,n)*10**rng.uniform(-4,2,n); s2=rng.uniform(-1,1,n)*10**rng.uniform(-4,2,n)
    c12=np.sqrt(np.abs(s1))*np.sign(s1)
    w=b1*c12+b2*s1-s2
    V=2*b3*np.abs(s1)+b4*s1**2+0.5*s2**2+0.5*w**2
    # worst-case rho: maximizes (s2-w)*rho  -> rho = d*sign(s2-w)
    rho=d*np.sign(s2-w)
    ds1=-b1*c12-b2*s1+s2; ds2=-b3*np.sign(s1)-b4*s1+rho
    dV1=2*b3*np.sign(s1)+2*b4*s1+ w*(b1/(2*np.sqrt(np.abs(s1)))+b2)
    dV2=s2 - w
    Vdot=dV1*ds1+dV2*ds2
    bound=-w1*np.sqrt(V)-w2*V
    viol=np.sum(Vdot>bound+1e-9)
    print('gains',(b1,b2,b3,b4),'delta',d,' w1=%.3f w2=%.3f'%(w1,w2),' violations:',viol,'/',n,' max(Vdot-bound)=%.3e'%np.max(Vdot-bound))
check(6,4,8,4,1.0)
check(10,8,30,10,5.0)
check(1,0.5,2,1,0.5)
check(3,1,4,2,1.5)
