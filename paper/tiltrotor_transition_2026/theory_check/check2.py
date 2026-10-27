import sympy as sp
k1,k2,k3,k4 = sp.symbols('k1 k2 k3 k4', positive=True)
s1,s2,rho = sp.symbols('s1 s2 rho', real=True)
# s1>0 region
w = k1*sp.sqrt(s1) + k2*s1 - s2
V = 2*k3*s1 + k4*s1**2 + s2**2/2 + w**2/2
ds1 = -k1*sp.sqrt(s1) - k2*s1 + s2
ds2 = -k3 - k4*s1 + rho
Vdot = sp.expand(sp.diff(V,s1)*ds1 + sp.diff(V,s2)*ds2)
claim = (-k1*k3*sp.sqrt(s1) - k2*k3*s1 - k1*k4*s1**sp.Rational(3,2) - k2*k4*s1**2
         - (k1/(2*sp.sqrt(s1)) + k2)*w**2 + (s2 - w)*rho)
print("Clean Vdot formula correct (s1>0):", sp.simplify(sp.expand(Vdot - claim))==0)
# s1<0 region: |s1| = -s1, sgn=-1, ceil(s1)^{1/2} = -sqrt(-s1)
t = sp.symbols('t', positive=True)  # s1 = -t
wn = -k1*sp.sqrt(t) + k2*(-t) - s2
Vn = 2*k3*t + k4*t**2 + s2**2/2 + wn**2/2
ds1n = k1*sp.sqrt(t) + k2*t + s2      # = -(wn)
ds2n = k3 + k4*t + rho
# d/dt V = dV/ds1 * ds1 ; s1=-t so dV/ds1 = -dV/dt
Vdotn = sp.expand(-sp.diff(Vn,t)*ds1n + sp.diff(Vn,s2)*ds2n)
claimn = (-k1*k3*sp.sqrt(t) - k2*k3*t - k1*k4*t**sp.Rational(3,2) - k2*k4*t**2
         - (k1/(2*sp.sqrt(t)) + k2)*wn**2 + (s2 - wn)*rho)
print("Clean Vdot formula correct (s1<0):", sp.simplify(sp.expand(Vdotn - claimn))==0)

print("---- translational, option (b): mu = -(k1 chi + k1p ceil(chi)^{3/2}), bounded disturbance")
c1,c2,p1,p2,dx = sp.symbols('chi1 chi2 k1 k1p delta', real=True)
k1s,k1p,k2s,k2p,dxs = sp.symbols('k1 k1p k2 k2p delta', positive=True)
# region chi>0 for simplicity
mu = -(k1s*c1 + k1p*c1**sp.Rational(3,2))
dmu = sp.diff(mu,c1)
# chi1dot = chi2 + mu ; chi2dot = Delta - chi1 - k2 chi2 - k2p chi2^{3/2}  (after control)
Vt = (c1**2 + c2**2)/2
Vtdot = sp.expand(c1*(c2+mu) + c2*(dxs - c1 - k2s*c2 - k2p*c2**sp.Rational(3,2)))
print("Vdot_trans =", Vtdot)
