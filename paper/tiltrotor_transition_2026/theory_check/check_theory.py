import sympy as sp
k1,k2,k3,k4,c,delta = sp.symbols('k1 k2 k3 k4 c delta', positive=True)
s1,s2 = sp.symbols('s1 s2', real=True)

print("="*70); print("ATTITUDE: Lyapunov function V, region s1>0")
# zeta = [sqrt(s1), s1, s2] for s1>0
z1 = sp.sqrt(s1); z2 = s1; z3 = s2
P = sp.Matrix([[4*k3+k1**2, k1*k2, -k1],[k1*k2, 2*k4+k2**2, -k2],[-k1,-k2,2]])
zeta = sp.Matrix([z1,z2,z3])
V = sp.Rational(1,2)*(zeta.T*P*zeta)[0]
V_draft = (2*k3+k1**2/2)*s1 + (k4+k2**2/2)*s1**2 + k1*k2*s1**sp.Rational(3,2) + s2**2 - k2*s1*s2 - k1*sp.sqrt(s1)*s2
print("V matches draft:", sp.simplify(V-V_draft)==0)
# leading minors of P
m1 = P[0,0]; m2 = P[:2,:2].det(); m3 = P.det()
print("minor1 =", sp.factor(m1)); print("minor2 =", sp.factor(m2)); print("minor3 = det P =", sp.factor(sp.expand(m3)))

# dynamics (s1>0), perturbation rho = dDelta/dt
rho = sp.symbols('rho', real=True)
ds1 = -k1*sp.sqrt(s1) - k2*s1 + s2
ds2 = -k3 - k4*s1 + rho
Vdot = sp.diff(V,s1)*ds1 + sp.diff(V,s2)*ds2
Vdot = sp.expand(Vdot)
# Nominal part (rho=0) and perturbation part
Vdot0 = Vdot.subs(rho,0)
Vrho = sp.expand(Vdot - Vdot0)
print("perturbation coefficient (dV/ds2-like):", sp.factor(Vrho/rho))

# Draft's claim (eq Vdot_2) nominal terms, s1>0 so |s1|=s1, sgn=1
draft_nom = (-(k2*k3+2*k1**2*k2)*s1 - (k1*k4+sp.Rational(5,2)*k1*k2**2)*s1**sp.Rational(3,2)
             -(k2*k4+k2**3)*s1**2 + 2*k2**2*s1*s2 + 3*k1*k2*sp.sqrt(s1)*s2 - k2*s2**2
             -(k1*k3+k1**3/2)*sp.sqrt(s1) + k1**2/2*s2 - k1/(2*sp.sqrt(s1))*s2**2)
print("Nominal Vdot matches draft eq (Vdot_2):", sp.simplify(sp.expand(Vdot0 - draft_nom))==0)
if sp.simplify(sp.expand(Vdot0-draft_nom))!=0:
    print("  difference:", sp.simplify(sp.expand(Vdot0-draft_nom)))

# Draft matrices A and B: Vdot <= -zeta^T B zeta - (1/sqrt(s1)) zeta^T A zeta  (with c-terms, worst-case sign)
B = sp.Matrix([[k2*(k3+2*k1**2),0,-sp.Rational(3,2)*k1*k2],[0,k2*(k4+k2**2-c),-k2**2-c],[-sp.Rational(3,2)*k1*k2,-k2**2-c,k2]])
A = sp.Matrix([[k1*k3+k1**3/2,0,-k1**2/4],[0,k1*(k4+sp.Rational(5,2)*k2**2-c),0],[-k1**2/4,0,k1/2]])
quad = -(zeta.T*B*zeta)[0] - (zeta.T*A*zeta)[0]/sp.sqrt(s1)
# compare with draft_nom + perturbation bound with rho = c*s1 worst case (s2>0, s1>0): 2c s1 s2 + c k2 s1^2 + c k1 s1^{3/2}
bound = draft_nom + 2*c*s1*s2 + c*k2*s1**2 + c*k1*s1**sp.Rational(3,2)
print("Draft A,B quadratic form matches draft bound:", sp.simplify(sp.expand(quad-bound))==0)
if sp.simplify(sp.expand(quad-bound))!=0:
    print("  difference:", sp.factor(sp.simplify(sp.expand(quad-bound))))

# minors of B (worst case)
D1 = B[0,0]; D2 = B[:2,:2].det(); D3 = B.det()
print("B minors: D1 =", sp.factor(D1)); print("D2 =", sp.factor(D2)); print("D3 =", sp.expand(D3))
D3_draft = (k2**3*k3*k4 - 2*c**2*k1**2*k2 - k3*c**2*k2 - sp.Rational(15,4)*c*k1**2*k2**3 - 3*k3*c*k2**3
            - sp.Rational(9,4)*k1**2*k2**5 - sp.Rational(1,4)*k1**2*k2**3*k4)
print("D3 matches draft:", sp.simplify(D3-D3_draft)==0)
print("D3 - draft =", sp.expand(D3-D3_draft))
# is B pos def for any gains with c=0?
print("D3 at c=0:", sp.factor(D3.subs(c,0)))
# A minors
print("A minors:", sp.factor(A[0,0]), "|", sp.factor(A[:2,:2].det()), "|", sp.factor(A.det()))

print("="*70); print("TRANSLATIONAL: power-mean constant")
# sum |chi_i|^{5/2} >= C * V2^{5/4}, V2 = 1/2 sum chi_i^2, n=4
# power mean: sum a_i^p >= n^{1-p} (sum a_i)^p, p=5/4, a_i=chi_i^2
n=4; p=sp.Rational(5,4)
C = n**(1-p) * 2**p   # (sum chi^2)^p = (2 V)^p
print("sum|chi|^{5/2} >= C V^{5/4} with C =", sp.nsimplify(C), "=", float(C), " (draft used 2^{5/4} =", float(2**p), ")")
# check numerically at a point chi=(1,1,1,1)
import numpy as np
chi=np.ones(4); V=0.5*np.sum(chi**2); print("check: lhs",np.sum(np.abs(chi)**2.5)," rhs",float(C)*V**1.25)
