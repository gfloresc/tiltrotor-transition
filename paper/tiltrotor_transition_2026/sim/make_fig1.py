"""Figure 1: (a) platform rendering with frames, thrusts and weight overlaid; (b) longitudinal free-body diagram."""
import numpy as np
import matplotlib
matplotlib.use('pdf')
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Polygon, FancyArrowPatch, PathPatch
from matplotlib.path import Path
from matplotlib import transforms
from PIL import Image
import os
SIMDIR = os.path.dirname(os.path.abspath(__file__)) + '/'

plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                     'font.size': 9, 'axes.formatter.use_mathtext': True, 'pdf.fonttype': 42})
BLK, RED, BLU, GRY = 'k', '#8b1a1a', '#1f4e9c', '0.45'
OUT = SIMDIR + '../'

def ztext(*a, **k):
    k.setdefault('zorder', 9); return ax.text(*a, **k)

def arrow(ax, p0, p1, color=BLK, lw=1.3, ms=9, **kw):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle='-|>', mutation_scale=ms, lw=lw, color=color,
                                 shrinkA=0, shrinkB=0, zorder=6, **kw))

def angle_arc(ax, c, r, a0, a1, label, lab_r=None, color=BLK, lw=0.7, fs=9, offset=(0, 0)):
    a0, a1 = sorted([a0, a1])
    ax.add_patch(Arc(c, 2*r, 2*r, angle=0, theta1=a0, theta2=a1, lw=lw, color=color, zorder=5))
    am = np.deg2rad(0.5*(a0+a1)); rr = lab_r or r*1.12
    ztext(c[0]+rr*np.cos(am)+offset[0], c[1]+rr*np.sin(am)+offset[1], label, ha='center', va='center',
            fontsize=fs, zorder=7)

# =====================================================================  (a)
im = Image.open(SIMDIR + 'platimg-000.png')   # rendering of the platform.convert('RGB')
W, H = im.size
fig = plt.figure(figsize=(3.3, 2.0))
ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(im, extent=[0, W, H, 0]); ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis('off')
CG = (745, 405)
xb = np.array([1.0, 0.115]); xb /= np.linalg.norm(xb)          # fuselage axis toward the nose (image coords)
zb = np.array([-0.12, -1.0]); zb /= np.linalg.norm(zb)         # up
yb = np.array([0.62, -0.78]); yb /= np.linalg.norm(yb)         # toward the left wing tip (into the page)
L = 230
for d, lab, dx, dy in [(xb, r'$x^{b}$', 8, 14), (zb, r'$z^{b}$', 10, -4), (yb, r'$y^{b}$', 12, -6)]:
    arrow(ax, CG, (CG[0]+L*d[0], CG[1]+L*d[1]), color=BLK, lw=1.2, ms=8)
    ztext(CG[0]+L*d[0]+dx, CG[1]+L*d[1]+dy, lab, fontsize=10, ha='left', va='center')
ax.plot(*CG, 'o', ms=4, color=BLK, mfc='w', mew=1.2, zorder=8)
ztext(CG[0]-12, CG[1]+28, r'$\mathrm{CG}$', fontsize=8, ha='right')
# weight
arrow(ax, CG, (CG[0], CG[1]+170), color=BLK, lw=1.2, ms=8); ztext(CG[0]+8, CG[1]+170, r'$mg$', fontsize=10, va='center')
# thrust labels on the rendered arrows (front pair right, rear pair left)
for (x, y), lab in [((575, 118), r'$T_r$'), ((365, 335), r'$T_r$'), ((1245, 172), r'$T_f$'), ((1030, 395), r'$T_f$')]:
    ztext(x, y, lab, fontsize=10, color=RED, ha='left', va='bottom')
# tilt axis at the right-front nacelle: curved arrow about y^b (image y axis points down)
nac = (1192, 330)
ax.add_patch(Arc(nac, 130, 130, angle=0, theta1=15, theta2=165, lw=1.1, color=RED, zorder=7))
a_end = np.deg2rad(165); a_prev = np.deg2rad(150)
arrow(ax, (nac[0]+65*np.cos(a_prev), nac[1]+65*np.sin(a_prev)), (nac[0]+65*np.cos(a_end), nac[1]+65*np.sin(a_end)), color=RED, lw=1.1, ms=7)
ztext(nac[0]+20, nac[1]+100, r'$\gamma$', fontsize=11, color=RED)
# inertial frame
O = (60, 760)
arrow(ax, O, (O[0]+130, O[1]), lw=1.0, ms=7); arrow(ax, O, (O[0], O[1]-130), lw=1.0, ms=7)
ztext(O[0]+140, O[1], r'$x^{i}$', fontsize=10, va='center'); ztext(O[0]-6, O[1]-145, r'$z^{i}$', fontsize=10, ha='center')
fig.savefig(OUT+'fig1a_platform.pdf', dpi=300, bbox_inches='tight', pad_inches=0.02)
plt.close(fig)

# =====================================================================  (b)
th, iw, vt, ga, de = np.deg2rad([14.0, 7.0, 4.0, 48.0, 22.0])
phi = ga - th
def R(a): return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
Rb = R(th)
def body(pts): return (Rb @ np.asarray(pts).T).T

fig = plt.figure(figsize=(4.9, 3.1))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_aspect('equal'); ax.axis('off')
ax.set_xlim(-3.9, 3.75); ax.set_ylim(-2.2, 2.45)

# ---- fuselage (slender body, body coordinates): nose at +2.4, tail at -2.6, max thickness at x_m
x_m, x_n, x_t, h_m = 0.5, 2.4, -2.7, 0.30
def hfus(x):
    if x >= x_m:
        return h_m * np.sqrt(max(1 - ((x - x_m) / (x_n - x_m)) ** 2, 0))
    return h_m * (0.22 + 0.78 * ((x - x_t) / (x_m - x_t)) ** 0.9)
xs = np.linspace(x_t, x_n, 400)
top = np.array([hfus(x) for x in xs]); bot = -0.8 * top
fus = np.vstack([np.column_stack([xs, top]), np.column_stack([xs[::-1], bot[::-1]])])
ax.add_patch(Polygon(body(fus), closed=True, fc='0.93', ec=BLK, lw=0.9, zorder=2))

# ---- horizontal tail with elevator (hinge at 65% of the tail chord)
tc, tx0 = 1.05, -2.72           # chord and leading edge x (body)
tx = np.linspace(0, 0.65, 40)
stab_up = np.column_stack([tx0 + tc * tx, 0.085 * np.sin(np.pi * tx / 0.65) ** 0.7 + 0.02])
stab_poly = np.vstack([stab_up, (stab_up[::-1] - [0, 0.02]) * [1, -1] + [0, 0.02]])
ax.add_patch(Polygon(body(stab_poly + [0, 0.16]), closed=True, fc='0.85', ec=BLK, lw=0.8, zorder=3))
hinge = np.array([tx0 + 0.65 * tc, 0.18])
flap = np.array([[0, 0.05], [0.35 * tc, 0.0], [0, -0.05]])
flap_r = (R(-de) @ flap.T).T + hinge
ax.add_patch(Polygon(body(flap_r), closed=True, fc='0.65', ec=BLK, lw=0.8, zorder=3))
ptail = body([hinge + [0.35 * tc * np.cos(de) + 0.02, -0.35 * tc * np.sin(de) - 0.12]])[0]
ztext(ptail[0], ptail[1], r'$\delta$', ha='center', va='top', fontsize=10, zorder=9)

# ---- wing section (NACA 2412, chord 1.5) at the CG, incidence i_w
def naca2412(n=80, m=0.02, p=0.4, t=0.12):
    x = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
    yt = 5 * t * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1036 * x**4)
    yc = np.where(x < p, m / p**2 * (2 * p * x - x**2), m / (1 - p)**2 * ((1 - 2 * p) + 2 * p * x - x**2))
    dyc = np.where(x < p, 2 * m / p**2 * (p - x), 2 * m / (1 - p)**2 * (p - x))
    a = np.arctan(dyc)
    xu, yu = x - yt * np.sin(a), yc + yt * np.cos(a); xl, yl = x + yt * np.sin(a), yc - yt * np.cos(a)
    return np.vstack([np.column_stack([xu[::-1], yu[::-1]]), np.column_stack([xl[1:], yl[1:]])])
chord = 1.7
af = naca2412() * chord
af = af - [0.3 * chord, 0.0]                      # quarter-chord-ish at the CG
af_b = (R(iw) @ af.T).T + [0, 0.22]
ax.add_patch(Polygon(body(af_b), closed=True, fc='0.78', ec=BLK, lw=0.9, zorder=4))
# chord line (dashed, through the CG, direction theta + i_w)
cd = np.array([np.cos(th + iw), np.sin(th + iw)])
ax.plot([-0.8 * cd[0], 3.2 * cd[0]], [-0.8 * cd[1], 3.2 * cd[1]], ls=(0, (4, 3)), lw=0.6, color=GRY, zorder=1)

# ---- nacelles with rotors (tilt gamma from z^b), at +-l1 on top of the fuselage
l1 = 1.55
nac_pos = {'f': np.array([l1, 0.40]), 'r': np.array([-l1, 0.40])}
tdir = np.array([np.sin(phi), np.cos(phi)])            # thrust direction (inertial)
for key, pb in nac_pos.items():
    p0 = body([pb])[0]
    # pylon
    pbase = body([[pb[0], 0.10]])[0]
    ax.plot([pbase[0], p0[0]], [pbase[1], p0[1]], lw=2.0, color=BLK, zorder=3)
    # nacelle: rounded body along the thrust axis
    nl, nw = 0.42, 0.13
    u = tdir; w = np.array([u[1], -u[0]])
    nac = np.array([p0 + s * u + c * w for s, c in [(-0.5 * nl, nw), (0.55 * nl, nw * 0.8), (0.62 * nl, 0), (0.55 * nl, -nw * 0.8), (-0.5 * nl, -nw)]])
    ax.add_patch(Polygon(nac, closed=True, fc='0.6', ec=BLK, lw=0.8, zorder=5))
    # propeller disc (thin ellipse perpendicular to the thrust axis) + hub
    pc = p0 + 0.66 * nl * u
    ang = np.degrees(np.arctan2(w[1], w[0]))
    ax.add_patch(matplotlib.patches.Ellipse(pc, 0.78, 0.05, angle=ang, fc='0.3', ec=BLK, lw=0.5, zorder=6))
    # thrust arrow
    arrow(ax, pc, pc + 1.25 * u, color=RED, lw=1.5, ms=10)
    lab = r'$T_f$' if key == 'f' else r'$T_r$'
    ztext(*(pc + 1.25 * u + np.array([0.1, 0.02])), lab, color=RED, fontsize=11, ha='left', va='bottom')

# ---- l1 dimension (below the fuselage, along x^b)
yoff = -1.0
for s0, s1 in [(-l1, 0), (0, l1)]:
    a0, a1 = body([[s0, yoff]])[0], body([[s1, yoff]])[0]
    ax.annotate('', xy=a1, xytext=a0, arrowprops=dict(arrowstyle='<|-|>', lw=0.6, color=GRY, mutation_scale=6), zorder=2)
    mid = body([[0.5 * (s0 + s1), yoff - 0.16]])[0]; ztext(mid[0], mid[1], r'$l_1$', ha='center', va='top', fontsize=9)
for s in [-l1, 0, l1]:
    a0, a1 = body([[s, 0.0]])[0], body([[s, yoff - 0.05]])[0]
    ax.plot([a0[0], a1[0]], [a0[1], a1[1]], lw=0.5, color=GRY, ls=(0, (3, 3)), zorder=1)

# ---- frames
O = np.array([-3.6, -1.75])
arrow(ax, O, O + [0.75, 0], lw=1.0, ms=8); arrow(ax, O, O + [0, 0.75], lw=1.0, ms=8)
ztext(*(O + [0.85, 0]), r'$x^{i}$', va='center', fontsize=10); ztext(*(O + [0, 0.85]), r'$z^{i}$', ha='center', fontsize=10)
xb_i, zb_i = np.array([np.cos(th), np.sin(th)]), np.array([-np.sin(th), np.cos(th)])
arrow(ax, (0, 0), 3.05 * xb_i, lw=1.0, ms=8); ztext(*(3.15 * xb_i), r'$x^{b}$', va='center', fontsize=10)
arrow(ax, (0, 0), 1.05 * zb_i, lw=1.0, ms=8); ztext(*(1.05 * zb_i + [-0.08, -0.12]), r'$z^{b}$', va='center', ha='right', fontsize=10)
ax.plot(0, 0, 'o', ms=4, color=BLK, mfc='w', mew=1.0, zorder=9)
# horizontal and vertical references through the CG
ax.plot([0, 3.5], [0, 0], ls=(0, (4, 3)), lw=0.6, color=GRY, zorder=1)

# ---- velocity, lift, drag, weight, moment
vd = np.array([np.cos(vt), np.sin(vt)])
arrow(ax, (0, 0), 1.65 * vd, color=BLU, lw=1.4, ms=10); ztext(*(1.1 * vd + [0.0, -0.17]), r'$\mathbf{v}$', color=BLU, fontsize=11, va='center', ha='center')
ld = np.array([-np.sin(vt), np.cos(vt)])
arrow(ax, (0, 0), 1.75 * ld, lw=1.4, ms=10); ztext(*(1.75 * ld + [-0.15, 0.05]), r'$L$', fontsize=11, ha='right')
arrow(ax, (0, 0), -0.95 * vd, lw=1.4, ms=10); ztext(*(-0.55 * vd + [0.0, -0.1]), r'$D$', fontsize=11, ha='center', va='top')
arrow(ax, (0, 0), (0, -1.45), lw=1.4, ms=10); ztext(0.1, -1.45, r'$mg$', fontsize=11, va='center')
ax.add_patch(Arc((0, 0), 1.0, 1.0, angle=0, theta1=195, theta2=345, lw=1.0, color=BLK, zorder=6))
arrow(ax, (0.5 * np.cos(np.deg2rad(338)), 0.5 * np.sin(np.deg2rad(338))), (0.5 * np.cos(np.deg2rad(348)), 0.5 * np.sin(np.deg2rad(348))), lw=1.0, ms=7)
ztext(-0.3, -0.62, r'$M_a$', fontsize=10, ha='right', va='top')

# ---- angles at the CG
angle_arc(ax, (0, 0), 2.35, 0, np.degrees(th), r'$\theta$', lab_r=2.52)
angle_arc(ax, (0, 0), 1.95, 0, np.degrees(vt), r'$\vartheta$', lab_r=2.12, offset=(0.0, -0.06))
angle_arc(ax, (0, 0), 2.75, np.degrees(th), np.degrees(th + iw), r'$i_w$', lab_r=2.95)
angle_arc(ax, (0, 0), 1.15, np.degrees(vt), np.degrees(th + iw), r'$\alpha$', lab_r=1.36)
# ---- tilt angles at the front nacelle: gamma from z^b, phi from the vertical
pf = body([nac_pos['f']])[0]
ax.plot([pf[0], pf[0] + 1.6 * zb_i[0]], [pf[1], pf[1] + 1.6 * zb_i[1]], ls=(0, (4, 3)), lw=0.6, color=GRY, zorder=1)
ax.plot([pf[0], pf[0]], [pf[1], pf[1] + 1.85], ls=(0, (4, 3)), lw=0.6, color=GRY, zorder=1)
angle_arc(ax, pf, 1.2, 90 - np.degrees(phi), 90 + np.degrees(th), r'$\gamma$', lab_r=1.38)
angle_arc(ax, pf, 1.6, 90 - np.degrees(phi), 90, r'$\phi$', lab_r=1.75)

fig.savefig(OUT+'fig1b_fbd.pdf', bbox_inches='tight', pad_inches=0.02)
plt.close(fig)
print('fig1 written')
