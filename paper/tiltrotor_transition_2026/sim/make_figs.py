import numpy as np
import matplotlib
matplotlib.use('pdf')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import os
SIMDIR = os.path.dirname(os.path.abspath(__file__)) + "/"

# classic style of the group's papers: Times (STIX), blue solid states, red dashed second signals, black dashed
# references and limits, light phase backgrounds named above the top panel
plt.rcParams.update({
    'text.usetex': True, 'text.latex.preamble': r'\usepackage{mathptmx}\usepackage{amsmath}',
    'font.family': 'serif', 'font.serif': ['Times'], 'mathtext.fontset': 'stix',
    'axes.formatter.use_mathtext': True, 'axes.unicode_minus': False,
    'font.size': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'axes.linewidth': 0.6, 'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True, 'ytick.right': True,
    'legend.frameon': True, 'legend.fancybox': True, 'legend.edgecolor': '0.7', 'legend.framealpha': 0.9,
    'legend.handlelength': 2.0, 'legend.borderpad': 0.3, 'legend.labelspacing': 0.2, 'legend.columnspacing': 1.0,
    'axes.grid': True, 'grid.color': '0.85', 'grid.linewidth': 0.5, 'lines.linewidth': 1.0, 'pdf.fonttype': 42,
})
B, R, K = 'b', 'r', 'k'
STATE = dict(color=B, ls='-', lw=1.0)
REF = dict(color=K, ls='--', lw=0.9)
SEC = dict(color=R, ls='--', lw=1.0)
COLW, FULLW = 3.45, 7.0

o = np.load(SIMDIR + 'results.npz')
t = o['t']; X = o['X']; ref = o['ref']
x, vx, z, vz, th, thd, ga, gad = [X[:, i] for i in range(8)]
xd, vxd, zd = ref[:, 0], ref[:, 1], ref[:, 4]
thd_r = ref[:, 7]; th_d = o['th_d']
T = o['T']; tau = o['tau']; ug = o['u_g']; gam_d = o['gam_d']; sg = o['sg']; st = o['st']
phi = ga - th
d2 = np.rad2deg
# flight phases, each with its own light background (the same in every figure of the paper)
PHASES = [(0, 5, 'hover'), (5, 25, 'transition'), (25, 40, 'cruise'), (40, 80, 'back transition'), (80, 1e3, 'hover')]
PHASE_COLOR = {'hover': '#eef5ff', 'transition': '#fff3e3', 'cruise': '#ecf9ec', 'back transition': '#f6eefb'}


def shade(ax):
    for (ta, tb, ph) in PHASES:
        ax.axvspan(ta, tb, color=PHASE_COLOR[ph], zorder=0, lw=0)


def phase_names(ax, tend=90.0):
    # phase names above the top panel; the first hover is short, so its name starts at the left edge
    for (ta, tb, ph) in PHASES:
        tb = min(tb, tend)
        xm, ha = (ta + 0.3, 'left') if ta == 0 else (0.5 * (ta + tb), 'center')
        ax.text(xm, 1.015, ph.capitalize(), transform=ax.get_xaxis_transform(), ha=ha, va='bottom', fontsize=6.5)


def tag(ax, lab):
    ax.text(0.012, 0.95, lab, transform=ax.transAxes, ha='left', va='top', fontsize=8)


def finish(fig, name):
    fig.savefig(os.path.join(SIMDIR, '..', name), bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)


def stack(n, h):
    # n panels sharing the time axis, one column wide
    fig, ax = plt.subplots(n, 1, figsize=(COLW, h), sharex=True)
    for a in ax:
        shade(a); a.set_xlim(0, 90)
    phase_names(ax[0])
    ax[-1].set_xlabel('Time [s]')
    return fig, ax


def grid22(h):
    # 2 x 2 panels for the supplementary material
    fig, ax = plt.subplots(2, 2, figsize=(FULLW, h))
    for a in ax.flat:
        a.set_xlim(0, 90)
    for a in ax[1]:
        a.set_xlabel('Time [s]')
    return fig, ax


# ---------------- supplementary: translational tracking ----------------
fig, ax = grid22(3.4)
for a in ax.flat: shade(a)
for a in ax[0]: phase_names(a)
a = ax[0, 0]; tag(a, '(a)')
a.plot(t, vx, **STATE, label=r'$\dot x$'); a.plot(t, vxd, **REF, label=r'$\dot x_d$')
a.set_ylabel('Forward speed [m/s]'); a.legend(loc='upper right')
a = ax[0, 1]; tag(a, '(b)')
a.plot(t, z, **STATE, label=r'$z$'); a.plot(t, zd, **REF, label=r'$z_d$')
a.set_ylabel('Altitude [m]'); a.legend(loc='lower right'); a.set_ylim(19.0, 20.4)
a = ax[1, 0]; tag(a, '(c)')
a.plot(t, x - xd, **STATE, label=r'$e_x$'); a.plot(t, z - zd, **SEC, label=r'$e_z$')
a.set_ylabel('Position errors [m]'); a.legend(loc='lower right'); a.set_ylim(-1.1, 0.45)
a = ax[1, 1]; tag(a, '(d)')
a.plot(t, T, **STATE, label=r'$T$')
a.set_ylabel('Total thrust [N]'); a.legend(loc='upper right'); a.set_ylim(-1, 28)
fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
finish(fig, 'fig_translational.pdf')

# ---------------- supplementary: tilt and pitch loops ----------------
fig, ax = grid22(3.4)
for a in (ax[0, 0], ax[0, 1], ax[1, 1]): shade(a)
for a in ax[0]: phase_names(a)
a = ax[0, 0]; tag(a, '(a)')
a.plot(t, d2(ga), **STATE, label=r'$\gamma$'); a.plot(t, d2(gam_d), **REF, label=r'$\gamma_d$')
a.plot(t, d2(phi), **SEC, label=r'$\phi=\gamma-\theta$')
a.set_ylabel('Tilt angle [deg]'); a.legend(loc='center right'); a.set_ylim(-15, 105)
a = ax[0, 1]; tag(a, '(b)')
a.plot(t, d2(th), **STATE, label=r'$\theta$'); a.plot(t, d2(th_d), **REF, label=r'$\theta_d$')
a.plot(t, d2(thd_r), **SEC, label=r'$\theta_{\rm ref}$')
a.set_ylabel('Pitch angle [deg]'); a.legend(loc='lower center', ncol=3); a.set_ylim(-19, 11)
a = ax[1, 0]; tag(a, '(c)')
m = t <= 3.0
a.plot(t[m], sg[m], **STATE, label=r'$\sigma_\gamma$'); a.plot(t[m], st[m], **SEC, label=r'$\sigma_\theta$')
a.set_ylabel('Sliding variables'); a.set_xlabel('Time [s] (detail of the reaching phase)'); a.legend(loc='upper right')
a.set_xlim(0, 3)
a = ax[1, 1]; tag(a, '(d)')
a.plot(t, tau, **STATE, label=r'$\tau$ [N m]'); a.plot(t, ug, **SEC, label=r'$u_\gamma$ [rad/s$^2$]')
a.set_ylabel('Inner-loop inputs'); a.legend(loc='upper right'); a.set_ylim(-3, 3)
fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
finish(fig, 'fig_inner.pdf')

# ---------------- supplementary: trajectory in the vertical plane ----------------
fig, ax = plt.subplots(1, 1, figsize=(FULLW, 1.5))
ax.plot(x, z, **STATE, label='Trajectory'); ax.plot(xd, zd, **REF, label='Reference')
idx = [np.searchsorted(t, s) for s in [2, 8, 12, 16, 20, 24, 32, 44, 50, 56, 62, 68, 74, 79]]
fig.canvas.draw()
ax.set_xlim(-34, 684); ax.set_ylim(18.6, 21.6)
for i in idx:
    Lpx = 22.0
    p0 = ax.transData.transform((x[i], z[i]))
    p1 = p0 + Lpx * np.array([np.sin(phi[i]), np.cos(phi[i])])
    d1 = ax.transData.inverted().transform(p1)
    ax.annotate('', xy=(d1[0], d1[1]), xytext=(x[i], z[i]),
                arrowprops=dict(arrowstyle='-|>', color=R, lw=1.1, mutation_scale=8))
ax.plot([], [], color=R, lw=1.1, label='Thrust direction')
xs = [x[np.searchsorted(t, s_)] for s_ in (5, 25, 40, 80)]
for xa, xb, lab in [(-34, xs[0], 'hover'), (xs[0], xs[1], 'transition'), (xs[1], xs[2], 'cruise'),
                    (xs[2], xs[3], 'back transition'), (xs[3], 684, 'hover')]:
    ax.axvspan(xa, xb, color=PHASE_COLOR[lab], zorder=0, lw=0)
    if lab != 'hover':
        ax.text(0.5 * (xa + xb), 21.5, lab.capitalize(), ha='center', va='top', fontsize=7)
ax.text(-16, 20.0, 'Hover', rotation=90, ha='center', va='center', fontsize=7)
ax.text(xs[3] + 30, 20.0, 'Hover', rotation=90, ha='center', va='center', fontsize=7)
ax.set_xlabel(r'$x$ [m]'); ax.set_ylabel(r'$z$ [m]'); ax.legend(loc='lower center', ncol=3)
fig.tight_layout(pad=0.3)
finish(fig, 'fig_xz.pdf')
print('figures written')

# ---------------- supplementary: nominal vs disturbed ----------------
n = np.load(SIMDIR + 'results_nominal.npz')
xi_n = np.linalg.norm(np.array(n['xi']), axis=1); xi_d = np.linalg.norm(np.array(o['xi']), axis=1)
BENCH = r'$\|\xi(0)\|e^{-\underline{k}t}$'
fig, ax = plt.subplots(1, 2, figsize=(FULLW, 1.9))
for a in ax: shade(a); phase_names(a); a.set_xlim(0, 90); a.set_xlabel('Time [s]')
a = ax[0]; tag(a, '(a)')
a.semilogy(t, np.maximum(xi_n, 1e-9), **STATE, label='Nominal')
a.semilogy(t, xi_d, **SEC, label='With disturbances')
a.semilogy(t, xi_n[0] * np.exp(-1.0 * t), color=K, ls=':', lw=1.0, label='Ideal benchmark ' + BENCH)
a.set_ylim(1e-7, 1e5); a.set_ylabel(r'$\|\xi\|$'); a.legend(loc='upper right')
a = ax[1]; tag(a, '(b)')
a.plot(t, d2(n['th_d']), **STATE, label='Nominal')
a.plot(t, d2(o['th_d']), **SEC, label='With disturbances')
a.set_ylim(-19, 8); a.set_ylabel(r'$\theta_d$ [deg]'); a.legend(loc='lower right')
fig.tight_layout(pad=0.3, w_pad=0.8)
finish(fig, 'fig_nominal.pdf')
print('nominal figure written')

# ---------------- supplementary: adaptation ----------------
na = np.load(SIMDIR + 'results_noadapt.npz')
gr = np.load(SIMDIR + 'results_grad.npz')
import sim_tiltrotor as S
pt = np.array([S.CL0_true, S.CLa_true])
pe = np.linalg.norm(o['p'] - pt, axis=1) / np.linalg.norm(pt); pe_g = np.linalg.norm(gr['p'] - pt, axis=1) / np.linalg.norm(pt)
fig, ax = grid22(3.3)
for a in ax.flat: shade(a)
for a in ax[0]: phase_names(a)
a = ax[0, 0]; tag(a, '(a)')
a.plot(t, z - zd, **STATE, label='Adaptive, composite law')
a.plot(t, na['X'][:, 2] - na['ref'][:, 4], **SEC, label='Fixed nominal model')
a.set_ylim(-0.9, 0.7); a.set_ylabel(r'$e_z$ [m]'); a.legend(loc='lower right')
a = ax[0, 1]; tag(a, '(b)')
al_d = o['th_d'] + S.i_w - np.arctan2(vz, vx)
m = np.hypot(vx, vz) > 0.5
CLhat = o['p'][:, 0] + o['p'][:, 1] * al_d; CLtrue = S.CL0_true + S.CLa_true * al_d; CLnom = S.CL0 + S.CLa * al_d
a.plot(t[m], CLhat[m], **STATE, label=r'$\hat C_L(\alpha_d)$')
a.plot(t[m], CLtrue[m], **REF, label=r'$C_L(\alpha_d)$ (plant)')
a.plot(t[m], CLnom[m], **SEC, label='Nominal model')
a.set_ylabel(r'Lift coefficient at $\alpha_d$'); a.legend(loc='upper right'); a.set_ylim(0.0, 1.05)
a = ax[1, 0]; tag(a, '(c)')
a.plot(t, pe, **STATE, label='Composite law')
a.plot(t, pe_g, **SEC, label=r'Tracking-error term only ($\kappa=\kappa_c=0$)')
a.set_ylim(0, 1.25 * max(pe.max(), pe_g.max())); a.set_ylabel(r'$\|\tilde{\pi}\|/\|\pi\|$'); a.legend(loc='upper right')
a = ax[1, 1]; tag(a, '(d)')
a.plot(t, o['p'][:, 1] / pt[1], color=B, ls='-', lw=1.0, label=r'$\hat C_{L_\alpha}/C_{L_\alpha}$, composite')
a.plot(t, o['p'][:, 0] / pt[0], color=B, ls='--', lw=1.0, label=r'$\hat C_{L_0}/C_{L_0}$, composite')
a.plot(t, gr['p'][:, 1] / pt[1], color=R, ls='-', lw=1.0, label=r'$\hat C_{L_\alpha}/C_{L_\alpha}$, tracking only')
a.plot(t, gr['p'][:, 0] / pt[0], color=R, ls='--', lw=1.0, label=r'$\hat C_{L_0}/C_{L_0}$, tracking only')
a.axhline(1, color=K, lw=0.6, ls=':')
a.set_ylim(0.3, 1.45); a.set_ylabel('Normalized estimates')
a.legend(loc='lower right', ncol=2, fontsize=6.5, columnspacing=0.8, handlelength=1.8)
fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.4)
finish(fig, 'fig_adapt.pdf')
print('adaptation figure written')

# ================= figures of the paper, one column wide (the full ones above go to the supplementary material) =====
# ---------------- flight with disturbances: speed and thrust, position errors, tilt, pitch ----------------
fig, ax = stack(4, 4.05)
a = ax[0]; tag(a, '(a)')
a.plot(t, vx, **STATE, label=r'$\dot x$ [m/s]'); a.plot(t, vxd, **REF, label=r'$\dot x_d$ [m/s]')
a.plot(t, T, **SEC, label=r'$T$ [N]')
a.set_ylabel('Speed, thrust'); a.legend(loc='upper right', ncol=3, handlelength=1.6); a.set_ylim(-1, 31)
a = ax[1]; tag(a, '(b)')
a.plot(t, x - xd, **STATE, label=r'$e_x$'); a.plot(t, z - zd, **SEC, label=r'$e_z$')
a.set_ylabel('Errors [m]'); a.legend(loc='lower right', ncol=2); a.set_ylim(-1.1, 0.35)
a = ax[2]; tag(a, '(c)')
a.plot(t, d2(ga), **STATE, label=r'$\gamma$'); a.plot(t, d2(gam_d), **REF, label=r'$\gamma_d$')
a.plot(t, d2(phi), **SEC, label=r'$\phi=\gamma-\theta$')
a.set_ylabel('Tilt [deg]'); a.legend(loc='center right'); a.set_ylim(-15, 105)
a = ax[3]; tag(a, '(d)')
a.plot(t, d2(th), **STATE, label=r'$\theta$'); a.plot(t, d2(th_d), **REF, label=r'$\theta_d$')
a.plot(t, d2(thd_r), **SEC, label=r'$\theta_{\rm ref}$')
a.set_ylabel('Pitch [deg]'); a.legend(loc='lower center', ncol=3); a.set_ylim(-19, 11)
fig.align_ylabels(ax)
fig.tight_layout(pad=0.2, h_pad=0.25)
finish(fig, 'fig_flight.pdf')

# ---------------- translational error norm ----------------
fig, a = plt.subplots(1, 1, figsize=(COLW, 1.75))
shade(a); phase_names(a)
a.semilogy(t, np.maximum(xi_n, 1e-9), **STATE, label='Nominal')
a.semilogy(t, xi_d, **SEC, label='With disturbances')
a.semilogy(t, xi_n[0] * np.exp(-1.0 * t), color=K, ls=':', lw=1.0, label=BENCH)
a.set_ylim(1e-7, 1e5); a.set_xlim(0, 90); a.set_ylabel(r'$\|\xi\|$'); a.set_xlabel('Time [s]')
a.legend(loc='upper right')
fig.tight_layout(pad=0.2)
finish(fig, 'fig_xi.pdf')

# ---------------- adaptation: altitude error, parameter error, normalized estimates ----------------
fig, ax = stack(3, 3.1)
a = ax[0]; tag(a, '(a)')
a.plot(t, z - zd, **STATE, label='Composite law')
a.plot(t, na['X'][:, 2] - na['ref'][:, 4], **SEC, label='Frozen nominal lift')
a.set_ylim(-0.9, 0.85); a.set_ylabel(r'$e_z$ [m]'); a.legend(loc='lower right')
a = ax[1]; tag(a, '(b)')
a.plot(t, pe, **STATE, label='Composite law')
a.plot(t, pe_g, **SEC, label='Tracking term only')
a.set_ylim(0, 1.25 * max(pe.max(), pe_g.max())); a.set_ylabel(r'$\|\tilde{\pi}\|/\|\pi\|$'); a.legend(loc='upper right')
a = ax[2]; tag(a, '(c)')
a.plot(t, o['p'][:, 1] / pt[1], color=B, ls='-', lw=1.0)
a.plot(t, o['p'][:, 0] / pt[0], color=B, ls='--', lw=1.0)
a.plot(t, gr['p'][:, 1] / pt[1], color=R, ls='-', lw=1.0)
a.plot(t, gr['p'][:, 0] / pt[0], color=R, ls='--', lw=1.0)
a.axhline(1, color=K, lw=0.6, ls=':')
a.set_ylim(0.3, 1.45); a.set_ylabel('Normalized estimates')
a.legend(handles=[Line2D([], [], color=B, label='Composite'), Line2D([], [], color=R, label='Tracking only'),
                  Line2D([], [], color='0.3', label=r'$\hat C_{L_\alpha}/C_{L_\alpha}$'),
                  Line2D([], [], color='0.3', ls='--', label=r'$\hat C_{L_0}/C_{L_0}$')],
         loc='lower right', ncol=2, columnspacing=0.8, handlelength=1.8)
fig.align_ylabels(ax)
fig.tight_layout(pad=0.2, h_pad=0.25)
finish(fig, 'fig_adapt_compact.pdf')
print('compact figures written')
