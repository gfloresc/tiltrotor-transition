"""Compare adaptive laws under identical (disturbed) conditions: gradient vs composite (concurrent learning)."""
import sys, numpy as np
import matplotlib
matplotlib.use('pdf')
import matplotlib.pyplot as plt
import sim_tiltrotor as S
import os
SIMDIR = os.path.dirname(os.path.abspath(__file__)) + '/'

plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm', 'font.size': 9,
                     'axes.formatter.use_mathtext': True, 'legend.frameon': True, 'legend.fancybox': False,
                     'legend.edgecolor': 'black', 'axes.grid': True, 'grid.color': '0.85', 'grid.linewidth': 0.5,
                     'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True, 'ytick.right': True,
                     'pdf.fonttype': 42, 'legend.fontsize': 8})
BLK, BLU, GRN, GRY = 'k', '#1f4e9c', '#2a7f62', '0.45'
pt = np.array([S.CL0_true, S.CLa_true])

def load(name):
    o = np.load(SIMDIR + name + '.npz'); t = o['t']; X = o['X']; ref = o['ref']; p = o['p']
    al = o['th_d'] + S.i_w - np.arctan2(X[:, 3], X[:, 1])
    return dict(t=t, ez=X[:, 2] - ref[:, 4], ex=X[:, 0] - ref[:, 0], perr=np.linalg.norm(p - pt, axis=1) / np.linalg.norm(pt),
                clhat=p[:, 0] + p[:, 1] * al, cltrue=pt[0] + pt[1] * al, p=p, V=np.hypot(X[:, 1], X[:, 3]),
                lam=o['lam'] if 'lam' in o.files else np.zeros_like(t))

def table(names):
    print('%-26s %8s %8s %8s %8s | %9s %9s | %8s %8s %8s' % ('case', 'pe@15', 'pe@25', 'pe@40', 'pe@90', 't<5%', 't<2%', 'ez trans', 'ez crz', 'ez back'))
    for n in names:
        d = load(n); t = d['t']; pe = d['perr']
        def at(s): return np.searchsorted(t, s)
        i5 = np.where(pe < 0.05)[0]; i2 = np.where(pe < 0.02)[0]
        last5 = t[np.where(pe >= 0.05)[0][-1]] if np.any(pe >= 0.05) else 0.0
        print('%-26s %8.3f %8.3f %8.3f %8.3f | %9s %9s | %8.4f %8.5f %8.4f   (last time >5%%: %.1f s) final p=(%.3f,%.3f)' % (
            n, pe[at(15)], pe[at(25)], pe[at(40)], pe[-1], ('%.1f' % t[i5[0]]) if len(i5) else 'never', ('%.1f' % t[i2[0]]) if len(i2) else 'never',
            np.abs(d['ez'][(t > 5) & (t < 25)]).max(), np.abs(d['ez'][(t > 26) & (t < 39)]).max(), np.abs(d['ez'][(t > 40) & (t < 80)]).max(), last5, d['p'][-1, 0], d['p'][-1, 1]))

def figure(grad, comp, out, label_comp='composite (concurrent learning)'):
    g, c = load(grad), load(comp); t = g['t']
    fig, ax = plt.subplots(2, 2, figsize=(6.9, 3.9))
    for a in ax.flat:
        for (ta, tb) in [(5, 25), (40, 80)]: a.axvspan(ta, tb, color='0.93', zorder=0, lw=0)
        a.set_xlim(0, t[-1])
    a = ax[0, 0]
    a.plot(t, g['perr'], color=GRY, lw=2.2, label='gradient law'); a.plot(t, c['perr'], color=BLK, lw=1.1, label=label_comp)
    a.set_ylabel(r'$\|\tilde{\pi}\|/\|\pi\|$'); a.legend(loc='upper right'); a.set_ylim(0, 0.25)
    a = ax[0, 1]
    m = g['V'] > 0.5
    a.plot(t[m], g['cltrue'][m], color=BLU, ls='-.', lw=1.0, label=r'$C_L(\alpha_d)$ plant')
    a.plot(t[m], g['clhat'][m], color=GRY, lw=2.2, label='gradient law'); a.plot(t[m], c['clhat'][m], color=BLK, ls=':', lw=1.4, label=label_comp)
    a.set_ylabel(r'lift coefficient at $\alpha_d$'); a.legend(loc='upper right'); a.set_ylim(0, 1.05)
    a = ax[1, 0]
    a.plot(t, g['ez'], color=GRY, lw=2.2, label='gradient law'); a.plot(t, c['ez'], color=BLK, lw=1.1, label=label_comp)
    a.set_ylabel(r'$e_z$ [m]'); a.set_xlabel('time [s]'); a.legend(loc='lower right'); a.set_ylim(-0.12, 0.08)
    a = ax[1, 1]
    a.plot(t, g['p'][:, 1] / pt[1], color=GRY, lw=2.2, label=r'$\hat C_{L_\alpha}/C_{L_\alpha}$ gradient'); a.plot(t, c['p'][:, 1] / pt[1], color=BLK, lw=1.1, label=r'$\hat C_{L_\alpha}/C_{L_\alpha}$ composite')
    a.plot(t, g['p'][:, 0] / pt[0], color=GRY, ls='--', lw=2.0, label=r'$\hat C_{L_0}/C_{L_0}$ gradient'); a.plot(t, c['p'][:, 0] / pt[0], color=BLK, ls='--', lw=1.0, label=r'$\hat C_{L_0}/C_{L_0}$ composite')
    a.axhline(1, color='0.6', lw=0.6); a.set_ylabel('normalized estimates'); a.set_xlabel('time [s]'); a.legend(loc='lower right', ncol=2); a.set_ylim(0.6, 1.4)
    fig.tight_layout(pad=0.3, w_pad=0.8, h_pad=0.5)
    fig.savefig(out, bbox_inches='tight', pad_inches=0.02); plt.close(fig)
    print('written', out)

if __name__ == '__main__':
    names = sys.argv[1:] or ['results', 'results_comp', 'results_comp_k10', 'results_comp_rawA', 'results_comp_rawB', 'results_comp_rawC', 'results_comp_rawD']
    import os
    table([n for n in names if os.path.exists(SIMDIR + n + '.npz')])
