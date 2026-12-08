#!/usr/bin/env python3
"""
Génération des figures et métriques d'analyse pour le rapport SMC TurtleBot3.
Usage :
    python3 plot_smc_report.py ~/smc_results/01_nominal.csv ~/smc_results/02_perturbation.csv ~/smc_results/03_obstacle.csv
"""

# cp /tmp/smc_benchmark.csv ~/smc_results/01_nominal.csv
# cp /tmp/smc_benchmark.csv ~/smc_results/02_perturbation.csv
# cp /tmp/smc_benchmark.csv ~/smc_results/03_obstacle.csv
# python3 plot_smc_report.py ~/smc_results/01_nominal.csv ~/smc_results/02_perturbation.csv ~/smc_results/03_obstacle.csv

import csv
import math
import os
import sys
import numpy as np
import matplotlib.pyplot as plt


def pick_col(headers, candidates):
    lower_map = {h.lower(): h for h in headers}
    for cand in candidates:
        if cand.lower() in lower_map:
            return lower_map[cand.lower()]
    for cand in candidates:
        for h in headers:
            if cand.lower() in h.lower():
                return h
    return None


def load_benchmark_csv(filepath, lookahead_a=0.12):
    with open(filepath, 'r', newline='') as f:
        reader = csv.DictReader(f)
        headers = reader.fieldnames or []
        rows = list(reader)

    if not rows:
        raise ValueError(f'Fichier CSV vide : {filepath}')

    col_t = pick_col(headers, ['t', 'time', 'elapsed'])
    col_ekf_x = pick_col(headers, ['ekf_x', 'filt_x', 'filtered_x', 'x_ekf'])
    col_ekf_y = pick_col(headers, ['ekf_y', 'filt_y', 'filtered_y', 'y_ekf'])
    col_ekf_yaw = pick_col(headers, ['ekf_yaw', 'filt_yaw', 'filtered_yaw', 'yaw_ekf'])
    col_odom_x = pick_col(headers, ['odom_x', 'wheel_x', 'x_odom'])
    col_odom_y = pick_col(headers, ['odom_y', 'wheel_y', 'y_odom'])
    col_v = pick_col(headers, ['v', 'v_lin', 'cmd_v', 'linear_x'])
    col_w = pick_col(headers, ['w', 'w_ang', 'cmd_w', 'angular_z'])
    col_ex = pick_col(headers, ['ex', 'err_x', 'error_x'])
    col_ey = pick_col(headers, ['ey', 'err_y', 'error_y'])
    col_enorm = pick_col(headers, ['err_norm', 'e_norm', 'norm', 'error_norm'])

    def extract(col, default=np.nan):
        if col is None:
            return np.full(len(rows), default, dtype=float)
        vals = []
        for r in rows:
            try:
                v = float(r[col])
                vals.append(v if math.isfinite(v) else np.nan)
            except (ValueError, TypeError):
                vals.append(np.nan)
        return np.array(vals, dtype=float)

    t = extract(col_t)
    if np.all(np.isnan(t)):
        t = np.arange(len(rows)) * 0.05
    else:
        t = t - np.nanmin(t)

    ekf_x = extract(col_ekf_x)
    ekf_y = extract(col_ekf_y)
    ekf_yaw = extract(col_ekf_yaw, default=0.0)
    if np.nanmax(np.abs(ekf_yaw)) > 6.5:
        ekf_yaw = np.deg2rad(ekf_yaw)

    odom_x = extract(col_odom_x)
    odom_y = extract(col_odom_y)
    v = extract(col_v)
    w = extract(col_w)
    ex = extract(col_ex)
    ey = extract(col_ey)
    enorm = extract(col_enorm)
    if np.all(np.isnan(enorm)) and not np.all(np.isnan(ex)):
        enorm = np.hypot(ex, ey)

    # Point de sortie h(t) et trajectoire désirée hd(t) = h(t) + e(t)
    hx = ekf_x + lookahead_a * np.cos(ekf_yaw)
    hy = ekf_y + lookahead_a * np.sin(ekf_yaw)
    hdx = hx + ex
    hdy = hy + ey

    return {
        'name': os.path.splitext(os.path.basename(filepath))[0],
        't': t,
        'ekf_x': ekf_x,
        'ekf_y': ekf_y,
        'ekf_yaw': ekf_yaw,
        'odom_x': odom_x,
        'odom_y': odom_y,
        'hx': hx,
        'hy': hy,
        'hdx': hdx,
        'hdy': hdy,
        'v': v,
        'w': w,
        'ex': ex,
        'ey': ey,
        'enorm': enorm,
    }


def compute_metrics(d):
    valid_e = d['enorm'][~np.isnan(d['enorm'])]
    rms = float(np.sqrt(np.mean(valid_e ** 2))) if len(valid_e) else np.nan
    emax = float(np.max(valid_e)) if len(valid_e) else np.nan
    efin = float(valid_e[-1]) if len(valid_e) else np.nan

    valid_w = d['w'][~np.isnan(d['w'])]
    active_w = valid_w[np.abs(valid_w) > 0.02]
    flips = int(np.sum(np.diff(np.sign(active_w)) != 0)) if len(active_w) > 1 else 0
    dur = float(np.nanmax(d['t']) - np.nanmin(d['t']))
    flips_per_s = flips / dur if dur > 0 else 0.0

    if not np.isnan(d['ekf_x'][-1]) and not np.isnan(d['odom_x'][-1]):
        drift_fin = float(math.hypot(d['ekf_x'][-1] - d['odom_x'][-1], d['ekf_y'][-1] - d['odom_y'][-1]))
    else:
        drift_fin = np.nan

    return {
        'rms_cm': rms * 100.0,
        'max_cm': emax * 100.0,
        'fin_cm': efin * 100.0,
        'drift_cm': drift_fin * 100.0,
        'flips_s': flips_per_s,
    }


def main():
    if len(sys.argv) < 2:
        default_csv = '/tmp/smc_benchmark.csv'
        if os.path.exists(default_csv):
            files = [default_csv]
        else:
            print('Usage: python3 plot_smc_report.py <fichier1.csv> [fichier2.csv ...]')
            sys.exit(1)
    else:
        files = sys.argv[1:]

    datasets = [load_benchmark_csv(f) for f in files]
    out_dir = os.path.dirname(os.path.abspath(files[0]))

    plt.rcParams.update({
        'font.size': 10,
        'axes.grid': True,
        'grid.alpha': 0.35,
        'lines.linewidth': 1.8,
    })

    # --- FIGURE 1 : Trajectoires 2D (Référence vs EKF vs Odométrie Roues) ---
    n = len(datasets)
    fig1, axes1 = plt.subplots(1, n, figsize=(5.5 * n, 5.0), squeeze=False)
    for idx, d in enumerate(datasets):
        ax = axes1[0, idx]
        if not np.all(np.isnan(d['hdx'])):
            ax.plot(d['hdx'], d['hdy'], 'k--', label='Référence $h_d(t)$')
        ax.plot(d['hx'], d['hy'], 'tab:blue', label='EKF $h(t)$ (RF2O + IMU)')
        if not np.all(np.isnan(d['odom_x'])):
            ax.plot(d['odom_x'], d['odom_y'], 'tab:orange', alpha=0.8, label='Odométrie roues (/odom)')
        ax.scatter([d['hx'][0]], [d['hy'][0]], color='green', zorder=5, label='Départ')
        ax.scatter([d['hx'][-1]], [d['hy'][-1]], color='red', marker='x', s=60, zorder=5, label='Arrivée')
        ax.set_title(f"Trajectoire 2D — {d['name']}")
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.axis('equal')
        ax.legend(fontsize=8, loc='best')
    fig1.tight_layout()
    p1 = os.path.join(out_dir, 'fig1_trajectoires_2d.png')
    fig1.savefig(p1, dpi=300)

    # --- FIGURE 2 : Norme de l'erreur de suivi ||e(t)|| ---
    fig2, ax2 = plt.subplots(figsize=(9, 4.2))
    for d in datasets:
        m = compute_metrics(d)
        ax2.plot(d['t'], d['enorm'] * 100.0, label=f"{d['name']} (RMS={m['rms_cm']:.2f} cm, Fin={m['fin_cm']:.2f} cm)")
    ax2.axhline(9.0, color='tab:red', linestyle=':', linewidth=1.3, label='Seuil anti-windup (9.0 cm)')
    ax2.set_title("Évolution de la norme de l'erreur de suivi $\\|e(t)\\| = \\|h_d(t) - h(t)\\|$")
    ax2.set_xlabel('Temps [s]')
    ax2.set_ylabel('Erreur $\\|e(t)\\|$ [cm]')
    ax2.legend(loc='best')
    fig2.tight_layout()
    p2 = os.path.join(out_dir, 'fig2_erreur_convergence.png')
    fig2.savefig(p2, dpi=300)

    # --- FIGURE 3 : Commandes (v, w) et absence de chattering ---
    fig3, (ax_v, ax_w) = plt.subplots(2, 1, figsize=(9, 6.0), sharex=True)
    for d in datasets:
        ax_v.plot(d['t'], d['v'], label=d['name'])
        ax_w.plot(d['t'], d['w'], label=d['name'])

    ax_v.axhline(0.22, color='k', linestyle='--', linewidth=1.0, label='$v_{\\max} = 0.22$ m/s')
    ax_v.axhline(0.015, color='gray', linestyle=':', linewidth=1.0, label='$v_{\\min} = 0.015$ m/s')
    ax_v.set_ylabel('Vitesse linéaire $v$ [m/s]')
    ax_v.set_title('Signaux de commande SMC avec couche limite $\\tanh(s/\\epsilon)$')
    ax_v.legend(loc='best', fontsize=8)

    ax_w.axhline(0.95, color='k', linestyle='--', linewidth=1.0, label='$\\pm \\omega_{\\max} = \\pm 0.95$ rad/s')
    ax_w.axhline(-0.95, color='k', linestyle='--', linewidth=1.0)
    ax_w.set_xlabel('Temps [s]')
    ax_w.set_ylabel('Vitesse angulaire $\\omega$ [rad/s]')
    ax_w.legend(loc='best', fontsize=8)

    fig3.tight_layout()
    p3 = os.path.join(out_dir, 'fig3_commandes_chattering.png')
    fig3.savefig(p3, dpi=300)

    # --- TABLEAU DE SYNTHÈSE POUR LE RAPPORT ---
    print('\n==================== SYNTHÈSE POUR RAPPORT ====================')
    print(f"{'Scénario':<24} | {'RMS (cm)':>8} | {'Max (cm)':>8} | {'Fin (cm)':>8} | {'Écart EKF/Roues':>15} | {'Flips/s':>7}")
    print('-' * 82)
    for d in datasets:
        m = compute_metrics(d)
        print(
            f"{d['name']:<24} | {m['rms_cm']:8.2f} | {m['max_cm']:8.2f} | {m['fin_cm']:8.2f} | "
            f"{m['drift_cm']:12.2f} cm | {m['flips_s']:7.2f}"
        )
    print('===============================================================')
    print(f'Figures enregistrées dans : {out_dir}')
    print(f'  - {os.path.basename(p1)}')
    print(f'  - {os.path.basename(p2)}')
    print(f'  - {os.path.basename(p3)}')


if __name__ == '__main__':
    main()