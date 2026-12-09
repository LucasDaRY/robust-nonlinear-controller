#!/usr/bin/env python3
import sys
import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/smc_logs/latest_run.csv')
df = pd.read_csv(csv_path)

# Conversion en dictionnaire de tableaux NumPy pour éviter le bug Matplotlib/Pandas
data = {col: df[col].to_numpy() for col in df.columns}
t = data['t']
has_gt = df['x_gt'].notna().any()
has_obs = 'obstacle_active' in data and np.any(data['obstacle_active'] > 0.5)

# Création de la figure en ratio 16:9 (16x9 pouces * 240 DPI = 3840x2160 UHD)
fig, axes = plt.subplots(3, 2, figsize=(16, 9))
fig.suptitle(f'SMC Trajectory Tracking Analysis — {os.path.basename(csv_path)}', fontsize=13, fontweight='bold')

# 1. Trajectory X-Y
ax = axes[0, 0]
ax.plot(data['xd'], data['yd'], 'g--', linewidth=2, label='Desired trajectory $h_d$')
ax.plot(data['x_est'], data['y_est'], 'b-', linewidth=1.8, label='EKF state $(x, y)$')
ax.plot(data['hx'], data['hy'], 'c:', linewidth=1.5, label='Controlled output $h$')

valid_wheel = np.flatnonzero(np.isfinite(data['x_wheel']) & np.isfinite(data['y_wheel']))
if len(valid_wheel) > 0:
    i0 = valid_wheel[0]
    dx_w = data['x_wheel'] - data['x_wheel'][i0]
    dy_w = data['y_wheel'] - data['y_wheel'][i0]
    dpsi0 = data['psi_est'][i0] - data['psi_wheel'][i0]
    xw_aligned = data['x_est'][i0] + np.cos(dpsi0) * dx_w - np.sin(dpsi0) * dy_w
    yw_aligned = data['y_est'][i0] + np.sin(dpsi0) * dx_w + np.cos(dpsi0) * dy_w
    ax.plot(xw_aligned, yw_aligned, color='orange', alpha=0.75, linewidth=1.2, label='Wheel odom (/odom, aligned)')

if has_gt:
    ax.plot(data['x_gt'], data['y_gt'], 'r-.', linewidth=1.3, label='Gazebo Ground Truth')

ax.set_xlabel('X [m]')
ax.set_ylabel('Y [m]')
ax.set_title('1. Planar Trajectory (X vs Y)')
ax.axis('equal')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 2. Outputs vs Reference over time
ax = axes[0, 1]
ax.plot(t, data['xd'], 'g--', label='$x_d(t)$')
ax.plot(t, data['hx'], 'b-', label='$h_x(t)$')
ax.plot(t, data['yd'], 'm--', label='$y_d(t)$')
ax.plot(t, data['hy'], 'c-', label='$h_y(t)$')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Position [m]')
ax.set_title('2. Controlled Outputs $h(t)$ vs Trajectory $h_d(t)$')

# 3. Tracking Errors & Sliding Surface
ax = axes[1, 0]
ax.plot(t, data['err_x'], label='$\\tilde{x} = x_d - h_x$')
ax.plot(t, data['err_y'], label='$\\tilde{y} = y_d - h_y$')
ax.plot(t, data['err_norm'], 'k-', linewidth=1.6, label='$\\|\\tilde{p}\\|_2$')
ax.plot(t, data['sx'], '--', alpha=0.7, label='Sliding surface $s_x$')
ax.plot(t, data['sy'], '--', alpha=0.7, label='Sliding surface $s_y$')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Error [m]')
ax.set_title('3. Tracking Errors & Sliding Surface')

# 4. Linear Velocity Input (ua, ud, cmd)
ax = axes[1, 1]
ax.plot(t, data['ua_v'], '--', alpha=0.8, label='Equivalent $u_{a,v}$')
ax.plot(t, data['ud_v'], ':', alpha=0.8, label='Reaching $u_{d,v}$')
ax.plot(t, data['v_cmd'], 'b-', linewidth=1.8, label='Command $v_{cmd}$ [m/s]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Linear velocity [m/s]')
ax.set_title('4. Control Input: Linear Velocity $v$')

# 5. Angular Velocity Input (ua, ud, cmd)
ax = axes[2, 0]
ax.plot(t, data['ua_w'], '--', alpha=0.8, label='Equivalent $u_{a,\\omega}$')
ax.plot(t, data['ud_w'], ':', alpha=0.8, label='Reaching $u_{d,\\omega}$')
ax.plot(t, data['w_cmd'], 'r-', linewidth=1.8, label='Command $\\omega_{cmd}$ [rad/s]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Angular velocity [rad/s]')
ax.set_title('5. Control Input: Angular Velocity $\\omega$')

# 6. Disturbances & Wheel Slip
ax = axes[2, 1]
ax.plot(t, data['dist_x_est'], label='Est. disturbance $\\hat{d}_x$ [m/s]')
ax.plot(t, data['dist_y_est'], label='Est. disturbance $\\hat{d}_y$ [m/s]')
ax.plot(t, data['dist_norm_est'], 'k-', linewidth=1.5, label='$\\|\\hat{d}\\|_2$ [m/s]')
if df['wheel_slip_norm'].notna().any():
    ax.plot(t, data['wheel_slip_norm'], 'm-.', linewidth=1.4, label='EKF vs Wheel Odom drift [m]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Magnitude [m/s or m]')
ax.set_title('6. Estimated Disturbances & Slip')

# Surlignage des phases d'évitement d'obstacle + grille/légende sur les graphiques temporels
for idx, time_ax in enumerate([axes[0, 1], axes[1, 0], axes[1, 1], axes[2, 0], axes[2, 1]]):
    if has_obs:
        obs_mask = data['obstacle_active'] > 0.5
        time_ax.fill_between(
            t, 0, 1, where=obs_mask, color='gray', alpha=0.18,
            transform=time_ax.get_xaxis_transform(),
            label='Obstacle override' if idx == 0 else None
        )
    time_ax.grid(True, alpha=0.3)
    time_ax.legend(fontsize=8)

plt.tight_layout(rect=[0, 0, 1, 0.96])
out_png = csv_path.replace('.csv', '.png')
plt.savefig(out_png, dpi=240, bbox_inches='tight')
print(f'Saved UHD figure to {out_png}')
plt.show()