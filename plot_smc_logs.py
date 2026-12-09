#!/usr/bin/env python3
import sys
import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/smc_logs/latest_run.csv')
df = pd.read_csv(csv_path)
t = df['t'].to_numpy()
has_gt = df['x_gt'].notna().any()

fig, axes = plt.subplots(3, 2, figsize=(14, 12))
fig.suptitle(f'SMC Trajectory Tracking Analysis — {os.path.basename(csv_path)}', fontsize=13, fontweight='bold')

# 1. Trajectory X-Y
ax = axes[0, 0]
ax.plot(df['xd'], df['yd'], 'g--', linewidth=2, label='Desired trajectory $h_d$')
ax.plot(df['x_est'], df['y_est'], 'b-', linewidth=1.8, label='EKF state $(x, y)$')
ax.plot(df['hx'], df['hy'], 'c:', linewidth=1.5, label='Controlled output $h$')
if df['x_wheel'].notna().any():
    ax.plot(df['x_wheel'], df['y_wheel'], color='orange', alpha=0.7, linewidth=1.2, label='Wheel odom (/odom)')
if has_gt:
    ax.plot(df['x_gt'], df['y_gt'], 'r-.', linewidth=1.3, label='Gazebo Ground Truth')
ax.set_xlabel('X [m]')
ax.set_ylabel('Y [m]')
ax.set_title('1. Planar Trajectory (X vs Y)')
ax.axis('equal')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 2. Outputs vs Reference over time
ax = axes[0, 1]
ax.plot(t, df['xd'], 'g--', label='$x_d(t)$')
ax.plot(t, df['hx'], 'b-', label='$h_x(t)$')
ax.plot(t, df['yd'], 'm--', label='$y_d(t)$')
ax.plot(t, df['hy'], 'c-', label='$h_y(t)$')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Position [m]')
ax.set_title('2. Controlled Outputs $h(t)$ vs Trajectory $h_d(t)$')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 3. Tracking Errors & Sliding Surface
ax = axes[1, 0]
ax.plot(t, df['err_x'], label='$\\tilde{x} = x_d - h_x$')
ax.plot(t, df['err_y'], label='$\\tilde{y} = y_d - h_y$')
ax.plot(t, df['err_norm'], 'k-', linewidth=1.6, label='$\\|\\tilde{p}\\|_2$')
ax.plot(t, df['sx'], '--', alpha=0.7, label='Sliding surface $s_x$')
ax.plot(t, df['sy'], '--', alpha=0.7, label='Sliding surface $s_y$')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Error [m]')
ax.set_title('3. Tracking Errors & Sliding Surface')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 4. Linear Velocity Input (ua, ud, cmd)
ax = axes[1, 1]
ax.plot(t, df['ua_v'], '--', alpha=0.8, label='Equivalent $u_{a,v}$')
ax.plot(t, df['ud_v'], ':', alpha=0.8, label='Reaching $u_{d,v}$')
ax.plot(t, df['v_cmd'], 'b-', linewidth=1.8, label='Command $v_{cmd}$ [m/s]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Linear velocity [m/s]')
ax.set_title('4. Control Input: Linear Velocity $v$')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 5. Angular Velocity Input (ua, ud, cmd)
ax = axes[2, 0]
ax.plot(t, df['ua_w'], '--', alpha=0.8, label='Equivalent $u_{a,\\omega}$')
ax.plot(t, df['ud_w'], ':', alpha=0.8, label='Reaching $u_{d,\\omega}$')
ax.plot(t, df['w_cmd'], 'r-', linewidth=1.8, label='Command $\\omega_{cmd}$ [rad/s]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Angular velocity [rad/s]')
ax.set_title('5. Control Input: Angular Velocity $\\omega$')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

# 6. Disturbances & Wheel Slip
ax = axes[2, 1]
ax.plot(t, df['dist_x_est'], label='Est. disturbance $\\hat{d}_x$ [m/s]')
ax.plot(t, df['dist_y_est'], label='Est. disturbance $\\hat{d}_y$ [m/s]')
ax.plot(t, df['dist_norm_est'], 'k-', linewidth=1.5, label='$\\|\\hat{d}\\|_2$ [m/s]')
if df['wheel_slip_norm'].notna().any():
    ax.plot(t, df['wheel_slip_norm'], 'm-.', linewidth=1.4, label='EKF vs Wheel Odom drift [m]')
ax.set_xlabel('Time [s]')
ax.set_ylabel('Magnitude [m/s or m]')
ax.set_title('6. Estimated Disturbances & Slip')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

plt.tight_layout()
out_png = csv_path.replace('.csv', '.png')
plt.savefig(out_png, dpi=200)
print(f'Saved figure to {out_png}')
plt.show()