#!/usr/bin/env python3
import math
import queue
import random
import threading
import tkinter as tk
from collections import deque
from tkinter import ttk

import rclpy
from geometry_msgs.msg import Pose2D
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String


class DisplacementGui(Node):
    def __init__(self):
        super().__init__('displacement_gui')

        self.declare_parameter('command_topic', '/sim_displacement_command')
        self.declare_parameter('tracking_topic', '/tracking_enabled')
        self.declare_parameter('detected_topic', '/displacement_detected')
        self.declare_parameter('status_topic', '/recovery_status')
        self.declare_parameter('sim_status_topic', '/sim_displacement_status')
        self.declare_parameter('pose_topic', '/robot_pose')
        self.declare_parameter('default_dx', 0.3)
        self.declare_parameter('default_dy', 0.2)
        self.declare_parameter('default_dyaw_deg', 30.0)
        self.declare_parameter('default_dz', 0.0)
        self.declare_parameter('default_hold_time', 0.0)
        self.declare_parameter('step', 0.3)
        self.declare_parameter('max_offset', 1.0)

        self.command_pub = self.create_publisher(
            Float64MultiArray,
            self.get_parameter('command_topic').value, 10)

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.tracking_sub = self.create_subscription(
            Bool,
            self.get_parameter('tracking_topic').value,
            self.tracking_cb, latched)
        self.detected_sub = self.create_subscription(
            Bool,
            self.get_parameter('detected_topic').value,
            self.detected_cb, latched)
        self.status_sub = self.create_subscription(
            String,
            self.get_parameter('status_topic').value,
            self.status_cb, latched)
        self.sim_status_sub = self.create_subscription(
            String,
            self.get_parameter('sim_status_topic').value,
            self.sim_status_cb, 10)
        self.pose_sub = self.create_subscription(
            Pose2D,
            self.get_parameter('pose_topic').value,
            self.pose_cb, 10)

        self.command_queue = queue.Queue()
        self.lock = threading.Lock()
        self.tracking = False
        self.detected = False
        self.recovery_status = 'INIT'
        self.sim_status = 'idle'
        self.pose = None
        self.logs = deque(maxlen=40)
        self.log_dirty = True
        self.buttons = []
        self.closing = False
        self._ros_executor = SingleThreadedExecutor()
        self.executor = self._ros_executor
        self.ros_thread = None

        self.command_timer = self.create_timer(
            0.05, self.drain_commands)

        self.step = self.get_parameter('step').value
        self.max_offset = self.get_parameter('max_offset').value

        self.root = tk.Tk()
        self.root.title('Déplacement TurtleBot3 - Gazebo')
        self.root.geometry('640x560')
        self.root.minsize(560, 480)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.dx_var = tk.StringVar(
            value=f"{self.get_parameter('default_dx').value:.2f}")
        self.dy_var = tk.StringVar(
            value=f"{self.get_parameter('default_dy').value:.2f}")
        self.dyaw_var = tk.StringVar(
            value=f"{self.get_parameter('default_dyaw_deg').value:.1f}")
        self.dz_var = tk.StringVar(
            value=f"{self.get_parameter('default_dz').value:.2f}")
        self.hold_var = tk.StringVar(
            value=f"{self.get_parameter('default_hold_time').value:.1f}")

        self.tracking_var = tk.StringVar(value='Suivi : en attente')
        self.detected_var = tk.StringVar(value='Déplacement détecté : non')
        self.recovery_var = tk.StringVar(value='Récupération : INIT')
        self.sim_var = tk.StringVar(value='Déplacement Gazebo : idle')
        self.pose_var = tk.StringVar(value='Pose : -')

        self.build_ui()
        self.add_log('Fenêtre prête')
        self.root.after(100, self.refresh)

    def build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(4, weight=1)

        status_frame = ttk.LabelFrame(self.root, text='État')
        status_frame.grid(row=0, column=0, sticky='ew', padx=10, pady=8)
        status_frame.columnconfigure(1, weight=1)
        ttk.Label(status_frame, textvariable=self.tracking_var).grid(
            row=0, column=0, sticky='w', padx=8, pady=2)
        ttk.Label(status_frame, textvariable=self.detected_var).grid(
            row=1, column=0, sticky='w', padx=8, pady=2)
        ttk.Label(status_frame, textvariable=self.recovery_var).grid(
            row=2, column=0, sticky='w', padx=8, pady=2)
        ttk.Label(status_frame, textvariable=self.sim_var).grid(
            row=3, column=0, sticky='w', padx=8, pady=2)
        ttk.Label(status_frame, textvariable=self.pose_var).grid(
            row=4, column=0, sticky='w', padx=8, pady=2)

        values_frame = ttk.LabelFrame(self.root, text='Commande relative')
        values_frame.grid(row=1, column=0, sticky='ew', padx=10, pady=4)
        for index in range(5):
            values_frame.columnconfigure(index, weight=1)

        ttk.Label(values_frame, text='dx (m)').grid(
            row=0, column=0, padx=4, pady=2)
        ttk.Spinbox(
            values_frame, from_=-2.0, to=2.0, increment=0.05,
            textvariable=self.dx_var, width=8).grid(
            row=1, column=0, padx=4, pady=2)
        ttk.Label(values_frame, text='dy (m)').grid(
            row=0, column=1, padx=4, pady=2)
        ttk.Spinbox(
            values_frame, from_=-2.0, to=2.0, increment=0.05,
            textvariable=self.dy_var, width=8).grid(
            row=1, column=1, padx=4, pady=2)
        ttk.Label(values_frame, text='dyaw (deg)').grid(
            row=0, column=2, padx=4, pady=2)
        ttk.Spinbox(
            values_frame, from_=-180.0, to=180.0, increment=5.0,
            textvariable=self.dyaw_var, width=8).grid(
            row=1, column=2, padx=4, pady=2)
        ttk.Label(values_frame, text='dz (m)').grid(
            row=0, column=3, padx=4, pady=2)
        ttk.Spinbox(
            values_frame, from_=-0.5, to=0.5, increment=0.05,
            textvariable=self.dz_var, width=8).grid(
            row=1, column=3, padx=4, pady=2)
        ttk.Label(values_frame, text='maintien (s)').grid(
            row=0, column=4, padx=4, pady=2)
        ttk.Spinbox(
            values_frame, from_=0.0, to=10.0, increment=0.5,
            textvariable=self.hold_var, width=8).grid(
            row=1, column=4, padx=4, pady=2)

        action_frame = ttk.Frame(self.root)
        action_frame.grid(row=2, column=0, sticky='ew', padx=10, pady=6)
        for index in range(2):
            action_frame.columnconfigure(index, weight=1)

        apply_button = ttk.Button(
            action_frame, text='Déplacer maintenant',
            command=self.send_from_entries)
        apply_button.grid(row=0, column=0, sticky='ew', padx=4, pady=2)
        random_button = ttk.Button(
            action_frame, text='Déplacement aléatoire',
            command=self.send_random)
        random_button.grid(row=0, column=1, sticky='ew', padx=4, pady=2)
        self.buttons.extend([apply_button, random_button])

        quick_frame = ttk.LabelFrame(self.root, text='Déplacements rapides')
        quick_frame.grid(row=3, column=0, sticky='ew', padx=10, pady=4)
        for index in range(4):
            quick_frame.columnconfigure(index, weight=1)

        quick_actions = [
            ('+X', self.step, 0.0, 0.0),
            ('-X', -self.step, 0.0, 0.0),
            ('+Y', 0.0, self.step, 0.0),
            ('-Y', 0.0, -self.step, 0.0),
            ('+Yaw 45°', 0.0, 0.0, 45.0),
            ('-Yaw 45°', 0.0, 0.0, -45.0),
            ('Soulever 20 cm', 0.0, 0.0, 0.0),
        ]
        for index, (label, dx, dy, dyaw_deg) in enumerate(quick_actions):
            if label == 'Soulever 20 cm':
                command = lambda: self.send_command(0.0, 0.0, 0.2, 0.0, 2.0)
            else:
                command = (
                    lambda dx=dx, dy=dy, dyaw=math.radians(dyaw_deg):
                    self.send_command(dx, dy, 0.0, dyaw, 0.0)
                )
            button = ttk.Button(quick_frame, text=label, command=command)
            button.grid(
                row=index // 4, column=index % 4,
                sticky='ew', padx=3, pady=2)
            self.buttons.append(button)

        log_frame = ttk.LabelFrame(self.root, text='Journal')
        log_frame.grid(
            row=4, column=0, sticky='nsew', padx=10, pady=8)
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=8, width=72, state='disabled')
        self.log_text.grid(row=0, column=0, sticky='nsew')
        scrollbar = ttk.Scrollbar(
            log_frame, orient='vertical', command=self.log_text.yview)
        scrollbar.grid(row=0, column=1, sticky='ns')
        self.log_text.configure(yscrollcommand=scrollbar.set)

    def add_log(self, message):
        with self.lock:
            self.logs.append(message)
            self.log_dirty = True
        self.get_logger().info(message)

    def tracking_cb(self, msg):
        with self.lock:
            changed = self.tracking != msg.data
            self.tracking = msg.data
        if changed:
            self.add_log(f'Suivi : {"actif" if msg.data else "arrêté"}')

    def detected_cb(self, msg):
        with self.lock:
            changed = self.detected != msg.data
            self.detected = msg.data
        if changed:
            self.add_log(
                f'Déplacement détecté : {"oui" if msg.data else "non"}')

    def status_cb(self, msg):
        with self.lock:
            changed = self.recovery_status != msg.data
            self.recovery_status = msg.data
        if changed:
            self.add_log(f'Récupération : {msg.data}')

    def sim_status_cb(self, msg):
        with self.lock:
            changed = self.sim_status != msg.data
            self.sim_status = msg.data
        if changed:
            self.add_log(f'Déplacement Gazebo : {msg.data}')

    def pose_cb(self, msg):
        with self.lock:
            self.pose = (msg.x, msg.y, msg.theta)

    def drain_commands(self):
        while True:
            try:
                data = self.command_queue.get_nowait()
            except queue.Empty:
                return
            msg = Float64MultiArray()
            msg.data = data
            self.command_pub.publish(msg)

    def send_from_entries(self):
        try:
            dx = float(self.dx_var.get())
            dy = float(self.dy_var.get())
            dyaw = math.radians(float(self.dyaw_var.get()))
            dz = float(self.dz_var.get())
            hold = float(self.hold_var.get())
        except ValueError:
            self.add_log('Valeur invalide dans les champs')
            return
        self.send_command(dx, dy, dz, dyaw, hold)

    def send_random(self):
        amplitude = min(self.step, self.max_offset)
        dx = random.uniform(-amplitude, amplitude)
        dy = random.uniform(-amplitude, amplitude)
        dyaw = math.radians(random.uniform(-45.0, 45.0))
        self.dx_var.set(f'{dx:.2f}')
        self.dy_var.set(f'{dy:.2f}')
        self.dyaw_var.set(f'{math.degrees(dyaw):.1f}')
        self.dz_var.set('0.00')
        self.hold_var.set('0.0')
        self.send_command(dx, dy, 0.0, dyaw, 0.0)

    def send_command(self, dx, dy, dz, dyaw, hold_time):
        with self.lock:
            tracking = self.tracking
            sim_status = self.sim_status
        if not tracking:
            self.add_log('Commande refusée : le suivi n’est pas actif')
            return
        if sim_status in ('moving', 'holding', 'waiting_services',
                          'waiting_tracking'):
            self.add_log('Commande refusée : déplacement déjà en cours')
            return

        dx = max(-self.max_offset, min(self.max_offset, dx))
        dy = max(-self.max_offset, min(self.max_offset, dy))
        dz = max(-0.5, min(0.5, dz))
        dyaw = max(-math.pi, min(math.pi, dyaw))
        hold_time = max(0.0, min(10.0, hold_time))
        self.command_queue.put([dx, dy, dz, dyaw, hold_time])
        self.add_log(
            f'Commande envoyée : dx={dx:.2f}, dy={dy:.2f}, '
            f'dz={dz:.2f}, dyaw={math.degrees(dyaw):.1f}°, '
            f'maintien={hold_time:.1f}s')

    def refresh(self):
        with self.lock:
            tracking = self.tracking
            detected = self.detected
            recovery_status = self.recovery_status
            sim_status = self.sim_status
            pose = self.pose
            logs = list(self.logs)
            log_dirty = self.log_dirty
            self.log_dirty = False

        self.tracking_var.set(
            'Suivi : actif' if tracking else 'Suivi : arrêté / en attente')
        self.detected_var.set(
            f'Déplacement détecté : {"oui" if detected else "non"}')
        self.recovery_var.set(f'Récupération : {recovery_status}')
        self.sim_var.set(f'Déplacement Gazebo : {sim_status}')
        if pose is None:
            self.pose_var.set('Pose : -')
        else:
            self.pose_var.set(
                f'Pose : x={pose[0]:.3f}, y={pose[1]:.3f}, '
                f'theta={pose[2]:.3f}')

        enabled = (
            tracking
            and sim_status not in ('moving', 'holding', 'waiting_services',
                                   'waiting_tracking'))
        state = 'normal' if enabled else 'disabled'
        for button in self.buttons:
            button.configure(state=state)

        if log_dirty:
            self.log_text.configure(state='normal')
            self.log_text.delete('1.0', 'end')
            self.log_text.insert('end', '\n'.join(logs))
            self.log_text.configure(state='disabled')
            self.log_text.see('end')

        if not self.closing:
            self.root.after(100, self.refresh)

    def spin(self):
        self._ros_executor.spin()

    def run(self):
        self.ros_thread = threading.Thread(
            target=self.spin, name='displacement_gui_ros', daemon=True)
        self.ros_thread.start()
        self.root.mainloop()

    def close(self):
        self.closing = True
        self._ros_executor.shutdown()
        if self.ros_thread is not None:
            self.ros_thread.join(timeout=1.0)
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = DisplacementGui()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except tk.TclError as exc:
        node.get_logger().error(f'Impossible d’ouvrir la fenêtre Tkinter : {exc}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
