import math
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import qos_profile_sensor_data


MECHANISMS = {
    'Popup': {
        'popup_deploy_joint': 45.0,
        'popup_plate_joint': -45.0,
        'popup_electric_joint': -45.0,
    },
    'Probe': {
        'probe_deploy_joint': 80.0,
        'probe_top_joint': -80.0,
        'probe_front_joint': -75.0,
    },
}


DEPLOYED_LIMITS = {
    'popup_electric_joint': (-45.0, -40.0),
}

POSES = {
    'Inspection': {
        'deployed': (),
        'joints': {'head_joint': 35.0, 'neck_joint': 8.0,
                   'large_eye_joint': 10.0},
    },
    'Terminal Access': {
        'deployed': ('Probe',),
        'joints': {'neck_joint': 5.0, 'large_eye_joint': 8.0,
                   'probe_deploy_joint': 80.0, 'probe_top_joint': -80.0,
                   'probe_front_joint': -15.0},
    },
    'Welding': {
        'deployed': ('Probe',),
        'joints': {'neck_joint': 10.0, 'large_eye_joint': 15.0,
                   'probe_deploy_joint': 80.0, 'probe_top_joint': -65.0,
                   'probe_front_joint': -40.0},
    },
    'Alert': {
        'deployed': ('Popup',),
        'joints': {'neck_joint': -8.0, 'large_eye_joint': -5.0,
                   'popup_electric_joint': -40.0},
    },
    'Joy': {
        'deployed': (),
        'joints': {'head_joint': -12.0, 'neck_joint': -12.0,
                   'large_eye_joint': -10.0,
                   'left_front_arm_joint': -18.0,
                   'right_front_arm_joint': -18.0,
                   'left_front_foot_joint': 18.0,
                   'right_front_foot_joint': 18.0},
    },
}


def interpolate(start, goal, fraction):
    fraction = min(1.0, max(0.0, fraction))
    blend = fraction * fraction * (3.0 - 2.0 * fraction)
    return {name: start[name] + blend * (goal[name] - start[name])
            for name in goal}


class ArticulationNode(Node):
    def __init__(self):
        super().__init__('articulation_gui')
        self.simulation_mode = self.declare_parameter('simulation_mode', False).value
        controllers_file = self.declare_parameter('controllers_file', '').value
        description = self.declare_parameter('robot_description', '').value
        self.continuous_joints = set()
        self.limits = {}
        self.positions = {}
        for joint in ET.fromstring(description).findall('joint'):
            kind = joint.attrib['type']
            if kind not in ('revolute', 'continuous'):
                continue
            if joint.find('mimic') is not None:
                raise ValueError('This prototype expects the V6 independent joints.')
            name = joint.attrib['name']
            if kind == 'continuous':
                self.continuous_joints.add(name)
            limit = joint.find('limit')
            low = -math.pi if kind == 'continuous' else float(limit.attrib['lower'])
            high = math.pi if kind == 'continuous' else float(limit.attrib['upper'])
            velocity = float(limit.attrib['velocity'])
            if velocity <= 0.0:
                raise ValueError(f'Invalid velocity for {name}')
            self.limits[name] = (low, high, velocity)
            self.positions[name] = min(high, max(low, 0.0))
        if self.simulation_mode:
            import yaml

            with open(controllers_file, encoding='utf-8') as stream:
                config = yaml.safe_load(stream)
            self.position_joints = tuple(config['joint_trajectory_controller']['ros__parameters']['joints'])
            drive = config['diff_drive_controller']['ros__parameters']
            self.wheel_groups = {
                'left': tuple(drive['left_wheel_names']),
                'right': tuple(drive['right_wheel_names'])
            }
            if not all(self.wheel_groups.values()):
                raise ValueError('Both drive groups must contain wheel joints')
            self.wheel_joints = self.wheel_groups['left'] + self.wheel_groups['right']
            self.wheel_radius = float(drive['wheel_radius'])
            self.wheel_separation = float(drive['wheel_separation']) * float(drive.get('wheel_separation_multiplier', 1.0))
            self.wheel_radii = {side: self.wheel_radius * float(drive.get(side + '_wheel_radius_multiplier', 1.0))
                                for side in self.wheel_groups}
            if not all(math.isfinite(value) and value > 0.0 for value in
                       (self.wheel_separation, *self.wheel_radii.values())):
                raise ValueError('Invalid differential drive geometry')
            configured = self.position_joints + self.wheel_joints
            if len(set(configured)) != len(configured) or set(configured) != set(self.limits):
                raise ValueError('Controller joint lists do not match the robot description')
            if not set(self.wheel_joints) <= self.continuous_joints:
                raise ValueError('Wheel controller contains a non-continuous joint')
            self.max_drive_speed = min(self.limits[name][2] * self.wheel_radii[side]
                                       for side, names in self.wheel_groups.items() for name in names)
            self.positions = {name: self.positions[name] for name in self.position_joints}
            self.feedback_positions = {}
            self.feedback_velocities = {}
            self.feedback_efforts = {}
            self.last_feedback_wall = None
            self.trajectory_pub = self.create_publisher(
                JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
            self.drive_pub = self.create_publisher(
                TwistStamped, '/diff_drive_controller/cmd_vel', 10)
            self.feedback_sub = self.create_subscription(
                JointState, '/joint_states', self.receive_feedback, qos_profile_sensor_data)
        else:
            self.publisher = self.create_publisher(JointState, '/joint_states', 10)

    def receive_feedback(self, message):
        self.last_feedback_wall = time.monotonic()
        for values, destination in ((message.position, self.feedback_positions),
                                    (message.velocity, self.feedback_velocities),
                                    (message.effort, self.feedback_efforts)):
            for name, value in zip(message.name, values):
                if name in self.limits and math.isfinite(value):
                    destination[name] = value
        for name in self.position_joints:
            if name in self.feedback_positions:
                value = self.feedback_positions[name]
                if name in self.continuous_joints:
                    value = math.remainder(value, 2.0 * math.pi)
                self.positions[name] = value

    def ready(self):
        return (all(name in self.feedback_positions for name in self.position_joints + self.wheel_joints)
                and self.trajectory_pub.get_subscription_count() > 0
                and self.drive_pub.get_subscription_count() > 0)

    def position_error(self, name, target):
        error = target - self.positions[name]
        if name in self.continuous_joints:
            error = math.remainder(error, 2.0 * math.pi)
        return error

    def send_trajectory(self, targets, minimum_duration=0.5):
        if self.trajectory_pub.get_subscription_count() == 0:
            return None
        duration = max(minimum_duration, max(
            1.5 * abs(self.position_error(name, targets[name])) / self.limits[name][2]
            for name in self.position_joints))
        point = JointTrajectoryPoint()
        point.positions = [float(targets[name]) for name in self.position_joints]
        point.velocities = [0.0] * len(self.position_joints)
        nanoseconds = math.ceil(duration * 1e9)
        point.time_from_start.sec = nanoseconds // 1000000000
        point.time_from_start.nanosec = nanoseconds % 1000000000
        message = JointTrajectory()
        message.joint_names = list(self.position_joints)
        message.points = [point]
        self.trajectory_pub.publish(message)
        return nanoseconds / 1e9

    def send_drive_velocity(self, linear, angular):
        if self.drive_pub.get_subscription_count() == 0:
            return False
        if not math.isfinite(linear) or not math.isfinite(angular):
            return False
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = float(linear)
        message.twist.angular.z = float(angular)
        self.drive_pub.publish(message)
        return True

    def stop_base(self):
        return self.send_drive_velocity(0.0, 0.0)

    def publish_positions(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self.positions)
        message.position = list(self.positions.values())
        self.publisher.publish(message)


class ArticulationGUI:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.sliders = {}
        self.variables = {}
        self.mechanisms = {}
        self.last_update = time.monotonic()
        self.pending_pose = None
        self.pose_buttons = []
        self.mechanism_joints = set()
        root.title('T3-M4 | Gazebo controls' if node.simulation_mode else 'T3-M4 | Kinematic controls (RViz only)')
        banner = ('Gazebo simulation — sliders command targets; actual feedback is shown separately.'
                  if node.simulation_mode else 'Visualization only — collision checking is not implemented.')
        ttk.Label(root, text=banner).pack(padx=8, pady=5)
        controls = ttk.Frame(root, padding=8)
        controls.pack(fill='x')
        self.center_button = ttk.Button(controls, text='Center', command=self.center)
        self.center_button.pack(side='left', padx=3)
        self.pose_status = tk.StringVar(value='Manual control')
        ttk.Label(controls, textvariable=self.pose_status).pack(side='right', padx=3)
        presets = ttk.Frame(root, padding=(8, 0, 8, 4))
        presets.pack(fill='x')
        for name in POSES:
            button = ttk.Button(presets, text=name, command=lambda n=name: self.select_pose(n))
            button.pack(side='left', expand=True, fill='x', padx=2)
            self.pose_buttons.append(button)
        tabs = ttk.Notebook(root)
        self.tabs = tabs
        tabs.pack(fill='both', expand=True, padx=8, pady=5)
        mechanism_joints = self.mechanism_joints
        for name, angles in MECHANISMS.items():
            frame = ttk.Frame(tabs, padding=8)
            tabs.add(frame, text=name)
            goal = {joint: math.radians(angle) for joint, angle in angles.items()}
            for joint, value in goal.items():
                low, high, _ = node.limits[joint]
                if not low - 1e-8 <= value <= high + 1e-8:
                    raise ValueError(f'{joint} deployment exceeds URDF limits')
                if not low - 1e-8 <= 0.0 <= high + 1e-8:
                    raise ValueError(f'{joint} URDF limits must include 0 degrees for retraction')
                goal[joint] = min(high, max(low, value))
            mechanism_joints.update(goal)
            state = tk.StringVar(value='Retracted')
            info = {'goal': goal, 'state': state, 'segments': [], 'active': None,
                    'mode': 'Retracted'}
            self.mechanisms[name] = info
            ttk.Label(frame, textvariable=state).grid(row=0, column=0, columnspan=2, pady=5)
            info['deploy'] = ttk.Button(frame, text='Deploy', command=lambda n=name: self.deploy(n))
            info['deploy'].grid(row=1, column=0, sticky='ew', padx=4)
            info['retract'] = ttk.Button(frame, text='Retract', command=lambda n=name: self.retract(n))
            info['retract'].grid(row=1, column=1, sticky='ew', padx=4)
            adjustable = ('popup_electric_joint',) if name == 'Popup' else tuple(goal)
            info['adjustable'] = adjustable
            for row, joint in enumerate(adjustable, start=2):
                self.add_slider(frame, joint, row, 0, span=2)
            self.set_mode(info, 'Retracted')
        frame = ttk.Frame(tabs, padding=8)
        tabs.add(frame, text='Other joints')
        other = [name for name in node.positions if name not in mechanism_joints]
        rows = (len(other) + 1) // 2
        for index, name in enumerate(other):
            self.add_slider(frame, name, index % rows, index // rows)
        self.root.after(0, self.update)

    def add_slider(self, parent, name, row, column, span=1):
        low, high, _ = self.node.limits[name]
        variable = tk.DoubleVar(value=math.degrees(self.node.positions[name]))
        scale = tk.Scale(parent, label=name + ' (deg)', orient='horizontal',
                         from_=math.degrees(low), to=math.degrees(high),
                         resolution=0.1, length=270, variable=variable)
        scale.grid(row=row, column=column, columnspan=span, sticky='ew', padx=4)
        self.sliders[name] = scale
        self.variables[name] = variable

    def set_mode(self, info, mode):
        info['mode'] = mode
        info['state'].set(mode)
        for joint in info['adjustable']:
            low, high = self.slider_limits(joint, deployed=(mode == 'Deployed'))
            self.sliders[joint].configure(from_=math.degrees(low), to=math.degrees(high),
                                          state='normal' if mode == 'Deployed' else 'disabled')
            if mode == 'Deployed':
                self.set_target(joint, self.node.positions[joint])
        info['deploy'].configure(state='normal' if mode == 'Retracted' else 'disabled')
        info['retract'].configure(state='normal' if mode == 'Deployed' else 'disabled')

    def slider_limits(self, joint, deployed=True):
        low, high, _ = self.node.limits[joint]
        if deployed and joint in DEPLOYED_LIMITS:
            minimum, maximum = map(math.radians, DEPLOYED_LIMITS[joint])
            low, high = max(low, minimum), min(high, maximum)
            if low > high:
                raise ValueError(f'{joint} operational limits do not overlap URDF limits')
        return low, high

    def set_target(self, joint, radians):
        low, high = self.slider_limits(joint)
        self.variables[joint].set(math.degrees(min(high, max(low, radians))))

    def busy(self):
        return any(info['active'] is not None for info in self.mechanisms.values())

    def set_pose_controls(self):
        enabled = not self.busy() and self.pending_pose is None
        state = 'normal' if enabled else 'disabled'
        self.center_button.configure(state=state)
        for button in self.pose_buttons:
            button.configure(state=state)
        for info in self.mechanisms.values():
            manual = self.pending_pose is None
            info['deploy'].configure(state='normal' if manual and info['mode'] == 'Retracted' else 'disabled')
            info['retract'].configure(state='normal' if manual and info['mode'] == 'Deployed' else 'disabled')

    def center(self):
        if self.busy() or self.pending_pose is not None:
            return
        self.center_targets()
        self.pose_status.set('Centered')

    def center_targets(self):
        for joint in self.variables:
            if joint not in self.mechanism_joints:
                self.set_target(joint, 0.0)
        for info in self.mechanisms.values():
            if info['mode'] == 'Deployed':
                for joint in info['adjustable']:
                    self.set_target(joint, info['goal'][joint])

    def select_pose(self, name):
        if self.busy() or self.pending_pose is not None:
            return
        self.pending_pose = name
        self.pose_status.set(f'Preparing {name}')
        desired = POSES[name]['deployed']
        for mechanism, info in self.mechanisms.items():
            if mechanism not in desired and info['mode'] == 'Deployed':
                self.retract(mechanism)
        for mechanism, info in self.mechanisms.items():
            if mechanism in desired and info['mode'] == 'Retracted':
                self.deploy(mechanism)
        self.set_pose_controls()
        self.finish_pose()

    def finish_pose(self):
        if self.pending_pose is None or self.busy():
            return
        name = self.pending_pose
        self.center_targets()
        for joint, angle in POSES[name]['joints'].items():
            if joint not in self.variables:
                raise ValueError(f'Unknown or non-adjustable pose joint: {joint}')
            self.set_target(joint, math.radians(angle))
        self.pending_pose = None
        self.pose_status.set(name)
        self.set_pose_controls()

    def start_segment(self, info, now):
        if not info['segments']:
            info['active'] = None
            self.set_mode(info, 'Deployed' if info['mode'] == 'Deploying' else 'Retracted')
            return
        goal = info['segments'].pop(0)
        start = {name: self.node.positions[name] for name in goal}
        duration = max(2.0, max(1.5 * abs(goal[name] - start[name]) / self.node.limits[name][2]
                                for name in goal))
        info['active'] = (start, goal, now, duration)

    def deploy(self, name):
        info = self.mechanisms[name]
        if info['mode'] != 'Retracted':
            return
        self.set_mode(info, 'Deploying')
        info['segments'] = [dict(info['goal'])]
        self.start_segment(info, time.monotonic())
        self.set_pose_controls()

    def retract(self, name):
        info = self.mechanisms[name]
        if info['mode'] != 'Deployed':
            return
        self.set_mode(info, 'Retracting')
        info['segments'] = [dict(info['goal']), {joint: 0.0 for joint in info['goal']}]
        self.start_segment(info, time.monotonic())
        self.set_pose_controls()

    def update(self):
        if not rclpy.ok():
            self.root.quit()
            return
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self.last_update))
        self.last_update = now
        locked = set()
        for info in self.mechanisms.values():
            if info['mode'] != 'Deployed':
                locked.update(info['goal'])
            if info['active'] is None:
                continue
            start, goal, begin, duration = info['active']
            fraction = (now - begin) / duration
            for joint, value in interpolate(start, goal, fraction).items():
                self.node.positions[joint] = value
                if joint in self.variables:
                    self.variables[joint].set(math.degrees(value))
            if fraction >= 1.0:
                self.start_segment(info, now)
        self.finish_pose()
        self.set_pose_controls()
        for joint, variable in self.variables.items():
            if joint in locked:
                continue
            low, high = self.slider_limits(joint)
            velocity = self.node.limits[joint][2]
            target = min(high, max(low, math.radians(variable.get())))
            current = self.node.positions[joint]
            delta = min(velocity * dt, max(-velocity * dt, target - current))
            self.node.positions[joint] = current + delta
        self.node.publish_positions()
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(33, self.update)



class SimulationArticulationGUI(ArticulationGUI):
    def __init__(self, root, node):
        self.queue = []
        self.active_motion = None
        self.last_command = 0.0
        self.last_feedback_display = 0.0
        self.targets = {name: self.clamp(name, value, node) for name, value in node.positions.items()}
        super().__init__(root, node)
        self.drive_direction = None
        self.wheel_groups = node.wheel_groups
        self.last_drive_send = 0.0
        self.last_drive_sim_time = None
        self.ramped_drive_command = (0.0, 0.0)
        self.feedback_status = tk.StringVar(value='Connected to simulated hardware')
        ttk.Label(root, textvariable=self.feedback_status).pack(padx=8, pady=4)
        self.add_drive_tab()
        for name, info in self.mechanisms.items():
            if self.reached({joint: 0.0 for joint in info['goal']}):
                self.set_mode(info, 'Retracted')
            elif self.reached(info['goal']):
                self.set_mode(info, 'Deployed')
            else:
                self.set_mode(info, 'Unknown')
        for name, variable in self.variables.items():
            if name not in self.mechanism_joints:
                self.set_target(name, self.targets[name])
        self.slider_snapshot = self.read_sliders()
        self.set_pose_controls()
        root.protocol('WM_DELETE_WINDOW', self.close)

    @staticmethod
    def clamp(name, value, node):
        low, high, _ = node.limits[name]
        return min(high, max(low, value))

    def read_sliders(self):
        return {name: variable.get() for name, variable in self.variables.items()}

    def reached(self, goals):
        return all(abs(self.node.position_error(name, target)) <= math.radians(2.0)
                   and abs(self.node.feedback_velocities.get(name, float('inf'))) <= 0.1
                   for name, target in goals.items())

    def add_drive_tab(self):
        frame = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(frame, text='Drive')
        maximum = self.node.max_drive_speed
        self.drive_speed = tk.DoubleVar(value=min(0.2, maximum))
        self.drive_status = tk.StringVar(value='Stopped')
        self.drive_feedback = tk.StringVar(value='Waiting for wheel feedback')
        ttk.Label(frame, text='Click a direction to move. Stop or Esc to stop.').grid(
            row=0, column=0, columnspan=3, pady=(4, 10))
        tk.Scale(frame, label='Drive speed (m/s; turn uses equivalent rim speed)', orient='horizontal',
                 from_=0.0, to=maximum, resolution=0.02, length=300,
                 variable=self.drive_speed).grid(row=1, column=0, columnspan=3, sticky='ew', pady=6)
        for label, direction, row, column in (
                ('Forward', 'forward', 2, 1), ('Left', 'left', 3, 0),
                ('Right', 'right', 3, 2), ('Reverse', 'reverse', 4, 1)):
            button = ttk.Button(frame, text=label,
                                command=lambda d=direction: self.begin_drive(d))
            button.grid(row=row, column=column, sticky='ew', padx=4, pady=4, ipady=6)
        ttk.Button(frame, text='Stop', command=self.stop_drive).grid(
            row=3, column=1, sticky='ew', padx=4, pady=4, ipady=6)
        ttk.Label(frame, textvariable=self.drive_status).grid(row=5, column=0, columnspan=3, pady=8)
        ttk.Label(frame, textvariable=self.drive_feedback).grid(row=6, column=0, columnspan=3, pady=4)
        for column in range(3):
            frame.columnconfigure(column, weight=1)
        self.root.bind('<Escape>', lambda event: self.stop_drive(), add='+')
        self.tabs.bind('<<NotebookTabChanged>>', self.on_drive_tab_changed, add='+')
        self.drive_tab = frame

    def drive_target(self):
        speed = min(self.node.max_drive_speed, max(0.0, self.drive_speed.get()))
        angular = 2.0 * speed / self.node.wheel_separation
        return {
            None: (0.0, 0.0),
            'forward': (speed, 0.0),
            'reverse': (-speed, 0.0),
            'left': (0.0, angular),
            'right': (0.0, -angular),
        }[self.drive_direction]

    def drive_ready(self):
        last = self.node.last_feedback_wall
        return (self.node.ready() and last is not None and
                time.monotonic() - last <= 1.0)

    def begin_drive(self, direction):
        if not self.drive_ready():
            self.stop_drive()
            self.drive_status.set('Drive unavailable: waiting for feedback')
            return
        if self.drive_direction == direction:
            return
        if self.drive_direction is None:
            self.last_drive_sim_time = self.node.get_clock().now().nanoseconds / 1e9
        self.drive_direction = direction
        self.update_drive(force=True)

    def stop_drive(self):
        self.drive_direction = None
        self.ramped_drive_command = (0.0, 0.0)
        self.last_drive_sim_time = None
        if self.node.stop_base():
            self.drive_status.set('Stopped')
        else:
            self.drive_status.set('Drive unavailable: controller disconnected')

    def on_drive_tab_changed(self, event):
        if self.drive_direction is not None and self.tabs.select() != str(self.drive_tab):
            self.stop_drive()

    def update_drive(self, force=False):
        if self.drive_direction is None:
            return
        if not self.drive_ready():
            self.stop_drive()
            self.drive_status.set('Drive stopped: feedback unavailable')
            return
        now = time.monotonic()
        if not force and now - self.last_drive_send < 0.1:
            return
        sim_time = self.node.get_clock().now().nanoseconds / 1e9
        previous = self.last_drive_sim_time
        if previous is not None and sim_time < previous:
            self.stop_drive()
            self.drive_status.set('Drive stopped: simulation clock reset')
            return
        self.last_drive_sim_time = sim_time
        dt = 0.0 if previous is None else min(0.25, max(0.0, sim_time - previous))
        target = self.drive_target()
        linear, angular = self.ramped_drive_command
        linear_step = 12.5 * min(self.node.wheel_radii.values()) * dt
        angular_step = 2.0 * linear_step / self.node.wheel_separation
        next_linear = linear + min(linear_step, max(-linear_step, target[0] - linear))
        next_angular = angular + min(angular_step, max(-angular_step, target[1] - angular))
        demand = abs(next_linear) + abs(next_angular) * self.node.wheel_separation / 2.0
        if demand > self.node.max_drive_speed:
            scale = self.node.max_drive_speed / demand
            next_linear *= scale
            next_angular *= scale
        if self.node.send_drive_velocity(next_linear, next_angular):
            self.ramped_drive_command = (next_linear, next_angular)
            self.last_drive_send = now
            self.drive_status.set(f'{self.drive_direction.capitalize()} | Target: '
                                  f'{target[0]:.2f} m/s, {target[1]:.2f} rad/s')
        else:
            self.stop_drive()

    def busy(self):
        return self.active_motion is not None or bool(self.queue) or self.pending_pose is not None

    def set_pose_controls(self):
        idle = not self.busy()
        state = 'normal' if idle else 'disabled'
        self.center_button.configure(state=state)
        for button in self.pose_buttons:
            button.configure(state=state)
        for name, slider in self.sliders.items():
            adjustable = name not in self.mechanism_joints or any(
                name in info['adjustable'] and info['mode'] == 'Deployed'
                for info in self.mechanisms.values())
            slider.configure(state='normal' if idle and adjustable else 'disabled')
        for info in self.mechanisms.values():
            info['deploy'].configure(state='normal' if idle and info['mode'] == 'Retracted' else 'disabled')
            info['retract'].configure(state='normal' if idle and info['mode'] in ('Deployed', 'Unknown') else 'disabled')

    def manual_joints(self):
        return {name for name in self.variables if name not in self.mechanism_joints} | {
            name for info in self.mechanisms.values() if info['mode'] == 'Deployed'
            for name in info['adjustable']}

    def slider_targets(self, names):
        goals = {}
        for name in names:
            low, high = self.slider_limits(name)
            goals[name] = min(high, max(low, math.radians(self.variables[name].get())))
        return goals

    def submit(self, goals, minimum_duration):
        targets = dict(self.targets)
        targets.update({name: self.clamp(name, value, self.node) for name, value in goals.items()})
        duration = self.node.send_trajectory(targets, minimum_duration)
        if duration is None:
            self.pose_status.set('Trajectory controller unavailable')
            return None
        self.targets = targets
        self.last_command = time.monotonic()
        return duration

    def queue_deploy(self, name):
        self.queue.append((name, 'Deploying', dict(self.mechanisms[name]['goal']), 'Deployed'))

    def queue_retract(self, name):
        info = self.mechanisms[name]
        goal = dict(info['goal'])
        if name != 'Popup' or (info['mode'] == 'Deployed' and not self.reached(goal)):
            self.queue.append((name, 'Retracting', goal, None))
        self.queue.append((name, 'Retracting', {joint: 0.0 for joint in goal}, 'Retracted'))

    def deploy(self, name):
        if self.busy() or self.mechanisms[name]['mode'] != 'Retracted':
            return
        self.queue_deploy(name)
        self.start_next()

    def retract(self, name):
        if self.busy() or self.mechanisms[name]['mode'] not in ('Deployed', 'Unknown'):
            return
        self.queue_retract(name)
        self.start_next()

    def center(self):
        if self.busy():
            return
        self.center_targets()
        self.slider_snapshot = self.read_sliders()
        self.queue.append((None, 'Centering', self.slider_targets(self.manual_joints()), 'Centered'))
        self.start_next()

    def select_pose(self, name):
        if self.busy():
            return
        self.pending_pose = name
        desired = POSES[name]['deployed']
        for mechanism, info in self.mechanisms.items():
            if info['mode'] == 'Unknown' or (mechanism not in desired and info['mode'] == 'Deployed'):
                self.queue_retract(mechanism)
        for mechanism, info in self.mechanisms.items():
            if mechanism in desired and info['mode'] != 'Deployed':
                self.queue_deploy(mechanism)
        self.start_next()

    def start_next(self):
        if self.active_motion is not None:
            return
        if not self.queue and self.pending_pose is not None:
            name = self.pending_pose
            self.pending_pose = None
            self.center_targets()
            for joint, angle in POSES[name]['joints'].items():
                self.set_target(joint, math.radians(angle))
            self.slider_snapshot = self.read_sliders()
            self.queue.append((None, f'Moving to {name}', self.slider_targets(self.manual_joints()), name))
        if not self.queue:
            self.set_pose_controls()
            return
        name, mode, goals, final_mode = self.queue[0]
        duration = self.submit(goals, 0.65)
        if duration is None:
            self.queue.clear()
            self.pending_pose = None
            if name is not None and self.mechanisms[name]['mode'] in ('Deploying', 'Retracting'):
                self.set_mode(self.mechanisms[name], 'Unknown')
            self.set_pose_controls()
            return
        self.queue.pop(0)
        if name is not None:
            self.set_mode(self.mechanisms[name], mode)
        self.pose_status.set(f'{mode} {name}' if name is not None else mode)
        self.active_motion = (name, goals, final_mode, self.node.get_clock().now().nanoseconds, duration)
        self.set_pose_controls()

    def finish_motion(self, name, final_mode):
        self.active_motion = None
        if name is not None and final_mode is not None:
            info = self.mechanisms[name]
            self.set_mode(info, final_mode)
            if final_mode == 'Deployed':
                for joint in info['adjustable']:
                    self.set_target(joint, self.targets[joint])
            self.pose_status.set(f'{name}: {final_mode}')
        elif name is None:
            self.pose_status.set(final_mode)
        self.slider_snapshot = self.read_sliders()
        self.start_next()

    def fail_motion(self, name, goals):
        self.active_motion = None
        self.queue.clear()
        self.pending_pose = None
        if name is not None:
            self.set_mode(self.mechanisms[name], 'Unknown')
        worst = max(goals, key=lambda joint: abs(self.node.position_error(joint, goals[joint])))
        error = math.degrees(abs(self.node.position_error(worst, goals[worst])))
        self.pose_status.set(f'Target not reached: {worst} ({error:.1f}° error)')
        self.slider_snapshot = self.read_sliders()
        self.set_pose_controls()

    def update_motion(self):
        if self.active_motion is None:
            return
        name, goals, final_mode, started, duration = self.active_motion
        elapsed = (self.node.get_clock().now().nanoseconds - started) / 1e9
        if name is not None:
            for joint in self.mechanisms[name]['adjustable']:
                self.variables[joint].set(math.degrees(self.node.positions[joint]))
        if elapsed >= duration and self.reached(goals):
            self.finish_motion(name, final_mode)
        elif elapsed < 0 or elapsed > duration + max(5.0, duration):
            self.fail_motion(name, goals)

    def update_manual(self):
        if self.busy() or time.monotonic() - self.last_command < 0.15:
            return
        current = self.read_sliders()
        changed = {name for name in self.manual_joints()
                   if abs(current[name] - self.slider_snapshot[name]) > 1e-6}
        if not changed:
            return
        if self.submit(self.slider_targets(changed), 0.25) is not None:
            self.slider_snapshot = current
            self.pose_status.set('Manual targets commanded')

    def update_feedback_display(self):
        now = time.monotonic()
        if now - self.last_feedback_display < 0.15:
            return
        self.last_feedback_display = now
        for name, scale in self.sliders.items():
            actual = math.degrees(self.node.positions[name])
            scale.configure(label=f'{name} (deg)\nActual: {actual:.1f}°')
        measured = []
        for side, names in self.wheel_groups.items():
            values = [self.node.feedback_velocities.get(name) for name in names]
            text = ('waiting' if any(value is None for value in values) else
                    f'{sum(values) / len(values):.2f} rad/s')
            measured.append(f'{side.capitalize()}: {text}')
        self.drive_feedback.set('Measured wheel speeds: ' + ' | '.join(measured))
        if not self.node.ready():
            self.feedback_status.set('Waiting for controller connection')
        elif time.monotonic() - self.node.last_feedback_wall > 1.0:
            self.feedback_status.set('No recent joint feedback — simulation may be paused')
        else:
            stamp = self.node.get_clock().now().nanoseconds / 1e9
            self.feedback_status.set(f'Simulation time: {stamp:.1f} s | Joint feedback received')

    def update(self):
        if not rclpy.ok():
            self.root.quit()
            return
        for _ in range(4):
            rclpy.spin_once(self.node, timeout_sec=0.0)
        self.update_motion()
        self.update_manual()
        self.update_drive()
        self.update_feedback_display()
        self.root.after(33, self.update)

    def close(self):
        self.stop_drive()
        self.root.quit()


def main(args=None):
    rclpy.init(args=args)
    node = None
    root = None
    try:
        node = ArticulationNode()
        root = tk.Tk()
        if node.simulation_mode:
            root.title('T3-M4 | Gazebo controls')
            waiting = ttk.Label(root, text='Waiting for joint feedback and active controllers...', padding=16)
            waiting.pack()

            def connect():
                if not rclpy.ok():
                    root.quit()
                    return
                for _ in range(4):
                    rclpy.spin_once(node, timeout_sec=0.0)
                if node.ready():
                    waiting.destroy()
                    SimulationArticulationGUI(root, node)
                else:
                    root.after(100, connect)

            root.protocol('WM_DELETE_WINDOW', root.quit)
            root.after(0, connect)
        else:
            ArticulationGUI(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.simulation_mode and rclpy.ok():
                node.stop_base()
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
        if root is not None:
            try:
                root.destroy()
            except tk.TclError:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
