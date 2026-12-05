import math
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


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
        description = self.declare_parameter('robot_description', '').value
        self.limits = {}
        self.positions = {}
        for joint in ET.fromstring(description).findall('joint'):
            kind = joint.attrib['type']
            if kind not in ('revolute', 'continuous'):
                continue
            if joint.find('mimic') is not None:
                raise ValueError('This prototype expects the V6 independent joints.')
            name = joint.attrib['name']
            limit = joint.find('limit')
            low = -math.pi if kind == 'continuous' else float(limit.attrib['lower'])
            high = math.pi if kind == 'continuous' else float(limit.attrib['upper'])
            velocity = float(limit.attrib['velocity'])
            if velocity <= 0.0:
                raise ValueError(f'Invalid velocity for {name}')
            self.limits[name] = (low, high, velocity)
            self.positions[name] = min(high, max(low, 0.0))
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)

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
        root.title('T3-M4 | Kinematic controls (RViz only)')
        ttk.Label(root, text='Visualization only — collision checking is not implemented.').pack(padx=8, pady=5)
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


def main(args=None):
    rclpy.init(args=args)
    node = None
    root = None
    try:
        node = ArticulationNode()
        root = tk.Tk()
        ArticulationGUI(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if root is not None:
            root.destroy()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()