#!/usr/bin/env python3
"""
pug_gait_controller.py

Open-loop trot gait generator for the "pug" quadruped.

Subscribes:
    /cmd_vel (geometry_msgs/Twist)   - e.g. from teleop_twist_keyboard

Publishes:
    /joint_position_controller/commands (std_msgs/Float64MultiArray)
        Ordered exactly as the 'joints' list in gazebo_control.yaml:
        [lf_joint, lf_thigh, lf_calf,
         lb_joint, lb_thigh, lb_calf,
         rf_joint, rf_thigh, rf_calf,
         rb_joint, rb_thigh, rb_calf]

This is an OPEN-LOOP demo gait (no foot-force feedback, no real inverse
kinematics against the mesh geometry). It drives each leg with a simple
sinusoidal "thigh sweep + calf lift" pattern in a standard trot
(diagonal pairs LF+RB and RF+LB move together, 180 degrees out of phase).

IMPORTANT - sign conventions:
Each leg's joint axes/RPY offsets were authored slightly differently in
the xacro (see the differing rpy values for lf_thigh / rf_thigh /
lb_thigh / rb_thigh), so "positive rotation" does not necessarily mean
the same physical direction on every leg. The LEG_CONFIG table below is
a best-guess mirror convention (left legs negated relative to right
legs). If a leg moves backwards, splays outward, or the knee bends the
wrong way in Gazebo:
    1. With zero cmd_vel, confirm all joints sit near 0 in
       `ros2 topic echo /joint_states`.
    2. Publish a small constant offset to one joint at a time with
       `ros2 topic pub /joint_position_controller/commands ...` and
       watch which direction it actually moves.
    3. Flip the corresponding sign in LEG_CONFIG below.
Tune one leg, confirm it looks right, then mirror the sign to its
diagonal/opposite counterpart, since the legs are mechanically identical.

PURE SPOT-TURN (j/l with no forward speed):
Left-side legs and right-side legs are walked in OPPOSITE directions
(hip_sign * turn_sign) so the body actually rotates. Previously this case
forced the thigh sweep to zero for every leg (only a static hip offset
was applied), which just leaned the body instead of turning it.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


JOINT_NAMES = [
    'lf_joint', 'lf_thigh', 'lf_calf',
    'lb_joint', 'lb_thigh', 'lb_calf',
    'rf_joint', 'rf_thigh', 'rf_calf',
    'rb_joint', 'rb_thigh', 'rb_calf',
]

# (leg prefix, trot-group phase offset [rad], hip sign, thigh/calf sign, x_sign, y_sign)
# Diagonal trot pairing: lf+rb move together, lb+rf move together.
# x_sign: 1 for front, -1 for back. y_sign: 1 for left, -1 for right.
LEG_CONFIG = [
    ('lf', 0.0,     -1.0, -1.0,  1.0,  1.0),
    ('lb', math.pi, -1.0, -1.0, -1.0,  1.0),
    ('rf', math.pi,  1.0,  1.0,  1.0, -1.0),
    ('rb', 0.0,      1.0,  1.0, -1.0, -1.0),
]

JOINT_LIMIT = 2.0  # rad, matches <limit lower="-2" upper="2".../> in the xacro


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


class PugGaitController(Node):
    def __init__(self):
        super().__init__('pug_gait_controller')

        # ---- tunable parameters -------------------------------------------
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('command_topic', '/joint_position_controller/commands')
        self.declare_parameter('update_rate_hz', 50.0)

        self.declare_parameter('thigh_amplitude', 0.35)       # rad, thigh sweep
        self.declare_parameter('calf_lift_amplitude', 0.50)   # rad, knee bend during swing
        self.declare_parameter('rear_calf_multiplier', 1.45)  # Boost back leg knee flexion to clear ground
        self.declare_parameter('hip_turn_gain', 0.30)         # rad per rad/s angular.z
        self.declare_parameter('hip_strafe_gain', 0.30)       # rad per m/s linear.y
        # Hip stabilization: pushes stance legs outward to keep body level during trot
        # Hip stabilization disabled by default for smoother, less jerky teleop driving
        self.declare_parameter('hip_stabilize_gain', 0.0)    # rad, abduction per stance leg

        self.declare_parameter('min_step_freq', 0.6)    # Hz, at min commanded speed
        self.declare_parameter('max_step_freq', 2.2)    # Hz, at max_speed
        self.declare_parameter('max_speed', 0.6)        # m/s -> maps to max_step_freq
        self.declare_parameter('speed_deadband', 0.02)  # m/s
        self.declare_parameter('turn_deadband', 0.01)   # rad/s

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        command_topic = self.get_parameter('command_topic').value
        update_rate = self.get_parameter('update_rate_hz').value

        self.thigh_amp = self.get_parameter('thigh_amplitude').value
        self.calf_amp = self.get_parameter('calf_lift_amplitude').value
        self.rear_calf_mult = self.get_parameter('rear_calf_multiplier').value
        self.hip_turn_gain = self.get_parameter('hip_turn_gain').value
        self.hip_strafe_gain = self.get_parameter('hip_strafe_gain').value
        self.hip_stabilize_gain = self.get_parameter('hip_stabilize_gain').value

        self.min_freq = self.get_parameter('min_step_freq').value
        self.max_freq = self.get_parameter('max_step_freq').value
        self.max_speed = self.get_parameter('max_speed').value
        self.speed_deadband = self.get_parameter('speed_deadband').value
        self.turn_deadband = self.get_parameter('turn_deadband').value

        # ---- state -----------------------------------------------------------
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.gait_phase = 0.0
        self.last_cmd_time = self.get_clock().now()

        # ---- ROS interfaces ----------------------------------------------
        self.cmd_sub = self.create_subscription(
            Twist, cmd_vel_topic, self.cmd_vel_callback, 10)
        self.cmd_pub = self.create_publisher(
            Float64MultiArray, command_topic, 10)

        self.dt = 1.0 / update_rate
        self.timer = self.create_timer(self.dt, self.update)

        self.get_logger().info(
            f'pug_gait_controller started. Listening on "{cmd_vel_topic}", '
            f'publishing to "{command_topic}".')

    def cmd_vel_callback(self, msg: Twist):
        self.cmd_vx = msg.linear.x
        self.cmd_vy = msg.linear.y
        self.cmd_wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def update(self):
        # NO DELAY: Respond to keyboard commands instantly!
        self.vx = self.cmd_vx
        self.vy = self.cmd_vy
        self.wz = self.cmd_wz

        # Safety timeout: if no cmd_vel received within 1.5s, stop robot
        if (self.get_clock().now() - self.last_cmd_time).nanoseconds > 1_500_000_000:
            self.cmd_vx = 0.0
            self.cmd_vy = 0.0
            self.cmd_wz = 0.0
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0

        speed = math.hypot(self.vx, self.vy)
        moving = speed > self.speed_deadband
        turning = abs(self.wz) > self.turn_deadband

        if not moving and not turning:
            # Stand still: hold the neutral (zero) pose and reset phase, so
            # the next step starts cleanly instead of mid-stride.
            self.gait_phase = 0.0
            self.publish_command([0.0] * len(JOINT_NAMES))
            return

        # Step frequency scales with forward/lateral speed. A turn-in-place
        # scales with angular speed so light turns are gentle and hard turns are fast.
        speed_ratio = clamp(speed / self.max_speed, 0.0, 1.0) if moving else clamp(abs(self.wz) / 1.5, 0.3, 1.0)
        step_freq = self.min_freq + speed_ratio * (self.max_freq - self.min_freq)
        omega = 2.0 * math.pi * step_freq

        self.gait_phase = (self.gait_phase + omega * self.dt) % (2.0 * math.pi)

        commands = [0.0] * len(JOINT_NAMES)
        for prefix, phase_offset, hip_sign, leg_sign, x_sign, y_sign in LEG_CONFIG:
            local_phase = (self.gait_phase + phase_offset) % (2.0 * math.pi)

            if moving and not turning:
                # --- PURE FORWARD / LATERAL: all legs move in perfect unison ---
                # DO NOT mix wz here — keeps the robot dead-straight with no drift
                v_leg = self.vx
                leg_dir = 1.0 if v_leg >= 0.0 else -1.0
                amp_factor = 1.0

            elif turning and not moving:
                # --- PURE SPOT TURN: left/right legs walk in opposite directions ---
                # hip_sign is +1 for right legs and -1 for left legs.
                # Multiplying by wz direction gives the correct skid-steer pivot.
                turn_dir = 1.0 if self.wz > 0.0 else -1.0
                leg_dir = hip_sign * turn_dir
                # Scale the leg stride amplitude based on how hard they press turn!
                amp_factor = clamp(abs(self.wz) / 0.8, 0.45, 1.0)

            else:
                # --- COMBINED MOVE + TURN: differential drive (skid-steer) ---
                v_leg = self.vx + (hip_sign * self.wz * 0.4)
                max_v = abs(self.vx) + abs(self.wz * 0.4)
                # Prevent the 0.0 edge case by using a tiny epsilon
                leg_dir = 1.0 if v_leg > 0.001 else (-1.0 if v_leg < -0.001 else (1.0 if self.vx >= 0.0 else -1.0))
                amp_factor = abs(v_leg) / max_v if max_v > 0.001 else 1.0

            thigh_angle = leg_sign * (self.thigh_amp * amp_factor) * leg_dir * math.cos(local_phase)
            # Bend the knee (lift the foot) only during the first half of swing phase.
            # When moving forward: back legs get extra clearance (1.35x boost, min 0.46 rad)
            # so they clear the floor and never drag.
            # During pure spot turn: keep all 4 legs symmetric (min 0.35 rad) so chassis stays level!
            if moving:
                is_rear = (x_sign < 0)
                rear_boost = self.rear_calf_mult if is_rear else 1.0
                min_lift = 0.46 if is_rear else 0.35
                calf_lift = max(self.calf_amp * rear_boost * amp_factor, min_lift)
            else:
                calf_lift = max(self.calf_amp * amp_factor, 0.35)

            calf_angle = -leg_sign * calf_lift * max(0.0, math.sin(local_phase))

            # --- LATERAL BODY STABILIZATION ---
            # During stance phase (sin < 0), the leg is on the ground supporting the body.
            # We push the hip outward (abduction) proportional to how deep into stance it is.
            # This counteracts the natural trot sway and keeps the body dead-level.
            # During swing phase (sin > 0), return hip to neutral.
            # Only apply during straight forward motion; turns handle their own hip angles.
            stance_depth = max(0.0, -math.sin(local_phase))  # 0 during swing, >0 during stance
            if moving and not turning:
                # y_sign: +1 for left legs, -1 for right legs.
                # Abducting outward (pushing foot away from body center) on the stance leg
                # shifts the body's CoM back to center, eliminating body roll.
                hip_angle = y_sign * self.hip_stabilize_gain * stance_depth
            else:
                # During turns keep legs neutral to prevent chassis collision
                hip_angle = 0.0

            commands[JOINT_NAMES.index(f'{prefix}_joint')] = clamp(
                hip_angle, -JOINT_LIMIT, JOINT_LIMIT)
            commands[JOINT_NAMES.index(f'{prefix}_thigh')] = clamp(
                thigh_angle, -JOINT_LIMIT, JOINT_LIMIT)
            commands[JOINT_NAMES.index(f'{prefix}_calf')] = clamp(
                calf_angle, -JOINT_LIMIT, JOINT_LIMIT)

        self.publish_command(commands)

    def publish_command(self, values):
        msg = Float64MultiArray()
        msg.data = values
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PugGaitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()