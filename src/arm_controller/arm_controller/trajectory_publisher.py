"""Python publisher node: publishes JointTrajectory to /arm_controller/joint_trajectory.

Examples
  # the assignment's example (Section 4.1): joint1 -> 1.0 rad, joint2 -> 0.5 rad in 2 s
  ros2 run arm_controller trajectory_publisher --ros-args \
      -p joint_names:="['joint1','joint2']" -p positions:="[1.0, 0.5]" -p duration:=2.0

  # one-shot move of all four joints (radians)
  ros2 run arm_controller trajectory_publisher --ros-args \
      -p positions:="[0.5, -0.3, 0.2, 0.0]" -p duration:=2.0

  # endless demo that cycles through the presets
  ros2 run arm_controller trajectory_publisher --ros-args -p mode:=demo

The node waits until at least `min_subscribers` subscribers are connected (Gazebo
controller, serial bridge) or until `wait_timeout` seconds have passed, then publishes.
"""
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from arm_controller.common import (JOINT_NAMES, PRESETS, TOPIC, make_trajectory,
                                   validate_joint_names)


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.declare_parameter('mode', 'once')                  # 'once' | 'demo'
        self.declare_parameter('joint_names', list(JOINT_NAMES))
        # dynamic_typing: accept [1, 0] as well as [1.0, 0.0]
        self.declare_parameter('positions', [0.0, 0.0, 0.0, 0.0],
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('duration', 2.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('min_subscribers', 1)
        self.declare_parameter('wait_timeout', 10.0)

        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.mode = str(self.get_parameter('mode').value)
        self.duration = float(self.get_parameter('duration').value)
        self.joint_names = list(self.get_parameter('joint_names').value)
        self.positions = [float(v) for v in self.get_parameter('positions').value]
        self.min_subs = int(self.get_parameter('min_subscribers').value)
        self.wait_timeout = float(self.get_parameter('wait_timeout').value)

        if self.mode not in ('once', 'demo'):
            raise ValueError("mode must be 'once' or 'demo'")
        if self.mode == 'once':
            validate_joint_names(self.joint_names)
            if len(self.positions) != len(self.joint_names):
                raise ValueError(f'positions needs {len(self.joint_names)} values '
                                 f'(one per joint name), got {len(self.positions)}')

        self.demo_poses = list(PRESETS.items())
        self.demo_index = 0
        self.started = False
        self.t0 = self.get_clock().now()
        self.wait_timer = self.create_timer(0.2, self._wait_for_subscribers)
        self.demo_timer = None

    def _wait_for_subscribers(self):
        subs = self.pub.get_subscription_count()
        waited = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        if subs < self.min_subs and waited < self.wait_timeout:
            return
        self.wait_timer.cancel()
        if subs < self.min_subs:
            self.get_logger().warning(
                f'Only {subs} subscriber(s) on {TOPIC} after {self.wait_timeout:.0f}s; '
                'publishing anyway. Is the simulation running?')
        if self.mode == 'demo':
            self._demo_tick()
            self.demo_timer = self.create_timer(self.duration + 1.0, self._demo_tick)
        else:
            self._send(self.joint_names, self.positions)
            self.get_logger().info('Sent one trajectory; Ctrl+C to quit.')

    def _demo_tick(self):
        name, pose = self.demo_poses[self.demo_index]
        self.get_logger().info(f'Demo pose: {name}')
        self._send(JOINT_NAMES, pose)
        self.demo_index = (self.demo_index + 1) % len(self.demo_poses)

    def _send(self, names, positions):
        msg = make_trajectory(positions, self.duration, names)
        self.pub.publish(msg)
        self.get_logger().info(
            f'Published {TOPIC}: {dict(zip(names, [round(p, 3) for p in msg.points[0].positions]))} '
            f'in {self.duration:.2f}s ({self.pub.get_subscription_count()} subscriber(s))')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ValueError as exc:
        print(f'trajectory_publisher: {exc}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
