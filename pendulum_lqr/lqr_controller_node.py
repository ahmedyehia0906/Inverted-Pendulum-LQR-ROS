"""LQR balancing controller: /joint_states in, /cart_force out."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from pendulum_lqr.dynamics import dlqr_gain


class LQRController(Node):

    def __init__(self):
        super().__init__('lqr_controller')

        # 1. Parameters
        self.M = self.declare_parameter('cart_mass', 1.0).value
        self.m = self.declare_parameter('pole_mass', 0.2).value
        self.l = self.declare_parameter('pole_length', 0.5).value
        self.q_diag = list(self.declare_parameter(
            'q_diag', [10.0, 1.0, 100.0, 1.0]).value)
        self.r = self.declare_parameter('r', 0.1).value
        self.max_force = self.declare_parameter('max_force', 20.0).value
        self.x_ref = self.declare_parameter('x_ref', 0.0).value
        rate = self.declare_parameter('control_rate_hz', 100.0).value
        self.dt = 1.0 / rate  # sampling period Ts: the DLQR is designed for it

        # 2. Design the discrete controller once at startup
        self.K = dlqr_gain(self.M, self.m, self.l, self.q_diag, self.r, self.dt)
        self.get_logger().info(
            f'DLQR gain K = {np.round(self.K, 2)} (Ts = {self.dt * 1000:.0f} ms)')
        self.add_on_set_parameters_callback(self.on_params)

        # 3. State: [x, x_dot, theta, theta_dot], None until first message
        self.state = None

        # 4. Interfaces: input, output, clock
        self.js_sub = self.create_subscription(
            JointState, 'joint_states', self.on_joint_states,
            qos_profile_sensor_data)
        self.force_pub = self.create_publisher(Float64, 'cart_force', 10)
        self.timer = self.create_timer(self.dt, self.step)

    def on_joint_states(self, msg):
        try:
            i = msg.name.index('cart_slider')
            j = msg.name.index('pole_hinge')
        except ValueError:
            return  # not our robot's message
        self.state = np.array([
            msg.position[i], msg.velocity[i],
            msg.position[j], msg.velocity[j]])

    def step(self):
        if self.state is None:
            return
        error = self.state - np.array([self.x_ref, 0.0, 0.0, 0.0])
        u = -float(self.K @ error)
        u = float(np.clip(u, -self.max_force, self.max_force))
        self.force_pub.publish(Float64(data=u))

    def on_params(self, params):
        new = {p.name: p.value for p in params}
        immutable = {'cart_mass', 'pole_mass', 'pole_length', 'control_rate_hz'}
        bad = immutable.intersection(new.keys())
        if bad:
            return SetParametersResult(
                successful=False,
                reason=f'Cannot change {sorted(bad)} at runtime; restart the node')

        q = list(new.get('q_diag', self.q_diag))
        r = new.get('r', self.r)

        # Validate everything first, apply nothing if anything is wrong
        if len(q) != 4 or any(v < 0.0 for v in q):
            return SetParametersResult(
                successful=False, reason='q_diag needs 4 values >= 0')
        if r <= 0.0:
            return SetParametersResult(successful=False, reason='r must be > 0')
        if new.get('max_force', self.max_force) <= 0.0:
            return SetParametersResult(
                successful=False, reason='max_force must be > 0')
        try:
            K = dlqr_gain(self.M, self.m, self.l, q, r, self.dt)
        except (ValueError, np.linalg.LinAlgError) as e:
            return SetParametersResult(successful=False, reason=str(e))

        self.q_diag, self.r, self.K = q, r, K
        self.x_ref = new.get('x_ref', self.x_ref)
        self.max_force = new.get('max_force', self.max_force)
        self.get_logger().info(f'New DLQR gain K = {np.round(self.K, 2)}')
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = LQRController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
