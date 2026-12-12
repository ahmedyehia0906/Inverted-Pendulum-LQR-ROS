"""Simulated cart-pole: integrates the physics and publishes /joint_states."""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from pendulum_lqr.dynamics import rk4_step


class PlantNode(Node):

    def __init__(self):
        super().__init__('plant')

        # 1. Parameters (physical constants and sim settings)
        self.M = self.declare_parameter('cart_mass', 1.0).value
        self.m = self.declare_parameter('pole_mass', 0.2).value
        self.l = self.declare_parameter('pole_length', 0.5).value
        self.declare_parameter('initial_angle', 0.1)
        rate = self.declare_parameter('sim_rate_hz', 200.0).value
        self.substeps = self.declare_parameter('substeps', 5).value

        # 2. State
        self.dt = 1.0 / rate
        self.force = 0.0
        self.running = False  # frozen until the first force command arrives
        self.reset_state()

        # 3. Interfaces: output, input, service, clock
        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.force_sub = self.create_subscription(
            Float64, 'cart_force', self.on_force, 10)
        self.reset_srv = self.create_service(
            Trigger, 'reset_pendulum', self.on_reset)
        self.timer = self.create_timer(self.dt, self.step)

        self.get_logger().info(
            f'Plant ready at {rate:.0f} Hz, waiting for /cart_force to start')

    def reset_state(self):
        theta0 = self.get_parameter('initial_angle').value
        self.state = np.array([0.0, 0.0, theta0, 0.0])
        self.force = 0.0

    def on_force(self, msg):
        self.force = msg.data
        if not self.running:
            self.running = True
            self.get_logger().info('First force received: simulation running')

    def step(self):
        if self.running:
            h = self.dt / self.substeps
            for _ in range(self.substeps):
                self.state = rk4_step(
                    self.state, self.force, h, self.M, self.m, self.l)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['cart_slider', 'pole_hinge']
        msg.position = [float(self.state[0]), float(self.state[2])]
        msg.velocity = [float(self.state[1]), float(self.state[3])]
        msg.effort = [float(self.force), 0.0]
        self.js_pub.publish(msg)

    def on_reset(self, request, response):
        self.reset_state()
        response.success = True
        response.message = f'Reset to theta = {self.state[2]:.3f} rad'
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = PlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
