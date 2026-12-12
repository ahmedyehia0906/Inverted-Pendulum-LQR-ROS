"""Cart-pole physics and LQR design. Pure NumPy/SciPy: no ROS here."""
import numpy as np
from scipy.linalg import expm, solve_discrete_are

G = 9.81  # gravity, m/s^2


def cartpole_derivatives(state, force, M, m, l, g=G):
    """Nonlinear cart-pole. state = [x, x_dot, theta, theta_dot], theta = 0 is upright."""
    x, x_dot, th, th_dot = state
    s, c = np.sin(th), np.cos(th)
    x_ddot = (force + m * s * (l * th_dot**2 - g * c)) / (M + m * s**2)
    th_ddot = (g * s - x_ddot * c) / l
    return np.array([x_dot, x_ddot, th_dot, th_ddot])


def rk4_step(state, force, dt, M, m, l, g=G):
    """One Runge-Kutta 4 step with the force held constant (zero-order hold)."""
    k1 = cartpole_derivatives(state, force, M, m, l, g)
    k2 = cartpole_derivatives(state + 0.5 * dt * k1, force, M, m, l, g)
    k3 = cartpole_derivatives(state + 0.5 * dt * k2, force, M, m, l, g)
    k4 = cartpole_derivatives(state + dt * k3, force, M, m, l, g)
    return state + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)


def linearized_model(M, m, l, g=G):
    """A, B of the cart-pole linearized about the upright equilibrium."""
    A = np.array([
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, -m * g / M, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 0.0, (M + m) * g / (M * l), 0.0],
    ])
    B = np.array([[0.0], [1.0 / M], [0.0], [-1.0 / (M * l)]])
    return A, B


def discretize_zoh(A, B, dt):
    """Exact zero-order-hold discretization: x[k+1] = Ad x[k] + Bd u[k].

    Uses the block-matrix exponential expm([[A, B], [0, 0]] * dt) = [[Ad, Bd], [0, I]].
    """
    n, m_in = B.shape
    big = np.zeros((n + m_in, n + m_in))
    big[:n, :n] = A
    big[:n, n:] = B
    E = expm(big * dt)
    return E[:n, :n], E[:n, n:]


def dlqr_gain(M, m, l, q_diag, r, dt, g=G):
    """Discrete-time LQR gain K (shape (4,)) for u[k] = -K @ x[k] at period dt."""
    A, B = linearized_model(M, m, l, g)
    Ad, Bd = discretize_zoh(A, B, dt)
    Q = np.diag(q_diag)
    R = np.array([[r]])
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K.ravel()
