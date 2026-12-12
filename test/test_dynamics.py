"""Unit tests for cart-pole physics and discrete LQR stabilization."""
import numpy as np

from pendulum_lqr.dynamics import (
    cartpole_derivatives,
    discretize_zoh,
    dlqr_gain,
    linearized_model,
    rk4_step,
)

M, m, l = 1.0, 0.2, 0.5
Q_DIAG = [10.0, 1.0, 100.0, 1.0]
R = 0.1
DT_CTRL = 0.01


def test_upright_equilibrium():
    deriv = cartpole_derivatives(np.zeros(4), 0.0, M, m, l)
    assert np.allclose(deriv, np.zeros(4))


def test_linearization_matches_finite_differences():
    A, B = linearized_model(M, m, l)
    eps = 1e-6
    x0 = np.zeros(4)
    A_fd = np.zeros((4, 4))
    for i in range(4):
        dx = np.zeros(4)
        dx[i] = eps
        A_fd[:, i] = (
            cartpole_derivatives(x0 + dx, 0.0, M, m, l)
            - cartpole_derivatives(x0 - dx, 0.0, M, m, l)
        ) / (2 * eps)
    B_fd = (
        (cartpole_derivatives(x0, eps, M, m, l)
         - cartpole_derivatives(x0, -eps, M, m, l))
        / (2 * eps)
    ).reshape(4, 1)
    assert np.allclose(A, A_fd, atol=1e-6)
    assert np.allclose(B, B_fd, atol=1e-6)


def test_dlqr_closed_loop_is_schur_stable():
    A, B = linearized_model(M, m, l)
    Ad, Bd = discretize_zoh(A, B, DT_CTRL)
    K = dlqr_gain(M, m, l, Q_DIAG, R, DT_CTRL)
    eigvals = np.linalg.eigvals(Ad - Bd @ K.reshape(1, -1))
    assert np.all(np.abs(eigvals) < 1.0)


def test_nonlinear_stabilization_and_tracking():
    K = dlqr_gain(M, m, l, Q_DIAG, R, DT_CTRL)
    state = np.array([0.0, 0.0, 0.15, 0.0])
    x_ref = 0.5
    substeps = 10
    h = DT_CTRL / substeps

    for _ in range(400):  # 4.0 s
        err = state - np.array([x_ref, 0.0, 0.0, 0.0])
        u = float(np.clip(-K @ err, -20.0, 20.0))
        for _ in range(substeps):
            state = rk4_step(state, u, h, M, m, l)

    assert abs(state[0] - x_ref) < 5e-3
    assert abs(state[2]) < 2e-3
