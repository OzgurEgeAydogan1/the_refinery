import numpy as np
import matplotlib.pyplot as plt
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

# Parameters from your system at operating point (example values)
g = 9.81
theta0 = 0.1  # 5.7 deg, example linearization point
dtheta0 = 0.0
v0 = 0.0
mass = 10.0  # example mass
l = 0.5      # example lever arm
I_pitch = 1.0  # example moment of inertia
zeta = 0.5

# Linearization coefficients
a31 = -g / np.cos(theta0)**2
b = 2 * zeta * np.sqrt(mass * g * l)
ml_cos_theta = mass * l * np.cos(theta0)
ddtheta0 = -(b * dtheta0 + mass * g * l * np.sin(theta0)) / I_pitch
a32 = -b / ml_cos_theta
b31 = -I_pitch * ddtheta0 / ml_cos_theta

# Continuous-time system matrices
A_cont = np.array([[0., 1., 0.],
                   [0., 0., 0.],
                   [a31, a32, 0.]])
B_cont = np.array([[0.],
                   [1.],
                   [b31]])

# Discretize system
ctrl_dt = 0.005  # 5 ms timestep
sysd = cont2discrete((A_cont, B_cont, np.eye(3), np.zeros((3,1))), ctrl_dt)
A_d, B_d = sysd[0], sysd[1]

# LQR cost matrices
Q = np.diag([20., 2., 1.])
R = np.array([[0.01]])

# Solve DARE for P and compute gain K
P = solve_discrete_are(A_d, B_d, Q, R)
K = np.linalg.inv(B_d.T @ P @ B_d + R) @ (B_d.T @ P @ A_d)

print("LQR gain K:", K)

# Simulation parameters
sim_time = 2.0  # seconds
steps = int(sim_time / ctrl_dt)
x = np.array([[0.05], [0.0], [0.0]])  # initial state error: 0.05 rad (~3 deg)

# Store for plotting
x_hist = np.zeros((3, steps))
u_hist = np.zeros((1, steps))

for i in range(steps):
    u = -K @ x
    x = A_d @ x + B_d @ u
    x_hist[:, i] = x.flatten()
    u_hist[:, i] = u.flatten()

# Plot results
time = np.arange(steps) * ctrl_dt
plt.figure(figsize=(10,6))
plt.subplot(4,1,1)
plt.plot(time, x_hist[0, :], label=r'$\theta$ error (rad)')
plt.legend()
plt.subplot(4,1,2)
plt.plot(time, x_hist[1, :], label=r'$\dot{\theta}$ error (rad/s)')
plt.legend()
plt.subplot(4,1,3)
plt.plot(time, x_hist[2, :], label='Velocity error (m/s)')
plt.legend()
plt.subplot(4,1,4)
plt.plot(time, u_hist[0, :], label=r'Control input $u = \ddot{\theta}_{des} - \ddot{\theta}_0$')
plt.legend()
plt.xlabel('Time (s)')
plt.tight_layout()
plt.show()
