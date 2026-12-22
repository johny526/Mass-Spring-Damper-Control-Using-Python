
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

# --------------------------------------------------
# MASS-SPRING-DAMPER DISTURBANCE REJECTION
# PID vs STATE FEEDBACK
# --------------------------------------------------

# System parameters
m = 1.0
c = 2.0
k = 10.0

# State-space matrices
A = np.array([[0, 1],
              [-k/m, -c/m]])

B = np.array([[0],
              [1/m]])

C = np.array([[1, 0]])

# Reference displacement
r = 0.1

# PID controller gains
Kp = 30.0
Ki = 20.0
Kd = 8.0

# State feedback gains
K = np.array([[2.0, 5.0]])
Nbar = 12.0

# Disturbance magnitude
d0 = 0.5

# Simulation time
t_start = 0
t_end = 10
dt = 0.01

# Disturbance intervals
segments = [
    (0, 2, 0.0),
    (2, 4, d0),
    (4, 10, 0.0)
]

# --------------------------------------------------
# PID CONTROLLER SIMULATION
# --------------------------------------------------

def pid_simulation():

    # States: displacement, velocity, integral error
    X = np.array([0.0, 0.0, 0.0])

    time_all = []
    state_all = []

    for start, end, disturbance in segments:

        t_eval = np.linspace(
            start, end,
            int((end-start)/dt) + 1
        )

        def system(t, X):

            x, v, z = X

            error = r - x

            # PID control force
            u = Kp*error + Ki*z - Kd*v

            # Total force
            total_force = u + disturbance

            dx = v
            dv = (-k*x - c*v + total_force)/m
            dz = error

            return [dx, dv, dz]

        sol = solve_ivp(
            system,
            [start, end],
            X,
            t_eval=t_eval,
            rtol=1e-8,
            atol=1e-10
        )

        if len(time_all) > 0:
            time_all.extend(sol.t[1:])
            state_all.extend(sol.y.T[1:])
        else:
            time_all.extend(sol.t)
            state_all.extend(sol.y.T)

        X = sol.y[:, -1]

    return np.array(time_all), np.array(state_all)


# --------------------------------------------------
# STATE FEEDBACK SIMULATION
# --------------------------------------------------

def state_feedback_simulation():

    # Initial states: displacement and velocity
    X = np.array([0.0, 0.0])

    time_all = []
    state_all = []

    for start, end, disturbance in segments:

        t_eval = np.linspace(
            start, end,
            int((end-start)/dt) + 1
        )

        def system(t, X):

            x, v = X

            state = np.array([[x], [v]])

            # State feedback control
            u = float(Nbar*r - (K @ state)[0, 0])

            total_force = u + disturbance

            dx = v
            dv = (-k*x - c*v + total_force)/m

            return [dx, dv]

        sol = solve_ivp(
            system,
            [start, end],
            X,
            t_eval=t_eval,
            rtol=1e-8,
            atol=1e-10
        )

        if len(time_all) > 0:
            time_all.extend(sol.t[1:])
            state_all.extend(sol.y.T[1:])
        else:
            time_all.extend(sol.t)
            state_all.extend(sol.y.T)

        X = sol.y[:, -1]

    return np.array(time_all), np.array(state_all)


# --------------------------------------------------
# RUN SIMULATIONS
# --------------------------------------------------

t_pid, X_pid = pid_simulation()

t_sf, X_sf = state_feedback_simulation()

# PID variables
x_pid = X_pid[:, 0]
v_pid = X_pid[:, 1]
z_pid = X_pid[:, 2]

# State feedback variables
x_sf = X_sf[:, 0]
v_sf = X_sf[:, 1]

# --------------------------------------------------
# CALCULATE CONTROL FORCES
# --------------------------------------------------

d_pid = np.where(
    (t_pid >= 2) & (t_pid < 4), d0, 0.0
)

d_sf = np.where(
    (t_sf >= 2) & (t_sf < 4), d0, 0.0
)

u_pid = Kp*(r-x_pid) + Ki*z_pid - Kd*v_pid

u_sf = Nbar*r - (K[0, 0]*x_sf + K[0, 1]*v_sf)

# Tracking errors
error_pid = r - x_pid
error_sf = r - x_sf

# --------------------------------------------------
# PERFORMANCE ANALYSIS
# --------------------------------------------------

disturbance_indices = (
    (t_pid >= 2) & (t_pid <= 4)
)

print("\nMASS-SPRING-DAMPER DISTURBANCE REJECTION")
print("----------------------------------------")

print("\nPID Controller Performance")

print("Final displacement:",
      x_pid[-1], "m")

print("Maximum displacement:",
      np.max(x_pid), "m")

print("Final tracking error:",
      error_pid[-1], "m")

print("Maximum absolute tracking error during disturbance:",
      np.max(np.abs(error_pid[disturbance_indices])), "m")

print("Final control force:",
      u_pid[-1], "N")

print("\nState Feedback Performance")

print("Final displacement:",
      x_sf[-1], "m")

print("Maximum displacement:",
      np.max(x_sf), "m")

print("Final tracking error:",
      error_sf[-1], "m")

print("Final control force:",
      u_sf[-1], "N")

# Theoretical state-feedback displacement
# during constant disturbance
expected_sf = r + d0/12.0

print("\nTheoretical State Feedback Displacement")
print(expected_sf, "m")

# --------------------------------------------------
# GRAPH 1: DISPLACEMENT
# --------------------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(t_pid, x_pid, label="PID Control")
plt.plot(t_sf, x_sf, '--', label="State Feedback")
plt.axhline(r, color='red', linestyle=':',
            label="Reference")
plt.axvspan(2, 4, alpha=0.15, color='gray',
            label="Disturbance interval")

plt.title("Disturbance Rejection - Displacement")
plt.xlabel("Time (seconds)")
plt.ylabel("Displacement (m)")
plt.grid()
plt.legend()
plt.tight_layout()

# --------------------------------------------------
# GRAPH 2: VELOCITY
# --------------------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(t_pid, v_pid, label="PID Velocity")
plt.plot(t_sf, v_sf, '--',
         label="State Feedback Velocity")
plt.axvspan(2, 4, alpha=0.15, color='gray')

plt.title("Disturbance Rejection - Velocity")
plt.xlabel("Time (seconds)")
plt.ylabel("Velocity (m/s)")
plt.grid()
plt.legend()
plt.tight_layout()

# --------------------------------------------------
# GRAPH 3: CONTROL FORCE
# --------------------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(t_pid, u_pid, label="PID Control Force")
plt.plot(t_sf, u_sf, '--',
         label="State Feedback Control Force")
plt.axvspan(2, 4, alpha=0.15, color='gray')

plt.title("Control Force Comparison")
plt.xlabel("Time (seconds)")
plt.ylabel("Control Force (N)")
plt.grid()
plt.legend()
plt.tight_layout()

# --------------------------------------------------
# GRAPH 4: TRACKING ERROR
# --------------------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(t_pid, error_pid, label="PID Error")
plt.plot(t_sf, error_sf, '--',
         label="State Feedback Error")
plt.axhline(0, color='black', linestyle=':')
plt.axvspan(2, 4, alpha=0.15, color='gray')

plt.title("Tracking Error During Disturbance")
plt.xlabel("Time (seconds)")
plt.ylabel("Tracking Error (m)")
plt.grid()
plt.legend()
plt.tight_layout()

# --------------------------------------------------
# GRAPH 5: EXTERNAL DISTURBANCE
# --------------------------------------------------

plt.figure(figsize=(10, 6))

plt.plot(t_pid, d_pid, label="External Disturbance")

plt.title("External Disturbance Force")
plt.xlabel("Time (seconds)")
plt.ylabel("Disturbance Force (N)")
plt.grid()
plt.legend()
plt.tight_layout()

plt.show()
