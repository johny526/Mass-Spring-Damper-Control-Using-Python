
# Mass-Spring-Damper System Modelling and Control Using Python

## 1. Project Overview

This project focuses on the modelling, simulation and control of a mass-spring-damper mechanical system using Python.

A PID-based control approach is used to study the dynamic response, tracking performance and disturbance rejection characteristics of the system.

## 2. Project Objectives

- Develop a mathematical model of a mass-spring-damper system.
- Simulate the dynamic behaviour of the mechanical system.
- Study control force requirements.
- Analyse displacement and velocity responses under external disturbances.
- Investigate disturbance rejection performance.
- Evaluate tracking error during disturbance conditions.

## 3. Mathematical Model

The governing equation of a mass-spring-damper system is:

m(d²x/dt²) + c(dx/dt) + kx = u(t) + d(t)

Where:

- m = Mass
- c = Damping coefficient
- k = Spring stiffness
- x(t) = Displacement
- u(t) = Control force
- d(t) = External disturbance force

## 4. Python Implementation

The project is implemented using Python.

Main program:

`mass_spring_damper_10.py`

The simulation investigates the control response and system behaviour under disturbance conditions.

## 5. Simulation Results

### 5.1 Control Force Comparison

![Control Force Comparison](Control_Force_Comparison.png)

### 5.2 Disturbance Rejection – Displacement

![Disturbance Rejection Displacement](Disturbance_Rejection-Displacement.png)

### 5.3 Disturbance Rejection – Velocity

![Disturbance Rejection Velocity](Disturbance_Rejection-Velocity.png)

### 5.4 External Disturbance Force

![External Disturbance Force](External_Disturbance_Force.png)

### 5.5 Tracking Error During Disturbance

![Tracking Error During Disturbance](Tracking_Error_During_Disturbance.png)

## 6. Software Requirements

- Python 3
- NumPy
- Matplotlib

## 7. How to Run

1. Download or clone this repository.
2. Install the required Python libraries.
3. Open the project in PyCharm or another Python IDE.
4. Run `mass_spring_damper_10.py`.

## 8. Conclusion

This project demonstrates the application of Python in modelling and controlling a mass-spring-damper mechanical system.

The simulation results provide an understanding of control force requirements, tracking performance and disturbance rejection in dynamic systems.
