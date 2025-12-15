# Mars Rover State Estimation using Extended Kalman Filter (EKF)

This project implements an Extended Kalman Filter (EKF) to estimate the vertical descent parameters of a Martian rover using Doppler radar and Inertial Measurement Unit (IMU) data.

## Project Description

The goal is to fuse noisy sensor data to obtain a precise estimation of the rover's state during its descent phase.

### State Vector
The system estimates the state vector $X$:
1.  $z$: Altitude (Vertical position)
2.  $v$: Vertical velocity
3.  $\phi$: Pitch angle

### Sensors
* **2 Doppler Radars**: Measure distance and relative velocity. They are inclined at an angle $d$ relative to the rover's vertical axis.
* **IMU (Inertial Measurement Unit)**: Provides acceleration $a$ and angular velocity $\omega$.

## File Structure

* **`ekf.m`**: Main MATLAB script containing the EKF implementation (Initialization, Prediction, Update).
* **`data_ekf.mat`**: Simulation data containing measurements ($z_m, v_m, a_m, \omega_m$) and parameters.
* **`equations.pdf`**: Handwritten notes detailing the kinematic model, non-linear observation model, and Jacobian calculations.
* **`results.png`**: Plot comparing the estimated state vs. ground truth and showing $3\sigma$ confidence intervals.

## Mathematical Model

### Evolution Model (Prediction)
The rover follows a standard kinematic model:
$$\dot{z} = v$$
$$\dot{v} = a \quad (\text{accelerometer input})$$
$$\dot{\phi} = \omega \quad (\text{gyroscope input})$$

### Observation Model (Update)
The radar measurements are non-linear with respect to the state:
$$z_{radar} = \frac{z}{\cos(\phi \pm d)}$$
$$v_{radar} = \frac{v}{\cos(\phi \pm d)}$$

## Results
The algorithm successfully filters measurement noise, converging toward the true position and velocity values. The estimation errors remain largely within the theoretical $\pm 3\sigma$ bounds.

![Estimation Results](results.png)