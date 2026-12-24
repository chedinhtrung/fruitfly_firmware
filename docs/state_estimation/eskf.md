# Coordinate conventions and notations
 
I use the NED convention usually found in aviation: 
- $+x$: forward in the drone's direction
- $+y$: right hand side 
- $+z$: down pointing at earth 

Coordinate frames are: 
- Earth frame $e$ 
- Body frame $b$ attached to center of mass $G$ of drone
- Sensor frames: IMU frame $i$ and flow frame $f$
- A vector $v$ is an abstract vector. A vector $_bv$ is vector $v$ expressed in the coordinate system of the frame $b$

Rotation convention
- A rotation matrix $_eR_b$ is defined as the operation that changes the coordinate system of a vector from frame $b$ to frame $e$. That is: 

$$_ev = {}_eR_b \ {}_bv$$

- A quaternion $q$ that represents the orientation of frame $b$ relative to frame $e$ is used to transform state vectors as follows: 
    - body -> earth: $_ev = q \otimes {}_bv \otimes q^*$
    - earth -> body: $_bv = q^* \otimes {}_ev \otimes q$
    -  $R(q) = {}_eR_b$ is the rotation matrix from body frame to earth frame obtained from $q$

- $\exp(\omega \Delta t)$: is the exponential map that turns the rotation $\omega \Delta t$ into its corresponding quaternion / rotation matrix

# The Error State Kalman Filter by Joan Sola

### State definition
Joan Sola uses two states: the nominal state and the error state.
 
The nominal state is:

$$
x =
\begin{bmatrix}
p \\
v \\
q \\
a_b \\
\omega_b
\end{bmatrix}
\in R^{16}
$$

- $p$: position in earth frame
- $v$: velocity in earth frame
- $q$: orientation quaternion as defined above 
- $a_b$: accelerometer bias in body frame
- $\omega_b$: gyro bias in body frame

The error state is 
$$
\delta x =
\begin{bmatrix}
\delta p \\
\delta v \\
\delta \theta \\
\delta a_b \\
\delta \omega_b
\end{bmatrix}
\in R^{15}
$$

- $\delta p$, $\delta v$, $\delta a_b$, $\delta w_b$: error in position, velocity, accelerometer bias, and gyroscope bias 
- $\delta \theta \in R^3$: small rotation-angle error 

### Nominal state dynamic 

On each IMU reading, the nominal state is propagated with
$$
p \leftarrow p + v\Delta t + \frac{1}{2}a_w\Delta t^2 
\\ 
v \leftarrow v + a_w\Delta t 
\\ 
q \leftarrow q \otimes \exp\left((\omega_m-\omega_b)\Delta t\right)
\\
a_b \leftarrow a_b
\\
w_b \leftarrow w_b

$$

with:
- $a_m$: measured accelerometer by the IMU
- $a_w = R(q)\ (a_m-a_b)+g$: world-frame acceleration obtained from $a_m$
- $w_m$: measured rotation rate by the IMU

### Error state dynamic 
Since the error state is zero initially, and gets zeroed immediately after each correction, it does not need to be propagated. However, we still need its Jacobian matrix $F_x$ for the covariance propagation, according to Sola:

$$
P \leftarrow F_x\,P\,F_x^\top + Q_x
$$

Define the named blocks:

- $V_i = \sigma_{a_n}^2\Delta t^2I$
- $\Theta_i = \sigma_{\omega_n}^2\Delta t^2I$
- $A_i = \sigma_{a_w}^2\Delta t\,I$
- $\Omega_i = \sigma_{\omega_w}^2\Delta t\,I$

With error-state ordering
$
\delta x =
[\delta p,\ \delta v,\ \delta \theta,\ \delta a_b,\ \delta \omega_b]^\top,
$
the implemented process-noise covariance is

$$
Q_x =
\begin{bmatrix}
0 & 0 & 0 & 0 & 0 \\
0 & V_i & 0 & 0 & 0 \\
0 & 0 & \Theta_i & 0 & 0 \\
0 & 0 & 0 & A_i & 0 \\
0 & 0 & 0 & 0 & \Omega_i
\end{bmatrix}
$$

And 

$$
F_x =
\begin{bmatrix}
I & I\Delta t & 0 & 0 & 0 \\
0 & I & -R[a_u]_\times\Delta t & -R\Delta t & 0 \\
0 & 0 & \exp(-[\omega_u]_\times\Delta t) & 0 & -I\Delta t \\
0 & 0 & 0 & I & 0 \\
0 & 0 & 0 & 0 & I
\end{bmatrix}
$$

This is to replace Joan Sola's $F_i Q_iF_i^T$ in equation (271) because $F_i$ only consists of $I$ on the diagonal. 

Also notice $F_x$ has a lot of 0 and $I$, which means we should optimize it in the code instead of a blind matrix multiplication that does a lot of 1 and 0 multiplication. 

### Correction according to Joan Sola
For a measurement model linearized in error-state form, the residual is:

$$
r = z - h(x_t) \approx H \ \delta x + n
$$
with $z$ is the measurement, $h(x_t)$ is the measurement model applied to the current state, and $n$ is the noise.
Following Solà, the error-state Jacobian $H$ is defined as:

$$
H \;=\; \left.\frac{\partial h}{\partial \delta x}\right|_{x}
$$

and can be written with chain rule as:

$$
H = \left.\frac{\partial h}{\partial x}\right|_{\hat{x}}\left.\frac{\partial x}{\partial \delta x}\right|_{\delta x=0} = H_x \cdot X_{\delta x}
$$
(look up Joan Sola equation 279-281 on how to calculate $X_{\delta x}$ )

The filter update is:

$$
K = PH^\top(HPH^\top + V)^{-1} \\ \delta\hat{x} = Kr\\P \leftarrow (I-KH)P(I-KH)^\top + KVK^\top
$$

(Joseph form, used for improved numerical stability.)

### Error Injection / State Reset

After update, error is injected into the nominal state (Solà reset step):

$$
p \leftarrow p + \delta p,
\quad
v \leftarrow v + \delta v \\ q \leftarrow q \otimes \exp_q(\delta \theta) \\ a_b \leftarrow a_b + \delta a_b,
\quad
\omega_b \leftarrow \omega_b + \delta \omega_b
$$

Then quaternion is normalized.
Reset is trivial according to Sola.

### Optical flow correction 


### ToF ranger correction 


### Barometer correction


### Error injection and reset


# Delayed Correction
When a flow sensor / a GPS sample comes in, it isnt a measurement of the drone's state right NOW. It is a measurement of a moment in the past.
The ESKF cannot correct measurementso of the past. Therefore, I deliberately keep a buffer of IMU and flow measurement (and any other measurement). The propagation / update rule is: 

- Only propagate / update the ESKF with an IMU / measurement sample if the sample is at least $D$ old

With $D$ being a constant that I set empirically. The contract is "a measurement received now is measuring the state at most $D$ in the past".

# False heading corrections (EKF issue)
Symptom: in fast descents the drone turned by up to 90° and never turned back. The likely cause is a wrong heading estimate, which the controller then follows. 

There is no magnetometer, so nothing measures heading. Flow and range cant see it either: if the estimated heading is wrong, the estimated earth-frame velocity is rotated by the same angle, and the two cancel in $_bv = R^T v$. For a heading error $\psi$ about the earth vertical $\hat z$, the error state is

$$
\delta\theta = \psi R^\top \hat z, \quad \delta v = \psi\,(\hat z \times v)
$$

and the predicted flow does not change:

$$
H_v\,\delta v + H_\theta\,\delta\theta = 0
$$

Why the filter gets it wrong: the link between $\delta v$ and $\delta\theta$ is stored in $P$, built up from past velocity estimates. A correction moves $v$ from $v_1$ to $v_2$ without rebuilding that link, but the next $H_\theta$ uses $v_2$. The terms no longer cancel, and what is left is roughly

$$
\frac{|v_2 - v_1|}{\rho}\,\psi
$$

The filter takes this as heading information and puts part of each flow mismatch on heading. Range has no direct heading term, but it still moves heading through the correlations in $P$. A wrong velocity correction is fixed by the next flow samples. A wrong heading correction is never fixed, so it adds up.

**Fix:** `remove_heading_correction()` removes the part of $\delta\theta$ and $\delta\omega_b$ about the earth vertical before injection, for flow and range. With $u = R^\top \hat z$:

$$
\delta\theta \leftarrow \delta\theta - u\,(u^\top\delta\theta), \quad
\delta\omega_b \leftarrow \delta\omega_b - u\,(u^\top\delta\omega_b)
$$

Zeroing only $\delta\theta_z$ is not enough, because body $z$ is only vertical when the drone is level.

The more complete solution is an observability-constrained EKF, which corrects the Jacobians instead of the result.
