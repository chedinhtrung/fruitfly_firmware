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
Since the error state is zero initially, and gets zeroed immediately after each correction, it does not need to be propagated. However, we still need its Jacobian matrix $F_x$, according to Sola:


### Optical flow correction 


### ToF ranger correction 


### Barometer correction


### Error injection and reset


# Delayed Correction
The ESKF cannot correct measurements that represents a time in the past. Therefore, I deliberately keep the 
