# VCore Design Document
This document will provide details of important modules.
## Transform
A trait for every class which derives from it can translate, rotate, scale and any homogeneous transform.objects can have multiple children and optinal one parent. Each object will attach a frame for hierarchy.
## Primitive
Inherit from Transform, it represents a singleton shape, it can be vertex, edge, face, surface mesh, curve, tetrahedron and etc.
## Object
Inherit from Primitive, Object is used for grouping mutiple shapes, in default, primitives in object are children of object, but something like Link, Joint are not that case.
## Robot
Inherit from Object, it is a group of base link and base joint.
## Scene

## Physics Engine

### Multibody Dynamics
#### Rigid Body Dynamics: Newton-Euler equations
$v$ represents the velocity of rigid body, $r_{i}$  represents point $i$ in rigid body, $x$ is COM(center of Mass), the velocity of point $i$ is $v_i$:
$$
\dot{r_{i}} = v_i = v + w \times (r_{i} - x)
$$
The linear momentum $P$ is computed as:
$$\begin{aligned}
P = \sum_{i} P_i &= \sum_{i} m_i v_i = \sum_{i} m_i (v + w \times (r_{i} - x))\\
&= \sum_{i}m_i v + [w]\sum_{i} m_i r^{'}_{i}\\
&= mv + [w]0 = mv
\end{aligned}$$
where $r^{'}_{i}=r_{i} - x$, note (property of COM):
$$\sum_{i} m_i (r_i - x) = 0$$
The angular momentum $L$ is computed as:
$$\begin{aligned}
L = \sum_{i} L_i &= \sum_{i} r^{'}_{i} \times P_i\\
&= \sum_{i} r^{'}_{i} \times m_i (v + w \times r^{'}_{i})\\
&= \sum_{i} m_i r^{'}_{i} \times (v - [r^{'}_{i}]w)\\
&= -[v]\sum_{i} m_i r^{'}_{i} - \sum_{i} m_i [r^{'}_{i}][r^{'}_{i}]w\\
&= 0 - \sum_{i} m_i [r^{'}_{i}][r^{'}_{i}]w\\
&= (-\sum_{i} m_i [r^{'}_{i}][r^{'}_{i}])w
\end{aligned}$$
where $I_{c}=(-\sum_{i} m_i [r^{'}_{i}][r^{'}_{i}])=\sum_{i}m_i (({r^{'}_{i}}^Tr^{'}_{i})I_3 - r^{'}_{i}{r^{'}_{i}}^T)$, $I_3$ is 3x3 identity matrix. As a result, we write the angular momentum $L$ as:
$$
L = I_{c}w
$$
Here we explain more on inertia, The tensor $I_c$ is expressed in terms of ${r_{i}}^{'}$ as the symmetric matrix:
$$\begin{aligned}
I_c &= \sum_{i}\begin{bmatrix}
                m_i(r_{iy}^{'2} + r_{iz}^{'2}) & -m_i r_{ix}^{'} r_{iy}^{'} & -m_i r_{ix}^{'} r_{iz}^{'} \\
                -m_i r_{iy}^{'} r_{ix}^{'} & m_i(r_{ix}^{'2} + r_{iz}^{'2}) & -m_i r_{iy}^{'} r_{iz}^{'} \\
                -m_i r_{iz}^{'} r_{ix}^{'} & -m_i r_{iz}^{'} r_{iy}^{'} & m_i(r_{ix}^{'2} + r_{iy}^{'2}) \end{bmatrix} \\
&= \sum_{i} m_i({r_i^{'}}^T r_i^{'}\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1 \\
\end{bmatrix} - \begin{bmatrix}
r_{ix}^{'2} & r_{ix}^{'} r_{iy}^{'} & r_{ix}^{'} r_{iz}^{'} \\
r_{iy}^{'} r_{ix}^{'} & r_{iy}^{'2} & r_{iy}^{'} r_{iz}^{'} \\
r_{iz}^{'} r_{ix}^{'} & r_{iz}^{'} r_{iy}^{'} & r_{iz}^{'2} \\
\end{bmatrix}) \\
&= \sum_{i}m_i (({r^{'}_{i}}^Tr^{'}_{i})I_3 - r^{'}_{i}{r^{'}_{i}}^T),\space {r_i^{'}}^T r_i^{'} = r_{ix}^{'2} + r_{iy}^{'2} + r_{iz}^{'2} \\
\end{aligned}$$
continue to simplify $I_c$, $R=[axis_x \space axis_y \space axis_z]$ is the rotation matrix corresponding to the orientation of the body and $I_0$ is the constant inertia tensor defined at zero rotation. $r_i^{'} = Rr_{i0}^{'}$, where $r_{r0}'$ is vector corresponding to zero orientation of body ($R = I_3$).
$$\begin{aligned}
{r^{'}_{i}}^Tr^{'}_{i} &= {r_{i0}^{'}}^T R^T R r_{i0}^{'} = {r_{i0}^{'}}^T r_{i0}^{'} \\
r^{'}_{i} {r^{'}_{i}}^T &= R r_{i0}^{'} {r_{i0}^{'}}^T R^T \\
I_c &= \sum_{i}m_i (({r_{i0}^{'}}^T r_{i0}^{'})I_3 - R r_{i0}^{'} {r_{i0}^{'}}^T R^T) \\
&= R\sum_{i}m_i (({r_{i0}^{'}}^T r_{i0}^{'})I_3 - r_{i0}^{'} {r_{i0}^{'}}^T) R^T \\
&= R I_0 R^T
\end{aligned}$$
Suppose $r_i$ and $r_j$ is the point $i$, $j$ run with rigid body, vector $r_{ij} = r_i-r_j$, we derive $r_{ij}$ to get the velocity of the vector, $\dot{r_{ij}} = w \times r_i - w \times r_j = w \times r_{ij}$, now we can derive rotation matrix R:
$$\begin{aligned}
\dot{R} &= [\dot{axis_x} \space \dot{axis_y} \space \dot{axis_z}]\\
&= [w \times axis_x \space w \times axis_y \space w \times axis_z]\\
&= [w]R\\
[w] &= \dot{R}R^T
\end{aligned}$$
With these definitions, we can derive the equations of motion for a rigid body. The equations
corresponding to the linear force can be evaluated as:
$$
f = \dot{P} = m\dot{v}
$$
The equations corresponding to the torque can be evaluated as:
$$\begin{aligned}
\tau = \dot{L} &= \dot{I_cw} = (\dot{RI_0R^T})w + I_c\dot{w} \\
&= (\dot{R}I_0R^T + RI_0\dot{R^T})w + I_c\dot{w} \\
&= ([w]RI_0R^T + RI_0([w]R)^T)w + I_c\dot{w} \\
&= ([w]I_c + I_c[w])w + I_c\dot{w}\\
&= w \times I_c w + I_c w\times w + I_c\dot{w} \\
&= I_c\dot{w} + w \times I_c w
\end{aligned}$$
combine force and toruqe into one equation, we arrive at the Newton-Euler equations:
$$
\begin{bmatrix}
mI_3 & 0 \\
0 & I_c \\
\end{bmatrix}
\begin{bmatrix}
\dot{v} \\
\dot{w} \\
\end{bmatrix} +
\begin{bmatrix}
0 \\
w \times I_c w \\
\end{bmatrix} =
\begin{bmatrix}
f \\
\tau \\
\end{bmatrix}
$$
#### Rigid Body Dynamics: Lagrange’s equations
The kinetic energy of the rigid body using the notions in Equation:
$$\begin{aligned}
T &= \sum_i T_i = \sum_i \frac{1}{2}m_i\dot{{r_i}}^T\dot{r_i}\\
&= \sum_i \frac{1}{2}m_i(v + [w] {r_i}^{'})^T(v + [w]{r_i}^{'}) \\
&= \sum_i \frac{1}{2}m_i(v^T + {{r_i}^{'}}^T[w]^T)(v + [w]{r_i}^{'}) \\
&= \sum_i \frac{1}{2}m_i(v^Tv + v^T[w]{r_i}^{'} + {{r_i}^{'}}^T[w]^Tv + {{r_i}^{'}}^T[w]^T[w]{r_i}^{'}) \\
&= \frac{1}{2}mv^Tv + \sum_i\frac{1}{2}(0 + 0+m_i([{r_i}^{'}]w)^T([{r_i}^{'}]w) \\
&= \frac{1}{2}mv^Tv + \frac{1}{2}w^T(-\sum_i m_i[{r_i}^{'}][{r_i}^{'}])w \\
&= \frac{1}{2}mv^Tv + \frac{1}{2}w^T I_c w \\
&= \frac{1}{2}
\begin{bmatrix}
v^T & w^T
\end{bmatrix}
\begin{bmatrix}
mI_3 & 0 \\
0 & I_c
\end{bmatrix}
\begin{bmatrix}
v \\
w
\end{bmatrix} \\
&= \frac{1}{2}V^TM_cV
\end{aligned}$$
where $V=\begin{bmatrix}
v \\
w
\end{bmatrix}$ and $M_c=\begin{bmatrix}
mI_3 & 0 \\
0 & I_c
\end{bmatrix}$.
Now we relate the velocities in the Cartesian
space $V$ to the generalized velocities $q$. Let $x(q)$ and $R(q)$ represent the COM and orientation of rigid body. The linear velocity of COM is computed as:
$$
\dot{x(q)} = \frac{\partial x}{\partial q}\dot{q}=J_v\dot{q}
$$
The angular velocity is computed as:
$$\begin{aligned}
[w] = \dot{R(q)}R(q)^T &= (\sum_j \frac{\partial R}{\partial q_j}\dot{q_j})R(q)^T \\
&= \sum_j \frac{\partial R}{\partial q_j}R(q)^T\dot{q_j}
\end{aligned}$$
note: $[w]$ is always a skew-symmetric matrix, so $\frac{\partial R}{\partial q_j}R(q)^T$ is also a skew-symmetric matrix which we can represent as $[J_{wj}]$. $w$ can be computed as:
$$
[w] = \begin{bmatrix}
0 & -w_z & w_y \\
w_z & 0 & -w_x \\
-w_y & w_x & 0
\end{bmatrix} \\
= \sum_j \begin{bmatrix}
0 & -J_{jw_z} & J_{jw_y} \\
J_{jw_z} & 0 & -J_{jw_x} \\
-J_{jw_y} & J_{jw_x} & 0
\end{bmatrix} \dot{q_j} \\
w_x = \sum_j J_{wj_x}\dot{q_j} \\
w_y = \sum_j J_{wj_y}\dot{q_j} \\
w_z = \sum_j J_{wj_z}\dot{q_j} \\
w = J_w\dot{q}
$$
where $[J_{wj}]$ is the $j^{th}$ column of $J_w$. Now we can rewrite $V=\begin{bmatrix}v\\w\end{bmatrix}$ as:
$$
V = \begin{bmatrix}J_v\\J_w\end{bmatrix}\dot{q}
$$

### Controller
#### LQR


