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
\tag{1}
$$
The linear momentum $P$ is computed as:
$$\begin{aligned}
P = \sum_{i} P_i &= \sum_{i} m_i v_i = \sum_{i} m_i (v + w \times (r_{i} - x))\\
&= \sum_{i}m_i v + [w]\sum_{i} m_i r^{'}_{i}\\
&= mv + [w]0 = mv
\tag{2}
\end{aligned}$$
where $r^{'}_{i}=r_{i} - x$, note (property of COM):
$$
\sum_{i} m_i (r_i - x) = 0
\tag{3}
$$
The angular momentum $L$ is computed as:
$$\begin{aligned}
L = \sum_{i} L_i &= \sum_{i} r^{'}_{i} \times P_i\\
&= \sum_{i} r^{'}_{i} \times m_i (v + w \times r^{'}_{i})\\
&= \sum_{i} m_i r^{'}_{i} \times (v - [r^{'}_{i}]w)\\
&= -[v]\sum_{i} m_i r^{'}_{i} - \sum_{i} m_i [r^{'}_{i}][r^{'}_{i}]w\\
&= 0 - \sum_{i} m_i [r^{'}_{i}][r^{'}_{i}]w\\
&= (-\sum_{i} m_i [r^{'}_{i}][r^{'}_{i}])w
\tag{4}
\end{aligned}$$
where $I_{c}=(-\sum_{i} m_i [r^{'}_{i}][r^{'}_{i}])=\sum_{i}m_i (({r^{'}_{i}}^Tr^{'}_{i})I_3 - r^{'}_{i}{r^{'}_{i}}^T)$, $I_3$ is 3x3 identity matrix. As a result, we write the angular momentum $L$ as:
$$
L = I_{c}w
\tag{5}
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
\tag{6}
\end{aligned}$$
continue to simplify $I_c$, $R=[axis_x \space axis_y \space axis_z]$ is the rotation matrix corresponding to the orientation of the body and $I_0$ is the constant inertia tensor defined at zero rotation. $r_i^{'} = Rr_{i0}^{'}$, where $r_{r0}'$ is vector corresponding to zero orientation of body ($R = I_3$).
$$\begin{aligned}
{r^{'}_{i}}^Tr^{'}_{i} &= {r_{i0}^{'}}^T R^T R r_{i0}^{'} = {r_{i0}^{'}}^T r_{i0}^{'} \\
r^{'}_{i} {r^{'}_{i}}^T &= R r_{i0}^{'} {r_{i0}^{'}}^T R^T \\
I_c &= \sum_{i}m_i (({r_{i0}^{'}}^T r_{i0}^{'})I_3 - R r_{i0}^{'} {r_{i0}^{'}}^T R^T) \\
&= R\sum_{i}m_i (({r_{i0}^{'}}^T r_{i0}^{'})I_3 - r_{i0}^{'} {r_{i0}^{'}}^T) R^T \\
&= R I_0 R^T
\tag{7}
\end{aligned}$$
Suppose $r_i$ and $r_j$ is the point $i$, $j$ run with rigid body, vector $r_{ij} = r_i-r_j$, we derive $r_{ij}$ to get the velocity of the vector, $\dot{r_{ij}} = w \times r_i - w \times r_j = w \times r_{ij}$, now we can derive rotation matrix R:
$$\begin{aligned}
\dot{R} &= [\dot{axis_x} \space \dot{axis_y} \space \dot{axis_z}]\\
&= [w \times axis_x \space w \times axis_y \space w \times axis_z]\\
&= [w]R\\
\tag{8}
[w] &= \dot{R}R^T
\end{aligned}$$
With these definitions, we can derive the equations of motion for a rigid body. The equations
corresponding to the linear force can be evaluated as:
$$
f = \dot{P} = m\dot{v}
\tag{9}
$$
The equations corresponding to the torque can be evaluated as:
$$\begin{aligned}
\tau = \dot{L} &= \dot{I_cw} = (\dot{RI_0R^T})w + I_c\dot{w} \\
&= (\dot{R}I_0R^T + RI_0\dot{R^T})w + I_c\dot{w} \\
&= ([w]RI_0R^T + RI_0([w]R)^T)w + I_c\dot{w} \\
&= ([w]I_c + I_c[w])w + I_c\dot{w}\\
&= w \times I_c w + I_c w\times w + I_c\dot{w} \\
&= I_c\dot{w} + w \times I_c w
\tag{10}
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
\tag{11}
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
\tag{12}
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
\tag{13}
$$
The angular velocity is computed as:
$$\begin{aligned}
[w] = \dot{R(q)}R(q)^T &= (\sum_j \frac{\partial R}{\partial q_j}\dot{q_j})R(q)^T \\
&= \sum_j \frac{\partial R}{\partial q_j}R(q)^T\dot{q_j}
\tag{14}
\end{aligned}$$
note: $[w]$ is always a skew-symmetric matrix, so $\frac{\partial R}{\partial q_j}R(q)^T$ is also a skew-symmetric matrix which we can represent as $[(J_w)_j]$. $w$ can be computed as:
$$\begin{aligned}
[w] &= \begin{bmatrix}
0 & -w_z & w_y \\
w_z & 0 & -w_x \\
-w_y & w_x & 0
\end{bmatrix} \\
&= \sum_j \begin{bmatrix}
0 & -J_{jw_z} & J_{jw_y} \\
J_{jw_z} & 0 & -J_{jw_x} \\
-J_{jw_y} & J_{jw_x} & 0
\end{bmatrix} \dot{q_j} \\
w_x &= \sum_j J_{wj_x}\dot{q_j} \\
w_y &= \sum_j J_{wj_y}\dot{q_j} \\
w_z &= \sum_j J_{wj_z}\dot{q_j} \\
w &= J_w\dot{q}
\tag{15}
\end{aligned}$$
where $(J_w)_j$ is the $j^{th}$ column of $J_w$. Now we can rewrite $V=\begin{bmatrix}v\\w\end{bmatrix}$ as:
$$
V = \begin{bmatrix}J_v\\J_w\end{bmatrix}\dot{q}
$$
Subsitute in the kinematic energy as:
$$
T = \frac{1}{2}\dot{q}^T J^T M_c J \dot{q}
\tag{16}
$$
Using the recipe for Lagrangian dynamics, we first compute
$\frac{\partial T}{\partial \dot{q}}$ as:
$$\begin{aligned}
\frac{\partial T}{\partial \dot{q_j}} &= \frac{1}{2}{(J)_j}^T M_c J \dot{q} + \frac{1}{2}\dot{q}^TJ^T M_c (J)_j \\
&= {(J)_j}^T M_c J \dot{q} \\
\frac{\partial T}{\partial \dot{q}} &= J^TM_cJ\dot{q}
\tag{17}
\end{aligned}$$
where the notation $(J)_j$ denotes the $j^{th}$ column of the matrix $J$. Example of matrix derivation:
$$\begin{aligned}
S &= q^T X q =
\begin{bmatrix}
q_0 & q_1 & ... & q_n
\end{bmatrix} X
\begin{bmatrix}
q_0 \\
q_1 \\
... \\
q_n
\end{bmatrix} \\
&=\begin{bmatrix}
q_0 & q_1 & ... & q_n
\end{bmatrix}
\begin{bmatrix}
(Xq)_{0} \\
(Xq)_{1} \\
... \\
(Xq)_{n}
\end{bmatrix} \\
&= \begin{bmatrix}
(q^TX)_0 & (q^TX)_1 & ... & (q^TX)_n
\end{bmatrix}
\begin{bmatrix}
q_0 \\
q_1 \\
... \\
q_n
\end{bmatrix}
\\
\frac{\partial S}{\partial q_j} &=
(Xq)_{j_{col}} + (q^TX)_{j_{row}} = (X)_{j_{row}}q +q^T(X)_{j_{col}} = ((X)_{j_{row}} + (X)_{j_{col}}^T)q\\
\frac{\partial S}{\partial q}
&= (X^T + X)q \\
\end{aligned}$$
If $X$ is symmetric matrix ($X^T = X$), $\frac{\partial S}{\partial q} = 2Xq$. Now we continue to calculate the term $\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial T}{\partial \dot{q}})$ is computed as:
$$\begin{aligned}
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial T}{\partial \dot{q}}) = {(J)_j}^T M_c J \ddot{q} +
{(J)_j}^T M_c \dot{J} \dot{q} + \\
{(J)_j}^T \dot{M_c} J \dot{q} +
\dot{(J)_j}^T M_c J\dot{q}
\tag{18}
\end{aligned}$$
Then evaluation the term $\frac{\partial T}{\partial q}$ as:
$$\begin{aligned}
\frac{\partial T}{\partial q_j} &= \frac{1}{2}\dot{q}^T J^T M_c \frac{\partial J}{\partial q_j}\dot{q} +
\frac{1}{2}\dot{q}^T J^T \frac{\partial M_c}{\partial q_j}J\dot{q} +
\frac{1}{2}\dot{q}^T \frac{\partial J^T}{\partial q_j} M_c J\dot{q} \\
&=\dot{q}^T \frac{\partial J^T}{\partial q_j} M_c J\dot{q} + \frac{1}{2}\dot{q}^T J^T \frac{\partial M_c}{\partial q_j}J\dot{q}
\tag{19}
\end{aligned}$$
Using above equations (18) and (19), we write down the left part of Lagrange’s equations:
$$\begin{aligned}
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial T}{\partial \dot{q_j}}) -\frac{\partial T}{\partial q_j} = {(J)_j}^T M_c J \ddot{q} + {(J)_j}^T M_c \dot{J} \dot{q} + \\
{(J)_j}^T \dot{M_c} J \dot{q} - \frac{1}{2}\dot{q}^T J^T \frac{\partial M_c}{\partial q_j}J\dot{q} + \\
(\dot{(J)_j}^T M_c J\dot{q} - (\frac{\partial J}{\partial q_j}\dot{q})^T M_c J\dot{q})
\tag{20}
\end{aligned}$$
Compare equation (20) with Lagrange’s equantion, the first term is the mass Matrix $M(q)$, the rest terms as Coriolis and centrifugal forces $C(q, \dot{q})$. Here,
we will show that the third, fourth, and fifth terms of this equation can be greatly reduced. \
**Third term:**
$$\begin{aligned}
{(J)_j}^T \dot{M_c} J \dot{q} &= {(J_w)_j}^T \dot{I_c} J_w q \\
&= {(J_w)_j}^T \dot{(RI_0R^T)} w \\
&= {(J_w)_j}^T[w]I_c w
\tag{21}
\end{aligned}$$
The linear iterm in $M_c$ is constant, see equation (11). Equation (10) indicates $\dot{(RI_0R^T)} w = [w]I_c w$. \
**Forth term:**
$$\begin{aligned}
\frac{1}{2}\dot{q}^T J^T \frac{\partial M_c}{\partial q_j}J\dot{q} &= \frac{1}{2} (J_w \dot{q})^T \frac{\partial I_c}{\partial q_j} J_w\dot{q} \\
&= \frac{1}{2} w^T (\frac{\partial R}{\partial q_j} I_0 R^T + R I_0 (\frac{\partial R}{\partial q_j})^T) w \\
&= w^T (\frac{\partial R}{\partial q_j} I_0 R^T) w \\
&= w^T (\frac{\partial R}{\partial q_j} R^T I_c) w \\
&=w^T [(J_w)_j] I_c w \\
&= -{(J_w)_j}^T [w] I_c w
\tag{22}
\end{aligned}$$
Here we substitute $\frac{\partial R}{\partial q_j} R^T = [(J_w)_j]$ correspond to equation (14) and (15). The last step is to use the equation ($a \cdot (b \times c) = -b \cdot (a \times c) $). \
**Fifth term:**
$$\begin{aligned}
&\dot{(J)_j}^T M_c J\dot{q} - (\frac{\partial J}{\partial q_j}\dot{q})^T M_c J\dot{q}) \\
&= \begin{bmatrix}
{(\dot{J_v})_j}^T & {(\dot{J_w})_j}^T
\end{bmatrix}
\begin{bmatrix}
m I_3 & 0 \\
0 & I_c
\end{bmatrix}
\begin{bmatrix}
J_v \dot{q} \\
J_w \dot{q}
\end{bmatrix} \\
&-
\begin{bmatrix}
(\frac{\partial J_v}{\partial q_j}\dot{q})^T & \frac{\partial J_w}{\partial q_j}\dot{q})^T
\end{bmatrix}
\begin{bmatrix}
m I_3 & 0 \\
0 & I_c
\end{bmatrix}
\begin{bmatrix}
J_v \dot{q} \\
J_w \dot{q}
\end{bmatrix} \\
\tag{23}
\end{aligned}$$
The linear term can be extracted and simplified as:
$$\begin{aligned}
m(\dot{(J)_j}^T - (\frac{\partial J_v}{\partial q_j}\dot{q})^T)J_v \dot{q} &= m(\sum_{k} \frac{\partial (J_v)_j}{\partial q_k}\dot{q_k} - \sum_{k} \frac{\partial (J_v)_k}{\partial q_j}\dot{q_k})^TJ_v \dot{q} \\
&= m(\sum_{k}\frac{\partial ^2 x}{\partial q_j \partial q_k}\dot{q_k} - \sum_{k}\frac{\partial ^2 x}{\partial q_k \partial q_j} \dot{q_k})^T J_v \dot{q} \\
&= 0
\tag{24}
\end{aligned}$$
The above derivation uses the property of the Jacobian of the linear velocity $(J_v)_j = \frac{\partial x}{\partial q_j}$, see equation (13). We now extract and simplify the angular term in equation (23) as:
$$\begin{aligned}
{(\dot{J_w})_j}^T I_c J_w \dot{q} - (\frac{\partial J_w}{\partial q_j} \dot{q})^T I_c J_w \dot{q} &= ((\dot{J_w})_j - \frac{\partial J_w}{\partial q_j} \dot{q})^T I_c J_w \dot{q} \\
&= (\sum_{k} \frac{\partial (J_w)_j}{\partial q_k}\dot{q_k} - \sum_{k} \frac{\partial (J_w)_k}{\partial q_j}\dot{q_k})^T I_c w \\
&= (\sum_{k}(\frac{\partial (J_w)_j}{\partial q_k} - \frac{\partial (J_w)_k}{\partial q_j})\dot{q_k})^T I_c w \\
&= (\sum_{k} z_{jk} \dot{q_k})^T I_c w
\tag{25}
\end{aligned}$$
where $z_{jk} = \frac{\partial (J_w)_j}{\partial q_k} -  \frac{\partial (J_w)_k}{\partial q_j}$, we consider the skew symmetric form:
$$\begin{aligned}
[z_{jk}] &= [\frac{\partial (J_w)_j}{\partial q_k} -  \frac{\partial (J_w)_k}{\partial q_j}] \\
&= \frac{\partial [(J_w)_j]}{\partial q_k} - \frac{\partial [(J_w)_k]}{\partial q_j} \\
&= (\frac{\partial ^2R}{\partial q_j \partial q_k}R^T + \frac{\partial R}{\partial q_j}\frac{\partial R^T}{\partial q_k}) - (\frac{\partial ^2R}{\partial q_k \partial q_j}R^T + \frac{\partial R}{\partial q_k}\frac{\partial R^T}{\partial q_j}) \\
&= \frac{\partial R}{\partial q_j} R^T (\frac{\partial R}{\partial q_k} R^T)^T - \frac{\partial R}{\partial q_k} R^T (\frac{\partial R}{\partial q_j} R^T)^T \\
&= [(J_w)_j][(J_w)_k]^T - [(J_w)_k][(J_w)_j]^T \\
&= -[(J_w)_j][(J_w)_k] + [(J_w)_k][(J_w)_j] \\
&= [(J_w)_k \times (J_w)_j]
\tag{26}
\end{aligned}$$
Here we apply equation (14), (15) in the third line, and use identity $[a \times b] = [a][b] - [b][a]$ in the last line. So we can get:
$$
z_{jk} = (J_w)_k \times (J_w)_j = [(J_w)_k] (J_w)_j
\tag{27}
$$
Substituting equation (27) in equation (25) which can be computed as:
$$\begin{aligned}
(\sum_{k} z_{jk} \dot{q_k})^T I_c w &= (\sum_{k} [(J_w)_k](J_w)_j \dot{q_k})^T I_c w \\
&= ((\sum_{k}[(J_w)_k] \dot{q_k}) (J_w)_j)^T I_c w \\
&= ([\sum_{k} (J_w)_k \dot{q_k}] (J_w)_j)^T I_c w \\
&= ([J_w \dot{q}] (J_w)_j)^T I_c w \\
&= {(J_w)_j}^T[w]^T I_c w \\
&= -{(J_w)_j}^T[w] I_c w
\tag{28}
\end{aligned}$$
Finally we put equations together, first we substitute equation (21), (22), (24) and (28) into equation (20), we get:
$$\begin{aligned}
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial T}{\partial \dot{q_j}}) -\frac{\partial T}{\partial q_j} &= {(J)_j}^T M_c J \ddot{q} + {(J)_j}^T M_c \dot{J} \dot{q} \\
&+
{(J_w)_j}^T[w]I_c w + {(J_w)_j}^T[w]I_c w - {(J_w)_j}^T[w] I_c w \\
&= {(J)_j}^T M_c J \ddot{q} + {(J)_j}^T M_c \dot{J} \dot{q} + {(J_w)_j}^T[w] I_c w \\
&= ({(J)_j}^T M_c J) \ddot{q} + ({(J)_j}^T M_c \dot{J} + {(J)_j}^T[\tilde w] M_c J)\dot{q}
\tag{29}
\end{aligned}$$
Let's explain the third term and $[\tilde w]$, consider:
$$\begin{aligned}
[\tilde w] &=
\begin{bmatrix}
0 & 0 \\
0 & [J_w \dot{q}]
\end{bmatrix} \\
{(J)_j}^T[\tilde w] M_c J \dot{q} &= \begin{bmatrix}
{(J_v)_j}^T & {(J_w)_j}^T
\end{bmatrix}
\begin{bmatrix}
0 & 0 \\
0 & [J_w \dot{q}]
\end{bmatrix} M_c J \dot{q} \\
&= \begin{bmatrix}
0 & {(J_w)_j}^T [w]
\end{bmatrix}
\begin{bmatrix}
m I_3 & 0 \\
0 & I_c
\end{bmatrix} J \dot{q} \\
&= \begin{bmatrix}
0 & {(J_w)_j}^T [w] I_c
\end{bmatrix}
\begin{bmatrix}
J_v \\
J_w
\end{bmatrix} \dot{q} \\
&= {(J_w)_j}^T [w] I_c (J_w \dot{q}) \\
&= {(J_w)_j}^T [w] I_c w
\tag{30}
\end{aligned}$$
Now we can write the equations for all the $q_j$ in the vector form, we get:
$$\begin{aligned}
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial T}{\partial \dot{q}}) -\frac{\partial T}{\partial q} &= (J^T M_c J) \ddot{q} + (J^T M_c \dot{J} + J^T[\tilde w] M_c J)\dot{q}
\tag{31}
\end{aligned}$$
**Derivation using Newton-Euler equations** \
We can alternatively derive the result in equation (31) from the Newton-Euler equations in Equation (11). Using Equation (13) and (15), we substitute the Cartesian velocities $v$, $w$ in terms of the generalized velocities $\dot{q}$ into Equation:
$$\begin{aligned}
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
\end{bmatrix} &=
\begin{bmatrix}
f \\
\tau \\
\end{bmatrix} \\
M_c (\dot{J\dot{q}}) +
\begin{bmatrix}
0 \\
[w] I_c w
\end{bmatrix}
&= \begin{bmatrix}
f \\
\tau
\end{bmatrix} \\
M_c(J\ddot{q} + \dot{J}\dot{q}) + \begin{bmatrix}
0 \\
[w] I_c w
\end{bmatrix} &= \begin{bmatrix}
f \\
\tau
\end{bmatrix} \\
(J^T M_c J) \ddot{q} + J^T M_c \dot{J} \dot{q} +
{J_w}^T [w] I_c w &= 
{J_v}^T f + {J_w}^T \tau \\
(J^T M_c J) \ddot{q} + (J^T M_c \dot{J} + J^T[\tilde w] M_c J)\dot{q} &= 
{J_v}^T f + {J_w}^T \tau
\tag{32}
\end{aligned}$$
In the fourth line, we multiply $J^T$ on both side, then using equation (30) in the last line to get the result. Finally we can check the form $M(q)\ddot{q} + C(q, \dot{q}) = Q$, where the Mass matrix, the Coriolis term and the generalized forces are defined as:
$$\begin{aligned}
M(q) &= J^T M_c J \\
C(q, \dot{q}) &= J^T M_c \dot{J} + J^T[\tilde w] M_c J \\
Q &= {J_v}^T f + {J_w}^T \tau
\tag{33}
\end{aligned}$$
note: gravity will be calculated in $Q$. Some materials will use $L = T - U$. $U$ is the 
potential energy And calculate
$
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial L}{\partial \dot{q}}) -\frac{\partial L}{\partial q}
$, and we can always get the same form, by the way we also make a quick drivation on gravitational potential energy $U = mg \cdot x$ as example, first we compute on $\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial U}{\partial \dot{q}})$:
$$\begin{aligned}
\frac{\partial U}{\partial \dot{q}} &= 0 \\
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial U}{\partial \dot{q}}) &= 0
\tag{34}
\end{aligned}$$
then $\frac{\partial U}{\partial q}$:
$$\begin{aligned}
\frac{\partial U}{\partial q} &= m (\frac{\partial x}{\partial q})^T g \\
&= J_v^T (mg)
\tag{35}
\end{aligned}$$
Now we combine equation (34) and (35), we get $\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial U}{\partial \dot{q}}) - \frac{\partial U}{\partial q} = -J_v^T (mg)$ which will exist in the term $Q$, and we get:
$$
\frac{\mathrm{d}}{\mathrm{d}t} (\frac{\partial L}{\partial \dot{q}}) -\frac{\partial L}{\partial q} = {J_v}^T(-mg) + {J_v} f + {J_w}^T \tau
$$
#### Spatial Vector
Let's involve 6-D vector space, remember spatial velocity
$
V = \begin{bmatrix}
v \\
w
\end{bmatrix}
$, spatial force
$
F = \begin{bmatrix}
f \\
\tau
\end{bmatrix}
$ and spatial inertia
$
\Iota = M_c = \begin{bmatrix}
m I_3 & 0 \\
0 & I_c
\end{bmatrix}
$, spatial momentum is compute as
$
\begin{bmatrix}
P \\
L
\end{bmatrix} = \Iota V
$, the derivation of spatial momentum is the spatial force
$$
\begin{bmatrix}
f \\
\tau
\end{bmatrix} = \begin{bmatrix}
(\dot{m I_3 v}) \\
(\dot{R I_0 R^T w})
\end{bmatrix} = \begin{bmatrix}
m I_3 \dot{v} \\
I_c \dot{w} + w \times I_c w
\end{bmatrix} = \Iota \dot{V} + {V \times}^* I V
\tag{36}
$$
Let talk about spatial vector algebra and we will know how to calculate ${V \times}^*$, we define operator $^*$ for any invertible spatial matrix D:
$$
D^* = D^{-T} = (D^{-1})^T = (D^{T})^{-1}
$$


### Controller
#### LQR

