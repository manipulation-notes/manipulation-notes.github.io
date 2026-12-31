---
layout: default
title: Planning Through Contact
math: true
---

# Planning Through Contact

When we [planned pushes](push-planning.md), we decided how the object should move and let the mechanics of pushing worry about the forces. This is possible because friction with the table holds the object in place whenever we stop. In this section, we'll look at problems where this is no longer the case. If we want to balance a block on its corner, or tip it over, then the forces are the plan! We need to decide where to touch, how hard to push,
and in which direction, all at the same time.

We'll do so by writing down what we want as a cost, and the mechanics of contact as constraints. This gives us an optimization problem that we can hand over to a solver. If terms such as "quadratic program" are new to you, then take a look at our [Primer on Optimization](../mechanics/optimization.md) first.

## Balancing and Pivoting

### Balancing in the Plane

Consider the block visualized in Fig. 1. Our goal is to balance
the block on the corner which means that it maintains: a) constant $\theta$
angle with respect to the horizontal, and b) sticking contact at the corner
(which means zero relative velocity between the object and table). This problem
is static and inertial forces play no role. Our decision variable is the __wrench__
applied to the center of mass. We will discuss how this wrench can be supplied
via an external contact (e.g., exerted by a finger) in following subsections.

<figure>
<p align="center">
  <img src="figures/pivoting.png" style="width: 35vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Figure of a block balancing in static equilibrium subject to the body wrench $\mathbf{w}$ and frictional contact.
</figcaption>
</figure>

One approach to formalizing balancing the block in 2D is choosing a "minimal" wrench
value (in the 2-norm sense) by solving the following optimization program:

$$
\begin{aligned}
    \min_{\mathbf{w} \in \mathbb{R}^3, \mathbf{f}_c \in \mathbb{R}^2} \quad & \frac{1}{2} \mathbf{w}^{T} \mathrm{Q}_w \mathbf{w} + \frac{1}{2} \mathbf{f}^T_c \mathrm{Q}_f \mathbf{f}_c &  \\
    \text{s.t.} \quad &  \mathrm{J}_c \mathbf{f}_c + \mathbf{w} + m\mathbf{g}= 0 & \text{Static Equilibrium} \\
    &0 \leq f_n & \text{Contacts can only push} \\
    &0 \leq \mu f_n - f_t \quad \quad  & \text{Right Friction Cone} \\
    &0 \leq \mu f_n + f_t \quad \quad  & \text{Left Friction Cone}
\end{aligned}
$$

where $\mathrm{Q}_w$ and $\mathrm{Q}_f$ are both symmetric positive definite matrices
of appropriate size, $\mathbf{f}_c = (f_t, f_n)$, $\mathbf{g} \in \mathbb{R}^3$ is the
gravitational acceleration (a linear acceleration applied to the center of mass with
no torsional contribution), and $\mathrm{J}_c$ is the configuration dependent $3\times 2$
Jacobian matrix. The Jacobian is a known and constant matrix given the object configuration.
We can formulate this into a standard QP form by defining:

$$
\begin{aligned}
    \mathbf{x}_{5\times 1} & = (\mathbf{f}^T_c, \; \mathbf{w}^T)^T\\
    \mathrm{Q}_{5\times 5} & = \text{diag}\{\mathrm{Q}_f, \; \mathrm{Q}_w \} \\
    \mathrm{A}_{3\times 5} & = \begin{bmatrix} \mathrm{J}_c & \mathrm{I}_{3\times 3} \end{bmatrix} \\
    \mathbf{b}_{3\times 1} & = - m \mathbf{g} \\
    \mathrm{C}_{3\times 5} & = -\begin{bmatrix} 0 & 1 & 0 & 0& 0 \\ -1 & \mu & 0 &  0 & 0 \\ 1 & \mu & 0 &  0 & 0 \end{bmatrix} \\
    \mathbf{d}_{3\times 1} & = (0, 0, 0)^T
\end{aligned}
$$

and writing:

$$
\begin{aligned}
    \min_{\mathbf{x} \in \mathbb{R}^5} \quad & \frac{1}{2} \mathbf{x}^{T} \mathrm{Q} \mathbf{x} &  \\
    \text{s.t.} \quad &  \mathrm{A} \mathbf{x} = \mathbf{b} & \\
    & \mathrm{C} \mathbf{x} \leq \mathbf{d} = \mathbf{0}  &
\end{aligned}
$$

If gravity did not exist (i.e., we were trying to pivot in the plane orthogonal
to the gravitational vector), then by carefully inspecting the constraints to
this quadratic program, we note that the optimal solution $\mathbf{x}^*$ must belong
to the null space of $\mathrm{A}$ which comes from the force balance constraint.
Intuitively, this means we can scale the solution uniformly and it would still
satisfy the constraints. This is equivalent to saying if we increase the external
wrench applied to the object, the frictional force provided by the table will also
increase proportionally to cancel it out. However, we do note that this scaling
effect will increase the loss and so the optimal choice would be to let the object
rest against the support surface but to not apply any force. Since there are no
other forces (again we are in the plane orthogonal to gravity) then the object
would stay still and be "pivoting".

The more interesting case is when gravity does exist -- we can illustrate what the solution space looks like by visualizing the composite wrench cone due to
frictional contact and the gravity force in the object frame. Fig. 2 shows
the composite wrench cone due to friction in orange. To balance the block, the contact wrench and the body wrench together
must cancel out the effect of gravity, i.e. $\mathbf{w} = - m \mathbf{g} - \mathrm{J}_c \mathbf{f}_c$. This means that the
admissible set (satisfying the balance constraints) is the wrench cone flipped and shifted such that its tip is at
$-m\mathbf{g}$, shown in blue. If we only penalize the body wrench, then the smallest wrench lies at the closest point to the
origin in this set. Penalizing the contact force as well pulls the solution towards the tip.
The composite wrench cone is unbounded because $\mathrm{C}$ defines an __unbounded__ cone
over the admissible contact reaction forces which allows for the arbitrary scaling up
of the reaction force to accommodate the scaling of the body wrench.

<figure>
<p align="center">
  <img src="figures/balance-solution.png" style="width: 40vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Visualization of Static Balance Solution Space for the worked example below. The wrench cone due to
  friction is in orange and the set of body wrenches that balance the block is in blue.
</figcaption>
</figure>

### Worked Example

Let's assume $\theta = 30^\circ$, the block is a square of side length $a=1$, its
mass is $m=1$, and the gravitational acceleration constant is $10 \; m/s^2$, the friction
coefficient $\mu=0.3$, and use identity matrices for $\mathrm{Q}_w$ and $\mathrm{Q}_f$. We will
first calculate the contact Jacobian $\mathrm{J}_c$:

$$
\begin{aligned}
    \mathrm{J}_c & = \begin{bmatrix} \mathrm{I}_{2\times 2} \\ \mathbf{r}^\wedge \end{bmatrix} \mathrm{R}(\theta) \\
    \mathbf{r}^\wedge & = \begin{bmatrix} -r_y & r_x \end{bmatrix}
\end{aligned}
$$

where $\mathbf{r} = (r_x, r_y) = -\frac{a}{2}(1, 1)$ is defined in the local object
frame and the rotation matrix $\mathrm{R}(\theta)$ maps the reaction forces in the
contact frame into the object frame and is given by:

$$
\mathrm{R}(\theta) = \begin{bmatrix}
\cos\theta & \sin\theta \\ -\sin\theta & \cos\theta
\end{bmatrix}
$$

where $\theta=30^\circ$. The gravity force vector in the object frame is defined as:

$$
\begin{aligned}
    m\mathbf{g} = \begin{bmatrix}
    \mathrm{R}(\theta) \begin{bmatrix} 0 \\ -mg \end{bmatrix} \\ 0
    \end{bmatrix} = mg\begin{bmatrix}
    -\sin\theta \\ -\cos\theta \\ 0
    \end{bmatrix} = -10\begin{bmatrix}
    \sin\theta \\ \cos\theta \\ 0
    \end{bmatrix}
\end{aligned}
$$

with these, the constraints are defined as:

$$
\begin{aligned}
    \mathrm{Q} & = \mathrm{I}_{5\times 5} \\
    \mathrm{A} & = \begin{bmatrix}
    \cos\theta & \sin\theta & 1 & 0 & 0 \\
    -\sin\theta & \cos\theta & 0 & 1 & 0 \\
    -r_y\cos\theta - r_x\sin\theta & -r_y\sin\theta + r_x\cos\theta & 0 & 0 & 1
    \end{bmatrix} \\
    \mathbf{b} & = 10\begin{bmatrix}
    \sin\theta \\ \cos\theta \\ 0
    \end{bmatrix} \\
    \mathrm{C} & = -\begin{bmatrix} 0 & 1 & 0 & 0& 0 \\ -1 & \mu & 0 &  0 & 0 \\ 1 & \mu & 0 &  0 & 0 \end{bmatrix} \\
    \mathbf{d} & = \mathbf{0}_{3\times 1}
\end{aligned}
$$

which can be passed to solvers such as Gurobi. If done correctly, Gurobi will return:

$$
\begin{aligned}
    \mathbf{x}^* & = \begin{bmatrix}
    f_t = 0.25000 \\
    f_n = 4.93301 \\
    f_x = 2.31699 \\
    f_y = 4.51314 \\
    \tau = 0.73205
    \end{bmatrix} \\
    \text{Obj} & = 25.3349
\end{aligned}
$$

where **Obj** is the value of the objective function at the optimal point. Note that $f_t < \mu f_n$, so the contact force is in the
interior of the friction cone and the contact is sticking.

## Balancing in 3D

When moving from 2D to 3D, we extend both the wrench and gravity vectors.
Specifically for the wrench, $\mathbf{w} \in \mathbb{R}^3 \; \rightarrow \; \mathbf{w} \in \mathbb{R}^6$ where
we add one linear and 2 torsional components.
Similarly, $\mathbf{g} \in \mathbb{R}^3 \; \rightarrow \; \mathbf{g} \in \mathbb{R}^6$ where the
last 3 entries (the moments) will be zero. With these changes, the static equilibrium
constraints are now written in 3D resulting in 6 equality constraints. **The major change that
significantly complicates the transition from 2D to 3D is the frictional force constraint.**

The general friction cone in 3D is described by:

$$
\mathcal{F} = \{ (f_{t,1}, f_{t,2}, f_n) \in \mathbb{R}^3 \; |\; \sqrt{f_{t,1}^2 + f_{t,2}^2} \leq \mu f_n \; , \; f_n \geq 0   \}
$$

where $(f_{t,1}, f_{t,2})$ are the projections of the tangential frictional force along
two orthogonal axes in the contact plane. Let $(f_{t,1}, f_{t,2}) = \mathbf{x}$ and $\mu f_n = t$,
then we can write the general friction cone as:

$$
\mathcal{F} = \{ (\mathbf{x}, t), \; \mathbf{x} \in \mathbb{R}^2, \; t \geq 0 \in \mathbb{R}  \; |\; \lVert \mathbf{x} \rVert_2 \leq t   \}
$$

which is the standard Second Order Cone (SOC) form. Thus, in 3D, the friction
cone is a second order cone. A common technique to simplify the SOC constraint is
to approximate it using an inscribed polyhedral cone. This approximation has been used
extensively for modeling, planning, and controls. However, we will stay with the SOC form
due to the recent advances in solvers that work effectively and scale relatively well.
Using the SOC form, the problem is then a general SOCP (convex quadratic loss and convex
constraints composed of linear equalities, linear inequalities, and convex SOCs). Before
writing down the optimization, we write the friction cone constraint in an equivalent SOC
form that will be useful for optimization:

$$
\mathbf{f}_c \in \mathcal{F} \quad \Longleftrightarrow \quad \lVert \mathrm{A}_f \mathbf{f}_c + \mathbf{b}_f \rVert_2 \leq \mathbf{c}^T_f \mathbf{f}_c + d_f
$$

where $$\mathbf{f}_c = (f_{t,1}, f_{t,2}, f_n)$$, $$\mathrm{A}_f = \text{diag}\{1, 1, 0\}$$, $\mathbf{b}_f = \mathbf{0}$,
$\mathbf{c}^T_f = (0, 0, \mu)$, and $d_f=0$. Thus, we can write:

$$
\begin{aligned}
    \min_{\mathbf{w} \in \mathbb{R}^6, \mathbf{f}_c \in \mathbb{R}^3} \quad & \frac{1}{2} \mathbf{w}^{T} \mathrm{Q}_w \mathbf{w} + \frac{1}{2} \mathbf{f}^T_c \mathrm{Q}_f \mathbf{f}_c &  \\
    \text{s.t.} \quad &  \mathrm{J}_c \mathbf{f}_c + \mathbf{w} + m\mathbf{g}= 0 & \text{Static Equilibrium} \\
    &0 \leq f_n & \text{Contacts can only push} \\
    &\lVert \mathrm{A}_f \mathbf{f}_c + \mathbf{b}_f \rVert_2 \leq \mathbf{c}^T_f \mathbf{f}_c + d_f \quad \quad & \text{Friction Cone Constraint}
\end{aligned}
$$

### A Note on Feasibility

The problem of balancing a rigid object subject to external frictional contacts,
and an arbitrary wrench applied to COM is always feasible. Let's re-visit the
optimization we first wrote down for the 2D case (the argument with no adjustment
holds for the 3D case):

$$
\begin{aligned}
    \min_{\mathbf{w} \in \mathbb{R}^3, \mathbf{f}_c \in \mathbb{R}^2} \quad & \frac{1}{2} \mathbf{w}^{T} \mathrm{Q}_w \mathbf{w} + \frac{1}{2} \mathbf{f}^T_c \mathrm{Q}_f \mathbf{f}_c &  \\
    \text{s.t.} \quad &  \mathrm{J}_c \mathbf{f}_c + \mathbf{w} + m\mathbf{g}= 0 & \text{Static Equilibrium} \\
    &0 \leq f_n & \text{Contacts can only push} \\
    &0 \leq \mu f_n - f_t \quad \quad  & \text{Right Friction Cone} \\
    &0 \leq \mu f_n + f_t \quad \quad  & \text{Left Friction Cone}
\end{aligned}
$$

We can always choose a wrench that cancels gravity, i.e.:

$$
\hat{\mathbf{w}} = \mathbf{w} + m \mathbf{g}
$$

and re-write the static equilibrium equality constraint as:

$$
\mathrm{J}_c \mathbf{f}_c + \hat{\mathbf{w}} = 0
$$

The only way in which the original QP is **not** feasible is either
for the equality constraint to not have a solution or for the inequality
constraints to form an empty set (which results in an empty feasible set).
The latter is not a problem since the inequalities form a non-empty unbounded
convex cone. The former is also not a problem. We first note that
$$\mathrm{A} = \begin{bmatrix} \mathrm{J}_c & \mathrm{I}_{3\times 3} \end{bmatrix}$$ has full row rank and therefore, for any contact force:

$$
\hat{\mathbf{w}} = - \mathrm{J}_c \mathbf{f}_c \quad \rightarrow \quad \mathbf{w} = - \mathrm{J}_c \mathbf{f}_c - m \mathbf{g}
$$

is always computable.
Thus, we can solve for the wrench and re-write the optimization program
strictly as a function of the contact force which leads to a convex quadratic loss subject
to a non-empty set of inequalities which is always feasible. To illustrate, the
optimization becomes:

$$
\begin{aligned}
    \min_{\mathbf{f}_c \in \mathbb{R}^2} \quad & \frac{1}{2} (\mathrm{J}_c \mathbf{f}_c + m\mathbf{g})^T \mathrm{Q}_w (\mathrm{J}_c \mathbf{f}_c + m\mathbf{g}) + \frac{1}{2} \mathbf{f}^T_c \mathrm{Q}_f \mathbf{f}_c &  \\
    \text{s.t.} \quad &  \begin{bmatrix} 0 & 1 \\ -1 & \mu \\ 1 & \mu \end{bmatrix} \mathbf{f}_c \geq \mathbf{0} & \text{3 Linear Inequalities}
\end{aligned}
$$

where all we did was to solve for $\mathbf{w}$ as a function of $\mathbf{f}_c$, and
replace it into the optimization. By solving this slightly lower dimensional
optimization, we compute $\mathbf{f}_c$ and from that $\mathbf{w}$. This result should not
be surprising. In theory, we could simply apply sufficient wrench to almost lift
the object off the contact, negating entirely the frictional force but maintaining "balancing".
This trivial solution is evidence enough that at least the problem is feasible. However, it
turns out that this is not the smallest wrench solution, as demonstrated by the example we solved.
Simply put, it is inefficient to cancel both gravity and friction. Rather, choosing a wrench that exploits both to balance will lead to lower effort.

Finally, what if the wrench is supplied by a finger that makes contact with the object? In this case, we replace $\mathbf{w}$ with
$$\mathrm{J}_{c,f} \mathbf{f}_{c,f}$$, where $$\mathrm{J}_{c,f}$$ and $$\mathbf{f}_{c,f}$$ are the contact Jacobian and the contact force of the finger, and we
add the friction cone constraints of the finger to the program. This changes our conclusion: the finger can only apply wrenches that
are inside of its own wrench cone, so the problem is no longer always feasible. Whether we can balance the object now depends on where
we place the finger and how much friction it has.

## Pivoting

The task of pivoting here means to maintain the sticking contact constraint
between the object and environment while tracking a desired orientation trajectory
$\theta_t$. This problem may be formulated as a quasi-static, quasi-dynamic, or fully
dynamic task. Practically speaking, the quasi-dynamic formulation is the most prevalent.
This is because rarely is an object pivoted quickly enough for significant Coriolis or
Centrifugal terms to have an effect in the dynamics. The advantage of the quasi-dynamic
formulation is that we can ignore these complex nonlinear terms in the equations of motion.

### Rigid-body Quasi-Dynamic Equations of Motion

The general rigid-body equations of motion can be written as:

$$
\mathrm{M}(\mathbf{q}) \ddot{\mathbf{q}} + \mathrm{C}(\mathbf{q}, \dot{\mathbf{q}}) \dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) = \boldsymbol{\tau} + \sum \mathrm{J}_c(\mathbf{q}) \mathbf{f}_c
$$

where $\mathbf{q}$ is the configuration of the object, $\mathrm{M}(\mathbf{q})$ is the
configuration dependent inertia matrix, $\mathrm{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}}$ are
the Centrifugal and Coriolis acceleration terms, $\mathbf{g}(\mathbf{q})$ is the gravitational
term, $\boldsymbol{\tau}$ are the generalized forces/torques, and $\sum \mathrm{J}_c(\mathbf{q}) \mathbf{f}_c$
represent the contribution from externally applied forces. For our block, $\boldsymbol{\tau} = \mathbf{w}$ and
$\mathbf{g}(\mathbf{q}) = -m\mathbf{g}$, since it is on the left-hand side of the equation here. These expressions can
be discretized in time, for instance in the case of the explicit/forward Euler
approximation we may write:

$$
\begin{aligned}
    \frac{1}{h} \mathrm{M}(\mathbf{q}_t) (\dot{\mathbf{q}}_{t+1} - \dot{\mathbf{q}}_{t}) + \mathrm{C}(\mathbf{q}_t, \dot{\mathbf{q}}_t) \dot{\mathbf{q}}_t + \mathbf{g}(\mathbf{q}_t) & = \boldsymbol{\tau}_t + \sum \mathrm{J}_c(\mathbf{q}_t) \mathbf{f}_{c,t} \\
    \mathbf{q}_{t+1} & = \mathbf{q}_{t} + h \dot{\mathbf{q}}_{t}
\end{aligned}
$$

where given the tuple $$(\mathbf{q}_t, \dot{\mathbf{q}}_t, \boldsymbol{\tau}_t, \mathbf{f}_{c,t})$$,
we can solve these equations for $$(\mathbf{q}_{t+1}, \dot{\mathbf{q}}_{t+1})$$. The explicit
Euler approximation results in a linear system of equations that can be solved very
efficiently. We highlight that while this formulation is computationally efficient, the
explicit Euler approximation suffers from numerical issues when integrating forward in time.

The quasi-dynamic assumption allows for short periods of dynamic motions but makes two
important assumptions about this motion: First, accelerations do not integrate into
significant velocities, and second, the object velocity from the previous time step is 0.
The consequence of the first assumption is that the Coriolis and Centrifugal accelerations
are approximately zero. This is due to the presence of $2^{nd}$ order terms in $\dot{\mathbf{q}}$.
Note that this is fundamental to the continuous time derivation and is inherited by
the discrete dynamics, independent of the discretization scheme used. Thus, these terms are
set to zero. The consequence of the second assumption is that $\dot{\mathbf{q}}_t \approx 0$.
The equations of motion are then:

$$
\frac{1}{h} \mathrm{M}(\mathbf{q}_t) \dot{\mathbf{q}}_{t+1} + \mathbf{g}(\mathbf{q}_t) = \boldsymbol{\tau}_t + \sum \mathrm{J}_c(\mathbf{q}_t) \mathbf{f}_{c,t}
$$

and we highlight that since $$\dot{\mathbf{q}}_{t+1} = \frac{1}{h}(\mathbf{q}_{t+1} - \mathbf{q}_t)$$, we only need this
one expression to forward predict motion. Note that we've used the updated velocity $$\dot{\mathbf{q}}_{t+1}$$ here (a.k.a. semi-implicit Euler), since
using $\dot{\mathbf{q}}_t \approx 0$ would mean that the object never moves:

$$
\mathbf{q}_{t+1} = \mathbf{q}_t + h^2 \mathrm{M}^{-1}(\mathbf{q}_t)( \boldsymbol{\tau}_t + \sum \mathrm{J}_c(\mathbf{q}_t) \mathbf{f}_{c,t} -\mathbf{g}(\mathbf{q}_t))
$$

Effectively, we have reduced the number of variables needed by half. The physical
insight/intuition behind this formulation is that in general acceleration and velocity
point in different directions. However, in the particular case of quasi-dynamic motion,
these two vectors exist only instantaneously and are parallel.

### Quasi-Dynamic Pivoting

Returning to our original balancing optimization program, we replace the
static equilibrium equation with the quasi-dynamic constraint and add a term to
the cost that captures the penalty for deviation from the desired trajectory:

$$
\begin{aligned}
    \min_{\mathbf{w}_t \in \mathbb{R}^3, \mathbf{f}_{c,t} \in \mathbb{R}^2} \quad & \sum_{t=0}^{N-1} \; \frac{1}{2} \mathbf{w}_t^{T} \mathrm{Q}_w \mathbf{w}_t + \frac{1}{2} \mathbf{f}^T_{c,t} \mathrm{Q}_f \mathbf{f}_{c,t} + \frac{1}{2} (\mathbf{q}_{t+1}^d - \mathbf{q}_{t+1})^T (\mathbf{q}_{t+1}^d - \mathbf{q}_{t+1}) &  \\
    \text{s.t.} \quad &  h^2 \mathrm{M}^{-1}(\mathrm{J}_c(\mathbf{q}_t) \mathbf{f}_{c,t} + \mathbf{w}_t + m\mathbf{g}) + \mathbf{q}_{t} = \mathbf{q}_{t+1} & \text{Quasi-dynamic Motion} \\
    & \mathrm{J}_c^T(\mathbf{q}_t) (\mathbf{q}_{t+1} - \mathbf{q}_t) = \mathbf{0} & \text{Sticking Contact} \\
    & \mathbf{f}_{c,t} \in \mathcal{F} & \text{Contacts can only push, Friction Cone} \\
    & \mathbf{q}_{\text{given}} = \mathbf{q}_0 \quad \quad  & \text{Initial Pose}
\end{aligned}
$$

where $\mathcal{F}$ is the same set of 3 inequalities on $f_n$ and $f_t$ from the balancing program, and we write everything in the world frame so
that $\mathrm{M}$ and $m\mathbf{g}$ are constant. The sticking constraint states that the velocity of the contact point is zero -- recall that the
transpose of the contact Jacobian maps the object velocity to the contact point velocity.

Note that this optimization program is strictly tracking some desired trajectory along
time $\mathbf{q}_t^d$. For pivoting, we would choose $\mathbf{q}_t^d$ to be an arc about the
contact point.

For the remainder of these notes, we will not continue to discuss pivoting since
the procedure to go from balancing to pivoting is the addition of a term in the cost
function, changing the static equilibrium constraint to quasi-dynamic motion, and adding the sticking constraint.

To execute these plans, the robot needs to regulate both its motion and the forces it applies through contact. We discuss how to do this in [Impedance Control](impedance.md).
