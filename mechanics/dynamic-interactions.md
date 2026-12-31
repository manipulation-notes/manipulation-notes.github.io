---
layout: default
title: Dynamic Frictional Interactions
math: true
---

# Dynamic Frictional Interactions

To start our dynamic study of contact mechanics we ask: "Given a planar rigid-body in contact with one or more
immobile objects; given initial conditions consistent with the contact conditions; and a given force and torque
applied to the object; what are the possible set of motions the object can undertake?" Examples of this scenario
are depicted in Fig. 1 for a point mass and an extended body. Our derivation follows
[Erdmann (1994)](../references.md#erdmann1994).

<figure>
<p align="center">
  <img src="figures/chapter-1-dynamic-1.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Point mass and extended body frictional interactions, now studied under the dynamics assumption.
</figcaption>
</figure>

We will study the dynamic single rigid-body contact mechanics question in two cases: 1) the point mass, and 2) the
extended body. The point mass is infinitesimally small so we do not have to worry about its geometric properties.
This simplification allows us to focus on the frictional interaction agnostic to the geometry of the object. The
extended body case introduces the complexity of geometry into the problem. In contrast to our analyses in the
previous sections, we will now consider interactions with significant enough accelerations such that we
have to explicitly account for them.

An important note to make is that the geometry of the friction cone and how we model friction, i.e. Coulomb friction,
remains the same. These are not affected by the dynamic nature of the problem.

## Point Mass Contact Mechanics

### Equations of Motion

The equations of motion we describe here give us a way of computing the acceleration of the object subject to the
external forces applied to it and the frictional reaction forces from contact. By solving for acceleration at every
point in time and integrating the information, we can compute the time evolution (a.k.a. trajectories) of the
velocity and position of the object.

We recall that our object moves in the plane and that we need 3 numbers to describe its configuration (2 for position
and 1 for orientation), 3 more for velocity, and 3 more for acceleration. These 9 numbers are not independent, by
integration we can compute velocity and configurations from the accelerations of the object. Consider the point object
depicted in Fig. 2. Since the object is a point, we can only apply linear external and reaction forces, there is no way
to apply a torque to an object that has no physical extension (i.e. lever arm), and we can drop the orientation. We use
the following notation:

- External force: $\mathbf{f}_e = (f_x, f_y)$,
- Reaction force: $\mathbf{f}_r = (f_t, f_n)$ (this is the contact force $\mathbf{f}_c$ from the previous sections),
- Object acceleration: $\mathbf{a} = (a_x, a_y)$,
- Object velocity: $\mathbf{v} = (v_x, v_y)$,
- Mass: $m$

<figure>
<p align="center">
  <img src="figures/chapter-1-dynamic-point.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Point mass with the forces illustrated.
</figcaption>
</figure>

We'll assume the object starts at rest and write down Newton's equations of motion:

$$
\begin{aligned}
    f_x + f_t & = m a_x \\
    f_y + f_n - mg & = m a_y \\
    \lvert f_t \rvert & \leq \mu f_n
\end{aligned}
$$

Now let's do some analysis: We know that the surface does not move and the set of permissible normal accelerations is
$a_y \geq 0$. If the applied force does not lift the object ($f_y \leq mg$) then $a_y = 0$ and we know that
$f_n = mg - f_y$, i.e. the reaction force cancels the net force into the plane and contact is maintained. If we apply
$f_y > mg$ then the object and surface separate, i.e. $f_n = f_t = 0$. Let's focus on the case where contact is maintained.

Since $a_y = 0$ we note that $f_n = mg - f_y$. From Coulomb's friction constraint, we have one of two scenarios. First, if:

$$
\lvert f_x \rvert \leq \mu f_n = \mu (mg - f_y)
$$

implies sticking contact. In this scenario, $a_x = 0$ and the mass does not move (effectively rigidly attached to the
surface). The second scenario is when

$$
\lvert f_x \rvert > \mu f_n = \mu (mg - f_y)
$$

then the mass moves and:

$$
f_x + f_t = f_x - \mu \, \text{sign}(f_x) f_n = m a_x
$$

the reaction force resists the external force and tendency of motion (expressed here using the sign function) and takes
on its maximum value on the boundary of the friction cone. The tangential reaction force saturates on the boundary of
the friction cone and cannot exceed this value.

In our treatment so far, we have assumed that the initial velocity of the mass is zero. This meant that we had to
calculate whether the tangential force is sufficient to overcome friction and induce motion. If $v_x \neq 0$, then the
frictional force $f_t$ always lies on the boundary of the friction cone and is equal to $\mu f_n$ with sign opposing
that of $v_x$. In summary:

$$
f_t = \begin{cases}
    -f_x & \text{if } v_x = 0 \text{ and } \lvert f_x \rvert \leq \mu f_n \\
    -\mu \, \text{sign}(f_x) f_n & \text{if } v_x = 0 \text{ and } \lvert f_x \rvert > \mu f_n \\
    -\mu \, \text{sign}(v_x) f_n & \text{if } v_x \neq 0
\end{cases}
\quad \quad \text{where} \quad f_n = mg - f_y
$$

### Contact Modes for the Point Mass

So far, we have encountered 3 different contact "modes": 1) no contact, 2) in contact and sticking (abbreviated as
_sticking_), and 3) in contact and sliding (abbreviated as _sliding_). We define contact modes (loosely) as regimes of
continuous dynamics separated by boundaries of contact. Here, boundaries of contact refer to two bodies geometrically
intersecting or not (contact or no contact) and whether the friction force is on the boundary of the friction cone or
in the interior (sliding vs. sticking). These boundaries are described in the joint domain of forces and
configurations. Contact modes are a convenient language to describe the hybrid dynamics induced by contact and we will
use them frequently in the rest of the course.

Here is a summary for the point mass, where $v_n$ and $v_t$ denote the velocity along the contact normal and the tangent:

| Mode | Motion | Contact force |
|---|---|---|
| No contact | $v_n > 0$ | $f_n = 0$ and $f_t = 0$ |
| Sticking | $v_n = 0$ and $v_t = 0$ | Inside or on the boundary of the friction cone |
| Sliding | $v_n = 0$ and $v_t \neq 0$ | On the boundary of the friction cone, opposing $v_t$ |

In the language of hybrid systems, the conditions that take us from one mode to another are called _guards_. Within each mode the dynamics are smooth and well-behaved. Everything that is difficult about contact happens at the guards.

## Extended-Body Contact Mechanics

The hypothetical point mass case we studied is instructional in understanding the basics of the friction cone. In
practice bodies have physical extents and we need to handle the complexities introduced by geometry -- for example,
consider the body depicted in Fig. 3. Our assumptions are the same as those of the point mass case.

<figure>
<p align="center">
  <img src="figures/chapter-1-dynamic-ext.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> Extended body with the external forces illustrated.
</figcaption>
</figure>

### Equations of Motion

Now that we know how to project reaction forces to the COM of the object, let's write down the equations of motion to
predict the accelerations of the object:

$$
\mathbf{f}_e + \mathrm{J}_c \mathbf{f}_c = \mathrm{M} \mathbf{a}
$$

where $$\mathrm{M} = \text{diag}\{m, m, I\}$$ denotes the inertia matrix of the object, $\mathbf{a} = (a_x, a_y, \alpha)$
where $\alpha$ is the angular acceleration of the object, and $\mathbf{f}_e = (f_x, f_y, \tau)$ collects the external
forces and torque at the COM (including gravity). Since the reaction force is due to contact with Coulomb friction, we
may also write down the following constraints:

$$
\begin{aligned}
    f_n & \geq 0 \\
    \lvert f_t \rvert & \leq \mu f_n
\end{aligned}
$$

where the first constraint (a type of uni-lateral constraint) ensures that the reaction force pushes to prevent
penetration and the second constraint ensures the friction cone. Can we solve for the accelerations of the object?
There are 5 unknowns in the equations of motion ($\mathbf{a}$ and $\mathbf{f}_c$) but only 3 equations. The constraints
also do not help here because without knowing the motion, we cannot predict the contact mode (sticking vs sliding vs
separation). There are several ways of approaching this seemingly chicken and egg-like problem, where our objective is
to resolve contact for a consistent set of post-contact states and reaction forces. We focus on one particular
framework, the complementarity formulation for contact.

### Linear Complementarity Formulation for Contact

In this formulation for contact resolution, the constraints and dynamics are re-written as a linear complementarity
problem (LCP), i.e. a problem of the form:

$$
\begin{aligned}
    \min_{\mathbf{z}} \quad & \mathbf{z}^T (\mathrm{V}\mathbf{z} + \mathbf{p}) \\
    \text{s.t.} \quad & \mathrm{V}\mathbf{z} + \mathbf{p} \geq 0, \\
    & \mathbf{z} \geq 0
\end{aligned}
$$

Let's take a moment to analyze this optimization program. We know that the minimum value of the cost function is zero
and achieved if, for every row, either $\mathrm{V}\mathbf{z} + \mathbf{p}$ or $\mathbf{z}$ takes on the value of zero.
We can write this as:

$$
\mathrm{V}\mathbf{z} + \mathbf{p} \geq 0 \quad \perp \quad \mathbf{z} \geq 0
$$

where $\mathbf{z}, \mathbf{p} \in \mathbb{R}^n$ and $\mathrm{V} \in \mathbb{R}^{n \times n}$. We are given $\mathrm{V}$ and $\mathbf{p}$, and we are looking for $\mathbf{z}$. The $\perp$ notation is interpreted element-wise and implies that at least one of the expressions on either side
takes on the value zero. We refer to this notation as the **canonical LCP** and refer back to it later in the notes.

Why element-wise? The dot product of two vectors can usually be zero without any of their elements being zero, since positive and negative terms cancel. Here, both of the vectors are non-negative so there is nothing to cancel. The only way for the sum to be zero is for every single term to be zero. Fig. 4a shows what this looks like for one of the elements. The solution
has to lie on the L-shaped line: anywhere along one of the two axes, but never in between. Compare this to the constraints that we've seen in [linear and quadratic programs](optimization.md), where we were allowed to be anywhere inside of the feasible set. With $n$ elements there are $2^n$ ways of choosing one side of the L for each. **Each contact mode is one of these choices.**

<figure>
<p align="center">
  <img src="figures/dynamic-distance.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> (a) Complementarity. At least one of the two sides has to be zero. (b) The distance of a polygon to flat ground is the height of its lowest corner. We assume contact when it is below the threshold $\epsilon_\psi$.
</figcaption>
</figure>

The objective function of the LCP is a quadratic cost term, subject to inequality constraints that ensure it is at
least equal to zero. In fact, LCPs are closely related to quadratic programs. If we take a convex quadratic program of the form:

$$
\begin{aligned}
    \min_{\mathbf{x}} \quad & \frac{1}{2}\mathbf{x}^T \mathrm{Q} \mathbf{x} + \mathbf{c}^T \mathbf{x} \\
    \text{s.t.} \quad & \mathrm{A}\mathbf{x} \geq \mathbf{b}, \\
    & \mathbf{x} \geq 0
\end{aligned}
$$

then its optimality conditions (a.k.a. KKT conditions) are an LCP where:

$$
\mathrm{V} = \begin{bmatrix} \mathrm{Q} & -\mathrm{A}^T \\ \mathrm{A} & 0 \end{bmatrix}, \quad \quad
\mathbf{p} = \begin{bmatrix} \mathbf{c} \\ -\mathbf{b} \end{bmatrix}
$$

and $\mathbf{z}$ stacks $\mathbf{x}$ and the Lagrange multipliers of $\mathrm{A}\mathbf{x} \geq \mathbf{b}$.

We can go in the other direction too. The LCP is itself a quadratic program with cost $\frac{1}{2} \mathbf{z}^T (\mathrm{V} + \mathrm{V}^T) \mathbf{z} + \mathbf{p}^T \mathbf{z}$. So, why don't we hand it to a QP solver and call it a day? The catch is that for contact with friction $\mathrm{V} + \mathrm{V}^T$ typically has negative eigenvalues, which means that the cost is not a bowl
and that the problem is [not convex](optimization.md#is-every-problem-this-nice). Keep this in mind for [Smooth Contact Models](smooth-contact.md), where we'll change the contact model a little bit to make it convex.

In the remainder of this section, we follow the derivations of [Stewart and Trinkle (1996)](../references.md#stewart1996)
and [Stewart (2000)](../references.md#stewart2000) to show how we arrive at this formulation. I recommend the
mathematically inclined to read through these papers for details that we may skip over in our development.

#### Step 1: Discretize our dynamics

You will recall from your dynamics courses that the dynamics of rigid-body motion are governed by the general expression:

$$
\begin{aligned}
    \mathrm{M}(\mathbf{q})\dot{\mathbf{v}} + \mathbf{c}(\mathbf{q}, \mathbf{v}) + \mathbf{g}(\mathbf{q}) & = \mathbf{f}_e \\
    \mathbf{v} & = \dot{\mathbf{q}}
\end{aligned}
$$

The first term is the inertia-acceleration product, the second is the centrifugal and Coriolis accelerations, the third
is forces due to conservative forces (gravity, springs, etc.), and the right hand side is the external forces applied to
the rigid-bodies (now without gravity, since it is part of $\mathbf{g}$).

A first-order discrete-time approximation of these dynamics is derived by assuming:

$$
\dot{\mathbf{x}}_t \approx \frac{\mathbf{x}_{t+1} - \mathbf{x}_t}{\Delta t}
$$

where $\mathbf{x}$ is any continuous variable (e.g. velocity). Using this approximation we may write the equations of
motion at time $t$ as:

$$
\begin{aligned}
    \mathrm{M}(\mathbf{q}_t)\frac{\mathbf{v}_{t+1} - \mathbf{v}_t}{\Delta t} + \mathbf{c}(\mathbf{q}_t, \mathbf{v}_t) + \mathbf{g}(\mathbf{q}_t) & = \mathbf{f}_{e,t} \\
    \mathbf{v}_{t+1} & = \frac{\mathbf{q}_{t+1} - \mathbf{q}_t}{\Delta t}
\end{aligned}
$$

with a little rearranging of terms we have:

$$
\begin{aligned}
    \mathbf{v}_{t+1} & = \mathbf{v}_t + \Delta t \, \mathrm{M}^{-1}(\mathbf{q}_t)(\mathbf{k}(\mathbf{q}_t, \mathbf{v}_t) + \mathbf{f}_{e,t}) \\
    \mathbf{q}_{t+1} & = \mathbf{q}_t + \Delta t \, \mathbf{v}_{t+1}
\end{aligned}
$$

where we have collected $-\mathbf{c}$ and $-\mathbf{g}$ in $\mathbf{k}$ for convenience. Note that we update the
configuration using the new velocity $$\mathbf{v}_{t+1}$$ (a.k.a. semi-implicit Euler). The contact constraints we are
about to write down act on $$\mathbf{v}_{t+1}$$, so using the old velocity would let the objects penetrate for one more
time-step before the constraints take effect.

#### Step 2: Contact reaction forces and constraints

Our next step is to introduce the reaction forces due to contact and their relevant constraints. Referring back to
Fig. 3 and the contact Jacobian we covered in [Preliminaries](preliminaries.md), we may write the equations of motion as:

$$
\begin{aligned}
    \mathbf{v}_{t+1} & = \mathbf{v}_t + \Delta t \, \mathrm{M}^{-1}(\mathbf{q}_t)(\mathbf{k}(\mathbf{q}_t, \mathbf{v}_t) + \mathbf{f}_{e,t} + \mathrm{J}_c(\mathbf{q}_t)\mathbf{f}_{c,t}) \\
    \mathbf{q}_{t+1} & = \mathbf{q}_t + \Delta t \, \mathbf{v}_{t+1}
\end{aligned}
$$

Note that the contact Jacobian is a function of the current configuration, since here we express everything in the world frame. It will be convenient to split it into its
tangential and normal columns:

$$
\mathrm{J}_c \mathbf{f}_c = \begin{bmatrix} \mathrm{J}_t & \mathrm{J}_n \end{bmatrix} \begin{bmatrix} f_t \\ f_n \end{bmatrix} = \mathrm{J}_t f_t + \mathrm{J}_n f_n
$$

Recall from [Preliminaries](preliminaries.md) that the transpose of the contact Jacobian maps the velocity of the object to the velocity of the contact point.
This means that $\mathrm{J}_n^T \mathbf{v}$ and $\mathrm{J}_t^T \mathbf{v}$ are the velocities of the contact point
along the contact normal and the tangent, respectively. Next, we will write down the constraints due to contact.

**Frictional reaction force and distance:** Recall the distance function $\psi(\mathbf{q}_t)$ from
[Preliminaries](preliminaries.md). This function measures the distance between the closest points on two bodies and must
be non-negative. When $\psi(\mathbf{q}_t) = 0$, the bodies are in contact and only in contact does a normal force $f_n$
exist between the bodies. We write this constraint as:

$$
\psi(\mathbf{q}_t) \geq 0 \quad \perp \quad f_n \geq 0
$$

where the perpendicularity notation is used to signify that when one variable takes on a non-zero value, then the other
must be zero. The physical intuition here is that the normal reaction force is zero when distance is greater than zero
and vice versa.

**Non-penetration:** The first constraint does not specify the magnitude of the reaction force, it just implies that the
reaction force can be greater than zero during contact. We know that the objects must not penetrate at the next time-step.
One way to enforce this constraint is to require that:

$$
f_n \geq 0 \quad \perp \quad \mathrm{J}_n^T \mathbf{v}_{t+1} \geq 0
$$

Physically, this constraint means that when the normal reaction force is non-zero, then the velocity of the contact
point along the contact normal at the next time-step must be zero. Intuitively, we want the normal velocity of the
contact point to be zero so that contact is maintained without the objects penetrating. This type of interaction where
the objects do not separate post contact is referred to as _plastic_.

If the objects have an elastic interaction (i.e. they bounce), we may re-write the constraint as:

$$
f_n \geq 0 \quad \perp \quad \mathrm{J}_n^T (\mathbf{v}_{t+1} + \epsilon \mathbf{v}_t) \geq 0
$$

where $0 \leq \epsilon \leq 1$ is called the coefficient of restitution and loosely defines how bouncy the interaction
is. The intuition here is that the contact point normal velocity is flipped in direction and scaled by $\epsilon$,
implying separation of the bodies.
When $f_n > 0$ the right hand side is zero, and rearranging it gives:

$$
\mathrm{J}_n^T \mathbf{v}_{t+1} = - \epsilon \, \mathrm{J}_n^T \mathbf{v}_t
$$

For $\epsilon = 1$ the object leaves the ground as fast as it arrived, and for $\epsilon = 0$ we get the plastic contact from before.

**Relative motion constraint:** With the above two constraints, we can resolve for the normal contact force; however, we
have not said anything about the tangential frictional reaction force or its direction yet. The variables of an LCP
cannot be negative but friction can point in either direction, so we split it in two. Denoting the 2 tangential
directions as $\mathbf{t}_1 = \mathbf{t}$ and $\mathbf{t}_2 = -\mathbf{t}$ and the corresponding tangent force magnitudes
$$f_{t,1}$$ and $$f_{t,2}$$ (such that $$f_t = f_{t,1} - f_{t,2}$$), we can write:

$$
\begin{aligned}
    f_{t,1} \geq 0 & \quad \perp \quad \lambda + \mathrm{J}_t^T \mathbf{v}_{t+1} \geq 0 \\
    f_{t,2} \geq 0 & \quad \perp \quad \lambda - \mathrm{J}_t^T \mathbf{v}_{t+1} \geq 0
\end{aligned}
$$

which can conveniently be written as:

$$
\mathbf{f}_t \geq 0 \quad \perp \quad \lambda \mathbf{e} + \mathrm{D}^T \mathbf{v}_{t+1} \geq 0
$$

where $\mathbf{e} = \begin{bmatrix} 1 & 1 \end{bmatrix}^T$ and we have collected the tangent directions and the tangent
force magnitudes in $\mathrm{D} = \begin{bmatrix} \mathrm{J}_t & -\mathrm{J}_t \end{bmatrix}$ and
$$\mathbf{f}_t = (f_{t,1}, f_{t,2})$$ respectively. $\lambda$ is a scalar variable that captures the relative tangential
speed of the contact point. If $\lambda = 0$ then the relative tangential velocity is zero. The physical intuition behind
$\lambda$ will become more clear in the following constraint.

The intuition behind this constraint is that the tangential force along the direction of relative motion must be zero,
i.e. friction can only oppose the motion. For example, if the contact point slides along $\mathbf{t}_1$ then
$$\mathrm{J}_t^T \mathbf{v}_{t+1} > 0$$, the right hand side of the first row is positive, and so $$f_{t,1} = 0$$.

**Friction cone constraint:** We now encode Coulomb friction using the constraint:

$$
\lambda \geq 0 \quad \perp \quad \mu f_n - \mathbf{e}^T \mathbf{f}_t \geq 0
$$

The intuition behind this constraint is that if there is relative motion between the objects ($\lambda > 0$) then the
friction force must lie on the boundary of the friction cone, else the friction force can be anywhere in the friction cone.

The last two constraints have a nice interpretation. They are the optimality conditions of:

$$
\begin{aligned}
    \min_{\mathbf{f}_t} \quad & \mathbf{f}_t^T \mathrm{D}^T \mathbf{v}_{t+1} \\
    \text{s.t.} \quad & \mathbf{e}^T \mathbf{f}_t \leq \mu f_n, \\
    & \mathbf{f}_t \geq 0
\end{aligned}
$$

where the cost is the power of the friction force and $\lambda$ is the Lagrange multiplier of the friction cone constraint. In words, out of
all of the forces in the friction cone, friction takes on the value that dissipates the most energy. This is the principle of maximal
dissipation we mentioned in [Preliminaries](preliminaries.md).

In 3D, the only change is that $\mathrm{D}$ and $\mathbf{f}_t$ have more entries, one for each direction we use to
linearize the friction cone (see [Grasp Analysis](grasp-analysis.md)).

#### Step 3: Consolidate the equations of motion and constraints

With the equations of motion and constraints in hand, our task is to assemble them into the LCP formulation we outlined
earlier in this section. To this end, we write:

$$
\begin{aligned}
    & \mathbf{v}_{t+1} = \mathbf{v}_t + \Delta t \, \mathrm{M}^{-1}(\mathbf{q}_t)(\mathbf{k}(\mathbf{q}_t, \mathbf{v}_t) + \mathbf{f}_{e,t} + \mathrm{J}_n f_n + \mathrm{D} \mathbf{f}_t) \\
    & \mathbf{q}_{t+1} = \mathbf{q}_t + \Delta t \, \mathbf{v}_{t+1} \\
    & \psi(\mathbf{q}_t) \geq 0 \quad \perp \quad f_n \geq 0 \\
    & f_n \geq 0 \quad \perp \quad \mathrm{J}_n^T (\mathbf{v}_{t+1} + \epsilon \mathbf{v}_t) \geq 0 \\
    & \mathbf{f}_t \geq 0 \quad \perp \quad \lambda \mathbf{e} + \mathrm{D}^T \mathbf{v}_{t+1} \geq 0 \\
    & \lambda \geq 0 \quad \perp \quad \mu f_n - \mathbf{e}^T \mathbf{f}_t \geq 0
\end{aligned}
$$

where now $\mathrm{J}_c \mathbf{f}_c = \mathrm{J}_n f_n + \mathrm{D} \mathbf{f}_t$. In the order that they are written, the four constraints answer four questions: 1) are we in contact? 2) how hard does the ground need to push so that we don't penetrate? 3) in which direction does friction point? and 4) how large is friction? The unknowns are $$\mathbf{v}_{t+1}$$, $$\mathbf{q}_{t+1}$$, and the contact forces. Everything else is known at time $t$. The constraints are hinting at the
LCP formulation we are aiming towards; however, the equations of motion are not in the appropriate form. Before
continuing our derivation, we will make a note about the first complementarity constraint (distance and normal force):

**Contact detection and the distance function:** In practice, we compute the distance function at every time-step and when
its value is above a threshold $\epsilon_\psi$, we set $f_n = 0$ and continue to integrate the equations of motion. Only
when the distance function is sufficiently close to zero (or negative) do we assume contact has occurred and
$f_n \geq 0$. We do this because of the time-stepping: the distance function jumps from one time-step to the next, which
means that the objects will almost never be exactly in contact. They will either be slightly apart or slightly
penetrating. Put differently, the set of configurations with $\psi = 0$ has zero measure, and waiting to land exactly on it is like waiting for a clock to show precisely noon while only looking at it every few seconds. The threshold should be related to the size of the time-step. An object that approaches with a velocity $v_n$ covers a distance of $\lvert v_n \rvert \Delta t$
in one step, so this is a natural choice.

With the note above in mind, we replace $$\mathbf{v}_{t+1}$$ from the equations of motion into the constraints and write:

$$
\underbrace{\begin{bmatrix}
    \Delta t \, \mathrm{J}_n^T \mathrm{M}^{-1} \mathrm{J}_n & \Delta t \, \mathrm{J}_n^T \mathrm{M}^{-1} \mathrm{D} & 0 \\
    \Delta t \, \mathrm{D}^T \mathrm{M}^{-1} \mathrm{J}_n & \Delta t \, \mathrm{D}^T \mathrm{M}^{-1} \mathrm{D} & \mathbf{e} \\
    \mu & -\mathbf{e}^T & 0
\end{bmatrix}}_{\mathrm{V}}
\underbrace{\begin{bmatrix} f_n \\ \mathbf{f}_t \\ \lambda \end{bmatrix}}_{\mathbf{z}} +
\underbrace{\begin{bmatrix} \mathrm{J}_n^T \mathbf{b}_n \\ \mathrm{D}^T \mathbf{b}_t \\ 0 \end{bmatrix}}_{\mathbf{p}} \geq 0
\quad \perp \quad \begin{bmatrix} f_n \\ \mathbf{f}_t \\ \lambda \end{bmatrix} \geq 0
$$

$$
\begin{aligned}
    \mathbf{b}_n & = (1 + \epsilon)\mathbf{v}_t + \Delta t \, \mathrm{M}^{-1}(\mathbf{k} + \mathbf{f}_e) \\
    \mathbf{b}_t & = \mathbf{v}_t + \Delta t \, \mathrm{M}^{-1}(\mathbf{k} + \mathbf{f}_e)
\end{aligned}
$$

where the equations of motion and contact constraints are written in the **canonical LCP** form we outlined at the
beginning of this subsection. This LCP can be solved with a pivoting method called Lemke's algorithm. We note that the
solution is not always unique, i.e. there can be more than one motion that is consistent with rigid-body contact and Coulomb friction.
In [Smooth Contact Models](smooth-contact.md), we will discuss how many simulators relax this formulation to get around this.

Once we have $\mathbf{z}$, we place the forces back into the equations of motion to get $$\mathbf{v}_{t+1}$$, and then $$\mathbf{q}_{t+1}$$. Take a moment to appreciate what just happened. The LCP gave us the motion of the object, the contact forces, and the contact mode all at once, and they are all consistent with each other. The value of $\lambda$ tells us which mode we are in: if it is zero then
the contact is sticking, and otherwise it is sliding.

You may be wondering what happens during an impact, where the velocity changes instantaneously. In this case, the smaller
we make $\Delta t$, the larger the force $f_n$ becomes. However, the product $\Delta t f_n$ (a.k.a. the impulse) stays
finite, and it is the impulse that determines $$\mathbf{v}_{t+1}$$. This is why we solve for velocities rather than
accelerations, and why the same LCP handles impacts, sliding, and resting contact. In fact,
[Stewart and Trinkle (1996)](../references.md#stewart1996) write the LCP directly in terms of the impulses.

#### Example: a point mass sliding to a stop

Let's work through an example by hand. Consider a point mass with $m = 1$ and $\mu = 0.5$ sliding on the ground with
velocity $\mathbf{v}_t = (0.8, 0)$. We'll assume there are no external forces, $g = 10 \; m/s^2$, $\epsilon = 0$, and
$\Delta t = 0.1 \; s$. For a point mass $\mathrm{J}_n = (0, 1)^T$, $\mathrm{J}_t = (1, 0)^T$, and
$\mathbf{k} = (0, -mg)$, so the LCP is:

$$
\begin{bmatrix} 0.1 & 0 & 0 & 0 \\ 0 & 0.1 & -0.1 & 1 \\ 0 & -0.1 & 0.1 & 1 \\ 0.5 & -1 & -1 & 0 \end{bmatrix}
\begin{bmatrix} f_n \\ f_{t,1} \\ f_{t,2} \\ \lambda \end{bmatrix} + \begin{bmatrix} -1 \\ 0.8 \\ -0.8 \\ 0 \end{bmatrix} \geq 0
\quad \perp \quad \begin{bmatrix} f_n \\ f_{t,1} \\ f_{t,2} \\ \lambda \end{bmatrix} \geq 0
$$

and the solution is $$(f_n, f_{t,1}, f_{t,2}, \lambda) = (10, 0, 5, 0.3)$$. The normal force cancels gravity, friction is on
the boundary of the friction cone ($$f_{t,2} = \mu f_n$$) and opposes the motion, and the new velocity is
$$\mathbf{v}_{t+1} = (0.3, 0)$$ which is exactly what $\lambda$ tells us. The mass is _sliding_. If we repeat this for the
next time-step, only $\mathbf{p}$ changes to $(-1, 0.3, -0.3, 0)$ and the solution is now $(10, 0, 3, 0)$. Friction is in
the interior of the friction cone, and is just large enough to bring the mass to a stop. The mass is now _sticking_.
You'll notice that we never had to tell the LCP which contact mode to use.

#### Multiple contacts

For an object with more than one contact, we stack the variables $f_n$, $\mathbf{f}_t$, and $\lambda$ of all of the
contacts into $\mathbf{z}$ and solve for them together, since the force at one contact changes the velocity at all of the
others. A challenge here is that the reaction forces may be indeterminate. For example, consider a block resting on one
of its faces, with contacts at the two corners, while we gently push on it from the side. The friction at the two corners
must add up to cancel our push, but there are many ways to divide it between them. The motion of the block is the same for all of them.

### Time-stepping and the Simulation Algorithm

Now that we have derived the equations of motion and the corresponding contact constraints, we would like to simulate the
object undergoing frictional interaction. Imagine throwing a block at the ground. We are given its initial configuration $$\mathbf{q}_0$$ and velocity $$\mathbf{v}_0$$, its geometry, its inertia matrix $\mathrm{M}$, and the parameters $\mu$ and $\epsilon$. What we'd like to know is its trajectory, i.e. the configuration and velocity at every time-step:

$$
\begin{bmatrix} \mathbf{q}_0 & \mathbf{q}_1 & \cdots & \mathbf{q}_{N} \\ \mathbf{v}_0 & \mathbf{v}_1 & \cdots & \mathbf{v}_{N} \end{bmatrix}
$$

To do this, we use the following algorithm:

```
Algorithm 1: Simulate Rigid-body Basic

Data:   Object Geometry, Object Inertial Properties, Friction, Restitution, Initial Conditions
Result: Object Trajectory

initialization: set object initial conditions
while t < T do
    flag = checkCollision(q[t])
    if flag then
        q[t+1], v[t+1] = solveLCP(q[t], v[t])
    else
        v[t+1] = v[t] + Δt * inv(M) * (k[t] + f_e[t])
        q[t+1] = q[t] + Δt * v[t+1]
    t = t + 1
```

There are two important subroutines in this most basic form of simulation algorithm: _checkCollision_ and _solveLCP_.
The former routine checks for geometric intersections between bodies and the latter solves the canonical LCP we formulated
in the previous subsection.

Collision checking is, typically, the most computationally expensive operation of rigid-body simulators. This is because
computing the geometric intersection of complex shapes tends to be expensive. In many practical simulators, complex
geometries are approximated by primitive shapes to speed up the operation. An important role of collision detection is to identify where the contact occurs on bodies. This
information is used to compute Jacobians. We devote [an entire section](collision-detection.md) to how this works in general.

For our block and flat ground it is simple. The point of a polygon that is closest to the ground is always one of its corners (Fig. 4b), so the distance is the height of the lowest one:

$$
\psi(\mathbf{q}_t) = \min (h_1, h_2, h_3, h_4)
$$

Each corner has its own contact Jacobian, since each has its own vector $\mathbf{r}$ from the COM. The corners below the threshold are in contact, and their Jacobians are the ones that go into the LCP.

Small errors add up over time, and after a while the block may slowly sink into the ground. A simple fix is to check for penetration at the end of each step and to push the block back out along the contact normal by the depth of the penetration. This is practical but not free: lifting an object by $h$ adds $mgh$ of energy that came from nowhere. If you've ever seen
objects in a simulation jitter, or suddenly explode, this type of correction is often to blame.

Fig. 5 shows an example of simulating the dynamic frictional interaction using the algorithm we described.

<figure>
<p align="center">
  <img src="figures/chapter-1-bouncing.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 5:</b> Example of dynamic bouncing with frictional contact.
</figcaption>
</figure>

A simulator is a wonderful tool for building intuition, since we can change one thing at a time. Fig. 6 shows two squares that are thrown in exactly the same way, and the only difference is the coefficient of friction. On the slippery ground, the square lands and slides for a long time. On the rough ground the corner sticks as soon as it lands, and the square trips over it and
rolls onto its next side. What do you think happens if we change the coefficient of restitution instead?

<figure>
<p align="center">
  <img src="figures/dynamic-friction.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 6:</b> A square is thrown to the right with the same initial conditions in both cases, and with $\epsilon = 0.3$. The orange line is the path of the COM. A larger coefficient of friction doesn't only make the square stop sooner, it changes what happens.
</figcaption>
</figure>

This sensitivity is typical of contact and it is a challenge for us. If we don't know $\mu$ very well, then we can't be sure which of the two outcomes we'll get. We'll come back to this when we estimate [the parameters of a contact model from data](../perception/state-estimation.md).
