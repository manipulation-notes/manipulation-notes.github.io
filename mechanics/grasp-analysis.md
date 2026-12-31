---
layout: default
title: Grasp Analysis
math: true
---

# Grasp Analysis

Grasping is a fundamental skill in manipulation and has broad application to many tasks. While the
term *"grasping"* has many interpretations and definitions, here we will refer to an object
rigidly held by the robot as a grasp. Specifically, the robot is permitted to make contact with the object
at a known number of points and is only able to impart forces through these contacts. If the set of forces
imparted to the object satisfy a set of requirements that we will study in this section, then the robot
has successfully grasped the object. The goal of this section is to study the conditions under which a given
grasp is stable. This is referred to as **Grasp Analysis**. In later chapters, we will dedicate time to
**Grasp Synthesis**, where the goal is to compute a grasp rather than assume that one is given.

What makes a grasp a good one? There are many answers, and which one matters depends on what we'd like to do next:

- **Stability:** the grasp should resist external efforts to move the object out of the hand.
- **Efficiency:** it should do so without squeezing harder than it needs to. This is good for the motors, and even better for a ripe tomato.
- **The next task:** if we'd like to pour from a mug, then grasping it by the rim is stable but not very useful.
- **Observability:** the hand should not hide what we need to see or feel.

In this section, we'll focus on stability since without it the others don't matter. We will study two ways of restraining an object. _Form closure_ locks the object in place geometrically and does not need friction. _Force closure_ makes use of friction and needs fewer contacts.

The robot can pick and place grasped objects and/or use them as tools to interact with its environment.
A real-world example of a robotic system grasping objects autonomously is shown in Fig. 1.

<figure>
<p align="center">
  <img src="figures/chapter-1-arc.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Real-world grasping system -- Team MIT-Princeton's entry into the Amazon Robotics Challenge (2016-2017)
</figcaption>
</figure>

In this section, we make the following assumptions:

- **All bodies are rigid:** This significantly simplifies the object and robot representations
  allowing us to use finite (and relatively small) configuration spaces. We also get well-defined
  and relatively simple mappings between contact forces and object wrenches as well as simplified
  frictional interactions. Note that the object will never deform, no matter how hard we grasp it.
- **Static:** We will only consider objects that are static. This means we are given a snapshot of a
  grasp and our goal is to evaluate it. We are not worried about how the grasp was achieved, only what
  would happen given the current configuration -- i.e., is the current grasp stable.
- **Coulomb Friction:** A very reasonable approximation to the frictional interaction between the robot
  and object.
- **Known Geometry:** We're going to assume that we have access to precise object and robot poses as
  well as known object and robot geometry.
- **Infinite Squeeze Force:** We're going to assume that the robot can apply as much torque as necessary
  with its joints. This assumption is more of a technicality because it is conceivable that the external
  force attempting to break the grasp is also infinite. In practice, all forces are finite and our analysis
  will hold assuming the actuators are strong enough.

In the remainder of this section we will develop the grasp matrix, a fundamental tool in analyzing grasp quality,
and draw connections to the contact Jacobian we have studied previously. We will then use the grasp matrix
to evaluate form and force closures of grasps to evaluate the stability of grasps. These properties are central
to the task of planning for and controlling grasps and we will touch on these in subsequent chapters.

In the remainder, our analysis follows the excellent Grasping chapter of [Prattichizzo and Trinkle (2016)](../references.md#prattichizzo2016)
and we refer the reader to this text for further details.

## Grasp Matrix

Let's consider an object being grasped by our robot, e.g. the one depicted in Fig. 2.
The robot makes $N$ points of contacts with the object. The forces imparted by the robot to the object are
governed by Coulomb friction. We will restrict ourselves to the class of point contacts. For this class,
each contact force $\mathbf{f}_{c,i}$ for $i=1, \ldots, N$ can be written in the contact frame as:

$$
\mathbf{f}_{c,i} = \begin{bmatrix} f_{t,1} \\ f_{t,2} \\ f_n \end{bmatrix}\; \text{in 3D;} \quad \quad \mathbf{f}_{c,i} = \begin{bmatrix} f_{t} \\ f_n \end{bmatrix}\; \text{in 2D}
$$

<figure>
<p align="center">
  <img src="figures/chapter-1-grasp-canon.png"  style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Example of a grasp with 2 fingers, each with two joints.
</figcaption>
</figure>

From [Preliminaries](preliminaries.md) section, we know that we can project this force into the reference
frame of the object using the contact Jacobian:

$$
\mathbf{w}_i = \mathrm{J}_{c,i} \mathbf{f}_{c,i}
$$

where $$\mathbf{w}_i$$ denotes the wrench in the object frame corresponding to the
force $\mathbf{f}_{c,i}$. Since $$\mathbf{f}_{c,i}$$ is governed by Coulomb friction, the corresponding
wrench is due to the projection of the friction cone into the reference frame of the object.
By summing up the individual contributions of all external forces applied by the robot to the
object we have a composite friction cone, similar to the 2 point contact case in [Planar Pushing](pushing.md). We may write:

$$
\mathbf{w} = \sum_{i=1}^N \mathbf{w}_i = \sum_{i=1}^N \mathrm{J}_{c,i} \mathbf{f}_{c,i} = \begin{bmatrix} \mathrm{J}_{c,1} & \cdots & \mathrm{J}_{c,N} \end{bmatrix} \begin{bmatrix} \mathbf{f}_{c,1} \\ \vdots \\ \mathbf{f}_{c,N} \end{bmatrix} = \mathrm{G} \mathbf{f}_c
$$

where $\mathrm{G}$ denotes the grasp matrix. In general, the grasp matrix is $6\times 3N$ dimensional
for frictional point contacts with rigid bodies in 3D ($3 \times 2N$ in the plane). Given the grasp matrix (which implicitly encodes
the location of the grasps) and the coefficient of friction (to determine the friction cones), a grasp
is fully identified. Note that the composite friction wrench has an identical definition to the grasp matrix.

In our derivation so far, we have implicitly assumed that the fingers of the robot are able to impart
$$\mathbf{f}_{c,i}$$. In practice, the robot's actuated joints can apply torques that are transmitted to the contact
point through a set of Jacobians as well. Recalling the finger Jacobian from [Preliminaries](preliminaries.md), we may write this as:

$$
\boldsymbol{\tau} = \mathrm{J}_f^T \mathbf{f}_c
$$

where we have used the subscript $f$ to differentiate between the finger Jacobian and object Jacobian,
and the robot actuation is denoted as $\boldsymbol{\tau}$. Since $\mathbf{f}_c$ is written in the contact frames here, the contact
point velocities used in $\mathrm{J}_f$ must be written in the contact frames too. With this consideration, a grasp is fully defined
by the grasp matrix $\mathrm{G}$, the finger Jacobian $\mathrm{J}_f$, and the coefficients of
friction at the points of contact.

One intuitive interpretation of the grasp matrix is that given a set of contact points and coefficients
of friction, we can compute all the external wrenches we can apply to the object that can be resisted by
the fingers. Another intuitive interpretation is that the grasp matrix qualifies the set of motions the
object is not able to make given a grasp. You can think of $\mathrm{G}$ as _object-centric_, it tells us
which forces we can resist, and of $$\mathrm{J}_f$$ as _finger-centric_, it tells us which forces we can produce. We need both. In the following sections, we formalize these notions into a
rigorous mathematical framework for grasp analysis.

What does stable mean here? Suppose that something applies an external wrench $$\mathbf{w}_{ext}$$ to the object, for example gravity or a bump against the table. The object stays put if the fingers can produce a wrench that cancels it, $$\mathbf{w} + \mathbf{w}_{ext} = \mathbf{0}$$. **If we can find such a set of contact forces for any choice of $$\mathbf{w}_{ext}$$, then the
grasp is stable.**

## Grasp Analysis - Form Closure

With the grasp matrix in hand, we are now staged to begin our discussion on useful types of grasps.
We will begin with the notion of form closure. Intuitively, if the grasped object is in form closure
then it is fully geometrically immobilized by the set of contacts. We cannot perturb the object's
configuration without violating any contact constraints; i.e. non-penetration. This simply means
that any change in the configuration of the object with respect to the robot would lead to penetration of
the object and is therefore impossible. This intuitive explanation is precisely how we write down and
solve for form closure.

Before diving into the mathematical derivation, let's go through some examples. Take a look at Fig. 3.
Which of these grasps are form closures? The first grasp is in form closure of first order. The second
grasp is not in form closure of the first order, but it is in form closure of the second order. The third
grasp is not in form closure at all. To understand the form closure of the second grasp, try to imagine a change
in configuration of the object that does not violate the non-penetration constraint. Can you find
such a change?

<figure>
<p align="center">
  <img src="figures/chapter-1-forms.png" />
</p>
<figcaption>
  <b>Fig. 3:</b> Which of the above are form closures? This image is from <a href="../references.html#prattichizzo2016">Prattichizzo and Trinkle (2016)</a>.
</figcaption>
</figure>

Here is what is happening. To first order, a finger only sees the plane tangent to the object at the contact, as if the object had a flat side there. Sliding along this plane neither separates nor penetrates, so to first order the object is free to move. The second order looks at how the surface curves away from this plane (Fig. 4). For the second grasp, the
surface curves _towards_ the finger, so any actual motion runs into it and is blocked. For the third grasp, it curves _away_ from the finger and the object can slide out.

<figure>
<p align="center">
  <img src="figures/grasp-second-order.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> The object tries to slide along the tangent plane (dashed). To first order, both cases look the same. The curvature of the surface decides whether the motion is blocked.
</figcaption>
</figure>

Now for the derivation: As in the previous subsection, let's assume that there are a total of $N$ frictional contacts, each
applying a force $$\mathbf{f}_{c,i}$$ at contact points $i=1, \ldots, N$. For each contact point, we define a
distance function $\psi_i(\mathbf{q}, \mathbf{q}_c)$ for $i=1, \ldots, N$, where $\mathbf{q}$ denotes
the object configuration and $\mathbf{q}_c$ denotes the configuration of the fingers. Together, these
configurations specify the distance to contact for each contact point $i$. $\psi_i > 0$ implies separation,
$\psi_i < 0$ implies penetration, and $\psi_i = 0$ implies contact. Let's assume all $N$ contacts are
active; i.e. that $\psi_i=0$ for all $i$. Fig. 5 illustrates the distance functions
for the grasp depicted in Fig. 2.

<figure>
<p align="center">
  <img src="figures/chapter-1-gap.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 5:</b> Distance functions for the grasp depicted in Fig. 2.
</figcaption>
</figure>

For form closure to hold, we require that:

$$
\boldsymbol{\psi}(\mathbf{q} + d\mathbf{q}, \mathbf{q}_c) \geq 0 \implies d\mathbf{q} = 0
$$

where the expression is to be evaluated element-wise. Intuitively, if any infinitesimal perturbation
to the configuration of the object results in separation without penetration, then form-closure is
violated. Conversely, we cannot find any infinitesimal perturbation to the configuration of the object
that does not violate the non-penetration constraint. While this constraint provides an effective definition
for form closure, we cannot use it in its current form. The reason why we cannot use the constraints
as they are is that it would require us to check them for all possible $d\mathbf{q}$. Since this change in
configuration vector lives in $\mathbb{R}^3$ (for poses in $\mathrm{SE}(2)$) or $\mathbb{R}^6$ (for poses in $\mathrm{SE}(3)$), there is no way to do this. You'd have to
sample every single change in configuration vector, and there are infinitely many of them.

You may be tempted to discretize and check at the discretization points, hoping that if the check holds at these
points, then it should hold for points in between. This check not only has that big assumption we'd be
worried about making, it would also be very expensive due to both the number of times we'd have to
perform it (once per discretization point which is high-dimensional) and that it involves a collision
check that can itself be very expensive (more on this in [Collision Detection](collision-detection.md)).

An alternative approach is to think about the local change in contact point positions for an infinitesimal
change in the object configuration. More specifically, we can look at the gradient of the distance functions
as a function of the change in object configuration. This is a local approximation, specifically a first order
approximation that we can write in the form of:

$$
\frac{\partial \boldsymbol{\psi}}{\partial \mathbf{q}} d\mathbf{q} \geq 0 \implies d\mathbf{q} = 0
$$

This first order approaximation of the form closure should look like the first term in the Taylor expansion
approximation of the form closure expression. The interpretation is the same as before; however, to a first
order approximation of perturbation. By itself, this approximation has not really fixed anything,
we are still left with the original problem. However, the key insight is that we can relate the approximation
to the grasp matrix.

To see how, first we note that since $\boldsymbol{\psi}$ is the distance function, its gradient is along the
normal vectors of the contact frames at each contact point. We know that the grasp matrix is composed
of the set of normal and tangential components of contact frames. Let's denote the grasp matrix composed
of only the normal contact vectors as $\mathrm{G}_n$. The condition above can equivalently be written as:

$$
\mathrm{G}^T_n \mathbf{v} \geq 0 \implies \mathbf{v} =0
$$

where $\mathbf{v}$ denotes the instantaneous object velocity. To convince yourself of the equivalence, consider
that:

$$
\mathrm{G}^T_n = \frac{\partial \boldsymbol{\psi}}{\partial \mathbf{q}}
$$

Due to the definition of the distance function and the grasp matrix and that $\mathbf{v} = \frac{d\mathbf{q}}{dt}$.
This means by simply dividing the original constraint by $dt$, we arrive at the equivalent velocity one. The implication
in the constraint simply means that there is no non-zero object velocity that would lead to separation at any contact point
without penetration at another.
An equivalent formulation of this implication can be written for the set of contact forces
applied to the object. Let's denote the magnitude of the normal component of the contact force
as $\mathbf{f}_{n}$, then a grasp has first order form closure iff:

$$
\begin{aligned}
    \mathrm{G}_n \mathbf{f}_n & = - \mathbf{w}_{ext}  \quad \quad \forall \mathbf{w}_{ext} \in \mathbb{R}^6 \\
    \mathbf{f}_n & \geq 0
\end{aligned}
$$

The physical interpretation of this condition is that equilibrium can be maintained under the
assumption that contacts are frictionless. We emphasize that $\mathbf{f}_n$ is only the magnitude
of the normal component of the contact force and no other components. Since the external wrench $$\mathbf{w}_{ext}$$ is any
vector in $\mathbb{R}^6$, for the equality to hold we require that $$\mathbf{w}_{ext}$$ be in the
range of $\mathrm{G}_n$. Consequently, the rank of $\mathrm{G}_n$ must be 6 (3 in the planar case) for the vector to
lie in its range for all values it can take.

We can also write the condition for first order form closure as $\mathrm{G}_n$ having full row rank (as above) and there
exists $\mathbf{f}_n$ such that the following two conditions hold:

$$
\begin{aligned}
    \mathrm{G}_n \mathbf{f}_n & = 0 \\
    \mathbf{f}_n & > 0
\end{aligned}
$$

These conditions mean that there exists a set of strictly compressive normal contact forces in the
null space of $\mathrm{G}_n$. This also means that we can squeeze the object as tightly as we'd
like while maintaining equilibrium (at no point will the object leave the grasp). If there were a
combination of squeezing forces for which equilibrium did not hold, then the object would accelerate.
Similarly, if we chose an external force along that direction, the object would leave the grasp. The
search problem is now checking these conditions over the choices of $\mathbf{f}_n$. The first is a simple
linear equality constraint, and the second is a linear strict inequality constraint. These checks are very
easy to do with linear programs as we'll see in the next subsection.

In general, for the above conditions to hold, Somov 1897 proved that at least 7 contacts are necessary for a 6 degree of
freedom object and 4 are required for the planar case. Fig. 6 shows some example form closures in the plane (with 4 points of contact).

<figure>
<p align="center">
  <img src="figures/chapter-1-form-closure-examples.png" />
</p>
<figcaption>
  <b>Fig. 6:</b> 2 examples of form closures in the plane with 4 points of contact. This image is from <a href="../references.html#prattichizzo2016">Prattichizzo and Trinkle (2016)</a>.
</figcaption>
</figure>

Look carefully at the grasp on the right of Fig. 6. There are only 2 fingers, but each one sits in a corner and touches two walls, so we have 4 contacts. It is the number of _contacts_ that matters, not the number of fingers. Also note that no two of the contact normals lie on the same line. This is not a coincidence. If two fingers push
directly against each other, then their wrenches are $\mathbf{w}$ and $-\mathbf{w}$. We've spent two of our contacts on one direction, and the other two cannot take care of the rest. In the same way, no three of the normals can pass through a single point, since then none of these three can produce a torque about it. With more than 4 contacts we
don't have to be this careful.

Geometrically, we can describe form closure using the composite friction cones we discussed in the
previous sections. This idea is illustrated in Fig. 7. The top left panel shows the effect of having a frictional
contact with a single finger. Notice the cone of forces the finger can apply. The bottom left panel is the same finger
in the same location but with no friction. Notice that the set of forces it can apply is now just along a line and
much more limited. Top right shows how the introduction of another finger (even though it is frictionless) significantly
increases the set of wrenches we can apply to the object. The bottom right panel shows how with the introduction of
two more well-placed fingers, we now have a wrench cone that spans the entire wrench space, resulting in a stable grasp.
Note that the forces due to the fingers can only push, thus we need to have a positive span of the wrench space and that's
why we need 4 contacts. With 3 contacts, it is possible to have a span of the object wrench space, but this span would require
negative contact forces which implies the contact pulls, which we are not allowing.

<figure>
<p align="center">
  <img src="figures/chapter-1-form-closure-gm.png" />
</p>
<figcaption>
  <b>Fig. 7:</b> Geometric interpretation of the form closure. Each finger is permitted to only
  apply a force along the normal. Consequently, wrench cones can be produced by having multiple
  contacts with non-co-linear normals. If the resulting cone spans the entire wrench space, then form closure is possible.
</figcaption>
</figure>

### First Order Form Closure Tests

To test whether a grasp has form closure, we'd like to check the rank of $\mathrm{G}_n$ and whether we can find a $\mathbf{f}_n$
such that the following two conditions hold:

$$
\begin{aligned}
    \mathrm{G}_n \mathbf{f}_n & = 0 \\
    \mathbf{f}_n & > 0
\end{aligned}
$$

Let's denote the smallest component of $$\mathbf{f}_n$$ as $d$. If we can find $d>0$, it would
imply that $\mathbf{f}_n >0$. We can do this with the following linear program:

$$
\begin{aligned}
    \textbf{LP1:} \quad \quad &  \text{maximize} \quad \quad & d &  \\
    & \text{s.t.}  & \mathrm{G}_n \mathbf{f}_n &= 0 \\
    &  & \mathrm{I} \mathbf{f}_n - \mathbf{1}d &\geq 0 \\
    &  & d & \geq 0 \\
    &  & \mathbf{1}^T \mathbf{f}_n &\leq N
\end{aligned}
$$

where $\mathrm{I}$ is the identity matrix and $\mathbf{1}$ is a vector with all components equal to 1. If you haven't seen a linear program before, take a look at our [Primer on Optimization](optimization.md). The last constraint may look like it came out of nowhere. If $$\mathbf{f}_n$$ satisfies $$\mathrm{G}_n \mathbf{f}_n = 0$$ then so does $$2\mathbf{f}_n$$, and $$100 \mathbf{f}_n$$,
and so on. Without a limit on the total force, the solver would keep on squeezing and $d$ would grow forever. The value of the limit is not important, it scales $$d^*$$ but doesn't change its sign.
If this LP is infeasible or the optimal value $$d^*$$ is zero, then the grasp is not in form closure.
We can formalize this procedure as follows:

**Form Closure Test:**

- Compute the rank of $\mathrm{G}_n$:
  - If this rank is less than 3 in the planar case or 6 in the 3D case, then form closure does not exist;
  - Else, the rank is adequate, proceed.
- Solve LP1:
  - if $d^* = 0$ then form closure does not exist;
  - if $d^* > 0$ then form closure exists and $$d^*$$ is a crude measure of how far the grasp is from losing form closure

Intuitively, if the smallest term in $$\mathbf{f}_n$$ is close to zero, then one of the contacts is barely contributing
to the squeeze, which means that the contact normals are close to no longer positively spanning the wrench space. This means
that our grasp is close to losing form closure.

In summary, form closure is a fundamentally geometric constraint. It does not depend on frictional
properties, rather it immobilizes the object using the concept of jamming. Form closure is a robust
grasping strategy and a desirable one when it is possible to form. For the set of rigid-bodies,
calculating form closure is equivalent to the solution of a linear program which can be done rapidly.
One important drawback of form closure is the relatively large number of contacts required to
produce it. In the following section, we study a different form of restraining that relies on contact
mechanics and requires fewer contacts.

## Force Closure

In form closure, we noted that the constraints against external wrenches and motion are entirely
geometric. There was no need to consider forces but we did need a rather large number of contacts.
In force closure, we require that the contacts can resist any object wrench (any set of external
forces and torques applied to the center of mass of the object). The key difference is that we allow
frictional forces to help maintain the grasp; i.e. resist the object wrench. The key contribution is
then a reduced number of contacts by virtue of including frictional forces. In fact, for a 3D object,
we only need 2 soft finger contacts or 3 hard finger contacts for force closure rather than the 7
needed in form closure.

A fundamental requirement for force closure is that the hand/fingers must be able to squeeze arbitrarily
tightly to account for any external wrench (no matter how large) applied to the object. For example,
consider the object depicted in Fig. 8. The frictional force is able to resist any push
we apply to the object along its $y$ axis with a line of action passing through the center of
mass -- as long as there is enough normal force to produce sufficient frictional tangent force.
The two fingers push against each other so their normal forces cancel, and each finger can hold up to $\mu f_n$ along the tangent. Altogether, the grasp can resist $\lvert f_y \rvert \leq 2 \mu f_n$. At exactly $2 \mu f_n$ both contacts are on the boundary of their friction cones, about to slide. Along $x$ this grasp
doesn't need friction at all, it is held geometrically. Along $y$ it is held by friction alone.

<figure>
<p align="center">
  <img src="figures/chapter-1-fc-1.png" />
</p>
<figcaption>
  <b>Fig. 8:</b> Example of a force closure induced by a "pinch grasp". The tighter the
  fingers pinch the object (yes that is actually a technical term), the more $y$ force
  can be resisted by the frictional force at the fingers.
</figcaption>
</figure>

Since our discussion depends heavily on the finger type (and contact type), let's discuss 3 pervasive models:

**Friction-free:** This type of finger can only apply a force along the contact normal. It is not
permitted to apply tangential/frictional forces. Imagine this type of finger as made of ice!
We may write the contact force in the contact frame as:

$$
\mathbf{f}_c = \begin{bmatrix} 0, & 0, & f_n, & 0, & 0, & 0\end{bmatrix}^T
$$

**Hard finger:** The contact is well approximated by a point. It is allowed to transmit a normal force,
and a tangential force in the contact plane.

$$
\mathbf{f}_c = \begin{bmatrix} f_{t,1}, & f_{t,2}, & f_n, & 0, & 0, & 0\end{bmatrix}^T
$$

with the constraint that:

$$
\sqrt{f^2_{t,1} + f^2_{t,2}} \leq \mu f_n
$$

**Soft finger:** The contact is well approximated by a patch. The patch can transmit the
same forces as a hard finger and an additional rotational torque, perpendicular to the contact plane.

$$
\mathbf{f}_c = \begin{bmatrix} f_{t,1}, & f_{t,2}, & f_n, & 0, & 0, & \tau_p\end{bmatrix}^T
$$

with the constraint that:

$$
\frac{1}{\mu}\sqrt{f^2_{t,1} + f^2_{t,2}} + \frac{1}{\alpha \nu} |\tau_p| \leq  f_n
$$

where $\nu$ is the torsional friction coefficient and $\alpha$ is the characteristic
length of the object to ensure consistency of units between the force and torque components.

In each of these models, the components that are always zero do not carry any information, so when building the grasp matrix we only
keep the components that the contact can transmit (and the corresponding columns of $$\mathrm{J}_{c,i}$$); e.g.,
$$\mathbf{f}_{c,i} = (f_{t,1}, f_{t,2}, f_n)$$ for the hard finger and $$\mathbf{f}_{c,i} = (f_{t,1}, f_{t,2}, f_n, \tau_p)$$ for the soft finger.

**Try it yourself:** Go back to the pinch grasp in Fig. 8. For each of the three types of fingers, can this grasp resist a force along $y$? How about in 3D, if we try to spin the object about the line that connects the two fingers?

We note that while these are 3 simple models, they do an excellent job of describing a large set of fingers
that we may encounter. An important aspect of each of these definitions is that the contact reaction
force lies in the friction cone induced by the type of contact and its specific parameters. Specifically,
for the hard finger, we can write the Coulomb friction cone $\mathcal{F}$:

$$
\mathcal{F} = \{ (f_{t,1}, f_{t,2}, f_n) \quad | \quad \sqrt{f^2_{t,1} + f^2_{t,2}} \leq \mu f_n \}
$$

and for the soft finger we can write the friction cone as:

$$
\mathcal{F} = \{(f_{t,1}, f_{t,2}, f_n, \tau_p) \quad | \quad \frac{1}{\mu}\sqrt{f^2_{t,1} + f^2_{t,2}} + \frac{1}{\alpha \nu} |\tau_p| \leq f_n \}
$$

### Force Closure Definition

Recall from our form closure discussion that we defined a grasp as having form closure if:

$$
\begin{aligned}
    \mathrm{G}_n \mathbf{f}_n & = - \mathbf{w}_{ext} \\
    \mathbf{f}_n &\geq 0
\end{aligned}
$$

for all external wrenches applied to the object. In the definition of force closure,
we still require that the grasp resists all external wrenches applied to the object.
However, we have an additional constraint on the contact force: the contact force at the
point of contact must be in the interior or on the boundary of the friction cone. We can
express these conditions mathematically as:

$$
\begin{aligned}
    \mathrm{G} \mathbf{f}_c & = - \mathbf{w}_{ext} \\
    \mathbf{f}_c  &\in  \mathcal{F}
\end{aligned}
$$

where $\mathcal{F}$ denotes the composite friction cone and is defined as:

$$
\mathcal{F} = \mathcal{F}_1 \times \cdots \times \mathcal{F}_N = \{ \mathbf{f}_c \quad | \quad \mathbf{f}_{c,i}  \in \mathcal{F}_i; \quad i=1, \ldots, N \}
$$

The key differences between the two definitions (form and force closure) are:

- we use the full grasp matrix (since we have tangential forces as well as normal forces),
- we use the full contact wrench (rather than just the normal force applied by the contact force),
- the contact wrench must belong to the friction cone.

Here is a side-by-side comparison:

| | Form closure | Force closure |
|---|---|---|
| Idea | Geometric immobilization | Friction resists the external wrench |
| Friction | Not needed | Needed, and we have to know $\mu$ |
| Contacts in the plane | At least 4 | At least 2 |
| Contacts in 3D | At least 7 | At least 2 soft or 3 hard fingers |
| Test | Rank test and 1 linear program | Rank test and 2 linear programs |

**Is every form closure also a force closure?** Yes, as long as there is some friction. A squeeze that uses only the normal forces is at the center of the friction cones, and this is as far inside as it gets. The converse is not true. The pinch grasp in Fig. 8 is a counterexample: it has 2 contacts, and we know that form closure needs at least 4.

Due to [Murray et al. (1994)](../references.md#murray1994), a grasp is said to have **frictional force closure** iff
the following two conditions hold:

$$
\begin{aligned}
    & \text{rank}(\mathrm{G}) = 3 \; (\text{planar}) \quad \text{or} \quad 6 \; (\text{3D}) \\
    & \exists \mathbf{f}_c \; \text{s.t.} \; \; \mathrm{G}\mathbf{f}_c=0 \quad \text{and} \quad \mathbf{f}_c \in \text{Interior}(\mathcal{F})
\end{aligned}
$$

**A set of frictional contacts yields force closure if the positive span of the wrench cones is the entire wrench space.**
The rank condition means that the composite wrench cone spans the entire wrench space. For the second
condition, since $\mathbf{f}_c$ is in the interior of the friction cones this ensures that the positive span of the wrench cones spans the
entire wrench space.

Put another way, the first condition means that we want to span the space of all possible external wrenches
exerted at the COM to be resisted by the contacts -- if we cannot span this space, then there will be some
subset of directions in which we cannot resist an external force. The second condition means there exists
a set of reaction forces that lie in the null space of the grasp matrix and are in the interior of the
composite friction cone. To understand better what this means, consider that we'd like to solve:

$$
\mathrm{G}\mathbf{f}_c = -\mathbf{w}_{ext}
$$

so we may write:

$$
\mathbf{f}_c = - \mathrm{G}^\dagger \mathbf{w}_{ext} + \bar{\mathrm{G}} \mathbf{f}_{c,null}
$$

where the first term is the particular solution (pseudo inverse of $\mathrm{G}$ multiplied by
the external wrench) and in the second term $\bar{\mathrm{G}}$ is the matrix with columns spanning the null space
of $\mathrm{G}$ and $\mathbf{f}_{c,null}$ is the coefficient vector of the parameterization of the homogeneous
solution. The set of internal contact forces:

$$
\mathbf{f}_{c,int} = \bar{\mathrm{G}}\mathbf{f}_{c,null}
$$

do not affect the solution of the equation above; however, they play a key role in determining the stability
of the grasp. They specify how tightly we can grasp the object. Without the null space, there is only one
contact force for each externally applied wrench, and no way to squeeze tighter to bring it inside the friction cone.

The definition we provided above has one important short-coming. Can the fingers trying to attain
force closure actually provide the necessary contact forces? We say that a grasp has **force closure**
(a stronger condition than frictional force closure stated above) iff:

$$
\begin{aligned}
    & \text{rank}(\mathrm{G}) = 3 \; (\text{planar}) \quad \text{or} \quad 6 \; (\text{3D}) \\
    & \mathcal{N}(\mathrm{G}) \cap \mathcal{N}(\mathrm{J}_f^T) = \{ \mathbf{0} \} \\
    & \exists \mathbf{f}_c \; \text{s.t.} \; \; \mathrm{G}\mathbf{f}_c=0 \quad \text{and} \quad \mathbf{f}_c \in \text{Interior}(\mathcal{F})
\end{aligned}
$$

where the second condition states that the null space of grasp matrix and the null space of
finger Jacobians do not share any elements other than the zero vector. Intuitively, the grasp
can inherently resist a set of contact forces described by the null
space $\mathcal{N}(\mathrm{G})$. $\mathcal{N}(\mathrm{J}_f^T)$ specifies the set of contact forces
the fingers can resist structurally but no joint torque can affect (make any changes to). If
these two spaces share elements, then it means that there exists a set of contact forces that
the grasp can inherently resist but that the fingers are incapable of producing. This implies
the fingers are incapable of securely maintaining the grasp.

For example, picture the pinch grasp with both of the fingers fully stretched out along the line between the two contacts, like two people pushing against a box with locked elbows. The squeeze is directed along the fingers and passes right through their joints, so it is in the null space of $$\mathrm{J}_f^T$$. It is also in the null space of $\mathrm{G}$. No matter what
torques we apply, we cannot squeeze any harder. If at least one of the fingers is bent, then this finger can control the squeeze and the other one holds against it.

An important challenge in testing for force closure of a grasp is the quadratic/conic constraints
imposed by the friction cones at the contacts. One approach to simplifying the test for force
closure is to approximate the friction cone with a polyhedral cone. Fig. 9
shows an example of a linearized friction cone.

<figure>
<p align="center">
  <img src="figures/chapter-1-lin-cone.png" />
</p>
<figcaption>
  <b>Fig. 9:</b> An example of the linearized friction cone for the hard finger model. The tangential axes $f_{it}$
  and $f_{io}$ in the figure are $f_{t,1}$ and $f_{t,2}$ in our notation.
</figcaption>
</figure>

Constraints of the form $$\sqrt{f_{t,1}^2 + f_{t,2}^2} \leq \mu f_n$$ are called [second-order cones](optimization.md#is-every-problem-this-nice). They are still convex, but we need a specialized solver. The polyhedral cone replaces this one constraint with several linear ones. This is the intersection of a few half spaces, and any LP solver can handle it. Fig. 10 shows what this looks like
from above. We have two options. The polygon can be drawn _inside_ of the circle (inner approximation) or _around_ the circle (outer approximation). We choose the inner one because it is safe: every force that it allows is also allowed by Coulomb friction. If we find a force closure then it is real, but we may miss a few. With the outer one, we could end up trusting a grasp that relies on friction that isn't there.
More sides give a better approximation and more constraints. It is common to use 8 or 16.

<figure>
<p align="center">
  <img src="figures/friction-cone-top.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 10:</b> The friction cone seen from above (black), its inner approximation with $n_g = 8$ generators (orange), and an outer approximation (dashed).
</figcaption>
</figure>

Any of the friction cones we have discussed so far (induced by the friction free, hard finger, or
soft finger) can be approximated by the non-negative span of a finite number $n_g$ of generators
$\mathbf{s}_{i,j}$ of the friction cone. We can represent the set of applicable contact forces at
contact $i$ as:

$$
\mathbf{f}_{c,i} = \mathrm{S}_i \mathbf{p}_i, \quad \mathbf{p}_i \geq 0
$$

where:

$$
\mathrm{S}_i = [\mathbf{s}_{i,1} \cdots \mathbf{s}_{i,n_g}]
$$

and $$\mathbf{p}_i$$ is a vector of non-negative generator weights. The generators are written in the contact frame, so the
corresponding wrench on the object is $$\mathrm{J}_{c,i} \mathrm{S}_i \mathbf{p}_i$$. Let's write the
expressions for $\mathrm{S}_i$ for each type of contact:

**Friction free:** In this case the cone collapses to a line with $n_g = 1$
and:

$$
\mathrm{S}_i = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}^T \quad \rightarrow \quad \mathrm{J}_{c,i} \mathrm{S}_i = \begin{bmatrix}\hat{\mathbf{n}}_i^T & (\mathbf{r}_i \times \hat{\mathbf{n}}_i)^T \end{bmatrix}^T
$$

where $\mathbf{r}_i$ points from the COM to contact $i$.

**Hard finger:** The friction cone is represented by the non-negative sum of uniformly
spaced contact force generators whose non-negative span approximates the Coulomb cone
with an inscribed regular polyhedral cone. We can write:

$$
\mathrm{S}_i = \begin{bmatrix} \cdots & \mu_i \cos(2k\pi/n_g) & \cdots \\ \cdots & \mu_i \sin(2k\pi/n_g) & \cdots \\ \cdots & 1 & \cdots \end{bmatrix}
$$

where $k=1, \ldots, n_g$.

**Soft finger:** Since the torsional friction in this model is decoupled from the tangential
friction, its generators are given by $[0 \; 0 \; 1 \; \pm\alpha\nu_i]^T$ and we can write:

$$
\mathrm{S}_i = \begin{bmatrix} \cdots & \mu_i \cos(2k\pi/n_g) & \cdots & 0 & 0 \\ \cdots & \mu_i\sin(2k\pi/n_g) & \cdots & 0 & 0 \\ \cdots & 1 & \cdots & 1 & 1 \\ \cdots & 0 & \cdots & \alpha\nu_i & -\alpha\nu_i  \end{bmatrix}
$$

where $\alpha$ is the characteristic length used to unify the units and $\nu_i$ is the torsional friction coefficient.

This polyhedral approximation to the friction cone allows us to efficiently represent
the friction cone as a set of linear inequalities. To see this, we first note that adjacent
generators span the faces of the polyhedral cone. Thus, by taking their cross-products, we get
the surface normals to each face. By computing the dot product of the surface normals with the frictional
force, we can check whether the force is in the interior or exterior of the cone. To formalize this idea,
we can write:

$$
\mathrm{F}_i \mathbf{f}_{c,i} \geq 0
$$

where $\mathrm{F}_i$ is a matrix whose rows are composed of the normals (scaled to unit length) to the
faces formed by two adjacent generators of the approximate cone. E.g., for the
hard finger contact:

$$
j^{th} \quad \text{row of} \quad  \mathrm{F}_i =  \frac{(\mathbf{s}_{i,j} \times \mathbf{s}_{i,j+1})^T}{\lVert \mathbf{s}_{i,j} \times \mathbf{s}_{i,j+1} \rVert}
$$

where $\times$ is the cross-product and the last generator is paired with the first (i.e., $$\mathbf{s}_{i,n_g+1} = \mathbf{s}_{i,1}$$).

The intuitive interpretation of the inequalities is that we require the reaction
force to be in the interior of the space created by the intersection of the set of
half spaces making up the sides of the friction cone. We can compose the set of all contact and
their reaction forces in the compact form:

$$
\mathrm{F} \mathbf{f}_{c} \geq 0
$$

where:

$$
\mathrm{F} = \text{BlockDiag}(\mathrm{F}_1, \ldots, \mathrm{F}_N)
$$

We are now ready to test for force closure. Our procedure is as follows:

**First:** Compute the rank of $\mathrm{G}$:

1. if the rank is 3 in the planar case or 6 in the 3D case, continue;
2. else, force closure is not possible

**Second:** Solve the frictional force closure linear program (LP2):

$$
\begin{aligned}
    \textbf{LP2:} \quad \quad &  \text{maximize} \quad \quad & d &  \\
    & \text{s.t.}  & \mathrm{G} \mathbf{f}_c &= 0 \\
    &  & \mathrm{F} \mathbf{f}_c - \mathbf{1}d &\geq 0 \\
    &  & d & \geq 0 \\
    &  & \mathbf{e}^T \mathbf{f}_c &\leq N
\end{aligned}
$$

where the optimal value $$d^*$$ is a measure of the distance between the contact
force and the boundary of the friction cone. The larger this value, the more stable
the grasp.

If $d^*=0$ then force closure is **not** possible. Here we define:

$$
\mathbf{e}_i = [0 \; 0 \; 1]^T \; \text{(hard finger)} \quad \text{or} \quad \mathbf{e}_i = [0 \; 0 \; 1 \; 0]^T \; \text{(soft finger)}
$$

and:

$$
\mathbf{e}=[\mathbf{e}_1^T, \ldots, \mathbf{e}_N^T]^T
$$

where these vectors are responsible for picking out the normal component of the contact
force for each contact.

**Third:** Solve the check for $$\mathcal{N}(\mathrm{G}) \cap \mathcal{N}(\mathrm{J}_f^T)=\{ \mathbf{0} \}$$ with LP3:

$$
\begin{aligned}
    \textbf{LP3:} \quad \quad &  \text{maximize} \quad \quad & d &  \\
    & \text{s.t.}  & \mathrm{G} \mathbf{f}_c  &= 0 \\
    &              & \mathrm{J}_f^T\mathbf{f}_c  & = 0 \\
    &  & \mathrm{E} \mathbf{f}_c - \mathbf{1}d &\geq 0 \\
    &  & d & \geq 0 \\
    &  & \mathbf{e}^T \mathbf{f}_c &\leq N
\end{aligned}
$$

where:

$$
\mathrm{E}=\text{BlockDiag}(\mathbf{e}_1^T, \ldots, \mathbf{e}_N^T)
$$

If $d^*=0$ then force closure exists. Strictly speaking, LP3 only looks for shared elements where every contact has a positive
normal force. The exact check is to stack $\mathrm{G}$ and $\mathrm{J}_f^T$ on top of each other: the two null spaces only share the zero
vector iff the rank of the stacked matrix is equal to its number of columns.

The polyhedral approximation to the friction cone is exact for the planar case, since a cone in the plane only has two edges. In the coordinates $(f_t, f_n)$, unit vectors along the two edges are:

$$
\mathbf{s}_{i,1} = \frac{1}{\sqrt{1+\mu_i^2}} \begin{bmatrix} \mu_i \\ 1 \end{bmatrix}, \quad \quad \mathbf{s}_{i,2} = \frac{1}{\sqrt{1+\mu_i^2}} \begin{bmatrix} -\mu_i \\ 1 \end{bmatrix}
$$

To get the normals, we rotate the first one counterclockwise by $90^\circ$ and the second one clockwise by $90^\circ$ so that both of them point into the cone. These are the rows of $$\mathrm{F}_i$$:

$$
\mathrm{F}_i = \frac{1}{\sqrt{1+\mu^2_i}} \begin{bmatrix} -1 & \mu_i \\ 1 & \mu_i \end{bmatrix}
$$

You can check that $$\mathrm{F}_i \mathbf{f}_{c,i} \geq 0$$ is the same as $$\lvert f_t \rvert \leq \mu_i f_n$$, as it should be. Note that $$\mu_i$$ has an index since every contact can have its own coefficient of friction.

### Worked Example: The Pinch Grasp

Let's put everything together for the pinch grasp in Fig. 11. The object has a width of $2w$ and both fingers make contact at a height $h$ above the COM.

<figure>
<p align="center">
  <img src="figures/grasp-example.png" style="width: 35vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 11:</b> A planar pinch grasp with the contact frames and lever arms.
</figcaption>
</figure>

_Step 1: The grasp matrix._ In the object frame, the contact frames and lever arms are:

$$
\mathbf{n}_1 = \begin{bmatrix} 1 \\ 0 \end{bmatrix}, \quad \mathbf{t}_1 = \begin{bmatrix} 0 \\ -1 \end{bmatrix}, \quad \mathbf{r}_1 = \begin{bmatrix} -w \\ h \end{bmatrix},
\quad \quad
\mathbf{n}_2 = \begin{bmatrix} -1 \\ 0 \end{bmatrix}, \quad \mathbf{t}_2 = \begin{bmatrix} 0 \\ 1 \end{bmatrix}, \quad \mathbf{r}_2 = \begin{bmatrix} w \\ h \end{bmatrix}
$$

The contact Jacobian of each finger has $\mathbf{t}$ and $\mathbf{n}$ as its columns, and the torques $\mathbf{r} \times \mathbf{t}$ and $\mathbf{r} \times \mathbf{n}$ in its last row. For the first finger, $$\mathbf{r}_1 \times \mathbf{t}_1 = (-w)(-1) - (h)(0) = w$$ and $$\mathbf{r}_1 \times \mathbf{n}_1 = (-w)(0) - (h)(1) = -h$$. Doing the same for the second finger and placing the two next to each other gives:

$$
\mathrm{G} = \begin{bmatrix} \mathrm{J}_{c,1} & \mathrm{J}_{c,2} \end{bmatrix} = \begin{bmatrix} 0 & 1 & 0 & -1 \\ -1 & 0 & 1 & 0 \\ w & -h & w & h \end{bmatrix}
$$

_Step 2: Form closure?_ The columns for the two normals are $(1, 0, -h)$ and $(-1, 0, h)$. One is the negative of the other so $$\mathrm{G}_n$$ has rank 1, and not 3. The grasp is not in form closure.

_Step 3: Frictional force closure?_ The rank of $\mathrm{G}$ is 3, which is what we need. For the internal forces, we look for $$\mathrm{G} \mathbf{f}_c = 0$$. The first row says that the two normal forces are equal, the second row says that the two tangential forces are equal, and the third row then says that the tangential forces are zero. So, the only internal force is the squeeze,
$$\mathbf{f}_{c} = (0, f, 0, f)$$, and it points along the axis of both friction cones. This is in the interior of the cones for _any_ $\mu > 0$, and we have frictional force closure!

_Step 4: How good is it?_ In LP2, the total normal force is limited to $N = 2$, so the best we can do is $f = 1$. The distance to the edge of the friction cone is then:

$$
d^* = \frac{\mu}{\sqrt{1 + \mu^2}} = \sin \left( \tan^{-1} \mu \right)
$$

For $\mu = 0.5$, this is 0.45. Notice that neither $w$ nor $h$ appear in $$d^*$$, even though it would certainly be a bad idea to grasp a long object by its tip. This is a good reminder that $$d^*$$ is a crude measure. It tells us how far the squeeze is from slipping, but not how much torque we can resist.

## Antipodal Grasps and Parallel Jaw Grippers

Perhaps the most commonly used grippers in industry are simple two fingered parallel jaw
grippers. Fig. 1 of [Planar Pushing](pushing.md) shows one such example (the ABB Yumi end-effector). The popularity
of this design is due to its simplicity in design (leading to highly reliable mechanisms that can perform
hundreds of thousands of grasps if treated well) and control (a simple single degree of freedom linear stage).

Given the popularity of this type of gripper, here we'll discuss a unique form of grasp analysis that is
particularly well-suited for parallel jaw grippers: Antipodal grasps. A grasp is an "antipodal" grasp
iff the line connecting the contact points lies inside both friction cones. In Fig. 12a, $C_1$ and $C_2$ make an antipodal grasp. The pair $C_3$ and $C_2$ does not: $C_3$ has very little friction, and the line is inside of the cone at $C_2$ but outside of the cone at $C_3$.

Why does this work? The fingers can squeeze along the line connecting the two contacts. The two forces are equal and opposite and they act along the same line, so they produce neither a net force nor a net torque. This is an internal force, and it is inside of both friction cones. That is precisely our condition for force closure, and we didn't have to solve a linear program to check it.

<figure>
<p align="center">
  <img src="figures/grasp-antipodal.png" style="width: 65vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 12:</b> (a) $C_1$ and $C_2$ are antipodal, $C_3$ and $C_2$ are not. (b) With low friction, the line between the contacts is outside of both cones and we cannot hold the disk. (c) The same contacts are antipodal with high friction.
</figcaption>
</figure>

**A good knowledge of $\mu$ is necessary.** Consider the disk in Fig. 12b, grasped at two points that are $45^\circ$ below the horizontal through its center. The normals point to the center of the disk, so there is an angle of $45^\circ$ between the normals and the line connecting the contacts. The grasp is only antipodal if the friction cone is wider than this,
$\tan^{-1} \mu > 45^\circ$, or $\mu > 1$. If you squeeze a wet disk like this it will shoot up and out of your fingers, but you can hold on to it if your fingers are made of rubber. It is exactly the same grasp geometrically, and $\mu$ makes all the difference.

Antipodal grasps are a special
type of force closure that are particularly amenable to parallel jaw grippers. We do note that in 3D it is impossible
to get antipodal force closure for hard fingers unless there are more than two points of contact, since nothing resists a torque about
the line connecting the two contacts. In industrial applications,
it is common to look for antipodal grasp affordances from visual feedback. We will investigate this approach more in
our Perception for Manipulation section. For anthropomorphic hands with 3 to 5 fingers and several joints per finger, there are many more ways to hold an object and we default to the general force closure test.

People choose between many different types of grasps too. We pick up a coin with a pinch, hold a hammer with the entire hand, and carry a suitcase by hooking our fingers under the handle. If you are interested in how these are organized, take a look at the grasp taxonomies by [Cutkosky (1989)](../references.md#cutkosky1989) and [Feix et al. (2016)](../references.md#feix2016).

## Beyond Static Grasps

We've made good progress, but let's be honest about what we left out. Classical grasp analysis takes a snapshot of a hand and an object and asks if it is stable. There are at least three limitations to this point of view:

**The object and the fingers are static.** We only asked if the grasp holds, not how we got there or what we can do from there. People reposition objects in their hands all the time. Robots can too: hands that move at very high speed can [catch objects in flight](../references.md#kim2014), and [OpenAI et al. (2018)](../references.md#openai2018) used reinforcement learning to reorient a block using a
humanlike hand, and later to [solve a Rubik's cube](../references.md#openai2019). We'll return to these in [Reinforcement Learning](../learning/reinforcement-learning.md).

**The environment plays no role.** A coin on a table is very difficult to pinch. Most of us would slide it to the edge of the table, or push down on one side of it so that the other side lifts up. The table is helping us! [Eppner et al. (2015)](../references.md#eppner2015) show that people do this constantly and that robots benefit from doing the same. In a similar spirit,
[Chavan-Dafle et al. (2014)](../references.md#chavandafle2014) use gravity, inertia, and contact with the environment to move an object within a very simple gripper, and call this _extrinsic dexterity_. The gripper doesn't need to be dexterous if the world can help. [Chavan-Dafle et al. (2019)](../references.md#chavandafle2019) push a grasped object against the environment, and plan this using the same motion cones that
we'll derive for [pushing](pushing.md).

**A grasp is a means to an end.** We've treated the grasp as the goal. For a robot that sorts packages, it may be faster to throw the object than to place it, and then we'd choose our grasp accordingly ([Zeng et al., 2019](../references.md#zeng2019)). If the object is surrounded by clutter, then we may need to push it first in order to grasp it ([Zeng et al., 2018](../references.md#zeng2018)).

This last point is a good place to continue. What can we do with an object if we can't grasp it at all? This takes us to [Planar Pushing](pushing.md).
