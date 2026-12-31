---
layout: default
title: Planar Pushing
math: true
---

# Planar Pushing

In the [Dynamic Frictional Interactions](dynamic-interactions.md) section, we cover a dynamics analysis of rigid-bodies undergoing
frictional interaction. In this section, we cover another important type of rigid
body frictional interaction where acceleration does not play an important role -- the quasi-static
regime. The intuition behind this regime is that motion is allowed but slowly enough such that
acceleration terms such as inertial, centrifugal, and Coriolis are negligible. This assumption
significantly simplifies the equations of motion and holds for many types of
manipulation behaviors such as grasping and insertion.

Here, we focus on pushing, an important manipulation primitive, as a canonical example of a behavior
that is well approximated by the quasi-static assumption. See Fig. 1 for an
example of this manipulation primitive. A key insight here is that if we stop pushing the object,
it will stop moving because of negligible acceleration. We note that pushing can also be studied under
the dynamics formulation; however, most pushing interactions are relatively slow and are well
approximated by quasi-statics.

<figure>
<p align="center">
  <img src="figures/yummi-push.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Illustrative example of planar pushing with a robot and a Jenga block.
</figcaption>
</figure>

The quasi-static assumption in planar pushing has a long and rich history and we point the
interested reader to some of the seminal work
by Mason ([1986a](../references.md#mason1986a), [1986b](../references.md#mason1986b)), [Goyal et al. (1991)](../references.md#goyal1991),
[Lynch (1992)](../references.md#lynch1992mechanics), [Lynch and Mason (1996)](../references.md#lynch1996stable),
[Lynch (1996)](../references.md#lynch1996thesis), and [Howe and Cutkosky (1996)](../references.md#howe1996),
among many, for further details.

## The Quasi-Static Assumption

Recall that the dynamic equations of motion can be written as:

$$
\mathrm{M}(\mathbf{q})\dot{\mathbf{v}} + \mathbf{c}(\mathbf{q}, \mathbf{v}) + \mathbf{g}(\mathbf{q}) = \mathbf{f}_{e} + \mathbf{f}_c
$$

where the two terms on the right hand side denote the external and contact forces. Under our
quasi-static assumption we may simplify this expression to:

$$
\mathbf{g}(\mathbf{q}) = \mathbf{f}_{e} + \mathbf{f}_c(\dot{\mathbf{q}})
$$

where we have neglected the inertial, centrifugal, and Coriolis acceleration terms. We write
$\mathbf{f}_c(\dot{\mathbf{q}})$ because the frictional forces depend on the direction of motion. The net
change in configuration of the object is determined by the balance between external and contact forces.
Intuitively, if you move something, then let it go, it stops moving, i.e. motion is possible but propensity
for motion is not. **An important interpretation of the quasi-static assumption is that the change in
configuration and the net applied forces must be consistent. We think less of force as causing a change
in configuration and more as the change in configuration being consistent with the applied and reaction forces.**

Examples of tasks that are common in manipulation for which this assumption holds include grasping,
pushing, and peg insertion. These tasks are typically executed slowly enough such that
acceleration terms can safely be neglected.

Let's be clear about what we know and what we don't. We are given the external force $$\mathbf{f}_e$$ (the push of the robot) and gravity $\mathbf{g}$. We don't know how the object moves, $\dot{\mathbf{q}}$, nor the friction from the table, $$\mathbf{f}_c$$. So the question that we'll answer in this section is: **given $$\mathbf{f}_e$$ and $\mathbf{g}$, find a pair of $\dot{\mathbf{q}}$ and
$$\mathbf{f}_c$$ that are consistent with each other.** For planar pushing, gravity points into the table and does not have a component in the plane of motion. Its only role is to press the object into the table and create friction.

There is also a middle ground between quasi-static and dynamic, where we keep the acceleration within a time-step but assume that the object comes to a rest at the end of each step. This is called _quasi-dynamic_ and we'll use it to [plan for pivoting](../planning-controls/contact-planning.md#rigid-body-quasi-dynamic-equations-of-motion).

## Single Finger Pushing

Consider the task depicted in the left panel of Fig. 2. The objective is
to move the object from point A to point B. One effective method of executing this task is to
push the object along the trajectory connecting these two points.

Why would we want to push? Why not pick up the object and be done with it? Here are some good reasons:

- **The object is too big, too heavy, or too awkward to grasp.** You can push a refrigerator but I wouldn't recommend trying to lift it.
- **Obstacles are in the way,** or the object is out of reach for a grasp.
- **The hand can be very simple.** A single finger, a flat plate, or the side of the gripper will do.
- **It can be faster.** There is no need to stop, close the fingers, and lift.
- **It can be safer.** The object never leaves the table so it cannot be dropped.

In this section, we're going to assume that the robot is only able to push the object with one finger.
From the perspective of the object, there are two external forces: The first is the force applied
by the robot through the finger (frictional single point contact), and the second is the frictional
force from the contact between the object and the ground. The key observation here is that the frictional
force exerted by the ground is of a different nature than the point contacts we've studied so far.

To handle this nuance, we will discuss a useful mathematical tool, referred to as the Limit
Surface (LS). We make the following assumptions:

- **All bodies are rigid and Coulomb friction holds.** The coefficient of friction is the same everywhere on the table, in every direction, and it doesn't change over time.
- **Uniform pressure distribution.** Every point under the object carries the same share of the weight.
- **Gravity is orthogonal to the plane of motion.** We are not pushing uphill.
- **Quasi-static.** We push slowly enough to neglect inertia.

We also note that
for the object to move it must slide across the surface; however, the contact between the finger
and the block may stick or slide.

## The Limit Surface and its Ellipsoidal Approximation

In this section, our objective is to find a mapping between the robot push action and the
resulting object motion. From our quasi-static assumption, we know that the resultant motion
of the object is due to the balance between the external force applied by the robot and the ground
friction force. Here, we derive the Limit Surface (LS), a useful mathematical abstraction that
we will use to relate robot action and motion to the resulting object motion by solving for this
balance. Our derivation follows the work of [Lynch et al. (1992)](../references.md#lynch1992manipulation) and [Howe and Cutkosky (1996)](../references.md#howe1996)
closely and we refer the interested reader to these excellent texts for further details.

<figure>
<p align="center">
  <img src="figures/chapter-1-slider.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Pusher-slider system with initial and goal configurations. Here we
  see that the friction force at any point on the "support surface"
  opposes the direction of motion at that point. This is due to the principle
  of Maximal Dissipation -- see <a href="../references.html#goyal1991">Goyal et al. (1991)</a> for more details.
</figcaption>
</figure>

Let's start with a single point. If a point mass slides on the table with a velocity $\mathbf{v}$, then friction pushes back with a force of magnitude $\mu m g$ in the opposite direction. We can write this as three pieces:

$$
\mathbf{f}_c = \underbrace{-}_{\text{opposes}} \; \underbrace{\mu m g}_{\text{magnitude}} \; \underbrace{\frac{\mathbf{v}}{\lvert \mathbf{v} \rvert}}_{\text{direction}}
$$

Now think of the object as being made of many tiny patches with area $dA$. Each patch carries its own small share of the weight, which is the pressure times the area, $p \, dA$. So, it pushes back with a tiny force:

$$
d\mathbf{f}_c = - \mu \, p \, dA \, \frac{\mathbf{v}(\mathbf{x})}{\lvert \mathbf{v}(\mathbf{x}) \rvert}
$$

The one thing that makes this interesting is that every patch moves in a different direction. If the object rotates, then a patch on one side of it may be moving up while a patch on the other side is moving down. This is shown in Fig. 3. You'll notice that all of the friction forces have the same length, no matter how fast each patch is moving. All we have to do is to add them up.

<figure>
<p align="center">
  <img src="figures/pushing-patch.png" style="width: 65vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> (a) An object that moves to the right while turning counterclockwise. The black dot is the center of rotation. (b) Friction at each point opposes the velocity, and it has the same magnitude everywhere. (c) A slice through the exact limit surface of a square and through its
  ellipsoidal approximation.
</figcaption>
</figure>

Consider Fig. 2. As the robot pushes the object, every point on the
support surface (interface between the object and the surface it is moving on)
resists the resulting motion due to Coulomb friction. The limit surface is the sum
of all these forces on the support surface. It is the analog of the friction cone for
a patch contact. We may write this sum as:

$$
\begin{aligned}
    \mathbf{f}_c & = - \int_{S} \frac{\mathbf{v}(\mathbf{x})}{|\mathbf{v}(\mathbf{x})|} \; \mu p \;  dA = - \int_{S} \hat{\mathbf{v}}(\mathbf{x}) \; \mu p \;  dA \\
    \tau_c & = - \int_{S} \mathbf{x} \times \frac{\mathbf{v}(\mathbf{x})}{|\mathbf{v}(\mathbf{x})|} \; \mu p \;  dA = - \int_{S} \mathbf{x} \times \hat{\mathbf{v}}(\mathbf{x}) \; \mu p \;  dA
\end{aligned}
$$

where $\mathbf{v}$ denotes the velocity at point $\mathbf{x}$ on the support surface, $\mu$ is
the coefficient of friction, and $p$ is the pressure at point $\mathbf{x}$ (here a constant
because of our uniform pressure distribution assumption). The negative sign is because friction opposes the motion. We can calculate $\mathbf{v}(\mathbf{x})$
using rigid-body mechanics as:

$$
\mathbf{v}(\mathbf{x}) = \begin{bmatrix} v_x - \omega y \\ v_y + \omega x \end{bmatrix}
$$

The rotation adds a velocity of magnitude $\omega \lvert \mathbf{x} \rvert$ that is perpendicular to the line from the COM to the point. Rotating $(x, y)$ by $90^\circ$ gives $(-y, x)$, and this is where the two terms with $\omega$ come from.
Here, $\dot{\mathbf{q}} = \mathbf{v} = (v_x, v_y, \omega)^T$ is the velocity vector of the
object and $\mathbf{x} = (x,y)^T$ is the coordinate of every point on the surface relative to
the center of mass. This function defines the Limit Surface and maps the unit velocity vector
of the object to the reaction force from the support. Under the relatively easy to satisfy
assumption that the pressure at every point on the support surface is finite, this function
is smooth and strictly convex (one-to-one). If we solve for every unit velocity vector of
the object, we have a surface (the Limit Surface) defined in force-torque space (wrench space)
that maps every possible motion of the object to its corresponding frictional reaction force.
Fig. 4 shows this mapping. We start from the sphere of all unit velocities on the left, and each one of them lands on one point of the limit surface on the right. Since $\mu$ and $p$ are constants, we can take them out of the integral. This means that the _shape_ of the limit surface only depends on the shape of the object, while friction and weight only change
its _size_.

<figure>
<p align="center">
  <img src="figures/pushing-mapping.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> The limit surface of a square, computed by integrating over the support surface. Each unit velocity on the left is mapped to a force and torque on the right (here, the force that the object applies to the support). The velocity is the normal to the limit surface at that point.
</figcaption>
</figure>

Fig. 5 illustrates an ellipsoidal LS. [Goyal et al. (1991)](../references.md#goyal1991) show that the unit
vector $\hat{\mathbf{v}}$ is orthogonal to the Limit Surface. Intuitively, we are integrating
over a gradient field $\hat{\mathbf{v}}$ to derive the surface, so the field must be orthogonal
to the surface at all points.

<figure>
<p align="center">
  <img src="figures/chapter-1-ls.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 5:</b> Ellipsoidal Limit Surface. Here, $\mathbf{f}_c$ is drawn as the force that the object applies to
  the support, which is equal and opposite to the friction force that the object feels.
</figcaption>
</figure>

To recap, if the object moves we can calculate the resistive frictional force using the LS --
the reaction force lies on the boundary of the limit surface (similar to the point contact case
where the force would lie on the boundary of the friction cone). The object motion is orthogonal
to the surface of the LS. Further, if the net external force does not exceed the friction force for
any choice of object motion, then the object does not move -- the reaction force is in the interior of the LS.

It is only possible to solve for the limit surface in closed form for very few geometries.
This complicates its use for controls and planning. To alleviate this
challenge [Howe and Cutkosky (1996)](../references.md#howe1996) and [Lynch et al. (1992)](../references.md#lynch1992manipulation)
proposed an ellipsoidal
approximation to the surface that can easily be constructed. [Lynch et al. (1992)](../references.md#lynch1992manipulation)
propose the following three steps to construct the ellipsoidal approximation of the LS:

- Calculate the maximum torsional friction that the surface can resist using

$$
\tau_{max} = \mu p \int_{S} |\mathbf{x}| \; dA
$$

- Calculate the maximum linear frictional force that the surface can resist using:

$$
f_{max} = \mu |\mathbf{f}_n|
$$

where $|\mathbf{f}_n|$ denotes the normal force.
- The approximate ellipsoidal surface is given by:

$$
\left( \frac{f_x}{f_{max}}\right)^2 + \left( \frac{f_y}{f_{max}}\right)^2 + \left( \frac{\tau}{\tau_{max}}\right)^2 = 1
$$

[Howe and Cutkosky (1996)](../references.md#howe1996) show that this approximation is close to
the analytical solution in a variety of empirical experiments. An important note
to be made is that the LS is scaled by the coefficient of friction, it grows
as $\mu$ increases.

We can check this ourselves too. Fig. 3c compares the exact limit surface of a square with the ellipsoid. The two agree when the object only translates or only rotates, and the ellipsoid is only about 7% too large in between. This is a small error compared to how well we typically know the coefficient of friction!

#### Where Do the Two Numbers Come From?

The ellipsoid is entirely defined by $$f_{max}$$ and $$\tau_{max}$$. There are two ways to find them:

1. **By experiment.** Push the object through its COM so that it only translates, and record the force at which it starts to slide. This is $$f_{max}$$. Then twist the object in place, and record the torque at which it starts to rotate. This is $$\tau_{max}$$. We never need to know the friction, the mass, or the shape.
2. **By calculation.** For an object resting on a flat table the normal force is its weight, so $$f_{max} = \mu m g$$. For the torque, we divide and multiply the integral by the area of the support surface, and note that the pressure times the area is the weight:

$$
\tau_{max} = \mu m g \, R, \quad \quad R = \frac{1}{\text{area}(S)} \int_S \lvert \mathbf{x} \rvert \, dA
$$

where $R$ is the average distance between the COM and the points on the support surface. For a disk with radius $r$ this is $R = \frac{2}{3} r$, and for a square with sides of length $a$ it is $R \approx 0.38 \, a$. If all you have is a rough idea of the shape, then 0.6 times the distance from the center to the farthest corner is a reasonable guess (it is exactly $2/3$ for the disk and about 0.54 for the square). The coefficient of friction is either measured, estimated, or guessed.

Something nice happens when we take the ratio of the two:

$$
c = \frac{\tau_{max}}{f_{max}} = R
$$

The friction and the mass cancel! We'll see shortly that when the finger sticks to the object, the motion of the object only depends on $c$ and not on the two numbers separately. **As long as the finger doesn't slip, a heavy object moves in the same way as a light one, and a slippery table gives the same motion as a rough one.** The robot has to push harder, but the object ends up in the same place.
This is one of the reasons why pushing works so well in practice.

## Equations of Motion

So far we have studied the effects of frictional forces and object motion.
We have yet to relate the robot action to the object motion. In this section, we
develop procedures to relate robot actions to resulting object motion under two
scenarios: first, the robot is able to impart forces to the object directly (force-controlled);
and second, the robot is position controlled and can only impart displacements. In both scenarios,
we assume that the robot moves slowly enough such that the quasi-static assumption holds (no accelerations).

---

**Force-control:** Given an external force $\mathbf{f}_e = (f_x, f_y)$ applied at contact point $\mathbf{x}_c = (x_c, y_c)$, both
expressed in the object frame:

_Step 1:_ Compute the effect of the external force at the COM. We can use the Jacobian
we derived in [Preliminaries](preliminaries.md) to map the force at the point of contact between the robot and object:

$$
\mathbf{w}_e = \mathrm{J}^T \mathbf{f}_e = \begin{bmatrix} 1 & 0 \\ 0 & 1 \\ -y_c & x_c \end{bmatrix} \begin{bmatrix} f_x \\ f_y \end{bmatrix} = \begin{bmatrix} f_x \\ f_y \\ \tau \end{bmatrix}
$$

_Step 2:_ This force is equal and opposite to the reaction force applied by the support surface:

$$
\mathbf{w}_e = - \mathbf{w}_c
$$

where $$\mathbf{w}_c = (\mathbf{f}_c, \tau_c)$$. So we find the corresponding point on the limit surface. Note that only the direction of
$$\mathbf{w}_e$$ matters here, its magnitude is set by the limit surface. This is the quasi-static assumption at work: the robot applies a force that is _just large enough_ to make the object slide without accelerating it. If we pushed any harder, then the object would accelerate. If we pushed any softer, then it wouldn't move at all.

_Step 3:_ Compute the normal to the LS at $$\mathbf{w}_e$$, denoted as $\hat{\mathbf{v}}$. For the ellipsoidal approximation, this is the
(normalized) gradient of the ellipsoid:

$$
\hat{\mathbf{v}} \propto \begin{bmatrix} \frac{f_x}{f_{max}^2} & \frac{f_y}{f_{max}^2} & \frac{\tau}{\tau_{max}^2} \end{bmatrix}^T
$$

and update the configuration of the object according to:

$$
\mathbf{q}_{t+1} = \mathbf{q}_{t} + h \mathrm{R}(\theta_t) \hat{\mathbf{v}}, \quad \quad \mathrm{R}(\theta_t) = \begin{bmatrix} \cos\theta_t & -\sin\theta_t & 0 \\ \sin\theta_t & \cos\theta_t & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

where $h$ denotes the step size and $\mathrm{R}(\theta_t)$ rotates the object velocity from the object frame to the world frame. The smaller
the value of $h$, the better the approximation.

---

**Position-control:** The central challenge in predicting the motion of the
object due to changes in position of the robot (rather than force applied by the robot)
is to project the robot motion into the force domain. [Mason (1986a)](../references.md#mason1986a) developed
a principled approach for planar pushing using the notion of _motion cones_
which [Lynch et al. (1992)](../references.md#lynch1992manipulation) applied to the ellipsoidal approximation of the LS.
Here, we follow this approach:

Before we get to the equations, here is the recipe in words:

1. Draw the friction cone at the point of contact.
2. Project it to the wrench space of the object.
3. Find where it intersects the limit surface.
4. The normals to the limit surface at the two ends of this intersection are the object velocities $$\hat{\mathbf{v}}_l$$ and $$\hat{\mathbf{v}}_r$$, and they define the motion cone.
5. If the velocity of the pusher is inside of the motion cone, the finger and object stick together. If it is outside, then the object moves along the edge of the cone and the finger slips. The slip is the _residual_, i.e. what is left over after we project the velocity of the pusher onto the motion cone.

Let's go through this step by step.

_Step 1:_ Denote the point of contact in the object frame as $$\mathbf{x}_c = (x_c, y_c)$$,
 the robot pusher velocity as $$\mathbf{v}_p = (v_{p,x}, v_{p,y})$$, and the object velocity
 at the point as $$\mathbf{v}_o = (v_{o,x}, v_{o,y})$$ as illustrated in
Fig. 7.

_Step 2:_ Compute the unit velocities $$\hat{\mathbf{v}}_l = (v_{l,x},v_{l,y},\omega_l)$$
and $$\hat{\mathbf{v}}_r= (v_{r,x},v_{r,y},\omega_r)$$ resulting from forces at the
  left and right extremes of the friction cone. The corresponding velocities at the contact point are
  $$\hat{\mathbf{v}}_{c,l} = (v_{l,x} - y_c \omega_l, v_{l,y} + x_c \omega_l)$$
  and $$\hat{\mathbf{v}}_{c,r} = (v_{r,x} - y_c \omega_r, v_{r,y} + x_c \omega_r)$$. These
  two vectors define the _motion cone_ ([Mason, 1986a](../references.md#mason1986a)). Any force applied at the point
  of contact within the friction cone results in a velocity that is within the motion cone, i.e. it
  can be written as the positive sum of $$\hat{\mathbf{v}}_{c,r}$$ and $$\hat{\mathbf{v}}_{c,l}$$.

_Step 3:_ If the pusher velocity is within the motion cone, then the contact is sticking
and $\mathbf{v}_o = \mathbf{v}_p$. If the pusher velocity is to the left (right) of the motion cone,
then the pusher slides on the object to the left (right).

_Step 4:_ If the contact is sticking, we know that $\mathbf{v}_o = \mathbf{v}_p$. Since the
applied force $\mathbf{f}_e = (f_x, f_y)$ must pass through the point of contact and $\tau=\mathbf{x}_c \times \mathbf{f}_e$, we may write:

$$
\begin{aligned}
    v_x &= v_{p,x} + \omega y_c \\
    v_y &= v_{p,y} - \omega x_c \\
    \tau &= x_c f_y - y_c f_x
\end{aligned}
$$

Given that $\mathbf{v}$ is orthogonal to the limit surface at $$\mathbf{w}_e$$ (see the gradient of the ellipsoid above), we may write:

$$
\begin{aligned}
    \frac{v_x}{\omega} & = \left( \frac{\tau_{max}}{f_{max}}  \right)^2 \frac{f_x}{\tau} = c^2 \frac{f_x}{\tau} \\
    \frac{v_y}{\omega} & = \left( \frac{\tau_{max}}{f_{max}}  \right)^2 \frac{f_y}{\tau} = c^2 \frac{f_y}{\tau}
\end{aligned}
$$

where $c = \tau_{max}/f_{max}$, and solving for the object velocity we have:

$$
\begin{aligned}
    v_x & = \frac{(c^2 + x_c^2)v_{p,x}+x_c y_c v_{p,y}}{c^2 + x_c^2 + y_c^2} \\
    v_y & = \frac{x_c y_c v_{p,x}+ (c^2 + y_c^2) v_{p,y}}{c^2 + x_c^2 + y_c^2} \\
    \omega & = \frac{x_c v_y - y_c v_x}{c^2}
\end{aligned}
$$

_Step 5_: If the contact is sliding, i.e. when $$\mathbf{v}_p$$ is outside the motion cone,
then the contact is slipping and $\mathbf{v}_o$ lies on the boundary of the motion cone.
The slipping velocity $$\mathbf{v}_{slip}$$ (in the plane of contact) satisfies:

$$
\mathbf{v}_o + \mathbf{v}_{slip} = \mathbf{v}_p
$$

as shown in Fig. 6. To calculate the velocity of the object,
we project the velocity of the pusher onto the boundary of the motion cone. Let's assume
the sliding is to the right (same process holds for the left):

$$
\mathbf{v}_o = \frac{\mathbf{v}^T_p \hat{\mathbf{n}}}{\hat{\mathbf{v}}^T_{c,r} \hat{\mathbf{n}}} \hat{\mathbf{v}}_{c,r} = \kappa \hat{\mathbf{v}}_{c,r}
$$

where $\hat{\mathbf{n}}$ is the contact normal. The object velocity at the COM is scaled by the same amount: $\mathbf{v} = (v_x, v_y, \omega)^T = \kappa \hat{\mathbf{v}}_r$.

<figure>
<p align="center">
  <img src="figures/chapter-1-planar-pushing-lynch.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 6:</b> Contact between robot and object is slipping. The resulting
  velocities are shown. Here, $\mathbf{v}_r$ and $\mathbf{v}_l$ are $\hat{\mathbf{v}}_{c,r}$ and $\hat{\mathbf{v}}_{c,l}$
  in our notation. This image is from <a href="../references.html#lynch1992manipulation">Lynch et al. (1992)</a>.
</figcaption>
</figure>

_Step 6:_ Update the configuration of the object according to:

$$
\mathbf{q}_{t+1} = \mathbf{q}_{t} + h \mathrm{R}(\theta_t) \mathbf{v}
$$

where $\mathbf{v} = (v_x, v_y, \omega)^T$ is the object velocity from Step 4 (sticking) or Step 5 (sliding), and $h$ denotes the step size.
The smaller the value of $h$, the better the approximation.

---

We can use this procedure to compute the next state of the object, given the motion
of the robot pushing it. To provide additional insight into the mechanics, we will
study the equations of motion from a geometric perspective.

<figure>
<p align="center">
  <img src="figures/chapter-1-slider-single-finger.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 7:</b> Single finger planar pushing. Left panel shows the friction cone, corresponding
  motion cone, and object/pusher velocities. The object velocity $\mathbf{v}_o$ is drawn at the COM for clarity, but it is the velocity of the object at the point of contact. Right panel shows the geometric interpretation of
  the motion mechanics.
</figcaption>
</figure>

Consider Fig. 7. The right panel shows the geometry
of the interaction. Let's place ourselves at the object frame, the limit surface
defines the set of all possible friction forces that the surface can apply to the
object due to sliding. We know that if the object slides, the force the object feels
lies on the limit surface and the unit vector orthogonal to this point defines the
direction of motion of the object. When the robot pushes the object, it is only
allowed to apply a force inside of the friction cone. We can project the friction
cone to the wrench space to get the friction wrench cone. We know that the set of forces
the robot can apply to the object has to lie inside or on the boundary of the wrench cone.
The intersection of the wrench cone and the limit surface defines the force balance
between the set of forces that the robot can apply to the object through frictional
interaction and the set of forces the surface applies to the object due to sliding
friction. The set of vectors orthogonal to the limit surface along this intersection is the set of object motions
that the robot can induce. This set is a cone. In the interior of this cone,
the interaction between the robot and the object is sticking, and sliding when on the
boundary of the cone.

Note that $\hat{\mathbf{v}}_r$ and $\hat{\mathbf{v}}_l$ are the unit vectors of object
motion in the object frame. We can project them to the contact point using the Jacobian:

$$
\begin{aligned}
    \hat{\mathbf{v}}_{c,r} & = \mathrm{J} \hat{\mathbf{v}}_r \\
    \hat{\mathbf{v}}_{c,l} & = \mathrm{J} \hat{\mathbf{v}}_l
\end{aligned}
$$

If the pusher velocity is in the interior of the cone generated by $$\hat{\mathbf{v}}_{c,r}$$
 and $$\hat{\mathbf{v}}_{c,l}$$, then the interaction is sticking, else it is sliding. If the
 interaction is sticking then $$\mathbf{v}_o = \mathbf{v}_p$$. If the interaction is sliding to
 the left (right), then $$\mathbf{v}_o = \kappa \hat{\mathbf{v}}_{c,l}$$ ($\kappa \hat{\mathbf{v}}_{c,r}$).

### Should I Push with One Finger?

There is a lot to like about single finger pushing. It is mechanically simple, and a thin finger doesn't block the camera so it is easy to see the object. The downside is that controlling the motion of an object with just one finger is difficult. Applying
a force at the point of contact imparts a linear force to the object. With just two control
inputs, we can only control two degrees of freedom at any given time. The object has 3 degrees
of freedom, so the system is _underactuated_. We would need to plan far into the future for a complex sequence of pushes that
aim to control the linear and rotational degrees of freedom, and keep on correcting this plan as we go. This is what [model-predictive control](../planning-controls/push-planning.md#model-predictive-control) does. For an impressive example, take a look at [Bauza et al. (2018)](../references.md#bauza2018), who use a single finger to push
a block along the figure of an 8.

## Stable Pushing

What do we do when single finger pushing is too hard? An alternative strategy to single
finger pushing is to use two points or a line contact. In this section, we follow the
derivations of [Lynch and Mason (1996)](../references.md#lynch1996stable) and [Mason (1986b)](../references.md#mason1986b) and point the interested
reader to these great texts for details.

<figure>
<p align="center">
  <img src="figures/chapter-1-slider-stable.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 8:</b> Stable pushing system and a geometric interpretation of the motion model.
</figcaption>
</figure>

The objective of the robot is to push the object depicted in the left panel
of Fig. 8 to some desired pose. The robot makes a two point
contact with the object and is position controlled. Conveniently, any line contact is equivalent
to a two point contact at the ends of the line and the associated pushing problem is
treated identically to our case without loss of generality. We will begin with a
geometric derivation of the motion of the object induced by the motion of the robot.

We know that the set of all forces imparted by the robot to the object at the contacts must:

1. pass through the two points of contact,
2. obey the Coulomb friction constraint.

Each contact point can impart a force within the friction cone at that point.
We can project each friction cone into the object frame using the contact Jacobian
to derive the composite wrench cone. This is an identical process to the grasp matrix
derivation and the single-finger pusher cases. The set of all contact forces imparted
to the object, in the object frame, is due to the sum of wrench cones in the object frame.

We recall that the limit surface maps support surface frictional forces to object motion.
We know that the sum of the external forces applied by the robot through the two point
contacts and the support frictional forces must be equal and opposite. To find the resulting
object motion due to the applied robot motion, we can compute the intersection between the
composite friction wrench cone and the limit surface, as shown in the right panel of Fig. 8.

The set of vectors orthogonal to the limit surface over the resulting intersection is referred to as the motion cone by [Mason (1986b)](../references.md#mason1986b).
The motion cone characterizes the set of all possible object motions that the robot can induce,
given the current contact formation. An important implication is that the object can only
move along this set of instantaneous velocities -- these are the only possible motions.
If the robot and object slide w.r.t. each other, the object motion is on the boundary
of the cone, and if their interaction is sticking, then the object velocity is in the interior of the cone.

To derive the equations of motion, we follow the procedure of single finger pushing.
We compute the motion cone at the points of contact and so long as the contact velocities
lie within the motion cones, then the object and pusher will behave as a single rigid-body.
By specifying the velocity of the pusher (so long as the velocities at the point of contacts
obey the motion cone) then the object moves along with the pusher as if the two were glued together.

It is worth comparing the right panels of Fig. 7 and Fig. 8. With one finger, the friction wrench cone is a flat triangle. It cuts the limit surface along a _curve_, so the possible object velocities form a one-parameter family. With two contacts, the wrench cone has volume and it cuts out an entire _patch_ of the limit surface. There are more velocities to choose from, and the ones on the inside are all
sticking. If our model is a little bit off, then we have room for error.

This doesn't mean that we can move the object in any direction. We can't pull it back towards us, and we can't move it straight to the side. To do this, the pusher has to let go, move to a different side of the object, and push from there. A nice example is a box that has to go through a narrow passage: the pusher may push from below to line up with the passage, go around to push the box through, and
then switch sides once more on the other end. [Lynch and Mason (1996)](../references.md#lynch1996stable) show how to plan for this. Mobile robots can push large boxes across a room in the same way, using a flat plate on the front of the robot as the line contact.

How do we find the sequence of pushes that takes the object to where we want it to be? We'll pick this up in [Planning Pushes](../planning-controls/push-planning.md).
