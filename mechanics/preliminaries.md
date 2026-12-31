---
layout: default
title: Preliminaries
math: true
---

The central focus of Robotic Manipulation is the physical interaction between the robot and its environment.
At its core, manipulation requires some form of physical contact. There are two questions every robot must answer
when reasoning about manipulation: "what happens when I make contact with my environment?" and "how do I choose
actions (e.g., contacts and forces) that lead to desired outcomes?". These questions hint at a foundational need
for understanding and prediction. The role of contact models is exactly to address these questions, i.e. predicting
the outcome of the physical interactions and guiding action choices.

For example, think about how you'd pick up a book that is lying flat on a table. It is too wide to grasp, and you can't get your fingers underneath. Most of us will place our fingers on the cover and drag the book until it hangs over the edge, then pinch the
part that sticks out, and finally pivot and lift it. Without thinking about it, you chose _where_ to make contact, _how hard_ to push (enough for friction to drag the book), and _what type_ of contact to make (first sticking to the cover, then a pinch). To make these choices for a robot,
we need a way to evaluate the outcome of an action before we take it. This is what we'll use contact mechanics for.

The field of contact modeling is too broad for our introductory discussion on robotic manipulation. Instead,
here we'll focus on the most foundational case, that of rigid-body mechanics governed by Coulomb friction.
Understanding this class of contact models will give you the tools to understand and master more sophisticated models.
In this chapter, we will cover the basic mechanics using three important manipulation problems as case studies:
[grasping](grasp-analysis.md), [pushing](pushing.md), and [bouncing](dynamic-interactions.md). Before discussing these problems, we will first provide common definitions and develop
mathematical machinery useful for our discussions.

# Assumptions and Preliminaries

In this section, our objective is to specify the set of assumptions we will use in our analyses, define some common
terms, and develop mathematical machinery useful for our discussion on the mechanics of manipulation. For this section,
you'll need familiarity with linear algebra.

## Rigid-Body Mechanics

Our first major assumption is rigid-body mechanics. A rigid-body is one that undergoes no deformation at any point in
time and space. In other words, the object does not change shape or vibrate. There are a number of interesting and
important implications to this assumption. First, energy is not dissipated through relative particle motion (e.g.,
vibration/sound) or heat. Further, a point contact will remain a point contact. This is a relatively subtle but important
point. Consider a compliant object such as a spatula being brought into contact with the environment. At first, the
contact is a point or perhaps a line. As we push the spatula into the environment, it deforms, creating a contact patch.
This deformation and change in contact formation is very complicated and the topic of current research. The rigid-body
assumption allows us to simplify our analysis by neglecting this effect.

The rigid-body assumption is very convenient in that it allows us to represent the position of a planar body with 3
numbers (2 for position and 1 for orientation), and 6 numbers in 3D space (more on this shortly); however, we must
remember that it is an assumption and in practice all objects deform to some extent. For example, if we drop a metal rod
on the floor it will bend and vibrate a little (this is the sound that you hear), and all of this is lost in the rigid-body model. Rigid-body dynamics are a
relatively good approximation for stiff bodies that move slowly (small velocity and acceleration). Examples of these
types of objects are surprisingly common in our day to day lives (e.g., pens, cellphones, mugs, etc.). Note that there
are also plenty of objects that are not "rigid" in this sense and that scale certainly has a role to play. It is
unlikely that 1-Dimensional objects (e.g., bristles of a brush that have only one major length factor) or 2-Dimensional
objects (e.g., shells or sheets of paper with only two major length factors) would be well-represented as rigid-objects in general.

## Non-penetration

For most of this chapter, we will assume that no two bodies intersect each other at any point in time -- a.k.a.
non-penetration constraint. This assumption implies that the velocity of the contact points between two objects
cannot point towards each other. We will make extensive use of this assumption in writing constraints for contact.
We refer to the configurations that satisfy it as the _admissible_ configurations. For us, this is a _hard_ constraint: it must hold at all times and there is no trading it off against anything else.
We will define distance functions to precisely quantify this notion when we discuss contact force constraints later in this section. We will also
discuss [methods to relax the non-penetration constraint](smooth-contact.md) that allows smoothing of the contact interaction. Smooth
contact models enable a number of features including passing gradients through the contact event, smooth dynamics
that are easier and much faster to solve, and approximations to patch contacts. However, there are also a number
of shortcomings that we'll also discuss.

It is important to acknowledge that in the real world, verifying/detecting the non-penetration assumption is quite
difficult due to sensor uncertainty, object geometry uncertainty, and environmental uncertainties. To address this
limitation, advanced models and algorithms take into account these uncertainties to mitigate state-estimation and
predictions that would lead to violation of physical constraints. These models often incorporate compliance, friction,
and other contact-specific parameters to realistically simulate the behavior of objects during contact and to prevent
physically implausible scenarios. We will mostly be ignoring these effects in our introductory notes.

## State and Configuration Space

State is our way of describing everything we need to know about a system to predict its evolution over time.
More precisely, it is the _minimum_ number of variables that we need for this prediction. If we know the state now and the forces that will be applied, then we don't need to know anything about how the system got here.
Any single rigid-body in 3D space (far from contact) has 6 degrees of freedom, 3 linear and 3 rotational, left panel
of Fig. 1. The state vector of this body is composed of its positions and velocities.
The state vector can be represented using at least a 12 dimensional vector, with higher dimensional (e.g., 13D) representations
offering a number of advantages -- more on this later. This compact representation is a very nice feature of the
rigid-body assumption.

<figure>
<p align="center">
  <img src="figures/state-rigid-body.png" />
</p>
<figcaption> <b>Fig. 1:</b> Illustrative examples of rigid-bodies and their configurations. <b>Left Panel:</b> The
  position of a general rigid-object in 3D space (our world) can be specified using 6 numbers with respect to some
  inertial reference frame. <b>Middle Panel:</b> The same object, now constrained to move in the 2D plane needs
  3 degrees of freedom. The planar motion is in fact 3 constraints: out of plane motion and out of plane
  rotations are zero too. <b>Right Panel:</b> Two link manipulator example. In general, 2 rigid-objects in the
  plane are described by 6 numbers (3 each). However, as noted in the text, the revolute joints trim down the
  requirement to just two numbers for relative orientations. <b>A fun aside:</b> This discussion assumes that the
  rigid-bodies occupy Euclidean 3D space. Our current understanding is that the fabric of space-time is not Euclidean
  and has curves. The effects of space-time curvature are negligible at the scale of manipulation tasks we consider.
</figcaption>
</figure>

If we constrain the body to the plane and force it to move along a single linear axis, we'd get a system such as the
classical 1 dimensional mass-spring-damper system which has 2 states: position of the mass and the velocity of the mass.
This example should provide you with the following insight: for each kinematic constraint we add, we usually remove 1
degree of freedom which results in a reduction of the state space dimensionality by 2 (the velocity term is also removed).
For a more complex example, consider a planar 2-link pendulum, right panel of Fig. 1. In
the absence of any constraints, this system has 24 states ($12 \times 2$ bodies) in 3D space. By constraining to the plane,
we have removed a total of 6 degrees of freedom (1 linear and 2 rotational per object). The revolute joints between the
ground and the first body, and the first and second body also remove 2 degrees of freedom each. In total, the constraints
have removed 10 degrees of freedom, leaving just 2 degrees ($\theta_1, \theta_2$) resulting in a 4 dimensional state-space.
We usually represent state with a vector of real numbers and here denote it as $\mathbf{s}_t \in \mathbb{R}^n$.

A handy way to count is:

$$
\text{dim}(\mathbf{s}_t) = 2 \times \left( \text{number of position variables} - \text{number of constraints} \right)
$$

where the 2 is there because each position comes with a velocity. In the 2-link example, this gives $2 \times (12 - 10) = 4$. There are two ways to put this to use. We can keep all 12 position variables and carry the 10 constraints along with them, which is known as _maximal coordinates_. Or, we can find
the 2 numbers that are left ($\theta_1, \theta_2$) and only work with these, which is known as _minimal_ or _generalized coordinates_. Minimal coordinates are compact and never violate the constraints. Maximal coordinates are bigger but simpler to write down, and some simulators prefer them for this reason.

Configuration space is a subset of state space that describes the positions of a system ([Lozano-Pérez, 1990](../references.md#lozano1990)). Fig. 2
depicts a 2D block in the world frame and its corresponding representation in configuration space.
Configuration space is an important concept in robotics and is frequently used to describe not only the position of objects,
but the set of admissible configurations objects are allowed to occupy. More on this later in the course.

<figure>
<p align="center">
  <img src="figures/chapter-1-config.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Visualization of state and configuration space for an object in 2D.
</figcaption>
</figure>

For the block, the configuration is $\mathbf{q}_t = (x, y, \theta)$ and the state puts the configuration and its velocity together:

$$
\mathbf{s}_t = \begin{bmatrix} \mathbf{q}_t \\ \dot{\mathbf{q}}_t \end{bmatrix} = \begin{bmatrix} x & y & \theta & \dot{x} & \dot{y} & \dot{\theta} \end{bmatrix}^T
$$

## Contact Frames and Planes

<figure>
<p align="center">
  <img src="figures/contact-frames.png" />
</p>
<figcaption>
  <b>Fig. 3:</b> Reference frames and the contact plane.
</figcaption>
</figure>

We'll use three types of reference frames. The _world frame_ is fixed and does not accelerate (it is inertial). This is the frame that we've been using to write down configurations. The _object frame_ is attached to the object
and moves with it. We are free to attach it anywhere, but the center of mass (COM) is a convenient choice: when we write down forces and accelerations about the COM, the equations for the linear and the angular motion separate. The third is the _contact frame_, which we define next.

Consider the object depicted in the left pane of Fig. 3, with the object frame attached to its COM. Let's assume that the object makes contact at point $C$ with
some other object. We define the contact plane as the plane tangent to both objects, with an example shown in the middle
pane of Fig. 3.  We define the contact frame at point $C$ with the following orthogonal axes:

* the contact normal $\mathbf{n}$ is specified by the unit vector orthogonal to the contact plane -- the plane passing
  through the contact frame point tangent to the contacting bodies,
* the tangent vector $\mathbf{t}$ lies in the contact plane. In the 2D case, such as the one visualized in left
  pane of Fig. 3, it is convention to choose $\mathbf{t}$ such that its cross product into
  $\mathbf{n}$ points out of the plane towards us. In 3D, there are always 2 orthogonal tangent vectors and their
  choice is somewhat arbitrary, right panel of Fig. 3. It is common to choose them such that
  they either lie along the world frame coordinates or such that they simplify approximations to the contact
  friction cone (more on this later).

Each of the two objects has its own contact frame. Their normals point in opposite directions, each one into its own object, and so do their tangents: $$\mathbf{n}_2 = -\mathbf{n}_1$$ and $$\mathbf{t}_2 = -\mathbf{t}_1$$. This is Newton's third law at work. The force that object 1 applies to object 2 is
equal and opposite to the force that object 2 applies to object 1, so in their own contact frames both have the same components.

## Force Transmissions and the Contact Jacobian

Let's assume that a force is applied at $C$ to the object depicted in Fig. 3. In the vast
majority of our discussion, this force will be due to contact (e.g., from a finger or the environment). Our goal
is to map this force into the __wrench__ space of the object. For the block, we can think of the wrench space
as the composition of the forces (linear) and torque the object would experience at the Center of Mass (COM) frame.
While externally applied forces may or may not have torque components, the resulting object wrench is composed of
both forces and torques in general. The motivation for mapping forces into the wrench space of the system is that
the contribution of multiple forces can be summed up to predict the future states of the system.

We will derive the mapping between the externally applied force at $C$ to the wrench space of the object in two ways.
The first approach will be a direct mapping using our knowledge of linear algebra. The second approach leverages
the classical notion of Jacobians and relations between velocities. The first approach is effective for simple systems
and for providing intuition, while the second approach generalizes much more easily and is easier to implement in code.

**Approach 1:** Let's derive an example of the contact Jacobian for Fig. 3. To start, we assume that we have applied a
linear external force at point $C$. This force is represented in the object frame as:

$$
{}^{o}\mathbf{f}_c = f_t \mathbf{t} + f_n \mathbf{n} = \begin{bmatrix} n_y \\ -n_x \end{bmatrix} f_t + \begin{bmatrix} n_x \\ n_y \end{bmatrix} f_n =
\begin{bmatrix} n_y & n_x \\ -n_x & n_y \end{bmatrix} \begin{bmatrix} f_t \\ f_n \end{bmatrix} = \mathrm{R} \mathbf{f}_c
$$

where we write the unit normal vector in the object frame as $\mathbf{n} = (n_x, n_y)$ where the subscripts specify
the projection of the vector along the object reference frame axes. Note that we have used the orthogonality of $\mathbf{n}$ and
$\mathbf{t}$ to re-write $\mathbf{t}$. The first component represents the tangential force along the unit tangent vector and
the second represents the normal force along the unit normal vector. Here, $\mathbf{f}_c = (f_t, f_n)$ is the force
expressed in the contact frame, $\mathrm{R}$ is the rotation from the contact frame to the object frame, and the left
superscript in ${}^{o}\mathbf{f}_c$ denotes the same force expressed in the object frame. Next, let's denote the vector pointing from the COM to
the contact point with $\mathbf{r} = (r_x, r_y)$ in the object frame. To compute the effect of this force at the COM we write:

$$
\mathbf{w}_{n} = \begin{bmatrix}  \mathbf{n} \\  \mathbf{r} \times \mathbf{n} \end{bmatrix} f_n = \begin{bmatrix}  n_x \\ n_y \\  r_xn_y - r_yn_x  \end{bmatrix} f_n
$$

where the first two terms are the effect of the linear force translated to the COM and the last term accounts for
the moment induced by the force at a distance w.r.t. the COM. Similarly, the effect of a tangent force of magnitude
$f_t$ at the COM is:

$$
\mathbf{w}_{t} = \begin{bmatrix}  n_y \\ -n_x \\ -r_x n_x - r_y n_y  \end{bmatrix} f_t
$$

To find the total wrench applied to the COM, we simply consolidate the previous two expressions and write:

$$
\mathbf{w} = \begin{bmatrix}  n_y & n_x \\ -n_x & n_y \\ -r_x n_x - r_y n_y & r_x n_y - r_y n_x \end{bmatrix} \mathbf{f}_c = \mathrm{J}_c \mathbf{f}_c
$$

where $\mathrm{J}_c$ is called the contact Jacobian and is responsible for mapping the reaction force expressed
in the contact frame to the force applied to the object in its configuration space. The contact Jacobian is an
important concept we will revisit consistently in the remainder of these notes.

**Approach 2:** Classically, a Jacobian in mathematics is the matrix you'd get if you took the gradient of a
vector-valued function with respect to its arguments. To illustrate, assume that
$\mathbf{x} \in \mathbb{R}^n$ and $\mathbf{y} \in \mathbb{R}^m$. Let's assume these vectors are related by a function $f$,
then the Jacobian is:

$$
\mathbf{y} = f(\mathbf{x}) \; \rightarrow \quad \frac{\partial \mathbf y}{\partial \mathbf x} = \mathrm{J} = \begin{bmatrix} \frac{\partial y_1}{\partial x_1} & \cdots & \frac{\partial y_1}{\partial x_n} \\ \vdots & \ddots & \vdots \\ \frac{\partial y_m}{\partial x_1} & \cdots & \frac{\partial y_m}{\partial x_n} \end{bmatrix}
$$

You may be starting to wonder how this relates  to mapping forces to the COM. We're going to show that the
transpose of the Jacobian mapping robot velocities to Cartesian velocities relates external forces to the COM.
To see this, consider the block visualized in Fig. 4 and note that the position of point $C$
(denoted by $\mathbf{r}_c$) can be represented by the sum of $\mathbf{r}_o+\mathbf{r}$. Let's write this as a function:

$$
\mathbf{r}_c(\mathbf{q})= f(\mathbf{q}) = \mathbf{r}_o+\mathbf{r}
$$

where $\mathbf{q}=(x,y,\theta)$ represents the pose of the object with respect to the origin of the world frame.
We can take the time derivative of this expression to compute the velocity of point $C$:

$$
\mathbf{v}_c = \frac{d\mathbf{r}_c(\mathbf{q})}{dt} = \frac{\partial \mathbf{r}_c(\mathbf{q})}{\partial \mathbf{q}} \frac{d \mathbf{q}}{dt} = \mathrm{J} \dot{\mathbf{q}} = \begin{bmatrix} 1 & 0 & -r_y \\ 0 & 1 & r_x \end{bmatrix}  \dot{\mathbf{q}}
$$

where $\mathbf{r}=(r_x, r_y)$ is defined just as approach 1. Note that this expression has the same form in any frame, so
long as $\mathbf{r}$, $\dot{\mathbf{q}}$, and $\mathbf{v}_c$ are all expressed in that same frame. To match approach 1,
we'll express them in the object frame. Here, the Jacobian maps the object __twist__
$\dot{\mathbf{q}} \in \mathbb{R}^3$ (the object's linear and rotational velocities) to the contact point linear
velocity $\mathbf{v}_c\in \mathbb{R}^2$. To understand/derive the final column, consider the velocity of point $C$
when the object undergoes pure rotation about point $O$, the top row is the projection of the velocity vector
along $x_o$ and the bottom is for $y_o$.

<figure>
<p align="center">
  <img src="figures/chapter-1-block-jacobian.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> The pose of the object with respect to the world reference frame is $\mathbf{q}=(x,y,\theta)$.
  The contact point is denoted by $C$. The vectors $\mathbf{r}_o$ and $\mathbf{r}$ point from the origin to the
  COM and from the COM to the contact point, respectively.
</figcaption>
</figure>

Now we make use of the fact that energy (and consequently power) is conserved. If we apply some force
${}^{o}\mathbf{f}_c$ at point $C$ (represented in the object frame just as approach 1), it will result in a wrench
at the COM $\mathbf{w}$. The total power provided by the applied force and resulting object wrench must be equal so we can write:

$$
\mathbf{w} \cdot \dot{\mathbf{q}} = {}^{o}\mathbf{f}_c \cdot \mathbf{v}_c
$$

Now recall that we already derived a relationship between object twist and the velocity of $C$, so we may write:

$$
\mathbf{w} \cdot \dot{\mathbf{q}} = {}^{o}\mathbf{f}_c \cdot (\mathrm{J}\dot{\mathbf{q}}) \quad \rightarrow \quad \dot{\mathbf{q}}^T \mathbf{w} = \dot{\mathbf{q}}^T\mathrm{J}^T \, {}^{o}\mathbf{f}_c
$$

Since this relationship must hold for all values of $\dot{\mathbf{q}}$, then we can simplify to:

$$
\mathbf{w} = \mathrm{J}^T \, {}^{o}\mathbf{f}_c = \mathrm{J}^T \mathrm{R} \mathbf{f}_c = \begin{bmatrix} 1 & 0  \\ 0 & 1 \\ -r_y & r_x \end{bmatrix}  \begin{bmatrix} n_y & n_x \\ -n_x & n_y \end{bmatrix}\mathbf{f}_c =
\begin{bmatrix}  n_y & n_x \\ -n_x & n_y \\ -r_x n_x - r_y n_y & r_x n_y - r_y n_x \end{bmatrix} \mathbf{f}_c = \mathrm{J}_c \mathbf{f}_c
$$

which you'll find is the same expression as we arrived at from approach 1. We can also read this result in the other direction:
the transpose of the contact Jacobian maps the object twist to the velocity of the contact point expressed in the contact frame:

$$
\mathrm{J}_c^T \dot{\mathbf{q}} = \mathrm{R}^T \mathrm{J} \dot{\mathbf{q}} = \mathrm{R}^T \mathbf{v}_c
$$

where the first component is the velocity of the contact point along $\mathbf{t}$ and the second is along $\mathbf{n}$. This is already telling us something about contact. If the object is touching something fixed, then the velocity along the normal cannot be negative since that would mean penetration. If it is zero
the contact is maintained, and if it is positive the object is separating. We'll make use of this when we write down constraints on how contacts are allowed to move.

One more thing to note is that the Jacobian may change as the object moves. In the object frame, $\mathrm{J}_c$ is constant as long as the contact point stays at the same place on the object. If we write the wrench in the world frame, then it depends on the orientation of the object, and we'd write $\mathrm{J}_c(\mathbf{q})$. If the contact
slides or rolls along the surface of the object, then $\mathbf{r}$ and $\mathbf{n}$ change too, and so does the Jacobian.

To demonstrate the versatility of the second approach, consider the two-link manipulator shown in
Fig. 5. Let's assume that an external force is applied at point $C$. Our goal is
to project this external force into the configuration space of the arm using the contact Jacobian. To compute
the contact Jacobian, we write the forward kinematics (location of point $C$ written as a function of the
configuration of the arm) and compute the gradient w.r.t. the arm configurations:

$$
\mathbf{r}_c = f(\mathbf{q}) = \begin{bmatrix} l_1 \cos{\theta_1} + l_2 \cos{(\theta_1+\theta_2)} \\
l_1 \sin{\theta_1} + l_2 \sin{(\theta_1+\theta_2)}
\end{bmatrix} \quad \rightarrow \quad \mathrm{J} = \frac{\partial f(\mathbf{q})}{ \partial \mathbf{q}} = \begin{bmatrix} - l_1 \sin{\theta_1} - l_2 \sin{(\theta_1+\theta_2)} & - l_2 \sin{(\theta_1+\theta_2)} \\
l_1 \cos{\theta_1} + l_2 \cos{(\theta_1+\theta_2)} & l_2 \cos{(\theta_1+\theta_2)}
\end{bmatrix}
$$

Then the effective torques applied to the joints due to the external force at $C$ are:

$$
\boldsymbol{\tau} = \mathrm{J}^T \, {}^{w}\mathbf{f}_c = \mathrm{J}_c \mathbf{f}_c
$$

where we represent ${}^{w}\mathbf{f}_c$ in the world frame. You may wonder: "why was $\mathbf{f}_c$
represented in the object frame for the block example but in the world frame for the two-link manipulator?".
This is an astute question. One answer is to note the frame in which we write the total power:

$$
\boldsymbol{\tau} \cdot \dot{\boldsymbol{\theta}} = {}^{w}\mathbf{f}_c \cdot \mathbf{v}_c
$$

Since we have chosen to measure the angles and angular rotations of the arm with respect to the
world frame, and measure the velocity of point $C$ in the world frame, then the force must
also be in the same frame for the dot product to make sense. In the previous example, we represented
everything in the object frame.

<figure>
<p align="center">
  <img src="figures/chapter-1-2-link.png" />
</p>
<figcaption>
  <b>Fig. 5:</b> A two link manipulator with an external force applied at $C$. The configuration of
  this system is entirely determined by $\mathbf{q}=(\theta_1, \theta_2)$
</figcaption>
</figure>

Thus far in our discussion, we have not placed any constraints on the force applied through point
$C$. However, forces due to contact must satisfy a number of constraints that we will discuss next.

## Contact Force Constraints -- Unilateral Forces Governed by Coulomb Friction

Perhaps the most fundamental contact constraint states that when two bodies come into contact, the
resultant normal force between the objects must "push" on the objects to prevent penetration.
This force can never pull. The implication of this constraint is that the normal component of the
contact force $\mathbf{f}_c$ must be non-negative:

$$
\mathbf{f}_c =  f_t \mathbf{t} + f_n \mathbf{n} \quad \text{such that} \quad f_n \geq 0
$$

There is a small subtlety hidden in this constraint: we assume that $\mathbf{n}$ is pointing "into"
the object due to the way that we defined the contact plane and the contact normal. Thus, $f_n \geq 0$
means pushing "into" the object. We note that this constraint alone is not the same as non-penetration.
It is possible for two bodies to penetrate while still pushing against each other. Towards enforcing
non-penetration, first let's denote the distance function between the two bodies with
$\psi(\mathbf{q}) \; : \; \mathbf{q}\in \mathbb{R}^n \rightarrow \mathbb{R}$. Fig. 6
illustrates 2 examples of distance functions between 3 objects. When $\psi >0 $ then the objects are
not in contact, while $\psi < 0$ implies penetration. $\psi = 0$ means precise tangency of two objects
(they are only just touching).

<figure>
<p align="center">
  <img src="figures/chapter-1-distances.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 6:</b> Example distance functions.
</figcaption>
</figure>

With the definition of distance functions, we can now precisely define when a force should be applied by writing:

$$
f_n \geq 0, \quad \psi \geq 0, \quad \psi \perp f_n
$$

which states that *either* the distance between the objects is greater than zero, meaning there is
no normal force or that the distance is zero, resulting in a normal force greater than zero. These constraints
are referred to as *unilateral* and the specific form presented here is called the Signorini condition
for non-penetration. We will discuss in greater detail solutions for interactions that must obey these
constraints in [Dynamic Frictional Interactions](dynamic-interactions.md). Next, we'll turn our attention to the tangential force imparted between the objects.

We assume that all frictional interactions are governed by Coulomb friction (a.k.a. dry friction). Coulomb
friction is a model of the interaction force between two bodies in contact. In this model, the frictional
force at the point of contact is proportional to the normal force between the objects. The coefficient of
proportionality is referred to as the coefficient of friction, $\mu$. The tangential frictional force is in
the contact plane and opposes the relative motion (or tendency of motion) between objects. If there is no
relative motion between the objects, then the friction force takes on a value between zero and a maximum
determined by the normal force scaled by the coefficient of friction ($ \leq \mu f_n$). If there is relative
motion, then the frictional force is equal to the product of the normal force and the coefficient of
friction ($ = \mu f_n$). While you may find that some texts make a distinction between the kinetic/dynamic
coefficient of friction and its static counterpart, we will ignore this effect and assume they are the same
for convenience. The reason for this is that most manipulation tasks operate in the quasi-static or
quasi-dynamic regimes that are governed largely by the static coefficient of friction.

What is Coulomb friction an approximation of? If we zoom in far enough, even the smoothest surfaces are full of tiny peaks, and the two objects only touch where the peaks meet. Friction comes from the adhesion (which is electromagnetic in nature) and the interlocking of these peaks. None of this is in the model. All of it is summarized by a
single number $\mu$, and it is remarkable that this works as well as it does.

It is useful to contrast this with viscous friction, which is the damping term $b \dot{x}$ in the mass-spring-damper system $m \ddot{x} + b \dot{x} + k x = u$. Fig. 8b shows the two side by side. Viscous friction grows with velocity and is zero when nothing moves, so it can slow down an object but it can never hold one in place. Coulomb friction doesn't care about
how fast the object is sliding. It depends on the normal force instead, and it can take on any value between $-\mu f_n$ and $\mu f_n$ when the object is at rest. Without the vertical part of this curve we could not grasp anything!

<figure>
<p align="center">
  <img src="figures/chapter-1-point.png" style="width: 25vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 7:</b> Point mass in frictional contact with a fixed surface.
</figcaption>
</figure>

Consider a point mass in contact with a fixed surface, as depicted in Fig. 7. We can
represent the set of forces allowed by the Coulomb friction model as the "friction cone". This cone specifies
the set of reaction forces applied to the object from the surface due to contact. The reaction force itself
is the sum of the normal and tangential forces applied to the bodies. The friction cone has the following important properties:

- The cone axis is perpendicular to the surface of contact (parallel to the surface's normal),
- The cone sides make an angle of $\theta = \tan^{-1} \mu$ with the axis.

The second property comes from looking at a force on the side of the cone. Its tangential component is $f_t = \mu f_n$, so the angle that it makes with the normal is $\tan \theta = f_t / f_n = \mu$.

Let's assume the point mass is stationary, if we apply an external force that lies within the friction cone
then it is cancelled by the reaction force. A more precise mathematical statement regarding "lies within
the friction cone" is to say that if we can find a positive combination of vectors that span the cone such
that the sum of the external force and the positive span is a zero vector, then the external force lies within
the friction cone. This statement means that friction due to the interaction can resist any force within the
friction cone -- which means that the object does not accelerate, implying that it is in sticking contact.

This gives us a simple way to measure friction at home. Place an object on a board and slowly tilt the board (Fig. 8a). If the board is at an angle $\theta$, then gravity has a component $mg \cos \theta$ into the board and a component $mg \sin \theta$ along it. For the object to stay in place, contact must
provide:

$$
f_n = m g \cos \theta, \quad \quad f_t = m g \sin \theta \quad \quad \rightarrow \quad \quad \frac{f_t}{f_n} = \tan \theta \leq \mu
$$

As we tilt the board, the friction cone tilts with it, but the reaction force has to stay vertical to cancel gravity. **The object starts to slide when the vertical direction leaves the friction cone, and this happens exactly when the angle of the board is equal to the angle of the cone.** Measure this angle, and its tangent is your
coefficient of friction. Notice that the mass has disappeared. A heavier object is harder to hold in place but it also presses harder on the board.

<figure>
<p align="center">
  <img src="figures/friction-incline.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 8:</b> (a) An object on a tilted board, right before it starts to slide. The reaction force $\mathbf{f}_c$ has to be vertical to cancel gravity, and it is on the edge of the friction cone. (b) Coulomb friction depends on the direction of the velocity but not on
  its magnitude. Viscous friction is proportional to the velocity.
</figcaption>
</figure>

If we apply an external force that does not lie within the friction cone, then the reaction force can only
partially resist it, and the remaining external force imparts an acceleration to the object. This implies that
the object moves, either in sliding contact or separation. If the point mass has some initial velocity tangential
to the surface, then the reaction force is always on the boundary of the cone and in the direction opposing the
relative tangential velocity. This is due to the principle of maximal dissipation, a concept we'll cover in
[Dynamic Frictional Interactions](dynamic-interactions.md). Our introduction to the friction cone is for a point mass/point contact model. We will extend these
ideas to patch contacts in [Planar Pushing](pushing.md).

Consider the extended body depicted in Fig. 9. The friction cone is depicted at the point
of contact $C$. The friction cone is the set of all possible reaction forces that can be imparted to the object
through frictional interaction. This means that we can use the contact Jacobian to project the friction cone
into the wrench space of the object -- referred to as the wrench space friction cone (or the wrench cone for short).
We may sum up the effect of multiple contacts projected to the wrench space -- referred to as the composite
wrench space friction cone (composite wrench cone for short).

To build the composite wrench cone, we take one contact at a time. First, ignore every contact except for $C_1$ and project its friction cone using $$\mathrm{J}_{c,1}$$. Then, ignore every contact except for $C_2$ and do the same using $$\mathrm{J}_{c,2}$$. Finally, add up the two cones, i.e. collect every wrench that we can make by adding a wrench from the first cone to a wrench
from the second. The wrench cone has a few properties to keep in mind:

- **It is still a cone.** The Jacobian is a linear map, and linear maps take cones to cones.
- **It is not symmetric about the linear forces.** The two edges of the friction cone pass by the COM at different distances, so they lead to different torques.
- **It is the set of all wrenches that contact can apply to the object.** If the wrench that we need is not in there, then no amount of clever control is going to produce it.
- **A sliding contact is always on the boundary of its own cone.** The reverse isn't true, a contact can be on the boundary and only be about to slide.

<figure>
<p align="center">
  <img src="figures/chapter-1-friction-cone.png" />
</p>
<figcaption>
  <b>Fig. 9:</b> Friction cone for the extended body and its projection into the object wrench space -- resulting in the composite friction wrench cone.
</figcaption>
</figure>

## Robot/Finger Jacobians

The Jacobian we described in the previous subsection can be extended to handle multi-link fingers.
Consider the hand depicted in Fig. 10. This hand has two fingers each with two links
that are actuated. We assume that these fingers make contact at points $C_1$ and $C_2$. In this subsection,
our objective is to relate the torques supplied to the joints of the fingers to the forces applied at the contacts. The former is what we control, and the latter is what the object feels.
Recalling from the previous subsection discussion on the Jacobians, we'll use the duality between configuration
space velocity and contact points velocity to derive this Jacobian.

<figure>
<p align="center">
  <img src="figures/chapter-1-finger-jacobian.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 10:</b> Fingers of a robot with contact points $C_1$ and $C_2$.
</figcaption>
</figure>

Our first step is to relate the joint angles to the contact point locations $C_1$ and $C_2$ in the fixed
hand reference frame. This procedure is referred to as forward kinematics. Let's denote the location of the
contact points $C_1$ and $C_2$ as $\mathbf{q}_c$. We may write:

$$
\mathbf{q}_c = \begin{bmatrix} x_{c1} \\ y_{c1} \\ x_{c2} \\ y_{c2} \end{bmatrix} = fk(\boldsymbol{\theta}) =  \begin{bmatrix} l_1c_1 + l_2 c_{12} + r_{1,x} \\ l_1s_1 + l_2 s_{12} + r_{1,y} \\ l_3c_3 + l_4 c_{34} + r_{2,x} \\ l_3s_3 + l_4 s_{34} + r_{2,y} \end{bmatrix}
$$

where $\boldsymbol{\theta} = [\theta_1, \theta_2, \theta_3, \theta_4]^T$, $s_i = \sin(\theta_i)$,
$c_i = \cos(\theta_i)$, $s_{ij} = \sin(\theta_i + \theta_j)$, and $c_{ij} = \cos(\theta_i + \theta_j)$.
We can calculate the contact point velocity by taking the derivative of this expression w.r.t. time:

$$
\dot{\mathbf{q}}_c = \frac{\partial fk(\boldsymbol{\theta})}{\partial \boldsymbol{\theta}}\dot{\boldsymbol{\theta}} = \begin{bmatrix} -l_1s_1-l_2s_{12} & -l_2s_{12} & 0 & 0 \\
l_1c_1+l_2c_{12} & l_2c_{12} & 0 & 0 \\
0 & 0 & -l_3s_3-l_4s_{34} & -l_4s_{34} \\
0 & 0 & l_3c_3+l_4c_{34} & l_4c_{34}
\end{bmatrix} \dot{\boldsymbol{\theta}} = \mathrm{J}_f \dot{\boldsymbol{\theta}}
$$

You'll notice that $\mathrm{J}_f$ is made up of one block for each finger and that the rest is zero. This makes sense: moving the joints of one finger does not move the tip of the other.

Before applying the duality between force-wrench and velocities, we take a moment to justify it.
First, we note that the total amount of power/energy in our system must be conserved. The total amount
of power the fingers can exert is:

$$
P_f = \boldsymbol{\tau}^T \dot{\boldsymbol{\theta}}
$$

where $\boldsymbol{\tau}$ denotes the joint torques. The total power exerted at the contact points
by the externally applied forces is equal to:

$$
P_c = \mathbf{f}^T_c \dot{\mathbf{q}}_c
$$

Since the input power has to equal the output power, we write:

$$
\boldsymbol{\tau}^T \dot{\boldsymbol{\theta}} = \mathbf{f}^T_c \dot{\mathbf{q}}_c
$$

now replacing the relationship we just derived for the Jacobian:

$$
\boldsymbol{\tau}^T \dot{\boldsymbol{\theta}} = \mathbf{f}^T_c \mathrm{J}_f \dot{\boldsymbol{\theta}}
$$

and since this relationship has to hold for all values of $\dot{\boldsymbol{\theta}}$ then we can conclude that:

$$
\boldsymbol{\tau} = \mathrm{J}_f^T \mathbf{f}_c
$$

This summarizes the application of the duality and derives a relationship between the joint torques and the amount of force produced at the contact points.
Note that $\mathrm{J}_f$ maps joint velocities to contact point velocities, so it is its transpose that maps contact forces to joint torques --
just as we saw with $\mathrm{J}$ in the previous subsection.

Be careful with the direction of this equation. It is tempting to write $$\mathbf{f}_c = \mathrm{J}_f \boldsymbol{\tau}$$, but this is not correct. If we'd like to know which forces our torques produce, we need to invert the relationship: $$\mathbf{f}_c = \mathrm{J}_f^{-T} \boldsymbol{\tau}$$. This only works when $$\mathrm{J}_f$$ is square and invertible. What if it isn't? Stretch out your arm
completely and lock your elbow. In this configuration, you cannot move your hand further away from your shoulder, no matter how fast you rotate your joints. This is called a _singularity_. The force has a singularity to match: you can hold up a very large load along the direction of your arm with almost no
torque at your elbow. We'll come back to this when we discuss which [grasps](grasp-analysis.md) the fingers can really produce.
