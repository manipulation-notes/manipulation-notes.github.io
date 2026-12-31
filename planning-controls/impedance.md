---
layout: default
title: Impedance Control
math: true
---

# Impedance Control

So far in these notes, we have discussed what happens when a robot makes contact with its environment and how to plan for
it. In this section, we discuss how to _control_ the robot while it is in contact. In particular, we cover impedance control,
a framework for controlling the physical interaction between the robot and its environment. Our discussion follows the
three-part work of Hogan ([1985a](../references.md#hogan1985a), [1985b](../references.md#hogan1985b),
[1985c](../references.md#hogan1985c)) and we refer the interested reader to these excellent texts for further details.
Just as we did for [DMPs](dmps.md), we'll start with point robots and then generalize to articulated serial-link robots.

## Why Not Just Control Position?

Position control works very well as long as the robot does not touch anything. To see what goes wrong when it does, imagine
that we'd like to wipe a table. One approach is to write down a path along the surface of the table and use a stiff position
controller to track it. The problem is that we never know exactly where the table is. If the table is 5 mm higher than we
think, then the controller will push as hard as it can to close the 5 mm gap. For a controller with an effective stiffness of
$10^5 \; N/m$, this is roughly $500 \; N$ of force! If the table is 5 mm lower than we think, then we never touch it.

Why not control the force instead? This works while the robot is in contact, but if contact is lost then there is nothing to
push against and the robot accelerates until it runs into something. The key insight from
[Hogan (1985a)](../references.md#hogan1985a) is that controlling position or force alone is inadequate. **Instead, we
should control the relationship between the two.**

Another way to see this is to consider the power exchanged between the robot and its environment at the point of contact:

$$
P = \mathbf{f}_e \cdot \dot{\mathbf{x}}
$$

where $\mathbf{f}_e$ is the force applied to the robot by the environment and $\dot{\mathbf{x}}$ is the velocity of the contact
point. Along any direction, the robot cannot choose both the force and the velocity. If the robot chooses the velocity then
the environment determines the force, and vice versa. What the robot can choose is how its force responds to motion.

## Impedance and Admittance

There are two ways for a physical system to respond to an interaction:

- An **impedance** takes in motion and returns force. For example, if we stretch a spring then it pulls back on us.
- An **admittance** takes in force and returns motion. For example, if we push on a mass then it accelerates.

When two systems are in contact, they share the same velocity at the point of contact and apply equal and opposite forces to
each other. This means that they need to complement each other: if one is an impedance, then the other must be an admittance.

So which one is the environment? The objects we'd like to manipulate have mass. We cannot directly choose their velocity, we
can only push on them and they respond by moving. Similarly, a rigid table accepts any force we apply to it and determines how
we can move, i.e. not into the table. Both of these are admittances. **Since the environment is an admittance, the robot should be an impedance.**

## Building Intuition with Point Robots

Let's go back to our point robot with mass $m$. In addition to the force $\mathbf{f}$ that we choose to apply, the robot now also
experiences the force $\mathbf{f}_e$ from the environment:

$$
m \ddot{\mathbf{x}} = \mathbf{f} + \mathbf{f}_e
$$

We'd like our robot to behave as an impedance, i.e. to take in motion and return force. We already know two elements that do this:
the fictitious spring and damper from [DMPs](dmps.md). Let's attach the robot to a desired position $$\mathbf{x}_{des}$$, as
shown in Fig. 1:

$$
\mathbf{f} = k_s(\mathbf{x}_{des} - \mathbf{x}) + k_d(\dot{\mathbf{x}}_{des} - \dot{\mathbf{x}})
$$

The equations of motion are then:

$$
m \ddot{\mathbf{x}} + k_d(\dot{\mathbf{x}} - \dot{\mathbf{x}}_{des}) + k_s(\mathbf{x} - \mathbf{x}_{des}) = \mathbf{f}_e
$$

If the robot does not touch anything, then $\mathbf{f}_e = 0$ and the robot converges to $$\mathbf{x}_{des}$$ just as before. If the
environment pushes on the robot, then the robot gives way, and $m$, $k_d$, and $k_s$ determine by how much. The controller never
needs to know whether the robot is in contact or not.

<figure>
<p align="center">
  <img src="figures/impedance-point-robot.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> A point robot attached to its desired position with a fictitious spring and damper. The desired position is a
  distance $d$ inside of the wall, so the robot rests against the wall and pushes on it.
</figcaption>
</figure>

Let's see what happens when the robot pushes against a wall. Consider the 1D case and assume that the wall is located at $x_e$ and
behaves like a spring with stiffness $k_e$, so it pushes back with $f_e = -k_e(x - x_e)$ when $x \geq x_e$. Suppose that we place
$$x_{des}$$ a distance $$d = x_{des} - x_e$$ inside of the wall. Once the robot comes to rest, the two forces cancel out and we have:

$$
k_s(x_{des} - x) = k_e(x - x_e) \quad \rightarrow \quad \lvert f_e \rvert = \frac{k_s k_e}{k_s + k_e} d
$$

This is the expression for two springs in series. For a stiff wall ($k_e \gg k_s$), this simplifies to
$\lvert f_e \rvert \approx k_s d$. There are two important implications here:

1. **Errors are forgiven:** The contact force due to an error in the location of the wall is determined by the stiffness that _we_
   choose. If we're off by 5 mm and choose $k_s = 200 \; N/m$, then the robot pushes with an extra $1 \; N$ rather than $500 \; N$.
2. **We can choose the contact force:** To push on the wall with a force of $$f_{des}$$, we place the desired position a distance
   $$d = f_{des}/k_s$$ inside of the wall. The robot is never meant to reach $$\mathbf{x}_{des}$$, which is why it is often referred to as the
   _virtual_ position.

You'll also notice that position control is what we get as we make $k_s$ very large.

### What if We Can Measure the Force?

Let's go back to a robot that is not next to a wall but is being disturbed by something, for example a tool that is heavier than we thought or a person leaning on it. Suppose that $$\dot{\mathbf{x}}_{des} = 0$$ and that $$\mathbf{f}_e$$ is constant. Once the robot comes to a rest the damper is inactive, the spring is the only thing left to push back, and we are left with an error of:

$$
\mathbf{x} - \mathbf{x}_{des} = \frac{\mathbf{f}_e}{k_s}
$$

A soft robot sags. If we have a force sensor that gives us a measurement $$\hat{\mathbf{f}}_e$$, then we can subtract it from our control law:

$$
\mathbf{f} = k_s(\mathbf{x}_{des} - \mathbf{x}) + k_d(\dot{\mathbf{x}}_{des} - \dot{\mathbf{x}}) - \hat{\mathbf{f}}_e
\quad \quad \rightarrow \quad \quad
\mathbf{x} - \mathbf{x}_{des} = \frac{\mathbf{f}_e - \hat{\mathbf{f}}_e}{k_s}
$$

The error now depends on how well we measure the force rather than on the force itself, and it can be very small even with a soft spring. Be careful with this though! By canceling the external force we've removed the very thing that made the robot compliant. If the robot is pressed against a rigid wall, then it feels the wall push back, cancels this force by pushing harder, feels the wall push back even more, and so on. This is
a good idea when we'd like to reject a disturbance, and a bad idea when we'd like to be gentle.

If force sensors are so useful, then why don't we always use one? There are three reasons: they are expensive (a good 6-axis sensor can cost thousands of dollars), they can be fragile, and they need to be integrated into the robot, its wiring, and its software. It is remarkable that impedance control lets us be careful with forces without ever measuring them.

## Impedance Control for Articulated Serial-Link Robots

Next, let's generalize to an articulated serial-link robot. Let $\mathbf{x}$ denote the position of the end-effector. We'd like the
end-effector to behave as if it were a mass-spring-damper system:

$$
\mathrm{M}_{des}(\ddot{\mathbf{x}} - \ddot{\mathbf{x}}_{des}) + \mathrm{K}_d(\dot{\mathbf{x}} - \dot{\mathbf{x}}_{des}) + \mathrm{K}_p(\mathbf{x} - \mathbf{x}_{des}) = \mathbf{f}_e
$$

where $$\mathrm{M}_{des}$$, $\mathrm{K}_d$, and $\mathrm{K}_p$ are the inertia, damping, and stiffness matrices that we choose. All
three are symmetric and positive definite. This expression is called the target impedance. If we choose diagonal matrices, then we have one independent mass-spring-damper for each axis, and we can treat every axis separately. With
$$\mathrm{K}_p = \text{diag}(k_x, k_y, k_z)$$, the robot can be stiff along $x$ and soft along $z$ at the same time. The equations of motion of the robot are:

$$
\mathrm{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathrm{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) = \boldsymbol{\tau} + \mathrm{J}^T(\mathbf{q}) \mathbf{f}_e
$$

where we've used the transpose of the Jacobian to map the force at the end-effector to the joints, as we derived in
[Preliminaries](../mechanics/preliminaries.md). Our task is to choose the joint torques $\boldsymbol{\tau}$.

### Simple Impedance Control

The simplest approach is to compute the force from the fictitious spring and damper at the end-effector, map it to the joints, and cancel gravity:

$$
\boldsymbol{\tau} = \mathrm{J}^T(\mathbf{q}) \left( \mathrm{K}_p(\mathbf{x}_{des} - \mathbf{x}) + \mathrm{K}_d(\dot{\mathbf{x}}_{des} - \dot{\mathbf{x}}) \right) + \mathbf{g}(\mathbf{q})
$$

This controller is surprisingly powerful given how simple it is. We do not need to solve inverse kinematics or invert the Jacobian,
so nothing blows up near singular configurations. We also do not need to measure the contact force. All we need is the forward kinematics, the Jacobian, and a model of gravity.

What we give up is the choice of inertia. To see what inertia the environment feels when it pushes on the end-effector, assume that
the robot is at rest. The force $\mathbf{f}_e$ results in the joint accelerations $\ddot{\mathbf{q}} = \mathrm{M}^{-1}\mathrm{J}^T\mathbf{f}_e$ and
the end-effector accelerates with $\ddot{\mathbf{x}} = \mathrm{J}\ddot{\mathbf{q}}$, so:

$$
\mathbf{f}_e = \Lambda(\mathbf{q})\ddot{\mathbf{x}} \quad \text{where} \quad \Lambda(\mathbf{q}) = (\mathrm{J}\mathrm{M}^{-1}\mathrm{J}^T)^{-1}
$$

$\Lambda(\mathbf{q})$ is the inertia of the robot as seen from the end-effector ([Khatib, 1987](../references.md#khatib1987)). It depends on
the configuration of the robot and is different along different directions.

<figure>
<p align="center">
  <img src="figures/impedance-two-link.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Simple impedance control of a two-link arm. <b>Left Panel:</b> The arm reaches for a wall that is closer than expected, so
  the desired position ends up 2 cm inside of the wall. <b>Right Panel:</b> The contact force for three choices of stiffness. The dashed
  lines are the forces predicted by our two springs in series, and the spike at first contact is due to the impact.
</figcaption>
</figure>

Fig. 2 shows this controller on the two-link arm from [Preliminaries](../mechanics/preliminaries.md). The wall is 2 cm closer than the arm
expects. The arm makes the same mistake in all three cases, but the force it settles to is very different: about 4 N with the lowest
stiffness and nearly 100 N with the highest. This is exactly what we predicted for the point robot. You'll also notice a spike in the
contact force when the arm first touches the wall. This is due to the impact, and it depends on how fast the arm is moving,
its inertia $\Lambda(\mathbf{q})$, and the stiffness of the wall rather than on the stiffness we choose. This is why it is a good idea to slow down before making contact, even with a very soft robot.

### Shaping the Inertia

If we'd like to choose the inertia as well, then we need to cancel out the dynamics of the robot. First, we solve the target impedance
for the acceleration we'd like the end-effector to have:

$$
\ddot{\mathbf{x}}_{cmd} = \ddot{\mathbf{x}}_{des} + \mathrm{M}_{des}^{-1}\left( \mathrm{K}_d(\dot{\mathbf{x}}_{des} - \dot{\mathbf{x}}) + \mathrm{K}_p(\mathbf{x}_{des} - \mathbf{x}) + \mathbf{f}_e \right)
$$

Next, we take the time derivative of $\dot{\mathbf{x}} = \mathrm{J}\dot{\mathbf{q}}$ to relate the accelerations of the joints and the end-effector,
$\ddot{\mathbf{x}} = \mathrm{J}\ddot{\mathbf{q}} + \dot{\mathrm{J}}\dot{\mathbf{q}}$. The torques that produce the acceleration we'd like are then:

$$
\boldsymbol{\tau} = \mathrm{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) + \mathrm{J}^T \left( \Lambda(\mathbf{q})(\ddot{\mathbf{x}}_{cmd} - \dot{\mathrm{J}}\dot{\mathbf{q}}) - \mathbf{f}_e \right)
$$

You can check this by replacing $\boldsymbol{\tau}$ into the equations of motion, where everything cancels out except for
$$\ddot{\mathbf{x}} = \ddot{\mathbf{x}}_{cmd}$$. This controller gives us the exact target impedance, but it comes at a cost: we need an accurate
model of the robot, we need to stay away from singular configurations, and we need to measure $\mathbf{f}_e$ with a force sensor.

There is an interesting special case. If we do not try to change the inertia, i.e. we choose $$\mathrm{M}_{des} = \Lambda(\mathbf{q})$$, then the two
terms with $\mathbf{f}_e$ cancel each other out and we no longer need the force sensor. **We need to measure the contact force only if we want
the robot to feel lighter or heavier than it actually is.**

We close with two notes. First, if the robot has more joints than it needs for the task (e.g. a 7 joint arm), then the joints can move without
moving the end-effector. It is common to add a second controller that takes care of this motion using torques that do not accelerate the
end-effector ([Khatib, 1987](../references.md#khatib1987)). Second, we have only discussed the position of the end-effector. Just as with
DMPs, orientations in 3D require us to replace the difference $$\mathbf{x}_{des} - \mathbf{x}$$ with a rotation error.

## A Note on Stability

Making contact can easily destabilize a robot, and you may have seen a robot chatter against a table. One of the most appealing
properties of impedance control is that we can say something about stability without knowing much about the environment. Consider the simple
impedance controller with a fixed $$\mathbf{x}_{des}$$ and let's write down the kinetic energy of the robot plus the energy stored in the fictitious spring:

$$
E = \frac{1}{2}\dot{\mathbf{q}}^T \mathrm{M}(\mathbf{q}) \dot{\mathbf{q}} + \frac{1}{2}(\mathbf{x}_{des} - \mathbf{x})^T \mathrm{K}_p (\mathbf{x}_{des} - \mathbf{x})
$$

Taking the time derivative and replacing the equations of motion (and using the fact that the Coriolis and centrifugal terms do no work), we find:

$$
\dot{E} = -\dot{\mathbf{x}}^T \mathrm{K}_d \dot{\mathbf{x}} + \mathbf{f}_e \cdot \dot{\mathbf{x}}
$$

The first term is the energy dissipated by the damper and is never positive. The second term is the power supplied by the environment. In other
words, the robot never creates energy on its own. Systems with this property are called _passive_. If the environment is also passive (e.g. tables,
mugs, and doors), then the total energy of the robot and its environment cannot grow when they touch, no matter how stiff or heavy the environment is.
See [Colgate and Hogan (1988)](../references.md#colgate1988) for a detailed treatment.

In practice, there are limits. Our controller runs at a finite rate, sensors are noisy and delayed, and the joints and links are not perfectly
rigid. All of these can add energy to the system, which limits how stiff we can make the robot and how much we can change its inertia.

## Choosing the Impedance

How should we choose the impedance? This depends on the task, but there are a few useful guidelines:

- **Stiff where we need accuracy, soft where we expect contact.** The stiffness does not need to be the same along every direction. To wipe a
  table, we choose a low stiffness along the normal of the table and a high stiffness along its surface. To insert a peg into a hole, we choose
  a high stiffness along the hole and a low stiffness in the lateral directions so that the hole can guide the peg.
- **Slow and soft where contact is likely, fast and stiff where it isn't.** We often know the axis along which we expect contact but not exactly where or when it will happen. Along this axis, we choose a low stiffness and move slowly. Along the others, there is nothing to run into and we can go for speed and accuracy.
- **Soft against stiff environments, stiff against soft environments.** [Hogan (1985c)](../references.md#hogan1985c) shows that if we'd like to
  trade off between contact forces and motion errors, then the impedance of the robot should be proportional to the admittance of the environment.
- **Enough damping.** For the point robot, $k_d = 2\sqrt{m k_s}$ results in a critically damped system that does not overshoot in free space. For
  an articulated robot, we can use $\Lambda(\mathbf{q})$ in place of $m$ as a starting point.

Another useful property is that impedances can be added together. Each impedance takes in the motion of the robot and returns a force, and forces
add up. For example, we can attach a spring that pulls the end-effector to its goal, and add a second one that pushes it away from an obstacle
whenever it gets too close. [Hogan (1985c)](../references.md#hogan1985c) uses this idea to avoid moving obstacles without planning a path.

## Admittance Control

So far, we've assumed that we can command the torques at the joints. Many robots, especially industrial ones, only accept position commands. We can
still make these robots compliant by turning the problem around: we measure the contact force $\mathbf{f}_e$ using a force sensor, simulate
how our mass-spring-damper system would respond to it, and send the resulting motion $$\mathbf{x}_{cmd}$$ to the position controller:

$$
\mathrm{M}_{des}(\ddot{\mathbf{x}}_{cmd} - \ddot{\mathbf{x}}_{des}) + \mathrm{K}_d(\dot{\mathbf{x}}_{cmd} - \dot{\mathbf{x}}_{des}) + \mathrm{K}_p(\mathbf{x}_{cmd} - \mathbf{x}_{des}) = \mathbf{f}_e
$$

This is called admittance control, since the robot now takes in force and returns motion. The strengths of the two approaches are complementary
([Ott et al., 2010](../references.md#ott2010)). Impedance control works well in contact with stiff environments but is less accurate in free space, where friction
in the joints goes uncorrected. Admittance control is accurate in free space and works well with soft environments but can become unstable in
contact with stiff ones. You'll recognize this from our earlier discussion: a rigid table is an admittance, and it does not pair well with another admittance.

Impedance control is what we reach for when we expect contact but don't know much about it. If we know which directions are in contact and which ones are free, then we can do better by controlling position along some of them and force along the others. This is the topic of [Force Control and Manipulation Sequences](force-control.md).
