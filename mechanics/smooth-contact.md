---
layout: default
title: Smooth Contact Models
math: true
---

# Smooth Contact Models

In [Dynamic Frictional Interactions](dynamic-interactions.md), we treated contact as perfectly rigid and arrived at an LCP. In
this section, we relax this assumption. Relaxed (or smooth) contact models are what you'll find inside many of the simulators
used in robotics today, and this means that they are also the contact models that many of our learned policies are trained in. Our
goal is to understand what these models compute, why they were chosen, and what they get wrong. We'll focus on
two simulators: MuJoCo and NVIDIA's Isaac. For a careful side-by-side comparison of contact models and their solvers, we refer the
interested reader to the excellent texts by [Le Lidec et al. (2023)](../references.md#lelidec2023) and
[Andrews et al. (2022)](../references.md#andrews2022).

## Why Relax Contact?

At the heart of the LCP is an either/or statement: either there is distance between the objects or there is a force between them. This is an
accurate description of rigid contact, but it makes our lives difficult in three ways:

1. **It can be hard to solve.** With Coulomb friction, the LCP is not a convex problem and it may have more than one solution. A
   robot hand holding an object can easily have dozens of contacts, and in learning we want to simulate thousands of these hands at once.
2. **It has no useful gradients.** If a finger is not touching an object, then a small change to the motion of the finger does nothing to the object.
   The gradient is zero, and it tells us nothing about how to move the finger to make contact.
3. **It is an approximation too.** As we discussed in [Preliminaries](preliminaries.md), all objects deform to some extent and contact
   happens over patches rather than points. Rigid contact cannot tell us how the load is shared between several contacts. A
   four-legged table is a good example: there are many ways to split the weight between the legs that all satisfy the rigid-body equations.

Smooth contact models give up a little bit of physical accuracy in return for problems that are easier to solve. The question we should always ask is how much we gave up.

## The Normal Force

Let's put friction to the side and start with the normal force $f_n$ between two objects separated by the distance $\psi$. Fig. 1 shows three
ways of relating the two.

<figure>
<p align="center">
  <img src="figures/smooth-contact-laws.png" style="width: 50vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Three models for the normal force as a function of distance. The spring only pushes once the objects penetrate (shaded). The relaxed
  complementarity model never penetrates, but it pushes before the objects touch.
</figcaption>
</figure>

**Rigid contact** is the complementarity constraint that we already know:

$$
\psi \geq 0 \quad \perp \quad f_n \geq 0
$$

**Relaxed complementarity** replaces the zero on the right hand side of $\psi f_n = 0$ with a small positive number:

$$
\psi f_n = \kappa, \quad \quad \psi > 0, \quad f_n > 0
$$

The corner in Fig. 1 is now a smooth curve, and we recover rigid contact as $\kappa \to 0$. The price we pay is that there is always some force at a distance, as if
the objects were magnets that repel each other. This idea is popular in planning because it provides gradients before contact is made.

**A spring and damper** allows the objects to penetrate, and pushes them apart when they do:

$$
f_n = \max(0, \; -k_s \psi - k_d \dot{\psi})
$$

We've used the same trick for robots in [DMPs](../planning-controls/dmps.md) and [Impedance Control](../planning-controls/impedance.md). It is
the simplest model of the three, and we can think of it as an approximation to the deformation of real objects. An object with mass $m$ resting on the ground sinks in by
$mg/k_s$. To keep this small we need a large stiffness, and this is where the trouble starts. If we integrate the equations of motion the way we did in our simulation algorithm, then an
undamped spring is only stable if:

$$
\Delta t < 2 \sqrt{\frac{m}{k_s}}
$$

For example, say that a finger presses on a 100 g object with $10 \; N$ and we'd like to keep the penetration below 0.1 mm. This requires $k_s = 10^5 \; N/m$, and a time-step
smaller than 2 ms. Lighter objects and stiffer contacts need even smaller time-steps.

### Making the Spring Implicit

There is a way around the time-step limit and it takes us right back to the LCP. Rather than computing the spring force from where the object is now, let's compute it from where the object will
be at the _end_ of the time-step. To do this, we use $$\psi_{t+1} \approx \psi_t + \Delta t \, \mathrm{J}_n^T \mathbf{v}_{t+1}$$. The spring force is then:

$$
f_n = -k_s (\psi_t + \Delta t \, \mathrm{J}_n^T \mathbf{v}_{t+1}) - k_d \, \mathrm{J}_n^T \mathbf{v}_{t+1}
$$

If we collect the terms, and remember that the spring can only push, we can write:

$$
f_n \geq 0 \quad \perp \quad \mathrm{J}_n^T \mathbf{v}_{t+1} + R \, f_n + \frac{k_s}{\Delta t \, k_s + k_d} \psi_t \geq 0
\quad \quad \text{where} \quad R = \frac{1}{\Delta t \, k_s + k_d}
$$

Compare this to the non-penetration constraint of our LCP, $$f_n \geq 0 \perp \mathrm{J}_n^T \mathbf{v}_{t+1} \geq 0$$. There are two new terms:

- $R \, f_n$ makes the contact _compliant_. The harder we push, the more the contact gives. In the LCP, it adds a positive number to the diagonal of $\mathrm{V}$.
- The $\psi_t$ term _stabilizes_ the contact. If the objects are penetrating ($\psi_t < 0$), then it asks for a velocity that separates them.

You'll notice that a very stiff spring is no longer a problem. It just makes $R$ very small, and in the limit we recover rigid contact. **A rigid contact and an implicit spring are the
same constraint with different values of $R$.** Almost every simulator has some version of these two terms (if you've used the Open Dynamics Engine, these are its CFM and ERP parameters).

## Friction: From the LCP to a Convex Problem

Now let's bring friction back. In our discussion of the LCP, we saw that the optimality conditions of a convex quadratic program with constraints $\mathrm{A}\mathbf{x} \geq \mathbf{b}$ are themselves an LCP with:

$$
\mathrm{V} = \begin{bmatrix} \mathrm{Q} & -\mathrm{A}^T \\ \mathrm{A} & 0 \end{bmatrix}
$$

Take another look at the $\mathrm{V}$ we derived for contact:

$$
\mathrm{V} = \begin{bmatrix}
    \Delta t \, \mathrm{J}_n^T \mathrm{M}^{-1} \mathrm{J}_n & \Delta t \, \mathrm{J}_n^T \mathrm{M}^{-1} \mathrm{D} & 0 \\
    \Delta t \, \mathrm{D}^T \mathrm{M}^{-1} \mathrm{J}_n & \Delta t \, \mathrm{D}^T \mathrm{M}^{-1} \mathrm{D} & \mathbf{e} \\
    \mu & -\mathbf{e}^T & 0
\end{bmatrix}
$$

This is so close! The bottom row is the friction cone, so $$\mathrm{A} = \begin{bmatrix} \mu & -\mathbf{e}^T \end{bmatrix}$$. For the optimality conditions of a quadratic program,
the last column should then be $$-\mathrm{A}^T = \begin{bmatrix} -\mu & \mathbf{e}^T \end{bmatrix}^T$$. All of the entries match except for the one in the top right corner, which should be $-\mu$ and is
instead zero. This one entry is what makes Coulomb friction difficult.

So what happens if we just put $-\mu$ there? This is the relaxation proposed by [Anitescu (2006)](../references.md#anitescu2006). The contact forces are now the solution to a convex problem:

$$
\begin{aligned}
    \min_{\mathbf{f}_c} \quad & \frac{1}{2} \mathbf{v}_{t+1}^T \mathrm{M} \mathbf{v}_{t+1} \\
    \text{s.t.} \quad & \lvert f_t \rvert \leq \mu f_n
\end{aligned}
$$

where $$\mathbf{v}_{t+1}$$ is given by our equations of motion as before (we've assumed no restitution to keep things simple). In words: out of all of the forces in the friction cone, contact
picks the one that leaves the object with the least kinetic energy. This problem always has a solution, the solution for $$\mathbf{v}_{t+1}$$ is unique, and we have very good algorithms for finding it.

### What Did We Give Up?

By changing the top right entry, we changed the first row of the LCP. The non-penetration constraint is now:

$$
f_n \geq 0 \quad \perp \quad \mathrm{J}_n^T \mathbf{v}_{t+1} - \mu \lambda \geq 0
$$

Recall that $\lambda$ is the tangential speed of the contact point. If the contact is sticking, then $\lambda = 0$ and nothing has changed. If the contact is sliding, then
the object must move _away_ from the surface with velocity $\mu \lambda$.

Let's return to our example of the point mass sliding to a stop, where $m = 1$, $\mu = 0.5$, $$\mathbf{v}_t = (0.8, 0)$$, $g = 10 \; m/s^2$, and $\Delta t = 0.1 \; s$. The LCP gave us $$\mathbf{v}_{t+1} = (0.3, 0)$$.
The convex problem gives us:

$$
f_n = 11.2, \quad f_{t,1} = 0, \quad f_{t,2} = 5.6, \quad \lambda = 0.24, \quad \mathbf{v}_{t+1} = (0.24, \; 0.12)
$$

The friction force is still on the boundary of the friction cone and still opposes the motion. However, the normal force is larger than the weight of the mass and it is lifting off as it slides. If the
simulator also keeps track of the distance (using the $\psi_t$ term from above), then the mass doesn't fly away. It glides over the surface at a height of $\mu \, \Delta t \, \lambda$. For an object that slides
at 10 cm/s with a more typical time-step of 2 ms, this is only 0.1 mm. **The convex relaxation is exact when objects stick, and it lets them glide on a thin cushion when they slide.**

## MuJoCo

MuJoCo ([Todorov et al., 2012](../references.md#todorov2012); [Todorov, 2014](../references.md#todorov2014)) combines the two ideas we have just discussed: a convex problem for friction, and compliance. Its
[documentation](https://mujoco.readthedocs.io/en/stable/computation/index.html) is excellent and worth reading in full. Here, we'll translate the main idea into our notation.

MuJoCo works with accelerations rather than velocities. Let $$\mathrm{A} = \mathrm{J}_c^T \mathrm{M}^{-1} \mathrm{J}_c$$, which maps a contact force to the acceleration it causes at the contact point. Further, let $$\mathbf{a}_u$$ denote the acceleration that
the contact point would have if there were no contact forces. The contact forces are the solution to:

$$
\begin{aligned}
    \min_{\mathbf{f}_c} \quad & \frac{1}{2} \mathbf{f}_c^T (\mathrm{A} + \mathrm{R}) \mathbf{f}_c + \mathbf{f}_c^T (\mathbf{a}_u - \mathbf{a}_{ref}) \\
    \text{s.t.} \quad & \mathbf{f}_c \in \text{friction cone}
\end{aligned}
$$

The two new terms play the same roles as before. $\mathrm{R}$ is a diagonal matrix that makes the contact compliant. Since it is positive, the contact forces are now unique, even for our four-legged table. The reference acceleration
$$\mathbf{a}_{ref}$$ is a spring and damper that stabilizes the contact:

$$
a_{ref,n} = -b \, \dot{\psi} - k \, \psi, \quad \quad a_{ref,t} = -b \, v_t
$$

where $v_t$ is the tangential velocity of the contact point. Note that there is no spring along the tangent, only a damper. We'll see why this matters in a moment.

The clever part is how $\mathrm{R}$ is chosen. It is set using a number $0 < d < 1$ called the _constraint impedance_:

$$
\mathrm{R} = \frac{1 - d}{d} \, \text{diag}(\mathrm{A})
$$

For a single contact direction whose force is inside of the friction cone, the solution is then:

$$
a = (1 - d) \, a_u + d \, a_{ref}
$$

The acceleration of the contact point is a blend of what would have happened without contact and what the spring and damper ask for. If $d$ is close to 1, then the contact is very hard. If $d$ is close to 0,
then it may as well not be there. In MuJoCo, $d$ is set using the parameter `solimp`, and $k$ and $b$ are set using `solref`. By default, `solref` takes in a time constant $T_c$ and a damping ratio $\zeta$ rather than a stiffness and
damping.

This gives us two quantities that we can compute by hand and that are very important for manipulation.

**Penetration:** For an object resting on the ground, $a = 0$ and $a_u = -g$. If $d$ is constant, then solving for the distance gives:

$$
\psi = -\frac{1 - d}{d \, k} \, g = -(1 - d) \, T_c^2 \, \zeta^2 \, g
$$

where the second expression uses MuJoCo's definition of $k$. For $d = 0.95$, $T_c = 0.02 \; s$, and $\zeta = 1$ this is 0.2 mm. You'll notice that the mass does not appear. A feather and an anvil sink into the ground by the same amount! This
is because the stiffness scales with the mass of the object. It also means that if we _press_ on a light object, then it sinks much further. If we press on a 50 g object with $10 \; N$ then $a_u = -210 \; m/s^2$ and the penetration is 4.2 mm. Large forces on
light objects is exactly what we do in manipulation.

**Creep:** Suppose that a contact needs to provide a tangential force to keep an object from sliding, and that this force is well inside of the friction cone. Coulomb friction says that the contact sticks. But, for our compliant contact to provide a force,
$a_{ref,t}$ must be non-zero. Since there is only a damper along the tangent, this requires $v_t \neq 0$. **In MuJoCo, an object that should be sticking always slides a little.**

How much is a little? Fig. 2 shows a 200 g block that is held between two fingers, simulated in MuJoCo. Each finger pushes with $4 \; N$ and $\mu = 1$, so friction can support four times the weight of the block. With the default
settings, it slips by 33 mm in 10 s. The documentation recommends using elliptic friction cones and increasing the parameter `impratio`, which makes the contact harder along the tangent than along the normal. With `impratio` set to 10,
the block slips by 1.8 mm.

<figure>
<p align="center">
  <img src="figures/smooth-contact-creep.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> A block held between two fingers slowly slips in MuJoCo, even though it is well inside of the friction cone. The settings of the contact model change how fast it slips.
</figcaption>
</figure>

## Isaac

NVIDIA's [Isaac Gym](../references.md#makoviychuk2021) and its successor [Isaac Lab](../references.md#isaaclab2025) run thousands of robots in parallel on a GPU, which is what makes much of the reinforcement learning in
[Reinforcement Learning](../learning/reinforcement-learning.md) practical. Isaac Lab lets you choose between two physics engines and they do not use the same contact model.

**PhysX** starts from the rigid contact and Coulomb friction that we know, rather than from a smoothed version of it. What it relaxes is the _solution_. Instead of solving for all of the contacts together, it visits them one at a time. At each contact it computes the
force that satisfies the constraints of that contact while keeping all of the others fixed, and then it moves on to the next one. This is called projected Gauss-Seidel (PGS). It does this for a fixed number of iterations, 4 by default for positions, and whatever error is left
stays in the simulation. The error looks a lot like compliance: objects penetrate and grasps slip. This gets worse when a heavy object rests on a light one, since it takes many more iterations for the forces to settle. PhysX also has a second solver called temporal Gauss-Seidel (TGS), which
divides the time-step into smaller substeps rather than iterating on one large step. This turns out to be a much better use of the same amount of compute, see [Macklin et al. (2019)](../references.md#macklin2019).
If you want a contact that is soft on purpose, PhysX has an option for compliant contact, which is the implicit spring and damper we derived above.

**Newton** is a newer engine that brings together several solvers. One of these is MuJoCo Warp, a version of MuJoCo that runs on the GPU. In this case, everything we said about MuJoCo carries over, including the creep.

Here is a summary of how the different models compare:

| | Rigid (LCP) | MuJoCo | PhysX |
|---|---|---|---|
| Normal force | Complementarity | Compliant | Complementarity, with an option for compliant |
| Friction | Coulomb | Coulomb, made convex | Coulomb, applied per contact patch |
| Contact forces are unique | Not always | Yes | Depends on where the iterations stop |
| Sticking contacts | Stick | Creep slowly | Stick, if there are enough iterations |
| Solved | Exactly | To a tolerance | For a fixed number of iterations |

**Two simulators with the same coefficient of friction can disagree on whether a grasp holds.** If you move a policy from one simulator to another, or to the real world, this is one of the first places to look.

## Contact Patches

So far, all of our contacts have been points. In [Planar Pushing](pushing.md) we saw that patches behave differently, for example a patch can resist torque and a point cannot. One approach is to use many points, but then the
result depends on where we put them. As an object rolls, the points appear and disappear and the contact force jumps.

An elegant alternative is the pressure field model of [Elandt et al. (2019)](../references.md#elandt2019), also known as hydroelastic contact. Imagine that each object is filled with a fluid-like pressure that is zero at its surface and increases as we move inside. When
two objects overlap, we look for all of the points where the two pressures are equal. These points form a surface $\mathcal{S}$, and we treat this as the contact patch. We find the contact force and torque by adding up the pressure $p$ over the patch:

$$
\mathbf{f}_n = \int_{\mathcal{S}} p \, \mathbf{n} \, dA, \quad \quad \boldsymbol{\tau}_n = \int_{\mathcal{S}} \mathbf{r} \times p \, \mathbf{n} \, dA
$$

where $\mathbf{n}$ is the normal to the surface and $\mathbf{r}$ is the vector from our reference point. Friction is added in the same way, by applying Coulomb's law to each small piece of the patch. The result changes smoothly as the objects move, and it is much cheaper than simulating how the
objects truly deform. [Masterjohn et al. (2021)](../references.md#masterjohn2021) show how to use this model in a time-stepping simulator. This idea is also a very good starting point for simulating tactile sensors, which are soft and make contact over patches. We'll return to
this when we discuss [HydroShear](../learning/reinforcement-learning.md#hydroshear).

## Gradients Through Contact

Let's now look at the second difficulty with rigid contact, gradients. Consider a finger that moves to position $u$ and an object at position $x$ that lies in front of it. If the finger reaches the object, it pushes the object along with it and otherwise nothing happens (we're assuming
[quasi-static](pushing.md) motion):

$$
x' = \max(x, u)
$$

The gradient $$\partial x' / \partial u$$ is 1 if we make contact and 0 if we do not. If we'd like to find a $u$ that moves the object to a goal and our first guess does not make contact, then the gradient is no help at all. There are two ways of
smoothing this out.

**Smooth the model:** If we use the relaxed complementarity from above, and assume that the object moves in proportion to the force applied to it, then its motion is the solution to:

$$
(x' - x)(x' - u) = \kappa
$$

**Smooth the outcome:** Alternatively, we can keep the rigid contact model and add noise to our action. On average, the object moves to:

$$
\mathbb{E}[\max(x, u + w)] = x + \sigma \left( \phi(z) + z \, \Phi(z) \right), \quad \quad z = \frac{u - x}{\sigma}
$$

where $$w \sim \mathcal{N}(0, \sigma^2)$$, and $\phi$ and $\Phi$ are the density and the cumulative distribution of the standard normal distribution. The gradient of this expression is just $\Phi(z)$, which is the probability that the finger makes contact! Fig. 3 shows that both
approaches do almost the same thing.

<figure>
<p align="center">
  <img src="figures/smooth-contact-gradients.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> <b>Left Panel:</b> The motion of the object as a function of where we send the finger. <b>Right Panel:</b> The gradient. Both types of smoothing provide a gradient before the finger makes contact.
</figcaption>
</figure>

The second approach should look familiar if you've worked with reinforcement learning, where policies are random and we optimize the average outcome. [Pang et al. (2022)](../references.md#pang2022) argue that this is one of the reasons why reinforcement learning has worked so well for
contact-rich manipulation, and that model-based planners can benefit from the same idea. There is an important caveat. Having a differentiable simulator does not mean that its gradients are useful. [Suh et al. (2022)](../references.md#suh2022) show that when contact is stiff,
gradients computed through the simulator can be so noisy or biased that we are better off just sampling.

## Shortcomings

Smooth contact models are incredibly useful, but they are easy to misuse. Here are some of the things to look out for:

- **Penetration.** A few millimeters is nothing for a walking robot but it is larger than the clearance of most insertion tasks.
- **Creep.** An object that slips slowly out of the hand may not matter for a 1 s grasp. It matters if we'd like to hold a tool for a minute.
- **Force at a distance.** Models that push before contact can move objects that the robot never touches.
- **Parameters that are not material properties.** We cannot look up the value of `solimp` for wood. These parameters are often chosen to keep the simulation fast and stable. If we want them to match an object, we need to
  estimate them from data (see [State Estimation Through Contact](../perception/state-estimation.md)).

A useful habit is to repeat your simulation with half of the time-step and with harder contacts. If your conclusions change, then they are about the simulator and not about the physics. This is especially important when we use the simulator to train a
policy, since a policy will happily exploit any of these shortcomings if doing so helps it to complete its task.
