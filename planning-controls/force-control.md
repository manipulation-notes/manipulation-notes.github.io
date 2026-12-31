---
layout: default
title: Force Control and Manipulation Sequences
math: true
---

# Force Control and Manipulation Sequences

[Impedance control](impedance.md) is always a compromise. If we make the robot stiff then it tracks positions accurately, but it pushes hard when it runs into something unexpected. If we make it soft then it is gentle, but it doesn't end up exactly where we'd like. When we don't know what is about to happen, this is a compromise that we're happy to make.

But what if we do know? When we polish a table, we know that the table is going to stay where it is and that we'll be in contact with it the entire time. When we turn a screw, we know which way it is going to move. In this section, we'll make use of this knowledge. We'll start with a controller that tracks position and force at the same time. Then, we'll learn how to decide which one to use along each direction, and finally
we'll put several of these together to perform tasks with more than one step.

## Hybrid Position/Force Control

Let's return to wiping a table. Along the surface of the table, nothing stops the robot from moving and we care about where the cloth goes. This calls for position control. Into the table, the robot can't move at all and we care about how hard it is pushing. This calls for force control. So, why not do both? In _hybrid position/force control_ ([Raibert and Craig, 1981](../references.md#raibert1981)), we split
the directions of motion into two sets and use a different controller for each one:

$$
\boldsymbol{\tau} = \mathrm{J}^T(\mathbf{q}) \left( \mathrm{S} \, \mathbf{f}_{pos} + (\mathrm{I} - \mathrm{S}) \, \mathbf{f}_{force} \right) + \mathbf{g}(\mathbf{q})
$$

The _selection matrix_ $\mathrm{S}$ is diagonal. It has a 1 for the directions where we control position and a 0 for the directions where we control force. For our table, with $z$ pointing along the normal, $\mathrm{S} = \text{diag}(1, 1, 0)$. We write everything in a frame that is aligned with the contact, not with the robot. For position we can use the same spring and damper as before, and for force a common choice is:

$$
\begin{aligned}
    \mathbf{f}_{pos} & = \mathrm{K}_p (\mathbf{x}_{des} - \mathbf{x}) + \mathrm{K}_d (\dot{\mathbf{x}}_{des} - \dot{\mathbf{x}}) \\
    \mathbf{f}_{force} & = \mathbf{f}_{des} + \mathrm{K}_i \int (\mathbf{f}_{des} - \mathbf{f}) \, dt - \mathrm{K}_v \dot{\mathbf{x}}
\end{aligned}
$$

where $\mathbf{f}$ is the force that the robot applies to the environment, measured with a force sensor. We ask for the force that we'd like, slowly correct for any error, and add some damping to keep things calm. You can think of this as an extreme version of impedance control, where we choose a very high stiffness along some directions and zero stiffness along the others.

Fig. 1 compares the two while the robot wipes a table that is tilted by $3^\circ$ more than it thinks. Both start with 5 N. The table rises by 2 cm along the way, and the impedance controller pushes harder and harder as the table compresses its spring. By the end, it pushes with 15 N. The hybrid controller lets the table push it up and holds 5 N the entire time. For reference, a stiff position controller
would have reached several hundred Newtons.

<figure>
<p align="center">
  <img src="figures/hybrid-wiping.png" style="width: 45vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> The force on a table that is tilted by $3^\circ$ more than expected. The impedance controller has a stiffness of $500 \; N/m$ and is given a desired position that would result in 5 N on a flat table. The hybrid controller is given a desired force of 5 N.
</figcaption>
</figure>

So should we always use hybrid control? Remember what happens to a force controller when it loses contact: it accelerates until it finds something to push against. **Hybrid control is a great choice when we know which contacts we'll have, and when they'll stay.** This is why you'll find it in tasks that are repetitive and predictable, such as polishing, deburring, and scrubbing. Impedance control is the safer choice when we aren't
sure.

## Which Directions Should We Control?

For a table, it is easy to see where we should control position and where we should control force. How about turning a crank, or a screwdriver? There is a systematic way of doing this that goes back to [Mason (1981)](../references.md#mason1981).

At any point during a task, the robot can translate along 3 axes and rotate about 3 axes. For each of these 6 directions there is a velocity and a force (or an angular velocity and a torque). As we saw in [Impedance Control](impedance.md), the robot can't choose both. One of them is decided by the environment, and we are free to choose the other:

- **Natural constraints** are the result of the mechanics and the geometry of the task. They hold no matter what we do. A table doesn't let us move into it, and there is nothing to push against when we move along it (if we ignore friction).
- **Artificial constraints** are the ones that _we_ choose in order to do the task. For example, we'd like to move along the table at 10 cm/s while pressing into it with 5 N.

**For every natural constraint on velocity there is an artificial constraint on force along the same direction, and vice versa.** So there are always 6 of each, and once we've written down the natural constraints we know exactly what is left for us to decide. The directions with a natural constraint on velocity are where we control force, and the rest are where we control position.

### Example: Turning a Crank

<figure>
<p align="center">
  <img src="figures/crank-screwdriver.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Two tasks and the frames that we use to describe them. (a) A crank with a handle that is free to spin about its own axis. (b) A screwdriver in the slot of a screw.
</figcaption>
</figure>

Consider the crank in Fig. 2a. The arm of the crank has a length $r$, and our robot holds on to the handle, which is free to spin about its own axis. We attach a frame to the handle with $z$ along the handle, $x$ along the arm, and $y$ along the direction in which the handle moves. This frame moves along with the crank. Let $\mathbf{v}$ and $\boldsymbol{\omega}$ denote the linear and angular velocity
of the hand, and let $\mathbf{f}$ and $\boldsymbol{\tau}$ denote the force and torque that it applies.

Let's go through the directions one by one. We cannot pull the handle up or down, so $v_z = 0$. We cannot make the arm longer or shorter, so $v_x = 0$. We cannot tip the handle over, so $\omega_x = \omega_y = 0$. If we neglect friction, then the crank turns freely and nothing resists a push along $y$, so $f_y = 0$. The handle spins freely, so $\tau_z = 0$. These are our 6 natural constraints. Now we fill in the rest:

| Direction | Natural | Artificial | Why? |
|---|---|---|---|
| $x$ | $v_x = 0$ | $f_x = 0$ | Pulling on the arm is wasted effort |
| $y$ | $f_y = 0$ | $v_y = r \alpha$ | This is the task: turn the crank |
| $z$ | $v_z = 0$ | $f_z = 0$ | Pushing down on the handle is wasted effort |
| rotation about $x$ | $\omega_x = 0$ | $\tau_x = 0$ | Trying to tip the handle is wasted effort |
| rotation about $y$ | $\omega_y = 0$ | $\tau_y = 0$ | Same here |
| rotation about $z$ | $\tau_z = 0$ | $\omega_z = \alpha$ | The hand turns along with the crank |

where $\alpha$ is how fast we'd like to turn the crank. You'll notice that most of the artificial constraints are zeros. They tell the robot not to fight the crank. A robot with a stiff position controller that is off by a few millimeters would do exactly that, and either the crank, the gripper, or the robot would lose. The last row is a choice too. Since the handle spins freely, we could also choose $$\omega_z = 0$$ and keep the orientation of the hand
fixed.

### Example: Turning a Screwdriver

In Fig. 2b, the $z$-axis points up along the screwdriver and the $y$-axis is along the slot of the screw. The sides of the slot stop the blade from moving along $x$, but nothing stops it from slipping out along $y$. The natural and artificial constraints are:

| Direction | Natural | Artificial | Why? |
|---|---|---|---|
| $x$ | $v_x = 0$ | $f_x = 0$ | Don't push against the sides of the slot |
| $y$ | $f_y = 0$ | $v_y = 0$ | Don't slip out of the slot |
| $z$ | $v_z = 0$ | $$f_z = -f_{des}$$ | Press down to keep the blade in the slot |
| rotation about $x$ | $\omega_x = 0$ | $\tau_x = 0$ | Don't tilt the screwdriver |
| rotation about $y$ | $\omega_y = 0$ | $\tau_y = 0$ | Same here |
| rotation about $z$ | $\tau_z = 0$ | $\omega_z = \alpha$ | This is the task: turn the screw |

Look at $\tau_z = 0$. This says that the screw turns without any resistance. If you've ever put together furniture then you know that this is not the case! Similarly, $v_z = 0$ ignores that the screw moves down as we turn it. These are approximations that make it easy to write down the constraints. In practice, we choose $\alpha$ and the controller applies whatever torque is needed, up to a limit. When
the torque goes above the limit, the screw is tight and we stop.

## A Task with Several Steps: Peg Insertion

So far, the contacts didn't change during the task. Most tasks are not like this. The classic example is inserting a peg into a hole. It sounds like a toy problem, but think of putting a key in a lock, plugging in a USB cable, or assembling furniture. It is everywhere, and a large part of what industrial robots do is some version of it.

We'll break the task down into steps where the contacts stay the same, as shown in Fig. 3. For each of these we write down natural and artificial constraints as before. The new ingredient is the _termination condition_, which tells us when a step is complete. We'll assume that the peg is round and that the walls have no friction. As shown in the figure, the $z$-axis points down.

<figure>
<p align="center">
  <img src="figures/peg-insertion.png" style="width: 70vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> The four steps of inserting a peg. The arrows show the motion and force that we choose.
</figcaption>
</figure>

**(a) Approach.** Nothing is in contact, so all of the forces and torques are zero whether we want it or not. We get to choose all of the velocities, and we choose to move straight down.

- Natural: $f_x = f_y = f_z = 0$ and $\tau_x = \tau_y = \tau_z = 0$
- Artificial: $v_x = v_y = 0$, $v_z = \alpha$, and $\omega_x = \omega_y = \omega_z = 0$
- Terminate when: we feel the surface, $f_z > 0$

**(b) Search.** The peg is on the surface, but we don't know exactly where the hole is. We press down lightly to stay in contact and slide until we find it.

- Natural: $v_z = 0$, $\omega_x = \omega_y = 0$, $f_x = f_y = 0$, and $\tau_z = 0$
- Artificial: $f_z = \eta$ where $\eta > 0$, $\tau_x = \tau_y = 0$, $v_x = \beta$, $v_y = \gamma$, and $\omega_z = 0$
- Terminate when: the peg drops, $v_z > 0$

**(c) Insert.** The walls of the hole now hold the peg from the sides. We push down and let the hole guide us.

- Natural: $v_x = v_y = 0$, $\omega_x = \omega_y = 0$, $f_z = 0$, and $\tau_z = 0$
- Artificial: $f_x = f_y = 0$, $\tau_x = \tau_y = 0$, $v_z = \delta$, and $\omega_z = 0$
- Terminate when: we hit the bottom, $v_z = 0$ and $f_z$ is large

**(d) Seated.** The peg can't go any further. We stop pushing and open the gripper. If we'd like to take the peg out instead, then the constraints are the same as in (c) but with $v_z < 0$, and we're done when nothing holds the peg from the sides anymore.

- Natural: $v_x = v_y = v_z = 0$, $\omega_x = \omega_y = 0$, and $\tau_z = 0$
- Artificial: $f_x = f_y = f_z = 0$, $\tau_x = \tau_y = 0$, and $\omega_z = 0$

Notice how each step prepares the next one. In step (b) we don't avoid contact with the surface, we use it. The surface removes the uncertainty along $z$, and we only have to search in the plane. This is what you do when you plug in a cable behind your desk without looking.

Two notes on the search. First, $\beta$ and $\gamma$ are the most interesting numbers in the entire task and we didn't say how to choose them. If we have a guess for where the hole is and how uncertain we are, then a common strategy is to slide along a spiral that starts at our best guess and slowly covers the region where the hole could be. Second, if we had set $\eta = 0$, then nothing would hold the peg against the surface and we could
drift away without noticing.

### Monitoring

It is important that we are always watching. At every moment, a separate piece of code checks for the termination condition of the current step, and switches to the next one when it is met. These conditions are often called _guards_, and a motion that runs until a guard is triggered is called a _guarded move_. In code, this looks like:

```
step = approach
while step is not done do
    measure f, v
    apply the artificial constraints of step
    if the guard of step is triggered then
        step = next(step)
    if nothing has happened for too long then
        step = recover(step)
```

The last two lines are easy to forget and in practice they matter as much as the rest. What if the peg never finds the hole? What if it gets stuck halfway?

### What About Friction?

We assumed that the walls have no friction, and this is where the simple picture breaks down. A peg that enters the hole at a slight angle touches it at two points. With friction, each one of these contacts can provide any force inside of its friction cone, and these forces can balance whatever we apply to the peg. The harder we push, the harder the walls push back. This is known as _jamming_ and _wedging_, and you've experienced it if you've ever tried to
close a drawer by pushing on one of its corners.

[Whitney (1982)](../references.md#whitney1982) analyzed this problem and showed how to choose the compliance of the gripper to avoid it. The idea is to make the peg behave as if it was being _pulled_ in from its tip rather than pushed in from the top. A lateral force at the tip should only make it translate, and a torque should only make it rotate about the tip. This can be done with a clever arrangement of springs called a _remote center of compliance_, which is a purely
mechanical device with no sensors or motors. It fits between the robot and its gripper, and it is one of the reasons why peg insertion is a "solved problem" on assembly lines. With impedance control, we can do the same in software.

## Notes on This Paradigm

This way of thinking is over 40 years old and it is still incredibly useful. It is also important to understand its limits:

- **It is a very geometric argument.** We assumed that we know the geometry well enough to write down the constraints, and the location of everything well enough to use them. In other words, near perfect perception.
- **It ignores friction.** We've seen what this can lead to.
- **It is manual.** A person looked at the task, broke it down into steps, and wrote down the constraints and the guards for each one.

Each one of these limits is a research direction:

1. **Where do the steps come from?** We chose four steps for the peg, and someone else may choose three or six. The decomposition is not unique. Can the robot find it? This is studied in _Task and Motion Planning_ ([Garrett et al., 2020](../references.md#garrett2020)), which searches over sequences of steps and the motions within them together, and in hierarchical reinforcement learning, which tries to learn the steps from experience.
2. **What if we can't write down the constraints?** For tying your shoelaces, what are the natural constraints? If we cannot describe a step using simple constraints, then we may be able to learn a policy for it that maps what the robot sees and feels to its actions. This is where [Learning](../learning/imitation-learning.md) comes in.
3. **What if we are uncertain?** The search in step (b) is a hand-designed answer to uncertainty. In general, we'd like the robot to reason about what it doesn't know and to take actions that help it find out. This starts with knowing how uncertain we are, which we'll cover in [State Estimation Through Contact](../perception/state-estimation.md).

## Have We Solved Manipulation?

Let's take stock of what we have:

- [DMPs](dmps.md) give us robot motion that we can shape using demonstrations.
- [Impedance control](impedance.md) keeps the robot and everything around it safe when there are forces that we did not expect.
- Hybrid position/force control is the extreme version of this for when we know the contacts.
- Natural and artificial constraints tell us which one of these to use along which direction, and guards tell us when to switch.
- [Planning pushes](push-planning.md) and [planning through contact](contact-planning.md) take care of the motion of the object, since robot control is not object control.

These are enough to build systems that do impressive things in structured environments, where we know the objects and where they are. The word "structured" is doing a lot of work in this sentence. In your kitchen, nobody tells the robot where the mug is, what it weighs, or whether it is full. The robot has to find this out by itself, and this is the topic of [the next part of the notes](../perception/pose-estimation.md).
