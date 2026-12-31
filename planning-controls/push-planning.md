---
layout: default
title: Planning Pushes and Model-Predictive Control
math: true
---

# Planning Pushes and Model-Predictive Control

In [Planar Pushing](../mechanics/pushing.md), we learned how an object responds to a push. Now, let's turn this around: given an object on a table and a goal, find a sequence of pushes that takes the object there. This is a wonderful first planning problem. It is simple enough that we can draw the solution on a napkin, and yet it has most of what makes manipulation planning
difficult.

We'll use [stable pushing](../mechanics/pushing.md#stable-pushing), where the robot pushes with a flat edge and the object moves as though it was glued to the robot. We do have to be careful to stay within the motion cone, otherwise the glue comes off.

## How Hard Can it Be?

Let's count. Our system is a robot arm and an object on a table.

1. **How many degrees of freedom are there?** The arm has 6 or 7 joints and the object adds 3 more, for a total of 9 or 10.
2. **How many of them can we actuate?** Only the 6 or 7 joints of the robot. The object has no motors.
3. **Can we accelerate the system in any direction that we'd like?** No! We have more degrees of freedom than motors.

A system like this is called _underactuated_. It doesn't mean that we can't get the object to the goal. It means that we can't always go there directly, and that we have to plan. You've experienced this if you've ever parallel parked a car. A car can't move sideways, but with the right sequence of forward and backward motions it can end up exactly one car-width to the side.

## Two Primitives

Let $\mathbf{q} = (x, y, \theta)$ denote the configuration of the object, with the object's $x$-axis pointing away from the pusher. The velocity of the object in the world frame is:

$$
\dot{\mathbf{q}} = \begin{bmatrix} \cos \theta & - \sin \theta & 0 \\ \sin \theta & \cos \theta & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}
$$

where $(v_x, v_y, \omega)$ is the velocity in the object frame. There are many velocities in the motion cone, but we don't need all of them. We'll only push forward at a constant speed, $v_x = 1$ and $v_y = 0$, and choose how fast to turn. If the speed is 1, then time and distance are the same thing: pushing for $t = 0.2$ moves the object by 0.2 m.

**Linear push:** With $\omega = 0$, the object moves along a straight line. Starting from $$\mathbf{q}_0 = (x_0, y_0, \theta_0)$$, after time $t$ we have:

$$
\mathrm{P}(\mathbf{q}_0, t) = \begin{bmatrix} x_0 + t \cos \theta_0 \\ y_0 + t \sin \theta_0 \\ \theta_0 \end{bmatrix}
$$

**Rotational push:** With $\omega \neq 0$, the orientation changes at a constant rate, $\theta = \theta_0 + \omega t$. Placing this in the equation above and integrating over time gives:

$$
\mathrm{R}(\mathbf{q}_0, t, \omega) = \begin{bmatrix} x_0 + \frac{1}{\omega} \left( \sin(\theta_0 + \omega t) - \sin \theta_0 \right) \\ y_0 - \frac{1}{\omega} \left( \cos(\theta_0 + \omega t) - \cos \theta_0 \right) \\ \theta_0 + \omega t \end{bmatrix}
$$

This is an arc of a circle with a radius of $1/\lvert \omega \rvert$. The object turns to the left if $\omega > 0$ and to the right if $\omega < 0$. As $\omega$ gets close to zero, the circle becomes so large that we recover the straight line. Fig. 1a shows both primitives.

<figure>
<p align="center">
  <img src="figures/push-primitives.png" style="width: 75vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> (a) The linear primitive and rotational primitives. The orange arcs are the tightest turns that the object can make without slipping on the pusher (orange line). (b) A linear push followed by a rotational push. (c) To move the object to the side, we need three primitives.
</figcaption>
</figure>

### How Tight Can We Turn?

There is a limit to how fast we can turn before the object slips on the pusher. Let's find it, since it is a great use of the limit surface. Recall that the velocity of the object is orthogonal to the [ellipsoidal limit surface](../mechanics/pushing.md#the-limit-surface-and-its-ellipsoidal-approximation). For a velocity of $(1, 0, \omega)$, this tells us about the force and torque
that the pusher has to provide:

$$
\begin{bmatrix} 1 \\ 0 \\ \omega \end{bmatrix} \propto \begin{bmatrix} f_x / f_{max}^2 \\ f_y / f_{max}^2 \\ \tau / \tau_{max}^2 \end{bmatrix} \quad \quad \rightarrow \quad \quad f_y = 0, \quad \quad \omega = \frac{1}{c^2} \frac{\tau}{f_x}
$$

where $$c = \tau_{max}/f_{max}$$. The ratio $\tau / f_x$ is a distance. It is how far to the side of the COM the pushing force acts. The force has to come from somewhere between the two ends of the contact, so if the pusher has a width of $2w$ then this distance is at most $w$. This gives us the limit:

$$
\lvert \omega \rvert \leq \delta = \frac{w}{c^2}
$$

For a square with sides of length $a$ and a pusher that covers one side, $w = a/2$ and $c \approx 0.38 \, a$. The tightest turn has a radius of $1/\delta = c^2/w \approx 0.29 \, a$. A 10 cm block can turn with a radius of about 3 cm, which is very tight. If we push with a narrow gripper that is only 2 cm wide then the radius grows to almost 15 cm. **If you want to steer, use a wide pusher.** Notice
that neither the friction with the table nor the mass of the object appear in $\delta$. We only need to know its shape.

## Planning a Sequence

Let's say that our plan is a linear push for a time $$t_1$$ followed by a rotational push for a time $$t_2$$. We are free to choose $$t_1$$, $$t_2$$, and $\omega$, and we want to land on the goal $$\mathbf{q}_g$$:

$$
\begin{aligned}
    \min_{t_1, t_2, \omega} \quad & \lVert \mathbf{q}_g - \mathrm{R}(\mathrm{P}(\mathbf{q}_0, t_1), t_2, \omega) \rVert^2 + \lambda \, \omega^2 \\
    \text{s.t.} \quad & t_1, t_2 \geq 0 \\
    & \lvert \omega \rvert \leq \delta
\end{aligned}
$$

Every part of this has a physical meaning. The cost is the distance to the goal at the end of the plan. The second term, where $\lambda$ is a small number that we choose, says that we prefer gentle turns if there is a choice. The constraints on time say that we can only push. If we left them out, then the solver may well return a plan with a negative $$t_1$$, which means pulling the object back towards us. This comes from the
_mechanics of contact_. The last constraint says that the object must not slip, and this comes from the _mechanics of friction_.

One detail: the configuration has both positions and an angle, and we can't add up meters and radians. Before we take the norm, we multiply the angle by a length that says how much we care about orientation, e.g. the size of the object.

What type of problem is this? The solution of the primitives has sines and cosines of our decision variables, so it is not a linear program, and it is not a quadratic program either. It is a [nonlinear program](../mechanics/optimization.md#is-every-problem-this-nice). This means that we start the solver from an initial guess and it returns a local minimum. For the plan in Fig. 1b, with 40 random initial guesses
the solver found the right answer for a little over half of them and got stuck for the rest. We keep the best one.

### Is There Always a Solution?

We have 3 numbers to choose and the goal has 3 numbers, so this looks promising. In fact, if we place the origin at the start with $$\mathbf{q}_0 = (0, 0, 0)$$ and the goal at $$(x_g, y_g, \theta_g)$$, we can solve for the plan by hand:

$$
\omega = \frac{1 - \cos \theta_g}{y_g}, \quad \quad t_2 = \frac{\theta_g}{\omega}, \quad \quad t_1 = x_g - \frac{\sin \theta_g}{\omega}
$$

This is only a valid plan if $$t_1 \geq 0$$, $$t_2 \geq 0$$, and $\lvert \omega \rvert \leq \delta$. It is easy to find goals for which it isn't. Try to move the object to the side without rotating it, $$\theta_g = 0$$ and $$y_g \neq 0$$. The first equation gives $\omega = 0$, and there is no way to move to the side without turning. Two primitives are not enough. If we add a third one, then
we can turn to the left, go straight, and turn back to the right as in Fig. 1c. Planning is the same as before with a few more variables.

This is the same problem as finding the shortest path for a car with a limited steering angle that cannot drive in reverse, and [Dubins (1957)](../references.md#dubins1957) showed that three primitives are always enough: each one is either a straight line or a turn that is as tight as possible. For pushing, sometimes the best plan is to let go of the object and push on it from a different side. Choosing when and where to
do this is a discrete decision, and it makes planning quite a bit harder ([Lynch and Mason, 1996](../references.md#lynch1996stable)). For more on planning and stabilizing pushes, including with a single finger, see [Zhou et al. (2019)](../references.md#zhou2019).

## Executing the Plan

We have a plan for the object, and we need to turn it into motion of the robot. Since the object is glued to the pusher, the path of the object also gives us the path of the pusher. Should we track this path with a stiff position controller?

A gentler approach is to use an [impedance controller](impedance.md), and to place its desired position slightly _ahead_ of where the pusher should be right now, a little bit inside of the object. The virtual spring then presses the pusher against the object, and the contact is maintained even if the object is a few millimeters away from where we thought it was. The further ahead we place the desired
position, the harder we push. So, the full recipe is: 1) plan the motion of the object, and 2) realize the plan with impedance control.

But we are still controlling the robot, and [robot control is not object control](introduction.md#robot-control-is-not-object-control). The robot can follow its path perfectly while the object ends up in the wrong place. What if the object is bumped along the way? What if our estimate of $c$ is off, and the object doesn't turn as much as we thought? What if somebody moves the goal? The plan was made for a world that doesn't
exist anymore, and it is going to fail.

## Model-Predictive Control

The fix is a simple and powerful idea. **Don't trust the plan for longer than you have to.**

1. Measure the current state of the object.
2. Get the current goal and constraints.
3. Plan from the current state to the goal.
4. Execute only a _small_ initial part of the plan, and return to step 1.

This is called _Model-Predictive Control_ (MPC). It is what you do when you drive. You have a rough idea of the next few hundred meters, you turn the wheel for the next few moments, and then you look again.

Fig. 2 shows how much this helps. Here, the object turns 25% less than what our model predicts, and it gets bumped halfway through by 3 cm and $12^\circ$. If we plan once and then close our eyes, the object ends up 13 cm away from the goal and is off by $29^\circ$. If we use the same model and the same solver but replan every 2 cm, then it ends up within 1 mm and $4^\circ$ of the goal. The model is still wrong! But an error in
the model only has 2 cm to do damage before we look again.

<figure>
<p align="center">
  <img src="figures/push-mpc.png" style="width: 70vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Pushing a block with a model that is wrong and an unexpected bump. (a) Executing the initial plan misses the goal (dashed). (b) Replanning after every 2 cm corrects for both.
</figcaption>
</figure>

In general, we'd like to control a system with state $$\mathbf{s}_t$$ and action $$\mathbf{a}_t$$ to a goal $$\mathbf{s}_g$$. Let $$\mathbf{e}_k = \mathbf{s}_g - \mathbf{s}_k$$ denote the error. At time $t$, we look $H$ steps into the future and solve:

$$
\begin{aligned}
    \min_{\mathbf{a}_t, \ldots, \mathbf{a}_{t+H-1}} \quad & \sum_{k=t}^{t+H-1} \mathbf{e}_{k+1}^T \mathrm{Q} \, \mathbf{e}_{k+1} + \mathbf{a}_k^T \mathrm{R} \, \mathbf{a}_k \\
    \text{s.t.} \quad & \mathbf{s}_{k+1} = f(\mathbf{s}_k, \mathbf{a}_k) & & \text{Dynamics} \\
    & \text{physical constraints} & & \text{e.g. we can only push, no slipping}
\end{aligned}
$$

The first term in the cost penalizes the error and the second penalizes the control effort. The matrices $\mathrm{Q}$ and $\mathrm{R}$ let us trade off between the two. We execute the first action, $$\mathbf{a}_t$$, throw away the rest, and solve the problem again at the next step. In our example, an action is a short push with its own $\omega$.

A few practical notes:

- **How far should we look ahead?** With a short horizon, planning is fast but short-sighted. A box that can only turn slowly has to start turning early, and a short horizon sees this too late. With a long horizon we solve a larger problem, and we predict further than our model deserves.
- **It has to be fast.** The plan is already old by the time it is finished. A useful trick is to start the solver from the previous plan, since not much has changed since then.
- **Linearize when you can.** If we approximate the dynamics as linear around the previous plan, then each step becomes a [quadratic program](../mechanics/optimization.md#quadratic-programs) and can be solved in milliseconds.
- **Switching is hard.** With a single finger, the contact may stick, slide to the left, or slide to the right, and each has different dynamics. With 3 choices at each step there are $3^H$ possible sequences. For $H = 20$ that is over 3 billion! [Hogan and Rodriguez (2020)](../references.md#hogan2020) show how to deal with this and push objects in real time using a single finger.

## So Why Not MPC, and Call it a Day?

MPC is a great idea and it is used everywhere, from chemical plants to walking robots. So what is stopping us from using it for everything? Watch somebody prepare a meal or tie a knot, and ask yourself what you would need to know in order to write down the optimization problem above.

- **What is the state?** For a block on a table we need 3 numbers. How about an onion that is being chopped, or a piece of string?
- **What are the dynamics?** We were able to write down $f$ for a rigid block that slides on a flat table. We don't have a good model for how dough stretches, and a model that is accurate enough may be far too slow to use inside of an optimization.
- **What is the cost?** It is easy to write down the distance to a goal. It is not easy to write down "peeled, but not too much of the potato is gone".
- **Can we measure it?** Step 1 of MPC says "measure the current state". This is often the hardest step of all, and it is why the [Perception](../perception/pose-estimation.md) part of these notes exists.
- **Can we solve it in time?** Contact makes the problem non-convex, and long tasks have many contacts.

If we can answer these questions then MPC is very hard to beat, and we should use it. If we can't, then we need to look for the answers in data. Some approaches learn the model $f$ and keep everything else, while others skip straight to the actions. We'll study both in [Learning for Manipulation](../learning/imitation-learning.md).
