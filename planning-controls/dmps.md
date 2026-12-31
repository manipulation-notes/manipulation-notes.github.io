---
layout: default
title: Dynamical Movement Primitives
math: true
---

# Dynamical Movement Primitives (DMPs)

Dynamical Movement Primitives (DMPs) are a powerful framework for representing and
learning complex motor behaviors in robotics. Originally developed for learning and
generalizing human motion, DMPs are particularly useful in robotic systems where
adaptability and robustness to perturbations are required. In this section, we introduce
DMPs (see [Ijspeert et al. (2013)](../references.md#ijspeert2013) for further details) first in the context of point robots and explain the underlying principles. Then,
we'll explore the generalization of DMPs to general articulated serial-link robots.

## Building Intuition with Point Robots

A point robot is a simple representation of a robot where the configuration is specified
by a position $\mathbf{x}(t) \in \mathbb{R}^n$, where $n$ is the dimension of the space
(e.g., $n=2$ for a planar point robot). The goal of a DMP is to generate smooth trajectories
for the robot to follow from its current position $\mathbf{x}$ to a goal position
$\mathbf{x}_g$ while allowing for flexibility and generalization in the movement.

To fire up your intuition, consider a point robot in 2D. The governing equation of motion is:

$$
\mathbf{f} = m \ddot{\mathbf{x}}
$$

where $\mathbf{f}$ represents the force we choose to apply to the robot and $\ddot{\mathbf{x}}$
represents the acceleration of the robot. Now imagine that the point robot is attached to its goal through a
fictitious spring and damper. The forces corresponding to these two fictitious elements are:

$$
\begin{aligned}
    \mathbf{f}_s & = k_s(\mathbf{x}_g - \mathbf{x}) \\
    \mathbf{f}_d & = k_d(\dot{\mathbf{x}}_g - \dot{\mathbf{x}})
\end{aligned}
$$

The effect of these fictitious elements is to pull the robot towards the goal. We can see this
by writing down the equations of motion with the force from these elements:

$$
\begin{aligned}
    & \mathbf{f} = k_s(\mathbf{x}_g - \mathbf{x}) +  k_d(\dot{\mathbf{x}}_g - \dot{\mathbf{x}}) = m \ddot{\mathbf{x}} \\
    & m \ddot{\mathbf{x}} + k_d (\dot{\mathbf{x}} - \dot{\mathbf{x}}_g) + k_s(\mathbf{x} - \mathbf{x}_g ) = 0
\end{aligned}
$$

Now let's assume that the goal velocity is zero $\dot{\mathbf{x}}_g = 0$, then we can simplify the expression:

$$
m \ddot{\mathbf{x}} + k_d \dot{\mathbf{x}} + k_s(\mathbf{x} - \mathbf{x}_g ) = 0
$$

The resulting autonomous dynamical system is guaranteed to converge to $\mathbf{x}_g$ from any point in $\mathbf{x}$.
This convergence is asymptotic as long as $k_d > 0$ and $k_s > 0$ and the robot has a positive mass.
Further, even if we move $\mathbf{x}_g$, the system will actively track this point. The importance of this result
cannot be overstated, by simply choosing a spring and damper control law, we can drive our system to any
desired goal state from any initial state.

You've likely seen this equation before. It is the mass-spring-damper from your dynamics class, and it is also the equation for the charge in a circuit with a resistor,
an inductor, and a capacitor. We've borrowed a system that we understand very well and asked our robot to behave like it. Another way of picturing this is as a landscape
that slopes towards $$\mathbf{x}_g$$ from everywhere, where the robot is a ball that rolls down to the bottom. This is why the goal is often called an _attractor_.

We note that with our current formulation, the path towards the goal is always a straight line (when starting from rest), and the speed at which we travel along this path is determined by the spring and
damper coefficients. It is entirely possible to design under-damped (over-shooting) or over-damped (no overshoot)
dynamical systems depending on our needs.

### How Do We Get More Than a Straight Line?

There are many reasons why we might not want to travel in a straight line. There may be something in the way, or the task may ask for a particular motion, such as scooping. How
should we change the forces that we apply? This is a good question to think about before reading on. Here are three answers that usually come up in class:

1. **Add another spring.** For example, we could attach a spring that pulls the robot to the side, perpendicular to its path. This does bend the path. But the spring keeps pulling after
we arrive, so the robot comes to rest somewhere between its goal and the other end of the spring.
2. **Add intermediate goals.** We first move to a point next to the obstacle and then to $\mathbf{x}_g$. This works and it is used all the time. Somebody has to choose these points and decide when to switch
between them, and we need to do it all over again when the goal moves.
3. **Add a force that depends on where we are.** For example, the obstacle could push the robot away when it gets close.

The third idea is the most flexible one, and Fig. 1 shows how it can fail. The robot that starts directly behind the obstacle gets stuck at the point where the push from the obstacle
balances the pull from the goal. This is called a _local minimum_: in our landscape, we've accidentally dug a second hole.

<figure>
<p align="center">
  <img src="figures/dmp-vector-field.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> The motion of a point robot from four starting points. The arrows show the force on the robot when it is at rest. <b>Left Panel:</b> With only a spring and damper, all of the paths are straight lines. <b>Middle Panel:</b> An obstacle that pushes the robot away bends the paths, but one of the robots gets stuck. <b>Right Panel:</b> A force that fades over time bends the paths (the arrows are drawn for one moment in time), and all of the robots reach the goal.
</figcaption>
</figure>

So, whatever force we add must do two things. It should let us shape the path in any way we like, and it should not create new places for the robot to get stuck or cause it to become unstable. DMPs do this with one very
simple trick: **the added force fades away.** We keep the spring and damper, and add a forcing term to the equations of motion:

$$
m \ddot{\mathbf{x}} + k_d \dot{\mathbf{x}} + k_s(\mathbf{x} - \mathbf{x}_g ) = \mathbf{f}(s)
$$

where $\mathbf{f}(s)$ pushes the robot along the path we'd like it to follow, and $s$ keeps track of how far along the movement we are. To
keep the convergence guarantee, we make the forcing term vanish as the movement progresses. This way, the spring and damper take over
towards the end and bring the robot to $$\mathbf{x}_g$$. If you think of the arrows in Fig. 1 as a vector field that carries the robot along, then the forcing term temporarily warps this field, and lets it relax back
to its original shape. Next, we'll discuss how to choose $s$ and $\mathbf{f}(s)$.

## Canonical System

The key idea behind DMPs is to separate the time evolution of the system from the
spatial component. To achieve this, DMPs introduce a _canonical system_ that acts as
a phase variable, $s(t) \in [0,1]$, which starts at $s(0)=1$ and monotonically decays over time. The canonical
system is governed by the differential equation:

$$
\tau \dot{s}(t) = -\alpha_s s(t),
$$

where $\alpha_s$ is a positive constant that controls the rate of decay and $\tau$ is a time-scaling constant (not to be confused with
the torques from previous chapters). The canonical
system ensures that the DMP formulation is time-invariant and can scale to different time durations
for the task.

## Transformation System

The spatial part of the movement is handled by the _transformation system_, which
defines the desired trajectory for the point robot. The transformation system is defined
by a second-order dynamical system:

$$
\tau^2 \ddot{\mathbf{x}}(t) = \alpha_x \left( \beta_x (\mathbf{x}_g - \mathbf{x}(t)) - \tau \dot{\mathbf{x}}(t) \right) + \mathbf{f}(s(t)),
$$

where $\tau$ is the same time-scaling constant, $\alpha_x$ and $\beta_x$ are positive constants
that determine the stiffness and damping of the system, and $\mathbf{f}(s(t))$ is a nonlinear forcing
term that modulates the trajectory to achieve complex movements. For $\tau=1$, this is our spring and damper from before with
$k_d/m = \alpha_x$ and $k_s/m = \alpha_x \beta_x$. A common choice is $\beta_x = \alpha_x/4$, which makes the system critically damped.

## Forcing Term

The forcing term $\mathbf{f}(s(t))$ is a key component of the DMP framework, as it allows for the
encoding of arbitrary movements. This term is typically represented as a linear combination
of Gaussian basis functions:

$$
\mathbf{f}(s(t)) = \frac{\sum_{i=1}^N \psi_i(s) \mathbf{w}_i}{\sum_{i=1}^N \psi_i(s)} s(t),
$$

where $\psi_i(s) = \exp(-h_i (s - c_i)^2)$ are Gaussian kernels centered at $c_i$ with
(inverse) widths $h_i$, and $\mathbf{w}_i \in \mathbb{R}^n$ are the corresponding weights. These weights are learned from
demonstration data, allowing the DMP to replicate complex motions while maintaining a
flexible and robust structure. It is also common to scale the forcing term by $(\mathbf{x}_g - \mathbf{x}_0)$ element-wise, where $\mathbf{x}_0$ is the
start position, so that the shape of the movement scales with the distance to the goal.

## Learning the Weights

To learn the weights, let's assume we are given a demonstration $\mathbf{x}_d(t)$ along with its velocity and acceleration. We can re-arrange the
transformation system to find the forcing term that would have produced this demonstration:

$$
\mathbf{f}_d(t) = \tau^2 \ddot{\mathbf{x}}_d(t) - \alpha_x \left( \beta_x (\mathbf{x}_g - \mathbf{x}_d(t)) - \tau \dot{\mathbf{x}}_d(t) \right)
$$

and then find the weights that best reproduce it:

$$
\min_{\mathbf{w}_1, \ldots, \mathbf{w}_N} \quad \sum_{t} \; \lVert \mathbf{f}_d(t) - \mathbf{f}(s(t)) \rVert^2_2
$$

Since the forcing term is linear in the weights, this is a linear least squares problem that can be solved very efficiently.

What about the centers $c_i$ and the widths $h_i$? We could also optimize over these, but the forcing term is not linear in them, and we'd be trading a problem that we can solve in one step for a nonlinear one with local minima.
In practice, we fix them ahead of time, as we'll do below, and use a few more basis functions than we think we need.

The demonstration doesn't have to come from a person. Anything that produces a good trajectory will do, such as a planner that is too slow to run on the robot, or a policy that was trained in simulation.

## Summary of DMP Properties

DMPs offer several desirable properties for motion generation in robotics:

- **Generalization:** DMPs can generalize a learned movement to different start and goal positions by adjusting $\mathbf{x}_0$ and $$\mathbf{x}_g$$.
- **Robustness:** DMPs naturally handle perturbations by following a stable attractor towards the goal position.
- **Time Invariance:** The separation of the canonical and transformation systems allows the same trajectory to be executed over different time scales.
- **Learning from Demonstration:** DMPs can be efficiently learned from a small number of demonstrations, making them practical for robot learning tasks.

In the next section, we will discuss how to implement DMPs for point robots in practice, and demonstrate their use in trajectory generation for different types of tasks.

## Implementing DMPs for Point Robots

Let's implement a DMP for a point robot in 2D. Putting together the pieces from the previous sections, the procedure is as follows:

_Step 1:_ Collect a demonstration $\mathbf{x}_d(t)$ of duration $T$, sampled every $\Delta t$ seconds. Compute the velocity and acceleration
of the demonstration using finite differences. Set the goal to the end of the demonstration, $\mathbf{x}_g = \mathbf{x}_d(T)$, and $\tau = 1$.

_Step 2:_ Choose the centers and widths of the basis functions. Since $s$ decays exponentially, evenly spaced centers in $s$ would bunch up at
the beginning of the movement. Instead, we choose $N$ evenly spaced times $t_i \in [0, T]$ and set:

$$
c_i = \exp(-\alpha_s t_i), \quad \quad h_i = \frac{1}{(c_{i+1} - c_i)^2}
$$

so that the width of each basis function matches the spacing to its neighbors (in the code below, we average the spacing on both sides).

_Step 3:_ Compute the forcing term $\mathbf{f}_d(t)$ that would have produced the demonstration and solve the least squares problem for the
weights $\mathbf{w}_i$.

_Step 4:_ Roll out the DMP. Starting from $\mathbf{x}_0$ with $s_0=1$, choose a goal $$\mathbf{x}_g$$ and a time-scaling constant $\tau$, and integrate
forward in time:

$$
\begin{aligned}
    \ddot{\mathbf{x}}_t & = \frac{1}{\tau^2} \left( \alpha_x \left( \beta_x (\mathbf{x}_g - \mathbf{x}_t) - \tau \dot{\mathbf{x}}_t \right) + \mathbf{f}(s_t) \right) \\
    \dot{\mathbf{x}}_{t+1} & = \dot{\mathbf{x}}_t + \Delta t \; \ddot{\mathbf{x}}_t \\
    \mathbf{x}_{t+1} & = \mathbf{x}_t + \Delta t \; \dot{\mathbf{x}}_{t+1} \\
    s_{t+1} & = s_t - \Delta t \; \frac{\alpha_s}{\tau} s_t
\end{aligned}
$$

Here is what this looks like in code:

```python
import numpy as np

class DMP:
    def __init__(self, N=40, alpha_x=25.0, alpha_s=4.0):
        self.N, self.alpha_x, self.alpha_s = N, alpha_x, alpha_s
        self.beta_x = alpha_x / 4  # critically damped

    def basis(self, s):
        """Normalized basis functions scaled by s, one row per value of s."""
        s = np.atleast_1d(s)[:, None]
        psi = np.exp(-self.h * (s - self.c) ** 2)
        return psi / psi.sum(axis=1, keepdims=True) * s

    def fit(self, x_d, dt):
        """Learn the weights from a demonstration x_d with shape (steps, n)."""
        t = dt * np.arange(len(x_d))
        v_d = np.gradient(x_d, dt, axis=0)
        a_d = np.gradient(v_d, dt, axis=0)
        self.x_0, self.x_g = x_d[0], x_d[-1]

        # centers are evenly spaced in time
        self.c = np.exp(-self.alpha_s * np.linspace(0, t[-1], self.N))
        self.h = 1 / np.gradient(self.c) ** 2

        # forcing term that would have produced the demonstration
        f_d = a_d - self.alpha_x * (self.beta_x * (self.x_g - x_d) - v_d)
        self.w = np.linalg.lstsq(self.basis(np.exp(-self.alpha_s * t)), f_d, rcond=None)[0]

    def rollout(self, T, dt, x_g=None, tau=1.0, push=None):
        """Generate a trajectory. push(t) is an optional external acceleration."""
        x_g = self.x_g if x_g is None else np.asarray(x_g)
        x, v, s = self.x_0.copy(), np.zeros_like(self.x_0), 1.0
        path = [x]
        for k in range(int(round(T / dt))):
            f = (self.basis(s) @ self.w)[0]
            a = (self.alpha_x * (self.beta_x * (x_g - x) - tau * v) + f) / tau**2
            if push is not None:
                a = a + push(k * dt)
            v = v + dt * a
            x = x + dt * v
            s = s - dt * self.alpha_s / tau * s
            path.append(x)
        return np.array(path)
```

<figure>
<p align="center">
  <img src="figures/dmp-point-robot.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> A DMP learned from a single demonstration. <b>Left Panel:</b> The DMP reproduces the demonstration, and the same weights are
  used to reach new goals. <b>Middle Panel:</b> The robot is pushed off of its path during the shaded part of the movement and still reaches the goal.
  <b>Right Panel:</b> The same movement is executed at different speeds by changing $\tau$.
</figcaption>
</figure>

Fig. 2 shows the result for a single demonstration. The weights are learned once and are the same in all three panels. In the left panel, we only change
$$\mathbf{x}_g$$, and the robot reaches the new goals with a movement that resembles the demonstration. In the middle panel, we push the robot away from its path
and the spring and damper pull it back in. In the right panel, we change $\tau$ and the robot follows the same path, only faster or slower. You'll notice
that at no point did we have to re-plan or re-learn the movement. This is what makes DMPs so convenient in practice.

## DMPs for Articulated Serial-Link Robots

So far, our robot has been a point that we can push around directly. For an articulated serial-link robot, we have a choice to make: which space should the DMP
live in? There are two common answers.

**Joint space:** The first approach is to replace $\mathbf{x}$ with the configuration of the robot $\mathbf{q} \in \mathbb{R}^n$, where $n$ is now the number of joints:

$$
\tau^2 \ddot{\mathbf{q}}(t) = \alpha_x \left( \beta_x (\mathbf{q}_g - \mathbf{q}(t)) - \tau \dot{\mathbf{q}}(t) \right) + \mathbf{f}(s(t))
$$

Each joint gets its own spring, damper, and forcing term, but all of the joints share the same canonical system. This is what keeps the joints synchronized. The
demonstration is easy to collect, for example by physically guiding the robot through the movement and recording the joint angles. Everything else, including the
code above, is unchanged.

The DMP gives us a desired trajectory $$(\mathbf{q}_{des}, \dot{\mathbf{q}}_{des}, \ddot{\mathbf{q}}_{des})$$, but we still need to find the joint torques that follow
it. For the point robot this was simply $\mathbf{f} = m \ddot{\mathbf{x}}$. For the arm, the links are coupled through the dynamics, so we use the equations of
motion to compute the torques:

$$
\boldsymbol{\tau} = \mathrm{M}(\mathbf{q}) \left( \ddot{\mathbf{q}}_{des} + \mathrm{K}_d (\dot{\mathbf{q}}_{des} - \dot{\mathbf{q}}) + \mathrm{K}_p (\mathbf{q}_{des} - \mathbf{q}) \right) + \mathrm{C}(\mathbf{q}, \dot{\mathbf{q}}) \dot{\mathbf{q}} + \mathbf{g}(\mathbf{q})
$$

where $\boldsymbol{\tau}$ (in bold) denotes the joint torques rather than the time-scaling constant, and $\mathrm{K}_p$ and $\mathrm{K}_d$ are positive definite gain
matrices that correct for tracking errors. This is commonly referred to as computed torque control. If the
robot makes contact with its environment along the way, then we need to be more careful -- see [Impedance Control](impedance.md).

**Task space:** The second approach is to keep $\mathbf{x}$ as the position of the end-effector and to run the DMP exactly as we did for the point robot. To move the arm, we
need to map the end-effector motion to the joints. Recall from [Preliminaries](../mechanics/preliminaries.md) that the Jacobian relates the two velocities,
$\dot{\mathbf{x}} = \mathrm{J}(\mathbf{q}) \dot{\mathbf{q}}$, so we may write:

$$
\dot{\mathbf{q}}_{des} = \mathrm{J}^\dagger(\mathbf{q}) \left( \dot{\mathbf{x}}_{des} + \mathrm{K} (\mathbf{x}_{des} - \mathbf{x}) \right)
$$

where $\mathrm{J}^\dagger$ is the pseudo-inverse of the Jacobian and the second term, with positive definite gain $\mathrm{K}$, corrects for the drift that builds up when we
integrate velocities. We need to be careful near singular configurations, where the Jacobian loses rank and small end-effector velocities can require very
large joint velocities.

Which one should you choose? If the goal is given relative to an object in the world (e.g., reaching for a mug that may move), then task space is the natural choice because we
can directly set $$\mathbf{x}_g$$ to the location of the object. If the shape of the whole arm matters (e.g., avoiding joint limits), then joint space is easier to work with.

One final note is that we have only discussed the position of the end-effector. Orientations in 3D live in $\mathrm{SO}(3)$, where we cannot simply subtract one
orientation from another as we did with $\mathbf{x}_g - \mathbf{x}$. DMPs can be extended to handle this by replacing the difference with a rotation error.

## What if There is a Wall in the Way?

Let's finish with a thought experiment. Suppose that our estimate of the goal is off by a few centimeters, and that $$\mathbf{x}_g$$ is slightly behind a wall. What will our robot do? The spring only knows that it
hasn't arrived yet, so it keeps pulling. The robot runs into the wall, and then leans on it with the force:

$$
\mathbf{f} = k_s (\mathbf{x}_g - \mathbf{x})
$$

It doesn't matter how carefully we chose the forcing term, since by now it has faded away. If $k_s$ is large, because we wanted to be fast and accurate, then this force is also large and something is going to break. **A DMP describes how
the robot should move, and it says nothing about what should happen when the world pushes back.** You'll notice that the answer is already hiding in the equation above: the force depends on the stiffness, and we get to choose the stiffness.
This is the idea behind [Impedance Control](impedance.md).
