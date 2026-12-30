---
layout: default
title: State Estimation Through Contact
math: true
---

# State Estimation Through Contact

In [Pose Estimation](pose-estimation.md) we used cameras to find an object before touching it. In this section, we'll continue to estimate the state while the robot is in contact with the object. This is what people do all the time. You can find your keys at the bottom of a bag without looking, and you can tell if a cup is about to slip out of your hand. The objective of this section is to
understand what contact tells us about the world and how to make use of it.

## Estimation as Inference

Since our measurements are noisy and incomplete, we won't look for a single answer. Instead, we keep track of a probability distribution over all of the possible states, called the _belief_:

$$
b(\mathbf{s}_t) = p(\mathbf{s}_t | \mathbf{o}_{1:t}, \mathbf{a}_{1:t-1})
$$

where $$\mathbf{s}_t$$ is the state (e.g. the pose of the object), $$\mathbf{o}_{1:t}$$ are all of our measurements so far, and $$\mathbf{a}_{1:t-1}$$ are the actions of the robot. The Bayes filter updates the belief in two steps:

$$
\begin{aligned}
    \text{Predict:} \quad & \bar{b}(\mathbf{s}_t) = \int p(\mathbf{s}_t | \mathbf{s}_{t-1}, \mathbf{a}_{t-1}) \, b(\mathbf{s}_{t-1}) \, d\mathbf{s}_{t-1} \\
    \text{Correct:} \quad & b(\mathbf{s}_t) \propto p(\mathbf{o}_t | \mathbf{s}_t) \, \bar{b}(\mathbf{s}_t)
\end{aligned}
$$

The first step uses a model of the dynamics to ask "where would the object go if I did this?" and the second step uses a model of the sensor to ask "would I have measured this if the object were there?". The first model is exactly what we studied in [Mechanics](../mechanics/preliminaries.md), for example how an object moves when we [push](../mechanics/pushing.md) it. **A good model of contact
helps us to estimate the state, and not just to plan.**

The equations are simple but the integral is not. The two most common ways of dealing with it are:

- **Kalman filters** ([Kalman, 1960](../references.md#kalman1960)) assume that the belief is a Gaussian, so that we only have to keep track of a mean and a covariance. They are exact for linear systems and extensions exist for nonlinear ones. They are fast and work very well when there is one likely answer.
- **Particle filters** represent the belief using many samples, called particles. In the prediction step we move each particle using the dynamics. In the correction step, we weigh each particle by how well it explains the measurement, and then we resample so that the likely particles are copied and the unlikely ones disappear. They can represent any distribution, provided that there are enough particles.

## Sensing Contact

What can we measure when the robot makes contact?

- **Joint angles and torques** come with the robot. If we know where the robot is and what it is touching, then we know something about where the object is. Many robots also measure the torque at the joints, from which we can detect that something is pushing on the arm.
- **Force/torque sensors** are usually placed at the wrist, and measure the total force and torque applied to the hand. They are accurate and fast, but they add up everything that the hand is touching.
- **Tactile sensors** are placed at the fingertips and measure what is happening over the contact patch. A popular design is to look at the back of a soft gel with a small camera, and to infer the shape of the contact from how the gel deforms. Examples are GelSight ([Yuan et al., 2017](../references.md#yuan2017)) and DIGIT ([Lambeta et al., 2020](../references.md#lambeta2020)). The soft-bubble
  grippers of [Kuppuswamy et al. (2020)](../references.md#kuppuswamy2020) use the same principle with an air-filled membrane and a depth camera, for a larger and much more compliant contact. By tracking how the surface stretches, we can also measure shear and detect when an object is about to slip.

Vision tells us a little about everything in the scene. Touch tells us a lot about one small part of it.

## What Does Contact Tell Us?

Let's use an example to build our intuition. There is a box on the table and we have a rough idea of where it is from a camera. We know its shape and orientation, and to keep things simple it does not move when we touch it. A finger moves to the right until it feels contact. Fig. 1 shows how our belief changes.

<figure>
<p align="center">
  <img src="figures/contact-belief.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> The belief over the position of a box. Each dot is a possible location for the center of the box, and the cross is its true center. <b>Left Panel:</b> The estimate from a camera. <b>Middle Panel:</b> The finger moves without making contact. <b>Right Panel:</b> The finger touches the box.
</figcaption>
</figure>

There are two lessons here:

**Not making contact is also information.** As the finger moves to the right without touching anything, we can rule out every position where the box would have been in the way. This is the [non-penetration constraint](../mechanics/preliminaries.md#non-penetration), used in a new way: two objects cannot be in the same place, so if my finger is here then the box is not.

**Contact collapses the belief onto a thin surface.** The moment the finger touches the box, we know that the distance between the two is zero:

$$
\psi(\mathbf{s}_t) = 0
$$

This is one equation, so it removes one dimension from the belief. In our example, the possible positions go from an area to a curve. We now know a lot about the position of the box in one direction, and we've learned very little about the other. To pin it down, we'd need to touch the box from another side. We call the set of all states where $\psi = 0$ the _contact manifold_.

You'll notice that the belief in the right panel looks nothing like a Gaussian. In fact, the average of all of the dots is a position where the finger is almost 9 mm _inside_ of the box! This is a warning for methods that summarize the belief with a mean and a covariance.

### Why Particle Filters Struggle with Contact

If the belief isn't a Gaussian, then a particle filter seems like the right choice. However, there is a problem. The contact manifold is infinitely thin, so the chance that one of our particles lands exactly on it is zero. We can only hope that some of them are close. In our example, we start with 500 particles, and when the finger touches the box:

| Our sensor can locate the contact to within | Particles that agree with the measurement |
|---|---|
| 1 mm | 27 |
| 0.5 mm | 14 |
| 0.25 mm | 7 |
| 0.05 mm | 1 |

(these are averages). All of the other particles are thrown away. This is called _particle deprivation_ and it leads to a strange conclusion: **the better our contact sensor is, the worse the filter works.** In 3D, where a pose has six dimensions, it is far worse.

[Koval et al. (2015)](../references.md#koval2015) resolve this with the manifold particle filter. When there is no contact, it works like a regular particle filter. When there is contact, it switches the roles of the two models. We first sample particles directly _on_ the contact manifold, so that all of them agree with the measurement, and then weigh each one by how likely it is that the object would have moved there.
This is a good example of how thinking about the mechanics of contact leads to a better algorithm.

## Where Am I Being Touched?

Now suppose that something is touching the robot and we'd like to know where. We measure the total force $\mathbf{f}$ and torque $\boldsymbol{\tau}$. If there is a single point of contact at position $\mathbf{r}$, and it can't apply a torque of its own, then:

$$
\boldsymbol{\tau} = \mathbf{r} \times \mathbf{f}
$$

This looks like three equations for the three unknowns in $\mathbf{r}$. However, if we slide the contact point along the direction of the force then the torque does not change. So, we can only solve for a line:

$$
\mathbf{r}(\alpha) = \frac{\mathbf{f} \times \boldsymbol{\tau}}{\lVert \mathbf{f} \rVert^2} + \alpha \, \mathbf{f}
$$

where $\alpha$ is any number. This line is called the _line of action_ and the contact must be somewhere on it. To find out where, we use what we know about contact. The contact point must be on the surface of the robot, and the force must push into the surface and lie inside of the [friction cone](../mechanics/preliminaries.md). For many shapes, this leaves us with just one
point.

[Manuelli and Tedrake (2016)](../references.md#manuelli2016) use this idea to find contacts anywhere on the body of a robot from its joint torques. They also use a particle filter, where the particles live on the surface of the robot, and each one is weighed by solving a small quadratic program that asks if there is a force in the friction cone at this point that explains the measurements.

## Looking Back: Smoothing

A filter only keeps track of the current state. This can be wasteful since a new measurement often tells us something about the past. For example, when we touch the second side of the box we learn where it was when we touched the first. The alternative is to estimate the entire history all at once by finding the states that best explain everything we've seen:

$$
\begin{aligned}
    \min_{\mathbf{s}_{1:T}} \quad & \sum_{t} \lVert \mathbf{s}_{t+1} - g(\mathbf{s}_t, \mathbf{a}_t) \rVert^2_{\boldsymbol{\Sigma}_g} + \sum_{t} \lVert \mathbf{o}_t - h(\mathbf{s}_t) \rVert^2_{\boldsymbol{\Sigma}_h} \\
    \text{s.t.} \quad & \psi(\mathbf{s}_t) = 0 \quad \text{whenever we feel contact}
\end{aligned}
$$

where $g$ is our model of the dynamics, $h$ is our model of the sensor, and the subscripts denote that each term is weighted by how much we trust it. This is a nonlinear least squares problem and it has a lot of structure, since each term only depends on one or two of the states. It is often drawn as a _factor graph_, and there are very efficient solvers that can add a new measurement without starting over. In practice, the
contact constraint is often added as another term in the cost.

This is a very active area of research:

- [Sodhi et al. (2020)](../references.md#sodhi2020) estimate the pose of an object while pushing it, where the model $h$ for the tactile sensor is learned from data.
- Tactile SLAM ([Suresh et al., 2020](../references.md#suresh2020)) estimates the _shape_ of an unknown object along with its pose, by pushing it around.
- MidasTouch ([Suresh et al., 2022](../references.md#suresh2022)) uses a particle filter to figure out which part of an object a finger is sliding over.
- NeuralFeels ([Suresh et al., 2023](../references.md#suresh2023)) combines vision and touch to estimate the pose and shape of a new object as a hand rotates it.

## Estimating Physical Parameters

The pose is not the only thing that we do not know. Our models also need the mass of the object, its center of mass, inertia, and friction. Estimating these from data is called _system identification_.

The key insight is that the equations of motion are linear in most of these parameters ([Atkeson et al., 1986](../references.md#atkeson1986)). Let's collect the parameters in $\boldsymbol{\theta}$ and write:

$$
\mathrm{Y}(\mathbf{q}, \mathbf{v}, \dot{\mathbf{v}}) \, \boldsymbol{\theta} = \mathbf{f}
$$

where $\mathrm{Y}$ only depends on the motion, which we can measure, and $\mathbf{f}$ are the measured forces. If we stack the measurements from many time-steps, then finding $\boldsymbol{\theta}$ is a least squares problem.

Let's try this on a block that we push along a table. Its acceleration is $a$, we apply the force $f_x$, and there is friction. The equation of motion $m a = f_x - \mu m g$ can be written as:

$$
\begin{bmatrix} a & g \end{bmatrix} \begin{bmatrix} m \\ \mu m \end{bmatrix} = f_x
$$

If we push with two different forces, then we have two equations and we can solve for $m$ and $\mu$. But what if we push with the same force both times? The second equation is a copy of the first, and there are many combinations of $m$ and $\mu$ that explain what we saw. Taking more data does not help. For our estimate to be unique, the motion must be rich enough to make the columns of
$\mathrm{Y}$ independent, which is known as _persistence of excitation_. **To learn about an object, we need to interact with it in different ways.**

There are also things that no motion can tell us. If we let the block slide to a stop without pushing it, then $f_x = 0$ and its acceleration is $a = -\mu g$. The mass has disappeared! We can learn the friction coefficient but we'll never learn the mass. Parameters that can be recovered from a given type of data are called _identifiable_. In
[Fazeli et al. (2017)](../references.md#fazeli2017), we studied this question for objects that make and break contact, using the [complementarity formulation](../mechanics/dynamic-interactions.md#linear-complementarity-formulation-for-contact) from earlier in these notes. When an object bounces on the ground under gravity alone, we can only recover ratios, for example of the inertia to the mass. If we also push on the object
with a known force, then the ratios come apart and we can recover each of the parameters along with the contact forces.

There is one last wrinkle. All of this assumes that we know the contact mode, since the friction force is different for sticking and sliding. In practice the mode is also unknown, and we need to estimate it at the same time. We can do so by guessing the mode and checking which guess explains the data best, or by leaving it to the complementarity constraints.

## Closing the Loop

We'll finish by connecting this section to the others. Once the robot has a belief, it can choose actions that make the belief better. Before inserting a key, you might tap around the edge of the lock. This doesn't get the key any closer to being inserted, but it tells you where the hole is. Planning actions that gather information is difficult because we have to plan over beliefs rather than states.

There is also the question of whether we need to estimate the state at all. A policy with memory that is trained with [reinforcement learning](../learning/reinforcement-learning.md#domain-randomization) can discover how to gather information on its own, and it does so without ever writing down a belief. What we lose is the ability to look inside and ask what the robot thinks is going on. It is worth
understanding both. If you know what can and cannot be inferred from a measurement, then you'll know which sensors your policy needs before you start training it.
