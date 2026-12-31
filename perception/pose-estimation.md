---
layout: default
title: Pose Estimation
math: true
---

# Pose Estimation

Every method we've discussed in [Mechanics](../mechanics/preliminaries.md) and [Planning and Controls](../planning-controls/contact-planning.md) assumes that we know the state of the world. Where is the object? How is it oriented? Where are the contacts, and what are the forces? In this part of the notes, we'll study how a robot can answer these questions using its sensors.

We'll split the problem in two. The first half is about cameras. In this section, we use geometry to estimate the pose of an object before we touch it, and in the [next section](vision.md) we use learning to find out which parts of an image belong to which object. The second half is about touch. We'll discuss [what tactile sensors can measure](tactile.md), and how to [keep track of an object while we are in contact](state-estimation.md), which is where cameras are at their weakest. Our focus is on the methods
that turn measurements into states. Methods that go directly from measurements to actions are covered in [Imitation Learning](../learning/imitation-learning.md) and [Reinforcement Learning](../learning/reinforcement-learning.md).

## From Images to Points

A depth camera gives us an image where each pixel stores how far away the world is. To make use of it, we need to turn pixels into points in 3D. The pinhole camera model tells us where a point $(X, Y, Z)$, written in the frame of the camera, shows up in the image:

$$
u = f_u \frac{X}{Z} + c_u, \quad \quad v = f_v \frac{Y}{Z} + c_v
$$

where $(u, v)$ is the pixel, $f_u$ and $f_v$ are the focal lengths in pixels, and $(c_u, c_v)$ is the center of the image. These four numbers are called the intrinsics of the camera. Since we know the depth $Z$, we can go the other way:

$$
X = \frac{(u - c_u)}{f_u} Z, \quad \quad Y = \frac{(v - c_v)}{f_v} Z
$$

Repeating this for every pixel gives us a _point cloud_. For a sense of scale, a camera with a focal length of 600 pixels that is looking at an object 60 cm away sees 1 mm per pixel. This is before we account for noise in the depth, which is typically larger, and gets worse for shiny and transparent objects.

The camera measures points in its own frame. To use them, we also need to know where the camera is with respect to the robot. This is called extrinsic calibration, and errors here are a very common reason why a robot misses an object by a few millimeters.

## Fitting a Model to Points

Suppose that we have a geometric model of the object, for example from CAD, and that we've sampled points $$\mathbf{p}_i$$ on its surface. The camera sees the points $$\mathbf{y}_i$$. We're looking for the rotation $\mathrm{R}$ and translation $\mathbf{t}$ that place the model on top of the measurements.

### When We Know Which Point is Which

Let's start with an easier version of the problem, where someone tells us that model point $$\mathbf{p}_i$$ corresponds to measurement $$\mathbf{y}_i$$. We then solve:

$$
\begin{aligned}
    \min_{\mathrm{R}, \mathbf{t}} \quad & \sum_{i=1}^{N} \lVert \mathrm{R} \mathbf{p}_i + \mathbf{t} - \mathbf{y}_i \rVert^2 \\
    \text{s.t.} \quad & \mathrm{R}^T \mathrm{R} = \mathrm{I}, \quad \det \mathrm{R} = 1
\end{aligned}
$$

The constraints make sure that $\mathrm{R}$ is a rotation, and they make the problem non-convex. Remarkably, it still has a closed-form solution ([Arun et al., 1987](../references.md#arun1987)):

**Step 1:** For any rotation, the best translation lines up the centers of the two sets of points. Setting the derivative with respect to $\mathbf{t}$ to zero gives us:

$$
\mathbf{t} = \bar{\mathbf{y}} - \mathrm{R} \bar{\mathbf{p}}
$$

where $\bar{\mathbf{p}}$ and $\bar{\mathbf{y}}$ are the averages of the points.

**Step 2:** Replace $\mathbf{t}$ in the cost. The only term that depends on $\mathrm{R}$ is:

$$
\max_{\mathrm{R}} \; \text{trace}(\mathrm{R} \mathrm{H}) \quad \quad \text{where} \quad \mathrm{H} = \sum_{i=1}^{N} (\mathbf{p}_i - \bar{\mathbf{p}})(\mathbf{y}_i - \bar{\mathbf{y}})^T
$$

**Step 3:** Compute the singular value decomposition $\mathrm{H} = \mathrm{U} \boldsymbol{\Sigma} \mathrm{V}^T$. The solution is:

$$
\mathrm{R} = \mathrm{V} \begin{bmatrix} 1 & & \\ & 1 & \\ & & \det(\mathrm{V} \mathrm{U}^T) \end{bmatrix} \mathrm{U}^T
$$

The matrix in the middle is there to make sure that we get a rotation and not a reflection. It is easy to forget and leads to objects that are inside out!

### When We Don't: Iterative Closest Point

In practice, nobody tells us which point is which. If we knew the pose then finding the correspondences would be easy, and if we knew the correspondences then finding the pose would be easy. Iterative Closest Point (ICP) ([Besl and McKay, 1992](../references.md#besl1992)) solves this chicken and egg problem by going back and forth between the two:

1. Start with an initial guess for the pose.
2. Match each measurement to the closest point on the model, given the current pose.
3. Compute the best pose for these matches, using the closed-form solution above.
4. Repeat steps 2 and 3 until the pose stops changing.

Neither of the two steps can make the cost worse, so ICP always converges. However, this doesn't mean that it converges to the right answer. Fig. 1 shows an L-shaped object where the camera can only see three of the faces. From a reasonable initial guess, ICP finds the correct pose. From a worse one, it gets stuck in a pose that is off by 128 degrees.

<figure>
<p align="center">
  <img src="figures/icp.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> <b>Left Panel:</b> The points seen by the camera (dark) and an initial guess for the pose of the object (blue). <b>Middle Panel:</b> The pose found by ICP. <b>Right Panel:</b> The pose found by ICP from a worse initial guess. Any small change to this pose makes the fit worse.
</figcaption>
</figure>

For this object, ICP worked every time when the initial guess was within about 30 degrees of the correct orientation, and never when it was off by 80 degrees or more. **ICP refines a good guess, it does not replace one.** A practical approach is to run it from many different initial guesses and to keep the pose with the smallest error. In Fig. 1, the wrong pose is easy to
spot because its error is about 8 times larger than that of the correct one.

There are many variations that make ICP work better in practice. We can throw away matches that are too far apart (since these are often points from the table or from another object), or measure the distance along the surface normal so that flat surfaces can slide over each other.

### Soft Matches

ICP has to make up its mind. Each measurement is matched to exactly one point on the model, even when the guess is so poor that this match is almost certainly wrong. What if we hedge instead? Let's say that every point on the model could have produced the measurement, and that the points nearby are more likely to have done so:

$$
c_{ij} = \frac{\exp \left( -\lVert \mathrm{R} \mathbf{p}_i + \mathbf{t} - \mathbf{y}_j \rVert^2 / 2 \sigma^2 \right)}{\sum_k \exp \left( -\lVert \mathrm{R} \mathbf{p}_k + \mathbf{t} - \mathbf{y}_j \rVert^2 / 2 \sigma^2 \right)}
$$

where $\sigma$ is the distance over which we consider points to be close. You can think of $$c_{ij}$$ as the probability that measurement $j$ belongs to model point $i$. We then find the pose that brings all of the pairs together, where the likely ones count more:

$$
\min_{\mathrm{R}, \mathbf{t}} \quad \sum_{i} \sum_{j} c_{ij} \, \lVert \mathrm{R} \mathbf{p}_i + \mathbf{t} - \mathbf{y}_j \rVert^2
$$

This has the same closed-form solution as before, except that the averages $\bar{\mathbf{p}}$, $\bar{\mathbf{y}}$ and the matrix $\mathrm{H}$ are now weighted by $$c_{ij}$$. Just as in ICP, we go back and forth between the two steps until the pose stops changing.

The role of $\sigma$ is interesting. If it is very small, then each measurement only cares about the closest point and we are back to ICP. If it is very large, then everything is matched to everything and all we do is line up the centers. So, a good strategy is to start with a large $\sigma$ and to shrink it as the fit improves. This is what Coherent Point Drift
(CPD) ([Myronenko and Song, 2010](../references.md#myronenko2010)) does. It computes $\sigma$ from how well the points currently fit, and also has a term for measurements that don't belong to the object at all.

Does it help? For the object in Fig. 1, if our initial guess is off by 40 degrees then ICP finds the correct pose about 8 times out of 10, and soft matches find it every time. When we're off by more than 80 degrees, both of them fail. **A soft match forgives a mediocre guess, but not a terrible one.** The price is computation, since we now have to consider every pair of points. Most of these pairs are far apart and contribute nothing, so in practice we store the points in a data structure
(e.g. an octree) that lets us skip them.

If this reminds you of [Smooth Contact Models](../mechanics/smooth-contact.md), then you're on to something! In both cases we have replaced a hard choice with a soft one, and as a result a small change in the pose leads to a small change in the cost. This is also what makes the soft version easier to combine with gradient-based optimization.

### When the Data Cannot Tell

Sometimes, two poses explain the measurements equally well. Think of a mug with its handle hidden behind it. The camera sees a cylinder, and all rotations about its axis are equally likely. No algorithm can fix this because the information is not in the image. What we'd like is for the algorithm to tell us that it doesn't know, rather than to choose one of the answers
with confidence. This is the first reason why we'll be working with _distributions_ over the state in [State Estimation Through Contact](state-estimation.md).

## Using What We Know About the World

Take a look at Fig. 2. There is a box on the table, and something is blocking part of our view so that we only see the right half of its top. In the next three panels, the model fits the points equally well. If you hand this problem to ICP, any one of them could be the answer. Yet, you know immediately that two of them are nonsense!

<figure>
<p align="center">
  <img src="figures/plausible-pose.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Three poses that explain the measurements (dark) equally well. The camera only sees a part of the object. The pose in the second panel is inside of the table. In the third panel, the object is in a place that the camera has looked through. Only the last pose is possible.
</figcaption>
</figure>

What do you know that ICP doesn't?

**Objects don't go through each other.** This is our [non-penetration constraint](../mechanics/preliminaries.md#non-penetration) again. If the table has normal $\mathbf{n}$ (pointing up) and height $b$, then every point on the model has to be above it:

$$
\begin{aligned}
    \min_{\mathrm{R}, \mathbf{t}} \quad & \sum_{i} \sum_{j} c_{ij} \, \lVert \mathrm{R} \mathbf{p}_i + \mathbf{t} - \mathbf{y}_j \rVert^2 \\
    \text{s.t.} \quad & \mathbf{n}^T (\mathrm{R} \mathbf{p}_i + \mathbf{t}) \geq b \quad \text{for all } i
\end{aligned}
$$

For objects that are not flat, we can use the distance $\psi \geq 0$ between the two, which we know how to compute from [Collision Detection](../mechanics/collision-detection.md).

**We can't see through objects.** For the camera to measure a point, light had to travel from this point to the camera without being blocked. So, everything along this ray must be empty. If we collect all of the rays, then they carve out a volume that we know is _free space_. This is an imaginary object built out of light, and the model isn't allowed to penetrate it either. This is a lot of information that is easy to overlook: a depth image
tells us where things are, and it also tells us where they are not.

### The Price of a Constraint

The bad news is that our closed-form solution no longer works. It gives us the best pose, and it has no way of taking a constraint into account. We are left with a nonlinear optimization problem, and we need a [solver](../mechanics/optimization.md#is-every-problem-this-nice) for it.

The rotation is the most annoying part since it comes with the constraint $\mathrm{R}^T \mathrm{R} = \mathrm{I}$. A useful trick is to choose variables that make this constraint disappear. In 2D, we write the rotation in terms of its angle:

$$
\mathrm{R}(\theta) = \begin{bmatrix} \cos \theta & -\sin \theta \\ \sin \theta & \cos \theta \end{bmatrix}
$$

and optimize over $\theta$ directly. Whatever value the solver comes up with, we always get a rotation. In 3D we can do the same with, for example, three angles or a quaternion. Nothing is free, however. The cost is now a wavy function of $\theta$ that has several local minima, so where we end up depends on where we start. The usual remedy is to draw many initial guesses at random, e.g. $\theta \sim U[0, 2\pi]$, and to keep the best solution. In 2D there is
only one angle, so we could even try all of them in small steps and call it a day.

| What we gain | What we pay |
|---|---|
| We can add almost any constraint or cost that we can think of | Local minima, and no guarantee that we've found the best pose |
| The answers make physical sense | It is slower, and this matters if the robot is waiting for us |
| We can put several objects in the same problem | We need a good solver, and some patience to set it up |

## From a Pose to a Grasp

Let's put the pose to use. Say that we have a model of the object, along with its mass and friction coefficient. Before the robot even turns on, we can use [Grasp Analysis](../mechanics/grasp-analysis.md) to find two points on the surface that make for a good antipodal grasp, $$\mathbf{r}_1$$ and $$\mathbf{r}_2$$. These are written in the frame of the object. When the camera gives us the pose of the object, we find out where they are in the world with:

$$
\mathbf{r}_i^{world} = \mathrm{R} \, \mathbf{r}_i + \mathbf{t}
$$

and plan a motion that places the fingers there. This is the classical recipe: **estimate the pose once, and everything that we know about the object comes with it.**

There is one catch. Think of the box on the table, and suppose that our best grasp has one finger on the top and the other on the bottom. It is a perfectly good grasp, but the table is in the way! The grasp was planned for an object that is floating in space. So, instead of one grasp, we store many of them from best to worst, and use the first one that the robot can reach without running into anything.

## Grasping Without a Model

Where does the model come from? In a factory, it comes from whoever designed the part. In your kitchen, nobody has CAD models for your mugs. Let's see how far we can get with only the points.

<figure>
<p align="center">
  <img src="figures/model-free-grasp.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> The same points can be explained by very different objects. The same grasp works for all of them.
</figcaption>
</figure>

Look at the points in Fig. 3. What object is this? It could be a box, something with rounded corners, or a hollow cover. We'd need a lot more information to tell them apart. But, do we need to? For every one of them, squeezing the two sides is a good idea. **We don't need to know what an object is in order to pick it up.** This makes the following procedure possible:

1. **Estimate the normals.** For each point, take its neighbors and fit a small plane to them. The normal of the plane is the direction along which these points vary the least (the eigenvector of their covariance matrix with the smallest eigenvalue). Flip it if it points away from the camera.
2. **Look for antipodal pairs.** A pair of points is a candidate if the line between them lies inside of both of their [friction cones](../mechanics/preliminaries.md).
3. **Remove the ones that don't work.** The points can't be further apart than the opening of the gripper, and the fingers can't run into any of the other points on their way there.
4. **Rank the rest.** For example, prefer pairs where the line is close to the center of the friction cones, and grasps that are close to the center of the object, so that it doesn't rotate when we lift it.

Notice that the third step uses the points in a different way. In Fig. 4, the object on the left has two sides that are great for grasping, but one of the fingers would have to go through the wall of the bin. The same thing happens when objects are packed closely together. The robot of [Zeng et al. (2017)](../references.md#zeng2017), which competed in the Amazon Robotics Challenge, deals with this by using a flexible spatula to slide one of the fingers in between the object and the wall.

<figure>
<p align="center">
  <img src="figures/bin-grasp.png" style="width: 35vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> Two objects in a bin. The camera is above and sees the points in dark.
</figcaption>
</figure>

How does this compare to using a model?

- **It is fast and it works on objects we've never seen.** There is no model to build and no pose to search for.
- **It doesn't know anything about the object.** We don't know the mass, we don't know where the center of mass is, and we don't know what is behind the part that we can see.
- **It is only as good as the points.** The normals come from small differences between neighbors, and noise has a large effect on them.
- **It is easy to confuse.** Two objects that touch each other look like one object, and the method will happily grasp both of them. We'll return to this problem in the [next section](vision.md).

A natural idea is to keep the geometry for proposing grasps and to use learning for ranking them. [Ten Pas et al. (2017)](../references.md#tenpas2017) sample many grasps from a point cloud and train a network to tell the good ones from the bad ones, and this works even in dense clutter. In Dex-Net 2.0, [Mahler et al. (2017)](../references.md#mahler2017) generate millions of training examples in simulation, where the labels come from the same grasp analysis that we studied earlier. The network by
[Mousavian et al. (2019)](../references.md#mousavian2019) proposes the grasps as well.

## Learned Pose Estimation

The methods above rely on geometry alone and need to be told which points belong to the object. Learning has been very successful at filling in these gaps:

**Finding the object.** Before fitting a model, we need to remove everything that isn't the object. Models such as Segment Anything ([Kirillov et al., 2023](../references.md#kirillov2023)) can cut out an object from an image even if they've never seen it before. We'll discuss how these work in the [next section](vision.md).

**Getting an initial guess.** We can train a network to predict the pose from an image. PoseCNN ([Xiang et al., 2017](../references.md#xiang2017)) predicts the center of the object, its distance, and its rotation. DOPE ([Tremblay et al., 2018](../references.md#tremblay2018)) predicts where the corners of a box around the object appear in the image, and then solves for the pose that
explains these points. It was trained using only synthetic images, which is a nice early example of [sim-to-real](../learning/reinforcement-learning.md#sim-to-real).

**Refining the guess.** The learned counterpart of ICP is called _render and compare_. We render an image of the object at the current guess, and a network compares it to the real image and tells us how to move the object to make them match. MegaPose ([Labbé et al., 2022](../references.md#labbe2022)) showed that this works for objects that were not seen during training, as long as we have a CAD
model. FoundationPose ([Wen et al., 2023a](../references.md#wen2023a)) also works with just a few images of the object in place of the model, and can track the object as it moves. BundleSDF ([Wen et al., 2023b](../references.md#wen2023b)) goes further by building the model of the object while it is tracking it.

You'll notice that the structure of the problem hasn't changed. We still find the object, guess, compare, and refine. What has changed is that each step is now much more robust.

## How Accurate Do We Need to Be?

It depends on what happens when we are wrong, and in manipulation this is decided by contact. A parallel-jaw gripper that closes on a box will push it into alignment, so an error of 1 cm may not matter at all. Inserting a peg into a hole with 0.1 mm of clearance is a different story, and it is beyond what we can expect from most cameras.

There are also objects for which the pose is not a good description to begin with. Two mugs of different shapes do not share a pose in any useful sense, and a towel doesn't have one. In these cases, [keypoints and affordances](../learning/imitation-learning.md#affordances-and-keypoints) are a better choice.

Finally, there is the most frustrating part of vision for manipulation: the hand gets in the way. As the robot reaches for an object, it blocks the view of the camera, and we lose our measurements right when we need them the most. Fortunately, this is also when the robot starts to touch the object, and this gives us a whole new source of information. We'll get to this in [Tactile Sensing](tactile.md).
