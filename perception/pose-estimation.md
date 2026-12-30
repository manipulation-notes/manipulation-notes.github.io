---
layout: default
title: Pose Estimation
math: true
---

# Pose Estimation

Every method we've discussed in [Mechanics](../mechanics/preliminaries.md) and [Planning and Controls](../planning-controls/contact-planning.md) assumes that we know the state of the world. Where is the object? How is it oriented? Where are the contacts, and what are the forces? In this part of the notes, we'll study how a robot can answer these questions using its sensors.

We'll split the problem in two. In this section, we use cameras to estimate the pose of an object before we touch it. In the [next section](state-estimation.md), we'll discuss what happens once the robot makes contact, where cameras are at their weakest and touch becomes important. Our focus is on the methods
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

### When the Data Cannot Tell

Sometimes, two poses explain the measurements equally well. Think of a mug with its handle hidden behind it. The camera sees a cylinder, and all rotations about its axis are equally likely. No algorithm can fix this because the information is not in the image. What we'd like is for the algorithm to tell us that it doesn't know, rather than to choose one of the answers
with confidence. This is the first reason why we'll be working with _distributions_ over the state in the [next section](state-estimation.md).

## Learned Pose Estimation

The methods above rely on geometry alone and need to be told which points belong to the object. Learning has been very successful at filling in these gaps:

**Finding the object.** Before fitting a model, we need to remove everything that isn't the object. Models such as Segment Anything ([Kirillov et al., 2023](../references.md#kirillov2023)) can cut out an object from an image even if they've never seen it before.

**Getting an initial guess.** We can train a network to predict the pose from an image. PoseCNN ([Xiang et al., 2017](../references.md#xiang2017)) predicts the center of the object, its distance, and its rotation. DOPE ([Tremblay et al., 2018](../references.md#tremblay2018)) predicts where the corners of a box around the object appear in the image, and then solves for the pose that
explains these points. It was trained using only synthetic images, which is a nice early example of [sim-to-real](../learning/reinforcement-learning.md#sim-to-real).

**Refining the guess.** The learned counterpart of ICP is called _render and compare_. We render an image of the object at the current guess, and a network compares it to the real image and tells us how to move the object to make them match. MegaPose ([Labbé et al., 2022](../references.md#labbe2022)) showed that this works for objects that were not seen during training, as long as we have a CAD
model. FoundationPose ([Wen et al., 2023a](../references.md#wen2023a)) also works with just a few images of the object in place of the model, and can track the object as it moves. BundleSDF ([Wen et al., 2023b](../references.md#wen2023b)) goes further by building the model of the object while it is tracking it.

You'll notice that the structure of the problem hasn't changed. We still find the object, guess, compare, and refine. What has changed is that each step is now much more robust.

## How Accurate Do We Need to Be?

It depends on what happens when we are wrong, and in manipulation this is decided by contact. A parallel-jaw gripper that closes on a box will push it into alignment, so an error of 1 cm may not matter at all. Inserting a peg into a hole with 0.1 mm of clearance is a different story, and it is beyond what we can expect from most cameras.

There are also objects for which the pose is not a good description to begin with. Two mugs of different shapes do not share a pose in any useful sense, and a towel doesn't have one. In these cases, [keypoints and affordances](../learning/imitation-learning.md#affordances-and-keypoints) are a better choice.

Finally, there is the most frustrating part of vision for manipulation: the hand gets in the way. As the robot reaches for an object, it blocks the view of the camera, and we lose our measurements right when we need them the most. Fortunately, this is also when the robot starts to touch the object, and this gives us a whole new source of information.
