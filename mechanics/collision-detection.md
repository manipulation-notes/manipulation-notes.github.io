---
layout: default
title: Collision Detection and Simulators
math: true
---

# Collision Detection and Simulators

In our [simulation algorithm](dynamic-interactions.md#time-stepping-and-the-simulation-algorithm), checking for contact was a single line of code: `checkCollision`. In fact, almost everything we have done so far quietly assumed that
someone gives us the distance $\psi(\mathbf{q})$ between two objects, the location of the contact points, and the contact normals. In this section, we'll look at how these are computed. This will take us through one of the most elegant algorithms in
robotics and computer graphics. Then, we'll put all of the pieces of mechanics together and look at what is inside of a modern simulator.

## Why is it Expensive?

Checking for collisions is typically the most expensive computation in a rigid-body simulator. Two things make it expensive: how many objects there are, and how complicated their shapes are.

**The number of objects.** We need to check every pair of objects, and $n$ objects make $n(n-1)/2$ pairs. For 10 objects this is 45 pairs, for 100 objects it is 4,950. Fortunately, most objects in a scene are nowhere near each other. Simulators first put a simple box around each object
and find the pairs of boxes that overlap, which is very fast. This is called the _broad phase_. Only the pairs that survive are checked carefully, in the _narrow phase_. The narrow phase is what we'll focus on.

**The shape of the objects.** Fig. 1 shows four types of shapes, from the easiest to the most difficult. For primitives such as spheres and boxes, we can write down the answer by hand. For example, the distance between two spheres is the distance between their centers minus the two radii.

<figure>
<p align="center">
  <img src="figures/collision-shapes.png" style="width: 70vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Shapes in order of difficulty. A shape is convex if the line between any two of its points stays inside of the shape (third panel). If the line can leave the shape, then the shape is not convex (last panel), and we usually
  cut it into convex pieces (dashed).
</figcaption>
</figure>

The important distinction is whether a shape is _convex_. A shape is convex if we can connect any two of its points with a straight line and never leave the shape. An egg is convex, a mug is not. For convex shapes there are fast and reliable algorithms. Non-convex shapes are much harder in general,
so we often approximate them as a collection of convex pieces.

## The Minkowski Difference

Let's start from two convex shapes $\mathcal{A}$ and $\mathcal{B}$, each of which is a set of points. The first step is a clever change of perspective. The _Minkowski sum_ of the two shapes is the set that we get by adding every point in $\mathcal{A}$ to every point in $\mathcal{B}$:

$$
\mathcal{A} \oplus \mathcal{B} = \{ \mathbf{a} + \mathbf{b} \; \vert \; \mathbf{a} \in \mathcal{A}, \; \mathbf{b} \in \mathcal{B} \}
$$

For example, let $\mathcal{A}$ be a square with corners at $(0,0)$ and $(1,1)$, and let $\mathcal{B}$ be a square with corners at $(1,1)$ and $(2,2)$. Their sum is the larger square with corners at $(1,1)$ and $(3,3)$. For polygons, we can add up all of the pairs of corners and take the
convex hull of the result.

What we need is the _Minkowski difference_, where we subtract every point of $\mathcal{B}$ from every point of $\mathcal{A}$:

$$
\mathcal{A} \ominus \mathcal{B} = \{ \mathbf{a} - \mathbf{b} \; \vert \; \mathbf{a} \in \mathcal{A}, \; \mathbf{b} \in \mathcal{B} \}
$$

Why is this useful? If the two objects overlap, then they have at least one point in common. For this point $\mathbf{a} = \mathbf{b}$, and so $\mathbf{a} - \mathbf{b} = \mathbf{0}$. **Two objects overlap if and only if their Minkowski difference contains the origin.**
We've turned a question about two shapes into a question about one shape and one point.

<figure>
<p align="center">
  <img src="figures/collision-minkowski.png" style="width: 70vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Two shapes and their Minkowski difference. When the shapes overlap, the difference contains the origin. When they don't, the distance from the origin to the difference is the distance $\psi$ between the two shapes.
</figcaption>
</figure>

This also gives us the distance. If the objects are separated, then $\psi$ is the length of the shortest vector $\mathbf{a} - \mathbf{b}$, and this is exactly the distance from the origin to the Minkowski difference (see Fig. 2). If they overlap, then the distance from the origin to the closest point on the
boundary tells us how far we have to push the objects to separate them, i.e. the penetration depth.

So, a first algorithm for polygons is: 1) compute the Minkowski difference, and 2) check if the origin is inside. This works, but it is wasteful. Two meshes with 1,000 vertices each have a million pairs of vertices, and we would compute the entire shape just to ask about a single point. Can we do better?

## The GJK Algorithm

The algorithm by [Gilbert, Johnson, and Keerthi (1988)](../references.md#gilbert1988), known as GJK, answers the same question without ever computing the Minkowski difference. The idea in 2D is very simple: if the origin is inside of the Minkowski difference, then we can find a triangle
inside of the Minkowski difference that contains the origin. So let's look for this triangle:

0. Find a triangle inside of the Minkowski difference.
1. Is the origin inside of the triangle? If yes, then the objects are in collision.
2. If no, move the triangle towards the origin and return to step 1.

To make this work, we need a way to find points on the boundary of a shape that we have not computed.

### Support Points

Given a direction $\mathbf{d}$, the _support point_ of a shape is its furthest point along this direction:

$$
\mathbf{s}_{\mathcal{A}}(\mathbf{d}) = \underset{\mathbf{a} \in \mathcal{A}}{\text{argmax}} \; \mathbf{d}^T \mathbf{a}
$$

For a polygon, we take the dot product of $\mathbf{d}$ with each of the corners and choose the largest one. If there is a tie, for example when $\mathbf{d}$ is perpendicular to one of the sides, then any point on that side will do. For a circle with center $\mathbf{c}$ and radius $r$ we don't need to
search at all: $\mathbf{s}(\mathbf{d}) = \mathbf{c} + r \, \mathbf{d} / \lVert \mathbf{d} \rVert$.

Here is the trick that makes GJK work. What is the support point of the Minkowski difference? We want $\mathbf{d}^T (\mathbf{a} - \mathbf{b})$ to be as large as possible. The two terms don't depend on each other, so we can make $\mathbf{d}^T \mathbf{a}$ as large as possible and
$\mathbf{d}^T \mathbf{b}$ as small as possible. The latter is the support point of $\mathcal{B}$ in the opposite direction:

$$
\mathbf{s}_{\mathcal{A} \ominus \mathcal{B}}(\mathbf{d}) = \mathbf{s}_{\mathcal{A}}(\mathbf{d}) - \mathbf{s}_{\mathcal{B}}(-\mathbf{d})
$$

This is all we ever need. Two support points, one for each object, and a subtraction give us a point on the boundary of the Minkowski difference.

### Finding the Triangle

Fig. 3 shows GJK in action. Remember that the dashed shape is only there for us to look at, the algorithm never computes it.

<figure>
<p align="center">
  <img src="figures/collision-gjk.png" style="width: 70vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> GJK finds a triangle that contains the origin after three steps. The dashed outline is the Minkowski difference, which is never computed. In each step, the new point (orange) is the support point along $\mathbf{d}$.
</figcaption>
</figure>

- **The first two points (a).** Choose any direction $\mathbf{d}$. The support points along $\mathbf{d}$ and $-\mathbf{d}$ are our first two points.
- **The third point (b).** Connect the two points with a line. The next direction is perpendicular to this line and points towards the origin.
- **Is the origin inside?** We've done this before. Checking if the origin is inside of the triangle is the same as checking if a force is inside of a [friction cone](grasp-analysis.md#force-closure): take the normals of the edges, and check the sign of a few dot products.
- **Update the triangle (c).** If the origin is outside, then it is on the wrong side of one of the edges. We keep the two points on this edge and drop the third. The next direction is perpendicular to this edge and points towards the origin. Then, we repeat.

When do we stop? Either the origin is inside, in which case the objects are in collision, or the new support point does not make it past the origin. In the second case, even the furthest point of the Minkowski difference along $\mathbf{d}$ falls short of the origin. This means that the origin cannot be inside, and the
objects are not in collision. You'll notice that this can happen at any step, so for objects that are far apart GJK is often done after one or two support points.

Here is the entire algorithm for the plane:

```python
import numpy as np

def polygon(vertices):
    return lambda d: vertices[np.argmax(vertices @ d)]

def circle(center, radius):
    return lambda d: center + radius * d / np.linalg.norm(d)

def normal(edge, p):
    """The direction perpendicular to the edge that points towards p."""
    n = np.array([-edge[1], edge[0]])
    return n if n @ p > 0 else -n

def gjk(support_a, support_b, max_iter=50):
    """Do two convex shapes overlap?"""
    support = lambda d: support_a(d) - support_b(-d)    # of the Minkowski difference

    d = np.array([1.0, 0.0])
    b, a = support(d), support(-d)                      # the first two points
    if b @ d < 0 or a @ -d < 0:
        return False
    d = normal(b - a, -a)                               # towards the origin

    for _ in range(max_iter):
        c, b, a = b, a, support(d)                      # a is the newest point
        if a @ d < 0:
            return False                                # we did not get past the origin
        n_ab, n_ac = -normal(b - a, c - a), -normal(c - a, b - a)
        if n_ab @ -a > 0:                               # the origin is outside of edge ab
            d = n_ab                                    # drop c
        elif n_ac @ -a > 0:                             # the origin is outside of edge ac
            b, d = c, n_ac                              # drop b
        else:
            return True                                 # the origin is inside
    return True
```

We only check two of the three edges because the third one is the edge that we came from, and we already know that the origin is on the correct side of it. Let's try it on the shapes in Fig. 2 and on a circle:

```python
A = np.array([[0, 0], [2, 0], [2, 1], [0, 1]], float)
B = np.array([[1.5, -1], [3, -0.5], [1.8, 0.4]])

gjk(polygon(A), polygon(B))                             # True
gjk(polygon(A), polygon(B + [1, 0]))                    # False
gjk(polygon(A), circle(np.array([2.5, 1.5]), 0.6))      # False
gjk(polygon(A), circle(np.array([2.5, 1.5]), 0.8))      # True
```

Notice that `gjk` never asks what the shapes are. **Any convex shape works, as long as we can compute its support point.** This is why the same few lines of code handle polygons, circles, ellipses, and combinations of these. In 3D the triangle becomes a tetrahedron, and the rest of the idea is the same.

### From Yes or No to Contact

For simulation we need more than a yes or a no. We need the distance $\psi$, the contact points, and the contact normal so that we can compute the [contact Jacobian](preliminaries.md#force-transmissions-and-the-contact-jacobian).

- **When the objects are separated**, a version of GJK (and the one in the original paper) keeps track of the closest point to the origin rather than just asking if the origin is inside. This gives us $\psi$ and the pair of points on the two objects that are closest to each other. The line between them is the contact normal.
- **When the objects overlap**, GJK gives us a triangle that contains the origin. The Expanding Polytope Algorithm (EPA) grows this triangle outwards until it finds the edge of the Minkowski difference that is closest to the origin ([van den Bergen, 2003](../references.md#vandenbergen2003)). The distance to this edge is the
  penetration depth and its normal is the contact normal.

Many simulators, including MuJoCo, use GJK and EPA for exactly these two purposes. One detail to keep in mind is that GJK and EPA return a single contact. When a box rests on a table, one point is not enough to keep it from tipping over, so simulators add a few more points along the faces that are touching.

## Complex Geometry

Everything we've done so far relies on the shapes being convex, but most of the objects we care about are not. A mug with its handle, a pair of scissors, and the links of a robot are all non-convex. There are three common ways to deal with this:

1. **Use the convex hull.** This is as if we wrapped the object in shrink-wrap. It is fast but it can be very wrong: the hull of a mug has no opening, so nothing can be put inside of it, and the hull of a gripper has no space between its fingers!
2. **Decompose the object into convex pieces.** Two objects are in collision if any of their pieces are, so we run GJK on the pieces. More pieces give a better approximation, but also more pairs to check. There are algorithms that do this automatically, for example by [Wei et al. (2022)](../references.md#wei2022).
3. **Use a signed distance field.** Compute the distance to the surface on a grid ahead of time, and look it up during simulation. This captures fine details such as the threads of a nut and bolt ([Narang et al., 2022](../references.md#narang2022)), at the cost of memory.

This is one of the first things to check when a simulation does something strange. Simulators usually draw one geometry and use another for collisions. For example, MuJoCo draws your mesh as it is and replaces it with its convex hull for collisions, unless you've decomposed it. If your robot cannot seem to pick up the mug by the handle, turn on the visualization of the
collision geometry and take a look.

## Differentiable Collision Detection

GJK is fast and reliable, but there is a question that it doesn't answer: if I move or rotate the objects by a little bit, how much closer or further apart do they get? In other words, what is the gradient with respect to the configurations $\mathbf{q}_1$ and $\mathbf{q}_2$? We'd like to know this when we plan a motion
that should make or avoid contact. The distance has kinks, for example, the closest point jumps from one corner to another when we rotate a box on a table, and if the objects overlap then GJK alone doesn't give us a distance at all.

[Tracy et al. (2023)](../references.md#tracy2023) ask a slightly different question that has a smooth answer in many more cases. By how much do we need to scale the two objects so that they just touch? Let $$\mathcal{S}_1(\alpha)$$ and $$\mathcal{S}_2(\alpha)$$ denote the objects after we scale them by $\alpha$. We solve:

$$
\begin{aligned}
    \min_{\mathbf{x}, \alpha} \quad & \alpha \\
    \text{s.t.} \quad & \mathbf{x} \in \mathcal{S}_1(\alpha), \quad \mathbf{x} \in \mathcal{S}_2(\alpha), \quad \alpha \geq 0
\end{aligned}
$$

where $\mathbf{x}$ is a point that both of the scaled objects contain. If $\alpha > 1$, then we had to inflate the objects to make them touch, and they are separated. If $\alpha < 1$, then we had to shrink them, and they overlap. Fig. 4 shows both cases.

<figure>
<p align="center">
  <img src="figures/collision-dcol.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> We scale the objects (dashed) until they touch at $\mathbf{x}$. A scale larger than 1 means that they are separated, and a scale smaller than 1 means that they overlap.
</figcaption>
</figure>

For two spheres with radii $r_1$ and $r_2$ whose centers are a distance $D$ apart, we can solve this by hand: they touch when $\alpha r_1 + \alpha r_2 = D$, so $\alpha = D / (r_1 + r_2)$. For polygons, capsules, cylinders, cones, and ellipsoids, this is a small convex program that can be solved very quickly. The solver
gives us the gradient of $\alpha$ too, and it exists whether or not the objects overlap. Note that $\alpha$ is not a distance. It has no units, and we use $\alpha - 1 \geq 0$ in place of $\psi \geq 0$ as our non-penetration constraint.

## Anatomy of a Simulator

We now have everything we need to build a simulator. Fig. 5 shows the main pieces, and you'll find them in all of the popular ones.

<figure>
<p align="center">
  <img src="figures/simulator-anatomy.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 5:</b> The main pieces of a simulator and one trip around the loop.
</figcaption>
</figure>

- **World description:** a file that lists the objects and robots along with their geometry, mass, inertia, and friction. For robots, this is often a URDF or an MJCF file.
- **State:** the configurations and velocities of everything in the world, at the current time.
- **Collision detection:** what we've been discussing in this section. Takes in the configurations and returns distances, contact points, and normals.
- **Contact resolution:** solves for the contact forces and the next velocity, for example using the [LCP](dynamic-interactions.md#linear-complementarity-formulation-for-contact) or a [smooth contact model](smooth-contact.md). Then, it steps the state forward in time.
- **Renderer:** draws the world for us, and simulates what cameras and other sensors would see. This is optional and has nothing to do with the physics. A beautiful simulation is not necessarily an accurate one!
- **Controller:** your code. It takes in measurements (or the state, if you're cheating) and returns the joint torques.

The collision detection and contact resolution together are called the _physics engine_, and this is where simulators differ the most.

### Contact Models Compared

Let's drop a ball on the ground and compare four ways to model what happens next:

1. **Deformable.** The ball and the ground are flexible, and contact happens over a patch with a pressure distribution. We simulate how the material deforms using the Finite Element Method (FEM). This is the closest to reality, and the slowest.
2. **Pressure fields.** We don't simulate the deformation, but we estimate the patch and the pressure from how the two undeformed shapes overlap. See [Contact Patches](smooth-contact.md#contact-patches).
3. **Compliant.** The ball stays rigid, but we allow it to penetrate the ground by a small amount $\delta$ and push back with a force $f_n = k \, \delta^\beta$, where the stiffness $k$ and the exponent $\beta$ are constants. With $\beta = 1$ this is a spring, and with $\beta = 3/2$ this is what theory predicts for a perfectly elastic sphere
   on a flat surface (Hertz contact). It is common to add a damper.
4. **Rigid.** Neither of the two deforms or penetrates, and the velocity changes in an instant.

Fig. 6 compares the last two. We chose the spring to be very soft so that we can see what it does, and we chose the damper such that the ball bounces back at half of its speed in both cases. In the compliant model, the ball is in contact for 73 ms. The velocity changes smoothly, and the force rises and falls. In the rigid
model, the velocity jumps from one step to the next. The force that would be needed to do this is infinitely large over an infinitely short time, so we talk about the _impulse_ (the integral of the force over time) instead. For a ball with a mass of 1 kg dropped from 10 cm, the impulse is $2.1 \; N \cdot s$.

<figure>
<p align="center">
  <img src="figures/contact-model-comparison.png" style="width: 65vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 6:</b> A ball with a mass of 1 kg is dropped from 10 cm. Both models bounce back at half of the speed. The rigid contact does this in an instant, while the compliant contact (very soft here, $k = 2000 \; N/m$) takes 73 ms.
</figcaption>
</figure>

Which one is correct? If you filmed a steel ball on a steel plate, contact would last for a small fraction of a millisecond, and the rigid model is a very good description. If you filmed a tennis ball, then the compliant model is closer to the truth. For a soft fingertip that holds a tool, neither is great and we'd reach for
one of the first two.

### Which Simulator Should I Use?

Here are some of the simulators that you'll come across in robotics. All of them are free. This list changes quickly, so check the documentation before you commit to one.

| | Contact | Known for |
|---|---|---|
| [PyBullet](https://pybullet.org) | Rigid, with point contacts | Easy to start with, many examples online |
| [MuJoCo](https://mujoco.org) (Google DeepMind) | Compliant, made convex, with point contacts | Fast and well documented, very popular in reinforcement learning. Also runs on GPUs |
| [Isaac Lab](https://isaac-sim.github.io/IsaacLab/) (NVIDIA) | Rigid with an approximate solution (PhysX), or MuJoCo's model (Newton) | Thousands of robots in parallel on a GPU, realistic rendering |
| [Drake](https://drake.mit.edu) (Toyota Research Institute) | Compliant, with points or pressure fields | Careful about contact physics, also has tools for planning and control |

So, which one is the most accurate? We've seen that each of them gives up something to be fast. In [Smooth Contact Models](smooth-contact.md) we saw that two simulators with the same coefficient of friction can disagree on whether a grasp holds. My advice is to choose the one that lets you try your idea quickly, and to be suspicious of any result that depends on the
details of contact. Repeat it with a smaller time-step, repeat it in a second simulator if you can, and then try it on the robot.

## Mechanics in Review

This brings us to the end of the mechanics portion of these notes. We've studied three ways of interacting with objects, and each one of them made a different assumption about motion:

| | Assumption | Contact | Main tool |
|---|---|---|---|
| [Grasping](grasp-analysis.md) | Static | A few points | Form and force closure, linear programs |
| [Pushing](pushing.md) | Quasi-static | Distributed over a patch | Limit surface |
| [Bouncing](dynamic-interactions.md) | Dynamic | Points | Linear complementarity problem |

Along the way we needed the contact Jacobian and the friction cone for all three. Now that we have models, what do we do with them? This is the question for the [next part of the notes](../planning-controls/introduction.md).
