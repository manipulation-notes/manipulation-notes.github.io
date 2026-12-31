---
layout: default
title: A Primer on Optimization
math: true
---

# A Primer on Optimization

Before we start analyzing grasps, let's take a short detour. We'll ask many questions in these notes that sound like: "What is the _best_ I can do, given what I am _allowed_ to do?" What is the smallest set of finger forces that holds this object?
What is the shortest sequence of pushes that takes a box to its goal? What is the next velocity of an object that doesn't violate the laws of contact? All of these are optimization problems, and the type of the problem tells us how easy it is to solve. This section covers
the two types that we'll use the most: linear programs and quadratic programs. If you've taken a course on optimization, feel free to skip ahead to [Grasp Analysis](grasp-analysis.md).

## Linear Programs

Suppose that you can work 40 hours per week and that you have two jobs. The first one pays 30 dollars per hour and the second one pays 20 dollars per hour. **How should you split your time to maximize your income?**

You probably know the answer already, but let's write this down carefully. Let $$x_1$$ and $$x_2$$ denote the hours that you spend at each job. Your income is:

$$
J = 30 \, x_1 + 20 \, x_2 = \underbrace{\begin{bmatrix} 30 & 20 \end{bmatrix}}_{\mathbf{c}^T} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \mathbf{c}^T \mathbf{x}
$$

There are three constraints. You cannot work for more than 40 hours in total, and you cannot work for a negative number of hours at either of the jobs. Each constraint becomes a row of a matrix:

$$
\begin{aligned}
    x_1 + x_2 & \leq 40 \\
    x_1 & \geq 0 \\
    x_2 & \geq 0
\end{aligned}
\quad \quad \rightarrow \quad \quad
\underbrace{\begin{bmatrix} 1 & 1 \\ -1 & 0 \\ 0 & -1 \end{bmatrix}}_{\mathrm{A}} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} \leq \underbrace{\begin{bmatrix} 40 \\ 0 \\ 0 \end{bmatrix}}_{\mathbf{b}}
$$

We flipped the signs of the last two so that they all point in the same direction. This is a _linear program_ (LP), and its general form is:

$$
\begin{aligned}
    \max_{\mathbf{x}} \quad & \mathbf{c}^T \mathbf{x} \\
    \text{s.t.} \quad & \mathrm{A} \mathbf{x} \leq \mathbf{b} \\
    & \mathrm{D} \mathbf{x} = \mathbf{e}
\end{aligned}
$$

The cost and all of the constraints are linear in $\mathbf{x}$. It doesn't matter if we maximize or minimize, since maximizing $\mathbf{c}^T \mathbf{x}$ is the same as minimizing $-\mathbf{c}^T \mathbf{x}$. You'll see different letters in different books (and in different sections of these notes), so always look at the structure rather than the letters.

### What Does the Solution Look Like?

Fig. 1a shows our problem. Each inequality cuts the plane in half and only allows one of the two sides. The points that satisfy all of the constraints form the _feasible set_, which is the shaded triangle. The solution must be somewhere in there.

The dashed lines are the _iso-contours_ of the cost. The income is the same everywhere along each line. For linear programs these are always straight lines (planes in 3D, and hyperplanes in higher dimensions), and they are all perpendicular to the vector $\mathbf{c}$, which is the gradient of the cost. To earn more, we move in the direction of $\mathbf{c}$. In fact, any direction
that has a positive dot product with $\mathbf{c}$ increases our income.

<figure>
<p align="center">
  <img src="figures/optimization.png" style="width: 75vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> (a) A linear program. We move the iso-contour along $\mathbf{c}$ until it is about to leave the feasible set, and it does so at a vertex. (b) The simplex method walks along the boundary from vertex to vertex, interior-point methods go through the inside. (c) A
  quadratic program with the same feasible set. The solution is where an iso-contour is tangent to the constraint.
</figcaption>
</figure>

So, imagine sliding the line along $\mathbf{c}$ for as long as it still touches the feasible set. The last point that it touches is the corner at $(40, 0)$. This is the solution: spend all of your time at the job that pays more, and earn 1,200 dollars. **The solution to a linear program always ends up at a vertex of the feasible set.** There
are two pieces of fine print:

- If both jobs pay the same, then the iso-contours are parallel to one of the edges and every point on this edge is equally good. There are many solutions, but at least one of them is still at a vertex.
- If the feasible set is not bounded, then the cost may grow forever. This is not only a theoretical concern. In [Grasp Analysis](grasp-analysis.md#first-order-form-closure-tests) we need to limit how hard the fingers can squeeze for exactly this reason.

### How Do We Solve It?

We only need to look at the vertices, but there can be an enormous number of them. There are two popular approaches (Fig. 1b):

1. **The simplex method** starts at one vertex and moves along an edge to a neighbor that improves the cost. If none of the edges have a positive dot product with $\mathbf{c}$, then we can't do any better and we are done.
2. **Interior-point methods** travel through the inside of the feasible set rather than along its boundary. They typically scale better to large problems.

In practice, you'll call a solver. In Python our problem looks like this (`linprog` minimizes, so we flip the sign of the cost):

```python
from scipy.optimize import linprog

result = linprog(c=[-30, -20], A_ub=[[1, 1], [-1, 0], [0, -1]], b_ub=[40, 0, 0])
result.x        # [40, 0]
```

Linear programs are about as easy as optimization gets. Problems with thousands of variables are solved in a fraction of a second, and the solver either finds the best possible solution or tells us that there isn't one. If you can turn your question into a linear program, do it!

## Quadratic Programs

Maximizing your income turned out to be a little extreme. Let's say that each of your two bosses would like to see you for 30 hours per week. This isn't possible, but we can try to get as close as we can. We define $\mathbf{x}_0 = (30, 30)$ and write:

$$
\begin{aligned}
    \min_{\mathbf{x}} \quad & J = \frac{1}{2} (\mathbf{x} - \mathbf{x}_0)^T (\mathbf{x} - \mathbf{x}_0) \\
    \text{s.t.} \quad & \mathrm{A} \mathbf{x} \leq \mathbf{b}
\end{aligned}
$$

If we multiply this out, then we get a quadratic term, a linear term, and a constant that doesn't matter. This is a _quadratic program_ (QP). The general form is:

$$
\begin{aligned}
    \min_{\mathbf{x}} \quad & \frac{1}{2} \mathbf{x}^T \mathrm{Q} \mathbf{x} + \mathbf{c}^T \mathbf{x} \\
    \text{s.t.} \quad & \mathrm{A} \mathbf{x} \leq \mathbf{b} \\
    & \mathrm{D} \mathbf{x} = \mathbf{e}
\end{aligned}
$$

The constraints haven't changed, but the iso-contours have. The cost is now shaped like a bowl with its lowest point at $$\mathbf{x}_0$$. In our example the iso-contours are circles, and for a general $\mathrm{Q}$ they are ellipses. Fig. 1c shows what happens. The bottom of the bowl is outside of the feasible set, so we grow the circle until it touches the
triangle. This time, the solution is not at a vertex. It is at $(20, 20)$, in the middle of an edge.

### Tangency and the Multiplier

How do we find this point without drawing a picture? Look at the point where the circle touches the line. The two are tangent, so their normals are parallel. The normal of the line is $\mathbf{a}^T$, where $\mathbf{a} = \begin{bmatrix} 1 & 1 \end{bmatrix}$ is the row of $\mathrm{A}$ for this constraint. The normal of the iso-contour is the gradient of the cost. So:

$$
\nabla J = - \lambda \, \mathbf{a}^T, \quad \quad \lambda \geq 0
$$

The scalar $\lambda$ is called the _Lagrange multiplier_. The minus sign says that the cost and the constraint pull in opposite directions: going downhill, along $-\nabla J$, would take us out of the feasible set. If it didn't, then we could take a small step inside of the set and do better.

Together with the constraint itself, we have 3 equations and 3 unknowns:

$$
\begin{aligned}
    \mathbf{x} - \mathbf{x}_0 & = - \lambda \, \mathbf{a}^T & & \text{tangency} \\
    \mathbf{a} \, \mathbf{x} & = 40 & & \text{we are on the line}
\end{aligned}
$$

The first equation gives $\mathbf{x} = (30 - \lambda, 30 - \lambda)$. Putting this in the second gives $60 - 2 \lambda = 40$, so $\lambda = 10$ and $\mathbf{x} = (20, 20)$.

You can think of $\lambda$ as a force. It is how hard the wall has to push to keep us from going where we'd like to go. This is more than an analogy. When we study contact, the constraint will be that two objects cannot penetrate, and the multiplier will be the contact force!

### Which Constraints Matter?

We picked the right constraint because we had a picture. In general, we don't know ahead of time which constraints the solution will be touching. If $$\mathbf{x}_0$$ was at $(10, 10)$, then it would already be inside of the feasible set. None of the constraints would matter and $\lambda = 0$. So, for each constraint, there are two options: either we are touching it and
it may push back ($\lambda \geq 0$), or we are not touching it and it cannot push ($\lambda = 0$). We write this as:

$$
\mathbf{b} - \mathrm{A} \mathbf{x} \geq 0 \quad \perp \quad \boldsymbol{\lambda} \geq 0
$$

where $\perp$ means that for each row at least one of the two sides is zero. This is called _complementarity_. Along with the gradient condition and the constraints, these are known as the _Karush-Kuhn-Tucker (KKT) conditions_. Finding the right combination is what makes QPs harder than solving a set of linear equations, and it is what the solver does for us. Keep
this in mind, we'll see the same structure when we write down [the dynamics of contact](dynamic-interactions.md#linear-complementarity-formulation-for-contact).

## Is Every Problem This Nice?

No. What makes LPs and QPs nice is that they are _convex_, as long as $\mathrm{Q}$ has no negative eigenvalues. A set is convex if the line between any two of its points stays inside of the set. The feasible sets of LPs and QPs are always convex since each constraint cuts off one side with a straight line. A cost is convex if it is shaped like a bowl. **For a convex problem, if you can't
improve by taking a small step, then you can't improve at all.** There is no better solution hiding somewhere else.

One step up in difficulty are _second-order cone programs_ (SOCPs), where the constraints can take the form $\lVert \mathbf{x} \rVert \leq t$. The friction cone in 3D is exactly of this form. These are still convex, but we need a specialized solver. This is why we often replace the round friction cone with a pyramid: it turns one cone into several linear constraints.

Beyond this are _nonlinear programs_, where the cost and constraints can be anything. Rotations, the distance between two objects, and the choice of when to make contact all lead us here. The solver starts from an initial guess and walks downhill until it can't improve, which may only be a _local_ minimum. A different guess may lead to a different answer, so a common
trick is to try many of them and to keep the best. We get much more freedom in what we can write down, and we give up the guarantee that we've found the best solution. Nothing is free!

| Type | Cost | Constraints | What we get | Where we use it |
|---|---|---|---|---|
| LP | Linear | Linear | The best solution, fast | [Form and force closure](grasp-analysis.md#first-order-form-closure-tests) |
| QP (convex) | Quadratic | Linear | The best solution, fast | [Balancing a block](../planning-controls/contact-planning.md#balancing-in-the-plane) |
| SOCP | Quadratic or linear | Linear and cones | The best solution | [Friction in 3D](../planning-controls/contact-planning.md) |
| LCP | | Complementarity | Depends on the problem, there may be several solutions | [Simulating contact](dynamic-interactions.md#linear-complementarity-formulation-for-contact) |
| Nonlinear | Anything | Anything | A local solution | [Planning pushes](../planning-controls/push-planning.md), [pose estimation](../perception/pose-estimation.md) |

For much more on this subject, we recommend the textbook by [Boyd and Vandenberghe (2004)](../references.md#boyd2004), which is available for free from the authors' website.
