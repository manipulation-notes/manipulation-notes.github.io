---
layout: default
title: Reinforcement Learning
math: true
---

# Reinforcement Learning

In [Imitation Learning](imitation-learning.md), an expert showed our robot what to do. In this section, there is no expert. Instead, the robot tries things, receives a reward, and learns to do more of what worked. We'll start with a very brief introduction to reinforcement learning (RL). For a proper treatment, we refer the interested
reader to the excellent text by [Sutton and Barto (2018)](../references.md#sutton2018). We then turn to manipulation, where most of the recent progress has come from training in simulation and transferring to the real world. A theme that you'll see throughout is _distillation_: first learn how to solve
the task with every advantage that a simulator can offer, and then teach a second policy to do the same with only what the real robot has.

## What is Reinforcement Learning?

At each time-step the robot is in state $$\mathbf{s}_t$$, takes action $$\mathbf{a}_t$$, receives a reward $$r_t$$, and moves to a new state $$\mathbf{s}_{t+1}$$. Our goal is to find the policy that collects the most reward over time:

$$
\max_\theta \; J(\theta) = \mathbb{E}_{\pi_\theta} \left[ \sum_{t=0}^{\infty} \gamma^t \, r_t \right]
$$

where $0 < \gamma < 1$ is the discount factor, and says that we prefer rewards that come sooner. The expectation is over the randomness of the policy and of the world. The key difference with trajectory optimization, for example in [Planning Through Contact](../planning-controls/contact-planning.md), is that we do not assume a
model of the dynamics. We only assume that we can try things and see what happens.

It is useful to define the _value_ of a state $$V(\mathbf{s})$$ as the reward we expect to collect starting from it, and the _action-value_ $$Q(\mathbf{s}, \mathbf{a})$$ as the reward we expect to collect if we first take action $\mathbf{a}$. The difference between the two is called the _advantage_:

$$
A(\mathbf{s}, \mathbf{a}) = Q(\mathbf{s}, \mathbf{a}) - V(\mathbf{s})
$$

and it tells us whether an action is better or worse than what the policy usually does. There are two families of methods that you'll come across in manipulation.

**Policy gradient methods** update the policy directly. The gradient of our objective can be written as:

$$
\nabla_\theta J(\theta) \propto \mathbb{E}_{\pi_\theta} \left[ \nabla_\theta \log \pi_\theta(\mathbf{a} | \mathbf{s}) \, A(\mathbf{s}, \mathbf{a}) \right]
$$

Take a moment to compare this to [behavior cloning](imitation-learning.md#behavior-cloning), where we also maximized $\log \pi_\theta(\mathbf{a} | \mathbf{s})$. Here, the policy imitates _itself_, but weighted by how well each action worked. Good actions become more likely and bad actions become less likely. Notice that we
never needed the gradient of the dynamics.

The most widely used version is Proximal Policy Optimization (PPO) ([Schulman et al., 2017](../references.md#schulman2017)). The advantage was estimated using the old policy, so it is only accurate if the new policy stays nearby. PPO enforces this by limiting how much we gain from changing the probability of an action:

$$
\max_\theta \; \mathbb{E} \left[ \min \left( \rho \, A, \; \text{clip}(\rho, 1 - c, 1 + c) \, A \right) \right], \quad \quad \rho = \frac{\pi_\theta(\mathbf{a} | \mathbf{s})}{\pi_{old}(\mathbf{a} | \mathbf{s})}
$$

where the clip range $c$ is usually around 0.2. PPO is simple and stable, but it throws away its data after each update. This is fine when data is cheap, i.e. in simulation.

**Off-policy methods** learn $Q$ from all of the data collected so far, no matter which policy collected it, and then choose actions that make $Q$ large. Examples are Soft Actor-Critic ([Haarnoja et al., 2018](../references.md#haarnoja2018)) and QT-Opt ([Kalashnikov et al., 2018](../references.md#kalashnikov2018)). They need far less data, and this makes them popular
for learning directly on the robot.

## One-Step Reinforcement Learning: Affordances

The simplest version of RL in manipulation has only one step. Recall from [Imitation Learning](imitation-learning.md#affordances-and-keypoints) that we can represent affordances with an image, where the value of each pixel tells us how good of an idea it is to act there. Previously, an expert labeled the pixels. Now, let the robot find out for itself:

1. Take an image and predict $$Q(\mathbf{s}, \mathbf{a})$$ for each action, where an action is a grasp at one of the pixels.
2. Execute the action with the largest $Q$ (and, every now and then, a random one).
3. Check if the grasp worked. The reward is 1 if it did, and 0 otherwise.
4. Update the network so that the prediction at this pixel is closer to the reward, and return to step 1.

Since there is only one step, $Q$ is just the probability of success and we've turned RL into classification with labels that the robot collects on its own.

Let's be a little more precise about what an action is. If we always grasp from above, then a grasp has four numbers, $\mathbf{a} = (x, y, z, \theta)$: where to go, and how to turn the gripper. Two of these come from the choice of the pixel, and the height $z$ comes from the depth at this pixel. This is sometimes called a 2.5D problem, since we aren't using all of 3D space. To choose the angle, there is a neat trick. We rotate the _image_ and only ever consider grasps along one direction. If we do this for 16 rotations, then the network gives us 16 maps, and we choose the best
pixel from all of them. The network never has to learn what a rotation is.

[Zeng et al. (2018)](../references.md#zeng2018) extended this idea to two types of actions, pushing and grasping, and to more than one step. There is one network for each of them, and both look at the same rotated images. The robot executes whichever action has the largest $Q$. A successful grasp gets a reward of 1. A push does not pick up anything, so it only gets a reward of 0.5 for changing the scene. But, it can
separate objects so that the _next_ grasp succeeds. This is the discount factor $\gamma$ at work: the robot learns to push because of what it makes possible later. It is also a nice example of the [interactive perception](../perception/vision.md#when-in-doubt-push-it) that we discussed earlier, except that here nobody told the robot to do it.

## Why is Manipulation Hard for Reinforcement Learning?

**Nothing happens until we make contact.** Suppose that our reward is the distance between an object and its goal. Until the robot touches the object, all actions are equally bad and there is nothing to learn from. The solution is often to add other terms that guide the robot, such as the distance between the hand and the object. This is called reward shaping and it
is a bit of an art. A robot will find creative ways of collecting reward that have nothing to do with your task. More recently, [Ma et al. (2023)](../references.md#ma2023) have used language models to write and improve these rewards.

**It needs a lot of trials.** For example, ADEPT, which we discuss below, was trained for 11 billion steps. At 100 steps per second, this would take a real robot about 3.5 years without a break.

**Trials are expensive.** Every trial needs to start with the object back in its place, and somebody has to put it there. In addition, trial and error with contact forces is a good way of breaking a robot.

Given all of this, you might wonder why RL works at all with something as discontinuous as contact. As we saw in [Smooth Contact Models](../mechanics/smooth-contact.md#gradients-through-contact), averaging over random actions smooths out the discontinuity. If some of the random actions make contact then the policy receives a signal that it should do so more often.
RL doesn't need to know about contact modes, it samples them.

The last two difficulties are why simulation is so attractive. We can run thousands of robots in parallel, reset them instantly, and break as many as we like.

## Sim-to-Real

The catch is that the simulator is not the real world, and the policy will be tuned to the world that it was trained in. The difference between the two is called the _sim-to-real gap_. For manipulation it has a few main sources:

- **Contact:** As we discussed in [Smooth Contact Models](../mechanics/smooth-contact.md), simulated objects penetrate and creep.
- **Parameters:** We do not know the mass, friction, and stiffness of the objects that the robot will come across.
- **Actuation:** Real motors have delays, friction, and backlash.
- **Sensing:** Rendered images do not look like real images, and tactile sensors are particularly difficult to simulate.

One response is to measure what we can and improve the simulator. We'll discuss how in [State Estimation Through Contact](../perception/state-estimation.md#estimating-physical-parameters). But, some things can't be measured ahead of time, and this is where randomization comes in.

### Domain Randomization

Instead of training in one simulator, let's train in many. Let $\boldsymbol{\xi}$ denote the parameters of the simulator, such as friction, mass, delays, or the color of the table. We draw them from a distribution at the start of every trial, and maximize the average:

$$
\max_\theta \; \mathbb{E}_{\boldsymbol{\xi} \sim p(\boldsymbol{\xi})} \; \mathbb{E}_{\pi_\theta} \left[ \sum_{t} \gamma^t \, r_t \right]
$$

The hope is that the real world looks like just one more variation. [Tobin et al. (2017)](../references.md#tobin2017) used this to train an object detector using only unrealistic rendered images, and [Peng et al. (2017)](../references.md#peng2017) randomized the dynamics to push an object with a real robot.

It is worth thinking about what kind of policy this gives us. Let's take a simple example: we'd like to slide a puck along a table so that it stops 50 cm away. If we release it with velocity $v$, it comes to a stop after $v^2 / (2 \mu g)$. We do not know $\mu$. Fig. 1 shows how far three different policies miss the target, all trained with a policy gradient.

<figure>
<p align="center">
  <img src="figures/randomization.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> Sliding a puck to a target on a table with unknown friction. The shaded region shows the friction coefficients used for randomization. The policy with memory gets to push twice, and sees where the puck stopped after the first push.
</figcaption>
</figure>

- The first policy was trained with $\mu = 0.35$. It is perfect if this is correct, and it can miss by more than 60 cm if it is not.
- The second policy was trained with friction between 0.15 and 0.55. Its worst miss is much smaller, but it is not actually good anywhere. It found a compromise between all of the tables.
- The third policy was trained on the same tables, but it gets to push twice and it remembers what happened the first time. It misses by less than 1 cm on all of them.

The first push of the third policy is an experiment. It reveals the friction, and the second push makes use of it. We never told the policy to estimate friction, but doing so is the best way to collect reward. **Randomization makes a policy robust. Randomization with memory makes it adaptive.** OpenAI saw this when training a robot hand to solve a Rubik's cube
([2019](../references.md#openai2019)), and Rapid Motor Adaptation ([Kumar et al., 2021](../references.md#kumar2021)) builds it in, by training a second network to infer the parameters from the recent history of the robot. The latter was developed for walking robots and then used by [Qi et al. (2022)](../references.md#qi2022) to rotate objects in the hand.

How much should we randomize? If it is too little, the policy fails in the real world. If it is too much, then the task becomes so difficult that the policy never learns anything. Automatic Domain Randomization (ADR) ([OpenAI, 2019](../references.md#openai2019)) treats this as a curriculum. We start with almost no randomization and expand the range of a parameter whenever the policy does well at the edge of its current range.

## Privileged Teachers and Distillation

Randomization introduces a new problem. The policy must now deal with images, unknown physics, and memory all at once, and learning this with RL from scratch is slow. A very successful idea is to split the problem in two, as shown in Fig. 2:

<figure>
<p align="center">
  <img src="figures/teacher-student.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> A teacher learns with information that is only available in simulation. A student then learns to choose the same actions using what the real robot can sense.
</figcaption>
</figure>

1. **Teacher:** In simulation, we know everything: the pose of the object, the friction, and all of the contact forces. Let's give all of this _privileged_ information $$\mathbf{s}_t$$ to a policy $$\pi_T$$ and train it with RL. This is fast because the state is small and there are no images to render.
2. **Student:** Train a policy $$\pi_\theta$$ that only has access to the observations of the real robot $$\mathbf{o}_{1:t}$$ to choose the same actions:

$$
\min_\theta \; \mathbb{E}_{\pi_\theta} \left[ \lVert \pi_\theta(\mathbf{o}_{1:t}) - \pi_T(\mathbf{s}_t) \rVert^2 \right]
$$

This should look very familiar, it is imitation learning! The expectation is over the states that the _student_ visits, so this is [DAgger](imitation-learning.md#asking-the-expert-for-help-dagger). The difficulty we had with DAgger was that a person can't tell us what they would have done in every state. Here, the expert is a neural network that never
gets tired. The idea was proposed by [Chen et al. (2019)](../references.md#chen2019), who called it "learning by cheating" in the context of driving, and [Lee et al. (2020)](../references.md#lee2020) used it to teach a legged robot to walk over difficult terrain. The process of transferring what one policy knows to another is called _distillation_.

### What Gets Lost in Distillation?

The student is asked to copy a teacher that knows more than it does. If the student cannot tell two situations apart, then the best it can do is to average what the teacher does in each of them:

$$
\pi_\theta(\mathbf{o}_{1:t}) = \mathbb{E} \left[ \pi_T(\mathbf{s}_t) \, | \, \mathbf{o}_{1:t} \right]
$$

We've already seen that averages can be dangerous. There is also a more subtle issue. Because the teacher already knows everything, it never needs to look for information. Think back to our puck. A teacher that knows the friction reaches the target with its first push, and so it never shows the student how to use the first push as an experiment. The same is true for moving the
head to see behind an object, or for feeling around for the edge of a hole. **A student cannot learn to gather information from a teacher that never had to.**

There are a few ways to address this:

- Make the teacher more like the student. [Singh et al. (2025)](../references.md#singh2025) find that a teacher that sees depth images makes for a better student than one that sees the exact state.
- Let the student continue to learn from the reward, so that it can deviate from the teacher when this helps. We'll see an example of this in HydroShear.
- Only use privileged information for the critic, which estimates $V$ or $Q$ during training and isn't needed on the real robot. This is known as an asymmetric actor-critic.

## Dexterous Manipulation

Multi-fingered hands are where sim-to-real RL has made the biggest difference. These hands have 16 or more joints, and contact is made and broken all the time. This makes planning very difficult, and as anybody who has tried can tell you, controlling one remotely to collect demonstrations isn't easy either.

A turning point was [OpenAI (2018)](../references.md#openai2018), who trained a policy in simulation to reorient a block in the hand and transferred it to a real robot using randomization. [Handa et al. (2022)](../references.md#handa2022) showed in DeXtreme that this could be done with a more affordable hand, using a simulator that runs on a GPU, automatic randomization, and cameras to
track the object. Others have shown that a hand can reorient thousands of different objects ([Chen et al., 2021](../references.md#chen2021)), do so with the hand facing down using a single depth camera ([Chen et al., 2022](../references.md#chen2022)), and combine vision and touch ([Qi et al., 2023](../references.md#qi2023)).

The next step was to attach the hand to an arm. An arm can do a lot more damage, so the question of safety becomes important. DextrAH-G ([Lum et al., 2024](../references.md#lum2024)) places a controller called a geometric fabric ([Van Wyk et al., 2021](../references.md#vanwyk2021)) between the policy and the robot. The policy chooses where it would like the hand to go, and the
fabric generates a smooth motion that gets there while avoiding collisions and joint limits. You can think of it as a relative of the [DMPs](../planning-controls/dmps.md) we studied earlier: a dynamical system that is well-behaved no matter what the policy asks of it. The policy is trained as a teacher with privileged information and distilled to a student that uses depth images.
DextrAH-RGB ([Singh et al., 2024](../references.md#singh2024)) does the same with color images.

Another line of work considers assembly with parallel-jaw grippers, where the difficulty is precision rather than the number of joints. Factory ([Narang et al., 2022](../references.md#narang2022)) made it possible to simulate tight-fitting parts such as nuts and bolts fast enough for RL. IndustReal ([Tang et al., 2023](../references.md#tang2023)) transferred the resulting policies to a real robot, and
AutoMate ([Tang et al., 2024](../references.md#tang2024)) scaled this up to 100 different assemblies. In FORGE ([Noseworthy et al., 2024](../references.md#noseworthy2024)), the policy is told how much force it is allowed to use, which is a nice example of bringing contact forces back into the picture.

### ADEPT: Learn to Handle Objects First

In most of the work so far, each new task starts from scratch. This seems wasteful. Picking up a peg and picking up a plate have a lot in common, and all of it needs to be rediscovered. ADEPT ([Lee et al., 2026](../references.md#lee2026)) borrows a recipe from language models, _pre-train and then post-train_:

- **Pre-train:** Learn one general skill, which is to grasp an object and move it to any desired pose. The policy practices on 16 simple shapes with a lot of randomization. This is even done with a curriculum on gravity, where objects start out weightless and slowly become heavier.
- **Post-train:** Use this policy as the starting point for a new task, such as inserting a peg or placing a dish in a rack.

You might think that we can just continue running RL on the new task. It turns out that this destroys the skill very quickly. To see why, think about what is happening at the start of post-training. The policy is good but the critic knows nothing about the new reward, so the advantages are mostly noise, and we use this noise to update our good policy.
Further, the new task usually comes with new observations that the policy has never seen. ADEPT addresses these one at a time:

1. **Distill** the pre-trained policy into a new one that takes in the observations of the new task. In this step the two policies should behave the same.
2. **Warm up the critic** by keeping the policy fixed and only updating the critic, until its estimates make sense.
3. **Fine-tune carefully** with PPO, using a much smaller learning rate and a smaller clip range $c$ (0.05 rather than 0.2), so that the policy cannot move far in a single update.

Finally, the policy is distilled once more into a student that uses stereo cameras (and touch, for one of the hands) and deployed on the real robot without any further training. The difference that pre-training makes is large. On the insertion tasks, a policy trained from scratch stops improving at a low level of randomization even after 9 billion steps. The
pre-trained policy gets much further with 11 billion steps in total, 8 billion of which are for the general skill and can be reused for the next task. On the real robots, it succeeds in 3 to 6 out of 10 trials for the different tasks with one hand, and 8 out of 10 with a second hand that has tactile sensors. These numbers are also
a reminder that dexterous manipulation is far from solved.

**Distillation plays two different roles here.** The first time it moves a skill to a new set of observations so that learning can continue, and the second time it moves the skill to the real robot.

### HydroShear: Teaching Robots to Use Touch {#hydroshear}

Many tasks can't be completed using vision alone. When we insert a plug into a socket, the hand blocks the view and we rely on the small forces that we feel in our fingertips. In particular, we feel _shear_: the way that our skin is stretched to the side when an object is pushed or twisted in our grasp. If we'd like to train a policy that uses this signal in simulation, then we
must be able to simulate it.

Vision-based tactile sensors measure shear by placing a camera behind a soft gel and tracking how markers on the gel move. HydroShear ([Dang et al., 2026](../references.md#dang2026)) simulates this motion by building on the [pressure field](../mechanics/smooth-contact.md#contact-patches) model of contact. The important observation is that shear depends on the _path_ of the object and not just on where it is.
If you press your finger on a table and slide it to the left, the skin is stretched differently than if you had slid it to the right, even when it ends up in the same spot.
So, for each point on the surface of the gel, the simulator keeps track of the force by adding up the small motions that the point has gone through while in contact:

$$
f_n \leftarrow f_n + k_n \, \Delta d_n, \quad \quad \mathbf{f}_t \leftarrow \mathbf{f}_t + k_t \, \Delta \mathbf{d}_t
$$

where $\Delta d_n$ and $$\Delta \mathbf{d}_t$$ are how far the object moved into and along the gel during the time-step, and $k_n$ and $k_t$ are the stiffnesses for that small piece of the surface (the paper writes these in terms of the area of the piece and the properties of the gel). If the tangential force leaves the friction cone, it is scaled back to the boundary and that point slips. This is the same
stick-slip behavior that we studied for the [point mass](../mechanics/dynamic-interactions.md), but now some of the points on a patch can be slipping while others are sticking. The marker motion then follows from these forces. There are only four parameters to fit using a real sensor.

With this simulator in hand, a teacher is trained with RL using privileged information, and then distilled into a student that feels the shear. Recall that a student can do better if it can keep learning from the reward. In HydroShear, the student uses the _critic_ of the teacher: the critic knows how good a state is and can guide the student even in situations where simply copying the teacher
is not possible. The resulting policies are deployed on the real robot without further training and succeed in 93% of the trials across four tasks: inserting pegs, packing bins, placing books on a shelf, and opening drawers. The same pipeline with tactile images succeeds in 34% of the trials, and with other shear simulators in 58 to 61%.

**A better model of contact led to a better policy.** This is worth emphasizing because it is easy to think that with enough data and randomization the mechanics no longer matter. The simulator is where our knowledge of contact enters the learning problem.

## Learning on the Real Robot

Can we skip the simulator? The gap disappears but all of the difficulties we listed above return, so the focus shifts to making the most of every trial.

- **Use many robots.** QT-Opt ([Kalashnikov et al., 2018](../references.md#kalashnikov2018)) learned to grasp from images using data from several robots, for a total of over 580,000 grasp attempts.
- **Start from a controller that almost works.** In residual RL ([Johannink et al., 2018](../references.md#johannink2018)), a conventional controller does most of the work and the policy learns a small correction to it. This is a good fit for contact, since the controller can handle the motion and the policy can handle the friction that we do not know how to model.
- **Start from demonstrations.** [Ball et al. (2023)](../references.md#ball2023) show that simply mixing demonstrations into the data of an off-policy method goes a long way. [Luo et al. (2024)](../references.md#luo2024) add a person who can step in and correct the robot, and learn precise assembly tasks directly on real robots. This is very close to DAgger, except that the robot can become better than the person.
- **Start from a VLA.** $$\pi^*_{0.6}$$ ([Physical Intelligence, 2025](../references.md#pi2025)) improves a [VLA](imitation-learning.md#vision-language-action-models) using the experience that it gathers on the job, and [Dong et al. (2026)](../references.md#dong2026) use a small and fast policy to edit the actions of a large and slow one.

You'll notice that all of these begin with something that already works, at least a little. The line between imitation learning and reinforcement learning is getting blurry.

## Imitation or Reinforcement?

| | Imitation Learning | Reinforcement Learning |
|---|---|---|
| We need | Demonstrations | A reward and a safe place to practice |
| Performance is limited by | The expert | The reward and the simulator |
| Works well when | It is easy to show and hard to describe | It is easy to describe and hard to show |
| Contact forces | Only what the expert's motion implies | Learned through trial and error |
| Fails because of | States that are missing from the data | The sim-to-real gap |
| Examples | Folding laundry, clearing a table | In-hand reorientation, tight insertions |
