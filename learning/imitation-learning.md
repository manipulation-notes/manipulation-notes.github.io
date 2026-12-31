---
layout: default
title: Imitation Learning
math: true
---

# Imitation Learning

So far in these notes, we have relied on explicit models of the world to make decisions. In this part of the notes, we'll study methods that learn how to act from data. There are two dominant paradigms in learning for decision making:

- **Imitation learning:** You have some expert that is allowed to demonstrate a skill for a task. Your job is to figure out what the expert would do for a variation of the task.
- **Reinforcement learning:** Rather than an expert, you have access to a reward signal. You learn skills that maximize this signal over a distribution of variations of the task.

This section covers imitation learning and the [next section](reinforcement-learning.md) covers reinforcement learning. We'll start with a very brief introduction and then spend most of our time on what changes when the task is manipulation. As we'll see, contact makes
some of the well-known difficulties of imitation learning worse, and introduces a few that are new.

## What is Imitation Learning?

Suppose that we are given a dataset of $n$ expert demonstrations:

$$
\mathcal{D} = \{(\mathbf{s}_{1:T}, \mathbf{a}_{1:T})_i\}_{i=1}^n
$$

where $$\mathbf{s}_t$$ is the state, $$\mathbf{a}_t$$ is the action, and $T$ is the length of the demonstration. In practice we rarely have access to the state. Instead, we have observations $$\mathbf{o}_t$$ such as images and joint angles. We'll use the state to introduce the main ideas and then
switch to observations. We do not have access to a reward function. We assume that it is implicitly described through the expert's demonstrations. Our goal is to find a policy $$\pi_\theta(\mathbf{a} | \mathbf{s})$$ that can:

1. reproduce the demonstrations (memorization), and
2. behave like the expert in variations of the task (generalization).

It is worth asking what we mean by "reproduce". For a reaching task, we may want to reproduce the _trajectory_ of the expert. For manipulation, we usually care about reproducing the _effects_, i.e. the motion of the object. We've already seen an example of the first type in [DMPs](../planning-controls/dmps.md), where one demonstration was enough to
learn a trajectory that generalizes to new goals.

There are three common approaches:

- **Behavior cloning** treats the problem as supervised learning, where the states are the inputs and the actions are the labels.
- **Interactive imitation learning** allows us to go back to the expert and ask for more labels.
- **Inverse reinforcement learning** tries to recover the reward function that the expert was maximizing, and then optimizes it. 

We'll focus on the first two, since these are what is behind most of the recent progress in manipulation, and briefly discuss the [third](#learning-what-the-expert-wants).

## Behavior Cloning

Behavior cloning (BC) finds the policy that makes the actions of the expert as likely as possible:

$$
\max_\theta \; \sum_{(\mathbf{s}, \mathbf{a}) \in \mathcal{D}} \log \pi_\theta(\mathbf{a} | \mathbf{s})
$$

If we choose the policy to be a Gaussian with a fixed variance and mean $$\boldsymbol{\mu}_\theta(\mathbf{s})$$, then this is the same as minimizing the squared error $$\lVert \mathbf{a} - \boldsymbol{\mu}_\theta(\mathbf{s}) \rVert^2$$. This idea is not new. [Pomerleau (1988)](../references.md#pomerleau1988) used it to
train a small neural network to steer a vehicle from camera images.

BC is simple and easy to implement, and this is a big part of its appeal. However, notice what we are optimizing. The loss assumes that we've predicted every step correctly up until $$\mathbf{s}_t$$ and now we're going to predict $$\mathbf{a}_t$$. We are
optimizing the _single-step error along the expert's trajectory_.

### Compounding Errors

Supervised learning assumes that our data is independent and identically distributed. Is this true here? Mathematically, we are asking if the following is true:

$$
\underbrace{\mathbf{s} \sim P(\mathbf{s} | \pi^*)}_{\text{training}} \quad \equiv \quad \underbrace{\mathbf{s} \sim P(\mathbf{s} | \pi_\theta)}_{\text{runtime}}
$$

where $\pi^*$ is the expert. The answer is no, because the policy chooses which states it visits next. Let's go through this one step at a time. To keep things simple, suppose that an action is a small motion that gets added to the state, $$\mathbf{s}_{t+1} = \mathbf{s}_t + \mathbf{a}_t$$. Both the expert and the policy start at $$\mathbf{s}_0$$, and after the first step they are at:

$$
\mathbf{s}_1 = \mathbf{s}_0 + \pi^*(\mathbf{s}_0), \quad \quad \hat{\mathbf{s}}_1 = \mathbf{s}_0 + \pi_\theta(\mathbf{s}_0)
$$

The state $$\mathbf{s}_0$$ is in the dataset, so the policy knows what to do and the two are very close. They aren't identical, since no network is perfect. In the second step, the policy has to choose an action from where it is and not from where it should be:

$$
\hat{\mathbf{s}}_2 = \hat{\mathbf{s}}_1 + \pi_\theta(\hat{\mathbf{s}}_1)
$$

Has it ever seen $$\hat{\mathbf{s}}_1$$ before? No! The expert was never there. So this action is a little worse than the first one, which takes us to a state that is even less familiar, and so on (Fig. 1).

<figure>
<p align="center">
  <img src="figures/compounding-steps.png" style="width: 45vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> The first mistake is small. After that, the policy is making decisions in places that the expert has never shown it.
</figcaption>
</figure>

There are two different sources of error here. The first is the _prediction error_, and we can make it smaller with more data and a better network. The second is the _distribution shift_, which is the growing distance to the states that we've trained on. More of the same data doesn't help with the second one.
If the policy makes a mistake with probability $\delta$ at each step along the expert's trajectories, [Ross and Bagnell (2010)](../references.md#ross2010) show that the total cost can grow with $T^2 \delta$. In regular supervised learning, it would only grow with $T \delta$.

Let's see how this plays out in a manipulation problem. In Fig. 2, a robot pushes a square object along a straight line using one finger. Using the model from [Planar Pushing](../mechanics/pushing.md), we can show that this is unstable: if the finger is a little off-center then the object rotates, which moves the finger even further off-center. The robot needs to keep correcting. The expert is a simple feedback controller, and we train a small neural network
with BC on 10 demonstrations.

<figure>
<p align="center">
  <img src="figures/compounding-error.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> How often a policy manages to keep pushing an object with one finger while it is being disturbed. All of the policies are given the same number of demonstrations. The shaded region covers the middle half of 12 training runs.
</figcaption>
</figure>

If the demonstrations are near-perfect, meaning that the object starts out well aligned and nothing disturbs it, then the policy learns to copy the expert to within 0.2 mm/s. By every measure of supervised learning, this is a great policy! Yet, it loses the object in more than half of the trials within 12 s. If the demonstrations
include disturbances that the expert has to recover from, then the policy never loses the object.

The lesson here is a little more subtle than "errors compound". The two policies use the same network, the same loss, and the same number of demonstrations. **What matters is whether the demonstrations show the policy how to recover.** In practice, this means that a slightly messy set of demonstrations can be
more useful than a perfect one, as long as the expert corrects the mistakes.

### Asking the Expert for Help: DAgger

What if we could ask the expert what to do in the states that the _policy_ visits? This is the idea behind Dataset Aggregation (DAgger) by [Ross et al. (2011)](../references.md#ross2011):

1. Train a policy $\pi_1$ on the expert demonstrations $\mathcal{D}$.
2. Run the policy $\pi_i$ on the robot and record the states that it visits.
3. Ask the expert what they would have done in each of these states.
4. Add these states and actions to $\mathcal{D}$, train $$\pi_{i+1}$$ on all of the data, and return to step 2.

In the first few iterations the policy is not very good, so we can also let the expert take over some of the time. In the original algorithm, the robot uses the expert's action with probability $$\beta_i$$ and we reduce $$\beta_i$$ as the policy improves.
BC is the special case where we never go back to the expert. In our example in Fig. 2, DAgger starts with half of the near-perfect demonstrations and collects the other half this way, and it also never loses the object.

There are two design choices here that are worth thinking about:

- **What do we show the expert?** We could pick any state and ask "what would you do here?". But, we almost always show the expert complete runs of the policy. The states along a run show up as often as the policy actually visits them, and this is precisely the distribution that was missing from our data. It is also easier for a person to judge what is going on when they see what happened before.
- **What do we do with the new labels?** DAgger adds them to everything collected so far and trains again, which is called _data aggregation_. Nothing is forgotten, and training gets slower with every iteration. The alternative is _policy aggregation_: train a new policy only on the latest labels, and then mix it with the previous one, for example by using the new one some of the time and the old one for the rest. This is cheaper, but it is easier to forget what we've learned earlier. Most people
choose to aggregate the data.

The difficulty is in step 3. A person looking at an image cannot easily tell us how many millimeters to move or how hard to push. In manipulation, we often do something slightly different: a person watches the robot and takes over when it is about to fail. We record their correction and add it to the dataset. Keep DAgger in mind for the
[next section](reinforcement-learning.md#privileged-teachers-and-distillation), where the expert will be another policy and we can ask it as many questions as we like for free.

### Learning What the Expert Wants

So far we've been copying what the expert does. Inverse reinforcement learning (IRL) asks _why_ they are doing it. We assume that the expert is maximizing some reward, and we try to find it. A simple version writes the reward as a weighted sum of features:

$$
r(\mathbf{s}_t) = \mathbf{w}^T \boldsymbol{\phi}(\mathbf{s}_t) = \sum_i w_i \, \phi_i(\mathbf{s}_t)
$$

For example, when placing a glass on a table, the features could be the distance to the table, the speed of the glass, and how far it is tilted. We then look for weights $\mathbf{w}$ that make the demonstrations look better than anything else that the robot could have done.

The appeal is that a reward may generalize better than actions. If the table is moved, then the actions of the expert are useless but the reward "gently, upright, and on the table" is still correct. There are a few challenges, however. Where do the features come from, and how do we know that we haven't missed an important one? We can use a neural network in place of the weighted sum, and then we need more data. In addition, many rewards explain the same demonstrations. For example, a reward of zero everywhere explains everything!
Finally, to check if a reward is any good we have to find out what a robot would do with it, so there is typically a reinforcement learning problem hiding inside. We refer the interested reader to [Ziebart et al. (2008)](../references.md#ziebart2008) and [Ho and Ermon (2016)](../references.md#ho2016).

## What is Different About Manipulation?

Now let's think more carefully about what happens when our robot has to touch things.

**Small errors have large effects.** When the robot moves in free space, a 1 mm error in position leads to a 1 mm error in the outcome. When it makes contact, a 1 mm error can be the difference between a peg that slides into a hole and one that jams on its edge. In the language of [contact modes](../mechanics/dynamic-interactions.md),
the policy needs to be accurate enough to stay in the same mode as the expert.

**We record motion, but the task depends on force.** A video of someone wiping a table does not tell us how hard they were pushing. If we train a policy to reproduce the motion of the robot, then it may hover over the table or crush it.
One way to deal with this is to be careful about what we call an action. For example, in the ALOHA system of [Zhao et al. (2023)](../references.md#zhao2023) a person moves a pair of leader arms, and a pair of follower arms copies them. The actions that are recorded are the joint positions of the _leader_ and not the follower. When the follower
is pushing on something, the leader keeps moving and the difference between the two sets the force. This is exactly [Impedance Control](../planning-controls/impedance.md), where the leader provides $$\mathbf{x}_{des}$$. **Even policies that only output positions are controlling force, through the impedance of the robot.**

**There is more than one good way.** An expert may grasp a mug by the handle or by the rim, or go around an obstacle from the left or the right. We'll see shortly that this has a big impact on which loss function we should use.

**The state is hidden.** Friction, mass, and small motions between the hand and the object cannot be seen, and the hand usually blocks the view at the most critical moment. The expert may also be acting on something that the robot cannot observe, such as what they feel in their fingers. [Mandlekar et al. (2021)](../references.md#mandlekar2021) provide a careful study of how these
design choices, along with the quality of the demonstrations, affect the resulting policy.

## What Should the Policy Predict?

The choice of representation for the policy, meaning what goes in and what comes out, is very important. We'll go from the most structured to the least.

### Affordances and Keypoints

James J. Gibson hypothesized that we perceive the world as a collection of _affordances_. We understand objects in terms of what they allow us to do with them: a chair affords sitting and a handle affords grasping ([Gibson, 1979](../references.md#gibson1979)). Affordances are a function of both the observer and the environment, the same chair
doesn't afford sitting to an ant.

They also depend on what we intend to do. A bottle that is standing upright affords drinking. The same bottle, held by its neck, affords whacking someone over the head. The object hasn't changed, only our plans have.

The appeal for robotics is that the same affordance can be offered by a wide variety of objects. If you can find the right visual features that unify these objects, then you get generalization for free. A simple and very common version of this is to treat affordances as an image segmentation problem. Given an
image, we predict a second image where the value of each pixel tells us how good of an idea it is to grasp there. The robot then moves to the best pixel using a planner. If we have a depth camera, then we [know where this pixel is in 3D](../perception/pose-estimation.md#from-images-to-points).

**Start with your gripper.** Affordances are a function of the observer, and here the observer is your robot. Fig. 3 shows where different grippers can pick up a mug. Before you collect any data, ask yourself: How many fingers do we have? How wide do they open? Are they rigid or soft? Does the hand fit into the places that it needs to reach? Labels that were made for a suction cup are close to useless for a parallel-jaw gripper.

<figure>
<p align="center">
  <img src="figures/mug-affordances.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> Good places for picking up a mug (orange) depend on the gripper. The more capable the hand, the more options it has, and the easier the perception problem becomes.
</figcaption>
</figure>

**Then find the labels.** There are two ways of doing this:

- **Ask an expert.** A person marks the good pixels in a set of images. This is what most commercial systems do. Labeling images is much easier for people than labeling point clouds, and we can convert one to the other using the camera model. To keep the number of labels small, we start from a [pre-trained segmentation model](../perception/vision.md#putting-it-to-use) and fine-tune it. A neat trick is to commandeer some of its categories. The model may know 1000 types of objects and you're very unlikely to come across an octopus or an iguana in your warehouse,
so we take their outputs and re-train them to mean "good for grasping" and "good for suction".
- **Let the robot find out.** It tries to grasp in many places and remembers what worked. We'll discuss this in [Reinforcement Learning](reinforcement-learning.md#one-step-reinforcement-learning-affordances). It is more common in research, and more difficult to do at scale.

[Zeng et al. (2017)](../references.md#zeng2017) used this idea to pick up objects from a cluttered bin that the robot had never seen before. The network predicts affordances for four different ways of grasping (two with a suction cup and two with a gripper), and the robot uses whichever one looks the most promising. Only after the object is out of the clutter does it try to find out what it is.

It is interesting to compare this to estimating the pose of an object and then planning a grasp:

- Knowing the object and its [pose](../perception/pose-estimation.md) allows for _precise_ grasping. You know what you are grasping and where it is. The overhead that you pay is solving for the pose, particularly in clutter.
- Affordances allow for _generic_ grasping. You don't really know what you are grasping and you typically don't care. You are solving an easier perception problem at the cost of losing information about the object.

Keypoints are somewhere in the middle. [Manuelli et al. (2019)](../references.md#manuelli2019) represent an object using a few points $$\mathbf{p}_i$$ that have meaning for the task, such as the top, the bottom, and the handle of a mug. The task is then written as costs and constraints on these points. For example, to hang a mug on a hook we look for the motion $(\mathrm{R}, \mathbf{t})$ of the mug that solves:

$$
\begin{aligned}
    \min_{\mathrm{R}, \mathbf{t}} \quad & \sum_i \lVert \mathrm{R} \mathbf{p}_i + \mathbf{t} - \mathbf{p}_i^{goal} \rVert^2 & \text{Bring the points to their goals} \\
    \text{s.t.} \quad & g(\mathrm{R}, \mathbf{t}; \mathbf{p}) = 0 & \text{e.g. the handle is centered on the hook} \\
    & h(\mathrm{R}, \mathbf{t}; \mathbf{p}) \leq 0 & \text{e.g. no collisions}
\end{aligned}
$$

This works across mugs of different shapes and sizes, where the "pose of a mug" is not even well-defined. Show the robot how to do it with one mug, find the same points on another mug, and the rest comes for free. The network that finds the points needs labels, although features from large pre-trained vision models such as DINOv2 ([Oquab et al., 2023](../references.md#oquab2023)) make it possible to match points between different objects with very few of them.

Keypoints work well when the object is rigid, or close to it, and a few points tell us everything that matters. When you think about using them, ask yourself which points you would choose. For a mug, a shoe, or a box this is easy. How about play-dough? Water that is being poured? A sand castle? Hair that needs to be tied up? An onion that is being chopped? For these, it isn't clear what the points should be, or whether they still exist after the next cut.

Both of these treat manipulation as a single decision: look, choose, and then execute. However, most practical manipulation skills are spatio-temporal, they require a sequence of decisions.

### Action Chunks

The next step is to have the policy directly output the motion of the robot. Rather than predicting one action at a time, it has become common to predict a _chunk_ of the next $H$ actions:

$$
\pi_\theta(\mathbf{a}_{t:t+H} | \mathbf{o}_t)
$$

This was popularized by Action Chunking with Transformers (ACT) ([Zhao et al., 2023](../references.md#zhao2023)) and it helps in two ways. First, the policy makes $H$ times fewer decisions, so there are fewer opportunities for errors to compound. Second, it helps with demonstrations where the expert pauses. A policy that only sees the current image cannot tell how long it
has been waiting and may get stuck forever. A chunk includes both the pause and what comes after it.

The cost is that the robot is not reacting to new observations while it executes the chunk. This is fine in free space, but contact can happen at any point. A common compromise is to predict a long chunk, execute the first part of it, and then predict again. This is the same idea as receding horizon control. ACT goes one step further by predicting a new chunk at every time-step and
averaging all of the predictions for the current action.

One way to picture an action chunk is as a small image, with one row for each joint of the robot and one column for each time-step. This is more than a metaphor. Many of the networks that generate images can generate action chunks as well, with only small changes. We'll use this next.

### Policies That Can Make Up Their Mind

Let's return to the problem of having more than one good way to complete a task. In Fig. 4, the expert drives around an obstacle, half of the time from the left and half of the time from the right. If we train a policy with the squared error, it learns the average of the demonstrations. The average of left and right is straight into the obstacle!

<figure>
<p align="center">
  <img src="figures/multimodal.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> <b>Left Panel:</b> Demonstrations of a robot avoiding an obstacle. <b>Middle Panel:</b> A policy trained using the squared error hits the obstacle in 96% of the trials. <b>Right Panel:</b> The same network trained with flow matching commits to one side, and hits the obstacle in about 2% of the trials.
</figcaption>
</figure>

The fix is to learn the _distribution_ of the actions rather than their average, and then sample from it. This is what generative models were built to do. The most popular ones for manipulation are diffusion models and flow matching. The two are closely related and we'll go over flow matching here since it is a little easier to write down.

Let $\mathbf{a}$ be an action chunk from the dataset, and let $$\boldsymbol{\nu} \sim \mathcal{N}(0, \mathrm{I})$$ be a chunk of pure noise. We draw a straight line between the two using $\eta \in [0, 1]$:

$$
\mathbf{a}^\eta = \eta \, \mathbf{a} + (1 - \eta) \, \boldsymbol{\nu}
$$

As $\eta$ goes from 0 to 1, noise turns into an action, and it does so with velocity $\mathbf{a} - \boldsymbol{\nu}$. We train a network $$\mathbf{u}_\theta$$ to predict this velocity from the noisy action and the observation:

$$
\min_\theta \; \mathbb{E}_{\eta, \, \boldsymbol{\nu}, \, (\mathbf{o}, \mathbf{a}) \sim \mathcal{D}} \left[ \lVert \mathbf{u}_\theta(\mathbf{a}^\eta, \mathbf{o}, \eta) - (\mathbf{a} - \boldsymbol{\nu}) \rVert^2 \right]
$$

To choose an action, we start from random noise and follow the velocity in small steps:

$$
\mathbf{a}^{\eta + \Delta \eta} = \mathbf{a}^\eta + \Delta \eta \, \mathbf{u}_\theta(\mathbf{a}^\eta, \mathbf{o}, \eta)
$$

You'll notice that the loss is still a squared error, so why doesn't it average? At the beginning, when $\mathbf{a}^\eta$ is all noise, it does. However, as we take steps, $\mathbf{a}^\eta$ begins to look a little more like "left" or a little more like "right", and the network can use this to commit to one of them.
**The random noise is what breaks the tie.**

Diffusion Policy ([Chi et al., 2023](../references.md#chi2023)) follows the same recipe with a network that predicts the noise rather than the velocity, and executes the resulting chunks with receding horizon control. Flow matching itself is due to [Lipman et al. (2022)](../references.md#lipman2022).

ACT uses another generative model, a conditional variational autoencoder. Two people who perform the same task will do it slightly differently, and even the same person will never do it in the same way twice. During training, a second network called the encoder looks at the demonstrated chunk and summarizes how it was done in a small vector $\mathbf{z}$, the "style" variable. The policy is given $\mathbf{z}$ and has to reproduce the chunk. Since the style explains the differences, the policy no longer needs to average over them. We also encourage the values of $\mathbf{z}$ to
look like samples from $\mathcal{N}(0, \mathrm{I})$. This way we know what to do at runtime, when there is no demonstration to encode: we throw away the encoder and set $\mathbf{z} = 0$, the most typical style.

Here is a brief overview of the generative models that you'll come across. All of them learn to turn random noise into something that looks like the data:

| Model | How it generates | Where you'll see it |
|---|---|---|
| Generative adversarial network ([Goodfellow et al., 2014](../references.md#goodfellow2014)) | One network generates in a single step, while a second one learns to tell its results from real data | Images. Fast, but tricky to train |
| Variational autoencoder ([Kingma and Welling, 2013](../references.md#kingma2013)) | Compresses the data into a few numbers that look like a Gaussian, and learns to decode them | ACT |
| Diffusion ([Ho et al., 2020](../references.md#ho2020)) | Starts from noise and removes a little bit of it at a time | Diffusion Policy |
| Flow matching ([Lipman et al., 2022](../references.md#lipman2022)) | Starts from noise and follows a velocity field to the data | $\pi_0$, which we discuss below |

There are other ways of representing more than one solution, for example [Florence et al. (2021)](../references.md#florence2021) learn an energy function whose minima are good actions.

## Vision-Language-Action Models

Behavior cloning is such a simple idea that it is easy to scale it up to very large datasets. The promises of scale are:

- generalization through seeing many robots, objects, and scenes, and
- bootstrapping the general sense knowledge that is captured by large vision-language models.

A Vision-Language-Action (VLA) model is a policy that takes in images $$\mathbf{o}_t$$ and an instruction in plain language $\ell$, and returns actions:

$$
\pi_\theta(\mathbf{a}_{t:t+H} | \mathbf{o}_t, \mathbf{q}_t, \ell)
$$

where $$\mathbf{q}_t$$ is the state of the robot, e.g. its joint angles, which not every model uses. What makes it a VLA is where $\theta$ comes from. We start with a vision-language model that was trained on images and text from the internet, and fine-tune it on robot demonstrations. The idea is that if the model already knows what a carrot is,
then we don't need to teach it using a robot. Once we look past the size of these models, training is still behavior cloning. **Everything we've said about behavior cloning so far also applies to VLAs.**

The main design choice is how to get actions out of a model that was built to produce text. Fig. 5 shows the two common answers.

<figure>
<p align="center">
  <img src="figures/vla.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 5:</b> Two ways of turning a vision-language model into a policy: writing actions as if they were words (top), and adding a second network that generates continuous actions (bottom).
</figcaption>
</figure>

### Actions as Words: RT-2 and OpenVLA

Language models predict one token (a word, or a piece of one) at a time. RT-2 ([Brohan et al., 2023](../references.md#brohan2023)) made the observation that if we write actions as tokens, then we can train the model on robot data in exactly the same way as on text.

Let's walk through how this works in OpenVLA ([Kim et al., 2024](../references.md#kim2024)), since it is open-source and you can try it yourself. The model has three pieces:

1. Two pre-trained vision encoders that turn the image into features. SigLIP is good at capturing _what_ is in the image, and DINOv2 is good at capturing _where_ things are.
2. A small network that maps these features to the same space as the word embeddings.
3. A Llama 2 language model with 7 billion parameters, that takes in the image features and the instruction and predicts the action.

The action is a small change in the pose of the gripper along with a command to open or close it, so 7 numbers. Each number is replaced by one of 256 bins:

$$
b_i = \text{floor}\left( 256 \, \frac{a_i - q_{1,i}}{q_{99,i} - q_{1,i}} \right)
$$

limited to be between 0 and 255. Here, $$q_{1,i}$$ and $$q_{99,i}$$ are the 1st and 99th percentiles of that number in the training data. The percentiles are used in place of the minimum and maximum so that a few unusual actions do not stretch the bins. Each bin takes the place of one of the 256 least used tokens in the vocabulary of the language model. The model is then
trained to predict the 7 tokens, one after the other:

$$
\min_\theta \; -\sum_{i=1}^{7} \log \pi_\theta(b_i | b_{1:i-1}, \mathbf{o}_t, \ell)
$$

This is precisely the BC loss that we started with, where the policy is now a distribution over bins. Since it is a distribution, it can represent more than one good way of completing the task. OpenVLA was trained in this way on 970,000 demonstrations from the
Open X-Embodiment dataset ([2023](../references.md#openx2023)), which pools the data of many labs.

### Actions as a Flow: π<sub>0</sub>

The downside of tokens is that they are generated one at a time. OpenVLA produces a single action about 6 times per second on a desktop GPU. If we'd like a chunk of 50 actions for a robot with two arms, this quickly becomes very slow. There is a second, more subtle problem. If the robot is controlled at a high frequency, then consecutive actions are almost
identical. The model can do well on its loss by simply repeating the last token, without learning anything about the task.

$\pi_0$ ([Black et al., 2024](../references.md#black2024)) keeps the pre-trained vision-language model, and adds a second and smaller network called the _action expert_ that generates a whole chunk using the flow matching we discussed above. It takes only 10 steps to go from noise to actions, and the vision-language model only has to run once. This allows $\pi_0$ to
control robots at up to 50 Hz. It was trained on about 10,000 hours of demonstrations from 7 different robot configurations.

These two approaches are not as far apart as they seem. [Pertsch et al. (2025)](../references.md#pertsch2025) keep the tokens but first compress the chunk using a discrete cosine transform, the same trick that is used in JPEG images. This removes the repetition and works for high frequency control. [Kim et al. (2025)](../references.md#kim2025) study how to fine-tune OpenVLA and find that
predicting chunks of continuous actions makes it both faster and more successful.

| | Tokens (RT-2, OpenVLA) | Flow matching ($\pi_0$) |
|---|---|---|
| Actions are | Discrete, one of 256 bins | Continuous |
| Generated | One number at a time | A whole chunk at once |
| Loss | Cross-entropy, the same as for text | Squared error on the velocity |
| Main advantage | Simple, reuses the language model as is | Fast and precise |

### Data and Fine-Tuning

Language models are trained on the internet, and there is no internet of robot data. This is perhaps the biggest difference between the two. Efforts to address this include pooling data across labs ([Open X-Embodiment, 2023](../references.md#openx2023)), collecting data in many different places using the same robot ([Khazatsky et al., 2024](../references.md#khazatsky2024)), and removing
the robot altogether by giving people a hand-held gripper with a camera on it ([Chi et al., 2024](../references.md#chi2024)).

Even the largest models do not work very well out of the box on a new robot. The typical recipe is to collect a small number of demonstrations for your robot and task and to fine-tune. You do not need to update all of the parameters. OpenVLA, for example, can be fine-tuned by changing only 1.4% of them, in 10 to 15 hours on a single GPU.

### VLAs Through the Lens of Contact

The recent progress is remarkable. It is now possible to ask a robot to fold laundry or clear a table using a single model. Let's put on our mechanics hat and think carefully about what these models can and cannot do for manipulation.

**How fast can it react?** At 6 Hz, there are roughly 170 ms between decisions. If the hand approaches a table at 5 cm/s, it moves by 8 mm in that time. Whatever happens during the first moments of contact is not decided by the VLA. It is decided by the low-level controller and its [impedance](../planning-controls/impedance.md). Delay causes
problems of its own, since by the time that an action chunk is ready the world has moved on. [Black et al. (2025)](../references.md#black2025) discuss how to deal with this.

**What can it feel?** Most VLAs take in images, language, and sometimes joint angles. They do not take in force or touch. For tasks such as picking and placing, vision is often enough. When we need to know how hard we're pushing, or whether an object is slipping, it is not. No amount of scale can recover information that was never recorded.

**What does it control?** The output is usually a position, and the stiffness that comes with it is fixed by someone else. This means that the same action can be gentle on one robot and destructive on another.

**How do we know that it works?** Evaluating a policy on a real robot is slow, so it is common to see results from 10 trials. If a policy succeeds in 8 out of 10 trials, then its true success rate is anywhere between 44% and 97% (with 95% confidence). Be careful when comparing two policies on this basis!

Finally, imitation has a ceiling. A policy that perfectly imitates the expert is as good and as fast as the expert, and no better. A promising direction is to use demonstrations to get started and then let the robot improve through its own experience, for example as in $$\pi^*_{0.6}$$ ([Physical Intelligence, 2025](../references.md#pi2025)). This takes us to
[Reinforcement Learning](reinforcement-learning.md).

## When Should We Use Imitation Learning?

| Use when | Think twice when |
|---|---|
| It is easy to show the robot what to do | You cannot demonstrate the task, e.g. fast in-hand manipulation |
| It is hard to write down a reward | You need to be better or faster than the expert |
| The demonstrations cover the states that the robot will visit, including recoveries | A single mistake is dangerous or cannot be undone |
| Small deviations are not too bad | The task is long and there is no way of correcting the policy |
| What the expert sees and feels is also available to the policy | The expert relied on something that the robot cannot sense |
