---
layout: default
title: Tactile Sensing
math: true
---

# Tactile Sensing

Try to button your shirt while wearing thick winter gloves. You can see perfectly well, your arms and fingers move just as they always do, and yet it is close to impossible. What you've lost is the sense of touch. Most robots spend their entire lives wearing those gloves!

In this section, we'll look at the sensors that give a robot a sense of touch, what they measure, and what we can do with these measurements. In the [next section](state-estimation.md), we'll combine them with our models of contact to keep track of the state of the world.

## What Can Touch Tell Us?

Here are a few things that are difficult or impossible to know from an image alone:

- **How heavy is it, and how slippery?** A full carton of milk looks the same as an empty one. Mass and friction decide how we should push and grasp an object, and neither one of them is visible.
- **What is on the other side?** A camera sees at most one side of an object. When a robot pushes a box, the face that it is touching is usually the one that the camera can't see.
- **Are we touching it?** A gap of half a millimeter is invisible to most depth cameras. For the object, it is the difference between moving and not moving.
- **How hard are we squeezing, and is it about to slip?** An image of a hand holding a glass looks the same right before the glass slips as it does during a perfectly safe grasp.

You'll notice that these are exactly the quantities that show up in [Mechanics](../mechanics/preliminaries.md): mass, friction, contact locations, and contact forces. **Vision sees geometry, touch feels mechanics.**

## Sensors

We can divide touch sensors into two families, based on whether they give us one measurement for the entire contact or many.

**Localized sensors** measure the total force and torque that passes through one point. The most common one is the force/torque sensor, which returns six numbers: three forces and three torques. It does so thousands of times per second and can pick up very small forces. Many robots have one in the wrist, and they can also be placed in the fingertips. The location matters. A sensor in the wrist adds up everything that happens below it, including the
weight of the hand itself. A sensor in the fingertip only measures the contact at this finger, but now we need one for each of them.

**Distributed sensors** measure what is happening at many points over the contact patch, like our skin. An early example is the BioTac ([Wettels et al., 2008](../references.md#wettels2008)), which is shaped like a human fingertip: a rubber skin filled with a liquid, and electrodes that measure how the liquid moves when we press on it. Today, the most popular ones have a small camera inside, as shown in Fig. 1.

<figure>
<p align="center">
  <img src="figures/tactile-sensors.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> <b>Left Panel:</b> A gripper with a force/torque sensor in the wrist and sensors in the fingertips. <b>Middle Panel:</b> A sensor that uses a camera to look at the back of a soft gel. <b>Right Panel:</b> A sensor that uses a depth camera to look at the inside of a membrane filled with air.
</figcaption>
</figure>

| | Localized (force/torque) | Distributed (gels and membranes) |
|---|---|---|
| We measure | 6 numbers, the total force and torque | An image of the contact patch |
| Speed | Very fast | As fast as the camera |
| Shape of the contact | Not directly | Yes |
| Accuracy of the force | High | Has to be inferred from how the gel deforms |
| Typical problem | Adds up everything that it is attached to | Soft materials wear out and need to be replaced |

### Watching a Gel

How can a camera measure touch? It looks at the _back_ of a soft gel. The front is covered with a thin layer of paint, so the camera can't see the object. It only sees how the object deforms the gel. This is the idea behind GelSight ([Yuan et al., 2017](../references.md#yuan2017)), DIGIT ([Lambeta et al., 2020](../references.md#lambeta2020)), and GelSlim ([Sipos et al., 2024](../references.md#sipos2024)). The latter comes from our lab, and everything that you need to build one yourself is open-source. We get two signals:

- **Depth.** How far is the object pressed into each point of the gel? If we shine light of a different color from each side, then the color of a point tells us which way the surface is tilted there. We add up these small slopes to find the shape of the imprint. Alternatively, we can train a network to do this. The result is so detailed that you can make out the writing on a coin.
- **Shear.** How much is the gel stretched to the side? We print markers on the gel and track how they move. If the object is pulled down by gravity, then the markers in the contact patch move down with it. When some of the markers stop following the object, then the edge of the patch has begun to slip. This is a very useful warning because the rest of the patch is still holding on.

If you replace the gel with a membrane filled with air, and the camera with a depth camera, then you get a soft bubble ([Kuppuswamy et al., 2020](../references.md#kuppuswamy2020)). The bubble gives way much more easily, so it wraps around the object and makes for a large contact patch. A gel is better at the fine details, a bubble is better at being gentle and at seeing a larger part of the object.

### Did We Touch Something?

This looks like the easiest question that we could ask. If the force isn't zero then we're in contact, right? Fig. 2 shows what a force sensor in the wrist might measure as the hand moves down towards a table.

<figure>
<p align="center">
  <img src="figures/contact-detection.png" style="width: 45vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> A simulated force measurement at the wrist. The hand has a mass of 1 kg, moves at 5 cm/s, and touches a table with a stiffness of 2000 N/m. The weight of the hand has already been subtracted.
</figcaption>
</figure>

The measurement is never exactly zero because of noise, so we need a threshold. If we set it to 1 N, then we get a false alarm at 0.2 s. The hand was only speeding up! The sensor sits above the hand, so it also measures the force that it takes to accelerate it. If we set the threshold to 3 N, then the false alarm goes away but we find out about the table 30 ms after we've touched it. By this time, the hand has moved another 1.5 mm. For some objects this is fine, and for an egg it isn't.

We can do better by using our model. We know the mass of the hand and how it is accelerating, so we can subtract $m \mathbf{a}$ from the measurement. What is left is the contact force (and the noise), and a threshold of 1 N is safe again. We could also look at a second signal, such as the tactile sensors in the fingertips, which don't care about the weight of the hand. **A yes or no answer about contact is itself an estimate, and it can be wrong.** Keep this in mind for the next section, where
we'll rely on it quite heavily.

## Weighing and Squeezing

Let's use these sensors to find the mass and the friction coefficient of an object that we've never seen. All we need is to pick it up.

**Mass:** Lift the object and hold still. The sensor in the wrist measures the weight of the hand and the object, and we know the weight of the hand. The difference is $m g$.

**Friction:** Now slowly loosen the grip. The two fingers are holding the object by friction, and each of them pushes with $f_n$. As we learned in [Grasp Analysis](../mechanics/grasp-analysis.md), the object stays put as long as:

$$
m g \leq 2 \mu f_n
$$

At the moment that the tactile sensors feel the first slip, the two sides are equal and we can solve for $\mu$. For example, if the object weighs 3 N and begins to slip when each finger pushes with 5 N, then $\mu = 3 / (2 \cdot 5) = 0.3$. We then squeeze a little harder again, with some margin, so that we don't drop it.

People do something very similar all the time. We hold objects with just a little more force than is needed, and as soon as we feel a small slip we tighten our grip without having to think about it. A robot that knows $m$ and $\mu$ doesn't have to choose between crushing a paper cup and dropping it.

If we'd rather not pick up the object, then we can also find $m$ and $\mu$ by pushing it. We'll do this in the next section, when we discuss [estimating physical parameters](state-estimation.md#estimating-physical-parameters).

## Filling in What the Camera Can't See

In Fig. 3, a camera sees the right side of an object and a small part of its top. Everything else is hidden, so we don't know how long the object is. The robot moves its finger in from the other side.

<figure>
<p align="center">
  <img src="figures/touch-completion.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> <b>Left Panel:</b> The camera sees the dark surfaces, and the object could end at any one of the blue lines. <b>Middle Panel:</b> The finger has moved through the shaded area without touching anything, so the longest one is ruled out. <b>Right Panel:</b> The finger touches the object.
</figcaption>
</figure>

As long as the finger doesn't feel anything, it is telling us where the object is _not_. This is the same free-space argument that we made for the [rays of a camera](pose-estimation.md#using-what-we-know-about-the-world), and now the finger carves out the space instead of light. Once it makes contact, we know one point on the hidden surface, to within a fraction of a millimeter.

- If we have a model of the object, then we can add the contact points to the ones from the camera and [fit the model](pose-estimation.md#fitting-a-model-to-points) to all of them. Even a handful of points on the hidden side makes a big difference, because the ones from the camera say nothing about this direction.
- If we don't have a model, then we need to guess the hidden part of the shape. A network that has seen many objects can make a good guess from what is visible, and then we look for a shape that the network finds plausible, that passes through the contact points, and that stays out of the empty space. [Saund and Berenson (2021)](../references.md#saund2021) show how to do this.

Notice how different the two sensors are. The camera gives us thousands of points from a single image, and all of them are on the side that it can see. A finger gives us one small patch at a time, and we get to choose where. So, we should let the camera take care of most of the shape and use touch where it is worth the effort.

## Manipulation with Tactile Feedback

Now let's use touch to control what is happening. Suppose that the robot is holding a marker and we'd like to draw a line on a table. The fingers block the view of the camera, the marker can rotate between the fingers when its tip pushes on the table, and pushing too hard or too softly ruins the line. We don't have a sensor at the tip of the marker. All we have is what the fingers feel.

### Where is the Object in My Hand?

The first step is to find the pose of the object in the hand. With soft bubbles, it goes like this:

1. Measure the shape of both of the membranes with the depth cameras inside, and turn it into points.
2. Compare it to the shape of the membranes when nothing is touching them. The points that have moved belong to the _imprint_, which is the part of the object that we're touching.
3. Fit a model of the object to the imprint, for example with ICP.
4. Include what else we know. The object can't go through the table, and the total force that we measure at the wrist has to be explained by the contacts.

Every one of these steps should look familiar from [Pose Estimation](pose-estimation.md). The main difference is that the imprint only covers a small part of the object, so the last step is important. A long and straight imprint tells us the angle of the marker but not where it is along its length.

### What Will Happen Next?

The second step is to choose what to do, and for this we need to predict. When the hand moves, the membranes stretch and the marker rotates in the grasp. It isn't easy to write down a model for this, so in [Oller et al. (2022)](../references.md#oller2022) we learn it from data. Given the current shape of the membranes and a motion of the hand, the network predicts the new shape of the membranes. From this shape we find the new pose of the marker, using the steps above. This gives us everything that we need for
[model-predictive control](../planning-controls/push-planning.md#model-predictive-control): try many motions in our heads, choose the one that brings the marker closest to where we'd like it to be, execute it, measure, and repeat.

There is a trap here. If we slide a finger along a straight edge, then the imprint looks the same everywhere even though the finger is moving. **Different states can feel the same.** This is called _aliasing_ and it is confusing for a controller that tries to match a desired imprint, since it may think that it has already arrived. The imprint alone is not enough, so we need a description of the state that can tell these situations apart, for example by including where the hand is. [Oller et al. (2023)](../references.md#oller2023) learn such a description from data.

### The Contact That Matters is Often Not the One We Feel

There are two contacts in our example: one between the fingers and the marker, and one between the marker and the table. We only feel the first one, but the second one is the reason that we're holding the marker in the first place! It is called an _extrinsic_ contact. The same thing happens when we use a screwdriver, insert a key, or flip a pancake.

The good news is that forces have to balance. Whatever the table does to the marker shows up in our fingers, so we can work backwards. If the marker pivots about its tip, then the one point that doesn't move is where it is touching the table. [Ma et al. (2021)](../references.md#ma2021) use the small motions of the object in the fingers to find where it touches its environment. Once we know the extrinsic contact, we can control it. In [Oller et al. (2024)](../references.md#oller2024), we choose
whether it should stick or slide, using the same [contact modes](../mechanics/dynamic-interactions.md#contact-modes-for-the-point-mass) that we've studied before. Another nice example is packing boxes tightly into a container ([Dong and Rodriguez, 2019](../references.md#dong2019)), where what the fingers feel during a failed attempt tells the robot which way to correct.

## Seeing and Feeling Together

| | Vision | Touch |
|---|---|---|
| Range | The entire scene | Only where we make contact |
| Before contact | Works well | Tells us only where things are not |
| During contact | Often blocked by the hand | At its best |
| Gives us | Shape, pose, what the object is | Force, slip, friction, fine details |
| Does measuring change the scene? | No | Yes, we may push the object away |

The last row is easy to forget. Touching is an action. When we reach into a dark cabinet to find a mug, every contact moves things around a little, and it isn't always clear which of the objects we've just touched ([Zhong et al., 2022](../references.md#zhong2022)).

Vision and touch are at their best at different moments, so we should use both. A common approach is to use vision for reaching and to switch to touch once the hand arrives. A better one is to combine them into a single estimate, where each measurement counts as much as we trust it. To do this properly, we need to talk about uncertainty, and this is what we'll do [next](state-estimation.md). Alternatively, we can hand both signals to a policy and let it figure out how to use them, as we'll see
when we discuss [HydroShear](../learning/reinforcement-learning.md#hydroshear).
