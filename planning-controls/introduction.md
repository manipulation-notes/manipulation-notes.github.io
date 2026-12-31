---
layout: default
title: Introduction to Planning and Controls
math: true
---

# Introduction to Planning and Controls

Okay, now that we have models, what do we do with them?

The mechanics part of these notes answers questions of the form: "if I do this, what happens?". Given a grasp, will it hold? Given a push, how does the box move? Given a throw, where does the block land? A robot has to answer the reverse question: **"I want this to happen, what should I do?"** This is quite a bit harder. There may be many
actions that lead to the outcome we'd like, or none at all, and the world rarely does exactly what our model says it will. In this part of the notes, we'll use our models to choose actions.

It is common to split this into two pieces:

- **Planning** decides what should happen, ahead of time. It looks far into the future and returns a sequence of motions, contacts, and forces. For example: "push the box forward by 20 cm, then turn it to the left".
- **Control** makes it happen, right now. It runs hundreds of times per second and corrects for everything that the plan did not know about. For example: "the box is 1 mm to the right of where it should be, so push a bit more to the left".

The line between the two is not always sharp. If we can plan fast enough, then we can throw away the old plan and make a new one at every step, and planning becomes control. We'll see how this works when we discuss [model-predictive control](push-planning.md#model-predictive-control).

## Robot Control is Not Object Control

There is an important distinction that we'll come back to over and over again. Suppose that your robot can track any trajectory that you give it with perfect accuracy. Have you solved manipulation?

Not even close! In manipulation we don't care that much about the robot. We care about the object, and the object doesn't have any motors. The only way to move it is through contact, and contact comes with rules: we can only push and not pull, friction has a limit, and touching the object in the wrong place moves it in the wrong direction. Moving the arm to a mug is a robot control problem and by now we know how to
do this very well. Moving the _mug_ is an object control problem. **Robot control is not object control.** The former is a tool that we need for the latter.

## Roadmap

Here is how the next sections build on each other. We start with a robot that moves through free space, and add contact one piece at a time:

| Section | The question | What it gives us |
|---|---|---|
| [Dynamical Movement Primitives](dmps.md) | How do I move the robot from A to B, and in style? | Robot motion |
| [Planning Pushes](push-planning.md) | How do I move an object that I can only push? | Object motion, one contact at a time |
| [Planning Through Contact](contact-planning.md) | Which forces keep this object balanced, or make it pivot? | Object motion and contact forces, together |
| [Impedance Control](impedance.md) | How do I touch something without breaking it, or myself? | Safety and compliance when forces are not known ahead of time |
| [Force Control and Manipulation Sequences](force-control.md) | How do I do a task that has several steps, each with its own contacts? | A recipe for tasks such as turning a crank and inserting a peg |

Take a moment to think about where a task that you care about would fit. Wiping a table needs impedance control. Moving a couch across the room is planning pushes. Plugging in a USB cable needs almost all of them, and usually three attempts.

Everything in this part assumes that we have a model, and that we know where the objects are. The second assumption is what we'll work on in [Perception](../perception/pose-estimation.md). When we give up on the first one, we end up in [Learning](../learning/imitation-learning.md).
