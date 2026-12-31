---
layout: default
title: Introduction to Robotic Manipulation
math: true
---
# Introduction to Robotic Manipulation

### Mechanics, Planning, Perception, and Learning

#### [Nima Fazeli](https://www.mmintlab.com/people/nima-fazeli/)

<div style="text-align: right"> &copy; Nima Fazeli, 2024-2026 </div>
<div style="text-align: right"> Last updated: 31-12-2026 </div>
<div style="text-align: right"> <a href="manipulation-notes.pdf">Download as a PDF</a>, <a href="cite.html">How to cite</a>, <a href="mailto:nfz@umich.edu">How to give feedback</a> </div>

<br/><br/>

**Note**: These are working notes used for [a course being taught at the University of Michigan](https://intro2manipulation.robotics.umich.edu/). They are a work in progress and will continue to be updated.

**License**: You are free to share, adapt, and teach from these notes, as long as you give credit ([Creative Commons Attribution 4.0](https://creativecommons.org/licenses/by/4.0/)). Photos and figures from other works are not included.

### Table of Contents

1. Mechanics of Rigid-Body Frictional Interaction
    1. [Preliminaries](mechanics/preliminaries.md)
        - Rigid-body Assumption
        - Non-penetration Assumption
        - States and Configuration Space
        - Contact Frames and Contact Planes
        - Force Transmissions and the Contact Jacobian
        - Contact Force Constraints (high-level)
        - Robot/Finger Jacobians
    2. [A Primer on Optimization](mechanics/optimization.md)
        - Linear Programs
        - Quadratic Programs
        - Convexity
    3. [Grasp Analysis](mechanics/grasp-analysis.md)
        - Grasp Matrix
        - Form Closure
        - Force Closure
        - Antipodal Grasps
        - Beyond Static Grasps
    4. [Planar Pushing](mechanics/pushing.md)
        - Frictional Patch Contact
        - Limit Surfaces
        - Ellipsoidal Limit Surfaces
        - Single Finger Planar Pushing
        - Stable Planar Pushing
    5. [Dynamic Frictional Interactions](mechanics/dynamic-interactions.md)
        - Point Mass Contact Mechanics
        - Contact Modes
        - Extended-Body Contact Mechanics
        - Linear Complementarity Formulation
        - Time-stepping Simulation
    6. [Smooth Contact Models](mechanics/smooth-contact.md)
        - Compliant Contact
        - Friction as a Convex Problem
        - Contact in MuJoCo and Isaac
        - Gradients Through Contact
    7. [Collision Detection and Simulators](mechanics/collision-detection.md)
        - The Minkowski Difference and GJK
        - Differentiable Collision Detection
        - Anatomy of a Simulator
2. Planning and Controls for Rigid-Body Interaction
    1. [Introduction](planning-controls/introduction.md)
    2. [Dynamical Movement Primitives](planning-controls/dmps.md)
        - Shaping the Motion of a Point Robot
        - Learning from a Demonstration
    3. [Planning Pushes and Model-Predictive Control](planning-controls/push-planning.md)
        - Underactuation
        - Planning a Sequence of Pushes
        - Model-Predictive Control
    4. [Planning Through Rigid-Body Contact](planning-controls/contact-planning.md)
        - Balancing
        - Pivoting
    5. [Impedance Control](planning-controls/impedance.md)
        - Impedance and Admittance
        - Choosing the Impedance
    6. [Force Control and Manipulation Sequences](planning-controls/force-control.md)
        - Hybrid Position/Force Control
        - Natural and Artificial Constraints
        - Peg Insertion
3. Perception for Manipulation
    1. [Pose Estimation](perception/pose-estimation.md)
        - Point Clouds
        - Iterative Closest Point
        - Physical Constraints
        - Grasping With and Without a Model
        - Learned Pose Estimation
    2. [Vision for Manipulation](perception/vision.md)
        - From Classification to Segmentation
        - Fine-Tuning
        - Building Systems Out of Parts
    3. [Tactile Sensing](perception/tactile.md)
        - Sensors
        - Mass, Friction, and Slip
        - Manipulation with Tactile Feedback
    4. [State Estimation Through Contact](perception/state-estimation.md)
        - Bayes, Kalman, and Particle Filters
        - The Contact Manifold
        - Smoothing
        - System Identification
4. Learning for Manipulation
    1. [Imitation Learning](learning/imitation-learning.md)
        - Behavior Cloning and DAgger
        - Affordances, Action Chunks, and Generative Policies
        - Vision-Language-Action Models
    2. [Reinforcement Learning](learning/reinforcement-learning.md)
        - Sim-to-Real and Domain Randomization
        - Privileged Teachers and Distillation
        - Dexterous Manipulation
5. [References](references.md)

### Preface

Robotic manipulation is the science and art of robotic systems interacting with their physical environments. In particular, manipulation is the controlled and purposeful physical interaction of the robot with its environment to produce desired effects and changes. A compact way of saying this is that manipulation is an agent's control of its environment through selective and purposeful contact, which is close to the definition by [Mason (2018)](references.md#mason2018). Manipulation is, in my very biased opinion, the most crucial function of robots. It encompasses a very wide array of tasks that enable robots to interact with and modify their surroundings. From delicate tasks such as picking up fragile objects to heavy-duty operations like assembling industrial components, robotic manipulation is the key that unlocks the potential for machines to perform tasks that were once limited to human dexterity and strength. Hopefully, robots of the future will surpass human capabilities and perform skills that lie well outside our reach.

I started my career in manipulation in 2014, a time before deep learning. The dominant paradigm in manipulation, and perhaps most other areas in robotics, was that of model-based perception and planning/controls. This often meant that we'd draw from contact mechanics to derive models that enabled robots to perform complex tasks such as pushing, pivoting, grasping, throwing, and many more. This approach has a long and rich history and shapes much of my thinking to this day. I find it deeply satisfying to try to understand how the physical world works and distill this understanding into models that enable robots to act gracefully and robustly. The *Mechanics* and *Planning* sections of these notes are reflections of this world view. These sections provide a foothold in the mountain of knowledge that has accumulated over the years.

The impact of learning and AI in robotics is undeniable. It is likely that deep learning and AI is here to stay and the field is better for it. I believe that a fundamental understanding of contact is a key part of designing learning algorithms that can lead to graceful and robust behavior. Much like the role of convolutions for images or attention in modeling sequences, it is likely that we will see significant progress through judicious choices of representation architectures as well as perception and control algorithms. The *Perception* and *Learning* sections are geared towards a more modern taste in manipulation research. Much of the beginning sections of *Perception* treat classically algorithmic methods that likely served as some of the inspiration in more recent advances in learning. It is impractical to cover the rapidly expanding literature in learning, just as much as it is impractical to cover the vast wealth of knowledge we have of contact mechanics. Instead, these notes will attempt to provide some foundations that can serve as a starting point in navigating the tumultuous and rapidly changing seas of learning.

As a final note, manipulation is at the confluence of many disciplines: mechanics, multimodal perception, planning, controls, learning, embodied AI, mechanical design, sensing and sensors, human-robot interactions, communication protocols, edge computing, ... . These notes are focused on a subset of these topics that specifically pertain to decision making and world models. There truly is something for everyone in manipulation research and I encourage you, the reader, to find what gives your inspiration wings and fly.

This course is greatly influenced by Prof. Matt Mason's [The Mechanics of Robotic Manipulation](https://direct.mit.edu/books/monograph/3869/Mechanics-of-Robotic-Manipulation) and Prof. Russ Tedrake's [Robotic Manipulation](https://manipulation.csail.mit.edu/index.html). Please contact Prof. Nima Fazeli at [nfz@umich.edu](mailto:nfz@umich.edu) for any feedback, suggestions, and corrections to these notes.
