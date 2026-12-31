---
layout: default
title: Vision for Manipulation
math: true
---

# Vision for Manipulation

In [Pose Estimation](pose-estimation.md), someone handed us the points that belong to the object and we took it from there. In this section, we'll be that someone. We'll use learning to find out what is in an image and which pixels belong to which object. We won't go deep into deep learning, since there are excellent courses on it. Instead, we'll focus on what we need from it for manipulation, how to put it to use, and what to do
when it fails.

## Why Go Deep?

Let's start with a story of how geometry gets fooled. We have two open boxes sitting next to each other, with a pair of flaps sticking up in the middle. We run our [model-free grasping](pose-estimation.md#grasping-without-a-model) algorithm on the points. It finds a thin plate with two nice parallel sides, and proposes the grasp in Fig. 1. By every rule that we gave it, this is a wonderful grasp!

<figure>
<p align="center">
  <img src="figures/two-boxes.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 1:</b> <b>Left Panel:</b> The grasp that looks best when all we have is points. <b>Middle Panel:</b> The same grasp once we know what the points are. <b>Right Panel:</b> The robot picks up both of the boxes.
</figcaption>
</figure>

What went wrong? The algorithm has no idea that there are two boxes. It doesn't even know what a box is. Nothing in the points says that the two flaps belong to different objects, and no amount of tuning is going to fix this. _You_ know because you've seen a lot of boxes in your life.

Here is an even simpler task: "grab me a book". Suppose that you're given a perfect point cloud of an office, with every surface measured to within a millimeter. Where is the book? To answer this you need to know what books look like, and that there are many kinds, and that they are often on shelves. This kind of knowledge is called a _prior_. It is very difficult to write down and relatively easy to learn from examples. **Geometry tells us
where things are. Learning tells us what they are.**

## Two Main Ideas

We had two ways of planning a grasp in the previous section, one with a model of the object and one without. Each of them has a counterpart in learning:

- **Object-centric:** Find the objects first, then decide what to do with them. This is like grasping with a model. We know what we are holding and where, and we pay for it by having to solve a harder perception problem.
- **Affordance-centric:** Find the places where an action is likely to work, without worrying about which object they belong to. This is like model-free grasping. It is easier and more general, and we don't find out what we've picked up until later.

This section is mostly about the first. We'll discuss [affordances](../learning/imitation-learning.md#affordances-and-keypoints) in the learning part of these notes, since there the output of the network is already an action.

## A Very Brief Introduction to Deep Learning

A neural network is a function $f_\theta$ with a lot of knobs, where $\theta$ are the positions of the knobs. For example, the input is an image and the output is a list of numbers:

$$
f_\theta(\text{image}) = \begin{bmatrix} P(\text{airplane} \, | \, \text{image}) \\ P(\text{bird} \, | \, \text{image}) \\ \vdots \end{bmatrix}
$$

one for each category that we care about. We collect many images, have people label them, and turn the knobs until the network gives a high probability to the correct label. This is called _image classification_.

The networks that made this work process the image in layers. The first layers look at small neighborhoods and respond to edges and corners. The next ones combine these into textures and parts, and so on until the last few layers, which respond to entire objects. Along the way, the image gets smaller and the description of each region gets richer. By the end, an image with hundreds of thousands of numbers has been squeezed into a few thousand that summarize its content. This part of the network is
called the _encoder_ or the _backbone_. We'll make use of the fact that it can be reused: **edges, textures, and parts are useful no matter what the final question is.**

The idea of a neural network is old, so what changed in the last decade or so? There are a few magic sauces: better architectures, such as residual networks ([He et al., 2015](../references.md#he2015)), a lot more computation, great software that makes it all easy to use, and very large labeled datasets such as ImageNet ([Deng et al., 2009](../references.md#deng2009)).

## From Classification to Segmentation

Classification started it all, and it is perhaps the least useful idea for manipulation. If you're told that an image contains a mug, then you still don't know where to put your fingers. Fig. 2 shows how we can ask for more:

<figure>
<p align="center">
  <img src="figures/vision-tasks.png" style="width: 100%; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 2:</b> Four questions that we can ask about an image, from the least to the most useful for manipulation.
</figcaption>
</figure>

- **Classification:** What is in this image?
- **Localization:** What is it, and where? The answer is a box around the object.
- **Object detection:** What are _all_ of the objects, and where is each of them? This is better, but notice that the boxes overlap. If we'd like to grasp the box on the left, then its rectangle also contains a part of the mug.
- **Instance segmentation:** Which pixels belong to which object? The word "instance" is important. There are two mugs in the image and we'd like to know which pixels belong to the first one and which to the second.

Instance segmentation is what we're looking for. If our two flaps from Fig. 1 had been given two different colors, then the gripper would have known better.

### Where to Look, and What to Look For

How do we get there from a classifier? There are two problems to solve. First, the number of objects changes from image to image, while a network has an output of a fixed size. Second, we don't know where in the image the objects are, or how large they appear. The solution was developed over four papers, and it is instructive to go through them because each one fixes the biggest problem of the one before:

1. **R-CNN** ([Girshick et al., 2013](../references.md#girshick2013)): Use a conventional algorithm to propose about 2000 rectangles that may contain an object. Cut out each of them, stretch it to a fixed size, and run it through the network. A classifier then decides what it is (or that it is nothing), and a small regression improves the rectangle. This works well, but we have to run the network 2000 times per image.
2. **Fast R-CNN** ([Girshick, 2015](../references.md#girshick2015)): Most of these rectangles overlap, so we're doing the same work over and over again. Instead, run the network once on the entire image, and cut the rectangles out of the resulting _features_. This is more than 200 times faster. Now the slowest part is proposing the rectangles.
3. **Faster R-CNN** ([Ren et al., 2015](../references.md#ren2015)): Let a small network propose the rectangles, using the same features. This network learns _where_ to look and the rest learns _what_ to look for.
4. **Mask R-CNN** ([He et al., 2017](../references.md#he2017)): Keep everything as is and add one more output that says, for each pixel in the rectangle, whether it belongs to the object. We now have instance segmentation!

These models are trained on datasets where people have outlined every object by hand. A popular one is COCO ([Lin et al., 2014](../references.md#lin2014)), with 2.5 million objects in 328,000 images.

More recently, Segment Anything ([Kirillov et al., 2023](../references.md#kirillov2023)) took a different approach. Rather than asking for objects of a certain category, you point at something, for example by clicking on it, and the model returns the pixels that go with it. It was trained on more than one billion masks and works remarkably well on things that it has never seen. There is a subtlety here for manipulation, though. If you click on the logo
of a mug, do you mean the logo, the mug, or the mug together with its lid? The model can't know, because **what counts as an object depends on what you're planning to do with it.**

## Putting it to Use

Say that we'd like our robot to clear a table with objects that are particular to our lab. Do we need to label a million images? Fortunately not. The trick is called _fine-tuning_. We take a model that was trained on a large dataset, freeze most of its layers, and only train the last few on our own images. Since the frozen layers already know about edges, textures, and parts, we can go from needing tens of thousands of examples to somewhere between tens and hundreds. Here is
the recipe:

1. Download a pre-trained model.
2. Take images with _your_ camera, in _your_ lighting, with _your_ objects, and label which pixels belong to which object.
3. Fine-tune the last layers on these images. Keep some of the images aside to check how well it is doing.
4. Give it a new scene and get back the pixels of each object.
5. Use the depth at these pixels to turn them into points in 3D, just as we did in [Pose Estimation](pose-estimation.md#from-images-to-points). These are the points on one object, and nothing else.

What happens next is up to us, as shown in Fig. 3. If we have a model of the object, then we can fit it to the points and use a grasp that was planned ahead of time. If we don't, then we can run our antipodal heuristic on them, now without the risk of grabbing two objects at once. Or, we can train another network to propose grasps.

<figure>
<p align="center">
  <img src="figures/segment-to-grasp.png" style="width: 60vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 3:</b> From an image to a grasp.
</figcaption>
</figure>

Can we skip the labels altogether? [Danielczuk et al. (2018)](../references.md#danielczuk2018) drop CAD models into a pile in simulation and render depth images. Since we know where every object is in a simulator, the labels are free. Their network works on real depth images of cluttered bins, and it separates objects that it has never seen without having to name them. Depth images make this easier than color images, since we don't have to simulate textures and lighting.

### What to Expect

This pipeline is surprisingly effective. It is fast, it deals with objects that partially hide each other, and it can handle scenes with many objects. Before you fall in love with it, here is what else you should expect:

- **It fails quietly.** If the scene doesn't look like the training data, the network still returns an answer and it may be very confident about it. How do you know that you're outside of what it was trained on? This is an open question.
- **It is hard to debug.** More on this below.
- **It is hard to certify.** If someone asks you to guarantee that the robot will never mistake a hand for a mug, then you don't have much to offer other than the results of your tests.
- **It needs data.** Even with fine-tuning, someone has to collect it, label it, and do so again when the camera moves.

## Building Systems Out of Parts

Take a step back and look at what we've built. Images go into a perception module, its output goes into a module that chooses what to do, the robot does it, the world changes, and we take another image. Each of the modules can be learned, or not. This is called a _compositional_ or _modular_ design, and it has a big advantage: when the robot fails to pick up the mug, we can check what each of the modules did. Was the mask wrong? Was the mask right but the pose wrong? Was the pose right but the
grasp slipped?

Suppose that we find out that the mask was wrong. If the module had been written by hand, then we'd look for the bug, fix it, and try again a few minutes later. With a network, **we know _what_ went wrong but we don't know _why_.** There is no line of code to look at. We can collect more images that look like the one that failed, train again for a few hours, and hope that this fixes the problem without breaking something else. The time between having an idea for a fix and finding out if it works is long, so it pays off to be careful:

- Look at your data. A surprising number of problems come from wrong labels.
- Keep a set of difficult scenes that you test every new model on.
- Look at the output of every module on the robot, and not only at the final success rate.
- Ask yourself if the problem has to be solved by the network. Moving the camera or adding a light is sometimes the best fix.

The alternative to a modular design is to train a single network that goes straight from images to actions, which removes the need to decide what the modules should tell each other. In "learning to poke by poking", for example, [Agrawal et al. (2016)](../references.md#agrawal2016) let a robot poke objects more than 100,000 times and learn to predict what its pokes do, directly from images. We give up on being able to look inside, and we'll need
more data. This is where we are headed in [Imitation Learning](../learning/imitation-learning.md).

## When in Doubt, Push It

We'll finish with something that a robot can do and a computer vision dataset can't. Look at the left panel of Fig. 4. Is this one object or two? From the points alone there is no way to know. We could look for a better network. Or, we could reach out and give it a push!

<figure>
<p align="center">
  <img src="figures/push-to-separate.png" style="width: 55vw; min-width: 130px;"/>
</p>
<figcaption>
  <b>Fig. 4:</b> Seen from above, two objects that touch each other look like one. Once we push on one side, the points split into two groups that move differently.
</figcaption>
</figure>

Points that belong to the same rigid object move together, meaning that a single rotation and translation explains how all of them have moved. If we need two different motions to explain what we see, then there are two objects. SE3-Nets ([Byravan and Fox, 2016](../references.md#byravan2016)) learn to do this from data: given a depth image and an action, they divide the scene into parts and predict how each part is going to move.

This is an example of _interactive perception_: acting in order to see better. [Bohg et al. (2017)](../references.md#bohg2017) provide a nice overview. It turns the usual order of things around. **We don't only look so that we can act, we also act so that we can look.** To take this idea further, our robot needs to be able to feel what it is touching, and this is what we'll study in the [next section](tactile.md).
