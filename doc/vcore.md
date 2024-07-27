# VCore Design Document
This document will provide details of important modules.
## Transform
A trait for every class which derives from it can translate, rotate, scale and any homogeneous transform.objects can have multiple children and optinal one parent. Each object will attach a frame for hierarchy.
## Primitive
Inherit from Transform, it represents a singleton shape, it can be vertex, edge, face, surface mesh, curve, tetrahedron and etc.
## Object
Inherit from Primitive, Object is used for grouping mutiple shapes, in default, primitives in object are children of object, but something like Link, Joint are not that case.
## Robot
Inherit from Object, it is a group of base link and base joint.
## Scene
