# Animation design

## Skeletons on entities

A `Skeleton` is a `KinematicGraph` over joint entities: each joint names an
entity whose `ParentFromLocal` is its pose, and `build` takes the joints of an
`ImportedSkeleton` once they are spawned (scene/design.md, "Scene import").
Joint ids run from 1 to `jointCount()`; id 0 is the graph's world bone.

- **A joint's parent space must be its parent joint.** `build` rejects a
  joint placed anywhere else, and a root in an unplaced space, so the graph's
  chain is the world's chain and a solve moves exactly what the world draws.
- **Only the rigid part is a pose.** The graph is rigid, so a joint's rest and
  configuration are the nearest rigid transform of its parent-from-local; a
  root's is taken in world space (its parent's world transform composed with
  its own), since the graph's world bone is the world.
- **A solve keeps what is not a pose.** Write-back composes the solved pose
  with `inverse(rigid(current)) ∘ current`, the part the graph cannot see,
  such as a joint's own scale or, for a root, the scale of the spaces above
  it (a glTF armature at 0.01); a root's result is then taken back into its
  parent's space. Writing the pose alone would scale a centimetre rig to
  metres on the first solve.

## Clips

`bindClips` binds each channel to a joint of each skeleton through
`JointNameResolver`: an explicit remap, the exact name, the name with a
caller-added prefix stripped (such as `mixamorig:`), then each joint's
stripped name. A name no joint has resolves to -1, and the key frame then
drives no joint of that skeleton.

- **Sampling is glTF's** (`sample`): Step holds the earlier key, Linear
  slerps rotations, CubicSpline is the Hermite spline with tangents scaled by
  the key span, and a time outside the keys holds the end key. Rotations come
  out normalized. The importer splits a cubic spline's (in-tangent, value,
  out-tangent) triples and rejects outputs that do not hold one element per
  key or times that do not strictly increase, so `sample` reads no index it
  was not given.
- **A clip writes only what it animates.** `SkinAnimationSystem` reads the
  joint's transform as translation, rotation and scale (`nearestVectorScale`)
  and replaces the animated channels, so a rotation-only clip keeps the
  joint's authored scale and offset.
- **Clock:** `update` reads the owning `SystemGraph`'s frame time, which is
  zero outside a graph, so a caller with its own clock (the Python
  `PyAnimatedModel`, whose systems run outside the engine's graph) calls
  `evaluateSkin(t)` directly. A clip's length (`duration`) is its latest key,
  where looping wraps.
- **Root motion** (`removeRootMotion`) removes the drift between a
  translation channel's first and last keys, spread evenly over its time, and
  returns it per second, so a walk loops in place while the character moves
  at that speed. Clips authored in place (Quaternius' library) have none; the
  planet walker demo moves at the speed their planted feet sweep back at,
  measured offline.
