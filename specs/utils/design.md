# Typed transform algebra

## Transform categories and promotion

Each category keeps its mathematical definition, so every transform has an inverse. `RigidTransform` is `SE(N)`
and `SimilarityTransform` the orientation-preserving similarities with a positive scale; physics and robots rely on
both never mirroring. `AffineTransform` is `Aff(N)`, any invertible linear part, so it includes mirrors (a
negative determinant), which editors and glTF assets author. `VectorScaleTransform` stores `R * diag(s)` with
non-zero, possibly negative scales, a subset of `Aff(N)` that is not a group. Both reject a singular map, judged
by `Eigen::FullPivLU`'s rank threshold, so a vector-scale transform is accepted exactly when its affine form is. A
zero scale is no affine map: an editor or importer reports it, and hiding an object is visibility, not a scale.

A vector-scale transform's signs are canonical, so equal maps store equal values and a saved scene does not depend
on how a mirror was authored: only the first scale may be negative. `from` moves other signs into the rotation in
pairs with the first column, which keeps it proper.

Composition returns the narrowest category guaranteed by operand types. In particular, rigid or similarity on
the left preserves a right-hand vector-scale transform; vector-scale on the left conservatively promotes any
nontrivial composition to affine. Promotion depends on multiplication order because diagonal scale does not
commute with rotation.

Mirrors therefore never reach the rigid or similarity kinds, even through composition: a chain containing one
lands in the vector-scale or affine kind.

`Rotation::from` accepts only a matrix orthonormal to `100 * N * eps` of its scalar, so an `f32` frame widened to
`f64` fails it. Such frames go through `Rotation::nearest`, the orthogonal polar factor `U * V^T` of the SVD, which
also drops a uniform or axis scale. It rejects a mirroring or singular matrix instead of projecting it onto the
nearest proper rotation, because that rotation would silently flip an axis.

Where a transform must be edited as translation, rotation and scale (skeleton joints, animation channels),
`nearestVectorScale` reads those from any kind: the polar rotation of the linear map, with a mirror first moved to
axis 0 (the vector-scale kind's canonical sign), and the scales the map has along the rotated axes. Writing the edited
channels back drops any shear, which is why file importers keep matrix nodes affine rather than decomposing them.

`Rotation::fromRollPitchYaw` is URDF's `rpy`: `Rz(yaw) Ry(pitch) Rx(roll)` about fixed axes, which the editor's
roll-pitch-yaw fields also use. It is built in the target scalar, so a URDF origin read as `f32` angles is not first
rounded to an `f32` matrix and then projected; non-finite angles fail `from`. A camera's projection is render's
(`render::perspective` in `render/frame/frame_view.h`), since the clip-depth convention belongs to the frame graph.

## Spaces live in the world

`TransformVariant` is the closed set of categories, allowing runtime category changes while retaining strongly
typed algebra for each concrete composition. The hierarchy of spaces is the scene's `ParentFromLocal` relation
in the world (scene/design.md, "Transform hierarchy"); utils holds only the algebra, so there is no
second tree to keep in step with the world. The `utils::Transform` and `Frame` trees this replaced are deleted.

## Binary deserialization of untrusted bytes

`BinaryDeserializer` reads cooked artifacts, which are files a user can cut or corrupt, so it never reads past its
buffer: the first failure sticks, later reads zero-fill, and the caller checks `failed()` once at the end instead of
after every field. A length is bounded by the bytes left (every element takes at least one byte) before anything is
allocated, so a corrupt count fails instead of reserving gigabytes. Fixed-shape matrices reject another shape, and a
map fails when its keys and values differ in number. Structural invariants of what was read (column lengths per
domain) stay with the type's own `validate()`, not the reader.

# Frame profile

`utils/profile.h` times named CPU zones (`profile::Zone`) per thread while recording is on, and costs one check when
it is off, so the zones stay in the engine rather than being added for one investigation. The recording state is an
inline `thread_local` in the header, because the world library links no utils sources and the schedule times every
system and every derivation refresh through it. Zones nest: a derivation refreshes inside whichever system first reads
its outputs, and is listed there. Device time comes from the render graph's existing pass timestamps, recorded when a
frame retires, a few frames after its CPU zones; a summary therefore sums the device time of every graph retiring
within a CPU frame (the scene's and the UI's) and states each pass per CPU frame rather than per device frame, which
keeps both tables over the same frames. A summary row is a zone's path from the outermost zone; a zone opening
several times in a frame (a `Fixed` system's steps) sums, and a frame without it counts as 0, so a mean is a per-frame
budget. Rows are ordered as a tree, so a zone first seen in a later frame still follows its parent.
`Application::profile(warmup, frames)` produces it, and the Editor and planet_walker expose it as `--profile`. Rejected:
Tracy, a dependency whose timeline needs its own viewer, where the question is a per-frame budget table.
