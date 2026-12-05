# UI design

## The model

UI is a pure function of the world, the Elm architecture over the
schedule:

| Elm             | Vernon                                              |
|-----------------|-----------------------------------------------------|
| model           | world records                                       |
| `view(model)`   | a view: a present system building elements          |
| message         | a world event value an element carries              |
| `update`        | the systems reading those events                    |

```python
class Toolbar(View):
    reads = (GizmoMode,)

    def view(self, access, ui):
        with ui.window("ToolBar"):
            for shape in BASIC_SHAPES:
                ui.button(shape.name, shape.name, CreateShape(shape))

class ShapeCreator(System):
    structural = True
    reads = (CreateShape,)

    def run(self, world, clock):
        for created in self.events(CreateShape):
            spawn_shape(world, created.shape)
```

- A view is a present system: it reads its declared components and
  writes and publishes nothing while it runs. An element carries the
  message it means, a value, not a callback; the GUI publishes the
  messages of the elements the user acted on into the view's world after
  the schedule's run, and their readers see them in the next. So the GUI
  has no event utility of its own and no code runs inside another's run.
- Input is hit-tested against the layout the user saw, the previous
  frame's, so a click acts on what was under the pointer.
- A viewport element routes the pointer, wheel and keys it takes to its
  view's world as a `ViewportInput` per frame, while it is hovered or
  focused and when its size changes; the systems moving cameras read it.
  A click on another element never reaches it.
- State another system needs (the selection, the gizmo mode) is a
  component. State only an element needs (open, scroll, text being
  typed, hover) stays in the GUI, by the element's key.
- Elements are keyed: a key names an element within its parent, so it
  keeps its state across frames while its label changes. Windows are
  keyed by title, as dock layouts persist them.

## Builder, not a returned tree

A view calls `ui.window(title)`, `ui.tree(key, label)`, `ui.button(key,
label, message)` and closes containers by scope (`with` in Python, a
scope guard in C++). Inside a hidden container (a collapsed tree, a
docked-away window) calls do nothing, so a view never branches on
visibility to stay correct. The Host ABI passes no containers and no
allocation, so a view cannot return a tree; it can call builder externs
with handles, scalars and string spans. A Host view is then a `@vd.host`
function with a `read` effect, interpreted in development and compiled
ahead of time, the builder calls the same in both.

Views run on the GUI's thread, one at a time: the builder writes one
ImGui frame. The frame opens before the schedule runs and renders after
it, so every view of the run draws into it.

## Elements over ImGui

- The viewport element is no ImGui item: hover is its window's and its
  rectangle's, and the host keeps a press's hold by key. ImGuizmo
  activates only while no item is hovered or active, so an item under
  the editor's gizmo would make its handles dead. A view drawing such an
  element over a viewport passes `pointer_taken` while the element
  holds the pointer, so the viewport's readers do not act on the same
  drag.
- An element drawn with ImGui directly (the gizmo) returns what the user
  did, and its view queues the message with `post`; it writes nothing.
- A composite element keeps its own state in the host by key, as the
  file browser keeps its directory, so its view stays a function of the
  world.
- The editor's selection is the `Selected` components, ordered by
  `Selected::order`, so its view, its systems and the outline read one
  thing.
- Python: a message is a Python event, named by its class's
  `__qualname__` as `System.publish` names it. `ViewportInput` is the
  engine's event, kept as its C++ value under its C++ type name, so a
  Python system reads it through its own cursor class.

## Styling and layout

A CSS subset in text files: selectors on element type, class and state;
the box model, flex layout (Yoga), colors, fonts and transitions. Full
CSS is not the goal; what a game and its tools style is.

## Rejected

- HTML, CSS and a script engine (Gameface, Ultralight, RmlUi with Lua):
  the script is a second language, without the Host DSL's types, effects
  and ahead-of-time compilation, and the DOM's mutable tree with bubbling
  callbacks is the callback model the schedule removes.
- Immediate mode as the final model (ImGui, egui): no styling or layout,
  ad hoc state, nothing to diff, inspect or test; it stays the debug
  overlay.
- UI elements as entities of game worlds (Bevy UI): snapshots, saves and
  isolated systems' rollback would carry UI scaffolding, and gameplay
  systems would pay for its churn. The element tree is the GUI's, a view
  of the world like `RenderProxies`.
- Callbacks and observers (`EventBundle`): they hide dependence from the
  schedule and escape rollback; deleted.

## Fit

- Headless tests click an element by key, step the app and assert on the
  world; the builder needs an ImGui context, not a window.
- The inspection protocol lists the element tree and acts by key, so an
  agent drives the editor as a person does.
- Views and style sheets are text, merged like code.
- Hot reload replaces a view; the world and the GUI's per-key state stay.
- A template format for a visual designer can come later, compiling to
  builder calls.

## Migration

1. Builder, messages, keys and viewport input, drawn through ImGui
   widgets; `EventBundle` and the retained element tree are deleted, and
   the editor and the Python apps are views.
2. The CSS subset and flex layout.
3. The UI's own 2D FrameGraph pass with MSDF text; ImGui stays the
   debug overlay.
4. The builder in the Engine C API schema; views become `@vd.host`.
