# GUI design rules

One set of rules for every screen of `malloy_viewer` (issue #81). `docs/11` says
what the interface does; this file says how it looks, where things go and how
they are worded. A screen added later follows both. The sizes are in
`gui_widgets` and `layout`, and the colors in `palette.hpp`.

The screens were approved by the owner on 2027-01-01 and are built one piece at a
time. What is not built is left out of the app, and section 8 says what is to come.

The reader to keep in mind is someone who opens the app, picks a scene and wants to
see correct science. Someone who writes scripts uses the same screens.

## 1. Where things go

- **The world fills the window** and the rest lies over it. Tabs are ways of working on the
  same scene at the same moment: **World**, **Build**, **Nodes**, **Lab** and **Script**.
  Changing tab never stops, starts or changes the run.
- **Top:** the menu and the scene's name at the left, the tabs in the middle, Undo and Redo
  at the right.
- **The bar at the bottom,** from the left: Start, Play or Pause, One step, the time,
  Slower, the speed, Faster, the tools and Add, and at its right end Things in this scene, What is shown,
  Camera, Help. Its upper edge is the **timeline**.
- **Drawers** at the sides: Scenes at the left, and at the right the things in the scene
  or the one that is selected. The world moves over for an open drawer, so what it is
  fitted to stays in sight.
- **Cards** over the world for what is set now and then: What is shown, Camera, Scene
  settings, Kept copies. One at a time, near what opens it.
- **The shelf** of things to add lies over the lower edge of the world, and the scene is shown
  in the part above it.
- **Build** keeps open what the world opens over itself: the tools at the left, the list of
  things over the numbers of one of them at the right, and a tall timeline. In a narrow window
  the list and the numbers open as they do over the world.
- **The lab** has the world at the left and the graph and the numbers at the right, or
  under it in a narrow window.
- **Script** has the world at the left as the lab has, and beside it the numbers of the script,
  its text, and under that what it came to and the button that adds what it makes.
- **Nodes** has the world above and the map of nodes under it, over the whole width. The edge
  between them can be moved. What opens beside the world opens beside both.
- The world gives way last: 240 logical pixels of its width stay beside a drawer, and a
  drawer that would leave less covers it.
- At most one primary (blue) button at a time in a drawer, a card or a dialog, and Add in the
  bar.
- A button that changes meaning stays in its place and keeps its width.
- A switch, a tab or a button exists only where it does something.

## 2. Spacing and sizes, in logical pixels

| What | Size |
|---|---|
| Space inside a group / between groups | 4 / 16 |
| Space between controls | 8 across, 6 down |
| Edge of a drawer or card to its contents | 14 |
| Groups at the top | 36 high, 8 from the edge |
| Strip at the top in Build, in the lab and over a script | 52 high |
| Bar / line of the timeline over it | 52 / 6 high; the line takes presses over 14 |
| Tall timeline in Build | 64 high; all of its line, from top to bottom, takes presses |
| Tools in Build | 48 x 218, 8 from the edges |
| Icon button in the bar, and a tool | 40 x 40 |
| Icon button everywhere else | 36 x 36 |
| Button, field | 32 high |
| Row of a list / with a second line | 26 / 50 high |
| Smallest target | 24 x 24 |
| Drawer | 300 wide |
| Card | 296 wide, Scene settings 330 |
| Nodes | The world has 46 per cent of the height to begin with, and they have the rest; each keeps 150. The edge between them takes presses over 10 |
| A node | 212 wide, title 29 high, 4 between its rows; the end of a wire is 10 across and takes presses over 24. These are at full size: the map can be drawn from a quarter of it to one and a half times, so that all of it can be seen |
| The card of a node | 560 wide, at the right over the map, and as high as the window at most |
| Shelf | 178 high, 8 from the edges; a tile 104 wide with a picture of 76 x 76 |
| One of its groups | 30 high, with round ends |
| Corners | 6 on controls, 8 on cards |

No other spacing between controls or groups. Inside a control or a row of numbers 2 to 6
pixels may line things up. A new size is added here first.

## 3. Text

Inter (ADR 0023): **Regular** to read, **Medium** for buttons, tabs and names over the world,
**SemiBold** for other names, titles and what is selected.

| Size | For |
|---|---|
| 20 | The title of a drawer or a dialog |
| 16 | The name of the scene, the time, the title of a group or a card |
| 15 | What a person types or presses, and values |
| 14 | Labels, notes, list rows, names over the world |
| 13 | The step under the time |

Nothing is smaller than 13.

**Digits have equal width,** so a changing number does not move, in text fields too.
Inter has such digits only as a font feature, which the toolkit does not turn on. The
viewer wraps the toolkit's font reader and gives 0 to 9 one cell, as wide as the widest
digit of that weight, with the digit in its middle (`fonts.cpp`). The minus sign has a
place of its own.

**Text is drawn at whole pixel sizes** and begins at whole pixels, at every display
scale. Otherwise letters lose a row at 125 and 150 per cent.

**A script** has letters of one width: Dear ImGui's own font, ProggyForever, and Inter for
what that has no letter for. Nothing else uses it.

The font is compiled into the app and none is ever loaded from a file (ADR 0017). It has
Greek, Cyrillic and superscripts, and no Chinese, Japanese or Korean.

## 4. Color

Contrast. `malloy_viewer_tests` computes it from the palette, holds the Panel column to
these values and the others to their limits. The last column is a
see-through ground at its weakest, over a white world (#21252E).

| Use | Color | Panel #10151E | Control #1F2836 | Hover #2A3547 | Selected #1E3A63 | Over white |
|---|---|---|---|---|---|---|
| Text | #EEF1F6 | 16.16 | 13.11 | 10.92 | 10.08 | 13.55 |
| Quiet text | #B4BECD | 9.74 | 7.91 | 6.59 | 6.08 | 8.17 |
| Disabled text | #8490A3 | 5.66 | 4.59 | never | never | 4.75 |
| Control edge | #7F8FA8 | 5.57 | 4.52 | 3.77 | 3.48 | 4.67 |
| Focus, selection | #8EC5FF | 10.09 | 8.18 | 6.82 | 6.29 | 8.46 |
| Notice | #FFD166 | 12.69 | 10.29 | 8.57 | 7.91 | 10.64 |
| Error | #FF9E9E | 9.26 | 7.52 | 6.26 | 5.78 | 7.77 |
| Known answer | #86E89E | 12.24 | never | never | never | 10.26 |

Primary blue #2A6FD0 carries white (4.90). The quiet line #2C3647 is 1.50 on a panel, so
nothing depends on seeing it.

- Text needs 4.5 to 1, and an edge, a focus mark or a picture with a meaning 3 to 1.
- **A ground with text on it covers the world by at least 93 per cent,** and wholly where
  there are other words behind it. A name or a short line may stand on the world itself,
  with a dark edge (#05080E) all round.
- **A bright edge means "you can use this".** Drawers, cards, lists and tables are
  divided by the quiet line.
- **A share,** such as the throttle, fills its field from the left in the same blue, and its
  number is white over it.
- **Blue** is the primary button, the selection, the focus, and on the timeline what was
  played. The paler blue after it is what was worked out and is still known.
- **Amber** asks for notice and stops nothing: a warning, or a value that is not used yet.
  **Red** is an error, which does stop something. A message in either says so in words.
- **Green** is an answer. In the lab it is what theory says: a number in the column of known
  answers, a dashed line beside the run's own, or the curve that the speeds of a gas settle to.
  In the map of nodes it is the number that a node gives, and a wire that fits while it is
  pulled.
- **A node** (#1A2230) has a title whose color says what it does, with its name in white:
  numbers #556175, things #2A6AB5, what is done with things #6B52B3, the end of a graph
  #495366, and a node of one's own #1D6DA6. In and Out, inside one, are
  #142E45. Each carries white at 4.5 or more. A wire and its
  dots are pale blue (#7AB8FF) where things go along it, and gray (#C3CBDA) for a number.
- No state is shown by color alone.
- The world has colors of its own (section 11). The interface does not use them.

## 5. Names and icons

Every control has one name. It is the same on the button, in its tooltip, in Help, in a
message and in `docs/11`. A new control is added here first.

| Where | Icon alone | With its word |
|---|---|---|
| Top | Menu, Undo, Redo, Save (in the menu of a narrow window, with their words) | World, Build, Nodes, Lab, Script (in the menu of a narrow window: Show the world, Show Build, Show the nodes, Show the lab, Show the script) |
| Bar | Start, Play, Pause, One step, Slower, Faster, Things in this scene, What is shown, Camera, Help, Select, Move, Turn, Throw, Size | Add |
| Shelf | Find a thing to add, Close the shelf | All and the names of the groups, and of each thing: `docs/11`, section 7.5 |
| Bar, no buttons | | Timeline, Speed |
| Drawers, by title | Close | Scenes, Things in this scene; the selected thing has its own name as the title |
| Start screen | | The kinds of world, and what each begins with; Start with (the world), Back to (the scene), All scenes, Open a file, Help; the scenes to try, by name |
| Scenes | | Show all; All, Space, Solids, Springs, Charges, Gas, Road, Water, 2D; Open this scene, Open a file; after an error Copy error, Try again, Dismiss |
| Things in this scene | The eye of a row: Hide it, or Show it again | Open its numbers |
| Build | The tools, as in the bar | In this scene, The whole scene, What you changed; on the timeline What you changed, Worked out |
| The selected thing | | Follow (Following while it does), Copy, Hide (Show while it is hidden), Put a pump in, Pour a bucket in, Take a bucket out, Delete; Name, beside its field |
| Menu | | New scene, Scenes, Open a file, Save, Save as a new file, Scene settings, Kept copies, Size of everything, Single-key shortcuts, Help, Quit |
| Scene settings | | Start again with these, Put back, Open the file again |
| Kept copies | | Go back to it |
| What is shown | | Names, Trails, True size; Show the hidden things; Automatic, Full, Simple |
| Camera | | Fit everything, Follow, Top, Front, Side, Corner, Keep everything in view |
| Lab | | Save numbers, Copy numbers, Copy run details |
| Script | | Examples, Open, Save script, Show it, Add to the scene, Make it again, Add more, Numbers of the script; in Examples A short one for this scene, and the examples by name |
| Nodes | The menu of a box; Back; Take it away; in a narrow panel Graphs (This node, inside one), Node | Begin with an example, Begin with nothing; the name of the graph, Node, Tidy, Show all, Make my node, Build (Build it again once it was built); in a box more, such as and Fewer; in its menu Name, Another one like it, Make a node of it (Make one node of these), Look inside, Its name and what can change, Make this one different, Put what is inside in its place, Take it out; on the card of a node Let more of it change, Bring back and the name of what was taken away, Keep in My nodes, Take out of My nodes, Put this one there, Use that one here, Save to a file, Done; in the list under Node A formula that you type, A node from a file; in the menu of the graph Another graph, empty, Another graph, the example, Take this graph out |
| Questions | | Open it, Begin it, Open, Save first, Save, Replace, Quit without saving, Leave it, Cancel; for a node that is here already Keep both, Use the new one |

Icons are our own, drawn from lines in an 18 x 18 square (`icons.cpp`). An icon stands
beside its word, except where the table has it in the second column. There it has a
tooltip that begins with the name.

- **The tooltip of a control with a key names it:** "One step (N)". An icon button shows
  it on keyboard focus too, beside the button and not at the pointer.
- Help lists the icons of the top and the bar, all but its own, with what they do.

## 6. Numbers

- The label stands left and the unit is quieter than the number. A number that stands
  alone beside its label ends at the right, before its unit. In a table the numbers of
  all rows share one column.
- A vector is one line: X, Y and Z, each in a column of its own, with four significant
  digits. A single value has six. **Copy** gives all of them.
- Columns have fixed widths, so nothing moves while a run goes on. Where three do not
  fit, the parts stand under each other. A number is never cut off.
- A count that is only read has commas from 1,000 on. Fields and copies have none.
- A readout stands beside its **change** since the start, which is never called an
  error: friction, a wall or an outside field changes energy for good reason.
- Every set of numbers says which step it is from.
- What theory says stands beside what was measured, never in its place, and only where it
  holds (`docs/11`, section 6.8).
- No number is computed in the interface (rule 14 of `CLAUDE.md`).

## 7. Fields and time

**Numbers of the running scene** are changed where they stand:

- Drag a number to change it, with Shift ten times finer, or click it to type. Enter or a
  press elsewhere hands it in, and Esc leaves it as it was. There is no button to use it.
- The unit is in the field, after the number. It goes under the label where it is long, and
  for the parts of a vector it ends the label's line.
- A value that does not change by itself, and is not what it was at the start, has an amber
  edge and a line that says it: "0.9 M at the start".
- A refused one has a red edge, keeps what was typed, and says what it must be: "Error:
  Restitution must be from 0 to 1."
- One drag or one typed number is one step back with Undo.
- Nothing asks "are you sure?" about what Undo brings back. That holds for Delete as well.
- A change made after going back drops the later ones, which Undo cannot bring back. The run
  as it was is kept first, and a line says where.

**The form for a new start** has fields of its own:

- The label and the unit stand above the field, and one line below it is for the value it
  replaces or for the error. It is checked when it is used, not at every key.
- An edited field says "In this run: 5000". A difference from the file that the run has
  says "In the file: 0.002".
- A limit that several fields meet together stands under the button that uses them.
- What needs a new run says so: "Starts the run again at step 0. What you
  changed on the way is changed again at the same times, and the file stays as it is."

**Time:**

- **Start and the timeline only move the clock.** Playing again takes the same steps, with
  the same changes, to the same numbers. Undo is the one that takes a change out.
- A flag on the timeline marks the step where a change began, and so does a line in the
  graph.
- The timeline is as long as the scene, or a little longer than what was reached. Its
  scale stands still while its handle is held.
- Going far ahead takes as long as the steps do. The world moves on the way, a line says
  how far it has got, and Pause stops it there.
- The end of a scene is a place to stop, not a wall: Play goes on from it.

**Handles over the world:**

- They keep their size on the screen however far away the thing is, and have the dark edge of
  every mark on the world.
- An axis has its color and always its letter. The arrow of a throw is amber, and the way
  ahead is a dashed light blue line.
- The one under the pointer is thicker, and while it is held the others are gone.
- Time and the view stand still while one is held, and a line says so, with what Shift and
  Esc do.
- What a handle does can be typed as well, in the fields of the thing.

## 8. What is to come

Approved and not built: the Model tab, and saying yes to a script in a node. Neither has
a place on the screen until it works. The plan is in `docs/07`.

When something has to be shown before it works, it is marked "planned", in amber, with
what is missing, and its button is disabled. The app never shows example numbers.

## 9. Words

- Sentence case, no exclamation marks, and no abbreviations but units.
- A **scene** is what a person opens, the **world** is the view of it, a **thing** is
  anything in it. A file on the disk is a scene file, or a scenario file when it is a `.scn`.
- The plain name first ("Box stack"), the file's name after it, quieter.
- "Step" everywhere for the count of fixed steps, "step size" for their length, "start"
  for step 0. Scene settings and Copy run details still say "Fixed timestep", and the
  second "Tick", as the run layer names them.
- A button begins with a verb or is one word everybody knows.
- An empty drawer says what to do next. An error says what is wrong, where, and what to
  change.
- "Settings changed from the file" is a run that was started with other settings than the
  file's. "Not used
  yet" is an edit that the run does not have.
- "Not saved" is a change that no file has, or beside the name of a script its text.
- A **change** is what a person did to the running scene, and the lab says how often:
  "changed by hand 3 times".

## 10. Keyboard, pointer and small windows

- Every action has a control that can be seen and reached with Tab, in reading order:
  world, top, lab, tools, shelf, drawers, card, bar. What is done by dragging has keys as well, and a
  number that can be dragged can be typed.
- The focus mark is the viewer's own (`draw_focus_mark()`): a line 2 pixels wide round
  whatever has the keyboard, at every scale.
- Why a control is disabled is in visible text near it, or plain from where it stands.
- A press on a drawer or a card never reaches the world. Esc closes one thing at
  a time: a dialog or menu, a card, Scenes, the start screen, the shelf, the list of things, the tool. Then it clears the
  selection.
- Nothing flashes. The camera moves by itself only under Keep everything in view or
  Follow.
- Below 1000 wide one drawer is open at a time and begins under the groups at the top,
  and the lab has its numbers under the world, both beside the drawer while there is room. Below 700 the tabs, What is shown,
  Camera and Help are in the menu. A low window gives up what stands under a list before it gives
  up the list, and the buttons last.
- What holds more than fits scrolls with the arrow keys as well as the wheel.
- A button that becomes disabled under the focus keeps it, so that Tab goes on from
  there.

## 11. The look of the world

The world is drawn in one of two looks. Both show the same frame, from the same
camera, with everything where the render model has it.

- **Full:** a sky, a light with shadows, surfaces and glow. Gravity is in space,
  lit by its star if one body outweighs the others twenty times. Cars are on a road
  through green hills by day. Everything else is in a plain workshop.
- **Simple:** plain shapes on one color. It is for computers that cannot draw the
  full look, and for the pixel self-test, which needs exact colors.

**What is shown** chooses. On **Automatic**, the standard, the picture gets less sharp
and then simple when drawing takes longer than 45 ms on average, and a line over the
world says so. It never goes back by itself, so the look does not jump to and fro.

A look must not say more than the simulation knows:

- **The ground that is drawn is the ground there is.** A floor ends where another
  one rises above it. Where nothing holds anything up there are only faint lines.
- **A point has no size.** It is shown as a ball so that it can be seen, larger for
  more mass. In space a line over the world says that sizes and looks are for show, and
  everywhere the tooltip of **True size** does, which shows them as marks.
- **Surfaces are chosen by the order of the list**, never read as a material. When
  materials exist, an object shows its own.
- **A changed thing changes its own look at most.** A body keeps its surface and its size on
  the screen while its own mass stays as it is, and a star is one whenever nothing is
  heavier.
- **A turn is shown only where there is one.** A rigid ball has stripes; a particle,
  which has no turn, has none.
- **A road is where the run has it,** with its slopes as steep as they are. It is level
  before the first stretch and after the last. The lanes are for show: the run knows one
  line, and each car gets a lane of its own, so that cars which pass through each other can
  be told apart. There are eight lanes, and a ninth car shares one. The land falls and rises
  with the road and then goes its own way, and its hills and trees are made from a fixed
  rule, the same each time. A line over the world says that the land, the lanes and the size
  of a car are for show.
- **Every car is the same plain car,** 4.5 m long, in one of eight paints, whatever its name.
  In a scene without units that length is 4.5 of its units. Its wheels turn as far as it
  goes, and never steer.
- **Water has the depths and heights of the run.** A tank is as wide as its ground area
  makes it and is clear, with the water in it as high as it stands. The arrowheads in a pipe
  have come as far as the water has, so they move at its speed. Where it all but stands
  there are none. What runs out into the air falls as a thing does that leaves at the speed
  of the run. The rest is for show, and a line over the world says so: that pipes run
  straight, where a tap points, how wide a thin pipe looks, the bed of a lake, the legs of a
  tower, and a town's main in the ground where the run has a lake far up.
- **Water always says what it is not for:** "Not for designing a real water supply, a dam or a
  pressure vessel". That line is the first of them and the last to go.
- **Each tank and each pipe has one number after its name:** how deep the water is, the pressure or
  the flow. A lake has none, and where there are more than 60 things only the selected one has.
- **The axes** of a body are drawn in the full look only when it is selected, since its
  surface already shows how it is turned. The simple look draws them for every body.
- **Picking** follows the exact shapes. What the look leaves out, such as the axes of
  the others or a floor seen from below, cannot be picked.

## 12. Before a screen is done

- Every state has been looked at in a picture: empty, ready, running, paused, looking
  back, at the end, failed, an error, a long name.
- It works over a white world and a black one, at 1280 x 720, 800 x 600 and 480 x 360,
  and at 100, 125, 150 and 200 per cent.
- It works with the keyboard alone.
- Each text and edge is in the contrast test on the background it is drawn on.
- `malloy_viewer_gui_tests` drives it, and the pixel self-test passes.
