# GUI design rules

One set of rules for every screen of `malloy_viewer` (issue #81). `docs/11` says
what the interface does; this file says how it looks, where things go and how
they are worded. A screen added later follows both. The sizes are in
`gui_widgets.hpp` and `layout.hpp`, and the colors in `palette.hpp`.

The app has no drafts, no saving and no scripts today. What is said about them
here is for the screens that will have them.

The reader to keep in mind is someone who opens the app, picks a scenario and
wants to see correct science. Someone who writes scripts uses the same screens.

## 1. Where things go

- **Top row:** which scenario is loaded, and what belongs to the app
  (Scenarios, Open, View, Help). **Second row:** the run, and nothing else. In a
  draft the second row is the draft's: Run draft, Undo, Redo, Save, and the way
  back to the run.
- **Left:** what there is. **Middle:** the scene. **Right:** the one thing that is
  selected, and the settings of the whole scenario. **Bottom:** numbers over time
  for a run, problems for a draft.
- The 3D view gives way last. It keeps 240 x 160 logical pixels for as long as
  the window has them (`layout.hpp`).
- At most one primary (blue) button at a time in the window, and one in a dialog.
  It is what a person most likely wants next: Play, then Pause, then Reset when
  the run has ended; Apply and restart while edited settings are on show; Run
  draft or Build; Load scenario.
- A button that changes meaning stays in its place and keeps its width.
- A tab exists only when it has something to show.

## 2. Spacing and sizes, in logical pixels

| What | Size |
|---|---|
| Space inside a group | 4 |
| Space between controls | 8 across, 6 down |
| Space between groups | 16 |
| Edge of a panel to its contents | 12 |
| Button, field, tab | 32 high |
| Row of a list | 26 high |
| Smallest target | 24 x 24 |
| Left panel | 200 wide |
| Right panel | 372 wide, so that three numbers fit on a line |
| Bottom panel | 200 high |

No other spacing between controls or groups. Inside a control or a row of numbers
2 to 6 pixels may line things up. A new size is added here first.

## 3. Text

| Size | For |
|---|---|
| 20 | The name of the scenario, the dialog or the object; the time |
| 16 | Everything a person reads or types |
| 14 | Labels, units, the status bar, list headings, notes |

One font, the toolkit's own, whose characters all have the same width, so a
changing number does not move. It has no arrows, check marks or Greek: an icon is
drawn, and always stands beside its word. Nothing is smaller than 14.

## 4. Color

The colors and their contrast are in `palette.hpp` and `docs/11` section 10.

- **A bright edge means "you can use this":** buttons, fields and checkboxes.
  Panels, lists and tables are divided by the quiet line.
- **Blue** is the primary button, the selection and the keyboard focus.
- **Amber** is a warning, which never stops anything, or a value that is not
  applied. **Red** is an error, which does stop something. A message in either
  begins with the word; a state says what it is ("Running behind", "Modified from
  file").
- No state is shown by color alone.
- The world has colors of its own (section 11). The interface does not use them.

## 5. Numbers

- The label stands left and the unit is quieter than the number. A single number
  beside its label ends at the right; in a table the numbers of all rows begin in
  one column.
- A vector is one line under its label or beside it: X, Y and Z, each in a column
  of its own, with four significant digits. A single value has six. **Copy**
  gives all of them.
- Columns have fixed widths and the minus sign has a place of its own, so nothing
  moves while a run goes on. Where three columns do not fit, the parts stand
  under each other. A number is never cut off.
- A readout stands beside its **change** since the start. It is never called an
  error: friction, a wall or an outside field changes energy or momentum for good
  reason, and only the run layer could say that one should have stayed.
- Every set of numbers says which step it is from.
- No number is computed in the viewer (rule 14 of `CLAUDE.md`).

## 6. Fields

The settings, a draft's objects and the values a script offers use one field.

- The label and the unit stand above the field, and one line below it is for the
  value it replaces or for the error.
- A field is checked when it is applied, built or left, and not at every key.
- What was typed stays, also when it is refused.
- An edited field says "In this run: 5000". A refused one says what the value must
  be: "Error: Restitution must be from 0 to 1".
- An applied difference from the file says "In the file: 0.002".
- A limit that several fields meet together stands under the button that applies
  them.
- A button that applies edits is primary only while there is something to apply,
  and says what it costs: "Apply starts the run again
  at step 0. The file is not changed."

## 7. Problems of a draft or a script

- One list, at the bottom, with a line each: **Error** or **Warning**, where
  ("Body 2", "Line 12, box 4"), and what is wrong in a sentence.
- Enter or a click goes to the object and field, or to the line.
- An error disables Run draft and the list says so. A warning does not.
- The last picture that could be built stays on show, and says that it is the
  last one.

## 8. Words

- Sentence case, no abbreviations, no exclamation marks.
- The plain name first ("Box stack"), the file's name after it, quieter.
- "Step" everywhere for the count of fixed steps.
- A button begins with a verb or is one word everybody knows: Run draft, Apply and
  restart, Back to run, Save.
- An empty panel says what to do next.
- An error says what is wrong, where, and what to change.
- "Modified from file" is a run whose settings are not the file's. "Not saved" is
  a draft that is not in any file. "Not applied" is an edit that no run has.

## 9. Keyboard, pointer and small windows

- Every action has a control that can be seen and reached with Tab, in reading
  order. The focus mark is 2 pixels wide.
- The tooltip of a control with a key names it: "One step (N)".
- Why a control is disabled is in visible text near it, because the keyboard
  cannot reach it to ask.
- Nothing flashes. The camera moves by itself only under Auto-fit or Follow.
- Below 1200 wide readouts and plot are two tabs, and below 1000 the object list is
  a tab on the right. Below 600 high the bottom panel starts closed.
- What holds more than fits scrolls with the arrow keys as well as the wheel.
- A button that becomes disabled under the focus keeps it, so that Tab goes on
  from there.

## 10. Before a screen is done

- Every state has been looked at in a picture: empty, ready, running, paused,
  ended, failed, an error, a long name.
- It works at 1280 x 720, 800 x 600 and 480 x 360, and at 100 and 200 per cent.
- It works with the keyboard alone.
- Each text and edge is in the contrast test on the background it is drawn on.
- `malloy_viewer_gui_tests` drives it, and the pixel self-test passes.

## 11. The look of the world

The world is drawn in one of two looks. Both show the same frame, from the same
camera, with everything where the render model has it.

- **Full:** a sky, a light with shadows, surfaces and glow. Gravity is in space,
  lit by its star if one body outweighs the others twenty times. Everything else
  is in a plain workshop.
- **Simple:** plain shapes on one color. It is for computers that cannot draw the
  full look, and for the pixel self-test, which needs exact colors.

**View** chooses. On **Automatic**, the standard, the picture gets less sharp and
then simple when drawing takes longer than 45 ms on average, and the status bar
says so. It never goes back by itself, so the look does not jump to and fro.

A look must not say more than the simulation knows:

- **The ground that is drawn is the ground there is.** A floor ends where another
  one rises above it. Where nothing holds anything up there are only faint lines.
- **A point has no size.** It is shown as a ball so that it can be seen, larger for
  more mass, and the view says that sizes and looks are for show. **Points at true
  size** shows them as marks.
- **Surfaces are chosen by the order of the list**, never read as a material. When
  materials exist, an object shows its own.
- **A turn is shown only where there is one.** A rigid ball has stripes; a particle,
  which has no turn, has none.
- **The axes** of a body are drawn when it is selected, since its surface already
  shows how it is turned.
- **Picking** follows the exact shapes. What the look leaves out, such as the axes of
  the others or a floor seen from below, cannot be picked.
