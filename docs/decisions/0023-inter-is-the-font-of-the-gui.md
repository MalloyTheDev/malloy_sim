# ADR 0023 - Inter Is The Font Of The GUI

## Status

Accepted. The owner approved the font with the new screens on 2027-01-01. It replaces the
point "One font, built in" of ADR 0017, except for its rule that the viewer never loads a
font from a file, a scenario or the user.

## Context

Dear ImGui's own font has one weight and Latin letters only. The screens need a name to
stand out from a value without color or size, and a file name in Greek or Cyrillic
letters to be read. Names and values are drawn over the world too, where thin letters are
lost.

## Decision

**The viewer draws all of its text with Inter** (https://github.com/rsms/inter), in
Regular, Medium and SemiBold. No other font is loaded.

**The files are in the repository,** in `apps/viewer/fonts`. They come from the release
archive `Inter-4.1.zip`, whose SHA-256 is
`9883fdd4a49d4fb66bd8177ba6625ef9a64aa45899767dde3d36aa425756b11e`, and hold 570
characters each: Latin, Greek, Cyrillic, and the signs that science needs. Everything else,
the tables for switching letter forms included, is left out, so that each is about 38 KB.

**They are compiled in.** `embed_fonts.cmake` writes them into one source file when the
viewer is built. The program opens no font file, so one that was made to do harm can not
reach the toolkit's font reader, which is not written for hostile input.

**Digits have one width.** In Inter a 1 is narrower than a 4, and a number that runs would
shake. Inter has digits of one width as an option, and the toolkit cannot turn options on.
So a reader wrapped around the toolkit's own (`fonts.cpp`) gives 0 to 9 one cell, as wide
as the widest, with the digit in the middle.

**Icons are ours.** They are short drawing strings in `icons.cpp`, drawn as lines. No icon
font and no icon of another program is used.

**The license goes along.** Inter is under the SIL Open Font License 1.1. Its text is
`Inter-LICENSE.txt`, beside the files, and has to be with every binary of the viewer that
is given to anyone.

## Consequences

- Nothing is downloaded for it, and a build without the viewer does not touch it.
- The wrapped reader uses an internal part of the toolkit, so it is checked again whenever
  Dear ImGui is upgraded.
- Chinese, Japanese and Korean characters show as a replacement mark. The fonts that have
  them are many megabytes.
- The libraries, the terminal app and the package of ADR 0019 have no font in them.
