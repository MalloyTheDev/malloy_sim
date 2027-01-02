#pragma once

struct ImFont;

// The interface's font (ADR 0023): Inter in three weights, compiled into the program, and
// for scripts the toolkit's own one with letters of one width.
// Nothing is ever loaded from a font file while it runs. Included by the gui*.cpp
// files and by whoever makes the toolkit's context.
namespace viewer
{
enum class Weight
{
    Regular,  // to read
    Medium,   // buttons, tabs and values
    SemiBold, // names, titles and what is selected
    Code,     // the text of a script
};

// Puts them in the toolkit's font list in place of whatever is there. Once,
// after its context is made and before the first frame.
void add_fonts();
ImFont* font(Weight weight);
} // namespace viewer
