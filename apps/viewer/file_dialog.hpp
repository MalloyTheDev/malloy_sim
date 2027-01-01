#pragma once

#include <string>

// The system's own "open a file" dialog (docs/11, section 4). Its source file
// includes windows.h and therefore no raylib header: the two define some of the
// same names.
namespace viewer
{
enum class FileDialogResult
{
    Chosen,
    Canceled,
    Unavailable, // there is none here, or it failed: ask for the path instead
};

// Shows the dialog over `owner` (the window handle raylib gives, an HWND on
// Windows) and blocks until it is closed. `path` is UTF-8 and set only for
// Chosen. Scenario files are listed first, and any file can be picked.
FileDialogResult open_file_dialog(void* owner, std::string& path);
} // namespace viewer
