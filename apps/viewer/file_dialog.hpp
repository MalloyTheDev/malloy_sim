#pragma once

#include <string>

// The system's own dialogs for a file (docs/11, section 4). Its source file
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
// Chosen. Scenes, scenarios and scripts are listed first, and any file can be picked.
FileDialogResult open_file_dialog(void* owner, std::string& path);

enum class FileType
{
    Scene, // .mscene
    Table, // .csv
    Script, // .lua
    Node,   // .mnode
};

// The same for a file to be saved. `path` holds the file name to begin with. The system
// asks by itself before a file that is there is chosen.
FileDialogResult save_file_dialog(void* owner, std::string& path, FileType type);

// The folder of this program among what the person's programs keep, which may not be there yet.
// Empty when the system names none.
std::string user_folder();
} // namespace viewer
