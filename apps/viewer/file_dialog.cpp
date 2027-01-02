#include "file_dialog.hpp"

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <objbase.h>
#include <shlobj_core.h>
#include <shobjidl.h>

#include <algorithm>
#include <array>
#include <string>

namespace viewer
{
namespace
{
// Releases a COM object when it goes out of scope.
template <typename T>
class ComObject
{
public:
    ComObject() = default;
    ComObject(const ComObject&) = delete;
    ComObject& operator=(const ComObject&) = delete;
    ~ComObject()
    {
        if (object_ != nullptr)
        {
            object_->Release();
        }
    }
    T** put() { return &object_; }
    T* operator->() const { return object_; }
    T* get() const { return object_; }

private:
    T* object_{nullptr};
};

// COM for this thread for as long as the dialog is up. A thread that already
// has it in another mode can still show a dialog.
class ComApartment
{
public:
    ComApartment()
        : started_{CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE)}
    {
    }
    ComApartment(const ComApartment&) = delete;
    ComApartment& operator=(const ComApartment&) = delete;
    ~ComApartment()
    {
        if (SUCCEEDED(started_))
        {
            CoUninitialize();
        }
    }
    bool usable() const { return SUCCEEDED(started_) || started_ == RPC_E_CHANGED_MODE; }

private:
    HRESULT started_;
};

bool to_utf8(const wchar_t* wide, std::string& out)
{
    const int size =
        WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide, -1, nullptr, 0, nullptr, nullptr);
    if (size <= 1)
    {
        return false; // empty, or a name that is not valid Unicode
    }
    out.assign(static_cast<std::size_t>(size), '\0');
    const int written = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide, -1, out.data(),
                                            size, nullptr, nullptr);
    out.resize(written > 0 ? static_cast<std::size_t>(written) - 1 : 0); // without the zero
    return written > 0;
}
} // namespace

namespace
{
std::wstring to_wide(const std::string& utf8)
{
    const int size = MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()),
                                         nullptr, 0);
    std::wstring wide(static_cast<std::size_t>(std::max(size, 0)), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), wide.data(),
                        size);
    return wide;
}

// Shows either dialog, once it has been told all but its options, and takes what was chosen.
FileDialogResult answer_of(IFileDialog& dialog, FILEOPENDIALOGOPTIONS wanted, void* owner,
                           std::string& path)
{
    FILEOPENDIALOGOPTIONS options = 0;
    if (FAILED(dialog.GetOptions(&options)) ||
        FAILED(dialog.SetOptions(options | wanted | FOS_FORCEFILESYSTEM | FOS_NOCHANGEDIR)))
    {
        return FileDialogResult::Unavailable;
    }
    const HRESULT shown = dialog.Show(static_cast<HWND>(owner));
    if (shown == HRESULT_FROM_WIN32(ERROR_CANCELLED))
    {
        return FileDialogResult::Canceled;
    }
    ComObject<IShellItem> item;
    PWSTR wide = nullptr;
    if (FAILED(shown) || FAILED(dialog.GetResult(item.put())) ||
        FAILED(item->GetDisplayName(SIGDN_FILESYSPATH, &wide)))
    {
        return FileDialogResult::Unavailable;
    }
    const bool converted = to_utf8(wide, path);
    CoTaskMemFree(wide);
    return converted ? FileDialogResult::Chosen : FileDialogResult::Unavailable;
}
} // namespace

FileDialogResult open_file_dialog(void* owner, std::string& path)
{
    const ComApartment com;
    if (!com.usable())
    {
        return FileDialogResult::Unavailable;
    }
    ComObject<IFileOpenDialog> dialog;
    if (FAILED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER,
                                IID_PPV_ARGS(dialog.put()))))
    {
        return FileDialogResult::Unavailable;
    }
    const std::array<COMDLG_FILTERSPEC, 2> types{
        COMDLG_FILTERSPEC{L"Scenes, scenarios, scripts and nodes (*.mscene, *.scn, *.lua, *.mnode)",
                          L"*.mscene;*.scn;*.lua;*.mnode"},
        COMDLG_FILTERSPEC{L"All files (*.*)", L"*.*"}};
    if (FAILED(dialog->SetFileTypes(static_cast<UINT>(types.size()), types.data())) ||
        FAILED(dialog->SetTitle(L"Open a file")))
    {
        return FileDialogResult::Unavailable;
    }
    return answer_of(*dialog.get(), FOS_FILEMUSTEXIST, owner, path);
}

FileDialogResult save_file_dialog(void* owner, std::string& path, FileType type)
{
    const ComApartment com;
    if (!com.usable())
    {
        return FileDialogResult::Unavailable;
    }
    ComObject<IFileSaveDialog> dialog;
    if (FAILED(CoCreateInstance(CLSID_FileSaveDialog, nullptr, CLSCTX_INPROC_SERVER,
                                IID_PPV_ARGS(dialog.put()))))
    {
        return FileDialogResult::Unavailable;
    }
    struct Kind
    {
        COMDLG_FILTERSPEC shown;
        const wchar_t* title;
        const wchar_t* ending;
    };
    const std::array<Kind, 4> kinds{
        Kind{{L"Scenes (*.mscene)", L"*.mscene"}, L"Save the scene", L"mscene"},
        Kind{{L"Tables (*.csv)", L"*.csv"}, L"Save the numbers", L"csv"},
        Kind{{L"Scripts (*.lua)", L"*.lua"}, L"Save the script", L"lua"},
        Kind{{L"Nodes (*.mnode)", L"*.mnode"}, L"Save the node", L"mnode"}};
    const Kind& kind = kinds[static_cast<std::size_t>(type)];
    if (FAILED(dialog->SetFileTypes(1, &kind.shown)) ||
        FAILED(dialog->SetTitle(kind.title)) ||
        FAILED(dialog->SetDefaultExtension(kind.ending)) ||
        FAILED(dialog->SetFileName(to_wide(path).c_str())))
    {
        return FileDialogResult::Unavailable;
    }
    return answer_of(*dialog.get(), FOS_OVERWRITEPROMPT | FOS_STRICTFILETYPES, owner, path);
}

std::string user_folder()
{
    PWSTR wide = nullptr;
    std::string path;
    const bool found =
        SUCCEEDED(SHGetKnownFolderPath(FOLDERID_RoamingAppData, KF_FLAG_DEFAULT, nullptr, &wide)) &&
        to_utf8(wide, path);
    CoTaskMemFree(wide); // also when it failed
    return found ? path + "\\MalloySim" : std::string{};
}
} // namespace viewer

#else

#include <cstdlib>

namespace viewer
{
FileDialogResult open_file_dialog(void* /*owner*/, std::string& /*path*/)
{
    return FileDialogResult::Unavailable;
}

FileDialogResult save_file_dialog(void* /*owner*/, std::string& /*path*/, FileType /*type*/)
{
    return FileDialogResult::Unavailable;
}

// Where the XDG Base Directory Specification has such files. A path that is not whole does not
// count, as it says.
std::string user_folder()
{
    const char* const data = std::getenv("XDG_DATA_HOME");
    if (data != nullptr && data[0] == '/')
    {
        return std::string{data} + "/malloysim";
    }
    const char* const home = std::getenv("HOME");
    return home != nullptr && home[0] == '/' ? std::string{home} + "/.local/share/malloysim"
                                             : std::string{};
}
} // namespace viewer

#endif
