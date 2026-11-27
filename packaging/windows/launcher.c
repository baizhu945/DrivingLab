#define _WIN32_WINNT 0x0A00
#include <windows.h>
#include <shellapi.h>
#include <stdio.h>
#include <stdlib.h>
#include <wchar.h>

/* Hybrid graphics drivers inspect the executable's exports at process startup. */
__declspec(dllexport) DWORD NvOptimusEnablement = 1;
__declspec(dllexport) DWORD AmdPowerXpressRequestHighPerformance = 1;

/* Embed the bundled Python using its Py_Main entry point. This keeps the icon, window
   identity and lifetime of the native application on the same executable. */
typedef int (__cdecl *python_main)(int, wchar_t **);

static int error_box(const wchar_t *message) {
    MessageBoxW(NULL, message, L"Driving Lab", MB_OK | MB_ICONERROR);
    return 1;
}

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE previous, PWSTR command, int show) {
    wchar_t directory[32768], runtime[32768], library[32768], program[32768], bootstrap[32768];
    DWORD length = GetModuleFileNameW(NULL, directory, ARRAYSIZE(directory));
    if (!length || length >= ARRAYSIZE(directory)) return error_box(L"Cannot locate Driving Lab.");
    wchar_t *slash = wcsrchr(directory, L'\\');
    if (!slash) return error_box(L"Cannot locate the installation folder.");
    *slash = L'\0';

    if (swprintf(runtime, ARRAYSIZE(runtime), L"%ls\\runtime", directory) < 0 ||
        swprintf(library, ARRAYSIZE(library), L"%ls\\runtime\\%ls", directory, DRIVING_PYTHON_DLL) < 0 ||
        swprintf(program, ARRAYSIZE(program), L"%ls\\runtime\\python.exe", directory) < 0 ||
        swprintf(bootstrap, ARRAYSIZE(bootstrap), L"%ls\\app\\start.py", directory) < 0)
        return error_box(L"The installation path is too long.");

    /* Setup and the uninstaller check the running marker before replacing files. */
    HANDLE running = CreateMutexW(NULL, FALSE, L"Local\\DrivingLab.Running");
    HANDLE installing = OpenMutexW(SYNCHRONIZE, FALSE, L"Local\\DrivingLab.Setup");
    if (!running || installing) return error_box(L"Please finish installing Driving Lab before opening it.");
    if (!SetDefaultDllDirectories(LOAD_LIBRARY_SEARCH_DEFAULT_DIRS) || !AddDllDirectory(runtime))
        return error_box(L"Cannot initialize the Windows DLL search path.");
    HMODULE python = LoadLibraryExW(library, NULL,
        LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS);
    if (!python) return error_box(L"Cannot load the bundled Python runtime. Please reinstall Driving Lab.");
    python_main start_python = (python_main)(void *)GetProcAddress(python, "Py_Main");
    if (!start_python) return error_box(L"The Python runtime is incomplete. Please reinstall Driving Lab.");

    int count;
    wchar_t **original = CommandLineToArgvW(GetCommandLineW(), &count);
    if (!original) return error_box(L"Cannot read the command line.");
    wchar_t **args = calloc((size_t)count + 6, sizeof(*args));
    if (!args) return error_box(L"Not enough memory to start Driving Lab.");
    args[0] = program;
    args[1] = L"-I";
    args[2] = L"-B";
    args[3] = L"-X";
    args[4] = L"utf8";
    args[5] = bootstrap;
    for (int i = 1; i < count; i++) args[i+5] = original[i];
    int status = start_python(count+5, args);
    free(args);
    LocalFree(original);
    CloseHandle(running);
    return status;
}
