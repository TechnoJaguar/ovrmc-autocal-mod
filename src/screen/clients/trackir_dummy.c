/* TrackIR.exe - a process that does nothing. Some games only enable TrackIR support while a
 * process with this name exists; ovrmc-screen starts it while the TrackIR output is active and
 * terminates it afterwards. It also exits on its own when the process that started it goes away
 * (parent process id passed as the first argument). Written for OpenVR-MotionCompensation. */
#include <windows.h>

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE previous, PWSTR commandLine, int show)
{
    DWORD parent = 0;
    HANDLE process = NULL;
    const wchar_t* p = commandLine;
    (void) instance; (void) previous; (void) show;

    while (p && *p == L' ') ++p;
    while (p && *p >= L'0' && *p <= L'9') parent = parent * 10 + (DWORD) (*p++ - L'0');
    if (parent != 0)
        process = OpenProcess(SYNCHRONIZE, FALSE, parent);
    if (process) {
        WaitForSingleObject(process, INFINITE);
        CloseHandle(process);
    } else {
        Sleep(INFINITE);
    }
    return 0;
}
