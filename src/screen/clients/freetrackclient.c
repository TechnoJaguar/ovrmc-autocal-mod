/***********************************************************************************
 * * FTTypes            FTTypes contains the specific type definitions for the      *
 * *                    FreeTrack protocol.                                         *
 * *                    It was loosely translated from FTTypes.pas                  *
 * *                    which was created by the FreeTrack-team.                    *
 * *                                                                                *
 * * Wim Vriend (Developing)                                                        *
 * * Ron Hendriks (Testing and Research)                                            *
 * *                                                                                *
 * * Homepage               <http://facetracknoir.sourceforge.net/home/default.htm> *
 * *                                                                                *
 * * This program is distributed in the hope that it will be useful, but            *
 * * WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY     *
 * * or FITNESS FOR A PARTICULAR PURPOSE.                                           *
 * *                                                                                *
 * *                                                                                *
 * * The FreeTrackClient sources were translated from the original Delphi sources   *
 * * created by the FreeTrack developers.                                           *
 */
/* Ported from opentrack's freetrackclient/freetrackclient.c (Copyright (c) 2015 Wim Vriend, ISC
 * licence, see ../THIRD-PARTY.md). OpenVR-MotionCompensation changes: exports come from
 * freetrackclient.def (undecorated on x86 and x64), the object names can be overridden through
 * environment variables for the unit tests, and the view is unmapped when the DLL unloads. */

#include <string.h>
#include <windows.h>

#include "fttypes.h"

#if defined _MSC_VER && !defined _WIN64
#   define FT_EXPORT(t) t __stdcall
#else
#   define FT_EXPORT(t) t
#endif

static HANDLE hFTMemMap = 0;
static volatile FTHeap* ipc_heap = 0;
static HANDLE ipc_mutex = 0;
static const char* dllVersion = "1.0.0.0";
static const char* dllProvider = "FreeTrack";

static const char* object_name(const char* env, const char* fallback, char* buf, DWORD size)
{
    const DWORD n = GetEnvironmentVariableA(env, buf, size);
    return (n > 0 && n < size) ? buf : fallback;
}

static BOOL impl_create_mapping(void)
{
    char heap_name[128], mutex_name[128];

    if (ipc_heap != NULL)
        return TRUE;

    hFTMemMap = CreateFileMappingA(INVALID_HANDLE_VALUE,
                                   NULL,
                                   PAGE_READWRITE,
                                   0,
                                   sizeof(FTHeap),
                                   object_name(OVRMC_FT_HEAP_ENV, FREETRACK_HEAP, heap_name, sizeof(heap_name)));

    if (hFTMemMap == NULL)
        return (ipc_heap = NULL), FALSE;

    ipc_heap = (volatile FTHeap*) MapViewOfFile(hFTMemMap, FILE_MAP_WRITE, 0, 0, sizeof(FTHeap));
    if (ipc_heap == NULL) {
        CloseHandle(hFTMemMap);
        hFTMemMap = 0;
        return FALSE;
    }
    ipc_mutex = CreateMutexA(NULL, FALSE,
                             object_name(OVRMC_FT_MUTEX_ENV, FREETRACK_MUTEX, mutex_name, sizeof(mutex_name)));

    return TRUE;
}

FT_EXPORT(BOOL) FTGetData(FTData* data)
{
    if (impl_create_mapping() == FALSE)
        return FALSE;

    if (ipc_mutex && WaitForSingleObject(ipc_mutex, 16) == WAIT_OBJECT_0) {
        memcpy(data, (const void*) &ipc_heap->data, sizeof(FTData));
        if (ipc_heap->data.DataID > (1 << 29))
            ipc_heap->data.DataID = 0;
        ReleaseMutex(ipc_mutex);
    }
    return TRUE;
}

/*
// For some mysterious reason, the previously existing function FTReportID has been changed to FTReportName, but with an integer as argument.
// The Delphi-code from the FreeTrack repo suggest a char * as argument, so it cost me an afternoon to figure it out (and keep ArmA2 from crashing).
// Thanks guys!
*/
FT_EXPORT(void) FTReportName( int name )
{
    (void) name;
}

FT_EXPORT(void) FTReportID( int name )
{
    (void) name;
}

FT_EXPORT(const char*) FTGetDllVersion(void)
{
    return dllVersion;
}

FT_EXPORT(const char*) FTProvider(void)
{
    return dllProvider;
}

BOOL WINAPI DllMain(HINSTANCE instance, DWORD reason, LPVOID reserved)
{
    (void) reserved;
    if (reason == DLL_PROCESS_ATTACH) {
        DisableThreadLibraryCalls(instance);
    } else if (reason == DLL_PROCESS_DETACH) {
        if (ipc_heap) UnmapViewOfFile((const void*) ipc_heap);
        if (hFTMemMap) CloseHandle(hFTMemMap);
        if (ipc_mutex) CloseHandle(ipc_mutex);
        ipc_heap = 0;
        hFTMemMap = 0;
        ipc_mutex = 0;
    }
    return TRUE;
}
