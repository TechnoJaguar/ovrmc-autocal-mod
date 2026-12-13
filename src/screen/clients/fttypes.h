/************************************************************************************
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
 * * The FTTypes sources were translated from the original Delphi sources           *
 * * created by the FreeTrack developers.                                           *
 */
/* Taken from opentrack's freetrackclient/fttypes.h (Copyright (c) 2015 Wim Vriend, ISC licence,
 * see ../THIRD-PARTY.md). OpenVR-MotionCompensation changes: the `volatile` qualifiers moved from
 * the typedefs to the places that use the shared memory; the object names can be overridden
 * through two environment variables (used by the unit tests so they never touch a running
 * tracker's objects). */
#pragma once

#include <stdint.h>

#define FREETRACK_HEAP "FT_SharedMem"
#define FREETRACK_MUTEX "FT_Mutext"
/* Environment variables that replace the two object names above when set (testing only). */
#define OVRMC_FT_HEAP_ENV "OVRMC_FT_SHM_NAME"
#define OVRMC_FT_MUTEX_ENV "OVRMC_FT_MUTEX_NAME"

/* only 6 headpose floats and the data id are filled -sh */
typedef struct FTData__ {
    uint32_t DataID;
    int32_t CamWidth;
    int32_t CamHeight;
    /* virtual pose */
    float  Yaw;   /* positive yaw to the left */
    float  Pitch; /* positive pitch up */
    float  Roll;  /* positive roll to the left */
    float  X;
    float  Y;
    float  Z;
    /* raw pose with no smoothing, sensitivity, response curve etc. */
    float  RawYaw;
    float  RawPitch;
    float  RawRoll;
    float  RawX;
    float  RawY;
    float  RawZ;
    /* raw points, sorted by Y, origin top left corner */
    float  X1;
    float  Y1;
    float  X2;
    float  Y2;
    float  X3;
    float  Y3;
    float  X4;
    float  Y4;
} FTData;

/* we add some shit at the end for other legacy proto, sadly */

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4201) /* nameless union, part of the published layout */
#endif
typedef struct FTHeap__ {
    FTData data;
    int32_t GameID;
    union
    {
        unsigned char table[8];
        int32_t table_ints[2];
    };
    int32_t GameID2;
} FTHeap;
#ifdef _MSC_VER
#pragma warning(pop)
#endif
