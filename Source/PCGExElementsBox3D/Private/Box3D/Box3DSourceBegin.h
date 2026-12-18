// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

// Opens a C file that compiles one Box3D source. No include guard: the warning state is pushed here and popped by
// Box3DSourceEnd.h.
// HEADER_UNIT_SKIP - Only valid at the top of a Box3D_*.c wrapper, paired with Box3DSourceEnd.h

#include "HAL/PreprocessorHelpers.h"
#include COMPILED_PLATFORM_HEADER(PlatformCompilerPreSetup.h)

#include "Box3D/Box3DConfig.h"

UE_COMPILER_THIRD_PARTY_INCLUDES_START

// Vendored Box3D stays out of MSVC code analysis (/analyze): the guard above only disables a few of its warnings.
// Popped with the rest of the warning state by Box3DSourceEnd.h.
#ifdef _PREFAST_
#include <CodeAnalysis/Warnings.h>
__pragma(warning(disable: ALL_CODE_ANALYSIS_WARNINGS))
#endif
