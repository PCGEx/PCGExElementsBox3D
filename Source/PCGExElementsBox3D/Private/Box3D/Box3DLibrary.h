// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

// The only way C++ code in this module includes Box3D. Types and inline functions live in PCGExBox3D; external symbols are
// renamed by Box3DPrefix.h.

#pragma once

#include "HAL/Platform.h" // THIRD_PARTY_INCLUDES_START/END; also declares ::std for the forward at the bottom

#include "Box3D/Box3DConfig.h"

// Everything the Box3D headers include, so that none of it opens inside the namespace.
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

THIRD_PARTY_INCLUDES_START
#ifdef _PREFAST_ // No MSVC code analysis inside vendored Box3D, as in Box3DSourceBegin.h
#include <CodeAnalysis/Warnings.h>
__pragma(warning(disable: ALL_CODE_ANALYSIS_WARNINGS))
#endif
namespace PCGExBox3D
{
#include "box3d/box3d.h"
}
THIRD_PARTY_INCLUDES_END

// With UE's Clang flags, Clang's own <stddef.h> declares namespace std { typedef decltype(nullptr) nullptr_t; } again when
// the Box3D headers above include it, i.e. inside PCGExBox3D. The PCGExBox3D::std it leaves behind hides ::std for all code
// in PCGExBox3D (std::atomic -> "no template named 'atomic' in namespace 'PCGExBox3D::std'"). MSVC is not affected.
// Forward that namespace to the real one.
namespace PCGExBox3D::std
{
	using namespace ::std;
}
