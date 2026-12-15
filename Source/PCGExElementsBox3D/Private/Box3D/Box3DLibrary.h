// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

// The only way C++ code in this module includes Box3D. Types and inline functions live in PCGExBox3D; external symbols are
// renamed by Box3DPrefix.h.

#pragma once

#include "Box3D/Box3DConfig.h"

// Everything the Box3D headers include, so that none of it opens inside the namespace.
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

THIRD_PARTY_INCLUDES_START
namespace PCGExBox3D
{
#include "box3d/box3d.h"
}
THIRD_PARTY_INCLUDES_END
