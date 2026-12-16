// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"

struct FPCGExBox3DTrajectoryDetails;

namespace PCGExData
{
	class FPointIOCollection;
}

namespace PCGExBox3D
{
	class FPointBodies;

	/**
	 * Adds the paths that points followed to OutPaths, leaving out the points where InKeep is 0. An empty InKeep keeps all. Before
	 * anything is written to the metadata of the points. Several inputs can add to the same paths at once.
	 */
	void WriteTrajectories(const FPointBodies& InBodies, const FPCGExBox3DTrajectoryDetails& InDetails, PCGExData::FPointIOCollection& OutPaths, TConstArrayView<int8> InKeep = {});
}
