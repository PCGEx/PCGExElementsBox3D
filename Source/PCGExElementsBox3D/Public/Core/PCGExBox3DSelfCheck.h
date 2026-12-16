// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"

namespace PCGExBox3D
{
	struct FSelfCheckResult
	{
		int32 SleepStep = INDEX_NONE;
		uint32 Hash = 0;

		bool operator==(const FSelfCheckResult& Other) const { return SleepStep == Other.SleepStep && Hash == Other.Hash; }
	};

	/** What Box3D's authors expect from RunSelfCheck, on every platform. */
	PCGEXELEMENTSBOX3D_API FSelfCheckResult GetExpectedSelfCheck();

	/**
	 * Runs the scene of Box3D's own determinism test. Any other result means this build does not simulate like the others, so
	 * the same graph gives different results. Any thread. Not available in Shipping, where it returns a default result.
	 */
	PCGEXELEMENTSBOX3D_API FSelfCheckResult RunSelfCheck(int32 NumWorkers);

	/** Simulations running right now, in the whole process. */
	PCGEXELEMENTSBOX3D_API int32 GetNumWorlds();
}
