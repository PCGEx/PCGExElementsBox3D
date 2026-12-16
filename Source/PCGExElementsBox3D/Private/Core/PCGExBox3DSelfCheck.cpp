// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DSelfCheck.h"

#include "PCGExBox3DWorld.h"

#if !UE_BUILD_SHIPPING
namespace PCGExBox3D
{
#include "Box3D/shared/determinism.h"
}
#endif

namespace PCGExBox3D
{
	FSelfCheckResult GetExpectedSelfCheck()
	{
		// From Box3D's test_determinism.c, double precision. Update both when the library is updated.
		return {297, 0x27FF38C1};
	}

	FSelfCheckResult RunSelfCheck(const int32 NumWorkers)
	{
		FSelfCheckResult Result;

#if !UE_BUILD_SHIPPING
		b3WorldDef Def = b3DefaultWorldDef();
		Def.workerCount = FMath::Max(NumWorkers, 1);

		FallingRagdollData Data;
		{
			const FWorld World(Def);
			if (!World.IsValid())
			{
				return Result;
			}

			Data = CreateFallingRagdolls(World.GetId());
			for (int32 Step = 0; Step < 500; ++Step)
			{
				b3World_Step(World.GetId(), 1.0f / 60.0f, 4);
				if (UpdateFallingRagdolls(World.GetId(), &Data))
				{
					Result.SleepStep = Data.sleepStep;
					Result.Hash = Data.hash;
					break;
				}
			}
		}

		// The world's shapes point into these meshes, so they go last.
		DestroyFallingRagdolls(&Data);
#endif

		return Result;
	}

	int32 GetNumWorlds()
	{
		return b3GetWorldCount();
	}
}
