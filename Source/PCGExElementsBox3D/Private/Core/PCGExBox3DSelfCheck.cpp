// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DSelfCheck.h"

#include "PCGExBox3DWorld.h"
#include "PCGExLog.h"
#include "HAL/IConsoleManager.h"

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
			FWorld World(Def);
			if (!World.IsValid())
			{
				return Result;
			}

			Data = CreateFallingRagdolls(World.GetId());
			for (int32 Step = 0; Step < 500; ++Step)
			{
				World.Step(1.0f / 60.0f, 4);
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

#if !UE_BUILD_SHIPPING
namespace PCGExBox3DSelfCheck
{
	void RunAndLog()
	{
		const PCGExBox3D::FSelfCheckResult Expected = PCGExBox3D::GetExpectedSelfCheck();
		for (const int32 NumWorkers : {1, 4, 8, 16})
		{
			const PCGExBox3D::FSelfCheckResult Result = PCGExBox3D::RunSelfCheck(NumWorkers);
			if (Result == Expected)
			{
				UE_LOG(LogPCGEx, Display, TEXT("Box3D self check on %d thread(s): OK (step %d, hash 0x%08X)."), NumWorkers, Result.SleepStep, Result.Hash);
			}
			else
			{
				UE_LOG(
					LogPCGEx, Error, TEXT("Box3D self check on %d thread(s): FAILED (step %d, hash 0x%08X, expected step %d, hash 0x%08X). Simulations give different results here than elsewhere."),
					NumWorkers, Result.SleepStep, Result.Hash, Expected.SleepStep, Expected.Hash);
			}
		}
	}

	FAutoConsoleCommand SelfCheckCommand(
		TEXT("PCGEx.Box3D.SelfCheck"),
		TEXT("Checks that Box3D simulates on this machine and in this build exactly like everywhere else."),
		FConsoleCommandDelegate::CreateStatic(&RunAndLog));
}
#endif
