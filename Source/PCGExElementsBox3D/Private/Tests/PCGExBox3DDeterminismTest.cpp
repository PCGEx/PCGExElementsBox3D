// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "PCGExBox3DWorld.h"

#include "Async/ParallelFor.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace PCGExBox3D
{
#include "Box3D/shared/determinism.h"
}

namespace PCGExBox3DDeterminismTest
{
	// From Box3D's test_determinism.c, double precision. Update both when the library is updated.
	constexpr int32 ExpectedSleepStep = 297;
	constexpr uint32 ExpectedHash = 0x27FF38C1;

	constexpr int32 MaxSteps = 500;

	struct FResult
	{
		int32 SleepStep = INDEX_NONE;
		uint32 Hash = 0;
	};

	FResult DropRagdolls(const int32 NumWorkers)
	{
		using namespace PCGExBox3D;

		b3WorldDef Def = b3DefaultWorldDef();
		Def.workerCount = NumWorkers;

		FResult Result;
		FallingRagdollData Data;

		{
			const FWorld World(Def);
			if (!World.IsValid())
			{
				return Result;
			}

			Data = CreateFallingRagdolls(World.GetId());
			for (int32 Step = 0; Step < MaxSteps; ++Step)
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
		return Result;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FPCGExBox3DDeterminismTest,
	"PCGEx.Unit.Box3D.Determinism",
	EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::ProductFilter)

bool FPCGExBox3DDeterminismTest::RunTest(const FString& Parameters)
{
	using namespace PCGExBox3DDeterminismTest;

	auto TestResult = [this](const FString& What, const FResult& Result)
	{
		TestEqual(What + TEXT(": sleep step"), Result.SleepStep, ExpectedSleepStep);
		TestEqual(What + TEXT(": hash"), Result.Hash, ExpectedHash);
	};

	for (const int32 NumWorkers : {1, 4})
	{
		TestResult(FString::Printf(TEXT("%d worker(s)"), NumWorkers), DropRagdolls(NumWorkers));
	}

	TArray<FResult> Results;
	Results.SetNum(16);
	ParallelFor(Results.Num(), [&Results](const int32 Index) { Results[Index] = DropRagdolls(1); });

	for (int32 i = 0; i < Results.Num(); ++i)
	{
		TestResult(FString::Printf(TEXT("Parallel world %d"), i), Results[i]);
	}

	TestEqual(TEXT("Worlds left alive"), PCGExBox3D::b3GetWorldCount(), 0);
	return true;
}

#endif
