// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "PCGExBox3DWorld.h"

#include "HAL/PlatformProcess.h"
#include "HAL/UnrealMemory.h"
#include "Misc/ScopeLock.h"
#include "PCGExLog.h"

namespace PCGExBox3D
{
	namespace WorldRegistry
	{
		// Box3D does not guard its world table. Everything else in a world is independent from other worlds.
		FCriticalSection& GetLock()
		{
			static FCriticalSection Lock;
			return Lock;
		}
	}

	void InstallHostCallbacks()
	{
		b3SetAllocator(
			[](int32_t Size, int32_t Alignment) -> void* { return FMemory::Malloc(Size, Alignment); },
			[](void* Block) { FMemory::Free(Block); });

		b3SetLogFcn([](const char* Message) { UE_LOG(LogPCGEx, Warning, TEXT("Box3D: %hs"), Message); });
	}

	FWorld::FWorld(const b3WorldDef& InDef, const TFunctionRef<bool()> InGiveUp)
		: Id(b3_nullWorldId)
	{
		b3WorldDef Def = InDef;
		if (Def.workerCount > 1)
		{
			// Box3D keeps pointers into this array during a step.
			Tasks.Reserve(B3_MAX_TASKS);
			Def.enqueueTask = &FWorld::EnqueueTask;
			Def.finishTask = &FWorld::FinishTask;
			Def.userTaskContext = this;
		}

		for (;;)
		{
			{
				FScopeLock Lock(&WorldRegistry::GetLock());

				// Box3D asserts when its table is full, instead of failing.
				if (b3GetWorldCount() < B3_MAX_WORLDS)
				{
					Id = b3CreateWorld(&Def);
					return;
				}
			}

			// Rare, as each world already keeps a thread busy. A step never needs the thread that waits here.
			if (InGiveUp())
			{
				return;
			}
			FPlatformProcess::SleepNoStats(0.005f);
		}
	}

	FWorld::~FWorld()
	{
		if (IsValid())
		{
			FScopeLock Lock(&WorldRegistry::GetLock());
			b3DestroyWorld(Id);
		}
	}

	void FWorld::Step(const float TimeStep, const int32 SubSteps)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::Step);

		// A step finishes every task it starts.
		Tasks.Reset();
		b3World_Step(Id, TimeStep, SubSteps);
	}

	void* FWorld::EnqueueTask(b3TaskCallback* Task, void* TaskContext, void* UserContext, const char* Name)
	{
		FWorld* World = static_cast<FWorld*>(UserContext);

		if (World->Tasks.Num() == World->Tasks.Max())
		{
			Task(TaskContext);
			return nullptr;
		}

		// Not for threads that are busy-waiting on something else: they would be stuck here until the solver is done.
		return &World->Tasks.Add_GetRef(UE::Tasks::Launch(
			TEXT("PCGExBox3D"),
			[Task, TaskContext] { Task(TaskContext); },
			UE::Tasks::ETaskPriority::Inherit,
			UE::Tasks::EExtendedTaskPriority::None,
			UE::Tasks::ETaskFlags::DoNotRunInsideBusyWait));
	}

	void FWorld::FinishTask(void* UserTask, void* UserContext)
	{
		// Runs the task right here if no thread has started it yet.
		static_cast<UE::Tasks::FTask*>(UserTask)->Wait();
	}
}
