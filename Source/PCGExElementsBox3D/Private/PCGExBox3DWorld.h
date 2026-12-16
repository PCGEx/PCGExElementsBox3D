// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"
#include "Tasks/Task.h"
#include "Templates/Function.h"

namespace PCGExBox3D
{
	/** Routes Box3D's memory and messages through Unreal. Call once, before creating any world. */
	void InstallHostCallbacks();

	/**
	 * Owns one Box3D world. Separate worlds can be filled, stepped and read on different threads at the same time.
	 * Box3D only allows B3_MAX_WORLDS at once: past that, the constructor waits for another world to go.
	 *
	 * With more than one worker in the definition, steps share their work through Unreal's tasks instead of Box3D's own
	 * threads. The calling thread counts as one, and can do all of the work alone, so a busy task graph only makes it slower.
	 * The number of workers never changes the result.
	 */
	class FWorld
	{
	public:
		/** Invalid only if it had to wait, and InGiveUp returned true meanwhile. */
		FWorld(const b3WorldDef& InDef, TFunctionRef<bool()> InGiveUp);
		~FWorld();

		FWorld(const FWorld&) = delete;
		FWorld& operator=(const FWorld&) = delete;

		bool IsValid() const { return B3_IS_NON_NULL(Id); }
		b3WorldId GetId() const { return Id; }

		/** Use this, not b3World_Step. */
		void Step(float TimeStep, int32 SubSteps);

	private:
		static void* EnqueueTask(b3TaskCallback* Task, void* TaskContext, void* UserContext, const char* Name);
		static void FinishTask(void* UserTask, void* UserContext);

		b3WorldId Id;

		/** Tasks of the current step. Only the stepping thread adds to it. */
		TArray<UE::Tasks::FTask> Tasks;
	};
}
