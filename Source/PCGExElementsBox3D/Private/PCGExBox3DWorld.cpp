// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "PCGExBox3DWorld.h"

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

	FWorld::FWorld(const b3WorldDef& InDef)
	{
		FScopeLock Lock(&WorldRegistry::GetLock());

		// Box3D asserts when its table is full, instead of failing.
		Id = b3GetWorldCount() < B3_MAX_WORLDS ? b3CreateWorld(&InDef) : b3_nullWorldId;
	}

	FWorld::~FWorld()
	{
		if (IsValid())
		{
			FScopeLock Lock(&WorldRegistry::GetLock());
			b3DestroyWorld(Id);
		}
	}
}
