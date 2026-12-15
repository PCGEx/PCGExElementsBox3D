// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"

namespace PCGExBox3D
{
	/** Routes Box3D's memory and messages through Unreal. Call once, before creating any world. */
	void InstallHostCallbacks();

	/**
	 * Owns one Box3D world. Separate worlds can be filled, stepped and read on different threads at the same time.
	 * Box3D only allows B3_MAX_WORLDS at once: check IsValid.
	 */
	class FWorld
	{
	public:
		explicit FWorld(const b3WorldDef& InDef);
		~FWorld();

		FWorld(const FWorld&) = delete;
		FWorld& operator=(const FWorld&) = delete;

		bool IsValid() const { return B3_IS_NON_NULL(Id); }
		b3WorldId GetId() const { return Id; }

	private:
		b3WorldId Id;
	};
}
