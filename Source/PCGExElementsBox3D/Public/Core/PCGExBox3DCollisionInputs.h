// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DColliderSources.h"
#include "Core/PCGExBox3DShapes.h"
#include "Templates/Function.h"

struct FPCGContext;
struct FPCGExBox3DCollisionDetails;
struct FPCGExBox3DSurfaceDetails;
struct FPCGExContext;

namespace PCGExData
{
	class FPointIOCollection;
}

namespace PCGExBox3D
{
	class FCollisionResolver;

	/**
	 * The collision of the points and colliders of a node, from its pins to something Box3D can use.
	 * In the order of a node's life: Boot, AddAssetDependencies, Finish, PrepareSurfaces, Bake, then Get and GetColliders.
	 */
	class FCollisionInputs
	{
	public:
		/** The details belong to the settings of the node, and must outlive this. */
		FCollisionInputs(FPCGExContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, const FPCGExBox3DSurfaceDetails& InSurfaces);
		~FCollisionInputs();

		/** True if the preparation has to run on the game thread. */
		static bool NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, FName InPointsPin);

		/** Reads the pins. bInPointsFall says whether surfaces are needed around the points, and not only where they are. */
		void Boot(const PCGExData::FPointIOCollection& InPoints, bool bInPointsFall);

		void AddAssetDependencies() const;
		void Finish();

		/** Tasks to wait on before Bake. */
		TArray<uint64> PrepareSurfaces() const;

		/** Builds everything. Any thread, once. */
		void Bake(double InFriction = 0.6, double InRestitution = 0);

		/** Null until Bake. */
		const FBakedColliders* GetColliders() const { return Colliders.Get(); }

		/**
		 * Gives collision to the points of one of the inputs given to Boot: InGetPoint returns where to write it, for each point. Points that
		 * are left out are disabled. After Bake.
		 */
		void Get(int32 InIOIndex, TFunctionRef<FPlacedCollision&(int32)> InGetPoint) const;

		/** For each point of the input, the type of the source its collision comes from. */
		TArray<FName> GetSourceNames(int32 InIOIndex) const;

		const FColliderSources& GetColliderSources() const { return ColliderSources; }

	private:
		FPCGExContext* Context = nullptr;
		const FPCGExBox3DCollisionDetails& Collision;
		const FPCGExBox3DSurfaceDetails& Surfaces;

		FColliderSources ColliderSources;
		TUniquePtr<FCollisionResolver> Resolver;

		/** In the resolver, per input. */
		TArray<int32> ResolvedInputs;

		TSharedPtr<const FBakedColliders> Colliders;
	};
}
