// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DSimulation.h"

class UPCGBasePointData;
class UPCGPrimitiveData;
class UPCGSurfaceData;
struct FPCGContext;
struct FPCGExContext;

namespace PCGExBox3D
{
	struct FGeometrySource;

	struct FColliderBakeSettings
	{
		/** Shape of point colliders. */
		EPCGExBox3DShape PointShape = EPCGExBox3DShape::Box;

		/** Distance between two heights read from a surface. */
		double SurfaceResolution = 100;
	};

	/** The data of a Colliders pin, on its way to becoming FColliders. The context keeps the data alive. */
	class FColliderSources
	{
	public:
		FColliderSources();
		~FColliderSources();

		/** True if Gather has to run on the game thread: it reads components. */
		static bool NeedsGameThread(const FPCGContext* InContext, FName InPin);

		/** Sorts out the pin's data and copies what cannot be read later. Warns about data that cannot be a collider. */
		void Gather(FPCGExContext* InContext, FName InPin);

		/**
		 * Decides where each surface is read: around InPointBounds, by InMargin plus the height points can fall from, since a
		 * pile spreads about as far as it drops. Call after Gather.
		 */
		void SetSurfaceAreas(const FBox& InPointBounds, double InMargin);

		/** Asks the surfaces to load what reading them needs. Wait on the returned tasks before Bake. */
		TArray<uint64> PrepareSurfaces(FPCGExContext* InContext) const;

		/** True where a surface exists but was not read, so nothing stops a body there. */
		bool IsOverUnreadSurface(const FVector& InLocation) const;

		/** Any thread. Stops early when the context is cancelled. */
		void Bake(FPCGExContext* InContext, const FColliderBakeSettings& InSettings, FColliders& OutColliders) const;

	private:
		struct FPrimitive
		{
			TUniquePtr<FGeometrySource> Source;
			TArray<FTransform> Transforms;
		};

		struct FSurface
		{
			const UPCGSurfaceData* Data = nullptr;

			/** In world space. Only X and Y matter. */
			FBox Area = FBox(ForceInit);
		};

		bool GatherPrimitive(const UPCGPrimitiveData* InData, TMap<const UObject*, int32>& InOutCaptured);

		TArray<const UPCGBasePointData*> Points;
		TArray<FSurface> Surfaces;
		TArray<FPrimitive> Primitives;
	};
}
