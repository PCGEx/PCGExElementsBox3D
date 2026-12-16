// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DMeshLibrary.h"
#include "Core/PCGExBox3DSimulation.h"

class UBodySetup;
class UPCGBasePointData;
class UPCGCollisionWrapperData;
class UPCGDynamicMeshData;
class UPCGPrimitiveData;
class UPCGSurfaceData;
struct FPCGContext;
struct FPCGExContext;

namespace PCGExBox3D
{
	struct FGeometrySource;
	enum class ECollisionPreference : uint8;

	struct FColliderBakeSettings
	{
		/** Shape of point colliders that do not use a mesh. */
		EPCGExBox3DShape PointShape = EPCGExBox3DShape::Box;

		/** What becomes of a point collider that has no mesh, or a mesh without collision. */
		EPCGExBox3DFallback Fallback = EPCGExBox3DFallback::Bounds;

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

		/** Finds the mesh of each point collider. Call after Gather. */
		void ReadMeshes(FPCGExContext* InContext, const FMeshSelection& InSelection, PCGExCollections::FPickUnpacker* InUnpacker, FMeshLibrary& InOutLibrary);

		/**
		 * Decides where each surface is read: around InPointBounds, by InMargin plus the height points can fall from, since a
		 * pile spreads about as far as it drops. Call after Gather.
		 */
		void SetSurfaceAreas(const FBox& InPointBounds, double InMargin);

		/** Asks the surfaces to load what reading them needs. Wait on the returned tasks before Bake. */
		TArray<uint64> PrepareSurfaces(FPCGExContext* InContext) const;

		/** True where a surface exists but was not read, so nothing stops a body there. */
		bool IsOverUnreadSurface(const FVector& InLocation) const;

		/** Any thread, once InLibrary is built. Stops early when the context is cancelled. */
		void Bake(FPCGExContext* InContext, const FColliderBakeSettings& InSettings, const FMeshLibrary& InLibrary, FColliders& OutColliders) const;

	private:
		/** The collision of an asset, and the primitives that use it. */
		struct FAsset
		{
			TUniquePtr<FGeometrySource> Source;
			TArray<FTransform> Transforms;
		};

		/** An asset can be captured once per preference. */
		using FAssetKey = TPair<const UBodySetup*, ECollisionPreference>;

		struct FPoints
		{
			const UPCGBasePointData* Data = nullptr;

			/** In the mesh library, per point. Empty when points use their bounds. */
			TArray<int32> Meshes;

			/** Meshes indexes Assets instead: the points come with their own collision. */
			bool bUsesAssets = false;
		};

		struct FSurface
		{
			const UPCGSurfaceData* Data = nullptr;

			/** In world space. Only X and Y matter. */
			FBox Area = FBox(ForceInit);
		};

		/** INDEX_NONE if the asset has no collision. Game thread. */
		int32 CaptureAsset(const UBodySetup* InBodySetup, ECollisionPreference InPreference, TMap<FAssetKey, int32>& InOutCaptured);

		bool GatherPrimitive(const UPCGPrimitiveData* InData, TMap<FAssetKey, int32>& InOutCaptured);
		void GatherCollision(const UPCGCollisionWrapperData* InData, TMap<FAssetKey, int32>& InOutCaptured);

		TArray<FPoints> Points;
		TArray<FSurface> Surfaces;
		TArray<FAsset> Assets;
		TArray<FBoundsShape> Shapes;
		TArray<const UPCGDynamicMeshData*> DynamicMeshes;
	};
}
