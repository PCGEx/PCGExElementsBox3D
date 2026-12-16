// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"
#include "Core/PCGExBox3DShapes.h"

namespace PCGExBox3D
{
	struct FConvex;

	/**
	 * Colliders ready to be added to any number of worlds. Immutable, so any thread can use it.
	 * Everything convex goes into a few Box3D compounds, which worlds share: adding thousands of colliders costs next to nothing.
	 * Triangles have their own data, and are cheap to add already.
	 */
	class FBakedColliders
	{
	public:
		explicit FBakedColliders(const FColliders& InColliders);
		~FBakedColliders();

		FBakedColliders(const FBakedColliders&) = delete;
		FBakedColliders& operator=(const FBakedColliders&) = delete;

		/** The colliders must outlive the world. */
		void AddTo(b3WorldId WorldId) const;

		/** How many AddTo creates. */
		int32 GetNumBodies() const { return Compounds.Num() + Triangles.Num(); }

		/**
		 * How deep shapes are inside the colliders, without a world. 0 when they do not overlap. Stops as soon as it finds more than
		 * InEnough. bInCountEnclosed also counts what is fully inside a mesh or below a surface: see FTriangleDepth.
		 */
		float GetDepth(TConstArrayView<FConvex> InShapes, const b3WorldTransform& InTransform, bool bInCountEnclosed, float InEnough) const;

	private:
		struct FCompound
		{
			b3CompoundData* Data = nullptr;
			b3Pos Origin = b3Pos_zero;
		};

		TArray<FCompound> Compounds;

		/** Placements whose geometry has triangles. The rest of it is in the compounds. */
		TArray<FColliders::FPlacement> Triangles;

		/** Of Triangles, without the height fields: these are few, and what they enclose can be far from them. */
		b3DynamicTree MeshTree;
		TArray<int32> HeightFields;

		static b3WorldTransform GetTrianglesTransform(const FColliders::FPlacement& InPlacement);

		b3SurfaceMaterial Material;
	};
}
