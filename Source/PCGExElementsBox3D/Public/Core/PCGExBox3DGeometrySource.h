// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Chaos/TriangleMeshImplicitObject.h"
#include "Templates/Function.h"

class UBodySetup;
class UDynamicMesh;
class UPrimitiveComponent;

namespace PCGExBox3D
{
	class FGeometry;

	/** Which collision of an asset to use. Each falls back to the other kind when the asset only has that one. */
	enum class ECollisionPreference : uint8
	{
		/** Simple, except for an asset that uses its complex collision as simple. */
		Simple,

		Complex,

		/** For moving bodies. Always simple if there is any: Box3D cannot move triangle meshes, so they are wrapped in a hull. */
		Moving,
	};

	/** Collision copied out of its source, so the geometry can be built on another thread. Unscaled, in centimeters. */
	struct FGeometrySource
	{
		struct FSphere
		{
			FVector Center = FVector::ZeroVector;
			double Radius = 0;
		};

		struct FCapsule
		{
			FVector A = FVector::ZeroVector;
			FVector B = FVector::ZeroVector;
			double Radius = 0;
		};

		TArray<TArray<FVector>> Hulls;
		TArray<FSphere> Spheres;
		TArray<FCapsule> Capsules;
		TArray<Chaos::FTriangleMeshImplicitObjectPtr> Meshes;

		/** Triangles that do not come from an asset. They face the same way as in a FDynamicMesh3. */
		struct FTriangles
		{
			TArray<FVector> Vertices;

			/** Three per triangle. */
			TArray<int32> Indices;
		};

		TArray<FTriangles> Triangles;

		/** Wrap Meshes and Triangles in one convex hull each instead of using their triangles. */
		bool bWrapMeshes = false;

		/** False if the asset has no collision at all. Game thread, unless nothing else can touch the asset. */
		PCGEXELEMENTSBOX3D_API bool Capture(const UBodySetup* InBodySetup, ECollisionPreference InPreference = ECollisionPreference::Simple);

		/** Same for a component, unscaled like the asset it uses. A dynamic mesh without any collision uses its own triangles. Game thread. */
		PCGEXELEMENTSBOX3D_API bool Capture(UPrimitiveComponent* InComponent, ECollisionPreference InPreference = ECollisionPreference::Simple);

		/** Adds the triangles, moved by InOffset. False if there are none. */
		PCGEXELEMENTSBOX3D_API bool AppendDynamicMesh(const UDynamicMesh* InMesh, const FVector& InOffset = FVector::ZeroVector);

		/**
		 * Adds everything in InOther, taken from the space of InFrom to the space of InTo, both placed in the same world. Meshes to
		 * wrap are wrapped one by one.
		 */
		PCGEXELEMENTSBOX3D_API void Append(const FGeometrySource& InOther, const FTransform& InFrom = FTransform::Identity, const FTransform& InTo = FTransform::Identity);

		/** Wraps each mesh in its own hull, for moving bodies. */
		PCGEXELEMENTSBOX3D_API void WrapMeshes();

		PCGEXELEMENTSBOX3D_API bool IsEmpty() const;
	};

	/** Calls InCallback with the placement of the component in the world, or of each of its instances. Game thread. */
	void ForEachPlacement(const UPrimitiveComponent* InComponent, TFunctionRef<void(const FTransform&)> InCallback);

	/** A regular grid of heights. Node (0, 0) at height 0 is at the origin, and heights go along Z. Node (X, Y) is at Heights[Y * Num.X + X]. */
	struct FHeightGrid
	{
		FIntPoint Num = FIntPoint::ZeroValue;
		FVector2D Step = FVector2D::ZeroVector;

		TArray<float> Heights;

		/** 0 for a node without a height. Every cell it touches becomes a hole. */
		TArray<uint8> Valid;
	};

	/** Builds geometry for FColliders::Placements. Any thread. Null when nothing usable is left, for example if every triangle is degenerate. */
	PCGEXELEMENTSBOX3D_API TSharedPtr<const FGeometry> MakeGeometry(const FGeometrySource& InSource);

	/** Null without a single complete cell. The scale of its placement is ignored. */
	PCGEXELEMENTSBOX3D_API TSharedPtr<const FGeometry> MakeGeometry(const FHeightGrid& InGrid);
}
