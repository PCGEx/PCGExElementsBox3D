// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Chaos/TriangleMeshImplicitObject.h"

class UBodySetup;

namespace PCGExBox3D
{
	class FGeometry;

	/** Collision copied out of a UBodySetup, so the geometry can be built on another thread. Unscaled, in centimeters. */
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

		/** Wrap Meshes in one convex hull instead of using their triangles. */
		bool bWrapMeshes = false;

		/**
		 * Takes the simple collision, or the triangle mesh if there is none or if the asset uses its complex collision as
		 * simple. False if there is neither. Game thread, unless nothing else can touch the asset.
		 *
		 * Box3D cannot move triangle meshes: with bInMoving, simple collision always wins, and a mesh that has none is wrapped.
		 */
		PCGEXELEMENTSBOX3D_API bool Capture(const UBodySetup* InBodySetup, bool bInMoving = false);
	};

	/** A regular grid of heights. Node (X, Y) is at Heights[Y * Num.X + X]. */
	struct FHeightGrid
	{
		FIntPoint Num = FIntPoint::ZeroValue;
		FVector2D Step = FVector2D::ZeroVector;

		/** World placement of node (0, 0) at height 0. Heights go along its Z. Scale is ignored. */
		FTransform Transform = FTransform::Identity;

		TArray<float> Heights;

		/** 0 for a node without a height. Every cell it touches becomes a hole. */
		TArray<uint8> Valid;
	};

	/** Builds geometry for FColliders::Placements. Any thread. Null when nothing usable is left, for example if every triangle is degenerate. */
	PCGEXELEMENTSBOX3D_API TSharedPtr<const FGeometry> MakeGeometry(const FGeometrySource& InSource);

	/** Place it with InGrid.Transform. Null without a single complete cell. */
	PCGEXELEMENTSBOX3D_API TSharedPtr<const FGeometry> MakeGeometry(const FHeightGrid& InGrid);
}
