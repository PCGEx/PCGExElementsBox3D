// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"

namespace PCGExBox3D
{
	class FBakedColliders;
	class FGeometry;

	/** How a shape fills bounds. */
	enum class EShape : uint8
	{
		Box,

		/** Centered in the bounds. Its radius is their largest half-size. */
		Sphere,

		/** Along the longest axis of the bounds. Its radius is the larger half-size of the other two axes. */
		Capsule,
	};

	/** A shape fitted to bounds, placed in the world. Unreal units and axes, like everything in this header. */
	struct FBoundsShape
	{
		FVector Location = FVector::ZeroVector;
		FQuat Rotation = FQuat::Identity;

		EShape Shape = EShape::Box;

		/** Local bounds, with the scale already applied. */
		FVector Center = FVector::ZeroVector;
		FVector HalfSize = FVector::OneVector;

		/** Takes the placement and the scaled bounds from a point. */
		PCGEXELEMENTSBOX3D_API void Set(const FTransform& InTransform, const FVector& InBoundsMin, const FVector& InBoundsMax);

		/** False if any value is not a number or is out of reach of any simulation, or the rotation cannot be normalized. */
		PCGEXELEMENTSBOX3D_API bool IsValid() const;
	};

	/** The collision of a point, placed in the world: a geometry if it has one, else a shape fitted to its bounds. */
	struct FPlacedCollision : FBoundsShape
	{
		/** Replaces the bounds when set. Must come from FGeometrySource::Capture with ECollisionPreference::Moving. */
		TSharedPtr<const FGeometry> Geometry;

		/** Applied to Geometry only. */
		FVector Scale = FVector::OneVector;

		/** When false, the point is left out. */
		bool bEnabled = true;

		PCGEXELEMENTSBOX3D_API bool IsValid() const;
	};

	/** Everything the bodies can hit. It never moves. */
	struct FColliders
	{
		struct FPlacement
		{
			TSharedPtr<const FGeometry> Geometry;
			FTransform Transform = FTransform::Identity;
		};

		TArray<FBoundsShape> Shapes;
		TArray<FPlacement> Placements;

		double Friction = 0.6;
		double Restitution = 0;
	};

	/** Prepares colliders for any number of simulations, which can run at the same time. Any thread. */
	PCGEXELEMENTSBOX3D_API TSharedRef<const FBakedColliders> BakeColliders(const FColliders& InColliders);
}
