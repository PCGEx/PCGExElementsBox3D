// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DShapes.h"

#include "Core/PCGExBox3DGeometry.h"

namespace PCGExBox3D
{
	void FBoundsShape::Set(const FTransform& InTransform, const FVector& InBoundsMin, const FVector& InBoundsMax)
	{
		const FVector Scale = InTransform.GetScale3D();
		Location = InTransform.GetLocation();
		Rotation = InTransform.GetRotation();
		Center = (InBoundsMin + InBoundsMax) * 0.5 * Scale;
		HalfSize = ((InBoundsMax - InBoundsMin) * 0.5 * Scale).GetAbs();
	}

	bool FBoundsShape::IsValid() const
	{
		return IsWithinReach(Location) && IsWithinReach(Center) && IsWithinReach(HalfSize)
			&& !Rotation.ContainsNaN() && Rotation.SizeSquared() > UE_SMALL_NUMBER && FMath::IsFinite(Rotation.SizeSquared());
	}

	bool FPlacedCollision::IsValid() const
	{
		return FBoundsShape::IsValid() && IsWithinReach(Scale);
	}
}
