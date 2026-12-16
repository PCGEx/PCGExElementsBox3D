// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"

// Unreal is left-handed in centimeters, Box3D right-handed in meters. Negating Y converts positions and directions.
// Rotations and angular velocities are pseudovectors: under that mirror, X and Z change sign instead.
namespace PCGExBox3D::Convert
{
	constexpr double ToMeters = 0.01;
	constexpr double ToCentimeters = 100.0;

	FORCEINLINE b3Pos Position(const FVector& V)
	{
		return b3Pos{V.X * ToMeters, -V.Y * ToMeters, V.Z * ToMeters};
	}

	FORCEINLINE FVector Position(const b3Pos& V)
	{
		return FVector(V.x * ToCentimeters, -V.y * ToCentimeters, V.z * ToCentimeters);
	}

	/** Local offset, velocity or acceleration. */
	FORCEINLINE b3Vec3 Vector(const FVector& V)
	{
		return b3Vec3{static_cast<float>(V.X * ToMeters), static_cast<float>(-V.Y * ToMeters), static_cast<float>(V.Z * ToMeters)};
	}

	FORCEINLINE FVector Vector(const b3Vec3& V)
	{
		return FVector(V.x * ToCentimeters, -V.y * ToCentimeters, V.z * ToCentimeters);
	}

	/** In must be normalized. */
	FORCEINLINE b3Quat Rotation(const FQuat& Q)
	{
		return b3Quat{{static_cast<float>(-Q.X), static_cast<float>(Q.Y), static_cast<float>(-Q.Z)}, static_cast<float>(Q.W)};
	}

	FORCEINLINE FQuat Rotation(const b3Quat& Q)
	{
		return FQuat(-Q.v.x, Q.v.y, -Q.v.z, Q.s).GetNormalized();
	}

	/** Degrees per second to radians per second. */
	FORCEINLINE b3Vec3 AngularVelocity(const FVector& V)
	{
		return b3Vec3{
			static_cast<float>(FMath::DegreesToRadians(-V.X)),
			static_cast<float>(FMath::DegreesToRadians(V.Y)),
			static_cast<float>(FMath::DegreesToRadians(-V.Z))};
	}

	/** Radians per second to degrees per second. */
	FORCEINLINE FVector AngularVelocity(const b3Vec3& V)
	{
		return FVector(FMath::RadiansToDegrees<double>(-V.x), FMath::RadiansToDegrees<double>(V.y), FMath::RadiansToDegrees<double>(-V.z));
	}
}
