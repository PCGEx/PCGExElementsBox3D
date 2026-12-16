// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"
#include "Core/PCGExBox3DGeometrySource.h"

namespace PCGExBox3D
{
	/** Box3D shapes ready to be added to any number of static bodies. Immutable, so any thread and any world can use it. */
	class FGeometry
	{
	public:
		~FGeometry();

		FGeometry(const FGeometry&) = delete;
		FGeometry& operator=(const FGeometry&) = delete;

		/** See MakeGeometry. */
		static TSharedPtr<const FGeometry> Make(const FGeometrySource& InSource);
		static TSharedPtr<const FGeometry> Make(const FHeightGrid& InGrid);

		/** The scale must pass HasVolume: Box3D turns a flattened axis into a thin one instead of refusing it. */
		void AddTo(b3BodyId BodyId, const b3ShapeDef& Def, const FVector& Scale) const;

		/** Whether geometry placed with this scale still has a volume to collide with. */
		static bool HasVolume(const FVector& Scale) { return Scale.GetAbsMin() > UE_KINDA_SMALL_NUMBER; }

		/** Extra rotation between the placement's axes and the shapes'. */
		b3Quat GetLocalRotation() const;

	private:
		FGeometry() = default;
		bool IsEmpty() const;

		TArray<b3HullData*> Hulls;
		TArray<FGeometrySource::FSphere> Spheres;
		TArray<FGeometrySource::FCapsule> Capsules;
		TArray<b3MeshData*> Meshes;
		b3HeightFieldData* HeightField = nullptr;
	};

	/** Box3D's own collision tolerance, in centimeters: thinner shapes are not reliable. */
	constexpr double MinHalfSize = 0.5;

	/** Both take scaled, body-local values in centimeters. A capsule too short for Box3D becomes a sphere. */
	void AddSphere(b3BodyId BodyId, const b3ShapeDef& Def, const FVector& Center, double Radius);
	void AddCapsule(b3BodyId BodyId, const b3ShapeDef& Def, const FVector& A, const FVector& B, double Radius);
}
