// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"
#include "Core/PCGExBox3DGeometrySource.h"
#include "Core/PCGExBox3DShapes.h"

namespace PCGExBox3D
{
	/** Where shapes go. They are copied, except for triangles, which must outlive whatever uses them. */
	class IShapeSink
	{
	public:
		virtual ~IShapeSink() = default;

		virtual void Add(const b3HullData& InHull) = 0;
		virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) = 0;
		virtual void Add(const b3Sphere& InSphere) = 0;
		virtual void Add(const b3Capsule& InCapsule) = 0;
		virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) = 0;
		virtual void Add(const b3HeightFieldData& InHeightField) = 0;
	};

	/** Adds shapes to a body. */
	class FBodySink final : public IShapeSink
	{
	public:
		FBodySink(const b3BodyId InBodyId, const b3ShapeDef& InDef)
			: BodyId(InBodyId), Def(InDef)
		{
		}

		virtual void Add(const b3HullData& InHull) override;
		virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) override;
		virtual void Add(const b3Sphere& InSphere) override;
		virtual void Add(const b3Capsule& InCapsule) override;
		virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) override;
		virtual void Add(const b3HeightFieldData& InHeightField) override;

	private:
		const b3BodyId BodyId;
		const b3ShapeDef& Def;
	};

	/** Owns hulls, and shares those that come from the same hull with the same scale. */
	class FHullStore
	{
	public:
		FHullStore() = default;
		~FHullStore();

		FHullStore(const FHullStore&) = delete;
		FHullStore& operator=(const FHullStore&) = delete;

		/** A copy. */
		const b3HullData* Add(const b3HullData& InHull);

		/** Null when the scale is too extreme for the hull. InHull must outlive the store. */
		const b3HullData* AddScaled(const b3HullData& InHull, const b3Vec3& InScale);

	private:
		using FScaledHull = TPair<const b3HullData*, FVector3f>;

		TArray<b3HullData*> Hulls;
		TMap<FScaledHull, b3HullData*> ScaledHulls;
	};

	/** Box3D shapes ready to be added to any number of bodies. Immutable, so any thread and any world can use it. */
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
		void AddTo(IShapeSink& OutSink, const FVector& Scale) const;

		/** Only the meshes and the height field. */
		void AddTrianglesTo(IShapeSink& OutSink, const FVector& Scale) const;

		bool HasTriangles() const { return !Meshes.IsEmpty() || HeightField; }
		bool HasHeightField() const { return HeightField != nullptr; }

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

	/** No value goes past this, whatever its unit. It comes from lengths in centimeters: Box3D considers positions broken from there on. */
	constexpr double MaxValue = 1.0e11;

	/** False for anything that is not a number, too. */
	FORCEINLINE bool IsWithinReach(const FVector& V)
	{
		return !V.ContainsNaN() && V.GetAbsMax() <= MaxValue;
	}

	/** Box3D's own collision tolerance, in centimeters: thinner shapes are not reliable. */
	constexpr double MinHalfSize = 0.5;

	/** Both take scaled, body-local values in centimeters. A capsule too short for Box3D becomes a sphere. */
	void AddSphere(IShapeSink& OutSink, const FVector& Center, double Radius);
	void AddCapsule(IShapeSink& OutSink, const FVector& A, const FVector& B, double Radius);

	/** Fills the bounds. Their placement is up to the body. */
	void AddBounds(IShapeSink& OutSink, const FBoundsShape& InShape);
}
