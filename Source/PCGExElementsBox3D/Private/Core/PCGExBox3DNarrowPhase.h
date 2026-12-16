// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Box3D/Box3DLibrary.h"
#include "Core/PCGExBox3DGeometry.h"

// How deep shapes are inside each other, without a world. In Box3D units, like everything private. Box3D's own overlap and contact
// functions are not used: b3OverlapCompound misses compounds away from the origin, and the b3Collide functions miss some deep overlaps.
namespace PCGExBox3D
{
	/** A convex shape: a hull, or one or two points with a radius. */
	struct FConvex
	{
		/** Null for round shapes. */
		const b3HullData* Hull = nullptr;

		/** Round shapes only. */
		b3Vec3 Points[2] = {};
		int32 NumPoints = 0;
		float Radius = 0;

		FConvex() = default;
		explicit FConvex(const b3HullData& InHull);
		explicit FConvex(const b3Sphere& InSphere);
		explicit FConvex(const b3Capsule& InCapsule);

		/** Without the radius. */
		b3ShapeProxy GetCore() const;

		b3AABB GetBounds(const b3Transform& InTransform) const;
	};

	/** Gathers the convex shapes of a point, which triangles never are. The store must outlive the shapes. */
	class FConvexSink final : public IShapeSink
	{
	public:
		FConvexSink(TArray<FConvex>& OutShapes, FHullStore& InStore)
			: Shapes(OutShapes), Store(InStore)
		{
		}

		virtual void Add(const b3HullData& InHull) override;
		virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) override;
		virtual void Add(const b3Sphere& InSphere) override;
		virtual void Add(const b3Capsule& InCapsule) override;

		virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) override
		{
		}

		virtual void Add(const b3HeightFieldData& InHeightField) override
		{
		}

	private:
		TArray<FConvex>& Shapes;
		FHullStore& Store;
	};

	/**
	 * The shortest distance that takes the shapes apart. Zero or less when they do not overlap. Once deeper than InEnough, any value above
	 * it can be returned.
	 */
	float GetDepth(const FConvex& A, const FConvex& B, const b3Transform& BToA, float InEnough = MAX_flt);

	/**
	 * Same against the triangles that a geometry sends to it. A triangle is solid behind, so the way out is never through it. The deepest
	 * one counts. With bCountEnclosed, a shape that crosses none of a mesh is inside when the first triangle straight above shows its
	 * back, and the depth is then how far up it is.
	 */
	class FTriangleDepth final : public IShapeSink
	{
	public:
		FTriangleDepth(const FConvex& InShape, const b3Transform& InShapeToTriangles, const b3Vec3& InUp, bool bInCountEnclosed, float InEnough);

		float GetDepth() const { return Depth; }

		virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) override;
		virtual void Add(const b3HeightFieldData& InHeightField) override;

		virtual void Add(const b3HullData& InHull) override
		{
		}

		virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) override
		{
		}

		virtual void Add(const b3Sphere& InSphere) override
		{
		}

		virtual void Add(const b3Capsule& InCapsule) override
		{
		}

	private:
		/** The nearest triangle above a point. */
		struct FRay
		{
			b3Vec3 Start = b3Vec3_zero;
			b3Vec3 Direction = b3Vec3_zero;
			float Distance = MAX_flt;
			bool bShowsBack = false;
		};

		static bool OnTriangle(b3Vec3 A, b3Vec3 B, b3Vec3 C, int TriangleIndex, void* InContext);
		static bool OnRayTriangle(b3Vec3 A, b3Vec3 B, b3Vec3 C, int TriangleIndex, void* InContext);

		/** InUp is an axis of the triangles. Calls InQuery with the bounds of the ray. */
		void AddEnclosed(const b3Vec3& InUp, const b3AABB& InTriangleBounds, TFunctionRef<void(const b3AABB&, FRay&)> InQuery);

		const FConvex& Shape;
		const b3Transform ShapeToTriangles;
		const b3Transform TrianglesToShape;
		const b3Vec3 Up;
		const bool bCountEnclosed;
		const float Enough;

		/** In the space of the triangles. */
		const b3AABB Bounds;
		const float Size;

		float Depth = 0;

		/** Touches a triangle of the mesh at hand, however little. */
		bool bCrosses = false;
	};
}
