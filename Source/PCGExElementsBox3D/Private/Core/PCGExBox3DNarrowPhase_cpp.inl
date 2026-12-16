// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DNarrowPhase.h"

namespace PCGExBox3D
{
	namespace NarrowPhase
	{
		// How far from zero the dot product of two perpendicular directions can be.
		constexpr float PerpendicularTolerance = 1.0e-4f;

		// Same limit as Box3D: the cross product of edges that are nearly parallel is noise.
		constexpr float ParallelToleranceSquared = 0.005f * 0.005f;

		// A ray must not slip between two triangles.
		constexpr float SeamTolerance = 1.0e-5f;

		// Relative error of a few operations on floats.
		constexpr float RoundingTolerance = 1.0e-6f;

		/** Lowest value of the points along a direction. */
		float GetLowest(const b3ShapeProxy& InPoints, const b3Vec3& InDirection)
		{
			float Lowest = MAX_flt;
			for (int32 i = 0; i < InPoints.count; i++)
			{
				Lowest = b3MinFloat(Lowest, b3Dot(InDirection, InPoints.points[i]));
			}
			return Lowest;
		}

		/** Ignores the radii. */
		float GetDistance(const b3ShapeProxy& A, const b3ShapeProxy& B, const b3Transform& BToA)
		{
			b3DistanceInput Input = {};
			Input.proxyA = A;
			Input.proxyB = B;
			Input.transform = BToA;
			Input.useRadii = false;
			b3SimplexCache Cache = {};
			return b3ShapeDistance(&Input, &Cache, nullptr, 0).distance;
		}

		/** Largest separation along the faces of A. */
		float GetFaceSeparation(const b3HullData& A, const b3ShapeProxy& B, const b3Transform& BToA)
		{
			const b3Plane* Planes = b3GetHullPlanes(&A);
			float Separation = -MAX_flt;
			for (int32 i = 0; i < A.faceCount; i++)
			{
				const float Offset = b3Dot(Planes[i].normal, BToA.p) - Planes[i].offset;
				Separation = b3MaxFloat(Separation, GetLowest(B, b3InvRotateVector(BToA.q, Planes[i].normal)) + Offset);
			}
			return Separation;
		}

		/**
		 * Where the axis between an edge of a hull and a direction is, along the arc between the normals of the edge. False when the arc
		 * does not cross the plane that is perpendicular to the direction.
		 */
		bool GetEdgeAxis(const b3Vec3& InNormalA, const b3Vec3& InNormalB, const b3Vec3& InDirection, b3Vec3& OutAxis)
		{
			const float A = b3Dot(InNormalA, InDirection);
			const float B = b3Dot(InNormalB, InDirection);
			if (A * B >= 0 || b3MaxFloat(A * A, B * B) < ParallelToleranceSquared * b3LengthSquared(InDirection))
			{
				return false;
			}
			OutAxis = b3Normalize(b3Lerp(InNormalA, InNormalB, A / (A - B)));
			return true;
		}

		/** Largest separation over every face of both hulls, and every pair of edges that makes a face of their Minkowski difference. */
		float GetHullSeparation(const b3HullData& A, const b3HullData& B, const b3Transform& BToA)
		{
			float Separation = b3MaxFloat(
				GetFaceSeparation(A, {b3GetHullPoints(&B), B.vertexCount, 0}, BToA),
				GetFaceSeparation(B, {b3GetHullPoints(&A), A.vertexCount, 0}, b3InvertTransform(BToA)));
			if (Separation > 0)
			{
				return Separation;
			}

			const b3HullHalfEdge* EdgesA = b3GetHullEdges(&A);
			const b3HullHalfEdge* EdgesB = b3GetHullEdges(&B);
			const b3Vec3* PointsA = b3GetHullPoints(&A);
			const b3Vec3* PointsB = b3GetHullPoints(&B);
			const b3Plane* PlanesA = b3GetHullPlanes(&A);
			const b3Plane* PlanesB = b3GetHullPlanes(&B);

			// The two halves of an edge follow each other.
			for (int32 i = 0; i < B.edgeCount; i += 2)
			{
				const b3Vec3 PointB = b3TransformPoint(BToA, PointsB[EdgesB[i].origin]);
				const b3Vec3 EdgeB = b3Sub(b3TransformPoint(BToA, PointsB[EdgesB[i + 1].origin]), PointB);
				const b3Vec3 NormalB1 = b3RotateVector(BToA.q, PlanesB[EdgesB[i].face].normal);
				const b3Vec3 NormalB2 = b3RotateVector(BToA.q, PlanesB[EdgesB[i + 1].face].normal);

				for (int32 k = 0; k < A.edgeCount; k += 2)
				{
					const b3Vec3 PointA = PointsA[EdgesA[k].origin];
					const b3Vec3 EdgeA = b3Sub(PointsA[EdgesA[k + 1].origin], PointA);

					// Edges only make a face if the arcs between the normals on each side of them cross.
					const float B1 = b3Dot(NormalB1, EdgeA);
					const float B2 = b3Dot(NormalB2, EdgeA);
					const float A1 = b3Dot(PlanesA[EdgesA[k].face].normal, EdgeB);
					const float A2 = b3Dot(PlanesA[EdgesA[k + 1].face].normal, EdgeB);
					b3Vec3 Axis;
					if (B1 * B2 < 0 && A1 * A2 < 0 && B1 * A2 < 0 && GetEdgeAxis(NormalB1, NormalB2, EdgeA, Axis))
					{
						// The axis points out of B.
						Separation = b3MaxFloat(Separation, b3Dot(Axis, b3Sub(PointA, PointB)));
					}
				}
			}
			return Separation;
		}

		/** Same between a hull and a segment, or a single point. */
		float GetSegmentSeparation(const b3HullData& InHull, const b3ShapeProxy& InSegment, const b3Transform& InSegmentToHull)
		{
			float Separation = GetFaceSeparation(InHull, InSegment, InSegmentToHull);
			if (InSegment.count < 2)
			{
				return Separation;
			}

			const b3HullHalfEdge* Edges = b3GetHullEdges(&InHull);
			const b3Vec3* Points = b3GetHullPoints(&InHull);
			const b3Plane* Planes = b3GetHullPlanes(&InHull);
			const b3Vec3 Start = b3TransformPoint(InSegmentToHull, InSegment.points[0]);
			const b3Vec3 Segment = b3Sub(b3TransformPoint(InSegmentToHull, InSegment.points[1]), Start);
			for (int32 i = 0; i < InHull.edgeCount; i += 2)
			{
				b3Vec3 Axis;
				if (GetEdgeAxis(Planes[Edges[i].face].normal, Planes[Edges[i + 1].face].normal, Segment, Axis))
				{
					Separation = b3MaxFloat(Separation, b3Dot(Axis, b3Sub(Start, Points[Edges[i].origin])));
				}
			}
			return Separation;
		}

		/**
		 * Same between the core of a shape and a triangle that goes on forever behind itself. InEdges are its three edges, then its normal,
		 * which is also the direction of the edges that leave from its corners.
		 */
		float GetTriangleSeparation(const FConvex& InShape, const b3Vec3 (&InVertices)[3], const b3Vec3 (&InEdges)[4])
		{
			const b3ShapeProxy Core = InShape.GetCore();
			const b3ShapeProxy Triangle = {InVertices, 3, 0};
			const b3Vec3 Normal = InEdges[3];

			float Separation = GetLowest(Core, Normal) - b3Dot(Normal, InVertices[0]);
			for (int32 i = 0; i < 3; i++)
			{
				const b3Vec3 Side = b3Normalize(b3Cross(InEdges[i], Normal));
				Separation = b3MaxFloat(Separation, GetLowest(Core, Side) - b3Dot(Side, InVertices[i]));
			}

			if (InShape.Hull)
			{
				const b3HullData& Hull = *InShape.Hull;
				const b3HullHalfEdge* Edges = b3GetHullEdges(&Hull);
				const b3Vec3* Points = b3GetHullPoints(&Hull);
				const b3Plane* Planes = b3GetHullPlanes(&Hull);

				// Leaving along a direction that points to the front would push the shape through the triangle.
				for (int32 i = 0; i < Hull.faceCount; i++)
				{
					if (b3Dot(Planes[i].normal, Normal) <= PerpendicularTolerance)
					{
						Separation = b3MaxFloat(Separation, GetLowest(Triangle, Planes[i].normal) - Planes[i].offset);
					}
				}
				for (int32 i = 0; i < Hull.edgeCount; i += 2)
				{
					const b3Vec3 Normal1 = Planes[Edges[i].face].normal;
					const b3Vec3 Normal2 = Planes[Edges[i + 1].face].normal;
					if (b3Dot(Normal1, Normal) > 0 && b3Dot(Normal2, Normal) > 0)
					{
						continue;
					}
					for (const b3Vec3& Edge : InEdges)
					{
						b3Vec3 Axis;
						if (GetEdgeAxis(Normal1, Normal2, Edge, Axis) && b3Dot(Axis, Normal) <= PerpendicularTolerance)
						{
							Separation = b3MaxFloat(Separation, GetLowest(Triangle, Axis) - b3Dot(Axis, Points[Edges[i].origin]));
						}
					}
				}
			}
			else if (InShape.NumPoints == 2)
			{
				const b3Vec3 Segment = b3Sub(InShape.Points[1], InShape.Points[0]);
				for (const b3Vec3& Edge : InEdges)
				{
					const b3Vec3 Cross = b3Cross(Segment, Edge);
					if (b3LengthSquared(Cross) <= ParallelToleranceSquared * b3LengthSquared(Segment) * b3LengthSquared(Edge))
					{
						continue;
					}
					const b3Vec3 Axis = b3Normalize(Cross);
					for (const b3Vec3& Direction : {Axis, b3Neg(Axis)})
					{
						if (b3Dot(Direction, Normal) <= PerpendicularTolerance)
						{
							Separation = b3MaxFloat(Separation, GetLowest(Triangle, Direction) - b3Dot(Direction, InShape.Points[0]));
						}
					}
				}
			}
			return Separation;
		}

		/** InVertices are in the space of the shape. False if it does not even touch the triangle. InSize is at least the radius of the shape. */
		bool GetTriangleDepth(const FConvex& InShape, const b3Vec3 (&InVertices)[3], const float InSize, float& OutDepth)
		{
			const b3Vec3 Edge1 = b3Sub(InVertices[1], InVertices[0]);
			const b3Vec3 Edge2 = b3Sub(InVertices[2], InVertices[1]);
			const b3Vec3 Cross = b3Cross(Edge1, Edge2);
			const float DoubleArea = b3Length(Cross);
			if (DoubleArea < 1.0e-10f)
			{
				return false;
			}
			const b3Vec3 Normal = b3MulSV(1.0f / DoubleArea, Cross);

			const b3ShapeProxy Core = InShape.GetCore();
			if (GetDistance(Core, {InVertices, 3, 0}, b3Transform_identity) >= b3MaxFloat(InShape.Radius, B3_OVERLAP_SLOP))
			{
				return false;
			}

			if (!InShape.Hull)
			{
				// Deep enough behind the triangle for the far end never to matter.
				const b3Vec3 Back = b3MulSV(-4.0f * InSize - 1.0f, Normal);
				const b3Vec3 Solid[6] = {
					InVertices[0], InVertices[1], InVertices[2],
					b3Add(InVertices[0], Back), b3Add(InVertices[1], Back), b3Add(InVertices[2], Back)};
				if (const float Distance = GetDistance(Core, {Solid, 6, 0}, b3Transform_identity); Distance > B3_OVERLAP_SLOP)
				{
					OutDepth = InShape.Radius - Distance;
					return true;
				}
			}

			const b3Vec3 Edges[4] = {Edge1, Edge2, b3Sub(InVertices[0], InVertices[2]), Normal};
			OutDepth = InShape.Radius - GetTriangleSeparation(InShape, InVertices, Edges);
			return true;
		}

		/** The axis that points up the most, where InUp is up. */
		b3Vec3 GetNearestAxis(const b3Vec3& InUp)
		{
			const b3Vec3 Abs = b3Abs(InUp);
			if (Abs.z >= Abs.x && Abs.z >= Abs.y)
			{
				return {0, 0, InUp.z < 0 ? -1.0f : 1.0f};
			}
			return Abs.y >= Abs.x ? b3Vec3{0, InUp.y < 0 ? -1.0f : 1.0f, 0} : b3Vec3{InUp.x < 0 ? -1.0f : 1.0f, 0, 0};
		}
	}

#pragma region FConvex

	FConvex::FConvex(const b3HullData& InHull)
		: Hull(&InHull)
	{
	}

	FConvex::FConvex(const b3Sphere& InSphere)
		: Points{InSphere.center, b3Vec3_zero}, NumPoints(1), Radius(InSphere.radius)
	{
	}

	FConvex::FConvex(const b3Capsule& InCapsule)
		: Points{InCapsule.center1, InCapsule.center2}, NumPoints(2), Radius(InCapsule.radius)
	{
	}

	b3ShapeProxy FConvex::GetCore() const
	{
		return Hull ? b3ShapeProxy{b3GetHullPoints(Hull), Hull->vertexCount, 0} : b3ShapeProxy{Points, NumPoints, 0};
	}

	b3AABB FConvex::GetBounds(const b3Transform& InTransform) const
	{
		if (Hull)
		{
			return b3ComputeHullAABB(Hull, InTransform);
		}
		const b3Capsule Capsule = {Points[0], Points[NumPoints - 1], Radius};
		return b3ComputeCapsuleAABB(&Capsule, InTransform);
	}

#pragma endregion

#pragma region FConvexSink

	void FConvexSink::Add(const b3HullData& InHull)
	{
		Shapes.Emplace(*Store.Add(InHull));
	}

	void FConvexSink::AddScaled(const b3HullData& InHull, const b3Vec3& InScale)
	{
		if (const b3HullData* Hull = Store.AddScaled(InHull, InScale))
		{
			Shapes.Emplace(*Hull);
		}
	}

	void FConvexSink::Add(const b3Sphere& InSphere)
	{
		Shapes.Emplace(InSphere);
	}

	void FConvexSink::Add(const b3Capsule& InCapsule)
	{
		Shapes.Emplace(InCapsule);
	}

#pragma endregion

	float GetDepth(const FConvex& A, const FConvex& B, const b3Transform& BToA, const float InEnough)
	{
		const float Radius = A.Radius + B.Radius;
		const float Distance = NarrowPhase::GetDistance(A.GetCore(), B.GetCore(), BToA);

		// Box3D can find a tiny distance between shapes that overlap.
		if (Distance >= B3_OVERLAP_SLOP || (!A.Hull && !B.Hull))
		{
			return Radius - Distance;
		}

		if (A.Hull && B.Hull)
		{
			// The largest spheres inside the hulls are often enough to tell, for much less.
			const float InnerDepth = A.Hull->innerRadius + B.Hull->innerRadius - b3Distance(A.Hull->center, b3TransformPoint(BToA, B.Hull->center));
			return InnerDepth > InEnough ? InnerDepth : -NarrowPhase::GetHullSeparation(*A.Hull, *B.Hull, BToA);
		}

		return Radius - (A.Hull
			? NarrowPhase::GetSegmentSeparation(*A.Hull, B.GetCore(), BToA)
			: NarrowPhase::GetSegmentSeparation(*B.Hull, A.GetCore(), b3InvertTransform(BToA)));
	}

#pragma region FTriangleDepth

	FTriangleDepth::FTriangleDepth(const FConvex& InShape, const b3Transform& InShapeToTriangles, const b3Vec3& InUp, const bool bInCountEnclosed, const float InEnough)
		: Shape(InShape)
		, ShapeToTriangles(InShapeToTriangles)
		, TrianglesToShape(b3InvertTransform(InShapeToTriangles))
		, Up(InUp)
		, bCountEnclosed(bInCountEnclosed)
		, Enough(InEnough)
		, Bounds(InShape.GetBounds(InShapeToTriangles))
		, Size(b3Distance(Bounds.lowerBound, Bounds.upperBound))
	{
	}

	bool FTriangleDepth::OnTriangle(const b3Vec3 A, const b3Vec3 B, const b3Vec3 C, int, void* InContext)
	{
		FTriangleDepth& This = *static_cast<FTriangleDepth*>(InContext);

		// Height fields do not listen to what is returned.
		if (This.Depth > This.Enough)
		{
			return false;
		}

		const b3Vec3 Vertices[3] = {
			b3TransformPoint(This.TrianglesToShape, A), b3TransformPoint(This.TrianglesToShape, B), b3TransformPoint(This.TrianglesToShape, C)};
		float TriangleDepth = 0;
		if (NarrowPhase::GetTriangleDepth(This.Shape, Vertices, This.Size, TriangleDepth))
		{
			This.bCrosses = true;
			This.Depth = b3MaxFloat(This.Depth, TriangleDepth);
		}
		return This.Depth <= This.Enough;
	}

	bool FTriangleDepth::OnRayTriangle(const b3Vec3 A, const b3Vec3 B, const b3Vec3 C, int, void* InContext)
	{
		FRay& Ray = *static_cast<FRay*>(InContext);

		const b3Vec3 Edge1 = b3Sub(B, A);
		const b3Vec3 Edge2 = b3Sub(C, A);
		const b3Vec3 P = b3Cross(Ray.Direction, Edge2);
		const float Determinant = b3Dot(Edge1, P);
		if (FMath::Abs(Determinant) < 1.0e-12f)
		{
			return true;
		}

		const b3Vec3 Offset = b3Sub(Ray.Start, A);
		const b3Vec3 Q = b3Cross(Offset, Edge1);
		const float U = b3Dot(Offset, P) / Determinant;
		const float V = b3Dot(Ray.Direction, Q) / Determinant;
		const float Distance = b3Dot(Edge2, Q) / Determinant;
		constexpr float Tolerance = NarrowPhase::SeamTolerance;
		if (U >= -Tolerance && V >= -Tolerance && U + V <= 1 + Tolerance && Distance >= 0 && Distance < Ray.Distance)
		{
			Ray.Distance = Distance;
			Ray.bShowsBack = b3Dot(b3Cross(Edge1, Edge2), Ray.Direction) > 0;
		}
		return true;
	}

	void FTriangleDepth::Add(const b3MeshData& InMesh, const b3Vec3& InScale)
	{
		const b3Mesh Mesh = {&InMesh, InScale};
		bCrosses = false;
		b3QueryMesh(&Mesh, Bounds, OnTriangle, this);

		AddEnclosed(NarrowPhase::GetNearestAxis(Up), b3ComputeMeshAABB(&InMesh, b3Transform_identity, InScale), [&Mesh](const b3AABB& InBounds, FRay& OutRay)
		{
			b3QueryMesh(&Mesh, InBounds, OnRayTriangle, &OutRay);
		});
	}

	void FTriangleDepth::Add(const b3HeightFieldData& InHeightField)
	{
		bCrosses = false;

		// Box3D walks through every cell of the bounds, even those that do not exist.
		const b3AABB FieldBounds = b3ComputeHeightFieldAABB(&InHeightField, b3Transform_identity);
		if (b3AABB_Overlaps(Bounds, FieldBounds))
		{
			const b3AABB Common = {b3Max(Bounds.lowerBound, FieldBounds.lowerBound), b3Min(Bounds.upperBound, FieldBounds.upperBound)};
			b3QueryHeightField(&InHeightField, Common, OnTriangle, this);
		}

		// Heights go along Y.
		AddEnclosed({0, 1, 0}, FieldBounds, [&InHeightField](const b3AABB& InBounds, FRay& OutRay)
		{
			b3QueryHeightField(&InHeightField, InBounds, OnRayTriangle, &OutRay);
		});
	}

	void FTriangleDepth::AddEnclosed(const b3Vec3& InUp, const b3AABB& InTriangleBounds, const TFunctionRef<void(const b3AABB&, FRay&)> InQuery)
	{
		if (!bCountEnclosed || bCrosses || Depth > Enough)
		{
			return;
		}

		// From the lowest point: all of the shape is on the same side.
		const b3ShapeProxy Core = Shape.GetCore();
		FRay Ray;
		float Lowest = MAX_flt;
		for (int32 i = 0; i < Core.count; i++)
		{
			const b3Vec3 Point = b3TransformPoint(ShapeToTriangles, Core.points[i]);
			if (const float Height = b3Dot(Point, InUp); Height < Lowest)
			{
				Lowest = Height;
				Ray.Start = Point;
			}
		}
		Ray.Start = b3MulSub(Ray.Start, Shape.Radius, InUp);
		Ray.Direction = InUp;

		// Only as far as there are triangles: Box3D loses precision with huge bounds. Rounding must not stop it right below a flat surface.
		const float Top = b3Dot(InUp.x + InUp.y + InUp.z > 0 ? InTriangleBounds.upperBound : InTriangleBounds.lowerBound, InUp);
		const float Bottom = b3Dot(Ray.Start, InUp);
		const float Length = Top - Bottom + B3_LINEAR_SLOP + NarrowPhase::RoundingTolerance * (FMath::Abs(Top) + FMath::Abs(Bottom));
		if (!(Length > 0))
		{
			return;
		}
		const b3Vec3 End = b3MulAdd(Ray.Start, Length, InUp);
		const b3AABB RayBounds = {b3Min(Ray.Start, End), b3Max(Ray.Start, End)};
		if (b3AABB_Overlaps(RayBounds, InTriangleBounds))
		{
			InQuery(RayBounds, Ray);
			if (Ray.bShowsBack)
			{
				Depth = b3MaxFloat(Depth, Ray.Distance);
			}
		}
	}

#pragma endregion
}
