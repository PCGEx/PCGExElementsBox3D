// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DBakedColliders.h"

#include "Box3D/Box3DConversion.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExBox3DNarrowPhase.h"

namespace PCGExBox3D
{
	namespace BakedColliders
	{
		// Compounds store what is in them as floats: this keeps them precise to a tenth of a millimeter. In centimeters.
		constexpr double CellSize = 200000;

		// Box3D counts the bytes of a compound on 32 bits.
		constexpr int32 MaxShapes = 32768;

		/** Gathers the convex shapes of one compound. */
		class FCompoundSink final : public IShapeSink
		{
		public:
			const FVector Origin;

			FCompoundSink(const FVector& InOrigin, const b3SurfaceMaterial& InMaterial)
				: Origin(InOrigin), Material(InMaterial)
			{
			}

			FCompoundSink(const FCompoundSink&) = delete;
			FCompoundSink& operator=(const FCompoundSink&) = delete;

			/** Where the next shapes go. The rotation must be normalized. */
			void SetPlacement(const FVector& InLocation, const FQuat& InRotation)
			{
				Placement = b3Transform{Convert::Vector(InLocation - Origin), Convert::Rotation(InRotation)};
			}

			virtual void Add(const b3HullData& InHull) override
			{
				Hulls.Add({HullStore.Add(InHull), Placement, Material});
			}

			virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) override
			{
				if (const b3HullData* Hull = HullStore.AddScaled(InHull, InScale))
				{
					Hulls.Add({Hull, Placement, Material});
				}
			}

			virtual void Add(const b3Sphere& InSphere) override
			{
				Spheres.Add({{b3TransformPoint(Placement, InSphere.center), InSphere.radius}, Material});
			}

			virtual void Add(const b3Capsule& InCapsule) override
			{
				Capsules.Add({{b3TransformPoint(Placement, InCapsule.center1), b3TransformPoint(Placement, InCapsule.center2), InCapsule.radius}, Material});
			}

			// Triangles stay out of compounds, which would copy them.
			virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) override
			{
			}

			virtual void Add(const b3HeightFieldData& InHeightField) override
			{
			}

			int32 GetNum() const { return Hulls.Num() + Spheres.Num() + Capsules.Num(); }

			/** Null without any shape. */
			b3CompoundData* Bake()
			{
				if (GetNum() == 0)
				{
					return nullptr;
				}

				b3CompoundDef Def = {};
				Def.hulls = Hulls.GetData();
				Def.hullCount = Hulls.Num();
				Def.spheres = Spheres.GetData();
				Def.sphereCount = Spheres.Num();
				Def.capsules = Capsules.GetData();
				Def.capsuleCount = Capsules.Num();
				return b3CreateCompound(&Def);
			}

		private:
			const b3SurfaceMaterial& Material;
			b3Transform Placement = b3Transform_identity;

			TArray<b3CompoundHullDef> Hulls;
			TArray<b3CompoundSphereDef> Spheres;
			TArray<b3CompoundCapsuleDef> Capsules;

			FHullStore HullStore;
		};

		/** Spreads shapes over compounds by where they are. */
		class FCompoundBuilder
		{
		public:
			explicit FCompoundBuilder(const b3SurfaceMaterial& InMaterial)
				: Material(InMaterial)
			{
			}

			FCompoundSink& GetSink(const FVector& InLocation, const FQuat& InRotation)
			{
				const FIntVector Cell(FMath::FloorToInt32(InLocation.X / CellSize), FMath::FloorToInt32(InLocation.Y / CellSize), FMath::FloorToInt32(InLocation.Z / CellSize));
				int32& Index = SinkPerCell.FindOrAdd(Cell, INDEX_NONE);
				if (Index == INDEX_NONE || Sinks[Index]->GetNum() >= MaxShapes)
				{
					Index = Sinks.Add(MakeUnique<FCompoundSink>((FVector(Cell) + FVector(0.5)) * CellSize, Material));
				}
				Sinks[Index]->SetPlacement(InLocation, InRotation);
				return *Sinks[Index];
			}

			/** In the order they were first needed. */
			TArray<TUniquePtr<FCompoundSink>> Sinks;

		private:
			const b3SurfaceMaterial& Material;
			TMap<FIntVector, int32> SinkPerCell;
		};

		/** Finds the bounds of meshes. */
		class FMeshBoundsSink final : public IShapeSink
		{
		public:
			const b3Transform Transform;
			b3AABB Bounds = {{MAX_flt, MAX_flt, MAX_flt}, {-MAX_flt, -MAX_flt, -MAX_flt}};

			explicit FMeshBoundsSink(const b3Transform& InTransform)
				: Transform(InTransform)
			{
			}

			virtual void Add(const b3MeshData& InMesh, const b3Vec3& InScale) override
			{
				Bounds = b3AABB_Union(Bounds, b3ComputeMeshAABB(&InMesh, Transform, InScale));
			}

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

			virtual void Add(const b3HeightFieldData& InHeightField) override
			{
			}
		};

		FConvex GetConvex(const b3ChildShape& InChild)
		{
			switch (InChild.type)
			{
			case b3_sphereShape:
				return FConvex(InChild.sphere);
			case b3_capsuleShape:
				return FConvex(InChild.capsule);
			default:
				ensureMsgf(false, TEXT("Compounds only have convex shapes."));
				[[fallthrough]];
			case b3_hullShape:
				return FConvex(*InChild.hull);
			}
		}
	}

	TSharedRef<const FBakedColliders> BakeColliders(const FColliders& InColliders)
	{
		return MakeShared<FBakedColliders>(InColliders);
	}

	FBakedColliders::FBakedColliders(const FColliders& InColliders)
		: MeshTree(b3DynamicTree_Create(0))
		, Material(b3DefaultSurfaceMaterial())
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FBakedColliders);

		Material.friction = static_cast<float>(FMath::Clamp(InColliders.Friction, 0.0, MaxValue));
		Material.restitution = static_cast<float>(FMath::Clamp(InColliders.Restitution, 0.0, 1.0));

		BakedColliders::FCompoundBuilder Builder(Material);

		for (const FBoundsShape& Shape : InColliders.Shapes)
		{
			if (Shape.IsValid())
			{
				AddBounds(Builder.GetSink(Shape.Location, Shape.Rotation.GetNormalized()), Shape);
			}
		}

		for (const FColliders::FPlacement& Placement : InColliders.Placements)
		{
			const FVector Location = Placement.Transform.GetLocation();
			const FVector Scale = Placement.Transform.GetScale3D();
			if (Placement.Geometry && Placement.Transform.IsValid() && FGeometry::HasVolume(Scale) && FMath::Max(Location.GetAbsMax(), Scale.GetAbsMax()) <= MaxValue)
			{
				Placement.Geometry->AddTo(Builder.GetSink(Location, Placement.Transform.GetRotation()), Scale);
				if (Placement.Geometry->HasTriangles())
				{
					const int32 Index = Triangles.Add(Placement);
					if (Placement.Geometry->HasHeightField())
					{
						HeightFields.Add(Index);
					}
					else
					{
						const b3WorldTransform Transform = GetTrianglesTransform(Placement);
						BakedColliders::FMeshBoundsSink Sink({b3Vec3_zero, Transform.q});
						Placement.Geometry->AddTrianglesTo(Sink, Scale);
						b3DynamicTree_CreateProxy(&MeshTree, b3OffsetAABB(Sink.Bounds, Transform.p), B3_DEFAULT_CATEGORY_BITS, Index);
					}
				}
			}
		}

		for (const TUniquePtr<BakedColliders::FCompoundSink>& Sink : Builder.Sinks)
		{
			if (b3CompoundData* Data = Sink->Bake())
			{
				Compounds.Add({Data, Convert::Position(Sink->Origin)});
			}
		}
	}

	FBakedColliders::~FBakedColliders()
	{
		for (const FCompound& Compound : Compounds)
		{
			b3DestroyCompound(Compound.Data);
		}
		b3DynamicTree_Destroy(&MeshTree);
	}

	void FBakedColliders::AddTo(const b3WorldId WorldId) const
	{
		b3ShapeDef ShapeDef = b3DefaultShapeDef();
		ShapeDef.baseMaterial = Material;

		b3BodyDef BodyDef = b3DefaultBodyDef();
		BodyDef.type = b3_staticBody;

		for (const FCompound& Compound : Compounds)
		{
			BodyDef.position = Compound.Origin;
			b3CreateCompoundShape(b3CreateBody(WorldId, &BodyDef), &ShapeDef, Compound.Data);
		}

		for (const FColliders::FPlacement& Placement : Triangles)
		{
			const b3WorldTransform Transform = GetTrianglesTransform(Placement);
			BodyDef.position = Transform.p;
			BodyDef.rotation = Transform.q;
			FBodySink Sink(b3CreateBody(WorldId, &BodyDef), ShapeDef);
			Placement.Geometry->AddTrianglesTo(Sink, Placement.Transform.GetScale3D());
		}
	}

	b3WorldTransform FBakedColliders::GetTrianglesTransform(const FColliders::FPlacement& InPlacement)
	{
		return {
			Convert::Position(InPlacement.Transform.GetLocation()),
			b3MulQuat(Convert::Rotation(InPlacement.Transform.GetRotation()), InPlacement.Geometry->GetLocalRotation())};
	}

	float FBakedColliders::GetDepth(const TConstArrayView<FConvex> InShapes, const b3WorldTransform& InTransform, const bool bInCountEnclosed, const float InEnough) const
	{
		struct FQuery
		{
			const FBakedColliders& Colliders;
			const b3WorldTransform& Transform;
			const bool bCountEnclosed;
			const float Enough;

			const FConvex* Shape = nullptr;

			/** From the shape to the compound at hand. */
			b3Transform ShapeToCompound = b3Transform_identity;

			float Depth = 0;

			bool IsDone() const { return Depth > Enough; }

			static bool OnChild(const b3CompoundData* InCompound, const int InChildIndex, void* InContext)
			{
				FQuery& Query = *static_cast<FQuery*>(InContext);
				const b3ChildShape Child = b3GetCompoundChild(InCompound, InChildIndex);
				const b3Transform ChildToShape = b3InvMulTransforms(Query.ShapeToCompound, Child.transform);
				Query.Depth = b3MaxFloat(Query.Depth, PCGExBox3D::GetDepth(*Query.Shape, BakedColliders::GetConvex(Child), ChildToShape, Query.Enough));
				return !Query.IsDone();
			}

			static bool OnMesh(int, const uint64_t InIndex, void* InContext)
			{
				FQuery& Query = *static_cast<FQuery*>(InContext);
				Query.AddTriangles(static_cast<int32>(InIndex));
				return !Query.IsDone();
			}

			void AddTriangles(const int32 InIndex)
			{
				const FColliders::FPlacement& Placement = Colliders.Triangles[InIndex];
				const b3WorldTransform TrianglesTransform = GetTrianglesTransform(Placement);
				FTriangleDepth TriangleDepth(
					*Shape, b3InvMulWorldTransforms(TrianglesTransform, Transform), b3InvRotateVector(TrianglesTransform.q, {0, 0, 1}), bCountEnclosed, Enough);
				Placement.Geometry->AddTrianglesTo(TriangleDepth, Placement.Transform.GetScale3D());
				Depth = b3MaxFloat(Depth, TriangleDepth.GetDepth());
			}
		};

		FQuery Query{*this, InTransform, bInCountEnclosed, InEnough};
		for (const FConvex& Shape : InShapes)
		{
			Query.Shape = &Shape;

			for (const FCompound& Compound : Compounds)
			{
				// Not b3OverlapCompound: it misses compounds that are not at the origin of the query.
				Query.ShapeToCompound = b3ToRelativeTransform(InTransform, Compound.Origin);
				b3QueryCompound(Compound.Data, Shape.GetBounds(Query.ShapeToCompound), &FQuery::OnChild, &Query);
				if (Query.IsDone())
				{
					return Query.Depth;
				}
			}

			b3AABB Bounds = b3OffsetAABB(Shape.GetBounds({b3Vec3_zero, InTransform.q}), InTransform.p);
			if (bInCountEnclosed)
			{
				// What encloses a shape is above it.
				Bounds.upperBound.z = B3_HUGE;
			}
			(void)b3DynamicTree_Query(&MeshTree, Bounds, B3_DEFAULT_MASK_BITS, false, &FQuery::OnMesh, &Query);

			for (int32 i = 0; i < HeightFields.Num() && !Query.IsDone(); i++)
			{
				Query.AddTriangles(HeightFields[i]);
			}
			if (Query.IsDone())
			{
				return Query.Depth;
			}
		}
		return Query.Depth;
	}
}
