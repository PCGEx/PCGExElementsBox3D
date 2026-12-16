// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DBakedColliders.h"

#include "Box3D/Box3DConversion.h"
#include "Core/PCGExBox3DGeometry.h"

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

			virtual ~FCompoundSink() override
			{
				for (b3HullData* Hull : OwnedHulls)
				{
					b3DestroyHull(Hull);
				}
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
				AddOwned(b3CloneHull(&InHull));
			}

			virtual void AddScaled(const b3HullData& InHull, const b3Vec3& InScale) override
			{
				// Null when the scale is too extreme for the hull.
				const FScaledHull Key(&InHull, FVector3f(InScale.x, InScale.y, InScale.z));
				b3HullData** Existing = ScaledHulls.Find(Key);
				b3HullData* Hull = Existing ? *Existing : ScaledHulls.Add(Key, b3CloneAndTransformHull(&InHull, b3Transform_identity, InScale));
				if (!Existing && Hull)
				{
					OwnedHulls.Add(Hull);
				}
				if (Hull)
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
			using FScaledHull = TPair<const b3HullData*, FVector3f>;

			const b3SurfaceMaterial& Material;
			b3Transform Placement = b3Transform_identity;

			TArray<b3CompoundHullDef> Hulls;
			TArray<b3CompoundSphereDef> Spheres;
			TArray<b3CompoundCapsuleDef> Capsules;

			TArray<b3HullData*> OwnedHulls;
			TMap<FScaledHull, b3HullData*> ScaledHulls;

			void AddOwned(b3HullData* InHull)
			{
				OwnedHulls.Add(InHull);
				Hulls.Add({InHull, Placement, Material});
			}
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
	}

	TSharedRef<const FBakedColliders> BakeColliders(const FColliders& InColliders)
	{
		return MakeShared<FBakedColliders>(InColliders);
	}

	FBakedColliders::FBakedColliders(const FColliders& InColliders)
		: Material(b3DefaultSurfaceMaterial())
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
					Triangles.Add(Placement);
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
			BodyDef.position = Convert::Position(Placement.Transform.GetLocation());
			BodyDef.rotation = b3MulQuat(Convert::Rotation(Placement.Transform.GetRotation()), Placement.Geometry->GetLocalRotation());
			FBodySink Sink(b3CreateBody(WorldId, &BodyDef), ShapeDef);
			Placement.Geometry->AddTrianglesTo(Sink, Placement.Transform.GetScale3D());
		}
	}
}
