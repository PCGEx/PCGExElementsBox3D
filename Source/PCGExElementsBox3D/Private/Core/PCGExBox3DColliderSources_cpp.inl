// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DColliderSources.h"

#include <atomic>

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGModule.h"
#include "PCGPoint.h"
#include "UDynamicMesh.h"
#include "Async/ParallelFor.h"
#include "Components/DynamicMeshComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Core/PCGExBox3DCollisionResolver.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExContext.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGCollisionShapeData.h"
#include "Data/PCGCollisionWrapperData.h"
#include "Data/PCGDynamicMeshData.h"
#include "Data/PCGExPointIO.h"
#include "Data/PCGLandscapeData.h"
#include "Data/PCGPrimitiveData.h"
#include "Data/PCGSurfaceData.h"
#include "Data/PCGWorldData.h"
#include "DynamicMesh/DynamicMesh3.h"
#include "Elements/PCGProjectionParams.h"
#include "Helpers/PCGPointHelpers.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/BodySetup.h"

namespace PCGExBox3D
{
	namespace ColliderSources
	{
		// 2048 x 2048. Past this, the spacing grows instead.
		constexpr int64 MaxSurfaceNodes = 4194304;

		// Points falling from higher than this do not widen the area further, in centimeters.
		constexpr double MaxDropHeight = 20000;

		/** Of the points that can be simulated. The bounds the data knows can be broken by a single invalid point. */
		FBox GetValidBounds(const UPCGBasePointData* InData)
		{
			const TConstPCGValueRange<FTransform> Transforms = InData->GetConstTransformValueRange();
			const TConstPCGValueRange<float> Steepness = InData->GetConstSteepnessValueRange();
			const TConstPCGValueRange<FVector> BoundsMin = InData->GetConstBoundsMinValueRange();
			const TConstPCGValueRange<FVector> BoundsMax = InData->GetConstBoundsMaxValueRange();

			FBox Bounds(ForceInit);
			for (int32 i = 0; i < Transforms.Num(); i++)
			{
				FBoundsShape Shape;
				Shape.Set(Transforms[i], BoundsMin[i], BoundsMax[i]);
				if (Shape.IsValid())
				{
					const FBoxSphereBounds PointBounds = PCGPointHelpers::GetDensityBounds(Transforms[i], Steepness[i], BoundsMin[i], BoundsMax[i]);
					Bounds += FBox::BuildAABB(PointBounds.Origin, PointBounds.BoxExtent);
				}
			}
			return Bounds;
		}

		/** Placement of the sampling grid: heights are read along its Z. */
		FTransform GetGridFrame(const UPCGSurfaceData* InSurface)
		{
			if (const UPCGWorldRayHitData* RayHit = Cast<UPCGWorldRayHitData>(InSurface))
			{
				// Heights only make sense along the rays.
				const FVector Up = -RayHit->QueryParams.RayDirection.GetSafeNormal(UE_SMALL_NUMBER, FVector::DownVector);
				return FTransform(FQuat::FindBetweenNormals(FVector::UpVector, Up), FVector::ZeroVector);
			}

			const FTransform& Transform = InSurface->GetTransform();
			return FTransform(Transform.GetRotation().GetNormalized(), Transform.GetLocation());
		}

		/** Distance between two heights. On a landscape, the grid falls on its vertices: at their spacing, the collision is exact. */
		FVector2D GetGridStep(const UPCGSurfaceData* InSurface, const double InResolution)
		{
			FVector2D Step(FMath::Max(InResolution, 1.0));
			if (InSurface->IsA<UPCGLandscapeData>())
			{
				const FVector Quad = InSurface->GetTransform().GetScale3D().GetAbs();
				if (Quad.X > UE_KINDA_SMALL_NUMBER && Quad.Y > UE_KINDA_SMALL_NUMBER)
				{
					Step.X = Quad.X * FMath::Max(1.0, FMath::RoundToDouble(Step.X / Quad.X));
					Step.Y = Quad.Y * FMath::Max(1.0, FMath::RoundToDouble(Step.Y / Quad.Y));
				}
			}
			return Step;
		}

		/** Merges the areas that are closer to each other than InGap, in X and Y. */
		TArray<FBox> MergeAreas(const TArray<FBox>& InAreas, const double InGap)
		{
			TArray<FBox> Merged;
			for (FBox Area : InAreas)
			{
				// What grows can reach others.
				for (int32 i = 0; i < Merged.Num();)
				{
					if (Area.ExpandBy(InGap).IntersectXY(Merged[i]))
					{
						Area += Merged[i];
						Merged.RemoveAt(i);
						i = 0;
					}
					else
					{
						i++;
					}
				}
				Merged.Add(Area);
			}
			return Merged;
		}

		TSharedPtr<const FGeometry> BakeSurface(
			FPCGExContext* InContext, const UPCGSurfaceData* InSurface, const FBox& InArea, const FColliderBakeSettings& InSettings, FTransform& OutTransform, std::atomic<bool>& bOutCoarser)
		{
			TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::BakeSurface);

			const FTransform Frame = GetGridFrame(InSurface);
			const FBox LocalArea = InArea.InverseTransformBy(Frame);

			FHeightGrid Grid;
			Grid.Step = GetGridStep(InSurface, InSettings.SurfaceResolution);

			FVector2D First;
			for (;;)
			{
				First = FVector2D(FMath::FloorToDouble(LocalArea.Min.X / Grid.Step.X), FMath::FloorToDouble(LocalArea.Min.Y / Grid.Step.Y));
				const FVector2D Last(FMath::CeilToDouble(LocalArea.Max.X / Grid.Step.X), FMath::CeilToDouble(LocalArea.Max.Y / Grid.Step.Y));
				const FVector2D Num = Last - First + FVector2D(1);
				if (Num.X * Num.Y <= static_cast<double>(MaxSurfaceNodes))
				{
					Grid.Num = FIntPoint(FMath::Max(static_cast<int32>(Num.X), 2), FMath::Max(static_cast<int32>(Num.Y), 2));
					break;
				}
				Grid.Step *= 2;
				bOutCoarser = true;
			}

			const FVector Origin(First.X * Grid.Step.X, First.Y * Grid.Step.Y, LocalArea.GetCenter().Z);
			Grid.Heights.SetNumZeroed(Grid.Num.X * Grid.Num.Y);
			Grid.Valid.SetNumZeroed(Grid.Num.X * Grid.Num.Y);

			const FBox SampleBounds(FVector(-1), FVector(1));
			const FPCGProjectionParams ProjectionParams;

			ParallelFor(Grid.Num.Y, [&](const int32 Y)
			{
				if (InContext->IsWorkCancelled())
				{
					return;
				}

				for (int32 X = 0; X < Grid.Num.X; X++)
				{
					const FVector Node = Origin + FVector(X * Grid.Step.X, Y * Grid.Step.Y, 0);

					FPCGPoint Point;
					if (InSurface->ProjectPoint(FTransform(Frame.TransformPosition(Node)), SampleBounds, ProjectionParams, Point, nullptr))
					{
						const double Height = Frame.InverseTransformPosition(Point.Transform.GetLocation()).Z - Origin.Z;
						if (FMath::IsFinite(Height))
						{
							const int32 Index = Y * Grid.Num.X + X;
							Grid.Heights[Index] = static_cast<float>(Height);
							Grid.Valid[Index] = 1;
						}
					}
				}
			});

			if (InContext->IsWorkCancelled())
			{
				return nullptr;
			}

			OutTransform = FTransform(Frame.GetRotation(), Frame.TransformPosition(Origin));
			return FGeometry::Make(Grid);
		}

		ECollisionPreference GetPreference(const EPCGCollisionQueryFlag InFlag)
		{
			switch (InFlag)
			{
			case EPCGCollisionQueryFlag::Complex:
			case EPCGCollisionQueryFlag::ComplexFirst:
				return ECollisionPreference::Complex;
			default:
				ensureMsgf(false, TEXT("Unknown PCG collision flag, using simple collision."));
				[[fallthrough]];
			case EPCGCollisionQueryFlag::Simple:
			case EPCGCollisionQueryFlag::SimpleFirst:
				return ECollisionPreference::Simple;
			}
		}

		/** Already scaled. False for a kind of shape that has no volume. */
		bool MakeShape(const UPCGCollisionShapeData* InData, FBoundsShape& OutShape)
		{
			const FCollisionShape& Shape = InData->GetCollisionShape();
			if (Shape.IsBox())
			{
				OutShape.Shape = EShape::Box;
				OutShape.HalfSize = Shape.GetBox();
			}
			else if (Shape.IsSphere())
			{
				OutShape.Shape = EShape::Sphere;
				OutShape.HalfSize = FVector(Shape.GetSphereRadius());
			}
			else if (Shape.IsCapsule())
			{
				const double Radius = Shape.GetCapsuleRadius();
				OutShape.Shape = EShape::Capsule;
				OutShape.HalfSize = FVector(Radius, Radius, FMath::Max<double>(Shape.GetCapsuleHalfHeight(), Radius));
			}
			else
			{
				return false;
			}

			OutShape.Location = InData->GetTransform().GetLocation();
			OutShape.Rotation = InData->GetTransform().GetRotation();
			return true;
		}

		TSharedPtr<const FGeometry> BakeDynamicMesh(const UPCGDynamicMeshData* InData, FTransform& OutTransform)
		{
			TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::BakeDynamicMesh);

			// Vertices are in world space, and Box3D stores them as floats: keep them close to the origin.
			const FVector Center = InData->GetBounds().GetCenter();
			OutTransform = FTransform(Center);

			FGeometrySource Source;
			if (!Source.AppendDynamicMesh(InData->GetDynamicMesh(), -Center))
			{
				return nullptr;
			}
			return FGeometry::Make(Source);
		}
	}

	FColliderSources::FColliderSources() = default;
	FColliderSources::~FColliderSources() = default;

	bool FColliderSources::NeedsGameThread(const FPCGContext* InContext, const FName InPin)
	{
		for (const FPCGTaggedData& Input : InContext->InputData.TaggedData)
		{
			if (Input.Pin == InPin && (Cast<UPCGPrimitiveData>(Input.Data) || Cast<UPCGCollisionWrapperData>(Input.Data)))
			{
				return true;
			}
		}
		return false;
	}

	void FColliderSources::Gather(FPCGExContext* InContext, const FName InPin)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FColliderSources::Gather);

		int32 NumUnsupported = 0;
		int32 NumWithoutCollision = 0;
		TMap<FAssetKey, int32> Captured;

		for (const FPCGTaggedData& Input : InContext->InputData.GetInputsByPin(InPin))
		{
			if (const UPCGBasePointData* PointData = Cast<UPCGBasePointData>(Input.Data))
			{
				Points.AddDefaulted_GetRef().Data = PointData;
			}
			else if (const UPCGSurfaceData* SurfaceData = Cast<UPCGSurfaceData>(Input.Data))
			{
				Surfaces.Add({SurfaceData});
			}
			else if (const UPCGPrimitiveData* PrimitiveData = Cast<UPCGPrimitiveData>(Input.Data))
			{
				NumWithoutCollision += !GatherPrimitive(PrimitiveData, Captured);
			}
			else if (const UPCGCollisionWrapperData* CollisionData = Cast<UPCGCollisionWrapperData>(Input.Data))
			{
				GatherCollision(CollisionData, Captured);
			}
			else if (const UPCGCollisionShapeData* ShapeData = Cast<UPCGCollisionShapeData>(Input.Data))
			{
				FBoundsShape Shape;
				if (ColliderSources::MakeShape(ShapeData, Shape))
				{
					Shapes.Add(Shape);
				}
			}
			else if (const UPCGDynamicMeshData* DynamicMeshData = Cast<UPCGDynamicMeshData>(Input.Data))
			{
				if (DynamicMeshData->GetDynamicMesh())
				{
					DynamicMeshes.Add(DynamicMeshData);
				}
			}
			else if (Input.Data)
			{
				NumUnsupported++;
			}
		}

		if (NumUnsupported)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FText::Format(
				FTEXT("{0} data on the Colliders pin cannot be used as a collider. Use points, surfaces, primitives, collision data or dynamic meshes."), FText::AsNumber(NumUnsupported)));
		}
		if (NumWithoutCollision)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FText::Format(
				FTEXT("{0} primitive(s) on the Colliders pin have no collision geometry. For a landscape, use its surface instead."), FText::AsNumber(NumWithoutCollision)));
		}
	}

	int32 FColliderSources::CaptureAsset(const FAssetKey& InKey, const TFunctionRef<bool(FGeometrySource&)> InCapture, TMap<FAssetKey, int32>& InOutCaptured)
	{
		check(IsInGameThread());

		if (const int32* Existing = InOutCaptured.Find(InKey))
		{
			return *Existing;
		}

		int32 Index = INDEX_NONE;
		TUniquePtr<FGeometrySource> Source = MakeUnique<FGeometrySource>();
		if (InCapture(*Source))
		{
			Index = Assets.Num();
			Assets.AddDefaulted_GetRef().Source = MoveTemp(Source);
		}
		return InOutCaptured.Add(InKey, Index);
	}

	bool FColliderSources::GatherPrimitive(const UPCGPrimitiveData* InData, TMap<FAssetKey, int32>& InOutCaptured)
	{
		UPrimitiveComponent* Component = InData->GetComponent().Get();
		if (!Component)
		{
			return false;
		}

		// Components that use the same asset share its collision. The mesh of a dynamic one is its own.
		const UObject* Owner = Component->IsA<UDynamicMeshComponent>() ? nullptr : Component->GetBodySetup();
		const int32 Index = CaptureAsset(
			{Owner ? Owner : Component, ECollisionPreference::Simple},
			[Component](FGeometrySource& OutSource) { return OutSource.Capture(Component, ECollisionPreference::Simple); },
			InOutCaptured);
		if (Index == INDEX_NONE)
		{
			return false;
		}

		ForEachPlacement(Component, [&Transforms = Assets[Index].Transforms](const FTransform& Transform) { Transforms.Add(Transform); });
		return true;
	}

	void FColliderSources::GatherCollision(const UPCGCollisionWrapperData* InData, TMap<FAssetKey, int32>& InOutCaptured)
	{
		const UPCGBasePointData* PointData = InData->GetPointData();
		if (!PointData)
		{
			return;
		}

		const FPCGCollisionWrapper& Wrapper = InData->GetCollisionWrapper();
		const ECollisionPreference Preference = ColliderSources::GetPreference(InData->GetCollisionFlag());

		FPoints& PointCollider = Points.AddDefaulted_GetRef();
		PointCollider.Data = PointData;
		PointCollider.Meshes.Init(INDEX_NONE, PointData->GetNumPoints());
		for (int32 i = 0; i < PointCollider.Meshes.Num(); i++)
		{
			const FBodyInstance* Body = Wrapper.GetBodyInstance(i);
			if (const UBodySetup* BodySetup = Body ? Body->GetBodySetup() : nullptr)
			{
				PointCollider.Meshes[i] = CaptureAsset(
					{BodySetup, Preference},
					[BodySetup, Preference](FGeometrySource& OutSource) { return OutSource.Capture(BodySetup, Preference); },
					InOutCaptured);
			}
		}
	}

	void FColliderSources::Resolve(FPCGExContext* InContext, FCollisionResolver& InOutResolver)
	{
		for (FPoints& PointCollider : Points)
		{
			if (!PointCollider.Meshes.IsEmpty())
			{
				continue;
			}

			if (const TSharedPtr<PCGExData::FPointIO> IO = PCGExData::NewPointIO(InContext, PointCollider.Data))
			{
				PointCollider.Input = InOutResolver.Add(IO.ToSharedRef(), /*bInColliders=*/true);
			}
		}
	}

	void FColliderSources::SetSurfaceAreas(const PCGExData::FPointIOCollection& InPoints, const double InMargin, const double InResolution, const bool bInPointsFall)
	{
		if (Surfaces.IsEmpty())
		{
			return;
		}

		TArray<FBox> AllPointBounds;
		for (const TSharedPtr<PCGExData::FPointIO>& IO : InPoints.Pairs)
		{
			if (const FBox PointBounds = ColliderSources::GetValidBounds(IO->GetIn()); PointBounds.IsValid)
			{
				AllPointBounds.Add(PointBounds);
			}
		}

		for (FSurface& Surface : Surfaces)
		{
			const bool bBounded = Surface.Data->IsBounded();
			const FBox Bounds = bBounded ? Surface.Data->GetBounds() : FBox(ForceInit);

			TArray<FBox> Areas;
			for (const FBox& PointBounds : AllPointBounds)
			{
				// How low an unbounded surface goes is unknown until it is read.
				const double Bottom = Bounds.IsValid ? FMath::Min(Bounds.Min.Z, PointBounds.Min.Z) : PointBounds.Min.Z;
				const double Drop = bInPointsFall ? FMath::Clamp(PointBounds.Max.Z - Bottom, 0.0, ColliderSources::MaxDropHeight) : 0;

				FBox Area = PointBounds.ExpandBy(FMath::Max(InMargin, 0.0) + Drop);

				// Height does not matter here: a surface far below still catches what falls.
				if (Bounds.IsValid)
				{
					Area.Min.X = FMath::Max(Area.Min.X, Bounds.Min.X);
					Area.Min.Y = FMath::Max(Area.Min.Y, Bounds.Min.Y);
					Area.Max.X = FMath::Min(Area.Max.X, Bounds.Max.X);
					Area.Max.Y = FMath::Min(Area.Max.Y, Bounds.Max.Y);
					if (Area.Min.X >= Area.Max.X || Area.Min.Y >= Area.Max.Y)
					{
						continue;
					}
				}
				Areas.Add(Area);
			}

			// The grid of an area goes past it, by less than a step on each side unless the surface is turned.
			Surface.Areas = ColliderSources::MergeAreas(Areas, ColliderSources::GetGridStep(Surface.Data, InResolution).GetMax() * 2);
		}
	}

	TArray<uint64> FColliderSources::PrepareSurfaces(FPCGExContext* InContext) const
	{
		TArray<uint64> Tasks;
		for (const FSurface& Surface : Surfaces)
		{
			for (const FBox& Area : Surface.Areas)
			{
				Tasks.Append(Surface.Data->PrepareForSpatialQuery(InContext, Area));
			}
		}
		return Tasks;
	}

	bool FColliderSources::IsOverUnreadSurface(const FVector& InLocation) const
	{
		for (const FSurface& Surface : Surfaces)
		{
			const bool bExists = !Surface.Data->IsBounded() || Surface.Data->GetBounds().IsInsideXY(InLocation);
			if (bExists && !Surface.Areas.ContainsByPredicate([&InLocation](const FBox& Area) { return Area.IsInsideXY(InLocation); }))
			{
				return true;
			}
		}
		return false;
	}

	bool FColliderSources::IsOverUnreadSurface(const FBox& InBounds) const
	{
		for (const FSurface& Surface : Surfaces)
		{
			FBox Over = InBounds;
			if (Surface.Data->IsBounded())
			{
				const FBox Bounds = Surface.Data->GetBounds();
				Over.Min.X = FMath::Max(Over.Min.X, Bounds.Min.X);
				Over.Min.Y = FMath::Max(Over.Min.Y, Bounds.Min.Y);
				Over.Max.X = FMath::Min(Over.Max.X, Bounds.Max.X);
				Over.Max.Y = FMath::Min(Over.Max.Y, Bounds.Max.Y);
				if (Over.Min.X >= Over.Max.X || Over.Min.Y >= Over.Max.Y)
				{
					continue;
				}
			}

			const bool bRead = Surface.Areas.ContainsByPredicate([&Over](const FBox& Area)
			{
				return Area.Min.X <= Over.Min.X && Area.Min.Y <= Over.Min.Y && Area.Max.X >= Over.Max.X && Area.Max.Y >= Over.Max.Y;
			});
			if (!bRead)
			{
				return true;
			}
		}
		return false;
	}

	void FColliderSources::Bake(FPCGExContext* InContext, const FColliderBakeSettings& InSettings, const FCollisionResolver& InResolver, FColliders& OutColliders) const
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FColliderSources::Bake);

		TArray<TSharedPtr<const FGeometry>> AssetGeometries;
		AssetGeometries.SetNum(Assets.Num());
		ParallelFor(Assets.Num(), [&](const int32 i)
		{
			if (!InContext->IsWorkCancelled())
			{
				AssetGeometries[i] = FGeometry::Make(*Assets[i].Source);
			}
		}, EParallelForFlags::Unbalanced);

		for (const FPoints& PointCollider : Points)
		{
			const UPCGBasePointData* PointData = PointCollider.Data;
			const TConstPCGValueRange<FTransform> Transforms = PointData->GetConstTransformValueRange();
			const TConstPCGValueRange<FVector> BoundsMin = PointData->GetConstBoundsMinValueRange();
			const TConstPCGValueRange<FVector> BoundsMax = PointData->GetConstBoundsMaxValueRange();

			const TConstArrayView<FPointCollision> Collisions = InResolver.Get(PointCollider.Input);

			OutColliders.Shapes.Reserve(OutColliders.Shapes.Num() + PointData->GetNumPoints());
			for (int32 i = 0; i < PointData->GetNumPoints(); i++)
			{
				TSharedPtr<const FGeometry> Geometry;
				EPCGExBox3DFallback PointShape = InSettings.Fallback;
				if (Collisions.IsValidIndex(i))
				{
					Geometry = InResolver.GetGeometry(Collisions[i].Geometry);
					PointShape = Collisions[i].Shape;
				}
				else if (PointCollider.Meshes.IsValidIndex(i) && PointCollider.Meshes[i] != INDEX_NONE && FGeometry::HasVolume(Transforms[i].GetScale3D()))
				{
					Geometry = AssetGeometries[PointCollider.Meshes[i]];
				}

				if (Geometry)
				{
					OutColliders.Placements.Add({Geometry, Transforms[i]});
				}
				else if (PointShape != EPCGExBox3DFallback::LeaveOut)
				{
					FBoundsShape& Shape = OutColliders.Shapes.AddDefaulted_GetRef();
					Shape.Set(Transforms[i], BoundsMin[i], BoundsMax[i]);
					Shape.Shape = GetBoundsShape(PointShape);
				}
			}
		}

		for (int32 i = 0; i < Assets.Num(); i++)
		{
			if (AssetGeometries[i])
			{
				for (const FTransform& Transform : Assets[i].Transforms)
				{
					OutColliders.Placements.Add({AssetGeometries[i], Transform});
				}
			}
		}

		OutColliders.Shapes.Append(Shapes);

		for (const UPCGDynamicMeshData* DynamicMesh : DynamicMeshes)
		{
			if (InContext->IsWorkCancelled())
			{
				return;
			}

			FTransform Transform;
			if (const TSharedPtr<const FGeometry> Geometry = ColliderSources::BakeDynamicMesh(DynamicMesh, Transform))
			{
				OutColliders.Placements.Add({Geometry, Transform});
			}
		}

		TArray<TPair<const UPCGSurfaceData*, FBox>> Areas;
		for (const FSurface& Surface : Surfaces)
		{
			for (const FBox& Area : Surface.Areas)
			{
				Areas.Emplace(Surface.Data, Area);
			}
		}

		std::atomic<bool> bCoarser{false};
		TArray<FColliders::FPlacement> SurfacePlacements;
		SurfacePlacements.SetNum(Areas.Num());
		ParallelFor(Areas.Num(), [&](const int32 i)
		{
			if (!InContext->IsWorkCancelled())
			{
				SurfacePlacements[i].Geometry = ColliderSources::BakeSurface(InContext, Areas[i].Key, Areas[i].Value, InSettings, SurfacePlacements[i].Transform, bCoarser);
			}
		}, EParallelForFlags::Unbalanced);

		for (FColliders::FPlacement& Placement : SurfacePlacements)
		{
			if (Placement.Geometry)
			{
				OutColliders.Placements.Add(MoveTemp(Placement));
			}
		}

		if (bCoarser)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FTEXT("Points cover too large an area for the surface resolution, so some surfaces were read at a lower one. Increase Surface Resolution, reduce Surface Margin, or split the points into inputs that are far apart."));
		}
	}
}
