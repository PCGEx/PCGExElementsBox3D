// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DColliderSources.h"

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGModule.h"
#include "PCGPoint.h"
#include "Async/ParallelFor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExContext.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExPointIO.h"
#include "Data/PCGLandscapeData.h"
#include "Data/PCGPrimitiveData.h"
#include "Elements/PCGProjectionParams.h"
#include "Data/PCGSurfaceData.h"
#include "Data/PCGWorldData.h"
#include "PhysicsEngine/BodySetup.h"

namespace PCGExBox3D
{
	namespace ColliderSources
	{
		// 2048 x 2048. Past this, the spacing grows instead.
		constexpr int64 MaxSurfaceNodes = 4194304;

		// Points falling from higher than this do not widen the area further, in centimeters.
		constexpr double MaxDropHeight = 20000;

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

		TSharedPtr<const FGeometry> BakeSurface(
			FPCGExContext* InContext, const UPCGSurfaceData* InSurface, const FBox& InArea, const FColliderBakeSettings& InSettings, FTransform& OutTransform, bool& bOutCoarser)
		{
			TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::BakeSurface);

			const FTransform Frame = GetGridFrame(InSurface);
			const FBox LocalArea = InArea.InverseTransformBy(Frame);

			FHeightGrid Grid;
			Grid.Step = FVector2D(FMath::Max(InSettings.SurfaceResolution, 1.0));

			// On a landscape, the grid falls on its vertices: at their spacing, the collision is exact.
			if (InSurface->IsA<UPCGLandscapeData>())
			{
				const FVector Quad = InSurface->GetTransform().GetScale3D().GetAbs();
				if (Quad.X > UE_KINDA_SMALL_NUMBER && Quad.Y > UE_KINDA_SMALL_NUMBER)
				{
					Grid.Step.X = Quad.X * FMath::Max(1.0, FMath::RoundToDouble(Grid.Step.X / Quad.X));
					Grid.Step.Y = Quad.Y * FMath::Max(1.0, FMath::RoundToDouble(Grid.Step.Y / Quad.Y));
				}
			}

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
	}

	FColliderSources::FColliderSources() = default;
	FColliderSources::~FColliderSources() = default;

	bool FColliderSources::NeedsGameThread(const FPCGContext* InContext, const FName InPin)
	{
		for (const FPCGTaggedData& Input : InContext->InputData.TaggedData)
		{
			if (Input.Pin == InPin && Cast<UPCGPrimitiveData>(Input.Data))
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
		TMap<const UObject*, int32> Captured;

		for (const FPCGTaggedData& Input : InContext->InputData.GetInputsByPin(InPin))
		{
			if (const UPCGBasePointData* PointData = Cast<UPCGBasePointData>(Input.Data))
			{
				Points.Add({PointData});
			}
			else if (const UPCGSurfaceData* SurfaceData = Cast<UPCGSurfaceData>(Input.Data))
			{
				Surfaces.Add({SurfaceData});
			}
			else if (const UPCGPrimitiveData* PrimitiveData = Cast<UPCGPrimitiveData>(Input.Data))
			{
				NumWithoutCollision += !GatherPrimitive(PrimitiveData, Captured);
			}
			else if (Input.Data)
			{
				NumUnsupported++;
			}
		}

		if (NumUnsupported)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FText::Format(
				FTEXT("{0} data on the Colliders pin cannot be used as a collider. Use points, surfaces or primitives."), FText::AsNumber(NumUnsupported)));
		}
		if (NumWithoutCollision)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FText::Format(
				FTEXT("{0} primitive(s) on the Colliders pin have no collision geometry. For a landscape, use its surface instead."), FText::AsNumber(NumWithoutCollision)));
		}
	}

	bool FColliderSources::GatherPrimitive(const UPCGPrimitiveData* InData, TMap<const UObject*, int32>& InOutCaptured)
	{
		check(IsInGameThread());

		UPrimitiveComponent* Component = InData->GetComponent().Get();
		const UBodySetup* BodySetup = Component ? Component->GetBodySetup() : nullptr;
		if (!BodySetup)
		{
			return false;
		}

		// Components using the same mesh share their geometry.
		int32 Index = INDEX_NONE;
		if (const int32* Existing = InOutCaptured.Find(BodySetup))
		{
			Index = *Existing;
		}
		else
		{
			TUniquePtr<FGeometrySource> Source = MakeUnique<FGeometrySource>();
			if (Source->Capture(BodySetup))
			{
				Index = Primitives.Num();
				Primitives.AddDefaulted_GetRef().Source = MoveTemp(Source);
			}
			InOutCaptured.Add(BodySetup, Index);
		}

		if (Index == INDEX_NONE)
		{
			return false;
		}

		TArray<FTransform>& Transforms = Primitives[Index].Transforms;
		if (const UInstancedStaticMeshComponent* Instances = Cast<UInstancedStaticMeshComponent>(Component))
		{
			const int32 NumInstances = Instances->GetInstanceCount();
			Transforms.Reserve(Transforms.Num() + NumInstances);
			for (int32 i = 0; i < NumInstances; i++)
			{
				FTransform Transform;
				if (Instances->GetInstanceTransform(i, Transform, /*bWorldSpace=*/true))
				{
					Transforms.Add(Transform);
				}
			}
		}
		else
		{
			Transforms.Add(Component->GetComponentTransform());
		}

		return true;
	}

	void FColliderSources::ReadMeshes(
		FPCGExContext* InContext, const FMeshSelection& InSelection, PCGExCollections::FPickUnpacker* InUnpacker, FMeshLibrary& InOutLibrary)
	{
		for (FPoints& PointCollider : Points)
		{
			if (const TSharedPtr<PCGExData::FPointIO> IO = PCGExData::NewPointIO(InContext, PointCollider.Data))
			{
				PointCollider.Meshes = InOutLibrary.ReadPoints(InContext, IO.ToSharedRef(), InSelection, InUnpacker, /*bInMoving=*/false);
			}
		}
	}

	void FColliderSources::SetSurfaceAreas(const FBox& InPointBounds, const double InMargin)
	{
		if (!InPointBounds.IsValid || InPointBounds.ContainsNaN())
		{
			return;
		}

		for (FSurface& Surface : Surfaces)
		{
			const bool bBounded = Surface.Data->IsBounded();
			const FBox Bounds = bBounded ? Surface.Data->GetBounds() : FBox(ForceInit);

			// How low an unbounded surface goes is unknown until it is read.
			const double Bottom = Bounds.IsValid ? FMath::Min(Bounds.Min.Z, InPointBounds.Min.Z) : InPointBounds.Min.Z;
			const double Drop = FMath::Clamp(InPointBounds.Max.Z - Bottom, 0.0, ColliderSources::MaxDropHeight);

			Surface.Area = InPointBounds.ExpandBy(FMath::Max(InMargin, 0.0) + Drop);

			// Height does not matter here: a surface far below still catches what falls.
			if (Bounds.IsValid)
			{
				Surface.Area.Min.X = FMath::Max(Surface.Area.Min.X, Bounds.Min.X);
				Surface.Area.Min.Y = FMath::Max(Surface.Area.Min.Y, Bounds.Min.Y);
				Surface.Area.Max.X = FMath::Min(Surface.Area.Max.X, Bounds.Max.X);
				Surface.Area.Max.Y = FMath::Min(Surface.Area.Max.Y, Bounds.Max.Y);
				if (Surface.Area.Min.X >= Surface.Area.Max.X || Surface.Area.Min.Y >= Surface.Area.Max.Y)
				{
					Surface.Area = FBox(ForceInit);
				}
			}
		}
	}

	TArray<uint64> FColliderSources::PrepareSurfaces(FPCGExContext* InContext) const
	{
		TArray<uint64> Tasks;
		for (const FSurface& Surface : Surfaces)
		{
			if (Surface.Area.IsValid)
			{
				Tasks.Append(Surface.Data->PrepareForSpatialQuery(InContext, Surface.Area));
			}
		}
		return Tasks;
	}

	bool FColliderSources::IsOverUnreadSurface(const FVector& InLocation) const
	{
		for (const FSurface& Surface : Surfaces)
		{
			const bool bExists = !Surface.Data->IsBounded() || Surface.Data->GetBounds().IsInsideXY(InLocation);
			if (bExists && !(Surface.Area.IsValid && Surface.Area.IsInsideXY(InLocation)))
			{
				return true;
			}
		}
		return false;
	}

	void FColliderSources::Bake(FPCGExContext* InContext, const FColliderBakeSettings& InSettings, const FMeshLibrary& InLibrary, FColliders& OutColliders) const
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FColliderSources::Bake);

		for (const FPoints& PointCollider : Points)
		{
			const UPCGBasePointData* PointData = PointCollider.Data;
			const TConstPCGValueRange<FTransform> Transforms = PointData->GetConstTransformValueRange();
			const TConstPCGValueRange<FVector> BoundsMin = PointData->GetConstBoundsMinValueRange();
			const TConstPCGValueRange<FVector> BoundsMax = PointData->GetConstBoundsMaxValueRange();

			OutColliders.Shapes.Reserve(OutColliders.Shapes.Num() + PointData->GetNumPoints());
			for (int32 i = 0; i < PointData->GetNumPoints(); i++)
			{
				if (!PointCollider.Meshes.IsEmpty())
				{
					if (const TSharedPtr<const FGeometry> Geometry = InLibrary.Get(PointCollider.Meshes[i], Transforms[i].GetScale3D()))
					{
						OutColliders.Placements.Add({Geometry, Transforms[i]});
						continue;
					}
					if (InSettings.Fallback == EPCGExBox3DFallback::Skip)
					{
						continue;
					}
				}

				FBoundsShape& Shape = OutColliders.Shapes.AddDefaulted_GetRef();
				Shape.Set(Transforms[i], BoundsMin[i], BoundsMax[i]);
				Shape.Shape = InSettings.PointShape;
			}
		}

		for (const FPrimitive& Primitive : Primitives)
		{
			if (InContext->IsWorkCancelled())
			{
				return;
			}

			if (const TSharedPtr<const FGeometry> Geometry = FGeometry::Make(*Primitive.Source))
			{
				for (const FTransform& Transform : Primitive.Transforms)
				{
					OutColliders.Placements.Add({Geometry, Transform});
				}
			}
		}

		bool bCoarser = false;
		for (const FSurface& Surface : Surfaces)
		{
			if (InContext->IsWorkCancelled())
			{
				return;
			}
			if (!Surface.Area.IsValid)
			{
				continue;
			}

			FTransform Transform;
			if (const TSharedPtr<const FGeometry> Geometry = ColliderSources::BakeSurface(InContext, Surface.Data, Surface.Area, InSettings, Transform, bCoarser))
			{
				OutColliders.Placements.Add({Geometry, Transform});
			}
		}

		if (bCoarser)
		{
			PCGEX_LOG_INVALID_INPUT(InContext, FTEXT("The area is too large for the surface resolution, so surfaces were read at a lower one. Use a larger spacing or a smaller margin."));
		}
	}
}
