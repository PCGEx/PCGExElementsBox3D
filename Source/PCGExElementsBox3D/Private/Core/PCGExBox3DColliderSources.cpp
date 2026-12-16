// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DColliderSources.h"

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGModule.h"
#include "PCGPoint.h"
#include "UDynamicMesh.h"
#include "Async/ParallelFor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExContext.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGCollisionShapeData.h"
#include "Data/PCGCollisionWrapperData.h"
#include "Data/PCGDynamicMeshData.h"
#include "Data/PCGExPointIO.h"
#include "Data/PCGLandscapeData.h"
#include "Data/PCGPrimitiveData.h"
#include "Elements/PCGProjectionParams.h"
#include "Data/PCGSurfaceData.h"
#include "Data/PCGWorldData.h"
#include "DynamicMesh/DynamicMesh3.h"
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
				OutShape.Shape = EPCGExBox3DShape::Box;
				OutShape.HalfSize = Shape.GetBox();
			}
			else if (Shape.IsSphere())
			{
				OutShape.Shape = EPCGExBox3DShape::Sphere;
				OutShape.HalfSize = FVector(Shape.GetSphereRadius());
			}
			else if (Shape.IsCapsule())
			{
				const double Radius = Shape.GetCapsuleRadius();
				OutShape.Shape = EPCGExBox3DShape::Capsule;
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

			FGeometrySource Source;
			FGeometrySource::FTriangles& Triangles = Source.Triangles.AddDefaulted_GetRef();

			InData->GetDynamicMesh()->ProcessMesh([&](const UE::Geometry::FDynamicMesh3& Mesh)
			{
				// Vertices are in world space, and Box3D stores them as floats: keep them close to the origin.
				const FVector Center = Mesh.GetBounds().Center();
				OutTransform = FTransform(Center);

				// Ids can have holes.
				TArray<int32> Remap;
				Remap.Init(INDEX_NONE, Mesh.MaxVertexID());
				Triangles.Vertices.Reserve(Mesh.VertexCount());
				for (const int32 VertexId : Mesh.VertexIndicesItr())
				{
					const FVector Vertex = Mesh.GetVertex(VertexId) - Center;
					if (!Vertex.ContainsNaN())
					{
						Remap[VertexId] = Triangles.Vertices.Add(Vertex);
					}
				}

				Triangles.Indices.Reserve(Mesh.TriangleCount() * 3);
				for (const int32 TriangleId : Mesh.TriangleIndicesItr())
				{
					const UE::Geometry::FIndex3i Triangle = Mesh.GetTriangle(TriangleId);
					const int32 A = Remap[Triangle.A];
					const int32 B = Remap[Triangle.B];
					const int32 C = Remap[Triangle.C];
					if (A != INDEX_NONE && B != INDEX_NONE && C != INDEX_NONE)
					{
						Triangles.Indices.Append({A, B, C});
					}
				}
			});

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

	int32 FColliderSources::CaptureAsset(const UBodySetup* InBodySetup, const ECollisionPreference InPreference, TMap<FAssetKey, int32>& InOutCaptured)
	{
		check(IsInGameThread());

		const FAssetKey Key(InBodySetup, InPreference);
		if (const int32* Existing = InOutCaptured.Find(Key))
		{
			return *Existing;
		}

		int32 Index = INDEX_NONE;
		TUniquePtr<FGeometrySource> Source = MakeUnique<FGeometrySource>();
		if (Source->Capture(InBodySetup, InPreference))
		{
			Index = Assets.Num();
			Assets.AddDefaulted_GetRef().Source = MoveTemp(Source);
		}
		return InOutCaptured.Add(Key, Index);
	}

	bool FColliderSources::GatherPrimitive(const UPCGPrimitiveData* InData, TMap<FAssetKey, int32>& InOutCaptured)
	{
		check(IsInGameThread());

		UPrimitiveComponent* Component = InData->GetComponent().Get();
		const UBodySetup* BodySetup = Component ? Component->GetBodySetup() : nullptr;
		if (!BodySetup)
		{
			return false;
		}

		const int32 Index = CaptureAsset(BodySetup, ECollisionPreference::Simple, InOutCaptured);
		if (Index == INDEX_NONE)
		{
			return false;
		}

		TArray<FTransform>& Transforms = Assets[Index].Transforms;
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
		PointCollider.bUsesAssets = true;
		PointCollider.Meshes.Init(INDEX_NONE, PointData->GetNumPoints());
		for (int32 i = 0; i < PointCollider.Meshes.Num(); i++)
		{
			const FBodyInstance* Body = Wrapper.GetBodyInstance(i);
			if (const UBodySetup* BodySetup = Body ? Body->GetBodySetup() : nullptr)
			{
				PointCollider.Meshes[i] = CaptureAsset(BodySetup, Preference, InOutCaptured);
			}
		}
	}

	void FColliderSources::ReadMeshes(
		FPCGExContext* InContext, const FMeshSelection& InSelection, PCGExCollections::FPickUnpacker* InUnpacker, FMeshLibrary& InOutLibrary)
	{
		for (FPoints& PointCollider : Points)
		{
			if (PointCollider.bUsesAssets)
			{
				continue;
			}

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

			OutColliders.Shapes.Reserve(OutColliders.Shapes.Num() + PointData->GetNumPoints());
			for (int32 i = 0; i < PointData->GetNumPoints(); i++)
			{
				if (!PointCollider.Meshes.IsEmpty())
				{
					const int32 Mesh = PointCollider.Meshes[i];
					const FVector Scale = Transforms[i].GetScale3D();

					TSharedPtr<const FGeometry> Geometry;
					if (!PointCollider.bUsesAssets)
					{
						Geometry = InLibrary.Get(Mesh, Scale);
					}
					else if (Mesh != INDEX_NONE && FGeometry::HasVolume(Scale))
					{
						Geometry = AssetGeometries[Mesh];
					}

					if (Geometry)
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
