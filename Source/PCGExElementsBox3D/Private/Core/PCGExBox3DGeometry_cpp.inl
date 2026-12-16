// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DGeometry.h"

#include "UDynamicMesh.h"
#include "Box3D/Box3DConversion.h"
#include "Components/DynamicMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PrimitiveComponent.h"
#include "DynamicMesh/DynamicMesh3.h"
#include "PhysicsEngine/BodySetup.h"

namespace PCGExBox3D
{
#pragma region FBodySink

	void FBodySink::Add(const b3HullData& InHull)
	{
		b3CreateHullShape(BodyId, &Def, &InHull);
	}

	void FBodySink::AddScaled(const b3HullData& InHull, const b3Vec3& InScale)
	{
		b3CreateTransformedHullShape(BodyId, &Def, &InHull, b3Transform_identity, InScale);
	}

	void FBodySink::Add(const b3Sphere& InSphere)
	{
		b3CreateSphereShape(BodyId, &Def, &InSphere);
	}

	void FBodySink::Add(const b3Capsule& InCapsule)
	{
		b3CreateCapsuleShape(BodyId, &Def, &InCapsule);
	}

	void FBodySink::Add(const b3MeshData& InMesh, const b3Vec3& InScale)
	{
		b3CreateMeshShape(BodyId, &Def, &InMesh, InScale);
	}

	void FBodySink::Add(const b3HeightFieldData& InHeightField)
	{
		b3CreateHeightFieldShape(BodyId, &Def, &InHeightField);
	}

#pragma endregion

#pragma region FHullStore

	FHullStore::~FHullStore()
	{
		for (b3HullData* Hull : Hulls)
		{
			b3DestroyHull(Hull);
		}
	}

	const b3HullData* FHullStore::Add(const b3HullData& InHull)
	{
		return Hulls.Add_GetRef(b3CloneHull(&InHull));
	}

	const b3HullData* FHullStore::AddScaled(const b3HullData& InHull, const b3Vec3& InScale)
	{
		const FScaledHull Key(&InHull, FVector3f(InScale.x, InScale.y, InScale.z));
		if (b3HullData* const* Existing = ScaledHulls.Find(Key))
		{
			return *Existing;
		}

		b3HullData* Hull = ScaledHulls.Add(Key, b3CloneAndTransformHull(&InHull, b3Transform_identity, InScale));
		if (Hull)
		{
			Hulls.Add(Hull);
		}
		return Hull;
	}

#pragma endregion

	void AddSphere(IShapeSink& OutSink, const FVector& Center, const double Radius)
	{
		OutSink.Add(b3Sphere{Convert::Vector(Center), static_cast<float>(FMath::Max(Radius, MinHalfSize) * Convert::ToMeters)});
	}

	void AddCapsule(IShapeSink& OutSink, const FVector& A, const FVector& B, const double Radius)
	{
		if (FVector::Dist(A, B) <= MinHalfSize * 2)
		{
			AddSphere(OutSink, (A + B) * 0.5, Radius + FVector::Dist(A, B) * 0.5);
			return;
		}

		OutSink.Add(b3Capsule{Convert::Vector(A), Convert::Vector(B), static_cast<float>(FMath::Max(Radius, MinHalfSize) * Convert::ToMeters)});
	}

	void AddBounds(IShapeSink& OutSink, const FBoundsShape& InShape)
	{
		const FVector HalfSize = InShape.HalfSize.ComponentMax(FVector(MinHalfSize));

		switch (InShape.Shape)
		{
		case EShape::Sphere:
			AddSphere(OutSink, InShape.Center, HalfSize.GetMax());
			break;

		case EShape::Capsule:
			{
				const int32 Axis = HalfSize.X >= HalfSize.Y && HalfSize.X >= HalfSize.Z ? 0 : HalfSize.Y >= HalfSize.Z ? 1 : 2;
				const double Radius = FMath::Max(HalfSize[(Axis + 1) % 3], HalfSize[(Axis + 2) % 3]);

				FVector Offset = FVector::ZeroVector;
				Offset[Axis] = HalfSize[Axis] - Radius;
				AddCapsule(OutSink, InShape.Center - Offset, InShape.Center + Offset, Radius);
				break;
			}

		default:
			ensureMsgf(false, TEXT("Unknown Box3D shape, using a box."));
			[[fallthrough]];
		case EShape::Box:
			{
				const FVector Half = HalfSize * Convert::ToMeters;
				const b3BoxHull Hull = b3MakeOffsetBoxHull(
					static_cast<float>(Half.X), static_cast<float>(Half.Y), static_cast<float>(Half.Z),
					Convert::Vector(InShape.Center));
				OutSink.Add(Hull.base);
				break;
			}
		}
	}

#pragma region FGeometrySource

	namespace GeometrySource
	{
		/** Whether all points are on one plane: Box3D cannot make a hull out of them. */
		bool IsFlat(const TArray<FVector>& InPoints)
		{
			FVector Axis = FVector::ZeroVector;
			for (const FVector& Point : InPoints)
			{
				const FVector Offset = Point - InPoints[0];
				Axis = Offset.SizeSquared() > Axis.SizeSquared() ? Offset : Axis;
			}

			FVector Normal = FVector::ZeroVector;
			for (const FVector& Point : InPoints)
			{
				const FVector Cross = FVector::CrossProduct(Axis, Point - InPoints[0]);
				Normal = Cross.SizeSquared() > Normal.SizeSquared() ? Cross : Normal;
			}
			Normal = Normal.GetSafeNormal();

			double Thickness = 0;
			for (const FVector& Point : InPoints)
			{
				Thickness = FMath::Max(Thickness, FMath::Abs(FVector::DotProduct(Normal, Point - InPoints[0])));
			}
			return Thickness <= Axis.Size() * UE_KINDA_SMALL_NUMBER * 0.1;
		}
	}

	bool FGeometrySource::Capture(const UBodySetup* InBodySetup, const ECollisionPreference InPreference)
	{
		if (!InBodySetup)
		{
			return false;
		}

		Meshes = InBodySetup->TriMeshGeometries;
		Meshes.RemoveAll([](const Chaos::FTriangleMeshImplicitObjectPtr& Mesh) { return !Mesh; });

		bWrapMeshes = InPreference == ECollisionPreference::Moving;

		const bool bPreferMeshes = InPreference == ECollisionPreference::Complex
			|| (InPreference == ECollisionPreference::Simple && InBodySetup->GetCollisionTraceFlag() == CTF_UseComplexAsSimple);
		if (bPreferMeshes && !Meshes.IsEmpty())
		{
			return true;
		}

		const FKAggregateGeom& Geometry = InBodySetup->AggGeom;

		// A flat hull cannot hold anything. Without it, a flat mesh like the engine's plane uses its triangles.
		auto AddHull = [this](TArray<FVector>&& InPoints)
		{
			if (!GeometrySource::IsFlat(InPoints))
			{
				Hulls.Add(MoveTemp(InPoints));
			}
		};

		for (const FKConvexElem& Convex : Geometry.ConvexElems)
		{
			if (Convex.VertexData.Num() >= 4)
			{
				const FTransform Transform = Convex.GetTransform();
				TArray<FVector> Points;
				Points.Reserve(Convex.VertexData.Num());
				for (const FVector& Vertex : Convex.VertexData)
				{
					Points.Add(Transform.TransformPosition(Vertex));
				}
				AddHull(MoveTemp(Points));
			}
		}

		for (const FKBoxElem& Box : Geometry.BoxElems)
		{
			const FTransform Transform = Box.GetTransform();
			TArray<FVector> Points;
			Points.Reserve(8);
			for (int32 Corner = 0; Corner < 8; Corner++)
			{
				Points.Add(Transform.TransformPosition(FVector(
					(Corner & 1 ? 0.5 : -0.5) * Box.X,
					(Corner & 2 ? 0.5 : -0.5) * Box.Y,
					(Corner & 4 ? 0.5 : -0.5) * Box.Z)));
			}
			AddHull(MoveTemp(Points));
		}

		for (const FKSphereElem& Sphere : Geometry.SphereElems)
		{
			Spheres.Add({Sphere.Center, Sphere.Radius});
		}

		for (const FKSphylElem& Sphyl : Geometry.SphylElems)
		{
			const FTransform Transform = Sphyl.GetTransform();
			const FVector End(0, 0, Sphyl.Length * 0.5);
			Capsules.Add({Transform.TransformPosition(-End), Transform.TransformPosition(End), Sphyl.Radius});
		}

		// Box3D has no tapered capsule. The larger end keeps bodies out of it.
		for (const FKTaperedCapsuleElem& Tapered : Geometry.TaperedCapsuleElems)
		{
			const FTransform Transform = Tapered.GetTransform();
			const FVector End(0, 0, Tapered.Length * 0.5);
			Capsules.Add({Transform.TransformPosition(-End), Transform.TransformPosition(End), FMath::Max(Tapered.Radius0, Tapered.Radius1)});
		}

		if (!Hulls.IsEmpty() || !Spheres.IsEmpty() || !Capsules.IsEmpty())
		{
			Meshes.Reset();
			return true;
		}

		return !Meshes.IsEmpty();
	}

	bool FGeometrySource::Capture(UPrimitiveComponent* InComponent, const ECollisionPreference InPreference)
	{
		check(IsInGameThread());

		if (!InComponent)
		{
			return false;
		}
		if (Capture(InComponent->GetBodySetup(), InPreference))
		{
			return true;
		}

		bWrapMeshes = InPreference == ECollisionPreference::Moving;
		UDynamicMeshComponent* DynamicMesh = Cast<UDynamicMeshComponent>(InComponent);
		return DynamicMesh && AppendDynamicMesh(DynamicMesh->GetDynamicMesh());
	}

	void ForEachPlacement(const UPrimitiveComponent* InComponent, const TFunctionRef<void(const FTransform&)> InCallback)
	{
		check(IsInGameThread());

		const UInstancedStaticMeshComponent* Instances = Cast<UInstancedStaticMeshComponent>(InComponent);
		if (!Instances)
		{
			InCallback(InComponent->GetComponentTransform());
			return;
		}

		const int32 NumInstances = Instances->GetInstanceCount();
		for (int32 i = 0; i < NumInstances; i++)
		{
			FTransform Transform;
			if (Instances->GetInstanceTransform(i, Transform, /*bWorldSpace=*/true))
			{
				InCallback(Transform);
			}
		}
	}

	bool FGeometrySource::IsEmpty() const
	{
		return Hulls.IsEmpty() && Spheres.IsEmpty() && Capsules.IsEmpty() && Meshes.IsEmpty() && Triangles.IsEmpty();
	}

	bool FGeometrySource::AppendDynamicMesh(const UDynamicMesh* InMesh, const FVector& InOffset)
	{
		if (!InMesh)
		{
			return false;
		}

		FTriangles New;
		InMesh->ProcessMesh([&New, &InOffset](const UE::Geometry::FDynamicMesh3& Mesh)
		{
			// Ids can have holes.
			TArray<int32> Remap;
			Remap.Init(INDEX_NONE, Mesh.MaxVertexID());
			New.Vertices.Reserve(Mesh.VertexCount());
			for (const int32 VertexId : Mesh.VertexIndicesItr())
			{
				const FVector Vertex = Mesh.GetVertex(VertexId) + InOffset;
				if (!Vertex.ContainsNaN())
				{
					Remap[VertexId] = New.Vertices.Add(Vertex);
				}
			}

			New.Indices.Reserve(Mesh.TriangleCount() * 3);
			for (const int32 TriangleId : Mesh.TriangleIndicesItr())
			{
				const UE::Geometry::FIndex3i Triangle = Mesh.GetTriangle(TriangleId);
				const int32 A = Remap[Triangle.A];
				const int32 B = Remap[Triangle.B];
				const int32 C = Remap[Triangle.C];
				if (A != INDEX_NONE && B != INDEX_NONE && C != INDEX_NONE)
				{
					New.Indices.Append({A, B, C});
				}
			}
		});

		if (New.Indices.IsEmpty())
		{
			return false;
		}
		Triangles.Add(MoveTemp(New));
		return true;
	}

	void FGeometrySource::WrapMeshes()
	{
		for (const Chaos::FTriangleMeshImplicitObjectPtr& Mesh : Meshes)
		{
			const auto& Particles = Mesh->Particles();
			TArray<FVector>& Points = Hulls.AddDefaulted_GetRef();
			Points.Reserve(static_cast<int32>(Particles.Size()));
			for (uint32 i = 0; i < Particles.Size(); i++)
			{
				Points.Add(FVector(Particles.GetX(i)));
			}
		}
		for (FTriangles& Mesh : Triangles)
		{
			Hulls.Add(MoveTemp(Mesh.Vertices));
		}
		Meshes.Reset();
		Triangles.Reset();
		bWrapMeshes = false;
	}

	void FGeometrySource::Append(const FGeometrySource& InOther, const FTransform& InFrom, const FTransform& InTo)
	{
		if (InOther.bWrapMeshes)
		{
			FGeometrySource Wrapped = InOther;
			Wrapped.WrapMeshes();
			Append(Wrapped, InFrom, InTo);
			return;
		}

		if (InFrom.Equals(InTo, 0))
		{
			Hulls.Append(InOther.Hulls);
			Spheres.Append(InOther.Spheres);
			Capsules.Append(InOther.Capsules);
			Meshes.Append(InOther.Meshes);
			Triangles.Append(InOther.Triangles);
			return;
		}

		auto Move = [&InFrom, &InTo](const FVector& Point) { return InTo.InverseTransformPosition(InFrom.TransformPosition(Point)); };

		// Like everywhere else, the smallest scale wins: round shapes cannot be squashed.
		const double RadiusScale = InFrom.GetScale3D().GetAbsMin() / FMath::Max(InTo.GetScale3D().GetAbsMin(), UE_DOUBLE_SMALL_NUMBER);

		for (const TArray<FVector>& Hull : InOther.Hulls)
		{
			TArray<FVector>& Points = Hulls.AddDefaulted_GetRef();
			Points.Reserve(Hull.Num());
			for (const FVector& Point : Hull)
			{
				Points.Add(Move(Point));
			}
		}
		for (const FSphere& Sphere : InOther.Spheres)
		{
			Spheres.Add({Move(Sphere.Center), Sphere.Radius * RadiusScale});
		}
		for (const FCapsule& Capsule : InOther.Capsules)
		{
			Capsules.Add({Move(Capsule.A), Move(Capsule.B), Capsule.Radius * RadiusScale});
		}

		// Mirroring turns triangles over.
		const bool bMirrored = InFrom.GetDeterminant() * InTo.GetDeterminant() < 0;
		auto AddTriangles = [&](TArray<FVector>&& InVertices, TArray<int32>&& InIndices, const bool bFlip)
		{
			for (FVector& Vertex : InVertices)
			{
				Vertex = Move(Vertex);
			}
			if (bFlip)
			{
				for (int32 i = 0; i + 2 < InIndices.Num(); i += 3)
				{
					Swap(InIndices[i + 1], InIndices[i + 2]);
				}
			}
			Triangles.Add({MoveTemp(InVertices), MoveTemp(InIndices)});
		};

		for (const FTriangles& Mesh : InOther.Triangles)
		{
			AddTriangles(CopyTemp(Mesh.Vertices), CopyTemp(Mesh.Indices), bMirrored);
		}

		for (const Chaos::FTriangleMeshImplicitObjectPtr& Mesh : InOther.Meshes)
		{
			const auto& Particles = Mesh->Particles();
			TArray<FVector> Vertices;
			Vertices.Reserve(static_cast<int32>(Particles.Size()));
			for (uint32 i = 0; i < Particles.Size(); i++)
			{
				Vertices.Add(FVector(Particles.GetX(i)));
			}

			TArray<int32> Indices;
			auto CopyIndices = [&Indices](const auto& InTriangles)
			{
				Indices.Reserve(InTriangles.Num() * 3);
				for (const auto& Triangle : InTriangles)
				{
					Indices.Append({static_cast<int32>(Triangle[0]), static_cast<int32>(Triangle[1]), static_cast<int32>(Triangle[2])});
				}
			};
			if (Mesh->Elements().RequiresLargeIndices())
			{
				CopyIndices(Mesh->Elements().GetLargeIndexBuffer());
			}
			else
			{
				CopyIndices(Mesh->Elements().GetSmallIndexBuffer());
			}

			// Chaos triangles face the opposite way.
			AddTriangles(MoveTemp(Vertices), MoveTemp(Indices), !bMirrored);
		}
	}

#pragma endregion

#pragma region FGeometry

	namespace Geometry
	{
		// Box3D refuses hulls past 254 half edges. With only triangles for faces, that is 44 vertices.
		constexpr int32 MaxHullVertices = 44;

		b3MeshData* MakeMesh(TArray<b3Vec3>& Vertices, TArray<int32>& Indices)
		{
			if (Indices.IsEmpty())
			{
				return nullptr;
			}

			b3MeshDef Def = {};
			Def.vertices = Vertices.GetData();
			Def.vertexCount = Vertices.Num();
			Def.indices = Indices.GetData();
			Def.triangleCount = Indices.Num() / 3;
			// Without adjacency, bodies catch on the edges between triangles.
			Def.identifyEdges = true;
			return b3CreateMesh(&Def, nullptr, 0);
		}

		b3MeshData* MakeMesh(const FGeometrySource::FTriangles& InTriangles)
		{
			TArray<b3Vec3> Vertices;
			Vertices.Reserve(InTriangles.Vertices.Num());
			for (const FVector& Vertex : InTriangles.Vertices)
			{
				Vertices.Add(Convert::Vector(Vertex));
			}

			// Facing the opposite way from Chaos triangles, these need no flip: mirroring Y already turns them over.
			TArray<int32> Indices = InTriangles.Indices;
			return MakeMesh(Vertices, Indices);
		}

		b3MeshData* MakeMesh(const Chaos::FTriangleMeshImplicitObject& InMesh)
		{
			const auto& Particles = InMesh.Particles();
			const int32 NumVertices = static_cast<int32>(Particles.Size());

			TArray<b3Vec3> Vertices;
			Vertices.Reserve(NumVertices);
			for (int32 i = 0; i < NumVertices; i++)
			{
				Vertices.Add(Convert::Vector(FVector(Particles.GetX(i))));
			}

			// Box3D only collides with the front of a triangle, and mirroring Y turns triangles over: flip them back.
			TArray<int32> Indices;
			auto AddTriangles = [&Indices](const auto& Triangles)
			{
				Indices.Reserve(Triangles.Num() * 3);
				for (const auto& Triangle : Triangles)
				{
					Indices.Add(static_cast<int32>(Triangle[0]));
					Indices.Add(static_cast<int32>(Triangle[2]));
					Indices.Add(static_cast<int32>(Triangle[1]));
				}
			};

			if (InMesh.Elements().RequiresLargeIndices())
			{
				AddTriangles(InMesh.Elements().GetLargeIndexBuffer());
			}
			else
			{
				AddTriangles(InMesh.Elements().GetSmallIndexBuffer());
			}

			return MakeMesh(Vertices, Indices);
		}
	}

	FGeometry::~FGeometry()
	{
		for (b3HullData* Hull : Hulls)
		{
			b3DestroyHull(Hull);
		}
		for (b3MeshData* Mesh : Meshes)
		{
			b3DestroyMesh(Mesh);
		}
		if (HeightField)
		{
			b3DestroyHeightField(HeightField);
		}
	}

	bool FGeometry::IsEmpty() const
	{
		return Hulls.IsEmpty() && Spheres.IsEmpty() && Capsules.IsEmpty() && Meshes.IsEmpty() && !HeightField;
	}

	TSharedPtr<const FGeometry> MakeGeometry(const FGeometrySource& InSource)
	{
		return FGeometry::Make(InSource);
	}

	TSharedPtr<const FGeometry> MakeGeometry(const FHeightGrid& InGrid)
	{
		return FGeometry::Make(InGrid);
	}

	TSharedPtr<const FGeometry> FGeometry::Make(const FGeometrySource& InSource)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FGeometry::MakeFromSource);

		if (InSource.bWrapMeshes && (!InSource.Meshes.IsEmpty() || !InSource.Triangles.IsEmpty()))
		{
			FGeometrySource Wrapped = InSource;
			Wrapped.WrapMeshes();
			return Make(Wrapped);
		}

		const TSharedPtr<FGeometry> New = MakeShareable(new FGeometry());

		auto AddHull = [&New](const TArray<b3Vec3>& Points)
		{
			if (b3HullData* Hull = b3CreateHull(Points.GetData(), Points.Num(), Geometry::MaxHullVertices))
			{
				New->Hulls.Add(Hull);
			}
		};

		TArray<b3Vec3> Converted;
		for (const TArray<FVector>& Points : InSource.Hulls)
		{
			Converted.Reset(Points.Num());
			for (const FVector& Point : Points)
			{
				Converted.Add(Convert::Vector(Point));
			}
			AddHull(Converted);
		}

		for (const Chaos::FTriangleMeshImplicitObjectPtr& Source : InSource.Meshes)
		{
			if (b3MeshData* Mesh = Geometry::MakeMesh(*Source))
			{
				New->Meshes.Add(Mesh);
			}
		}

		for (const FGeometrySource::FTriangles& Source : InSource.Triangles)
		{
			if (b3MeshData* Mesh = Geometry::MakeMesh(Source))
			{
				New->Meshes.Add(Mesh);
			}
		}

		New->Spheres = InSource.Spheres;
		New->Capsules = InSource.Capsules;

		return New->IsEmpty() ? nullptr : New;
	}

	TSharedPtr<const FGeometry> FGeometry::Make(const FHeightGrid& InGrid)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FGeometry::MakeFromGrid);

		const int32 NumNodes = InGrid.Num.X * InGrid.Num.Y;
		if (InGrid.Num.X < 2 || InGrid.Num.Y < 2 || InGrid.Heights.Num() != NumNodes || InGrid.Valid.Num() != NumNodes)
		{
			return nullptr;
		}

		float Min = MAX_flt;
		float Max = -MAX_flt;
		TArray<float> Heights;
		Heights.SetNumZeroed(NumNodes);
		for (int32 i = 0; i < NumNodes; i++)
		{
			if (InGrid.Valid[i])
			{
				Heights[i] = static_cast<float>(InGrid.Heights[i] * Convert::ToMeters);
				Min = FMath::Min(Min, Heights[i]);
				Max = FMath::Max(Max, Heights[i]);
			}
		}

		bool bAnyCell = false;
		TArray<uint8> Materials;
		Materials.Reserve((InGrid.Num.X - 1) * (InGrid.Num.Y - 1));
		for (int32 Y = 0; Y < InGrid.Num.Y - 1; Y++)
		{
			for (int32 X = 0; X < InGrid.Num.X - 1; X++)
			{
				const int32 Node = Y * InGrid.Num.X + X;
				const bool bComplete = InGrid.Valid[Node] && InGrid.Valid[Node + 1] && InGrid.Valid[Node + InGrid.Num.X] && InGrid.Valid[Node + InGrid.Num.X + 1];
				Materials.Add(bComplete ? 0 : B3_HEIGHT_FIELD_HOLE);
				bAnyCell |= bComplete;
			}
		}

		if (!bAnyCell)
		{
			return nullptr;
		}

		// Box3D spreads the grid over local X and Z, with heights along Y. GetLocalRotation stands it up.
		b3HeightFieldDef Def = {};
		Def.heights = Heights.GetData();
		Def.materialIndices = Materials.GetData();
		Def.scale = b3Vec3{static_cast<float>(InGrid.Step.X * Convert::ToMeters), 1.0f, static_cast<float>(InGrid.Step.Y * Convert::ToMeters)};
		Def.countX = InGrid.Num.X;
		Def.countZ = InGrid.Num.Y;
		Def.globalMinimumHeight = Min;
		Def.globalMaximumHeight = Max;

		const TSharedPtr<FGeometry> New = MakeShareable(new FGeometry());
		New->HeightField = b3CreateHeightField(&Def);
		return New;
	}

	b3Quat FGeometry::GetLocalRotation() const
	{
		// Quarter turn around X: the field's Y becomes up, and its Z becomes Unreal's Y once mirrored.
		return HeightField ? b3Quat{{UE_INV_SQRT_2, 0.0f, 0.0f}, UE_INV_SQRT_2} : b3Quat_identity;
	}

	namespace Geometry
	{
		/** Axes keep their scale through the Y mirror. */
		b3Vec3 ConvertScale(const FVector& Scale)
		{
			return {static_cast<float>(Scale.X), static_cast<float>(Scale.Y), static_cast<float>(Scale.Z)};
		}
	}

	void FGeometry::AddTo(IShapeSink& OutSink, const FVector& Scale) const
	{
		const double RadiusScale = Scale.GetAbsMin();

		for (const b3HullData* Hull : Hulls)
		{
			OutSink.AddScaled(*Hull, Geometry::ConvertScale(Scale));
		}
		for (const FGeometrySource::FSphere& Sphere : Spheres)
		{
			AddSphere(OutSink, Sphere.Center * Scale, Sphere.Radius * RadiusScale);
		}
		for (const FGeometrySource::FCapsule& Capsule : Capsules)
		{
			AddCapsule(OutSink, Capsule.A * Scale, Capsule.B * Scale, Capsule.Radius * RadiusScale);
		}
		AddTrianglesTo(OutSink, Scale);
	}

	void FGeometry::AddTrianglesTo(IShapeSink& OutSink, const FVector& Scale) const
	{
		for (const b3MeshData* Mesh : Meshes)
		{
			OutSink.Add(*Mesh, Geometry::ConvertScale(Scale));
		}
		if (HeightField)
		{
			OutSink.Add(*HeightField);
		}
	}

#pragma endregion
}
