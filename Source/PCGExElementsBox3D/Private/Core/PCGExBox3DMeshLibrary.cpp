// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DMeshLibrary.h"

#include "PCGExCoreMacros.h"
#include "PCGModule.h"
#include "Async/ParallelFor.h"
#include "Core/PCGExAssetCollection.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExBox3DGeometrySource.h"
#include "Core/PCGExContext.h"
#include "Data/PCGExAttributeBroadcaster.h"
#include "Data/PCGExPointIO.h"
#include "Engine/StaticMesh.h"
#include "Helpers/PCGExCollectionsHelpers.h"

namespace PCGExBox3D
{
	FMeshLibrary::FMeshLibrary() = default;
	FMeshLibrary::~FMeshLibrary() = default;

	int32 FMeshLibrary::Register(const FSoftObjectPath& InPath, const bool bInMoving)
	{
		const TPair<FSoftObjectPath, bool> Key(InPath, bInMoving);
		if (const int32* Existing = Indices.Find(Key))
		{
			return *Existing;
		}

		const int32 Index = Meshes.AddDefaulted();
		Meshes[Index].Path = InPath;
		Meshes[Index].bMoving = bInMoving;
		Indices.Add(Key, Index);
		return Index;
	}

	TArray<int32> FMeshLibrary::ReadPoints(
		FPCGExContext* InContext, const TSharedRef<PCGExData::FPointIO>& InPoints, const FMeshSelection& InSelection,
		PCGExCollections::FPickUnpacker* InUnpacker, const bool bInMoving)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FMeshLibrary::ReadPoints);

		TArray<int32> Result;
		if (InSelection.Source == EPCGExBox3DCollisionSource::Bounds)
		{
			return Result;
		}

		Result.Init(INDEX_NONE, InPoints->GetNum());

		// Points that share a value share a mesh: each one is only looked up once.
		auto Read = [&]<typename T>(T, auto&& GetMesh)
		{
			const TSharedPtr<PCGExData::TAttributeBroadcaster<T>> Reader = MakeShared<PCGExData::TAttributeBroadcaster<T>>();
			if (!Reader->Prepare(InSelection.AttributeName, InPoints))
			{
				PCGEX_LOG_WARN_ATTR_C(InContext, Collision, InSelection.AttributeName)
				return;
			}

			TArray<T> Values;
			T Min = T{};
			T Max = T{};
			Reader->GrabAndDump(Values, false, Min, Max);

			TMap<T, int32> Known;
			for (int32 i = 0; i < FMath::Min(Values.Num(), Result.Num()); i++)
			{
				const int32* Existing = Known.Find(Values[i]);
				Result[i] = Existing ? *Existing : Known.Add(Values[i], GetMesh(Values[i]));
			}
		};

		if (InSelection.Source == EPCGExBox3DCollisionSource::CollectionMap)
		{
			if (!InUnpacker)
			{
				return Result;
			}

			Read(int64{}, [&](const int64 Hash)
			{
				int16 SecondaryIndex = 0;
				const FPCGExEntryAccessResult Pick = InUnpacker->ResolveEntry(static_cast<uint64>(Hash), SecondaryIndex);
				const bool bIsMesh = Pick.IsValid() && !Pick.Entry->bIsSubCollection && Pick.Entry->IsType(PCGExAssetCollection::TypeIds::Mesh);
				return bIsMesh && Pick.Entry->Staging.Path.IsValid() ? Register(Pick.Entry->Staging.Path, bInMoving) : INDEX_NONE;
			});
		}
		else
		{
			Read(FSoftObjectPath(), [&](const FSoftObjectPath& Path) { return Path.IsValid() ? Register(Path, bInMoving) : INDEX_NONE; });
		}

		return Result;
	}

	void FMeshLibrary::AddDependencies(FPCGExContext* InContext) const
	{
		for (const FMesh& Mesh : Meshes)
		{
			InContext->AddAssetDependency(Mesh.Path);
		}
	}

	void FMeshLibrary::Capture(FPCGExContext* InContext)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FMeshLibrary::Capture);

		if (Meshes.IsEmpty())
		{
			return;
		}

		// In the editor, a mesh that is still compiling only hands out its collision here.
		check(IsInGameThread());

		TArray<FString> Missing;
		for (FMesh& Mesh : Meshes)
		{
			const UStaticMesh* StaticMesh = Cast<UStaticMesh>(InContext->ResolveObject_AnyThread(Mesh.Path));

			TUniquePtr<FGeometrySource> Source = MakeUnique<FGeometrySource>();
			if (StaticMesh && Source->Capture(StaticMesh->GetBodySetup(), Mesh.bMoving ? ECollisionPreference::Moving : ECollisionPreference::Simple))
			{
				Mesh.Source = MoveTemp(Source);
			}
			else
			{
				Missing.AddUnique(Mesh.Path.GetAssetName());
			}
		}

		if (!Missing.IsEmpty())
		{
			const int32 NumMissing = Missing.Num();
			Missing.SetNum(FMath::Min(NumMissing, 5));
			PCGEX_LOG_INVALID_INPUT(InContext, FText::Format(
				FTEXT("{0} mesh(es) could not be loaded or have no collision, so their points use the fallback: {1}"),
				FText::AsNumber(NumMissing), FText::FromString(FString::Join(Missing, TEXT(", ")) + (NumMissing > Missing.Num() ? TEXT("...") : TEXT("")))));
		}
	}

	void FMeshLibrary::Build()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FMeshLibrary::Build);

		ParallelFor(Meshes.Num(), [this](const int32 i)
		{
			if (Meshes[i].Source)
			{
				Meshes[i].Geometry = MakeGeometry(*Meshes[i].Source);
				Meshes[i].Source.Reset();
			}
		}, EParallelForFlags::Unbalanced);
	}

	TSharedPtr<const FGeometry> FMeshLibrary::Get(const int32 InIndex, const FVector& InScale) const
	{
		return Meshes.IsValidIndex(InIndex) && FGeometry::HasVolume(InScale) ? Meshes[InIndex].Geometry : nullptr;
	}
}
