// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DCollisionResolver.h"

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "UDynamicMesh.h"
#include "Async/ParallelFor.h"
#include "Components/DynamicMeshComponent.h"
#include "Core/PCGExAssetCollection.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExBox3DGeometrySource.h"
#include "Core/PCGExContext.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExAttributeBroadcaster.h"
#include "Data/PCGExPointIO.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "Helpers/PCGExCollectionsHelpers.h"
#include "Helpers/PCGExMetaHelpers.h"
#include "Helpers/PCGExStreamingHelpers.h"
#include "PhysicsEngine/BodySetup.h"

namespace PCGExBox3D
{
	namespace CollisionResolver
	{
		/** The name to read an attribute with: from the points if they have it, else from the data. None if neither does. */
		FName FindAttribute(const UPCGData* InData, const FName InName)
		{
			if (InName.IsNone())
			{
				return NAME_None;
			}
			if (PCGExMetaHelpers::HasAttribute(InData, PCGExMetaHelpers::GetAttributeIdentifier(InName, InData)))
			{
				return InName;
			}

			const FName DataName = FName(TEXT("@Data.") + InName.ToString());
			return !PCGExMetaHelpers::IsDataDomainAttribute(InName) && PCGExMetaHelpers::HasAttribute(InData, PCGExMetaHelpers::GetAttributeIdentifier(DataName, InData))
				? DataName
				: NAME_None;
		}

		bool Matches(const UPCGData* InData, const FPCGExBox3DCollisionSource& InSource)
		{
			for (const FName Name : InSource.GetAttributeNames())
			{
				if (!FindAttribute(InData, Name).IsNone())
				{
					return true;
				}
			}
			return false;
		}

		bool IsMapConnected(const FPCGContext* InContext)
		{
			return !InContext->InputData.GetParamsByPin(PCGExCollections::Labels::SourceCollectionMapLabel).IsEmpty();
		}

		/** False if the attribute cannot be read. */
		template <typename T>
		bool ReadValues(const FName InName, const TSharedRef<PCGExData::FPointIO>& InPoints, TArray<T>& OutValues)
		{
			const TSharedPtr<PCGExData::TAttributeBroadcaster<T>> Reader = MakeShared<PCGExData::TAttributeBroadcaster<T>>();
			if (!Reader->Prepare(FindAttribute(InPoints->GetIn(), InName), InPoints))
			{
				return false;
			}

			T Min = T{};
			T Max = T{};
			Reader->GrabAndDump(OutValues, false, Min, Max);
			return OutValues.Num() == InPoints->GetNum();
		}

		/**
		 * Whether each point wants complex collision. OutValues stays empty when they all want bConstant: without the attribute, the
		 * constant is used, as for any attribute a data is free not to have.
		 */
		bool ReadComplex(const FPCGExBox3DCollisionSource& InSource, const TSharedRef<PCGExData::FPointIO>& InPoints, TArray<bool>& OutValues)
		{
			const FPCGExInputShorthandSelectorBoolean& Setting = InSource.UseComplexCollision;
			if (Setting.Input == EPCGExInputValueType::Attribute)
			{
				const TSharedPtr<PCGExData::TAttributeBroadcaster<bool>> Reader = MakeShared<PCGExData::TAttributeBroadcaster<bool>>();
				const bool bIsAttribute = Setting.Attribute.GetSelection() == EPCGAttributePropertySelection::Attribute;
				const FName Name = bIsAttribute ? FindAttribute(InPoints->GetIn(), Setting.Attribute.GetAttributeName()) : NAME_None;
				if (bIsAttribute ? !Name.IsNone() && Reader->Prepare(Name, InPoints) : Reader->Prepare(Setting.Attribute, InPoints))
				{
					bool Min = false;
					bool Max = false;
					Reader->GrabAndDump(OutValues, false, Min, Max);
					if (OutValues.Num() == InPoints->GetNum())
					{
						return false;
					}
					OutValues.Reset();
				}
			}
			return Setting.Constant;
		}

		/** Empty for a value that says nothing. Name attributes say None when they were never set. */
		bool IsEmptyShape(const FString& InValue)
		{
			return InValue.IsEmpty() || InValue.Equals(TEXT("None"), ESearchCase::IgnoreCase);
		}

		bool ParseShape(const FString& InValue, EPCGExBox3DFallback& OutShape)
		{
			const TCHAR* Names[] = {TEXT("Box"), TEXT("Sphere"), TEXT("Capsule"), TEXT("LeaveOut")};
			const FString Value = InValue.TrimStartAndEnd().Replace(TEXT(" "), TEXT(""));
			for (int32 i = 0; i < UE_ARRAY_COUNT(Names); i++)
			{
				if (Value.Equals(Names[i], ESearchCase::IgnoreCase) || (Value.IsNumeric() && FCString::Atod(*Value) == i))
				{
					OutShape = static_cast<EPCGExBox3DFallback>(i);
					return true;
				}
			}
			return false;
		}

		FString Join(TArray<FString> InNames)
		{
			const int32 Num = InNames.Num();
			InNames.SetNum(FMath::Min(Num, 5));
			return FString::Join(InNames, TEXT(", ")) + (Num > InNames.Num() ? TEXT("...") : TEXT(""));
		}
	}

	EShape GetBoundsShape(const EPCGExBox3DFallback InShape)
	{
		switch (InShape)
		{
		case EPCGExBox3DFallback::Sphere:
			return EShape::Sphere;
		case EPCGExBox3DFallback::Capsule:
			return EShape::Capsule;
		default:
			ensureMsgf(false, TEXT("Unknown collision shape, using a box."));
			[[fallthrough]];
		case EPCGExBox3DFallback::LeaveOut:
		case EPCGExBox3DFallback::Box:
			return EShape::Box;
		}
	}

	FCollisionResolver::FCollisionResolver(FPCGExContext* InContext, const FPCGExBox3DCollisionDetails& InDetails)
		: Context(InContext), Details(InDetails)
	{
	}

	FCollisionResolver::~FCollisionResolver() = default;

	bool FCollisionResolver::NeedsGameThread(
		const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InDetails, const FName InPointsPin, const FName InCollidersPin)
	{
		const bool bHasMap = CollisionResolver::IsMapConnected(InContext);

		for (const FPCGTaggedData& Input : InContext->InputData.TaggedData)
		{
			const bool bColliders = Input.Pin == InCollidersPin;
			const UPCGBasePointData* Points = bColliders || Input.Pin == InPointsPin ? Cast<UPCGBasePointData>(Input.Data) : nullptr;
			if (!Points)
			{
				continue;
			}

			for (const FPCGExBox3DCollisionSource& Source : InDetails.Sources)
			{
				if (Source.Type != EPCGExBox3DSourceType::Shape
					&& (Source.Type != EPCGExBox3DSourceType::Staged || bHasMap)
					&& Source.IsUsedFor(bColliders)
					&& CollisionResolver::Matches(Points, Source))
				{
					return true;
				}
			}
		}
		return false;
	}

	void FCollisionResolver::Boot()
	{
		if (Details.HasStagedSource() && CollisionResolver::IsMapConnected(Context))
		{
			Unpacker = MakeShared<PCGExCollections::FPickUnpacker>();
			Unpacker->UnpackPin(Context, PCGExCollections::Labels::SourceCollectionMapLabel);
			if (!Unpacker->HasValidMapping())
			{
				Unpacker.Reset();
			}
		}
	}

	int32 FCollisionResolver::Register(const EKind InKind, const FSoftObjectPath& InPath, const bool bInMoving, const bool bInComplex, const int32 InActorSource)
	{
		const uint32 Hash = HashCombineFast(HashCombineFast(GetTypeHash(InPath), static_cast<uint32>(InKind)), HashCombineFast((bInMoving ? 1 : 0) | (bInComplex ? 2 : 0), GetTypeHash(InActorSource)));
		TArray<int32>& Candidates = EntriesByHash.FindOrAdd(Hash);
		for (const int32 Candidate : Candidates)
		{
			const FEntry& Entry = Entries[Candidate];
			if (Entry.Kind == InKind && Entry.bMoving == bInMoving && Entry.bComplex == bInComplex && Entry.ActorSource == InActorSource && Entry.Path == InPath)
			{
				return Candidate;
			}
		}

		const int32 Index = Entries.AddDefaulted();
		FEntry& Entry = Entries[Index];
		Entry.Kind = InKind;
		Entry.Path = InPath;
		Entry.bMoving = bInMoving;
		Entry.bComplex = bInComplex;
		Entry.ActorSource = InActorSource;
		Candidates.Add(Index);

		if (bLoaded && InKind == EKind::StaticMesh)
		{
			LateMeshes.Add(InPath);
		}
		return Index;
	}

	int32 FCollisionResolver::RegisterCompound(TArray<int32>&& InParts, const bool bInMoving)
	{
		if (InParts.Num() == 1)
		{
			return InParts[0];
		}

		uint32 Hash = GetTypeHash(InParts.Num());
		for (const int32 Part : InParts)
		{
			Hash = HashCombineFast(Hash, GetTypeHash(Part));
		}

		TArray<int32>& Candidates = EntriesByHash.FindOrAdd(Hash);
		for (const int32 Candidate : Candidates)
		{
			if (Entries[Candidate].Kind == EKind::Compound && Entries[Candidate].Parts == InParts)
			{
				return Candidate;
			}
		}

		const int32 Index = Entries.AddDefaulted();
		Entries[Index].Kind = EKind::Compound;
		Entries[Index].bMoving = bInMoving;
		Entries[Index].Parts = MoveTemp(InParts);
		Candidates.Add(Index);
		return Index;
	}

	int32 FCollisionResolver::Add(const TSharedRef<PCGExData::FPointIO>& InPoints, const bool bInColliders)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FCollisionResolver::Add);

		const int32 Index = Inputs.AddDefaulted();
		FInput& Input = Inputs[Index];
		Input.Points = InPoints;
		Input.bColliders = bInColliders;

		for (int32 i = 0; i < Details.Sources.Num(); i++)
		{
			const FPCGExBox3DCollisionSource& Source = Details.Sources[i];
			if (!Source.IsUsedFor(bInColliders) || !CollisionResolver::Matches(InPoints->GetIn(), Source))
			{
				continue;
			}
			if (Source.Type == EPCGExBox3DSourceType::Staged && !Unpacker)
			{
				bStagedWithoutMap = true;
				continue;
			}

			Input.Matches.Add(i);

			// Staging attributes are left for whatever spawns the points.
			if (!bInColliders && Source.Type != EPCGExBox3DSourceType::Staged)
			{
				for (const FName Name : Source.GetAttributeNames())
				{
					Context->AddConsumableAttributeName(CollisionResolver::FindAttribute(InPoints->GetIn(), Name));
				}
			}
		}

		const int32 NumPoints = InPoints->GetNum();
		Input.Collisions.SetNum(NumPoints);
		Input.Cursors.Init(0, NumPoints);

		TArray<int32> Pending;
		Pending.SetNumUninitialized(NumPoints);
		for (int32 i = 0; i < NumPoints; i++)
		{
			Pending[i] = i;
		}
		Resolve(Input, 0, MoveTemp(Pending));
		return Index;
	}

	void FCollisionResolver::Resolve(FInput& InInput, int32 InMatch, TArray<int32> InPending)
	{
		for (; InMatch < InInput.Matches.Num() && !InPending.IsEmpty(); InMatch++)
		{
			ReadSource(InInput, InMatch, InPending);
		}

		FPointCollision Fallback;
		Fallback.Shape = InInput.bColliders ? Details.ColliderFallback : Details.PointFallback;
		for (const int32 Point : InPending)
		{
			InInput.Collisions[Point] = Fallback;
			InInput.Cursors[Point] = InInput.Matches.Num();
		}
	}

	void FCollisionResolver::ReadSource(FInput& InInput, const int32 InMatch, TArray<int32>& InOutPending)
	{
		const int32 SourceIndex = InInput.Matches[InMatch];
		const FPCGExBox3DCollisionSource& Source = Details.Sources[SourceIndex];
		const TSharedRef<PCGExData::FPointIO> Points = InInput.Points.ToSharedRef();
		const bool bMoving = !InInput.bColliders;

		// Only colliders can be made of triangles.
		TArray<bool> ComplexValues;
		const bool bAllComplex = InInput.bColliders && Source.CanUseComplexCollision() && CollisionResolver::ReadComplex(Source, Points, ComplexValues);
		auto IsComplex = [&](const int32 Point) { return ComplexValues.IsEmpty() ? bAllComplex : ComplexValues[Point]; };

		// Keeps the points that GetCollision finds nothing for.
		auto Assign = [&](auto&& GetCollision)
		{
			int32 NumLeft = 0;
			for (const int32 Point : InOutPending)
			{
				FPointCollision Collision;
				Collision.Source = SourceIndex;
				Collision.Shape = InInput.bColliders ? Details.ColliderFallback : Details.PointFallback;
				if (GetCollision(Point, Collision))
				{
					InInput.Collisions[Point] = Collision;
					InInput.Cursors[Point] = InMatch;
				}
				else
				{
					InOutPending[NumLeft++] = Point;
				}
			}
			InOutPending.SetNum(NumLeft);
		};

		auto AssignObjects = [&](const FName AttributeName, const EKind Kind, const int32 ActorSource)
		{
			TArray<FSoftObjectPath> Paths;
			if (!CollisionResolver::ReadValues(AttributeName, Points, Paths))
			{
				return;
			}

			TMap<FSoftObjectPath, int32> Known[2];
			Assign([&](const int32 Point, FPointCollision& OutCollision)
			{
				const FSoftObjectPath& Path = Paths[Point];
				if (!Path.IsValid())
				{
					return false;
				}
				const bool bComplex = IsComplex(Point);
				const int32* Existing = Known[bComplex].Find(Path);
				OutCollision.Geometry = Existing ? *Existing : Known[bComplex].Add(Path, Register(Kind, Path, bMoving, bComplex, ActorSource));
				return true;
			});
		};

		switch (Source.Type)
		{
		case EPCGExBox3DSourceType::Shape:
			{
				TArray<FString> Values;
				if (!CollisionResolver::ReadValues(Source.ShapeAttributeName, Points, Values))
				{
					return;
				}
				Assign([&](const int32 Point, FPointCollision& OutCollision)
				{
					const FString& Value = Values[Point];
					if (CollisionResolver::IsEmptyShape(Value))
					{
						return false;
					}
					if (!CollisionResolver::ParseShape(Value, OutCollision.Shape))
					{
						NumUnknownShapes++;
						UnknownShape = Value;
						return false;
					}
					return true;
				});
				break;
			}

		case EPCGExBox3DSourceType::Staged:
			{
				TArray<TArray<int64>> Layers;
				for (const FName Name : Source.GetAttributeNames())
				{
					TArray<int64> Hashes;
					if (!CollisionResolver::FindAttribute(Points->GetIn(), Name).IsNone() && CollisionResolver::ReadValues(Name, Points, Hashes))
					{
						Layers.Add(MoveTemp(Hashes));
					}
				}

				enum class EPick : uint8 { Mesh, Other, Unmapped };
				TMap<int64, TPair<EPick, int32>> KnownPicks[2];
				auto Find = [&](const int64 Hash, const bool bComplex)
				{
					TMap<int64, TPair<EPick, int32>>& Known = KnownPicks[bComplex];
					if (const TPair<EPick, int32>* Existing = Known.Find(Hash))
					{
						return *Existing;
					}

					TPair<EPick, int32> Found(EPick::Unmapped, INDEX_NONE);
					int16 SecondaryIndex = 0;
					if (const FPCGExEntryAccessResult Pick = Unpacker->ResolveEntry(static_cast<uint64>(Hash), SecondaryIndex); Pick.IsValid())
					{
						const bool bIsMesh = !Pick.Entry->bIsSubCollection && Pick.Entry->IsType(PCGExAssetCollection::TypeIds::Mesh);
						Found.Key = EPick::Other;
						if (bIsMesh && Pick.Entry->Staging.Path.IsValid())
						{
							Found.Key = EPick::Mesh;
							Found.Value = Register(EKind::StaticMesh, Pick.Entry->Staging.Path, bMoving, bComplex);
						}
					}
					return Known.Add(Hash, Found);
				};

				Assign([&](const int32 Point, FPointCollision& OutCollision)
				{
					TArray<int32> Parts;
					for (const TArray<int64>& Hashes : Layers)
					{
						if (Hashes[Point] == 0)
						{
							continue;
						}
						const TPair<EPick, int32> Found = Find(Hashes[Point], IsComplex(Point));
						NumOtherEntries += Found.Key == EPick::Other;
						NumUnmapped += Found.Key == EPick::Unmapped;
						if (Found.Key == EPick::Mesh)
						{
							Parts.AddUnique(Found.Value);
						}
					}
					if (Parts.IsEmpty())
					{
						return false;
					}
					Parts.Sort();
					OutCollision.Geometry = RegisterCompound(MoveTemp(Parts), bMoving);
					return true;
				});
				break;
			}

		case EPCGExBox3DSourceType::MeshPath:
			AssignObjects(Source.MeshAttributeName, EKind::StaticMesh, INDEX_NONE);
			break;

		case EPCGExBox3DSourceType::Actor:
			AssignObjects(Source.ActorAttributeName, EKind::Actor, SourceIndex);
			break;

		case EPCGExBox3DSourceType::DynamicMesh:
			AssignObjects(Source.DynamicMeshAttributeName, EKind::DynamicMesh, INDEX_NONE);
			break;

		default:
			ensureMsgf(false, TEXT("Unknown collision source, ignoring it."));
			break;
		}
	}

	void FCollisionResolver::AddDependencies() const
	{
		for (const FEntry& Entry : Entries)
		{
			// The others live in the world: they are there already, or they are not.
			if (Entry.Kind == EKind::StaticMesh)
			{
				Context->AddAssetDependency(Entry.Path);
			}
		}
	}

	TSharedPtr<const FGeometrySource> FCollisionResolver::Capture(const FEntry& InEntry) const
	{
		const ECollisionPreference Preference = InEntry.bMoving
			? ECollisionPreference::Moving
			: InEntry.bComplex ? ECollisionPreference::Complex : ECollisionPreference::Simple;
		TSharedPtr<FGeometrySource> Result = MakeShared<FGeometrySource>();

		if (InEntry.Kind == EKind::Compound)
		{
			for (const int32 Part : InEntry.Parts)
			{
				if (Entries[Part].Source)
				{
					Result->Append(*Entries[Part].Source);
				}
			}
			return Result->IsEmpty() ? nullptr : Result;
		}

		UObject* Object = Context->ResolveObject_AnyThread(InEntry.Path);
		if (!Object)
		{
			return nullptr;
		}

		switch (InEntry.Kind)
		{
		case EKind::StaticMesh:
			{
				const UStaticMesh* StaticMesh = Cast<UStaticMesh>(Object);
				return StaticMesh && Result->Capture(StaticMesh->GetBodySetup(), Preference) ? Result : nullptr;
			}

		case EKind::DynamicMesh:
			{
				const UDynamicMesh* Mesh = Cast<UDynamicMesh>(Object);
				if (!Mesh)
				{
					const AActor* Actor = Cast<AActor>(Object);
					UDynamicMeshComponent* Component = Actor ? Actor->FindComponentByClass<UDynamicMeshComponent>() : Cast<UDynamicMeshComponent>(Object);
					Mesh = Component ? Component->GetDynamicMesh() : nullptr;
				}
				Result->bWrapMeshes = InEntry.bMoving;
				return Result->AppendDynamicMesh(Mesh) ? Result : nullptr;
			}

		case EKind::Actor:
			{
				const FPCGExBox3DCollisionSource& Options = Details.Sources[InEntry.ActorSource];

				TArray<UPrimitiveComponent*> Components;
				FTransform Origin = FTransform::Identity;
				if (const AActor* Actor = Cast<AActor>(Object))
				{
					Origin = Actor->GetActorTransform();

					TArray<AActor*> Actors;
					if (Options.bIncludeAttachedActors)
					{
						Actor->GetAttachedActors(Actors, /*bResetArray=*/true, /*bRecursivelyIncludeAttachedActors=*/true);
					}
					Actor->GetComponents(Components);
					for (const AActor* Attached : Actors)
					{
						TArray<UPrimitiveComponent*> More;
						Attached->GetComponents(More);
						Components.Append(More);
					}
				}
				else if (UPrimitiveComponent* Component = Cast<UPrimitiveComponent>(Object))
				{
					Origin = Component->GetComponentTransform();
					Components.Add(Component);
				}

				if (!FGeometry::HasVolume(Origin.GetScale3D()))
				{
					return nullptr;
				}

				for (UPrimitiveComponent* Component : Components)
				{
					if ((Options.bOnlyPhysicsCollision && !CollisionEnabledHasPhysics(Component->GetCollisionEnabled()))
						|| (!Options.ComponentTag.IsNone() && !Component->ComponentHasTag(Options.ComponentTag)))
					{
						continue;
					}

					FGeometrySource Own;
					if (Own.Capture(Component, Preference))
					{
						ForEachPlacement(Component, [&](const FTransform& Transform) { Result->Append(Own, Transform, Origin); });
					}
				}
				return Result->IsEmpty() ? nullptr : Result;
			}

		default:
			ensureMsgf(false, TEXT("Unknown kind of collision."));
			return nullptr;
		}
	}

	bool FCollisionResolver::IsUsable(const int32 InEntry, const FVector& InScale) const
	{
		return Entries[InEntry].Source && FGeometry::HasVolume(InScale);
	}

	void FCollisionResolver::Finish()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FCollisionResolver::Finish);

		bLoaded = true;

		// Each round sends points to a later source of their data, which can need more meshes.
		for (bool bAgain = !Entries.IsEmpty(); bAgain;)
		{
			// In the editor, a mesh that is still compiling only hands out its collision here. So do actors.
			check(IsInGameThread());

			for (const FSoftObjectPath& Path : LateMeshes)
			{
				PCGExHelpers::LoadBlockingTracked_AnyThread(Path, Context);
			}
			LateMeshes.Reset();

			// The parts of a compound always come before it.
			for (int32 i = 0; i < Entries.Num(); i++)
			{
				if (!Entries[i].bCaptured)
				{
					Entries[i].bCaptured = true;
					Entries[i].Source = Capture(Entries[i]);
				}
			}

			bAgain = false;
			for (FInput& Input : Inputs)
			{
				const TConstPCGValueRange<FTransform> Transforms = Input.Points->GetIn()->GetConstTransformValueRange();

				TArray<TArray<int32>> Unusable;
				Unusable.SetNum(Input.Matches.Num());
				for (int32 i = 0; i < Input.Collisions.Num(); i++)
				{
					const int32 Geometry = Input.Collisions[i].Geometry;
					if (Geometry != INDEX_NONE && !IsUsable(Geometry, Transforms[i].GetScale3D()))
					{
						Unusable[Input.Cursors[i]].Add(i);
					}
				}

				for (int32 Match = 0; Match < Unusable.Num(); Match++)
				{
					if (!Unusable[Match].IsEmpty())
					{
						Resolve(Input, Match + 1, MoveTemp(Unusable[Match]));
						bAgain = true;
					}
				}
			}
		}

		for (const FInput& Input : Inputs)
		{
			for (const FPointCollision& Collision : Input.Collisions)
			{
				if (Collision.Geometry != INDEX_NONE)
				{
					Entries[Collision.Geometry].bUsed = true;
				}
			}
		}

		Report();
	}

	void FCollisionResolver::Report() const
	{
		TArray<FString> Failed;
		for (const FEntry& Entry : Entries)
		{
			if (Entry.Kind != EKind::Compound && !Entry.Source)
			{
				const FString Name = Entry.Path.IsSubobject() ? Entry.Path.GetSubPathString() : Entry.Path.GetAssetName();
				Failed.AddUnique(Name);
			}
		}

		if (!Failed.IsEmpty())
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} object(s) could not be found, or have no collision. Their points use the next source they have, or the fallback: {1}"),
				FText::AsNumber(Failed.Num()), FText::FromString(CollisionResolver::Join(Failed))));
		}
		if (NumUnmapped)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) were staged from a collection that is not on the Map pin. They use the next source they have, or the fallback."), FText::AsNumber(NumUnmapped)));
		}
		if (bStagedWithoutMap)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FTEXT("Some points are staged, but no valid collection map is connected to the Map pin. Connect it, or remove Staged from the collision sources."));
		}
		if (NumUnknownShapes)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) name a collision shape that does not exist, such as \"{1}\". Use Box, Sphere, Capsule or LeaveOut."), FText::AsNumber(NumUnknownShapes), FText::FromString(UnknownShape)));
		}

		for (const bool bColliders : {false, true})
		{
			TMap<int32, int32> Counts;
			for (const FInput& Input : Inputs)
			{
				if (Input.bColliders == bColliders)
				{
					for (const FPointCollision& Collision : Input.Collisions)
					{
						Counts.FindOrAdd(Collision.Source)++;
					}
				}
			}
			Counts.KeySort([](const int32 A, const int32 B) { return A < B; });

			TArray<FString> Lines;
			for (const TPair<int32, int32>& Count : Counts)
			{
				Lines.Add(FString::Printf(TEXT("%d %s"), Count.Value, *GetSourceName(Count.Key).ToString()));
			}
			if (!Lines.IsEmpty())
			{
				UE_LOG(LogPCGEx, Verbose, TEXT("Box3D : Collision of the %s: %s. %d staged entries are not meshes."),
					bColliders ? TEXT("colliders") : TEXT("points"), *FString::Join(Lines, TEXT(", ")), NumOtherEntries);
			}
		}
	}

	void FCollisionResolver::Build()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FCollisionResolver::Build);

		ParallelFor(Entries.Num(), [this](const int32 i)
		{
			FEntry& Entry = Entries[i];
			if (Entry.bUsed && Entry.Source)
			{
				Entry.Geometry = MakeGeometry(*Entry.Source);
			}
			Entry.Source.Reset();
		}, EParallelForFlags::Unbalanced);
	}

	TConstArrayView<FPointCollision> FCollisionResolver::Get(const int32 InInput) const
	{
		return Inputs.IsValidIndex(InInput) ? MakeArrayView(Inputs[InInput].Collisions) : TConstArrayView<FPointCollision>();
	}

	TSharedPtr<const FGeometry> FCollisionResolver::GetGeometry(const int32 InIndex) const
	{
		return Entries.IsValidIndex(InIndex) ? Entries[InIndex].Geometry : nullptr;
	}

	FName FCollisionResolver::GetSourceName(const int32 InSource) const
	{
		if (!Details.Sources.IsValidIndex(InSource))
		{
			return FName("Fallback");
		}
		switch (Details.Sources[InSource].Type)
		{
		case EPCGExBox3DSourceType::Shape:
			return FName("Shape");
		case EPCGExBox3DSourceType::Staged:
			return FName("Staged");
		case EPCGExBox3DSourceType::MeshPath:
			return FName("MeshPath");
		case EPCGExBox3DSourceType::Actor:
			return FName("Actor");
		case EPCGExBox3DSourceType::DynamicMesh:
			return FName("DynamicMesh");
		default:
			ensureMsgf(false, TEXT("Unknown collision source."));
			return FName("Unknown");
		}
	}
}
