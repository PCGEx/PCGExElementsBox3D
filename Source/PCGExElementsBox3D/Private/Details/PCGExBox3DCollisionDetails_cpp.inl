// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Details/PCGExBox3DCollisionDetails.h"

#include "PCGExCollectionsCommon.h"

TArray<FName, TInlineAllocator<2>> FPCGExBox3DCollisionSource::GetAttributeNames() const
{
	TArray<FName, TInlineAllocator<2>> Names;
	switch (Type)
	{
	case EPCGExBox3DSourceType::Shape:
		Names.Add(ShapeAttributeName);
		break;
	case EPCGExBox3DSourceType::Staged:
		for (const FName Layer : StagingLayers)
		{
			Names.AddUnique(PCGExCollections::Labels::EntryIdxName(Layer));
		}
		break;
	case EPCGExBox3DSourceType::MeshPath:
		Names.Add(MeshAttributeName);
		break;
	case EPCGExBox3DSourceType::Actor:
		Names.Add(ActorAttributeName);
		break;
	case EPCGExBox3DSourceType::DynamicMesh:
		Names.Add(DynamicMeshAttributeName);
		break;
	default:
		ensureMsgf(false, TEXT("Unknown collision source, ignoring it."));
		break;
	}
	return Names;
}

bool FPCGExBox3DCollisionSource::IsUsedFor(const bool bColliders) const
{
	switch (AppliesTo)
	{
	case EPCGExBox3DSourceUse::Points:
		return !bColliders;
	case EPCGExBox3DSourceUse::Colliders:
		return bColliders;
	default:
		ensureMsgf(false, TEXT("Unknown use of a collision source, using it everywhere."));
		[[fallthrough]];
	case EPCGExBox3DSourceUse::Both:
		return true;
	}
}

bool FPCGExBox3DCollisionSource::CanUseComplexCollision() const
{
	return Type == EPCGExBox3DSourceType::Staged || Type == EPCGExBox3DSourceType::MeshPath || Type == EPCGExBox3DSourceType::Actor;
}

bool FPCGExBox3DCollisionDetails::HasStagedSource() const
{
	return Sources.ContainsByPredicate([](const FPCGExBox3DCollisionSource& Source) { return Source.Type == EPCGExBox3DSourceType::Staged; });
}
