// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include <atomic>

#include "CoreMinimal.h"
#include "Core/PCGExBox3DCollisionNode.h"
#include "Core/PCGExBox3DOverlap.h"
#include "Core/PCGExPointsProcessor.h"
#include "Details/PCGExBox3DDetails.h"
#include "Sorting/PCGExSortingCommon.h"
#include "Sorting/PCGExSortingDetails.h"

#include "PCGExBox3DFindOverlaps.generated.h"

namespace PCGExData
{
	template <typename T>
	class TBuffer;
}

/** MACRO(Name, Type, DefaultValue) for each output: the attribute is Name##AttributeName, written when bWrite##Name is set. */
#define PCGEX_FOREACH_FIELD_BOX3D_OVERLAP(MACRO) \
MACRO(OverlapsPoint, bool, false) \
MACRO(OverlapsCollider, bool, false) \
MACRO(NumOverlaps, int32, 0) \
MACRO(OverlapDepth, double, 0) \
MACRO(CollisionSource, FName, NAME_None)

UENUM()
enum class EPCGExBox3DOverlapScope : uint8
{
	Ignore   = 0 UMETA(DisplayName = "Ignore", ToolTip="Points are only tested against the colliders."),
	PerInput = 1 UMETA(DisplayName = "Same Input", ToolTip="Points are also tested against the other points of their input."),
	Shared   = 2 UMETA(DisplayName = "All Inputs", ToolTip="Points are also tested against all the other points, whatever their input."),
};

UCLASS(MinimalAPI, BlueprintType, ClassGroup = (Procedural), Category="PCGEx|Box3D", meta=(Keywords = "physics collision intersect penetration depth prune self pruning exact", PCGExNodeLibraryDoc="box3d/box3d-find-overlaps"))
class UPCGExBox3DFindOverlapsSettings : public UPCGExPointsProcessorSettings
{
	GENERATED_BODY()

public:
	//~Begin UPCGSettings
#if WITH_EDITOR
	PCGEX_NODE_INFOS(Box3DFindOverlaps, "Box3D : Find Overlaps", "Finds the points whose collision really overlaps other points or colliders, and can remove them. Nothing moves.");

	virtual FLinearColor GetNodeTitleColor() const override
	{
		return PCGExBox3D::Colors::Node;
	}

	virtual EPCGChangeType GetChangeTypeForProperty(const FName& InPropertyName) const override;
#endif

	virtual bool WantsDataStealing() const override;
	virtual PCGExData::EIOInit GetMainDataInitializationPolicy() const override;

protected:
	virtual bool SupportsDataStealing() const override
	{
		return true;
	}

	virtual FPCGElementPtr CreateElement() const override;
	virtual TArray<FPCGPinProperties> InputPinProperties() const override;
	//~End UPCGSettings

public:
	/** Which points are tested against each other. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DOverlapScope OtherPoints = EPCGExBox3DOverlapScope::PerInput;

	/** Overlaps that are not deeper than this do not count. Points that settled in a simulation, or that are placed side by side, are often slightly inside each other. At 0, touching can be enough. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ClampMin=0, Units="cm"))
	double MinDepth = 1;

	/** Points that are fully below a surface, or inside a mesh, overlap it. Turn off to only count those that cross its triangles, for example to ignore what is under a roof. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	bool bCountEnclosed = true;

	/** Where points find their collision. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DCollisionDetails Collision;

	/** How the surfaces on the Colliders pin are read. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DSurfaceDetails Colliders;

	/** Remove points that overlap a collider. Points that were left out stay. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_Overridable))
	bool bPruneAgainstColliders = false;

	/** Then go through the other points in order, and remove those that overlap a point that was kept before them. Sorting rules decide the order, or else it is the order of the points. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_NotOverridable, EditCondition="OtherPoints != EPCGExBox3DOverlapScope::Ignore"))
	bool bPruneAgainstPoints = false;

	/** Which end of the sorting rules is kept first. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_Overridable, EditCondition="bPruneAgainstPoints && OtherPoints != EPCGExBox3DOverlapScope::Ignore"))
	EPCGExSortDirection SortDirection = EPCGExSortDirection::Ascending;

	/** Write whether each point overlaps another one. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteOverlapsPoint = true;

	/** Name of the 'bool' attribute that tells whether the point overlaps another one, before any pruning. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Overlaps Point", PCG_Overridable, EditCondition="bWriteOverlapsPoint"))
	FName OverlapsPointAttributeName = FName("OverlapsPoint");

	/** Write whether each point overlaps a collider. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteOverlapsCollider = true;

	/** Name of the 'bool' attribute that tells whether the point overlaps a collider. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Overlaps Collider", PCG_Overridable, EditCondition="bWriteOverlapsCollider"))
	FName OverlapsColliderAttributeName = FName("OverlapsCollider");

	/** Write how many other points each point overlaps. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteNumOverlaps = false;

	/** Name of the 'int32' attribute to write the number of other points that the point overlaps to, before any pruning. Colliders do not count. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Num Overlaps", PCG_Overridable, EditCondition="bWriteNumOverlaps"))
	FName NumOverlapsAttributeName = FName("NumOverlaps");

	/** Write how deep each point overlaps something. Slower. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteOverlapDepth = false;

	/** Name of the 'double' attribute to write the depth of the deepest overlap to, in cm, with a point or a collider. It is how far the point must move to get out. 0 without overlap. Slower. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Overlap Depth", PCG_Overridable, EditCondition="bWriteOverlapDepth"))
	FName OverlapDepthAttributeName = FName("OverlapDepth");

	/** Write where each point found its collision. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteCollisionSource = false;

	/** Name of the 'FName' attribute to write the type of the source that gave the point its collision to: Shape, Staged, MeshPath, Actor, DynamicMesh or Fallback. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Collision Source", PCG_Overridable, EditCondition="bWriteCollisionSource"))
	FName CollisionSourceAttributeName = FName("CollisionSource");

	bool TestsPoints() const { return OtherPoints != EPCGExBox3DOverlapScope::Ignore; }
	bool PrunesAgainstPoints() const { return bPruneAgainstPoints && TestsPoints(); }
	bool WantsPruning() const { return bPruneAgainstColliders || PrunesAgainstPoints(); }
};

struct FPCGExBox3DFindOverlapsContext final : PCGExBox3D::TCollisionNodeContext<FPCGExPointsProcessorContext>
{
	friend class FPCGExBox3DFindOverlapsElement;

	TArray<FPCGExSortRuleConfig> SortingRules;

protected:
	PCGEX_ELEMENT_BATCH_POINT_DECL
};

class FPCGExBox3DFindOverlapsElement final
	: public PCGExBox3D::TCollisionNodeElement<FPCGExPointsProcessorElement, FPCGExBox3DFindOverlapsContext, UPCGExBox3DFindOverlapsSettings>
{
protected:
	PCGEX_ELEMENT_CREATE_CONTEXT(Box3DFindOverlaps)

	virtual bool Prepare(FPCGExBox3DFindOverlapsContext* InContext, const UPCGExBox3DFindOverlapsSettings& InSettings) const override;
	virtual bool AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override;
};

namespace PCGExBox3DFindOverlaps
{
	class FProcessor final : public PCGExPointsMT::TProcessor<FPCGExBox3DFindOverlapsContext, UPCGExBox3DFindOverlapsSettings>
	{
	public:
		/** Same order as the points. */
		TArray<PCGExBox3D::FOverlapPoint> Points;

		/** Same order. Empty when nothing is pruned. */
		TArray<int8> Keep;

		explicit FProcessor(const TSharedRef<PCGExData::FFacade>& InPointDataFacade)
			: TProcessor(InPointDataFacade)
		{
		}

		virtual bool Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager) override;
		virtual void ProcessPoints(const PCGExMT::FScope& Scope) override;
		virtual void OnPointsProcessingComplete() override;
		virtual void Write() override;

	private:
		std::atomic<int32> NumInvalid{0};

#define PCGEX_BOX3D_DECLARE_WRITER(_NAME, _TYPE, _DEFAULT) TSharedPtr<PCGExData::TBuffer<_TYPE>> _NAME##Writer;
		PCGEX_FOREACH_FIELD_BOX3D_OVERLAP(PCGEX_BOX3D_DECLARE_WRITER)
#undef PCGEX_BOX3D_DECLARE_WRITER
	};

	class FBatch final : public PCGExPointsMT::TBatch<FProcessor>
	{
	public:
		explicit FBatch(FPCGExContext* InContext, const TArray<TWeakPtr<PCGExData::FPointIO>>& InPointsCollection)
			: TBatch(InContext, InPointsCollection)
		{
		}

		virtual void CompleteWork() override;

	private:
		/** Those that can be tested. */
		TArray<TSharedRef<FProcessor>> Inputs;

		std::atomic<int32> NumOverUnreadSurface{0};

		void StartSearches();

		/** Finds the overlaps of these inputs together. */
		void Search(TConstArrayView<TSharedRef<FProcessor>> InInputs);

		/** Fills the Keep of these inputs. */
		void Prune(TConstArrayView<TSharedRef<FProcessor>> InInputs, TConstArrayView<PCGExBox3D::FOverlapPair> InPairs) const;

		void Report() const;
	};
}
