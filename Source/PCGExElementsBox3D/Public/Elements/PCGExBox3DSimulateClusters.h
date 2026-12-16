// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DRunner.h"
#include "Core/PCGExClustersProcessor.h"
#include "Details/PCGExBox3DDetails.h"
#include "Details/PCGExInputShorthandsDetails.h"

#include "PCGExBox3DSimulateClusters.generated.h"

class UPCGExPointFilterFactoryData;

UENUM()
enum class EPCGExBox3DEdgeType : uint8
{
	Rope   = 0 UMETA(DisplayName = "Rope", ToolTip="The two points can get closer, but never further apart than the length of the edge."),
	Rod    = 1 UMETA(DisplayName = "Rod", ToolTip="The two points always stay at the same distance."),
	Spring = 2 UMETA(DisplayName = "Spring", ToolTip="The two points are pulled, or pushed, back to the length of the edge."),
	Ball   = 3 UMETA(DisplayName = "Ball Joint", ToolTip="The two points turn around a point they share, halfway between their bounds. For chain links and bridge planks."),
};

UENUM()
enum class EPCGExBox3DEdgeAttachment : uint8
{
	Location = 0 UMETA(DisplayName = "Location", ToolTip="Edges hold points by their location."),
	Bounds   = 1 UMETA(DisplayName = "Bounds", ToolTip="Edges hold points where they leave their bounds, so that pulling on an edge also turns the points."),
};

UCLASS(MinimalAPI, BlueprintType, ClassGroup = (Procedural), Category="PCGEx|Box3D", meta=(Keywords = "physics rigid body joint rope cable chain net cloth bridge spring hang", PCGExNodeLibraryDoc="box3d/box3d-simulate-clusters"))
class UPCGExBox3DSimulateClustersSettings : public UPCGExClustersProcessorSettings
{
	GENERATED_BODY()

public:
	UPCGExBox3DSimulateClustersSettings(const FObjectInitializer& ObjectInitializer);

	//~Begin UPCGSettings
#if WITH_EDITOR
	PCGEX_NODE_INFOS(Box3DSimulateClusters, "Box3D : Simulate Clusters", "Runs a rigid body simulation on clusters, whose edges hold the points together, and moves the points where they end up.");

	virtual FLinearColor GetNodeTitleColor() const override
	{
		return PCGExBox3D::Colors::Node;
	}

	virtual EPCGChangeType GetChangeTypeForProperty(const FName& InPropertyName) const override;
#endif

	virtual bool WantsDataStealing() const override;
	virtual PCGExData::EIOInit GetMainOutputInitMode() const override;
	virtual PCGExData::EIOInit GetEdgeOutputInitMode() const override;

protected:
	virtual bool SupportsDataStealing() const override
	{
		return true;
	}

	virtual FPCGElementPtr CreateElement() const override;
	virtual TArray<FPCGPinProperties> InputPinProperties() const override;
	virtual TArray<FPCGPinProperties> OutputPinProperties() const override;
	//~End UPCGSettings

public:
	/** Which points can collide with each other. Clusters that share their vtx are always simulated together. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DWorldScope WorldScope = EPCGExBox3DWorldScope::PerInput;

	/** How edges hold their points together. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable))
	EPCGExBox3DEdgeType EdgeType = EPCGExBox3DEdgeType::Rope;

	/** Where edges hold their points. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType != EPCGExBox3DEdgeType::Ball", EditConditionHides))
	EPCGExBox3DEdgeAttachment EdgeAttachment = EPCGExBox3DEdgeAttachment::Location;

	/** How far two points can bend away from their starting line. Above 90 they bend freely, unless twisting is limited: they then stop at 90. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType == EPCGExBox3DEdgeType::Ball", EditConditionHides, ClampMin=0, ClampMax=180, Units="deg"))
	double MaxBend = 180;

	/** How far two points can turn around the line between them, either way. 180 is free. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType == EPCGExBox3DEdgeType::Ball", EditConditionHides, ClampMin=0, ClampMax=180, Units="deg"))
	double MaxTwist = 10;

	/** Multiplies the starting length of the edge. Above 1, ropes have slack and can sag. Read from the edges. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType != EPCGExBox3DEdgeType::Ball", EditConditionHides))
	FPCGExInputShorthandSelectorDoubleAbs LengthScale = FPCGExInputShorthandSelectorDoubleAbs(FName("LengthScale"), 1.0);

	/** How strong springs are: how many times per second the two points would bounce. Read from the edges. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType == EPCGExBox3DEdgeType::Spring", EditConditionHides))
	FPCGExInputShorthandSelectorDoubleAbs Stiffness = FPCGExInputShorthandSelectorDoubleAbs(FName("Stiffness"), 2.0);

	/** How quickly springs stop bouncing. At 0 they never do, at 1 they do not bounce at all. Read from the edges. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="EdgeType == EPCGExBox3DEdgeType::Spring", EditConditionHides))
	FPCGExInputShorthandSelectorDoubleAbs Damping = FPCGExInputShorthandSelectorDoubleAbs(FName("Damping"), 0.5);

	/** Whether two points connected by an edge collide with each other. Leave off when connected points overlap. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable))
	bool bConnectedPointsCollide = false;

	/** Edges break when they have to hold too much. Slower. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, InlineEditConditionToggle))
	bool bEdgesCanBreak = false;

	/** Edges break when they have to hold more than this, in kilograms. 0 never breaks. Sudden pulls count for much more than what hangs still: write Peak Load to see what edges go through. Broken edges stay in the clusters: write Broken, and remove them with Cluster : Refine. Read from the edges. Slower. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Edges", meta=(PCG_Overridable, EditCondition="bEdgesCanBreak"))
	FPCGExInputShorthandSelectorDoubleAbs MaxLoad = FPCGExInputShorthandSelectorDoubleAbs(FName("MaxLoad"), 100.0);

	/** Where points find their collision. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DCollisionDetails Collision;

	/** What the points are made of. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DBodyDetails Body;

	/** What the points collide with. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DColliderDetails Colliders;

	/** How tensors push the points. Only used when the Tensors pin is connected. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	FPCGExBox3DTensorDetails Tensors;

	/** How the simulation runs. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DSimulationDetails Simulation;

	/** What to write on the points. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DOutputDetails Outputs;

	/** Write whether each edge broke. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs|Edges", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteBroken = false;

	/** Name of the 'bool' attribute, on the edges, that tells whether the edge broke. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs|Edges", meta=(DisplayName="Broken", PCG_Overridable, EditCondition="bWriteBroken"))
	FName BrokenAttributeName = FName("Broken");

	/** Write the most each edge had to hold. Slower, and unless edges can break already, the points can end up slightly elsewhere. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs|Edges", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWritePeakLoad = false;

	/** Name of the 'double' attribute, on the edges, to write the heaviest weight the edge had to hold to, in kilograms, sudden pulls included. Slower, and unless edges can break already, the points can end up slightly elsewhere. 0 if the edge started asleep and never woke up. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs|Edges", meta=(DisplayName="Peak Load", PCG_Overridable, EditCondition="bWritePeakLoad"))
	FName PeakLoadAttributeName = FName("PeakLoad");

	/** Also output the path each vtx followed, one data per vtx. The vtx end up in the same place either way. Pinned vtx have no path. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteTrajectories = false;

	/** Also output the path each vtx followed, one data per vtx. The vtx end up in the same place either way. Pinned vtx have no path. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Write Trajectories", EditCondition="bWriteTrajectories"))
	FPCGExBox3DTrajectoryDetails Trajectories;
};

struct FPCGExBox3DSimulateClustersContext final : FPCGExClustersProcessorContext
{
	friend class FPCGExBox3DSimulateClustersElement;

	TSharedPtr<PCGExBox3D::FRunner> Runner;
	TArray<TObjectPtr<const UPCGExPointFilterFactoryData>> PinnedFilterFactories;

	virtual void RegisterAssetDependencies() override;

	/** Simulates every batch. Only the first call does something: batches may have to be simulated together. */
	void StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager);

protected:
	std::atomic<bool> bStarted{false};

	PCGEX_ELEMENT_BATCH_EDGE_DECL
};

class FPCGExBox3DSimulateClustersElement final : public FPCGExClustersProcessorElement
{
protected:
	PCGEX_ELEMENT_CREATE_CONTEXT(Box3DSimulateClusters)

	virtual bool CanExecuteOnlyOnMainThread(FPCGContext* Context) const override;
	virtual bool Boot(FPCGExContext* InContext) const override;
	virtual void PostLoadAssetsDependencies(FPCGExContext* InContext) const override;
	virtual void RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override;
	virtual bool AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override;
};

namespace PCGExBox3DSimulateClusters
{
	namespace Labels
	{
		const FName SourcePinnedFiltersLabel = FName("Pinned");
	}

	class FProcessor final : public PCGExClusterMT::TProcessor<FPCGExBox3DSimulateClustersContext, UPCGExBox3DSimulateClustersSettings>
	{
	public:
		/** Of the batch. This processor only touches the points of its own cluster. */
		TSharedPtr<PCGExBox3D::FPointBodies> PointBodies;

		/** Same order as the edges of the cluster. Handed over to PointBodies in the order of the processors, and back for Write. */
		TArray<PCGExBox3D::FLink> Links;

		FProcessor(const TSharedRef<PCGExData::FFacade>& InVtxDataFacade, const TSharedRef<PCGExData::FFacade>& InEdgeDataFacade)
			: TProcessor(InVtxDataFacade, InEdgeDataFacade)
		{
		}

		virtual TSharedPtr<PCGExClusters::FCluster> HandleCachedCluster(const TSharedRef<PCGExClusters::FCluster>& InClusterRef) override;
		virtual bool Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager) override;
		virtual void Write() override;
	};

	class FBatch final : public PCGExClusterMT::TBatch<FProcessor>
	{
		TSharedPtr<PCGExBox3D::FPointBodies> PointBodies;

		/** Gives the links, and their results, back to the clusters they came from. */
		void ReturnLinks();

	public:
		FBatch(FPCGExContext* InContext, const TSharedRef<PCGExData::FPointIO>& InVtx, TArrayView<TSharedRef<PCGExData::FPointIO>> InEdges)
			: TBatch(InContext, InVtx, InEdges)
		{
		}

		virtual void Process() override;
		virtual bool PrepareSingle(const TSharedPtr<PCGExClusterMT::IProcessor>& InProcessor) override;
		virtual void CompleteWork() override;
		virtual void Write() override;

		/** Null if there is nothing to simulate. Once every cluster is processed. */
		TSharedPtr<PCGExBox3D::FPointBodies> GatherBodies();
	};
}
