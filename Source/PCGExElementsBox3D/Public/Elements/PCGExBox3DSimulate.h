// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DRunner.h"
#include "Core/PCGExPointsProcessor.h"
#include "Details/PCGExBox3DDetails.h"

#include "PCGExBox3DSimulate.generated.h"

UCLASS(MinimalAPI, BlueprintType, ClassGroup = (Procedural), Category="PCGEx|Box3D", meta=(Keywords = "physics rigid body drop settle pile gravity scatter", PCGExNodeLibraryDoc="box3d/box3d-simulate"))
class UPCGExBox3DSimulateSettings : public UPCGExPointsProcessorSettings
{
	GENERATED_BODY()

public:
	//~Begin UPCGSettings
#if WITH_EDITOR
	PCGEX_NODE_INFOS(Box3DSimulate, "Box3D : Simulate", "Runs a rigid body simulation on the points, and moves them where they end up.");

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
	virtual TArray<FPCGPinProperties> OutputPinProperties() const override;
	//~End UPCGSettings

public:
	/** Which points can collide with each other. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DWorldScope WorldScope = EPCGExBox3DWorldScope::PerInput;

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

	/** Remove points that were still moving when the simulation ended. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_Overridable))
	bool bPruneUnsettled = false;

	/** Remove points that never touched a collider or another point. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_Overridable))
	bool bPruneUntouched = false;

	/** Remove points that ended up too far from where they started. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bPruneByDistance = false;

	/** Remove points that ended up further than this from where they started. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Pruning", meta=(PCG_Overridable, EditCondition="bPruneByDistance", ClampMin=0, Units="cm"))
	double MaxDistance = 1000;

	/** What to write on the points. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ShowOnlyInnerProperties))
	FPCGExBox3DOutputDetails Outputs;

	/** Also output the path each point followed, one data per point. The points end up in the same place either way. Pruned points have no path. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteTrajectories = false;

	/** Also output the path each point followed, one data per point. The points end up in the same place either way. Pruned points have no path. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Write Trajectories", EditCondition="bWriteTrajectories"))
	FPCGExBox3DTrajectoryDetails Trajectories;

	bool WantsPruning() const { return bPruneUnsettled || bPruneUntouched || bPruneByDistance; }
};

struct FPCGExBox3DSimulateContext final : FPCGExPointsProcessorContext
{
	friend class FPCGExBox3DSimulateElement;

	TSharedPtr<PCGExBox3D::FRunner> Runner;

	virtual void RegisterAssetDependencies() override;

protected:
	PCGEX_ELEMENT_BATCH_POINT_DECL
};

class FPCGExBox3DSimulateElement final : public FPCGExPointsProcessorElement
{
protected:
	PCGEX_ELEMENT_CREATE_CONTEXT(Box3DSimulate)

	virtual bool CanExecuteOnlyOnMainThread(FPCGContext* Context) const override;
	virtual bool Boot(FPCGExContext* InContext) const override;
	virtual void PostLoadAssetsDependencies(FPCGExContext* InContext) const override;
	virtual void RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override;
	virtual bool AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override;
};

namespace PCGExBox3DSimulate
{
	class FProcessor final : public PCGExPointsMT::TProcessor<FPCGExBox3DSimulateContext, UPCGExBox3DSimulateSettings>
	{
	public:
		TSharedPtr<PCGExBox3D::FPointBodies> PointBodies;

		explicit FProcessor(const TSharedRef<PCGExData::FFacade>& InPointDataFacade)
			: TProcessor(InPointDataFacade)
		{
		}

		virtual bool Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager) override;
		virtual void ProcessPoints(const PCGExMT::FScope& Scope) override;
		virtual void OnPointsProcessingComplete() override;
		virtual void Write() override;
	};

	class FBatch final : public PCGExPointsMT::TBatch<FProcessor>
	{
	public:
		explicit FBatch(FPCGExContext* InContext, const TArray<TWeakPtr<PCGExData::FPointIO>>& InPointsCollection)
			: TBatch(InContext, InPointsCollection)
		{
		}

		virtual void CompleteWork() override;
	};
}
