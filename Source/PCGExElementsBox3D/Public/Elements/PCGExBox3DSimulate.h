// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DColliderSources.h"
#include "Core/PCGExBox3DMeshLibrary.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Core/PCGExPointsProcessor.h"
#include "Details/PCGExInputShorthandsDetails.h"

#include "PCGExBox3DSimulate.generated.h"

UENUM()
enum class EPCGExBox3DWorldScope : uint8
{
	PerInput = 0 UMETA(DisplayName = "Per Input", ToolTip="Each input is simulated alone. Inputs run in parallel and do not collide with each other."),
	Shared   = 1 UMETA(DisplayName = "Shared", ToolTip="All inputs are simulated together and collide with each other."),
};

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
		return PCGEX_NODE_COLOR_OPTIN_NAME(Transform);
	}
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
	/** Where the collision of the points comes from. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable))
	EPCGExBox3DCollisionSource CollisionSource = EPCGExBox3DCollisionSource::Bounds;

	/** Staging layer to read the staged meshes from. None is the default layer. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, AdvancedDisplay, meta=(PCG_Overridable, EditCondition="CollisionSource == EPCGExBox3DCollisionSource::CollectionMap", EditConditionHides))
	FName StagingLayer = NAME_None;

	/** Name of the attribute that holds the path of a static mesh. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, EditCondition="CollisionSource == EPCGExBox3DCollisionSource::MeshAttribute", EditConditionHides))
	FName AssetPathAttributeName = FName("AssetPath");

	/** Collision shape built from the scaled bounds of each point. With meshes, only used by points that fall back to their bounds. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DShape Shape = EPCGExBox3DShape::Box;

	/** What to do with points that should use a mesh but have none, or one without collision. Also for points, and points of PCG collision data, on the Colliders pin. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DFallback Fallback = EPCGExBox3DFallback::Bounds;

	/** Which points can collide with each other. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DWorldScope WorldScope = EPCGExBox3DWorldScope::PerInput;

	/** Mass per volume, in kg/m3. Water is 1000, wood around 600, stone around 2500. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDoubleAbs Density = FPCGExInputShorthandSelectorDoubleAbs(FName("Density"), 1000.0);

	/** How much surfaces resist sliding. 0 is ice, 1 is rubber. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDoubleAbs Friction = FPCGExInputShorthandSelectorDoubleAbs(FName("Friction"), 0.6);

	/** How much of the impact speed is kept when bouncing. 0 does not bounce, 1 bounces back at full speed. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDouble01 Restitution = FPCGExInputShorthandSelectorDouble01(FName("Restitution"), 0.0);

	/** How quickly spheres and capsules stop rolling. At 0, they can roll until the time runs out. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable, EditCondition="Shape != EPCGExBox3DShape::Box || CollisionSource != EPCGExBox3DCollisionSource::Bounds", EditConditionHides))
	FPCGExInputShorthandSelectorDoubleAbs RollingResistance = FPCGExInputShorthandSelectorDoubleAbs(FName("RollingResistance"), 0.05);

	/** Multiplies gravity for each point. Negative values fall upward. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDouble GravityScale = FPCGExInputShorthandSelectorDouble(FName("GravityScale"), 1.0);

	/** Starting speed, in cm/s along world axes. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorVector LinearVelocity = FPCGExInputShorthandSelectorVector(FName("LinearVelocity"), FVector::ZeroVector);

	/** Starting spin, in degrees per second around world axes. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorVector AngularVelocity = FPCGExInputShorthandSelectorVector(FName("AngularVelocity"), FVector::ZeroVector);

	/**
	 * Points that already settled in a previous simulation. They stay exactly where they are until a moving point touches them, then
	 * move again with everything they are in contact with. Inputs without the attribute start awake.
	 */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorBoolean StartAsleep = FPCGExInputShorthandSelectorBoolean(FName("Settled"), false, false);

	/** Where the collision of the points connected to the Colliders pin comes from. Only for plain points: everything else brings its own collision. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_NotOverridable))
	EPCGExBox3DCollisionSource ColliderSource = EPCGExBox3DCollisionSource::Bounds;

	/** Staging layer to read the staged meshes of the collider points from. None is the default layer. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", AdvancedDisplay, meta=(PCG_Overridable, EditCondition="ColliderSource == EPCGExBox3DCollisionSource::CollectionMap", EditConditionHides))
	FName ColliderStagingLayer = NAME_None;

	/** Name of the attribute that holds the path of a static mesh, on the collider points. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, EditCondition="ColliderSource == EPCGExBox3DCollisionSource::MeshAttribute", EditConditionHides))
	FName ColliderAssetPathAttributeName = FName("AssetPath");

	/** Collision shape of the collider points, built from their scaled bounds. With meshes, only used by points that fall back to their bounds. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable))
	EPCGExBox3DShape ColliderShape = EPCGExBox3DShape::Box;

	/** How much colliders resist sliding. Combined with the friction of the point that slides on them. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0))
	double ColliderFriction = 0.6;

	/** How bouncy colliders are. The bounciest of the collider and the point wins. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0, ClampMax=1))
	double ColliderRestitution = 0;

	/** Distance between two heights read from a surface. Smaller is more precise, and slower. Landscapes round it to their own grid. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=1, Units="cm"))
	double SurfaceResolution = 100;

	/** How far around the points surfaces are read, on top of the height points can fall from. Points that go further fall through. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0, Units="cm"))
	double SurfaceMargin = 1000;

	/** Gravity, in cm/s2. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable))
	FVector Gravity = FVector(0, 0, -980);

	/** Slows movement down over time, like air drag. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0))
	double LinearDamping = 0;

	/** Slows rotation down over time, like air drag. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0))
	double AngularDamping = 0;

	/** Longest simulated time, in seconds. Points still moving at that point stay where they are, even in mid-air. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0, Units="s"))
	double MaxDuration = 30;

	/** Stop as soon as every point is at rest. Turn off to always simulate the whole duration. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable))
	bool bStopWhenSettled = true;

	/** Simulation steps per simulated second. More is slower, and handles fast or small points better. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", AdvancedDisplay, meta=(PCG_Overridable, ClampMin=10, ClampMax=1000))
	int32 StepsPerSecond = 60;

	/** Solver passes per step. More is slower, and makes tall piles more stable. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", AdvancedDisplay, meta=(PCG_Overridable, ClampMin=1, ClampMax=64))
	int32 SubSteps = 4;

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

	bool UsesRollingResistance() const { return Shape != EPCGExBox3DShape::Box || CollisionSource != EPCGExBox3DCollisionSource::Bounds; }

	bool UsesCollectionMap() const { return CollisionSource == EPCGExBox3DCollisionSource::CollectionMap || ColliderSource == EPCGExBox3DCollisionSource::CollectionMap; }

	bool WantsPruning() const { return bPruneUnsettled || bPruneUntouched || bPruneByDistance; }

	/** Write whether each point was at rest when the simulation ended. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteSettled = false;

	/** Name of the 'bool' attribute that tells whether the point was at rest when the simulation ended. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Settled", PCG_Overridable, EditCondition="bWriteSettled"))
	FName SettledAttributeName = FName("Settled");

	/** Write when each point came to rest. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteSettleTime = false;

	/** Name of the 'double' attribute to write the time at which the point came to rest to, in seconds. 0 if it started asleep and never woke up, -1 if it never came to rest. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Settle Time", PCG_Overridable, EditCondition="bWriteSettleTime"))
	FName SettleTimeAttributeName = FName("SettleTime");

	/** Write how far each point moved. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteDistance = false;

	/** Name of the 'double' attribute to write the distance between the start and end locations to. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Distance", PCG_Overridable, EditCondition="bWriteDistance"))
	FName DistanceAttributeName = FName("Distance");

	/** Write how much each point rotated. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteRotation = false;

	/** Name of the 'double' attribute to write the angle between the start and end rotations to, in degrees, up to 180. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Rotation", PCG_Overridable, EditCondition="bWriteRotation"))
	FName RotationAttributeName = FName("RotationChange");

	/** Write the transform each point had before the simulation. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteInitialTransform = false;

	/** Name of the 'FTransform' attribute to write the starting transform to. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Initial Transform", PCG_Overridable, EditCondition="bWriteInitialTransform"))
	FName InitialTransformAttributeName = FName("InitialTransform");

	/** Write whether each point ended up held by a collider. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteRestsOnCollider = false;

	/** Name of the 'bool' attribute that tells whether a collider was holding the point up when the simulation ended. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Rests On Collider", PCG_Overridable, EditCondition="bWriteRestsOnCollider"))
	FName RestsOnColliderAttributeName = FName("RestsOnCollider");

	/** Write whether each point ended up held by another point. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteRestsOnPoint = false;

	/** Name of the 'bool' attribute that tells whether another point was holding the point up when the simulation ended. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Rests On Point", PCG_Overridable, EditCondition="bWriteRestsOnPoint"))
	FName RestsOnPointAttributeName = FName("RestsOnPoint");

	/** Write whether each point ever touched a collider. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteTouchedCollider = false;

	/** Name of the 'bool' attribute that tells whether the point touched a collider at any time. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Touched Collider", PCG_Overridable, EditCondition="bWriteTouchedCollider"))
	FName TouchedColliderAttributeName = FName("TouchedCollider");

	/** Write whether each point ever touched another point. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteTouchedPoint = false;

	/** Name of the 'bool' attribute that tells whether the point touched another point at any time. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Touched Point", PCG_Overridable, EditCondition="bWriteTouchedPoint"))
	FName TouchedPointAttributeName = FName("TouchedPoint");

	/** Write how hard each point was hit. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteImpactSpeed = false;

	/** Name of the 'double' attribute to write the speed of the hardest impact to, in cm/s. Below 10 cm/s is written as 0. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Impact Speed", PCG_Overridable, EditCondition="bWriteImpactSpeed"))
	FName ImpactSpeedAttributeName = FName("ImpactSpeed");

	/** Write the speed each point still had. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteLinearVelocity = false;

	/** Name of the 'FVector' attribute to write the speed at the end of the simulation to, in cm/s along world axes. Zero at rest. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Linear Velocity", PCG_Overridable, EditCondition="bWriteLinearVelocity"))
	FName LinearVelocityAttributeName = FName("LinearVelocity");

	/** Write the spin each point still had. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteAngularVelocity = false;

	/** Name of the 'FVector' attribute to write the spin at the end of the simulation to, in degrees per second around world axes. Zero at rest. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Angular Velocity", PCG_Overridable, EditCondition="bWriteAngularVelocity"))
	FName AngularVelocityAttributeName = FName("AngularVelocity");
};

struct FPCGExBox3DSimulateContext final : FPCGExPointsProcessorContext
{
	friend class FPCGExBox3DSimulateElement;

	PCGExBox3D::FSimulationSettings SimulationSettings;
	PCGExBox3D::FColliderBakeSettings BakeSettings;
	PCGExBox3D::FColliderSources ColliderSources;

	TSharedPtr<PCGExCollections::FPickUnpacker> CollectionPickUnpacker;
	PCGExBox3D::FMeshLibrary MeshLibrary;

	/** In the mesh library, per input then per point. An input is empty when its points use their bounds. */
	TArray<TArray<int32>> PointMeshes;

	/** Shared by every simulation. Written once, before they start. */
	PCGExBox3D::FColliders Colliders;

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
	namespace Labels
	{
		const FName SourceCollidersLabel = FName("Colliders");
	}

	class FProcessor final : public PCGExPointsMT::TProcessor<FPCGExBox3DSimulateContext, UPCGExBox3DSimulateSettings>
	{
		TSharedPtr<PCGExDetails::TSettingValue<double>> Density;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Friction;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Restitution;
		TSharedPtr<PCGExDetails::TSettingValue<double>> RollingResistance;
		TSharedPtr<PCGExDetails::TSettingValue<double>> GravityScale;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> LinearVelocity;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> AngularVelocity;

		/** Null when this input does not have the attribute. */
		TSharedPtr<PCGExDetails::TSettingValue<bool>> StartAsleep;

		TSharedPtr<PCGExData::TBuffer<bool>> SettledWriter;
		TSharedPtr<PCGExData::TBuffer<double>> SettleTimeWriter;
		TSharedPtr<PCGExData::TBuffer<double>> DistanceWriter;
		TSharedPtr<PCGExData::TBuffer<double>> RotationWriter;
		TSharedPtr<PCGExData::TBuffer<FTransform>> InitialTransformWriter;
		TSharedPtr<PCGExData::TBuffer<bool>> RestsOnColliderWriter;
		TSharedPtr<PCGExData::TBuffer<bool>> RestsOnPointWriter;
		TSharedPtr<PCGExData::TBuffer<bool>> TouchedColliderWriter;
		TSharedPtr<PCGExData::TBuffer<bool>> TouchedPointWriter;
		TSharedPtr<PCGExData::TBuffer<double>> ImpactSpeedWriter;
		TSharedPtr<PCGExData::TBuffer<FVector>> LinearVelocityWriter;
		TSharedPtr<PCGExData::TBuffer<FVector>> AngularVelocityWriter;

		std::atomic<int32> NumInvalid{0};

	public:
		/** One per point, same order. */
		TArray<PCGExBox3D::FBody> Bodies;

		explicit FProcessor(const TSharedRef<PCGExData::FFacade>& InPointDataFacade)
			: TProcessor(InPointDataFacade)
		{
		}

		virtual bool Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager) override;
		virtual void ProcessPoints(const PCGExMT::FScope& Scope) override;
		virtual void OnPointsProcessingComplete() override;
		virtual void Write() override;

		bool KnowsWhatSleeps() const { return StartAsleep.IsValid(); }

		/** Gives each body the collision of its mesh, or the fallback. Once the mesh library is built. */
		void ResolveMeshes();
	};

	class FBatch final : public PCGExPointsMT::TBatch<FProcessor>
	{
	public:
		explicit FBatch(FPCGExContext* InContext, const TArray<TWeakPtr<PCGExData::FPointIO>>& InPointsCollection)
			: TBatch(InContext, InPointsCollection)
		{
		}

		virtual void CompleteWork() override;

	protected:
		void StartSimulations();

		/** In every simulation together. Simulations share the threads according to it. */
		int32 NumBodies = 0;

		/** Simulates these processors together. */
		void Simulate(TConstArrayView<int32> ProcessorIndices);
	};
}
