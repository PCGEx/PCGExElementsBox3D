// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Core/PCGExTensorHandler.h"
#include "Details/PCGExBox3DCollisionDetails.h"
#include "Details/PCGExInputShorthandsDetails.h"

#include "PCGExBox3DDetails.generated.h"

struct FPCGPinProperties;

// Settings shared by the Box3D nodes. Optional features are a collapsed struct, gated by a toggle or a pin of the node. The others are shown
// with ShowOnlyInnerProperties: each of their settings has its own category.

UENUM()
enum class EPCGExBox3DWorldScope : uint8
{
	PerInput = 0 UMETA(DisplayName = "Per Input", ToolTip="Each input is simulated alone. Inputs run in parallel and do not collide with each other."),
	Shared   = 1 UMETA(DisplayName = "Shared", ToolTip="All inputs are simulated together and collide with each other."),
};

/** What the points are made of. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DBodyDetails
{
	GENERATED_BODY()

	/** Mass per volume, in kg/m3. Water is 1000, wood around 600, stone around 2500. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDoubleAbs Density = FPCGExInputShorthandSelectorDoubleAbs(FName("Density"), 1000.0);

	/** How much surfaces resist sliding. 0 is ice, 1 is rubber. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDoubleAbs Friction = FPCGExInputShorthandSelectorDoubleAbs(FName("Friction"), 0.6);

	/** How much of the impact speed is kept when bouncing. 0 does not bounce, 1 bounces back at full speed. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDouble01 Restitution = FPCGExInputShorthandSelectorDouble01(FName("Restitution"), 0.0);

	/** How quickly points stop rolling. At 0, spheres and capsules can roll until the time runs out. Boxes fitted to the bounds ignore it, but not boxes that come from a mesh. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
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

	/** World axes along which points cannot move: 0 is free, anything else is locked. It is the center of mass that is held. Lock one axis here and the two others in Lock Rotation to settle points in 2D. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable, ClampMin=0, ClampMax=1))
	FPCGExInputShorthandSelectorVector LockPosition = FPCGExInputShorthandSelectorVector(FName("LockPosition"), FVector::ZeroVector);

	/** World axes around which points cannot turn: 0 is free, anything else is locked. Lock X and Y to keep points upright. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable, ClampMin=0, ClampMax=1))
	FPCGExInputShorthandSelectorVector LockRotation = FPCGExInputShorthandSelectorVector(FName("LockRotation"), FVector::ZeroVector);

	/**
	 * Points that already settled in a previous simulation. They stay exactly where they are until a moving point touches them, then
	 * move again with everything they are in contact with. Inputs without the attribute start awake.
	 */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Body", meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorBoolean StartAsleep = FPCGExInputShorthandSelectorBoolean(FName("Settled"), false, false);
};

/** How the surfaces on the Colliders pin are read. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DSurfaceDetails
{
	GENERATED_BODY()

	/** Distance between two heights read from a surface. Smaller is more precise, and slower. Landscapes round it to their own grid. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=1, Units="cm"))
	double SurfaceResolution = 100;

	/** How far around the points of each input surfaces are read. Where points are simulated, the height they can fall from is added, and those that go further fall through. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0, Units="cm"))
	double SurfaceMargin = 1000;

	/** False, with an error, if a value cannot be used. */
	bool Validate(FPCGExContext* InContext) const;
};

/** What the points collide with, from the Colliders pin. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DColliderDetails : public FPCGExBox3DSurfaceDetails
{
	GENERATED_BODY()

	/** How much colliders resist sliding. Combined with the friction of the point that slides on them. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0))
	double ColliderFriction = 0.6;

	/** How bouncy colliders are. The bounciest of the collider and the point wins. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Colliders", meta=(PCG_Overridable, ClampMin=0, ClampMax=1))
	double ColliderRestitution = 0;

	/** False, with an error, if a value cannot be used. */
	bool Validate(FPCGExContext* InContext) const;
};

/** How the simulation runs. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DSimulationDetails
{
	GENERATED_BODY()

	/** Gravity, in cm/s2. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable))
	FVector Gravity = FVector(0, 0, -980);

	/** Slows movement down over time, like air drag. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0))
	double LinearDamping = 0;

	/** Slows rotation down over time, like air drag. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0))
	double AngularDamping = 0;

	/** Added to both dampings every simulated second, until they reach 5. Only starts once the fall is over, so that points land where they would have. What hangs stops swinging much sooner, and points that still slide can stop elsewhere. 0 keeps them constant. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0))
	double DampingGrowth = 0;

	/** Longest simulated time, in seconds. Points still moving at that point stay where they are, even in mid-air. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0, Units="s"))
	double MaxDuration = 30;

	/** Stop as soon as every point is at rest. Turn off to always simulate the whole duration. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable))
	bool bStopWhenSettled = true;

	/** Points slower than this can come to rest. Those that touch or are connected only do so together, and Ignore Jitter decides how many of them can still move. Raise it if large piles or nets take too long to settle. At 0, only points that do not move at all can, and Ignore Jitter does nothing. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, ClampMin=0, Units="cm/s"))
	double RestSpeed = 5;

	/** Do not wait for points that shake in place, or for a few that still fidget. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, InlineEditConditionToggle))
	bool bIgnoreJitter = true;

	/** Do not wait for points that shake in place, nor for this many that still fidget, in percent of the points that touch or are connected. They all come to rest together once the others go nowhere for half a second. Otherwise, a single one can keep a whole net awake until the time runs out. Does not change where points go before that. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", meta=(PCG_Overridable, DisplayName="Ignore Jitter", EditCondition="bIgnoreJitter", ClampMin=0, ClampMax=100, Units="Percent"))
	double MaxRestless = 10;

	/** Simulation steps per simulated second. More is slower, and handles fast or small points better. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", AdvancedDisplay, meta=(PCG_Overridable, ClampMin=10, ClampMax=1000))
	int32 StepsPerSecond = 60;

	/** Solver passes per step. More is slower, and makes tall piles more stable. Cluster edges also stretch less: four times less each time this doubles. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Simulation", AdvancedDisplay, meta=(PCG_Overridable, ClampMin=1, ClampMax=64))
	int32 SubSteps = 4;

	/** False, with an error, if a value cannot be used. */
	bool Init(FPCGExContext* InContext, PCGExBox3D::FSimulationSettings& OutSettings) const;
};

/** How the Tensors pin pushes points. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DTensorDetails
{
	GENERATED_BODY()

	FPCGExBox3DTensorDetails()
	{
		// How strong a tensor is matters here, not only where it points.
		Sampling.bNormalize = false;

		// Once normalized, Strength alone decides.
		Sampling.Size.Constant = 1;
	}

	/** Acceleration given by a tensor of length 1, in cm/s2. 980 pushes as hard as gravity, 0 does not push, and negative values pull the other way. Heavy and light points are pushed alike. Points that are at rest only move again when something touches them. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	FPCGExInputShorthandSelectorDouble Strength = FPCGExInputShorthandSelectorDouble(FName("Strength"), 980.0);

	/** How tensors are read. Several tensors are blended by weight, they do not add up. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Tensor Sampling Settings"))
	FPCGExTensorHandlerDetails Sampling;
};

/** What to write on the points. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DOutputDetails
{
	GENERATED_BODY()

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

	/** Write where each point found its collision. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteCollisionSource = false;

	/** Name of the 'FName' attribute to write the type of the source that gave the point its collision to: Shape, Staged, MeshPath, Actor, DynamicMesh or Fallback. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Outputs", meta=(DisplayName="Collision Source", PCG_Overridable, EditCondition="bWriteCollisionSource"))
	FName CollisionSourceAttributeName = FName("CollisionSource");

	/** False, with an error, if an attribute name cannot be used. */
	bool Validate(FPCGExContext* InContext) const;
};

/** The paths that points followed. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DTrajectoryDetails
{
	GENERATED_BODY()

	/** Distance between two points of a path. The start, the end and every impact are always there. Smaller follows bounces more closely, and makes more points. At 0, there is one for every simulation step. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ClampMin=0, Units="cm"))
	double Spacing = 50;

	/** Points that travelled less than this get no path. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, ClampMin=0, Units="cm"))
	double MinLength = 1;

	/** Write when the point was there. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteTime = true;

	/** Name of the 'double' attribute, on the paths, to write the simulated time to, in seconds. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(DisplayName="Time", PCG_Overridable, EditCondition="bWriteTime"))
	FName TimeAttributeName = FName("Time");

	/** Write how fast the point was. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteSpeed = true;

	/** Name of the 'double' attribute, on the paths, to write the speed to, in cm/s. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(DisplayName="Speed", PCG_Overridable, EditCondition="bWriteSpeed"))
	FName SpeedAttributeName = FName("Speed");

	/** Write where the point hit something, and how hard. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, InlineEditConditionToggle))
	bool bWriteImpact = true;

	/** Name of the 'double' attribute, on the paths, to write the speed of the impact to, in cm/s. 0 where nothing was hit at more than 10 cm/s. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(DisplayName="Impact", PCG_Overridable, EditCondition="bWriteImpact"))
	FName ImpactAttributeName = FName("Impact");

	/** False, with an error, if a value or an attribute name cannot be used. */
	bool Validate(FPCGExContext* InContext) const;
};

namespace PCGExBox3D
{
	namespace Labels
	{
		const FName SourceCollidersLabel = FName("Colliders");
		const FName OutputTrajectoriesLabel = FName("Trajectories");
	}

	namespace Colors
	{
		const FLinearColor Node = FLinearColor(1.0f, 0.053613f, 0.0f, 1.0f);
	}

	/** The Map and Colliders pins. */
	void AddCollisionPins(TArray<FPCGPinProperties>& PinProperties, const FPCGExBox3DCollisionDetails& InCollision);

	/** The Map, Colliders and Tensors pins, for the nodes that simulate. */
	void AddInputPins(TArray<FPCGPinProperties>& PinProperties, const FPCGExBox3DCollisionDetails& InCollision);

	/** The Trajectories pin. */
	void AddTrajectoriesPin(TArray<FPCGPinProperties>& PinProperties, bool bEnabled);

#if WITH_EDITOR
	/** Whether changing this property changes the pins. */
	bool ChangesPins(FName InPropertyName);
#endif
}

/** MACRO(Name, Type) for each output: the attribute is Name##AttributeName, written when bWrite##Name is set. */
#define PCGEX_FOREACH_FIELD_BOX3D_OUTPUT(MACRO) \
MACRO(Settled, bool) \
MACRO(SettleTime, double) \
MACRO(Distance, double) \
MACRO(Rotation, double) \
MACRO(InitialTransform, FTransform) \
MACRO(RestsOnCollider, bool) \
MACRO(RestsOnPoint, bool) \
MACRO(TouchedCollider, bool) \
MACRO(TouchedPoint, bool) \
MACRO(ImpactSpeed, double) \
MACRO(LinearVelocity, FVector) \
MACRO(AngularVelocity, FVector) \
MACRO(CollisionSource, FName)
