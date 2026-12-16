// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Details/PCGExBox3DDetails.h"

#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "PCGParamData.h"
#include "PCGPin.h"
#include "Core/PCGExContext.h"
#include "Core/PCGExTensorFactoryProvider.h"
#include "Data/PCGSpatialData.h"
#include "Helpers/PCGExCollectionsHelpers.h"
#include "Helpers/PCGExMetaHelpers.h"

bool FPCGExBox3DSurfaceDetails::Validate(FPCGExContext* InContext) const
{
	if (!FMath::IsFinite(SurfaceResolution) || !FMath::IsFinite(SurfaceMargin))
	{
		PCGE_LOG_C(Error, GraphAndLog, InContext, FTEXT("Surface resolution and margin must be finite numbers."));
		return false;
	}

	return true;
}

bool FPCGExBox3DColliderDetails::Validate(FPCGExContext* InContext) const
{
	if (!Super::Validate(InContext))
	{
		return false;
	}

	if (!FMath::IsFinite(ColliderFriction) || !FMath::IsFinite(ColliderRestitution))
	{
		PCGE_LOG_C(Error, GraphAndLog, InContext, FTEXT("Collider friction and restitution must be finite numbers."));
		return false;
	}

	return true;
}

bool FPCGExBox3DSimulationDetails::Init(FPCGExContext* InContext, PCGExBox3D::FSimulationSettings& OutSettings) const
{
	OutSettings.Gravity = Gravity;
	OutSettings.LinearDamping = LinearDamping;
	OutSettings.AngularDamping = AngularDamping;
	OutSettings.DampingGrowth = DampingGrowth;
	OutSettings.StepsPerSecond = FMath::Clamp(StepsPerSecond, 10, 1000);
	OutSettings.SubSteps = FMath::Clamp(SubSteps, 1, 64);
	OutSettings.MaxDuration = MaxDuration;
	OutSettings.bStopWhenSettled = bStopWhenSettled;
	OutSettings.RestSpeed = RestSpeed;
	if (bIgnoreJitter)
	{
		OutSettings.MaxRestless = FMath::Clamp(MaxRestless, 0.0, 100.0) / 100;
	}

	if (Gravity.ContainsNaN() || !FMath::IsFinite(LinearDamping) || !FMath::IsFinite(AngularDamping) || !FMath::IsFinite(DampingGrowth) || !FMath::IsFinite(MaxDuration) || !FMath::IsFinite(RestSpeed) || !FMath::IsFinite(MaxRestless))
	{
		PCGE_LOG_C(Error, GraphAndLog, InContext, FTEXT("Gravity, damping, duration and rest speed must be finite numbers."));
		return false;
	}

	return true;
}

bool FPCGExBox3DOutputDetails::Validate(FPCGExContext* InContext) const
{
#define PCGEX_BOX3D_VALIDATE_NAME(_NAME, _TYPE) if (bWrite##_NAME) { PCGEX_VALIDATE_NAME_C(InContext, _NAME##AttributeName) }
	PCGEX_FOREACH_FIELD_BOX3D_OUTPUT(PCGEX_BOX3D_VALIDATE_NAME)
#undef PCGEX_BOX3D_VALIDATE_NAME
	return true;
}

bool FPCGExBox3DTrajectoryDetails::Validate(FPCGExContext* InContext) const
{
	if (!FMath::IsFinite(Spacing) || !FMath::IsFinite(MinLength))
	{
		PCGE_LOG_C(Error, GraphAndLog, InContext, FTEXT("The spacing and the minimum length of trajectories must be finite numbers."));
		return false;
	}

	if (bWriteTime) { PCGEX_VALIDATE_NAME_C(InContext, TimeAttributeName) }
	if (bWriteSpeed) { PCGEX_VALIDATE_NAME_C(InContext, SpeedAttributeName) }
	if (bWriteImpact) { PCGEX_VALIDATE_NAME_C(InContext, ImpactAttributeName) }
	return true;
}

namespace PCGExBox3D
{
	void AddTrajectoriesPin(TArray<FPCGPinProperties>& PinProperties, const bool bEnabled)
	{
		if (bEnabled)
		{
			PCGEX_PIN_POINTS(Labels::OutputTrajectoriesLabel, "The path each point followed, with the attributes the point came with. Points that did not move have none.", Normal)
		}
		else
		{
			PCGEX_PIN_POINTS(Labels::OutputTrajectoriesLabel, "The path each point followed. Empty: Write Trajectories is off.", Advanced)
		}
	}

	void AddCollisionPins(TArray<FPCGPinProperties>& PinProperties, const FPCGExBox3DCollisionDetails& InCollision)
	{
		if (InCollision.HasStagedSource())
		{
			PCGEX_PIN_PARAMS(PCGExCollections::Labels::SourceCollectionMapLabel, "Collection map information from, or merged from, Staging nodes. Covers both the points and the collider points. Needed by staged points.", Normal)
		}
		else
		{
			PCGEX_PIN_PARAMS(PCGExCollections::Labels::SourceCollectionMapLabel, "Collection map information from, or merged from, Staging nodes. Not used: no collision source is Staged.", Advanced)
		}
		PCGEX_PIN_SPATIALS(Labels::SourceCollidersLabel, "What the points collide with. It never moves. Points find their collision like those of the main input. Primitives and collision data use their own collision. Surfaces are seen from above. Dynamic meshes are taken in world space, and only stop what hits their front.", Normal)
	}

	void AddInputPins(TArray<FPCGPinProperties>& PinProperties, const FPCGExBox3DCollisionDetails& InCollision)
	{
		AddCollisionPins(PinProperties, InCollision);
		PCGEX_PIN_FACTORIES(PCGExTensor::SourceTensorsLabel, "Push the points while they are simulated, on top of gravity.", Normal, FPCGExDataTypeInfoTensor::AsId())
	}

#if WITH_EDITOR
	bool ChangesPins(const FName InPropertyName)
	{
		return InPropertyName == GET_MEMBER_NAME_CHECKED(FPCGExBox3DCollisionDetails, Sources)
			|| InPropertyName == GET_MEMBER_NAME_CHECKED(FPCGExBox3DCollisionSource, Type);
	}
#endif
}
