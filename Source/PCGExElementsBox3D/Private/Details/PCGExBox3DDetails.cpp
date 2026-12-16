// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Details/PCGExBox3DDetails.h"

#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "PCGParamData.h"
#include "PCGPin.h"
#include "Core/PCGExContext.h"
#include "Data/PCGSpatialData.h"
#include "Helpers/PCGExCollectionsHelpers.h"
#include "Helpers/PCGExMetaHelpers.h"

bool FPCGExBox3DSimulationDetails::Init(FPCGExContext* InContext, PCGExBox3D::FSimulationSettings& OutSettings) const
{
	OutSettings.Gravity = Gravity;
	OutSettings.LinearDamping = LinearDamping;
	OutSettings.AngularDamping = AngularDamping;
	OutSettings.StepsPerSecond = FMath::Clamp(StepsPerSecond, 10, 1000);
	OutSettings.SubSteps = FMath::Clamp(SubSteps, 1, 64);
	OutSettings.MaxDuration = MaxDuration;
	OutSettings.bStopWhenSettled = bStopWhenSettled;
	OutSettings.RestSpeed = RestSpeed;

	if (Gravity.ContainsNaN() || !FMath::IsFinite(LinearDamping) || !FMath::IsFinite(AngularDamping) || !FMath::IsFinite(MaxDuration) || !FMath::IsFinite(RestSpeed))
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

namespace PCGExBox3D
{
	bool UsesCollectionMap(const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DColliderDetails& InColliders)
	{
		return InBody.CollisionSource == EPCGExBox3DCollisionSource::CollectionMap || InColliders.ColliderSource == EPCGExBox3DCollisionSource::CollectionMap;
	}

	void AddInputPins(TArray<FPCGPinProperties>& PinProperties, const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DColliderDetails& InColliders)
	{
		if (UsesCollectionMap(InBody, InColliders))
		{
			PCGEX_PIN_PARAMS(PCGExCollections::Labels::SourceCollectionMapLabel, "Collection map information from, or merged from, Staging nodes. Covers both the points and the collider points.", Required)
		}
		PCGEX_PIN_SPATIALS(Labels::SourceCollidersLabel, "What the points collide with. It never moves. Points use their bounds or their mesh. Primitives and collision data use their own collision. Surfaces are seen from above. Dynamic meshes are taken in world space, and only stop what hits their front.", Normal)
	}
}
