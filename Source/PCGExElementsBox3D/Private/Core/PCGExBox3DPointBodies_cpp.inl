// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DPointBodies.h"

#include "PCGExCoreMacros.h"
#include "PCGModule.h"
#include "Core/PCGExContext.h"
#include "Core/PCGExMT.h"
#include "Core/PCGExTensorFactoryProvider.h"
#include "Core/PCGExTensorHandler.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Details/PCGExSettingsDetails.h"

namespace PCGExBox3D
{
	namespace PointBodies
	{
		FAxes GetAxes(const FVector& InValue)
		{
			return {InValue.X != 0, InValue.Y != 0, InValue.Z != 0};
		}
	}

	FPointBodies::FPointBodies(const TSharedRef<PCGExData::FFacade>& InFacade)
		: Facade(InFacade)
	{
	}

	bool FPointBodies::Init(const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DOutputDetails& InOutputs)
	{
		Details = &InBody;

#define PCGEX_BOX3D_INIT_VALUE(_NAME) _NAME = InBody._NAME.GetValueSetting(); if (!_NAME->Init(Facade)) { return false; }
		PCGEX_BOX3D_INIT_VALUE(Density)
		PCGEX_BOX3D_INIT_VALUE(Friction)
		PCGEX_BOX3D_INIT_VALUE(Restitution)
		PCGEX_BOX3D_INIT_VALUE(GravityScale)
		PCGEX_BOX3D_INIT_VALUE(LinearVelocity)
		PCGEX_BOX3D_INIT_VALUE(AngularVelocity)
		PCGEX_BOX3D_INIT_VALUE(LockPosition)
		PCGEX_BOX3D_INIT_VALUE(LockRotation)

		PCGEX_BOX3D_INIT_VALUE(RollingResistance)
#undef PCGEX_BOX3D_INIT_VALUE

		// New points next to settled ones have no reason to carry the attribute, so not having it is not an error.
		StartAsleep = InBody.StartAsleep.GetValueSetting(/*bQuiet=*/true);
		if (!StartAsleep->Init(Facade))
		{
			StartAsleep.Reset();
		}

#define PCGEX_BOX3D_INIT_WRITER(_NAME, _TYPE) \
		if (InOutputs.bWrite##_NAME) { _NAME##Writer = Facade->GetWritable<_TYPE>(InOutputs._NAME##AttributeName, _TYPE{}, true, PCGExData::EBufferInit::New); }
		PCGEX_FOREACH_FIELD_BOX3D_OUTPUT(PCGEX_BOX3D_INIT_WRITER)
#undef PCGEX_BOX3D_INIT_WRITER

		Facade->GetOut()->AllocateProperties(EPCGPointNativeProperties::Transform);

		Bodies.SetNum(Facade->GetNum());
		return true;
	}

	bool FPointBodies::InitTensors(FPCGExContext* InContext, const FPCGExBox3DTensorDetails& InDetails, const TArray<TObjectPtr<const UPCGExTensorFactoryData>>& InFactories)
	{
		Strength = InDetails.Strength.GetValueSetting();
		if (!Strength->Init(Facade))
		{
			return false;
		}
		Strengths.SetNumZeroed(Facade->GetNum());

		TensorsHandler = MakeShared<PCGExTensor::FTensorsHandler>(InDetails.Sampling);
		return TensorsHandler->Init(InContext, InFactories, Facade);
	}

	FVector FPointBodies::GetAcceleration(const int32 InIndex, const FTransform& InTransform) const
	{
		if (Strengths[InIndex] == 0)
		{
			return FVector::ZeroVector;
		}

		bool bSuccess = false;
		const PCGExTensor::FTensorSample Sample = TensorsHandler->Sample(InIndex, InTransform, bSuccess);
		return bSuccess ? Sample.DirectionAndSize * Strengths[InIndex] : FVector::ZeroVector;
	}

	void FPointBodies::Read(const PCGExMT::FScope& Scope)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FPointBodies::Read);

		const UPCGBasePointData* InPointData = Facade->GetIn();
		const TConstPCGValueRange<FTransform> Transforms = InPointData->GetConstTransformValueRange();
		const TConstPCGValueRange<FVector> BoundsMin = InPointData->GetConstBoundsMinValueRange();
		const TConstPCGValueRange<FVector> BoundsMax = InPointData->GetConstBoundsMaxValueRange();

		int32 LocalNumInvalid = 0;

		PCGEX_SCOPE_LOOP(Index)
		{
			const FTransform& Transform = Transforms[Index];

			FBody& Body = Bodies[Index];
			Body.Set(Transform, BoundsMin[Index], BoundsMax[Index]);
			Body.Scale = Transform.GetScale3D();

			Body.Density = Density->Read(Index);
			Body.Friction = Friction->Read(Index);
			Body.Restitution = Restitution->Read(Index);
			Body.GravityScale = GravityScale->Read(Index);
			Body.LinearVelocity = LinearVelocity->Read(Index);
			Body.AngularVelocity = AngularVelocity->Read(Index);
			Body.LockedPosition = PointBodies::GetAxes(LockPosition->Read(Index));
			Body.LockedRotation = PointBodies::GetAxes(LockRotation->Read(Index));
			Body.bStartAsleep = StartAsleep && StartAsleep->Read(Index);
			Body.RollingResistance = RollingResistance->Read(Index);

			if (Strength)
			{
				Strengths[Index] = Strength->Read(Index);
			}

			if (InitialTransformWriter)
			{
				InitialTransformWriter->SetValue(Index, Transform);
			}

			if (!Body.IsValid())
			{
				LocalNumInvalid++;
			}
		}

		NumInvalid += LocalNumInvalid;
	}

	void FPointBodies::ReportInvalid(FPCGExContext* InContext) const
	{
		if (NumInvalid > 0)
		{
			PCGEX_LOG_INVALID_INPUT(
				InContext,
				FText::Format(FTEXT("{0} point(s) have a transform, bounds or body property that is not a finite number. They are left out of the simulation."), FText::AsNumber(NumInvalid.load())));
		}
	}

	TArray<double> FPointBodies::ApplyResults()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FPointBodies::ApplyResults);

		const TPCGValueRange<FTransform> OutTransforms = Facade->GetOut()->GetTransformValueRange(false);

		TArray<double> Distances;
		Distances.SetNumZeroed(Bodies.Num());

#define PCGEX_BOX3D_WRITE(_NAME, _VALUE) if (_NAME##Writer) { _NAME##Writer->SetValue(i, _VALUE); }

		PCGEX_PARALLEL_FOR(
			Bodies.Num(),

			const FBody& Body = Bodies[i];
			FTransform& Transform = OutTransforms[i];

			double Rotation = 0;
			if (Body.IsSimulated())
			{
				Distances[i] = FVector::Dist(Transform.GetLocation(), Body.Location);
				Rotation = FMath::RadiansToDegrees(Transform.GetRotation().GetNormalized().AngularDistance(Body.Rotation));
				Transform.SetLocation(Body.Location);
				Transform.SetRotation(Body.Rotation);
			}

			PCGEX_BOX3D_WRITE(Settled, Body.bSettled)
			PCGEX_BOX3D_WRITE(SettleTime, Body.SettleTime)
			PCGEX_BOX3D_WRITE(Distance, Distances[i])
			PCGEX_BOX3D_WRITE(Rotation, Rotation)
			PCGEX_BOX3D_WRITE(RestsOnCollider, Body.bRestsOnCollider)
			PCGEX_BOX3D_WRITE(RestsOnPoint, Body.bRestsOnBody)
			PCGEX_BOX3D_WRITE(TouchedCollider, Body.bTouchedCollider)
			PCGEX_BOX3D_WRITE(TouchedPoint, Body.bTouchedBody)
			PCGEX_BOX3D_WRITE(ImpactSpeed, Body.MaxImpactSpeed)
			PCGEX_BOX3D_WRITE(LinearVelocity, Body.EndLinearVelocity)
			PCGEX_BOX3D_WRITE(AngularVelocity, Body.EndAngularVelocity)
			PCGEX_BOX3D_WRITE(CollisionSource, CollisionSources.IsValidIndex(i) ? CollisionSources[i] : NAME_None)
		)

#undef PCGEX_BOX3D_WRITE

		return Distances;
	}
}
