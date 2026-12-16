// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DRunner.h"

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "Core/PCGExContext.h"
#include "Core/PCGExMT.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Details/PCGExSettingsDetails.h"
#include "Helpers/PCGExMetaHelpers.h"

namespace PCGExBox3D
{
#pragma region FPointBodies

	FPointBodies::FPointBodies(const TSharedRef<PCGExData::FFacade>& InFacade)
		: Facade(InFacade)
	{
	}

	int32 FPointBodies::GetIOIndex() const
	{
		return Facade->Source->IOIndex;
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
			Body.bStartAsleep = StartAsleep && StartAsleep->Read(Index);
			Body.RollingResistance = RollingResistance->Read(Index);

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

#pragma endregion

#pragma region FRunner

	FRunner::FRunner(FPCGExContext* InContext)
		: Context(InContext)
	{
	}

	bool FRunner::NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, const FName InPointsPin)
	{
		return FCollisionResolver::NeedsGameThread(InContext, InCollision, InPointsPin, Labels::SourceCollidersLabel)
			|| FColliderSources::NeedsGameThread(InContext, Labels::SourceCollidersLabel);
	}

	bool FRunner::Boot(
		const TSharedRef<PCGExData::FPointIOCollection>& InPoints,
		const FPCGExBox3DCollisionDetails& InCollision,
		const FPCGExBox3DColliderDetails& InColliders,
		const FPCGExBox3DSimulationDetails& InSimulation,
		const FPCGExBox3DOutputDetails& InOutputs,
		const bool bTrackContacts)
	{
		if (!InOutputs.Validate(Context) || !InSimulation.Init(Context, SimulationSettings))
		{
			return false;
		}

		SimulationSettings.bTrackContacts = bTrackContacts || InOutputs.bWriteTouchedCollider || InOutputs.bWriteTouchedPoint;
		SimulationSettings.bTrackImpacts = InOutputs.bWriteImpactSpeed;

		Colliders.Friction = InColliders.ColliderFriction;
		Colliders.Restitution = InColliders.ColliderRestitution;
		if (!FMath::IsFinite(Colliders.Friction) || !FMath::IsFinite(Colliders.Restitution))
		{
			PCGE_LOG_C(Error, GraphAndLog, Context, FTEXT("Collider friction and restitution must be finite numbers."));
			return false;
		}

		bWriteCollisionSources = InOutputs.bWriteCollisionSource;
		BakeSettings.Fallback = InCollision.ColliderFallback;
		BakeSettings.SurfaceResolution = FMath::IsFinite(InColliders.SurfaceResolution) ? InColliders.SurfaceResolution : 100;

		FBox PointBounds(ForceInit);
		for (const TSharedPtr<PCGExData::FPointIO>& IO : InPoints->Pairs)
		{
			const FBox Bounds = IO->GetIn()->GetBounds();
			if (Bounds.IsValid && !Bounds.ContainsNaN())
			{
				PointBounds += Bounds;
			}
		}

		ColliderSources.Gather(Context, Labels::SourceCollidersLabel);
		ColliderSources.SetSurfaceAreas(PointBounds, FMath::IsFinite(InColliders.SurfaceMargin) ? InColliders.SurfaceMargin : 0);

		Resolver = MakeUnique<FCollisionResolver>(Context, InCollision);
		Resolver->Boot();
		for (const TSharedPtr<PCGExData::FPointIO>& IO : InPoints->Pairs)
		{
			ResolvedInputs.Add(Resolver->Add(IO.ToSharedRef(), /*bInColliders=*/false));
		}
		ColliderSources.Resolve(Context, *Resolver);

		return true;
	}

	void FRunner::AddAssetDependencies() const
	{
		Resolver->AddDependencies();
	}

	void FRunner::FinishCollision()
	{
		Resolver->Finish();
	}

	TArray<uint64> FRunner::PrepareSurfaces() const
	{
		return ColliderSources.PrepareSurfaces(Context);
	}

	void FRunner::Start(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, TArray<TSharedRef<FPointBodies>>&& InInputs, const EPCGExBox3DWorldScope InScope)
	{
		Inputs = MoveTemp(InInputs);

		// Always on a task: this can be called from the game thread, and a simulation can last for seconds.
		PCGEX_ASYNC_GROUP_CHKD_VOID(InTaskManager, BakeColliders)

		BakeColliders->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE, WeakManager = TWeakPtr<PCGExMT::FTaskManager>(InTaskManager), InScope]()
		{
			PCGEX_ASYNC_THIS
			This->StartSimulations(WeakManager.Pin(), InScope);
		};

		BakeColliders->AddSimpleCallback(
			[PCGEX_ASYNC_THIS_CAPTURE]()
			{
				PCGEX_ASYNC_THIS
				This->Bake();
			});

		BakeColliders->StartSimpleCallbacks();
	}

	void FRunner::Bake()
	{
		Resolver->Build();
		ColliderSources.Bake(Context, BakeSettings, *Resolver, Colliders);
	}

	void FRunner::StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, const EPCGExBox3DWorldScope InScope)
	{
		if (Inputs.IsEmpty())
		{
			return;
		}

		NumBodies = 0;
		bool bAnyKnowsWhatSleeps = false;
		for (const TSharedRef<FPointBodies>& Input : Inputs)
		{
			NumBodies += Input->Bodies.Num();
			bAnyKnowsWhatSleeps |= Input->KnowsWhatSleeps();
		}

		// One input without the attribute is fine, none with it is a mistake.
		if (!bAnyKnowsWhatSleeps)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FTEXT("Start Asleep reads an attribute that no input has, so every point starts awake."));
		}

		PCGEX_ASYNC_GROUP_CHKD_VOID(InTaskManager, SimulateTasks)

		if (InScope == EPCGExBox3DWorldScope::Shared)
		{
			SimulateTasks->AddSimpleCallback(
				[PCGEX_ASYNC_THIS_CAPTURE]()
				{
					PCGEX_ASYNC_THIS
					This->Simulate(This->Inputs);
				});
		}
		else
		{
			for (int32 i = 0; i < Inputs.Num(); i++)
			{
				SimulateTasks->AddSimpleCallback(
					[PCGEX_ASYNC_THIS_CAPTURE, i]()
					{
						PCGEX_ASYNC_THIS
						This->Simulate(MakeArrayView(&This->Inputs[i], 1));
					});
			}
		}

		SimulateTasks->StartSimpleCallbacks();
	}

	void FRunner::SetCollision(FPointBodies& InInput) const
	{
		const int32 IOIndex = InInput.GetIOIndex();
		if (!ResolvedInputs.IsValidIndex(IOIndex))
		{
			return;
		}

		const TConstArrayView<FPointCollision> Collisions = Resolver->Get(ResolvedInputs[IOIndex]);
		check(Collisions.Num() == InInput.Bodies.Num());

		for (int32 i = 0; i < Collisions.Num(); i++)
		{
			FBody& Body = InInput.Bodies[i];
			Body.Geometry = Resolver->GetGeometry(Collisions[i].Geometry);
			Body.Shape = GetBoundsShape(Collisions[i].Shape);
			Body.bEnabled &= Body.Geometry || Collisions[i].Shape != EPCGExBox3DFallback::LeaveOut;

			// Box3D applies the resistance of either body, so a box would slow down the spheres that touch it.
			if (!Body.Geometry && Body.Shape == EPCGExBox3DShape::Box)
			{
				Body.RollingResistance = 0;
			}
		}

		if (bWriteCollisionSources)
		{
			InInput.CollisionSources.SetNum(Collisions.Num());
			for (int32 i = 0; i < Collisions.Num(); i++)
			{
				InInput.CollisionSources[i] = Resolver->GetSourceName(Collisions[i].Source);
			}
		}
	}

	void FRunner::Simulate(const TConstArrayView<TSharedRef<FPointBodies>> InInputs) const
	{
		TArray<TArrayView<FBody>> Groups;
		Groups.Reserve(InInputs.Num());

		TArray<FLink> Links;
		int32 NumLocalBodies = 0;
		for (const TSharedRef<FPointBodies>& Input : InInputs)
		{
			SetCollision(*Input);
			Groups.Add(Input->Bodies);
			Links.Append(Input->Links);
			NumLocalBodies += Input->Bodies.Num();
		}

		FSimulationSettings LocalSettings = SimulationSettings;
		LocalSettings.NumWorkers = GetBestNumWorkers(NumLocalBodies, NumBodies);

		const double StartTime = FPlatformTime::Seconds();
		const ESimulationResult Result = PCGExBox3D::Simulate(LocalSettings, Groups, Colliders, [this]() { return Context->IsWorkCancelled(); }, Links);

		if (Result == ESimulationResult::TooManyWorlds)
		{
			PCGE_LOG_C(Error, GraphAndLog, Context, FTEXT("Too many Box3D simulations are running at the same time. Some points were not simulated."));
		}

		if (Result != ESimulationResult::Success)
		{
			return;
		}

		UE_LOG(
			LogPCGEx, Verbose, TEXT("Box3D : Simulate : %d points and %d links on %d threads in %.1f ms."),
			NumLocalBodies, Links.Num(), LocalSettings.NumWorkers, (FPlatformTime::Seconds() - StartTime) * 1000);

		int32 NumCopied = 0;
		for (const TSharedRef<FPointBodies>& Input : InInputs)
		{
			for (FLink& Link : Input->Links)
			{
				Link = Links[NumCopied++];
			}
		}

		int32 NumEscaped = 0;
		for (const TArrayView<FBody>& Group : Groups)
		{
			for (const FBody& Body : Group)
			{
				NumEscaped += Body.IsSimulated() && ColliderSources.IsOverUnreadSurface(Body.Location);
			}
		}

		if (NumEscaped)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) went further than the surfaces on the Colliders pin were read, and passed through them. Increase Surface Margin."), FText::AsNumber(NumEscaped)));
		}
	}

#pragma endregion
}
