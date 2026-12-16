// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Elements/PCGExBox3DSimulate.h"

#include "PCGExLog.h"
#include "PCGModule.h"
#include "PCGParamData.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Details/PCGExSettingsDetails.h"
#include "Helpers/PCGExCollectionsHelpers.h"

#define LOCTEXT_NAMESPACE "PCGExBox3DSimulateElement"
#define PCGEX_NAMESPACE Box3DSimulate

#define PCGEX_FOREACH_FIELD_BOX3D_SIMULATE(MACRO) \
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
MACRO(AngularVelocity, FVector)

#pragma region UPCGExBox3DSimulateSettings

TArray<FPCGPinProperties> UPCGExBox3DSimulateSettings::InputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::InputPinProperties();
	if (UsesCollectionMap())
	{
		PCGEX_PIN_PARAMS(PCGExCollections::Labels::SourceCollectionMapLabel, "Collection map information from, or merged from, Staging nodes. Covers both the points and the collider points.", Required)
	}
	PCGEX_PIN_SPATIALS(PCGExBox3DSimulate::Labels::SourceCollidersLabel, "What the points collide with. It never moves. Points use their bounds or their mesh. Primitives and collision data use their own collision. Surfaces are seen from above. Dynamic meshes are taken in world space, and only stop what hits their front.", Normal)
	return PinProperties;
}

bool UPCGExBox3DSimulateSettings::WantsDataStealing() const
{
	// Pruning rebuilds the points.
	return Super::WantsDataStealing() && !WantsPruning();
}

PCGExData::EIOInit UPCGExBox3DSimulateSettings::GetMainDataInitializationPolicy() const
{
	return WantsDataStealing() ? PCGExData::EIOInit::Forward : PCGExData::EIOInit::Duplicate;
}

PCGEX_INITIALIZE_ELEMENT(Box3DSimulate)

PCGEX_ELEMENT_BATCH_POINT_IMPL_ADV(Box3DSimulate)

#pragma endregion

#pragma region FPCGExBox3DSimulateElement

void FPCGExBox3DSimulateContext::RegisterAssetDependencies()
{
	FPCGExPointsProcessorContext::RegisterAssetDependencies();
	MeshLibrary.AddDependencies(this);
}

bool FPCGExBox3DSimulateElement::CanExecuteOnlyOnMainThread(FPCGContext* Context) const
{
	if (!Context || Context->CurrentPhase != EPCGExecutionPhase::PrepareData)
	{
		return false;
	}

	// The preparation reads the collision of meshes, and what is behind primitives and collision data.
	const UPCGExBox3DSimulateSettings* Settings = Context->GetInputSettings<UPCGExBox3DSimulateSettings>();
	return Settings->CollisionSource != EPCGExBox3DCollisionSource::Bounds
		|| Settings->ColliderSource != EPCGExBox3DCollisionSource::Bounds
		|| PCGExBox3D::FColliderSources::NeedsGameThread(Context, PCGExBox3DSimulate::Labels::SourceCollidersLabel);
}

bool FPCGExBox3DSimulateElement::Boot(FPCGExContext* InContext) const
{
	if (!FPCGExPointsProcessorElement::Boot(InContext))
	{
		return false;
	}

	PCGEX_CONTEXT_AND_SETTINGS(Box3DSimulate)

#define PCGEX_BOX3D_VALIDATE_NAME(_NAME, _TYPE) PCGEX_VALIDATE_NAME_CONDITIONAL(Settings->bWrite##_NAME, Settings->_NAME##AttributeName)
	PCGEX_FOREACH_FIELD_BOX3D_SIMULATE(PCGEX_BOX3D_VALIDATE_NAME)
#undef PCGEX_BOX3D_VALIDATE_NAME

	PCGExBox3D::FSimulationSettings& Simulation = Context->SimulationSettings;
	Simulation.Gravity = Settings->Gravity;
	Simulation.LinearDamping = Settings->LinearDamping;
	Simulation.AngularDamping = Settings->AngularDamping;
	Simulation.StepsPerSecond = FMath::Clamp(Settings->StepsPerSecond, 10, 1000);
	Simulation.SubSteps = FMath::Clamp(Settings->SubSteps, 1, 64);
	Simulation.MaxDuration = Settings->MaxDuration;
	Simulation.bStopWhenSettled = Settings->bStopWhenSettled;
	Simulation.bTrackContacts = Settings->bWriteTouchedCollider || Settings->bWriteTouchedPoint || Settings->bPruneUntouched;
	Simulation.bTrackImpacts = Settings->bWriteImpactSpeed;

	if (Simulation.Gravity.ContainsNaN()
		|| !FMath::IsFinite(Simulation.LinearDamping)
		|| !FMath::IsFinite(Simulation.AngularDamping)
		|| !FMath::IsFinite(Simulation.MaxDuration))
	{
		PCGE_LOG(Error, GraphAndLog, FTEXT("Gravity, damping and duration must be finite numbers."));
		return false;
	}

	Context->Colliders.Friction = Settings->ColliderFriction;
	Context->Colliders.Restitution = Settings->ColliderRestitution;
	if (!FMath::IsFinite(Context->Colliders.Friction) || !FMath::IsFinite(Context->Colliders.Restitution))
	{
		PCGE_LOG(Error, GraphAndLog, FTEXT("Collider friction and restitution must be finite numbers."));
		return false;
	}

	Context->BakeSettings.PointShape = Settings->ColliderShape;
	Context->BakeSettings.Fallback = Settings->Fallback;
	Context->BakeSettings.SurfaceResolution = FMath::IsFinite(Settings->SurfaceResolution) ? Settings->SurfaceResolution : 100;

	FBox PointBounds(ForceInit);
	for (const TSharedPtr<PCGExData::FPointIO>& IO : Context->MainPoints->Pairs)
	{
		const FBox Bounds = IO->GetIn()->GetBounds();
		if (Bounds.IsValid && !Bounds.ContainsNaN())
		{
			PointBounds += Bounds;
		}
	}

	Context->ColliderSources.Gather(Context, PCGExBox3DSimulate::Labels::SourceCollidersLabel);
	Context->ColliderSources.SetSurfaceAreas(PointBounds, FMath::IsFinite(Settings->SurfaceMargin) ? Settings->SurfaceMargin : 0);

	if (Settings->UsesCollectionMap())
	{
		Context->CollectionPickUnpacker = MakeShared<PCGExCollections::FPickUnpacker>();
		Context->CollectionPickUnpacker->UnpackPin(InContext, PCGExCollections::Labels::SourceCollectionMapLabel);

		if (!Context->CollectionPickUnpacker->HasValidMapping())
		{
			PCGE_LOG(Error, GraphAndLog, FTEXT("Could not rebuild a valid asset mapping from the provided map."));
			return false;
		}
	}

	auto MakeSelection = [](const EPCGExBox3DCollisionSource Source, const FName Layer, const FName AttributeName)
	{
		return PCGExBox3D::FMeshSelection{Source, Source == EPCGExBox3DCollisionSource::CollectionMap ? PCGExCollections::Labels::EntryIdxName(Layer) : AttributeName};
	};

	if (Settings->CollisionSource == EPCGExBox3DCollisionSource::MeshAttribute)
	{
		PCGEX_VALIDATE_NAME_CONSUMABLE(Settings->AssetPathAttributeName)
	}

	if (Settings->CollisionSource != EPCGExBox3DCollisionSource::Bounds)
	{
		const PCGExBox3D::FMeshSelection Selection = MakeSelection(Settings->CollisionSource, Settings->StagingLayer, Settings->AssetPathAttributeName);
		for (const TSharedPtr<PCGExData::FPointIO>& IO : Context->MainPoints->Pairs)
		{
			Context->PointMeshes.Add(Context->MeshLibrary.ReadPoints(Context, IO.ToSharedRef(), Selection, Context->CollectionPickUnpacker.Get(), /*bInMoving=*/true));
		}
	}

	if (Settings->ColliderSource != EPCGExBox3DCollisionSource::Bounds)
	{
		const PCGExBox3D::FMeshSelection Selection = MakeSelection(Settings->ColliderSource, Settings->ColliderStagingLayer, Settings->ColliderAssetPathAttributeName);
		Context->ColliderSources.ReadMeshes(Context, Selection, Context->CollectionPickUnpacker.Get(), Context->MeshLibrary);
	}

	return true;
}

void FPCGExBox3DSimulateElement::PostLoadAssetsDependencies(FPCGExContext* InContext) const
{
	FPCGExPointsProcessorElement::PostLoadAssetsDependencies(InContext);

	PCGEX_CONTEXT(Box3DSimulate)
	Context->MeshLibrary.Capture(Context);
}

void FPCGExBox3DSimulateElement::RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	PCGEX_CONTEXT(Box3DSimulate)
	Context->DynamicDependencies.Append(Context->ColliderSources.PrepareSurfaces(Context));
}

bool FPCGExBox3DSimulateElement::AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	TRACE_CPUPROFILER_EVENT_SCOPE(FPCGExBox3DSimulateElement::Execute);

	PCGEX_CONTEXT_AND_SETTINGS(Box3DSimulate)
	PCGEX_EXECUTION_CHECK
	PCGEX_ON_INITIAL_EXECUTION
	{
		if (!Context->StartBatchProcessingPoints(
			[&](const TSharedPtr<PCGExData::FPointIO>& Entry)
			{
				return true;
			},
			[&](const TSharedPtr<PCGExPointsMT::IBatch>& NewBatch)
			{
				NewBatch->bRequiresWriteStep = true;
			}))
		{
			return Context->CancelExecution(TEXT("Could not find any points to simulate."));
		}
	}

	PCGEX_POINTS_BATCH_PROCESSING(PCGExCommon::States::State_Done)

	Context->MainPoints->StageOutputs();
	return Context->TryComplete();
}

#pragma endregion

#pragma region PCGExBox3DSimulate

namespace PCGExBox3DSimulate
{
	bool FProcessor::Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulate::Process);

		PointDataFacade->bSupportsScopedGet = Context->bScopedAttributeGet;

		if (!IProcessor::Process(InTaskManager))
		{
			return false;
		}

		PCGEX_INIT_IO(PointDataFacade->Source, Settings->GetMainDataInitializationPolicy())

#define PCGEX_BOX3D_INIT_VALUE(_NAME) _NAME = Settings->_NAME.GetValueSetting(); if (!_NAME->Init(PointDataFacade)) { return false; }
		PCGEX_BOX3D_INIT_VALUE(Density)
		PCGEX_BOX3D_INIT_VALUE(Friction)
		PCGEX_BOX3D_INIT_VALUE(Restitution)
		PCGEX_BOX3D_INIT_VALUE(GravityScale)
		PCGEX_BOX3D_INIT_VALUE(LinearVelocity)
		PCGEX_BOX3D_INIT_VALUE(AngularVelocity)

		// Hidden for boxes: a leftover attribute name must not fail the node.
		if (Settings->UsesRollingResistance())
		{
			PCGEX_BOX3D_INIT_VALUE(RollingResistance)
		}
#undef PCGEX_BOX3D_INIT_VALUE

		// New points next to settled ones have no reason to carry the attribute, so not having it is not an error.
		StartAsleep = Settings->StartAsleep.GetValueSetting(/*bQuiet=*/true);
		if (!StartAsleep->Init(PointDataFacade))
		{
			StartAsleep.Reset();
		}

#define PCGEX_BOX3D_INIT_WRITER(_NAME, _TYPE) \
		if (Settings->bWrite##_NAME) { _NAME##Writer = PointDataFacade->GetWritable<_TYPE>(Settings->_NAME##AttributeName, _TYPE{}, true, PCGExData::EBufferInit::New); }
		PCGEX_FOREACH_FIELD_BOX3D_SIMULATE(PCGEX_BOX3D_INIT_WRITER)
#undef PCGEX_BOX3D_INIT_WRITER

		PointDataFacade->GetOut()->AllocateProperties(EPCGPointNativeProperties::Transform);

		Bodies.SetNum(PointDataFacade->GetNum());

		StartParallelLoopForPoints();
		return true;
	}

	void FProcessor::ProcessPoints(const PCGExMT::FScope& Scope)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulate::ProcessPoints);

		PointDataFacade->Fetch(Scope);

		const UPCGBasePointData* InPointData = PointDataFacade->GetIn();
		const TConstPCGValueRange<FTransform> Transforms = InPointData->GetConstTransformValueRange();
		const TConstPCGValueRange<FVector> BoundsMin = InPointData->GetConstBoundsMinValueRange();
		const TConstPCGValueRange<FVector> BoundsMax = InPointData->GetConstBoundsMaxValueRange();

		int32 LocalNumInvalid = 0;

		PCGEX_SCOPE_LOOP(Index)
		{
			const FTransform& Transform = Transforms[Index];

			PCGExBox3D::FBody& Body = Bodies[Index];
			Body.Set(Transform, BoundsMin[Index], BoundsMax[Index]);
			Body.Shape = Settings->Shape;
			Body.Scale = Transform.GetScale3D();

			Body.Density = Density->Read(Index);
			Body.Friction = Friction->Read(Index);
			Body.Restitution = Restitution->Read(Index);
			Body.GravityScale = GravityScale->Read(Index);
			Body.LinearVelocity = LinearVelocity->Read(Index);
			Body.AngularVelocity = AngularVelocity->Read(Index);
			Body.bStartAsleep = StartAsleep && StartAsleep->Read(Index);
			if (RollingResistance)
			{
				Body.RollingResistance = RollingResistance->Read(Index);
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

	void FProcessor::OnPointsProcessingComplete()
	{
		if (NumInvalid > 0)
		{
			PCGEX_LOG_INVALID_INPUT(
				Context,
				FText::Format(FTEXT("{0} point(s) have a transform, bounds or body property that is not a finite number. They are left out of the simulation."), FText::AsNumber(NumInvalid.load())));
		}
	}

	void FProcessor::ResolveMeshes()
	{
		if (!Context->PointMeshes.IsValidIndex(PointDataFacade->Source->IOIndex))
		{
			return;
		}

		const TArray<int32>& Meshes = Context->PointMeshes[PointDataFacade->Source->IOIndex];
		for (int32 i = 0; i < Bodies.Num(); i++)
		{
			PCGExBox3D::FBody& Body = Bodies[i];
			Body.Geometry = Context->MeshLibrary.Get(Meshes[i], Body.Scale);
			Body.bEnabled = Body.Geometry || Settings->Fallback != EPCGExBox3DFallback::Skip;
		}
	}

	void FProcessor::Write()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulate::Write);

		const TPCGValueRange<FTransform> OutTransforms = PointDataFacade->GetOut()->GetTransformValueRange(false);

		const bool bPrune = Settings->WantsPruning();
		TArray<int8> Keep;
		if (bPrune)
		{
			Keep.Init(1, Bodies.Num());
		}

#define PCGEX_BOX3D_WRITE(_NAME, _VALUE) if (_NAME##Writer) { _NAME##Writer->SetValue(i, _VALUE); }

		PCGEX_PARALLEL_FOR(
			Bodies.Num(),

			const PCGExBox3D::FBody& Body = Bodies[i];
			FTransform& Transform = OutTransforms[i];

			double Distance = 0;
			double Rotation = 0;
			if (Body.IsSimulated())
			{
				Distance = FVector::Dist(Transform.GetLocation(), Body.Location);
				Rotation = FMath::RadiansToDegrees(Transform.GetRotation().GetNormalized().AngularDistance(Body.Rotation));
				Transform.SetLocation(Body.Location);
				Transform.SetRotation(Body.Rotation);
			}

			PCGEX_BOX3D_WRITE(Settled, Body.bSettled)
			PCGEX_BOX3D_WRITE(SettleTime, Body.SettleTime)
			PCGEX_BOX3D_WRITE(Distance, Distance)
			PCGEX_BOX3D_WRITE(Rotation, Rotation)
			PCGEX_BOX3D_WRITE(RestsOnCollider, Body.bRestsOnCollider)
			PCGEX_BOX3D_WRITE(RestsOnPoint, Body.bRestsOnBody)
			PCGEX_BOX3D_WRITE(TouchedCollider, Body.bTouchedCollider)
			PCGEX_BOX3D_WRITE(TouchedPoint, Body.bTouchedBody)
			PCGEX_BOX3D_WRITE(ImpactSpeed, Body.MaxImpactSpeed)
			PCGEX_BOX3D_WRITE(LinearVelocity, Body.EndLinearVelocity)
			PCGEX_BOX3D_WRITE(AngularVelocity, Body.EndAngularVelocity)

			if (bPrune)
			{
				Keep[i] = !(Settings->bPruneUnsettled && !Body.bSettled)
					&& !(Settings->bPruneUntouched && !Body.bTouchedCollider && !Body.bTouchedBody)
					&& !(Settings->bPruneByDistance && Distance > Settings->MaxDistance);
			}
		)

#undef PCGEX_BOX3D_WRITE

		if (!bPrune)
		{
			PointDataFacade->WriteFastest(TaskManager);
			return;
		}

		PointDataFacade->WriteBuffers(
			TaskManager,
			[PCGEX_ASYNC_THIS_CAPTURE, Keep = MoveTemp(Keep)]() mutable
			{
				PCGEX_ASYNC_THIS
				(void)This->PointDataFacade->Source->Gather(Keep);
			});
	}

	void FBatch::CompleteWork()
	{
		// Always on a task: this can run on the game thread, and a simulation can last for seconds.
		PCGEX_ASYNC_GROUP_CHKD_VOID(TaskManager, BakeColliders)

		BakeColliders->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE]()
		{
			PCGEX_ASYNC_THIS
			This->StartSimulations();
		};

		BakeColliders->AddSimpleCallback(
			[PCGEX_ASYNC_THIS_CAPTURE]()
			{
				PCGEX_ASYNC_THIS
				FPCGExBox3DSimulateContext* Context = This->GetContext<FPCGExBox3DSimulateContext>();
				Context->MeshLibrary.Build();
				Context->ColliderSources.Bake(Context, Context->BakeSettings, Context->MeshLibrary, Context->Colliders);
			});

		BakeColliders->StartSimpleCallbacks();
	}

	void FBatch::StartSimulations()
	{
		const UPCGExBox3DSimulateSettings* Settings = ExecutionContext->GetInputSettings<UPCGExBox3DSimulateSettings>();
		check(Settings)

		TArray<int32> ValidProcessors;
		ValidProcessors.Reserve(Processors.Num());
		for (int32 i = 0; i < Processors.Num(); i++)
		{
			if (Processors[i]->bIsProcessorValid)
			{
				ValidProcessors.Add(i);
			}
		}

		if (ValidProcessors.IsEmpty())
		{
			return;
		}

		NumBodies = 0;
		bool bAnyKnowsWhatSleeps = false;
		for (const int32 ProcessorIndex : ValidProcessors)
		{
			const TSharedRef<FProcessor> Processor = GetProcessorRef<FProcessor>(ProcessorIndex);
			NumBodies += Processor->Bodies.Num();
			bAnyKnowsWhatSleeps |= Processor->KnowsWhatSleeps();
		}

		// One input without the attribute is fine, none with it is a mistake.
		if (!bAnyKnowsWhatSleeps)
		{
			PCGEX_LOG_INVALID_INPUT(ExecutionContext, FTEXT("Start Asleep reads an attribute that no input has, so every point starts awake."));
		}

		PCGEX_ASYNC_GROUP_CHKD_VOID(TaskManager, SimulateTasks)

		if (Settings->WorldScope == EPCGExBox3DWorldScope::Shared)
		{
			SimulateTasks->AddSimpleCallback(
				[PCGEX_ASYNC_THIS_CAPTURE, ValidProcessors]()
				{
					PCGEX_ASYNC_THIS
					This->Simulate(ValidProcessors);
				});
		}
		else
		{
			for (const int32 ProcessorIndex : ValidProcessors)
			{
				SimulateTasks->AddSimpleCallback(
					[PCGEX_ASYNC_THIS_CAPTURE, ProcessorIndex]()
					{
						PCGEX_ASYNC_THIS
						This->Simulate(MakeArrayView(&ProcessorIndex, 1));
					});
			}
		}

		SimulateTasks->StartSimpleCallbacks();
	}

	void FBatch::Simulate(const TConstArrayView<int32> ProcessorIndices)
	{
		FPCGExBox3DSimulateContext* Context = GetContext<FPCGExBox3DSimulateContext>();

		TArray<TArrayView<PCGExBox3D::FBody>> Groups;
		Groups.Reserve(ProcessorIndices.Num());
		for (const int32 ProcessorIndex : ProcessorIndices)
		{
			const TSharedRef<FProcessor> Processor = GetProcessorRef<FProcessor>(ProcessorIndex);
			Processor->ResolveMeshes();
			Groups.Add(Processor->Bodies);
		}

		int32 NumLocalBodies = 0;
		for (const TArrayView<PCGExBox3D::FBody>& Group : Groups)
		{
			NumLocalBodies += Group.Num();
		}

		PCGExBox3D::FSimulationSettings SimulationSettings = Context->SimulationSettings;
		SimulationSettings.NumWorkers = PCGExBox3D::GetBestNumWorkers(NumLocalBodies, NumBodies);

		const double StartTime = FPlatformTime::Seconds();
		const PCGExBox3D::ESimulationResult Result = PCGExBox3D::Simulate(
			SimulationSettings, Groups, Context->Colliders,
			[Context]() { return Context->IsWorkCancelled(); });

		if (Result == PCGExBox3D::ESimulationResult::TooManyWorlds)
		{
			PCGE_LOG_C(Error, GraphAndLog, ExecutionContext, FTEXT("Too many Box3D simulations are running at the same time. Some points were not simulated."));
		}

		if (Result != PCGExBox3D::ESimulationResult::Success)
		{
			return;
		}

		UE_LOG(
			LogPCGEx, Verbose, TEXT("Box3D : Simulate : %d points on %d threads in %.1f ms."),
			NumLocalBodies, SimulationSettings.NumWorkers, (FPlatformTime::Seconds() - StartTime) * 1000);

		int32 NumEscaped = 0;
		for (const TArrayView<PCGExBox3D::FBody>& Group : Groups)
		{
			for (const PCGExBox3D::FBody& Body : Group)
			{
				NumEscaped += Body.IsSimulated() && Context->ColliderSources.IsOverUnreadSurface(Body.Location);
			}
		}

		if (NumEscaped)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) went further than the surfaces on the Colliders pin were read, and passed through them. Increase Surface Margin."), FText::AsNumber(NumEscaped)));
		}
	}
}

#pragma endregion

#undef PCGEX_FOREACH_FIELD_BOX3D_SIMULATE
#undef LOCTEXT_NAMESPACE
#undef PCGEX_NAMESPACE
