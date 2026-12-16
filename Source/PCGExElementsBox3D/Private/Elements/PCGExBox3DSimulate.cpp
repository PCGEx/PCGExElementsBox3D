// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Elements/PCGExBox3DSimulate.h"

#include "PCGExLog.h"
#include "PCGModule.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"

#define LOCTEXT_NAMESPACE "PCGExBox3DSimulateElement"
#define PCGEX_NAMESPACE Box3DSimulate

#pragma region UPCGExBox3DSimulateSettings

#if WITH_EDITOR
EPCGChangeType UPCGExBox3DSimulateSettings::GetChangeTypeForProperty(const FName& InPropertyName) const
{
	const EPCGChangeType ChangeType = Super::GetChangeTypeForProperty(InPropertyName);
	const bool bChangesPins = PCGExBox3D::ChangesPins(InPropertyName) || InPropertyName == GET_MEMBER_NAME_CHECKED(UPCGExBox3DSimulateSettings, bWriteTrajectories);
	return bChangesPins ? ChangeType | EPCGChangeType::Structural : ChangeType;
}
#endif

TArray<FPCGPinProperties> UPCGExBox3DSimulateSettings::InputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::InputPinProperties();
	PCGExBox3D::AddInputPins(PinProperties, Collision);
	return PinProperties;
}

TArray<FPCGPinProperties> UPCGExBox3DSimulateSettings::OutputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::OutputPinProperties();
	PCGExBox3D::AddTrajectoriesPin(PinProperties, bWriteTrajectories);
	return PinProperties;
}

bool UPCGExBox3DSimulateSettings::WantsDataStealing() const
{
	// Pruning rebuilds the points, and trajectories inherit from the input.
	return Super::WantsDataStealing() && !WantsPruning() && !bWriteTrajectories;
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
	Runner->AddAssetDependencies();
}

bool FPCGExBox3DSimulateElement::CanExecuteOnlyOnMainThread(FPCGContext* Context) const
{
	if (!Context || Context->CurrentPhase != EPCGExecutionPhase::PrepareData)
	{
		return false;
	}

	const UPCGExBox3DSimulateSettings* Settings = Context->GetInputSettings<UPCGExBox3DSimulateSettings>();
	return PCGExBox3D::FRunner::NeedsGameThread(Context, Settings->Collision, Settings->GetMainInputPin());
}

bool FPCGExBox3DSimulateElement::Boot(FPCGExContext* InContext) const
{
	if (!FPCGExPointsProcessorElement::Boot(InContext))
	{
		return false;
	}

	PCGEX_CONTEXT_AND_SETTINGS(Box3DSimulate)

	Context->Runner = MakeShared<PCGExBox3D::FRunner>(Context);
	if (!Context->Runner->Boot(
		Context->MainPoints.ToSharedRef(), Settings->Collision, Settings->Colliders, Settings->Simulation, Settings->Outputs,
		/*bTrackContacts=*/Settings->bPruneUntouched))
	{
		return false;
	}

	Context->Runner->UseTensors(Settings->Tensors);
	return !Settings->bWriteTrajectories || Context->Runner->RecordTrajectories(Settings->Trajectories);
}

void FPCGExBox3DSimulateElement::PostLoadAssetsDependencies(FPCGExContext* InContext) const
{
	FPCGExPointsProcessorElement::PostLoadAssetsDependencies(InContext);

	PCGEX_CONTEXT(Box3DSimulate)
	Context->Runner->FinishCollision();
}

void FPCGExBox3DSimulateElement::RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	PCGEX_CONTEXT(Box3DSimulate)
	if (Context->Runner)
	{
		Context->DynamicDependencies.Append(Context->Runner->PrepareSurfaces());
	}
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
	Context->Runner->StageTrajectories();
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

		PointBodies = MakeShared<PCGExBox3D::FPointBodies>(PointDataFacade);
		if (!PointBodies->Init(Settings->Body, Settings->Outputs) || !Context->Runner->InitTensors(*PointBodies))
		{
			return false;
		}

		StartParallelLoopForPoints();
		return true;
	}

	void FProcessor::ProcessPoints(const PCGExMT::FScope& Scope)
	{
		PointDataFacade->Fetch(Scope);
		PointBodies->Read(Scope);
	}

	void FProcessor::OnPointsProcessingComplete()
	{
		PointBodies->ReportInvalid(Context);
	}

	void FProcessor::Write()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulate::Write);

		const TArray<double> Distances = PointBodies->ApplyResults();

		TArray<int8> Keep;
		if (Settings->WantsPruning())
		{
			Keep.SetNumUninitialized(Distances.Num());
		}
		for (int32 i = 0; i < Keep.Num(); i++)
		{
			const PCGExBox3D::FBody& Body = PointBodies->Bodies[i];
			Keep[i] = !(Settings->bPruneUnsettled && !Body.bSettled)
				&& !(Settings->bPruneUntouched && !Body.bTouchedCollider && !Body.bTouchedBody)
				&& !(Settings->bPruneByDistance && Distances[i] > Settings->MaxDistance);
		}

		Context->Runner->WriteTrajectories(*PointBodies, Keep);

		if (!Settings->WantsPruning())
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
		const UPCGExBox3DSimulateSettings* Settings = ExecutionContext->GetInputSettings<UPCGExBox3DSimulateSettings>();
		check(Settings)

		TArray<TSharedRef<PCGExBox3D::FPointBodies>> Inputs;
		Inputs.Reserve(Processors.Num());
		for (int32 i = 0; i < Processors.Num(); i++)
		{
			if (Processors[i]->bIsProcessorValid)
			{
				Inputs.Add(GetProcessorRef<FProcessor>(i)->PointBodies.ToSharedRef());
			}
		}

		GetContext<FPCGExBox3DSimulateContext>()->Runner->Start(TaskManager, MoveTemp(Inputs), Settings->WorldScope);
	}
}

#pragma endregion

#undef LOCTEXT_NAMESPACE
#undef PCGEX_NAMESPACE
