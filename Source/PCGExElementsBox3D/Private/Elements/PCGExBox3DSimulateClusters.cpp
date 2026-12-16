// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Elements/PCGExBox3DSimulateClusters.h"

#include "PCGExLog.h"
#include "PCGModule.h"
#include "PCGPin.h"
#include "Clusters/PCGExCluster.h"
#include "Clusters/PCGExEdge.h"
#include "Core/PCGExFilterTypeSets.h"
#include "Core/PCGExMT.h"
#include "Core/PCGExPointFilter.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Details/PCGExSettingsDetails.h"

#define LOCTEXT_NAMESPACE "PCGExBox3DSimulateClustersElement"
#define PCGEX_NAMESPACE Box3DSimulateClusters

#pragma region UPCGExBox3DSimulateClustersSettings

UPCGExBox3DSimulateClustersSettings::UPCGExBox3DSimulateClustersSettings(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	// Nothing slows down what hangs: without air drag, it would swing until the time runs out.
	Simulation.LinearDamping = 0.5;
	Simulation.AngularDamping = 0.5;

	// Links stretch four times less each time this doubles.
	Simulation.SubSteps = 8;
}

#if WITH_EDITOR
EPCGChangeType UPCGExBox3DSimulateClustersSettings::GetChangeTypeForProperty(const FName& InPropertyName) const
{
	const EPCGChangeType ChangeType = Super::GetChangeTypeForProperty(InPropertyName);
	const bool bChangesPins = PCGExBox3D::ChangesPins(InPropertyName) || InPropertyName == GET_MEMBER_NAME_CHECKED(UPCGExBox3DSimulateClustersSettings, bWriteTrajectories);
	return bChangesPins ? ChangeType | EPCGChangeType::Structural : ChangeType;
}
#endif

TArray<FPCGPinProperties> UPCGExBox3DSimulateClustersSettings::InputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::InputPinProperties();
	PCGEX_PIN_FILTERS(PCGExBox3DSimulateClusters::Labels::SourcePinnedFiltersLabel, "Vtx that pass these filters never move: the others hang from them, and collide with them. Without filters, nothing is pinned.", Normal)
	PCGExBox3D::AddInputPins(PinProperties, Collision);
	return PinProperties;
}

TArray<FPCGPinProperties> UPCGExBox3DSimulateClustersSettings::OutputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::OutputPinProperties();
	PCGExBox3D::AddTrajectoriesPin(PinProperties, bWriteTrajectories);
	return PinProperties;
}

bool UPCGExBox3DSimulateClustersSettings::WantsDataStealing() const
{
	// Trajectories inherit from the input.
	return Super::WantsDataStealing() && !bWriteTrajectories;
}

PCGExData::EIOInit UPCGExBox3DSimulateClustersSettings::GetMainOutputInitMode() const
{
	return WantsDataStealing() ? PCGExData::EIOInit::Forward : PCGExData::EIOInit::Duplicate;
}

PCGExData::EIOInit UPCGExBox3DSimulateClustersSettings::GetEdgeOutputInitMode() const
{
	return WantsDataStealing() ? PCGExData::EIOInit::Forward : PCGExData::EIOInit::Duplicate;
}

PCGEX_INITIALIZE_ELEMENT(Box3DSimulateClusters)

PCGEX_ELEMENT_BATCH_EDGE_IMPL_ADV(Box3DSimulateClusters)

#pragma endregion

#pragma region FPCGExBox3DSimulateClustersElement

void FPCGExBox3DSimulateClustersContext::RegisterAssetDependencies()
{
	FPCGExClustersProcessorContext::RegisterAssetDependencies();
	Runner->AddAssetDependencies();
}

void FPCGExBox3DSimulateClustersContext::StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager)
{
	if (bStarted.exchange(true))
	{
		return;
	}

	PCGEX_SETTINGS_LOCAL(Box3DSimulateClusters)

	TArray<TSharedRef<PCGExBox3D::FPointBodies>> Inputs;
	Inputs.Reserve(Batches.Num());
	for (const TSharedPtr<PCGExClusterMT::IBatch>& Batch : Batches)
	{
		if (const TSharedPtr<PCGExBox3D::FPointBodies> Bodies = StaticCastSharedPtr<PCGExBox3DSimulateClusters::FBatch>(Batch)->GatherBodies())
		{
			Inputs.Add(Bodies.ToSharedRef());
		}
	}

	Runner->Start(InTaskManager, MoveTemp(Inputs), Settings->WorldScope);
}

bool FPCGExBox3DSimulateClustersElement::CanExecuteOnlyOnMainThread(FPCGContext* Context) const
{
	if (!Context || Context->CurrentPhase != EPCGExecutionPhase::PrepareData)
	{
		return false;
	}

	const UPCGExBox3DSimulateClustersSettings* Settings = Context->GetInputSettings<UPCGExBox3DSimulateClustersSettings>();
	return PCGExBox3D::FRunner::NeedsGameThread(Context, Settings->Collision, Settings->GetMainInputPin());
}

bool FPCGExBox3DSimulateClustersElement::Boot(FPCGExContext* InContext) const
{
	if (!FPCGExClustersProcessorElement::Boot(InContext))
	{
		return false;
	}

	PCGEX_CONTEXT_AND_SETTINGS(Box3DSimulateClusters)

	PCGExFactories::GetInputFactories(
		Context, PCGExBox3DSimulateClusters::Labels::SourcePinnedFiltersLabel, Context->PinnedFilterFactories,
		PCGExFactories::ClusterNodeFilters(), false);

	PCGEX_VALIDATE_NAME_CONDITIONAL(Settings->bWriteBroken, Settings->BrokenAttributeName)
	PCGEX_VALIDATE_NAME_CONDITIONAL(Settings->bWritePeakLoad, Settings->PeakLoadAttributeName)

	Context->Runner = MakeShared<PCGExBox3D::FRunner>(Context);
	if (Settings->bWritePeakLoad)
	{
		Context->Runner->TrackLinks();
	}
	if (!Context->Runner->Boot(Context->MainPoints.ToSharedRef(), Settings->Collision, Settings->Colliders, Settings->Simulation, Settings->Outputs))
	{
		return false;
	}

	Context->Runner->UseTensors(Settings->Tensors);
	return !Settings->bWriteTrajectories || Context->Runner->RecordTrajectories(Settings->Trajectories);
}

void FPCGExBox3DSimulateClustersElement::PostLoadAssetsDependencies(FPCGExContext* InContext) const
{
	FPCGExClustersProcessorElement::PostLoadAssetsDependencies(InContext);

	PCGEX_CONTEXT(Box3DSimulateClusters)
	Context->Runner->FinishCollision();
}

void FPCGExBox3DSimulateClustersElement::RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	PCGEX_CONTEXT(Box3DSimulateClusters)
	if (Context->Runner)
	{
		Context->DynamicDependencies.Append(Context->Runner->PrepareSurfaces());
	}
}

bool FPCGExBox3DSimulateClustersElement::AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	TRACE_CPUPROFILER_EVENT_SCOPE(FPCGExBox3DSimulateClustersElement::Execute);

	PCGEX_CONTEXT_AND_SETTINGS(Box3DSimulateClusters)
	PCGEX_EXECUTION_CHECK
	PCGEX_ON_INITIAL_EXECUTION
	{
		if (!Context->StartProcessingClusters(
			[](const TSharedPtr<PCGExData::FPointIOTaggedEntries>& Entries)
			{
				return true;
			},
			[&](const TSharedPtr<PCGExClusterMT::IBatch>& NewBatch)
			{
				NewBatch->bRequiresWriteStep = true;
				NewBatch->AllocateVtxProperties = EPCGPointNativeProperties::Transform;
				NewBatch->VtxFilterFactories = &Context->PinnedFilterFactories;
				NewBatch->DefaultVtxFilterValue = false;
			}))
		{
			return Context->CancelExecution(TEXT("Could not build any clusters."));
		}
	}

	PCGEX_CLUSTER_BATCH_PROCESSING(PCGExCommon::States::State_Done)

	Context->OutputPointsAndEdges();
	Context->Runner->StageTrajectories();
	return Context->TryComplete();
}

#pragma endregion

#pragma region PCGExBox3DSimulateClusters

namespace PCGExBox3DSimulateClusters
{
	// Newtons that a kilogram weighs.
	constexpr double StandardGravity = 9.80665;

	PCGExBox3D::ELinkType GetLinkType(const EPCGExBox3DEdgeType InType)
	{
		switch (InType)
		{
		case EPCGExBox3DEdgeType::Rod:
			return PCGExBox3D::ELinkType::Rod;
		case EPCGExBox3DEdgeType::Spring:
			return PCGExBox3D::ELinkType::Spring;
		case EPCGExBox3DEdgeType::Ball:
			return PCGExBox3D::ELinkType::Ball;
		default:
			ensureMsgf(false, TEXT("Unknown edge type, using ropes."));
			[[fallthrough]];
		case EPCGExBox3DEdgeType::Rope:
			return PCGExBox3D::ELinkType::Rope;
		}
	}

	TSharedPtr<PCGExClusters::FCluster> FProcessor::HandleCachedCluster(const TSharedRef<PCGExClusters::FCluster>& InClusterRef)
	{
		// Own nodes, since the points move.
		return MakeShared<PCGExClusters::FCluster>(InClusterRef, VtxDataFacade->Source, EdgeDataFacade->Source, NodeIndexLookup, true, false, false);
	}

	bool FProcessor::Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulateClusters::Process);

		if (!IProcessor::Process(InTaskManager))
		{
			return false;
		}

		const bool bBall = Settings->EdgeType == EPCGExBox3DEdgeType::Ball;
		const bool bSpring = Settings->EdgeType == EPCGExBox3DEdgeType::Spring;

		// Settings that are hidden are not read: a leftover attribute name must not fail the node.
#define PCGEX_BOX3D_INIT_EDGE_VALUE(_NAME, _CONDITION) \
		TSharedPtr<PCGExDetails::TSettingValue<double>> _NAME; \
		if (_CONDITION) { _NAME = Settings->_NAME.GetValueSetting(); if (!_NAME->Init(EdgeDataFacade)) { return false; } }
		PCGEX_BOX3D_INIT_EDGE_VALUE(LengthScale, !bBall)
		PCGEX_BOX3D_INIT_EDGE_VALUE(Stiffness, bSpring)
		PCGEX_BOX3D_INIT_EDGE_VALUE(Damping, bSpring)
		PCGEX_BOX3D_INIT_EDGE_VALUE(MaxLoad, Settings->bEdgesCanBreak)
#undef PCGEX_BOX3D_INIT_EDGE_VALUE

		TArray<PCGExBox3D::FBody>& Bodies = PointBodies->Bodies;

		FilterVtxScope(PCGExMT::FScope(0, NumNodes));
		for (const PCGExClusters::FNode& Node : *Cluster->Nodes)
		{
			Bodies[Node.PointIndex].bFixed = IsNodePassingFilters(Node);
		}

		const PCGExBox3D::ELinkType LinkType = GetLinkType(Settings->EdgeType);

		Links.Reserve(NumEdges);
		for (const PCGExGraphs::FEdge& Edge : *Cluster->Edges)
		{
			PCGExBox3D::FLink& Link = Links.AddDefaulted_GetRef();
			Link.A = &Bodies[Edge.Start];
			Link.B = &Bodies[Edge.End];
			Link.Type = LinkType;
			if (bBall || Settings->EdgeAttachment == EPCGExBox3DEdgeAttachment::Bounds)
			{
				Link.AttachToBounds();
			}

			Link.Length = Link.GetAnchorDistance() * (LengthScale ? LengthScale->Read(Edge.PointIndex) : 1);
			Link.MaxBend = Settings->MaxBend;
			Link.MaxTwist = Settings->MaxTwist;
			if (MaxLoad)
			{
				Link.MaxForce = MaxLoad->Read(Edge.PointIndex) * StandardGravity;
			}
			Link.bCollide = Settings->bConnectedPointsCollide;
			if (Stiffness)
			{
				Link.Stiffness = Stiffness->Read(Edge.PointIndex);
				Link.Damping = Damping->Read(Edge.PointIndex);
			}
		}

		return true;
	}

	void FProcessor::Write()
	{
		if (Settings->bWriteBroken || Settings->bWritePeakLoad)
		{
			TSharedPtr<PCGExData::TBuffer<bool>> BrokenWriter;
			TSharedPtr<PCGExData::TBuffer<double>> PeakLoadWriter;
			if (Settings->bWriteBroken)
			{
				BrokenWriter = EdgeDataFacade->GetWritable<bool>(Settings->BrokenAttributeName, false, true, PCGExData::EBufferInit::New);
			}
			if (Settings->bWritePeakLoad)
			{
				PeakLoadWriter = EdgeDataFacade->GetWritable<double>(Settings->PeakLoadAttributeName, 0, true, PCGExData::EBufferInit::New);
			}

			const TArray<PCGExGraphs::FEdge>& Edges = *Cluster->Edges;
			for (int32 i = 0; i < Links.Num(); i++)
			{
				if (BrokenWriter)
				{
					BrokenWriter->SetValue(Edges[i].PointIndex, Links[i].bBroken);
				}
				if (PeakLoadWriter)
				{
					PeakLoadWriter->SetValue(Edges[i].PointIndex, Links[i].PeakForce / StandardGravity);
				}
			}

			EdgeDataFacade->WriteFastest(TaskManager);
		}

		Cluster->WillModifyVtxPositions(true);
		ForwardCluster();
	}

	void FBatch::Process()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulateClusters::FBatch::Process);

		PCGEX_TYPED_CONTEXT_AND_SETTINGS(Box3DSimulateClusters)

		PointBodies = MakeShared<PCGExBox3D::FPointBodies>(VtxDataFacade);
		if (!PointBodies->Init(Settings->Body, Settings->Outputs) || !Context->Runner->InitTensors(*PointBodies))
		{
			PointBodies.Reset();
			bIsBatchValid = false;
			return;
		}

		PCGExMT::ParallelOrSequentialScoped(VtxDataFacade->GetNum(), [this](const PCGExMT::FScope& Scope) { PointBodies->Read(Scope); });
		PointBodies->ReportInvalid(Context);

		TBatch<FProcessor>::Process();
	}

	bool FBatch::PrepareSingle(const TSharedPtr<PCGExClusterMT::IProcessor>& InProcessor)
	{
		if (!TBatch<FProcessor>::PrepareSingle(InProcessor))
		{
			return false;
		}

		PCGEX_TYPED_PROCESSOR
		TypedProcessor->PointBodies = PointBodies;
		return true;
	}

	TSharedPtr<PCGExBox3D::FPointBodies> FBatch::GatherBodies()
	{
		if (!bIsBatchValid || !PointBodies)
		{
			return nullptr;
		}

		// Without its edges, a cluster that failed would fall apart: leave its points out.
		for (PCGExBox3D::FBody& Body : PointBodies->Bodies)
		{
			Body.bEnabled = false;
		}

		// In order, whichever cluster was processed first: the order of the links can change the result.
		for (int32 i = 0; i < Processors.Num(); i++)
		{
			if (Processors[i]->bIsProcessorValid)
			{
				const TSharedRef<FProcessor> Processor = GetProcessorRef<FProcessor>(i);
				for (const PCGExClusters::FNode& Node : *Processor->Cluster->Nodes)
				{
					PointBodies->Bodies[Node.PointIndex].bEnabled = true;
				}
				PointBodies->Links.Append(Processor->Links);
			}
		}
		return PointBodies;
	}

	void FBatch::ReturnLinks()
	{
		int32 Start = 0;
		for (int32 i = 0; i < Processors.Num(); i++)
		{
			if (Processors[i]->bIsProcessorValid)
			{
				for (PCGExBox3D::FLink& Link : GetProcessorRef<FProcessor>(i)->Links)
				{
					Link = PointBodies->Links[Start++];
				}
			}
		}
	}

	void FBatch::CompleteWork()
	{
		GetContext<FPCGExBox3DSimulateClustersContext>()->StartSimulations(TaskManager);
	}

	void FBatch::Write()
	{
		if (PointBodies)
		{
			(void)PointBodies->ApplyResults();
			ReturnLinks();
			GetContext<FPCGExBox3DSimulateClustersContext>()->Runner->WriteTrajectories(*PointBodies);
		}

		TBatch<FProcessor>::Write();
		VtxDataFacade->WriteFastest(TaskManager);
	}
}

#pragma endregion

#undef LOCTEXT_NAMESPACE
#undef PCGEX_NAMESPACE
