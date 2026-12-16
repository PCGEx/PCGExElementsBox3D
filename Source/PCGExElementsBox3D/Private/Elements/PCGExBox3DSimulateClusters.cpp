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

TArray<FPCGPinProperties> UPCGExBox3DSimulateClustersSettings::InputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::InputPinProperties();
	PCGEX_PIN_FILTERS(PCGExBox3DSimulateClusters::Labels::SourcePinnedFiltersLabel, "Vtx that pass these filters never move: the others hang from them, and collide with them. Without filters, nothing is pinned.", Normal)
	PCGExBox3D::AddInputPins(PinProperties, Body, Colliders);
	return PinProperties;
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
	return PCGExBox3D::FRunner::NeedsGameThread(Context, Settings->Body, Settings->Colliders);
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

	Context->Runner = MakeShared<PCGExBox3D::FRunner>(Context);
	return Context->Runner->Boot(Context->MainPoints.ToSharedRef(), Settings->Body, Settings->Colliders, Settings->Simulation, Settings->Outputs);
}

void FPCGExBox3DSimulateClustersElement::PostLoadAssetsDependencies(FPCGExContext* InContext) const
{
	FPCGExClustersProcessorElement::PostLoadAssetsDependencies(InContext);

	PCGEX_CONTEXT(Box3DSimulateClusters)
	Context->Runner->CaptureMeshes();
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
	return Context->TryComplete();
}

#pragma endregion

#pragma region PCGExBox3DSimulateClusters

namespace PCGExBox3DSimulateClusters
{
	PCGExBox3D::ELinkType GetLinkType(const EPCGExBox3DEdgeType InType)
	{
		switch (InType)
		{
		case EPCGExBox3DEdgeType::Rod:
			return PCGExBox3D::ELinkType::Rod;
		case EPCGExBox3DEdgeType::Spring:
			return PCGExBox3D::ELinkType::Spring;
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

		const TSharedPtr<PCGExDetails::TSettingValue<double>> LengthScale = Settings->LengthScale.GetValueSetting();
		if (!LengthScale->Init(EdgeDataFacade))
		{
			return false;
		}

		TSharedPtr<PCGExDetails::TSettingValue<double>> Stiffness;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Damping;
		if (Settings->EdgeType == EPCGExBox3DEdgeType::Spring)
		{
			Stiffness = Settings->Stiffness.GetValueSetting();
			Damping = Settings->Damping.GetValueSetting();
			if (!Stiffness->Init(EdgeDataFacade) || !Damping->Init(EdgeDataFacade))
			{
				return false;
			}
		}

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
			Link.Length = FVector::Dist(Link.A->Location, Link.B->Location) * LengthScale->Read(Edge.PointIndex);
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
		Cluster->WillModifyVtxPositions(true);
		ForwardCluster();
	}

	void FBatch::Process()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DSimulateClusters::FBatch::Process);

		PCGEX_TYPED_CONTEXT_AND_SETTINGS(Box3DSimulateClusters)

		PointBodies = MakeShared<PCGExBox3D::FPointBodies>(VtxDataFacade);
		if (!PointBodies->Init(Settings->Body, Settings->Outputs))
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
				PointBodies->Links.Append(MoveTemp(Processor->Links));
			}
		}
		return PointBodies;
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
		}

		TBatch<FProcessor>::Write();
		VtxDataFacade->WriteFastest(TaskManager);
	}
}

#pragma endregion

#undef LOCTEXT_NAMESPACE
#undef PCGEX_NAMESPACE
