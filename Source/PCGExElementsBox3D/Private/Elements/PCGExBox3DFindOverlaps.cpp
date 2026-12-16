// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Elements/PCGExBox3DFindOverlaps.h"

#include "PCGExLog.h"
#include "PCGModule.h"
#include "Core/PCGExMT.h"
#include "Data/PCGBasePointData.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Helpers/PCGExMetaHelpers.h"
#include "Sorting/PCGExPointSorter.h"
#include "Sorting/PCGExSortingDetails.h"

#define LOCTEXT_NAMESPACE "PCGExBox3DFindOverlapsElement"
#define PCGEX_NAMESPACE Box3DFindOverlaps

#pragma region UPCGExBox3DFindOverlapsSettings

#if WITH_EDITOR
EPCGChangeType UPCGExBox3DFindOverlapsSettings::GetChangeTypeForProperty(const FName& InPropertyName) const
{
	const EPCGChangeType ChangeType = Super::GetChangeTypeForProperty(InPropertyName);
	const bool bChangesPins = PCGExBox3D::ChangesPins(InPropertyName)
		|| InPropertyName == GET_MEMBER_NAME_CHECKED(UPCGExBox3DFindOverlapsSettings, OtherPoints)
		|| InPropertyName == GET_MEMBER_NAME_CHECKED(UPCGExBox3DFindOverlapsSettings, bPruneAgainstPoints);
	return bChangesPins ? ChangeType | EPCGChangeType::Structural : ChangeType;
}
#endif

TArray<FPCGPinProperties> UPCGExBox3DFindOverlapsSettings::InputPinProperties() const
{
	TArray<FPCGPinProperties> PinProperties = Super::InputPinProperties();
	PCGExBox3D::AddCollisionPins(PinProperties, Collision);
	PCGExSorting::DeclareSortingRulesInputs(PinProperties, PrunesAgainstPoints() ? EPCGPinStatus::Normal : EPCGPinStatus::Advanced);
	return PinProperties;
}

bool UPCGExBox3DFindOverlapsSettings::WantsDataStealing() const
{
	// Pruning rebuilds the points.
	return Super::WantsDataStealing() && !WantsPruning();
}

PCGExData::EIOInit UPCGExBox3DFindOverlapsSettings::GetMainDataInitializationPolicy() const
{
	return WantsDataStealing() ? PCGExData::EIOInit::Forward : PCGExData::EIOInit::Duplicate;
}

PCGEX_INITIALIZE_ELEMENT(Box3DFindOverlaps)

PCGEX_ELEMENT_BATCH_POINT_IMPL_ADV(Box3DFindOverlaps)

#pragma endregion

#pragma region FPCGExBox3DFindOverlapsElement

bool FPCGExBox3DFindOverlapsElement::Prepare(FPCGExBox3DFindOverlapsContext* InContext, const UPCGExBox3DFindOverlapsSettings& InSettings) const
{
#define PCGEX_BOX3D_VALIDATE_NAME(_NAME, _TYPE, _DEFAULT) if (InSettings.bWrite##_NAME) { PCGEX_VALIDATE_NAME_C(InContext, InSettings._NAME##AttributeName) }
	PCGEX_FOREACH_FIELD_BOX3D_OVERLAP(PCGEX_BOX3D_VALIDATE_NAME)
#undef PCGEX_BOX3D_VALIDATE_NAME

	if (!InSettings.Colliders.Validate(InContext))
	{
		return false;
	}
	if (!FMath::IsFinite(InSettings.MinDepth))
	{
		PCGE_LOG_C(Error, GraphAndLog, InContext, FTEXT("The minimum depth must be a finite number."));
		return false;
	}

	if (InSettings.PrunesAgainstPoints())
	{
		InContext->SortingRules = PCGExSorting::GetSortingRules(InContext, PCGExSorting::Labels::SourceSortingRules);
	}
	return true;
}

bool FPCGExBox3DFindOverlapsElement::AdvanceWork(FPCGExContext* InContext, const UPCGExSettings* InSettings) const
{
	TRACE_CPUPROFILER_EVENT_SCOPE(FPCGExBox3DFindOverlapsElement::Execute);

	PCGEX_CONTEXT_AND_SETTINGS(Box3DFindOverlaps)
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
			return Context->CancelExecution(TEXT("Could not find any points to test."));
		}
	}

	PCGEX_POINTS_BATCH_PROCESSING(PCGExCommon::States::State_Done)

	Context->MainPoints->StageOutputs();
	return Context->TryComplete();
}

#pragma endregion

#pragma region PCGExBox3DFindOverlaps

namespace PCGExBox3DFindOverlaps
{
	bool FProcessor::Process(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DFindOverlaps::Process);

		if (!IProcessor::Process(InTaskManager))
		{
			return false;
		}

		PCGEX_INIT_IO(PointDataFacade->Source, Settings->GetMainDataInitializationPolicy())

#define PCGEX_BOX3D_INIT_WRITER(_NAME, _TYPE, _DEFAULT) \
		if (Settings->bWrite##_NAME) { _NAME##Writer = PointDataFacade->GetWritable<_TYPE>(Settings->_NAME##AttributeName, _DEFAULT, true, PCGExData::EBufferInit::New); }
		PCGEX_FOREACH_FIELD_BOX3D_OVERLAP(PCGEX_BOX3D_INIT_WRITER)
#undef PCGEX_BOX3D_INIT_WRITER

		Points.SetNum(PointDataFacade->GetNum());
		StartParallelLoopForPoints();
		return true;
	}

	void FProcessor::ProcessPoints(const PCGExMT::FScope& Scope)
	{
		const UPCGBasePointData* InPointData = PointDataFacade->GetIn();
		const TConstPCGValueRange<FTransform> Transforms = InPointData->GetConstTransformValueRange();
		const TConstPCGValueRange<FVector> BoundsMin = InPointData->GetConstBoundsMinValueRange();
		const TConstPCGValueRange<FVector> BoundsMax = InPointData->GetConstBoundsMaxValueRange();

		int32 LocalNumInvalid = 0;

		PCGEX_SCOPE_LOOP(Index)
		{
			PCGExBox3D::FOverlapPoint& Point = Points[Index];
			Point.Set(Transforms[Index], BoundsMin[Index], BoundsMax[Index]);
			Point.Scale = Transforms[Index].GetScale3D();
			LocalNumInvalid += !Point.IsValid();
		}

		NumInvalid += LocalNumInvalid;
	}

	void FProcessor::OnPointsProcessingComplete()
	{
		if (NumInvalid > 0)
		{
			PCGEX_LOG_INVALID_INPUT(
				Context,
				FText::Format(FTEXT("{0} point(s) have a transform or bounds that are not finite numbers. They are left out, and overlap nothing."), FText::AsNumber(NumInvalid.load())));
		}
	}

	void FProcessor::Write()
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DFindOverlaps::Write);

		TArray<FName> SourceNames;
		if (CollisionSourceWriter)
		{
			SourceNames = Context->CollisionInputs->GetSourceNames(PointDataFacade->Source->IOIndex);
		}

#define PCGEX_BOX3D_WRITE(_NAME, _VALUE) if (_NAME##Writer) { _NAME##Writer->SetValue(i, _VALUE); }

		PCGEX_PARALLEL_FOR(
			Points.Num(),

			const PCGExBox3D::FOverlapPoint& Point = Points[i];
			PCGEX_BOX3D_WRITE(OverlapsPoint, Point.NumPoints > 0)
			PCGEX_BOX3D_WRITE(OverlapsCollider, Point.bOverlapsCollider)
			PCGEX_BOX3D_WRITE(NumOverlaps, Point.NumPoints)
			PCGEX_BOX3D_WRITE(OverlapDepth, Point.Depth)
			PCGEX_BOX3D_WRITE(CollisionSource, SourceNames[i])
		)

#undef PCGEX_BOX3D_WRITE

		if (Keep.IsEmpty())
		{
			PointDataFacade->WriteFastest(TaskManager);
			return;
		}

		PointDataFacade->WriteBuffers(
			TaskManager,
			[PCGEX_ASYNC_THIS_CAPTURE]()
			{
				PCGEX_ASYNC_THIS
				(void)This->PointDataFacade->Source->Gather(This->Keep);
			});
	}

	void FBatch::CompleteWork()
	{
		for (int32 i = 0; i < Processors.Num(); i++)
		{
			if (Processors[i]->bIsProcessorValid)
			{
				// Sorting rules find the values of an input with this.
				Processors[i]->PointDataFacade->Idx = i;
				Inputs.Add(GetProcessorRef<FProcessor>(i));
			}
		}

		// Always on a task: this can be called from the game thread.
		PCGEX_ASYNC_GROUP_CHKD_VOID(TaskManager, BakeTask)

		BakeTask->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE]()
		{
			PCGEX_ASYNC_THIS
			This->StartSearches();
		};

		BakeTask->AddSimpleCallback(
			[PCGEX_ASYNC_THIS_CAPTURE]()
			{
				PCGEX_ASYNC_THIS
				This->GetContext<FPCGExBox3DFindOverlapsContext>()->CollisionInputs->Bake();
			});

		BakeTask->StartSimpleCallbacks();
	}

	void FBatch::StartSearches()
	{
		if (Inputs.IsEmpty())
		{
			return;
		}

		PCGEX_ASYNC_GROUP_CHKD_VOID(TaskManager, SearchTasks)

		SearchTasks->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE]()
		{
			PCGEX_ASYNC_THIS
			This->Report();
		};

		if (ExecutionContext->GetInputSettings<UPCGExBox3DFindOverlapsSettings>()->OtherPoints == EPCGExBox3DOverlapScope::Shared)
		{
			SearchTasks->AddSimpleCallback(
				[PCGEX_ASYNC_THIS_CAPTURE]()
				{
					PCGEX_ASYNC_THIS
					This->Search(This->Inputs);
				});
		}
		else
		{
			for (int32 i = 0; i < Inputs.Num(); i++)
			{
				SearchTasks->AddSimpleCallback(
					[PCGEX_ASYNC_THIS_CAPTURE, i]()
					{
						PCGEX_ASYNC_THIS
						This->Search(MakeArrayView(&This->Inputs[i], 1));
					});
			}
		}

		SearchTasks->StartSimpleCallbacks();
	}

	void FBatch::Search(const TConstArrayView<TSharedRef<FProcessor>> InInputs)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3DFindOverlaps::Search);

		const PCGExBox3D::FCollisionInputs& CollisionInputs = *GetContext<FPCGExBox3DFindOverlapsContext>()->CollisionInputs;
		const UPCGExBox3DFindOverlapsSettings* Settings = ExecutionContext->GetInputSettings<UPCGExBox3DFindOverlapsSettings>();

		PCGExBox3D::FOverlapQuery Query;
		Query.MinDepth = Settings->MinDepth;
		Query.bCountEnclosed = Settings->bCountEnclosed;
		Query.bTestPoints = Settings->TestsPoints();
		Query.bFindDepth = Settings->bWriteOverlapDepth;
		Query.bFindPairs = Settings->PrunesAgainstPoints();
		Query.Colliders = CollisionInputs.GetColliders();
		Query.IsCancelled = [this]() { return ExecutionContext->IsWorkCancelled(); };

		int32 NumPoints = 0;
		for (const TSharedRef<FProcessor>& Input : InInputs)
		{
			TArray<PCGExBox3D::FOverlapPoint>& Points = Input->Points;
			CollisionInputs.Get(Input->PointDataFacade->Source->IOIndex, [&Points](const int32 i) -> PCGExBox3D::FPlacedCollision& { return Points[i]; });
			Query.Groups.Add(Points);
			NumPoints += Points.Num();
		}

		const double StartTime = FPlatformTime::Seconds();
		if (!PCGExBox3D::FindOverlaps(Query))
		{
			return;
		}

		UE_LOG(LogPCGEx, Verbose, TEXT("Box3D : Find Overlaps : %d points in %.1f ms."), NumPoints, (FPlatformTime::Seconds() - StartTime) * 1000);

		if (Settings->WantsPruning())
		{
			Prune(InInputs, Query.Pairs);
		}

		int32 NumLocalOverUnreadSurface = 0;
		for (const TSharedRef<FProcessor>& Input : InInputs)
		{
			for (const PCGExBox3D::FOverlapPoint& Point : Input->Points)
			{
				NumLocalOverUnreadSurface += Point.Bounds.IsValid && CollisionInputs.GetColliderSources().IsOverUnreadSurface(Point.Bounds);
			}
		}
		NumOverUnreadSurface += NumLocalOverUnreadSurface;
	}

	void FBatch::Prune(const TConstArrayView<TSharedRef<FProcessor>> InInputs, const TConstArrayView<PCGExBox3D::FOverlapPair> InPairs) const
	{
		const FPCGExBox3DFindOverlapsContext* Context = static_cast<const FPCGExBox3DFindOverlapsContext*>(ExecutionContext);
		const UPCGExBox3DFindOverlapsSettings* Settings = ExecutionContext->GetInputSettings<UPCGExBox3DFindOverlapsSettings>();

		TArray<int8> Keep;
		TArray<PCGExData::FElement> Elements;
		for (const TSharedRef<FProcessor>& Input : InInputs)
		{
			for (int32 i = 0; i < Input->Points.Num(); i++)
			{
				Keep.Add(!(Settings->bPruneAgainstColliders && Input->Points[i].bOverlapsCollider));
				Elements.Emplace(i, Input->PointDataFacade->Idx);
			}
		}

		if (Settings->PrunesAgainstPoints())
		{
			TArray<int32> Order;
			Order.SetNumUninitialized(Keep.Num());
			for (int32 i = 0; i < Order.Num(); i++)
			{
				Order[i] = i;
			}

			if (!Context->SortingRules.IsEmpty())
			{
				TArray<TSharedRef<PCGExData::FFacade>> Facades;
				for (const TSharedRef<FProcessor>& Input : InInputs)
				{
					Facades.Add(Input->PointDataFacade);
				}

				PCGExSorting::FSorter Sorter(Context->SortingRules);
				Sorter.SortDirection = Settings->SortDirection;
				if (Sorter.Init(ExecutionContext, Facades))
				{
					// Equal points stay in the order of the input.
					Order.StableSort([&](const int32 A, const int32 B) { return Sorter.Sort(Elements[A], Elements[B]); });
				}
			}

			PCGExBox3D::PruneOverlaps(InPairs, Order, Keep);
		}

		int32 First = 0;
		for (const TSharedRef<FProcessor>& Input : InInputs)
		{
			Input->Keep = MakeArrayView(Keep).Slice(First, Input->Points.Num());
			First += Input->Points.Num();
		}
	}

	void FBatch::Report() const
	{
		if (NumOverUnreadSurface > 0)
		{
			PCGEX_LOG_INVALID_INPUT(ExecutionContext, FText::Format(
				FTEXT("The collision of {0} point(s) goes further than the surfaces on the Colliders pin were read, so that overlaps can be missing. Increase Surface Margin."), FText::AsNumber(NumOverUnreadSurface.load())));
		}
	}
}

#pragma endregion

#undef LOCTEXT_NAMESPACE
#undef PCGEX_NAMESPACE
