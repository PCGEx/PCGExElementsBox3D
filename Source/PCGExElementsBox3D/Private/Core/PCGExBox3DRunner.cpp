// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DRunner.h"

#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "Core/PCGExBox3DTrajectories.h"
#include "Core/PCGExContext.h"
#include "Core/PCGExMT.h"
#include "Core/PCGExTensorFactoryProvider.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"

namespace PCGExBox3D
{
#pragma region FTensorField

	/** The tensors, for inputs that are simulated together. */
	class FTensorField final : public IPushField
	{
	public:
		explicit FTensorField(const TConstArrayView<TSharedRef<FPointBodies>> InInputs)
			: Inputs(InInputs)
		{
		}

		virtual FVector GetAcceleration(const int32 InGroupIndex, const int32 InBodyIndex, const FTransform& InTransform) const override
		{
			return Inputs[InGroupIndex]->GetAcceleration(InBodyIndex, InTransform);
		}

	private:
		TConstArrayView<TSharedRef<FPointBodies>> Inputs;
	};

#pragma endregion

	namespace Runner
	{
		/**
		 * Links much shorter than the ones next to them, which shake under tension, where it shows: their bodies did not come to rest.
		 */
		int32 CountUnstable(const TConstArrayView<FBody> InBodies, const TConstArrayView<FLink> InLinks)
		{
			constexpr double MinRatio = 0.25;

			TArray<double> Longest;
			Longest.SetNumZeroed(InBodies.Num());
			for (const FLink& Link : InLinks)
			{
				if (Link.IsValid(InBodies.Num()))
				{
					Longest[Link.A] = FMath::Max(Longest[Link.A], Link.Length);
					Longest[Link.B] = FMath::Max(Longest[Link.B], Link.Length);
				}
			}

			int32 Num = 0;
			for (const FLink& Link : InLinks)
			{
				if (Link.Type != ELinkType::Ball && Link.IsValid(InBodies.Num()) && Link.Length < FMath::Max(Longest[Link.A], Longest[Link.B]) * MinRatio)
				{
					auto IsRestless = [](const FBody& Body) { return Body.IsSimulated() && !Body.bRefused && !Body.bSettled; };
					Num += IsRestless(InBodies[Link.A]) || IsRestless(InBodies[Link.B]);
				}
			}
			return Num;
		}

		/** Ropes and rods that could not keep their length. */
		int32 CountStretched(const TConstArrayView<FBody> InBodies, const TConstArrayView<FLink> InLinks)
		{
			constexpr double MaxRatio = 1.1;
			constexpr double MinStretch = 1;

			int32 Num = 0;
			for (const FLink& Link : InLinks)
			{
				if ((Link.Type == ELinkType::Rope || Link.Type == ELinkType::Rod) && !Link.bBroken && Link.IsValid(InBodies.Num())
					&& InBodies[Link.A].HasResult() && InBodies[Link.B].HasResult())
				{
					Num += Link.GetAnchorDistance(InBodies) > FMath::Max(Link.Length * MaxRatio, Link.Length + MinStretch);
				}
			}
			return Num;
		}
	}

#pragma region FRunner

	FRunner::FRunner(FPCGExContext* InContext, const FRunnerSettings& InSettings, const TSharedRef<FCollisionInputs>& InCollisionInputs)
		: Context(InContext), Settings(InSettings), CollisionInputs(InCollisionInputs)
	{
	}

	bool FRunner::Boot()
	{
		const FPCGExBox3DOutputDetails& Outputs = Settings.Outputs;
		if (!Outputs.Validate(Context)
			|| !Settings.Colliders.Validate(Context)
			|| !Settings.Simulation.Init(Context, SimulationSettings)
			|| (Settings.Trajectories && !Settings.Trajectories->Validate(Context)))
		{
			return false;
		}

		SimulationSettings.bTrackContacts = Settings.bTrackContacts || Outputs.bWriteTouchedCollider || Outputs.bWriteTouchedPoint;
		SimulationSettings.bTrackImpacts = Outputs.bWriteImpactSpeed;
		SimulationSettings.bFindSupport = Outputs.bWriteRestsOnCollider || Outputs.bWriteRestsOnPoint;
		SimulationSettings.bTrackLinks = Settings.bTrackLinks;

		if (Settings.Trajectories)
		{
			SimulationSettings.TrajectorySpacing = Settings.Trajectories->Spacing;
			Trajectories = MakeShared<PCGExData::FPointIOCollection>(Context);
			Trajectories->OutputPin = Labels::OutputTrajectoriesLabel;
		}

		(void)PCGExFactories::GetInputFactories(Context, PCGExTensor::SourceTensorsLabel, TensorFactories, {FPCGExDataTypeInfoTensor::AsId()}, /*bRequired=*/false);
		return true;
	}

	TSharedPtr<FPointBodies> FRunner::MakeBodies(const TSharedRef<PCGExData::FFacade>& InFacade)
	{
		TSharedPtr<FPointBodies> Bodies = MakeShared<FPointBodies>(InFacade);
		if (!Bodies->Init(Settings.Body, Settings.Outputs)
			|| (!TensorFactories.IsEmpty() && !Bodies->InitTensors(Context, Settings.Tensors, TensorFactories)))
		{
			CountMissingAttribute();
			return nullptr;
		}
		return Bodies;
	}

	void FRunner::WriteTrajectories(const FPointBodies& InInput, const TConstArrayView<int8> InKeep) const
	{
		if (Trajectories)
		{
			PCGExBox3D::WriteTrajectories(InInput, *Settings.Trajectories, *Trajectories, InKeep);
		}
	}

	void FRunner::StageTrajectories() const
	{
		if (Trajectories)
		{
			Trajectories->StageOutputs();
		}
	}

	void FRunner::Start(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, TArray<TSharedRef<FPointBodies>>&& InInputs)
	{
		Inputs = MoveTemp(InInputs);

		// Always on a task: this can be called from the game thread, and a simulation can last for seconds.
		PCGEX_ASYNC_GROUP_CHKD_VOID(InTaskManager, BakeTask)

		BakeTask->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE, WeakManager = TWeakPtr<PCGExMT::FTaskManager>(InTaskManager)]()
		{
			PCGEX_ASYNC_THIS
			This->StartSimulations(WeakManager.Pin());
		};

		BakeTask->AddSimpleCallback(
			[PCGEX_ASYNC_THIS_CAPTURE]()
			{
				PCGEX_ASYNC_THIS
				This->Bake();
			});

		BakeTask->StartSimpleCallbacks();
	}

	void FRunner::Bake()
	{
		CollisionInputs->Bake(Settings.Colliders.ColliderFriction, Settings.Colliders.ColliderRestitution);
	}

	void FRunner::StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager)
	{
		if (Inputs.IsEmpty())
		{
			Report();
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

		SimulateTasks->OnCompleteCallback = [PCGEX_ASYNC_THIS_CAPTURE]()
		{
			PCGEX_ASYNC_THIS
			This->Report();
		};

		if (Settings.WorldScope == EPCGExBox3DWorldScope::Shared)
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
		const int32 IOIndex = InInput.GetFacade()->Source->IOIndex;
		CollisionInputs->Get(IOIndex, [&InInput](const int32 i) -> FPlacedCollision& { return InInput.Bodies[i]; });

		for (FBody& Body : InInput.Bodies)
		{
			// Box3D applies the resistance of either body, so a box would slow down the spheres that touch it.
			if (!Body.Geometry && Body.Shape == EShape::Box)
			{
				Body.RollingResistance = 0;
			}
		}

		if (Settings.Outputs.bWriteCollisionSource)
		{
			InInput.CollisionSources = CollisionInputs->GetSourceNames(IOIndex);
		}
	}

	void FRunner::Simulate(const TConstArrayView<TSharedRef<FPointBodies>> InInputs)
	{
		const FTensorField TensorField(InInputs);

		FSimulation Simulation;
		Simulation.Settings = SimulationSettings;
		Simulation.Colliders = CollisionInputs->GetColliders();
		Simulation.PushField = TensorFactories.IsEmpty() ? nullptr : &TensorField;
		Simulation.IsCancelled = [this]() { return Context->IsWorkCancelled(); };
		Simulation.Groups.Reserve(InInputs.Num());

		int32 NumLocalBodies = 0;
		int32 NumLocalLinks = 0;
		for (const TSharedRef<FPointBodies>& Input : InInputs)
		{
			SetCollision(*Input);
			Simulation.Groups.Add({Input->Bodies, Input->Links});
			NumLocalBodies += Input->Bodies.Num();
			NumLocalLinks += Input->Links.Num();
		}
		Simulation.Settings.NumWorkers = GetBestNumWorkers(NumLocalBodies, NumBodies);

		const double StartTime = FPlatformTime::Seconds();
		if (!PCGExBox3D::Simulate(Simulation))
		{
			return;
		}

		UE_LOG(
			LogPCGEx, Verbose, TEXT("Box3D : Simulate : %d points and %d links for %.1f s, on %d threads in %.1f ms."),
			NumLocalBodies, NumLocalLinks, Simulation.Duration, Simulation.Settings.NumWorkers, (FPlatformTime::Seconds() - StartTime) * 1000);

		int32 NumLocalRefused = 0;
		int32 NumLocalBlownUp = 0;
		int32 NumLocalEscaped = 0;
		for (int32 i = 0; i < InInputs.Num(); i++)
		{
			InInputs[i]->Trajectories = MoveTemp(Simulation.Groups[i].Trajectories);
			NumUnstableEdges += Runner::CountUnstable(InInputs[i]->Bodies, InInputs[i]->Links);
			NumStretchedEdges += Runner::CountStretched(InInputs[i]->Bodies, InInputs[i]->Links);

			for (const FBody& Body : InInputs[i]->Bodies)
			{
				NumLocalRefused += Body.bRefused;
				NumLocalBlownUp += Body.bBlewUp;

				// What came to rest out there is held by something else.
				NumLocalEscaped += Body.HasResult() && !Body.bSettled && CollisionInputs->GetColliderSources().IsOverUnreadSurface(Body.Location);
			}
		}
		NumRefused += NumLocalRefused;
		NumBlownUp += NumLocalBlownUp;
		NumEscaped += NumLocalEscaped;
	}

	void FRunner::Report() const
	{
		if (NumMissingAttribute > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} input(s) or cluster(s) do not have an attribute that the settings read. Their points are not simulated, and stay where they are."), FText::AsNumber(NumMissingAttribute.load())));
		}
		if (NumRefused > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) are too large or too heavy to be simulated, and stay where they are. Boxes as dense as water can be about 2 km wide."), FText::AsNumber(NumRefused.load())));
		}
		if (NumBlownUp > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) were thrown around so hard that they had to be taken out of the simulation, with everything their edges hold. They stay where they were."), FText::AsNumber(NumBlownUp.load())));
		}
		if (NumUnstableEdges > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} edge(s) are much shorter than the ones next to them, which makes clusters shake, and their points did not come to rest. Use edges of similar lengths: Subdivide Edges can do it with Redistribute Evenly."), FText::AsNumber(NumUnstableEdges.load())));
		}
		if (NumStretchedEdges > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} edge(s) ended more than 10% longer than they should. Either they are too short to reach from one pinned point to another, or around what is in between: increase Length Scale. Or too much hangs from them: increase Sub Steps."), FText::AsNumber(NumStretchedEdges.load())));
		}
		if (NumEscaped > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) went further than the surfaces on the Colliders pin were read, and passed through them. Increase Surface Margin."), FText::AsNumber(NumEscaped.load())));
		}
	}

#pragma endregion
}
