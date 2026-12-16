// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DRunner.h"

#include "PCGContext.h"
#include "PCGExCoreMacros.h"
#include "PCGExLog.h"
#include "PCGModule.h"
#include "Core/PCGExBox3DCollisionResolver.h"
#include "Core/PCGExBox3DTrajectories.h"
#include "Core/PCGExContext.h"
#include "Core/PCGExMT.h"
#include "Core/PCGExTensorFactoryProvider.h"
#include "Data/PCGBasePointData.h"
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

#pragma region FRunner

	FRunner::FRunner(FPCGExContext* InContext, const FRunnerSettings& InSettings)
		: Context(InContext), Settings(InSettings)
	{
	}

	FRunner::~FRunner() = default;

	bool FRunner::NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, const FName InPointsPin)
	{
		return FCollisionResolver::NeedsGameThread(InContext, InCollision, InPointsPin, Labels::SourceCollidersLabel)
			|| FColliderSources::NeedsGameThread(InContext, Labels::SourceCollidersLabel);
	}

	bool FRunner::Boot(const TSharedRef<PCGExData::FPointIOCollection>& InPoints)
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

		ColliderSources.Gather(Context, Labels::SourceCollidersLabel);
		ColliderSources.SetSurfaceAreas(*InPoints, Settings.Colliders.SurfaceMargin, Settings.Colliders.SurfaceResolution);

		Resolver = MakeUnique<FCollisionResolver>(Context, Settings.Collision);
		Resolver->Boot();
		for (const TSharedPtr<PCGExData::FPointIO>& IO : InPoints->Pairs)
		{
			ResolvedInputs.Add(Resolver->Add(IO.ToSharedRef(), /*bInColliders=*/false));
		}
		ColliderSources.Resolve(Context, *Resolver);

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
		Resolver->Build();

		FColliders Sources;
		Sources.Friction = Settings.Colliders.ColliderFriction;
		Sources.Restitution = Settings.Colliders.ColliderRestitution;
		ColliderSources.Bake(Context, {Settings.Collision.ColliderFallback, Settings.Colliders.SurfaceResolution}, *Resolver, Sources);
		Colliders = BakeColliders(Sources);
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
		const TConstArrayView<FPointCollision> Collisions = Resolver->Get(ResolvedInputs[InInput.GetFacade()->Source->IOIndex]);
		check(Collisions.Num() == InInput.Bodies.Num());

		for (int32 i = 0; i < Collisions.Num(); i++)
		{
			FBody& Body = InInput.Bodies[i];
			Body.Geometry = Resolver->GetGeometry(Collisions[i].Geometry);
			Body.Shape = GetBoundsShape(Collisions[i].Shape);
			Body.bEnabled &= Body.Geometry || Collisions[i].Shape != EPCGExBox3DFallback::LeaveOut;

			// Box3D applies the resistance of either body, so a box would slow down the spheres that touch it.
			if (!Body.Geometry && Body.Shape == EShape::Box)
			{
				Body.RollingResistance = 0;
			}
		}

		if (Settings.Outputs.bWriteCollisionSource)
		{
			InInput.CollisionSources.SetNum(Collisions.Num());
			for (int32 i = 0; i < Collisions.Num(); i++)
			{
				InInput.CollisionSources[i] = Resolver->GetSourceName(Collisions[i].Source);
			}
		}
	}

	void FRunner::Simulate(const TConstArrayView<TSharedRef<FPointBodies>> InInputs)
	{
		const FTensorField TensorField(InInputs);

		FSimulation Simulation;
		Simulation.Settings = SimulationSettings;
		Simulation.Colliders = Colliders.Get();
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
		int32 NumLocalEscaped = 0;
		for (int32 i = 0; i < InInputs.Num(); i++)
		{
			InInputs[i]->Trajectories = MoveTemp(Simulation.Groups[i].Trajectories);

			for (const FBody& Body : InInputs[i]->Bodies)
			{
				NumLocalRefused += Body.bRefused;

				// What came to rest out there is held by something else.
				NumLocalEscaped += Body.IsSimulated() && !Body.bRefused && !Body.bSettled && ColliderSources.IsOverUnreadSurface(Body.Location);
			}
		}
		NumRefused += NumLocalRefused;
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
		if (NumEscaped > 0)
		{
			PCGEX_LOG_INVALID_INPUT(Context, FText::Format(
				FTEXT("{0} point(s) went further than the surfaces on the Colliders pin were read, and passed through them. Increase Surface Margin."), FText::AsNumber(NumEscaped.load())));
		}
	}

#pragma endregion
}
