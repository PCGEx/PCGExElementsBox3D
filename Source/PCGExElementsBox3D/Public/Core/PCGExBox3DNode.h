// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "PCGContext.h"
#include "Core/PCGExBox3DRunner.h"
#include "Core/PCGExContext.h"

// What the Box3D nodes have in common, whatever they process. Their settings must have the details that FRunnerSettings asks for,
// under the same names, and bWriteTrajectories.
namespace PCGExBox3D
{
	/** TBase is the context of the processor. */
	template <typename TBase>
	struct TNodeContext : TBase
	{
		TSharedPtr<FRunner> Runner;

		virtual void RegisterAssetDependencies() override
		{
			TBase::RegisterAssetDependencies();
			Runner->AddAssetDependencies();
		}
	};

	/** TBase is the element of the processor. */
	template <typename TBase, typename TContext, typename TSettings>
	class TNodeElement : public TBase
	{
	protected:
		/** Asks for what only this node needs. */
		virtual void Customize(const TSettings& InSettings, FRunnerSettings& OutRunnerSettings) const
		{
		}

		virtual bool CanExecuteOnlyOnMainThread(FPCGContext* InContext) const override
		{
			if (!InContext || InContext->CurrentPhase != EPCGExecutionPhase::PrepareData)
			{
				return false;
			}

			const TSettings* Settings = InContext->GetInputSettings<TSettings>();
			return FRunner::NeedsGameThread(InContext, Settings->Collision, Settings->GetMainInputPin());
		}

		virtual bool Boot(FPCGExContext* InContext) const override
		{
			if (!TBase::Boot(InContext))
			{
				return false;
			}

			TContext* Context = static_cast<TContext*>(InContext);
			const TSettings* Settings = Context->template GetInputSettings<TSettings>();

			FRunnerSettings RunnerSettings{
				Settings->Collision, Settings->Body, Settings->Colliders, Settings->Tensors, Settings->Simulation, Settings->Outputs,
				Settings->bWriteTrajectories ? &Settings->Trajectories : nullptr, Settings->WorldScope};
			Customize(*Settings, RunnerSettings);

			Context->Runner = MakeShared<FRunner>(Context, RunnerSettings);
			return Context->Runner->Boot(Context->MainPoints.ToSharedRef());
		}

		virtual void PostLoadAssetsDependencies(FPCGExContext* InContext) const override
		{
			TBase::PostLoadAssetsDependencies(InContext);
			static_cast<TContext*>(InContext)->Runner->FinishCollision();
		}

		virtual void RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override
		{
			TBase::RequestDynamicDependencies(InContext, InSettings);
			if (const TSharedPtr<FRunner>& Runner = static_cast<TContext*>(InContext)->Runner)
			{
				InContext->DynamicDependencies.Append(Runner->PrepareSurfaces());
			}
		}
	};
}
