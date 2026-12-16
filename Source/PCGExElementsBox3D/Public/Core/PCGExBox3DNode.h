// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DCollisionNode.h"
#include "Core/PCGExBox3DRunner.h"

// What the nodes that simulate have in common, whatever they process. Their settings must have the details that FRunnerSettings asks
// for, under the same names, and bWriteTrajectories.
namespace PCGExBox3D
{
	/** TBase is the context of the processor. */
	template <typename TBase>
	struct TNodeContext : TCollisionNodeContext<TBase>
	{
		TSharedPtr<FRunner> Runner;
	};

	/** TBase is the element of the processor. */
	template <typename TBase, typename TContext, typename TSettings>
	class TNodeElement : public TCollisionNodeElement<TBase, TContext, TSettings>
	{
	protected:
		/** Asks for what only this node needs. */
		virtual void Customize(const TSettings& InSettings, FRunnerSettings& OutRunnerSettings) const
		{
		}

		virtual bool DoPointsFall() const override
		{
			return true;
		}

		virtual bool Prepare(TContext* InContext, const TSettings& InSettings) const override
		{
			FRunnerSettings RunnerSettings{
				InSettings.Body, InSettings.Colliders, InSettings.Tensors, InSettings.Simulation, InSettings.Outputs,
				InSettings.bWriteTrajectories ? &InSettings.Trajectories : nullptr, InSettings.WorldScope};
			Customize(InSettings, RunnerSettings);

			InContext->Runner = MakeShared<FRunner>(InContext, RunnerSettings, InContext->CollisionInputs.ToSharedRef());
			return InContext->Runner->Boot();
		}
	};
}
