// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "PCGContext.h"
#include "Core/PCGExBox3DCollisionInputs.h"
#include "Core/PCGExContext.h"

// For every Box3D node that needs the collision of its points and colliders. Their settings must have a FPCGExBox3DCollisionDetails named
// Collision, and a FPCGExBox3DSurfaceDetails named Colliders.
namespace PCGExBox3D
{
	/** TBase is the context of the processor. */
	template <typename TBase>
	struct TCollisionNodeContext : TBase
	{
		TSharedPtr<FCollisionInputs> CollisionInputs;

		virtual void RegisterAssetDependencies() override
		{
			TBase::RegisterAssetDependencies();
			CollisionInputs->AddAssetDependencies();
		}
	};

	/** TBase is the element of the processor. */
	template <typename TBase, typename TContext, typename TSettings>
	class TCollisionNodeElement : public TBase
	{
	protected:
		/** Whether surfaces are also needed where points can fall. */
		virtual bool DoPointsFall() const
		{
			return false;
		}

		/** Checks the settings and prepares the rest of the node, before the pins are read. False, with an error, if it cannot work. */
		virtual bool Prepare(TContext* InContext, const TSettings& InSettings) const = 0;

		virtual bool CanExecuteOnlyOnMainThread(FPCGContext* InContext) const override
		{
			if (!InContext || InContext->CurrentPhase != EPCGExecutionPhase::PrepareData)
			{
				return false;
			}

			const TSettings* Settings = InContext->GetInputSettings<TSettings>();
			return FCollisionInputs::NeedsGameThread(InContext, Settings->Collision, Settings->GetMainInputPin());
		}

		virtual bool Boot(FPCGExContext* InContext) const override
		{
			if (!TBase::Boot(InContext))
			{
				return false;
			}

			TContext* Context = static_cast<TContext*>(InContext);
			const TSettings* Settings = Context->template GetInputSettings<TSettings>();

			Context->CollisionInputs = MakeShared<FCollisionInputs>(Context, Settings->Collision, Settings->Colliders);
			if (!Prepare(Context, *Settings))
			{
				return false;
			}

			Context->CollisionInputs->Boot(*Context->MainPoints, DoPointsFall());
			return true;
		}

		virtual void PostLoadAssetsDependencies(FPCGExContext* InContext) const override
		{
			TBase::PostLoadAssetsDependencies(InContext);
			static_cast<TContext*>(InContext)->CollisionInputs->Finish();
		}

		virtual void RequestDynamicDependencies(FPCGExContext* InContext, const UPCGExSettings* InSettings) const override
		{
			TBase::RequestDynamicDependencies(InContext, InSettings);
			if (const TSharedPtr<FCollisionInputs>& CollisionInputs = static_cast<TContext*>(InContext)->CollisionInputs)
			{
				InContext->DynamicDependencies.Append(CollisionInputs->PrepareSurfaces());
			}
		}
	};
}
