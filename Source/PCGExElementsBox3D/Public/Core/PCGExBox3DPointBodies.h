// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include <atomic>

#include "CoreMinimal.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Details/PCGExBox3DDetails.h"

struct FPCGExContext;
class UPCGExTensorFactoryData;

namespace PCGExData
{
	class FFacade;

	template <typename T>
	class TBuffer;
}

namespace PCGExDetails
{
	template <typename T>
	class TSettingValue;
}

namespace PCGExTensor
{
	class FTensorsHandler;
}

namespace PCGExMT
{
	struct FScope;
}

namespace PCGExBox3D
{
	/** The points of one input, as bodies: reads them before the simulation, and writes them back after. */
	class FPointBodies
	{
	public:
		explicit FPointBodies(const TSharedRef<PCGExData::FFacade>& InFacade);

		/** Same order as the points. */
		TArray<FBody> Bodies;

		/** Between the bodies above. */
		TArray<FLink> Links;

		/** Only needed for the output that says it. */
		TArray<FName> CollisionSources;

		/** Same order as the points. Empty unless trajectories are recorded. */
		TArray<TArray<FTrajectorySample>> Trajectories;

		/** False if a setting reads something the points do not have. The output must exist. The details must outlive this. */
		bool Init(const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DOutputDetails& InOutputs);

		/** Makes tensors push the bodies. Before Read. False if a setting reads something the points do not have. */
		bool InitTensors(FPCGExContext* InContext, const FPCGExBox3DTensorDetails& InDetails, const TArray<TObjectPtr<const UPCGExTensorFactoryData>>& InFactories);

		/** See IPushField. Only after InitTensors. */
		FVector GetAcceleration(int32 InIndex, const FTransform& InTransform) const;

		/** Fills the bodies. Scopes can run in parallel. Leaves FBody::bFixed alone. */
		void Read(const PCGExMT::FScope& Scope);

		/** Warns about points that cannot be simulated. Once everything is read. */
		void ReportInvalid(FPCGExContext* InContext) const;

		/** Moves the points and fills the output attributes, which are still to be written. Returns how far each point moved. */
		TArray<double> ApplyResults();

		/** False when the points lack the attribute that tells which start asleep. */
		bool KnowsWhatSleeps() const { return StartAsleep.IsValid(); }

		const TSharedRef<PCGExData::FFacade>& GetFacade() const { return Facade; }

	private:
		TSharedRef<PCGExData::FFacade> Facade;
		const FPCGExBox3DBodyDetails* Details = nullptr;

		TSharedPtr<PCGExDetails::TSettingValue<double>> Density;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Friction;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Restitution;
		TSharedPtr<PCGExDetails::TSettingValue<double>> RollingResistance;
		TSharedPtr<PCGExDetails::TSettingValue<double>> GravityScale;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> LinearVelocity;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> AngularVelocity;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> LockPosition;
		TSharedPtr<PCGExDetails::TSettingValue<FVector>> LockRotation;
		TSharedPtr<PCGExDetails::TSettingValue<bool>> StartAsleep;

		/** All unset without tensors. */
		TSharedPtr<PCGExTensor::FTensorsHandler> TensorsHandler;
		TSharedPtr<PCGExDetails::TSettingValue<double>> Strength;
		TArray<double> Strengths;

#define PCGEX_BOX3D_DECLARE_WRITER(_NAME, _TYPE) TSharedPtr<PCGExData::TBuffer<_TYPE>> _NAME##Writer;
		PCGEX_FOREACH_FIELD_BOX3D_OUTPUT(PCGEX_BOX3D_DECLARE_WRITER)
#undef PCGEX_BOX3D_DECLARE_WRITER

		std::atomic<int32> NumInvalid{0};
	};
}
