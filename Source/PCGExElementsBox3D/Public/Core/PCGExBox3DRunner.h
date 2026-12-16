// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DColliderSources.h"
#include "Core/PCGExBox3DCollisionResolver.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Details/PCGExBox3DDetails.h"

struct FPCGContext;
struct FPCGExContext;
class UPCGExTensorFactoryData;

namespace PCGExData
{
	class FFacade;
	class FPointIOCollection;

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
	class FTaskManager;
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

		/** Between any of the bodies above. */
		TArray<FLink> Links;

		/** Only needed for the output that says it. */
		TArray<FName> CollisionSources;

		/** Same order as the points. Empty unless FRunner::RecordTrajectories was called. */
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

		/** Adds the paths that points followed to OutPaths, leaving out the points where InKeep is 0. An empty InKeep keeps all. */
		void WriteTrajectories(const FPCGExBox3DTrajectoryDetails& InDetails, PCGExData::FPointIOCollection& OutPaths, TConstArrayView<int8> InKeep = {}) const;

		/** False when the points lack the attribute that tells which start asleep. */
		bool KnowsWhatSleeps() const { return StartAsleep.IsValid(); }

		int32 GetIOIndex() const;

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

	/**
	 * Everything a Box3D node does around its points: reads colliders and meshes, bakes them, and runs the simulations.
	 * In the order of a node's life: Boot, AddAssetDependencies, FinishCollision, PrepareSurfaces, Start.
	 */
	class FRunner : public TSharedFromThis<FRunner>
	{
	public:
		explicit FRunner(FPCGExContext* InContext);

		/** True if the preparation has to run on the game thread. */
		static bool NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, FName InPointsPin);

		/** Reads the settings and the pins. InPoints are the inputs to simulate. False, with an error, if it cannot work. The details must outlive this. */
		bool Boot(
			const TSharedRef<PCGExData::FPointIOCollection>& InPoints,
			const FPCGExBox3DCollisionDetails& InCollision,
			const FPCGExBox3DColliderDetails& InColliders,
			const FPCGExBox3DSimulationDetails& InSimulation,
			const FPCGExBox3DOutputDetails& InOutputs,
			bool bTrackContacts = false);

		/** Makes the simulations fill FLink::PeakForce. Call before Start. */
		void TrackLinks() { SimulationSettings.bTrackLinks = true; }

		/** Makes the simulations record where points go. Call after Boot, before Start. False, with an error, if a setting cannot be used. The details must outlive this. */
		bool RecordTrajectories(const FPCGExBox3DTrajectoryDetails& InDetails);

		/** Reads the Tensors pin. Call after Boot. The details must outlive this. */
		void UseTensors(const FPCGExBox3DTensorDetails& InDetails);

		/** Once the points are initialized, and before they are read. False if they cannot be pushed as asked. Does nothing without tensors. */
		bool InitTensors(FPointBodies& InInput) const;

		void AddAssetDependencies() const;
		void FinishCollision();

		/** Tasks to wait on before Start. */
		TArray<uint64> PrepareSurfaces() const;

		/** Simulates on tasks, so it returns at once. The results are in the bodies when the task manager is done. */
		void Start(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, TArray<TSharedRef<FPointBodies>>&& InInputs, EPCGExBox3DWorldScope InScope);

		/**
		 * Turns what was recorded into paths, leaving out the points where InKeep is 0. An empty InKeep keeps all. Once the
		 * simulations are done, and before anything is written to the metadata of the points. Inputs can do it at the same time.
		 * Like StageTrajectories, does nothing unless RecordTrajectories was called.
		 */
		void WriteTrajectories(const FPointBodies& InInput, TConstArrayView<int8> InKeep = {}) const;

		void StageTrajectories() const;

	private:
		void Bake();
		void StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, EPCGExBox3DWorldScope InScope);

		/** Simulates these inputs together. */
		void Simulate(TConstArrayView<TSharedRef<FPointBodies>> InInputs) const;

		/** Gives each body its collision. */
		void SetCollision(FPointBodies& InInput) const;

		FPCGExContext* Context = nullptr;

		FSimulationSettings SimulationSettings;
		FColliderBakeSettings BakeSettings;
		FColliderSources ColliderSources;
		TUniquePtr<FCollisionResolver> Resolver;
		bool bWriteCollisionSources = false;

		const FPCGExBox3DTensorDetails* TensorDetails = nullptr;
		TArray<TObjectPtr<const UPCGExTensorFactoryData>> TensorFactories;

		/** Both null unless trajectories are recorded. */
		const FPCGExBox3DTrajectoryDetails* TrajectoryDetails = nullptr;
		TSharedPtr<PCGExData::FPointIOCollection> Trajectories;

		/** In the resolver, per input. */
		TArray<int32> ResolvedInputs;

		/** Shared by every simulation. Written once, before they start. */
		FColliders Colliders;

		TArray<TSharedRef<FPointBodies>> Inputs;

		/** In every simulation together. Simulations share the threads according to it. */
		int32 NumBodies = 0;
	};
}
