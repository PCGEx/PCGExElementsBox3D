// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DColliderSources.h"
#include "Core/PCGExBox3DMeshLibrary.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Details/PCGExBox3DDetails.h"

struct FPCGContext;
struct FPCGExContext;

namespace PCGExCollections
{
	class FPickUnpacker;
}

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

		/** False if a setting reads something the points do not have. The output must exist. The details must outlive this. */
		bool Init(const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DOutputDetails& InOutputs);

		/** Fills the bodies. Scopes can run in parallel. Leaves FBody::bFixed alone. */
		void Read(const PCGExMT::FScope& Scope);

		/** Warns about points that cannot be simulated. Once everything is read. */
		void ReportInvalid(FPCGExContext* InContext) const;

		/** Moves the points and fills the output attributes, which are still to be written. Returns how far each point moved. */
		TArray<double> ApplyResults();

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
		TSharedPtr<PCGExDetails::TSettingValue<bool>> StartAsleep;

#define PCGEX_BOX3D_DECLARE_WRITER(_NAME, _TYPE) TSharedPtr<PCGExData::TBuffer<_TYPE>> _NAME##Writer;
		PCGEX_FOREACH_FIELD_BOX3D_OUTPUT(PCGEX_BOX3D_DECLARE_WRITER)
#undef PCGEX_BOX3D_DECLARE_WRITER

		std::atomic<int32> NumInvalid{0};
	};

	/**
	 * Everything a Box3D node does around its points: reads colliders and meshes, bakes them, and runs the simulations.
	 * In the order of a node's life: Boot, AddAssetDependencies, CaptureMeshes, PrepareSurfaces, Start.
	 */
	class FRunner : public TSharedFromThis<FRunner>
	{
	public:
		explicit FRunner(FPCGExContext* InContext);

		/** True if the preparation has to run on the game thread. */
		static bool NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DBodyDetails& InBody, const FPCGExBox3DColliderDetails& InColliders);

		/** Reads the settings and the pins. InPoints are the inputs to simulate. False, with an error, if it cannot work. */
		bool Boot(
			const TSharedRef<PCGExData::FPointIOCollection>& InPoints,
			const FPCGExBox3DBodyDetails& InBody,
			const FPCGExBox3DColliderDetails& InColliders,
			const FPCGExBox3DSimulationDetails& InSimulation,
			const FPCGExBox3DOutputDetails& InOutputs,
			bool bTrackContacts = false);

		/** Makes the simulations fill FLink::PeakForce. Call before Start. */
		void TrackLinks() { SimulationSettings.bTrackLinks = true; }

		void AddAssetDependencies() const;
		void CaptureMeshes();

		/** Tasks to wait on before Start. */
		TArray<uint64> PrepareSurfaces() const;

		/** Simulates on tasks, so it returns at once. The results are in the bodies when the task manager is done. */
		void Start(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, TArray<TSharedRef<FPointBodies>>&& InInputs, EPCGExBox3DWorldScope InScope);

	private:
		void Bake();
		void StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, EPCGExBox3DWorldScope InScope);

		/** Simulates these inputs together. */
		void Simulate(TConstArrayView<TSharedRef<FPointBodies>> InInputs) const;

		/** Gives each body the collision of its mesh, or the fallback. */
		void ResolveMeshes(FPointBodies& InInput) const;

		FPCGExContext* Context = nullptr;

		FSimulationSettings SimulationSettings;
		FColliderBakeSettings BakeSettings;
		FColliderSources ColliderSources;
		EPCGExBox3DFallback Fallback = EPCGExBox3DFallback::Bounds;

		TSharedPtr<PCGExCollections::FPickUnpacker> CollectionPickUnpacker;
		FMeshLibrary MeshLibrary;

		/** In the mesh library, per input then per point. An input is empty when its points use their bounds. */
		TArray<TArray<int32>> PointMeshes;

		/** Shared by every simulation. Written once, before they start. */
		FColliders Colliders;

		TArray<TSharedRef<FPointBodies>> Inputs;

		/** In every simulation together. Simulations share the threads according to it. */
		int32 NumBodies = 0;
	};
}
