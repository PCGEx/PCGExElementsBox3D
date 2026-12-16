// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include <atomic>

#include "CoreMinimal.h"
#include "Core/PCGExBox3DColliderSources.h"
#include "Core/PCGExBox3DPointBodies.h"
#include "Core/PCGExBox3DSimulation.h"
#include "Details/PCGExBox3DDetails.h"

struct FPCGContext;
struct FPCGExContext;
class UPCGExTensorFactoryData;

namespace PCGExData
{
	class FFacade;
	class FPointIOCollection;
}

namespace PCGExMT
{
	class FTaskManager;
}

namespace PCGExBox3D
{
	class FCollisionResolver;

	/** What a node asks for. The details belong to its settings, and must outlive the runner. */
	struct FRunnerSettings
	{
		const FPCGExBox3DCollisionDetails& Collision;
		const FPCGExBox3DBodyDetails& Body;
		const FPCGExBox3DColliderDetails& Colliders;

		/** Only used when something is connected to the Tensors pin. */
		const FPCGExBox3DTensorDetails& Tensors;

		const FPCGExBox3DSimulationDetails& Simulation;
		const FPCGExBox3DOutputDetails& Outputs;

		/** Null when the node does not write them. */
		const FPCGExBox3DTrajectoryDetails* Trajectories = nullptr;

		EPCGExBox3DWorldScope WorldScope = EPCGExBox3DWorldScope::PerInput;

		/** Fills FBody::bTouchedCollider and bTouchedBody even if no output needs them. */
		bool bTrackContacts = false;

		/** Fills FLink::PeakForce. */
		bool bTrackLinks = false;
	};

	/**
	 * Everything a Box3D node does around its points: reads colliders and meshes, bakes them, and runs the simulations.
	 * In the order of a node's life: Boot, AddAssetDependencies, FinishCollision, PrepareSurfaces, MakeBodies, Start.
	 */
	class FRunner : public TSharedFromThis<FRunner>
	{
	public:
		FRunner(FPCGExContext* InContext, const FRunnerSettings& InSettings);
		~FRunner();

		/** True if the preparation has to run on the game thread. */
		static bool NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, FName InPointsPin);

		/** Reads the settings and the pins. InPoints are the inputs to simulate. False, with an error, if it cannot work. */
		bool Boot(const TSharedRef<PCGExData::FPointIOCollection>& InPoints);

		void AddAssetDependencies() const;
		void FinishCollision();

		/** Tasks to wait on before Start. */
		TArray<uint64> PrepareSurfaces() const;

		/** The bodies of one of the inputs given to Boot, still to be read. Its output must exist. Null if a setting reads something the points do not have. */
		TSharedPtr<FPointBodies> MakeBodies(const TSharedRef<PCGExData::FFacade>& InFacade);

		/** Remembers to warn about something that is left out because it lacks an attribute. MakeBodies does it for points. Any thread. */
		void CountMissingAttribute() { NumMissingAttribute++; }

		/** Simulates on tasks, so it returns at once. The results are in the bodies when the task manager is done. */
		void Start(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager, TArray<TSharedRef<FPointBodies>>&& InInputs);

		/**
		 * Turns what was recorded into paths, leaving out the points where InKeep is 0. An empty InKeep keeps all. Once the
		 * simulations are done, and before anything is written to the metadata of the points. Inputs can do it at the same time.
		 * Like StageTrajectories, does nothing unless trajectories are asked for.
		 */
		void WriteTrajectories(const FPointBodies& InInput, TConstArrayView<int8> InKeep = {}) const;

		void StageTrajectories() const;

	private:
		void Bake();
		void StartSimulations(const TSharedPtr<PCGExMT::FTaskManager>& InTaskManager);

		/** Simulates these inputs together. */
		void Simulate(TConstArrayView<TSharedRef<FPointBodies>> InInputs);

		/** Gives each body its collision. */
		void SetCollision(FPointBodies& InInput) const;

		/** Warns about what happened to points, once for all the simulations. */
		void Report() const;

		FPCGExContext* Context = nullptr;
		const FRunnerSettings Settings;

		FSimulationSettings SimulationSettings;
		FColliderSources ColliderSources;
		TUniquePtr<FCollisionResolver> Resolver;
		TArray<TObjectPtr<const UPCGExTensorFactoryData>> TensorFactories;

		/** Null unless trajectories are asked for. */
		TSharedPtr<PCGExData::FPointIOCollection> Trajectories;

		/** In the resolver, per input. */
		TArray<int32> ResolvedInputs;

		/** Shared by every simulation. Set once, before they start. */
		TSharedPtr<const FBakedColliders> Colliders;

		TArray<TSharedRef<FPointBodies>> Inputs;

		/** In every simulation together. Simulations share the threads according to it. */
		int32 NumBodies = 0;

		// For Report.
		std::atomic<int32> NumMissingAttribute{0};
		std::atomic<int32> NumRefused{0};
		std::atomic<int32> NumEscaped{0};
	};
}
