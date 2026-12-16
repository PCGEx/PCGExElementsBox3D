// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Templates/Function.h"

namespace PCGExBox3D
{
	class FBakedColliders;
	class FGeometry;

	/** How a shape fills bounds. */
	enum class EShape : uint8
	{
		Box,

		/** Centered in the bounds. Its radius is their largest half-size. */
		Sphere,

		/** Along the longest axis of the bounds. Its radius is the larger half-size of the other two axes. */
		Capsule,
	};

	/** A shape fitted to bounds, placed in the world. Unreal units and axes, like everything in this header. */
	struct FBoundsShape
	{
		FVector Location = FVector::ZeroVector;
		FQuat Rotation = FQuat::Identity;

		EShape Shape = EShape::Box;

		/** Local bounds, with the scale already applied. */
		FVector Center = FVector::ZeroVector;
		FVector HalfSize = FVector::OneVector;

		/** Takes the placement and the scaled bounds from a point. */
		PCGEXELEMENTSBOX3D_API void Set(const FTransform& InTransform, const FVector& InBoundsMin, const FVector& InBoundsMax);

		/** False if any value is not a number or is out of reach of any simulation, or the rotation cannot be normalized. */
		PCGEXELEMENTSBOX3D_API bool IsValid() const;
	};

	/** World axes. */
	struct FAxes
	{
		bool X = false;
		bool Y = false;
		bool Z = false;
	};

	/** A body that moves. */
	struct FBody : FBoundsShape
	{
		/** Replaces the bounds when set. Must come from FGeometrySource::Capture with ECollisionPreference::Moving. */
		TSharedPtr<const FGeometry> Geometry;

		/** Applied to Geometry only. */
		FVector Scale = FVector::OneVector;

		/** When false, the body is left out: it stays where it is, and the others go through it. */
		bool bEnabled = true;

		/** The body never moves. Others collide with it, and links can hang from it. */
		bool bFixed = false;

		/** cm/s. */
		FVector LinearVelocity = FVector::ZeroVector;

		/** Degrees per second, around each world axis. */
		FVector AngularVelocity = FVector::ZeroVector;

		/** The center of mass cannot move along these. */
		FAxes LockedPosition;

		/** The body cannot turn around these. */
		FAxes LockedRotation;

		/**
		 * The body was already at rest: it stays exactly where it is, whatever holds it up, until a moving body touches it. It then
		 * wakes up with everything it is in contact with. Its velocities are ignored.
		 */
		bool bStartAsleep = false;

		/** kg/m3. */
		double Density = 1000;

		double Friction = 0.6;

		/** Limited to 1: more would make bodies bounce higher every time. */
		double Restitution = 0;

		double RollingResistance = 0;
		double GravityScale = 1;

		// Results.

		/** Too large or too heavy for Box3D, although every value is fine on its own: the body was left out, and is unchanged. */
		bool bRefused = false;

		/** At rest when the simulation ended. */
		bool bSettled = false;

		/** Seconds before the body came to rest for good, 0 if it never woke up, -1 if it did not come to rest. */
		double SettleTime = -1;

		/** When the simulation ended. Same units as the starting ones, and zero at rest. */
		FVector EndLinearVelocity = FVector::ZeroVector;
		FVector EndAngularVelocity = FVector::ZeroVector;

		/** Held against its own gravity by a collider, or by another body, when the simulation ended. Without gravity, any contact counts. Needs FSimulationSettings::bFindSupport. */
		bool bRestsOnCollider = false;
		bool bRestsOnBody = false;

		/** Touched at any time. Needs FSimulationSettings::bTrackContacts. */
		bool bTouchedCollider = false;
		bool bTouchedBody = false;

		/** Hardest impact, in cm/s. Below 10 cm/s is not counted. Needs FSimulationSettings::bTrackImpacts or TrajectorySpacing. */
		double MaxImpactSpeed = 0;

		PCGEXELEMENTSBOX3D_API bool IsValid() const;

		/** cm/s. What is left of LinearVelocity once locks and sleep are taken into account. */
		PCGEXELEMENTSBOX3D_API FVector GetStartLinearVelocity() const;

		/** Enabled and valid. */
		bool IsSimulated() const { return bEnabled && IsValid(); }
	};

	enum class ELinkType : uint8
	{
		/** The bodies can get closer, never further apart than Length. */
		Rope,

		/** The bodies stay at Length from each other. */
		Rod,

		/** Pulls and pushes the bodies towards Length. */
		Spring,

		/** The bodies share the point where their anchors are, and turn around it. Ignores Length. */
		Ball,
	};

	/** Holds two bodies together by their anchors. */
	struct FLink
	{
		/** In the bodies of the group the link is in. */
		int32 A = INDEX_NONE;
		int32 B = INDEX_NONE;

		/** Where each body is held: offsets from its location in centimeters, along its own axes. */
		FVector AnchorA = FVector::ZeroVector;
		FVector AnchorB = FVector::ZeroVector;

		ELinkType Type = ELinkType::Rope;

		/** Between the anchors, in centimeters. */
		double Length = 100;

		/** Springs only. How many times per second the bodies would bounce. */
		double Stiffness = 2;

		/** Springs only. 0 bounces forever, 1 comes back without bouncing. */
		double Damping = 0.5;

		/**
		 * Ball only, in degrees: how far the bodies can bend away from the line between their starting locations, and turn around
		 * it. 180 is free. Box3D cannot limit bending past 90, and a limited twist needs bending to stay below that.
		 */
		double MaxBend = 180;
		double MaxTwist = 180;

		/** The link breaks when it has to hold more than this, in newtons, on average over a step. 0 never breaks. */
		double MaxForce = 0;

		/** Whether the two bodies collide with each other. */
		bool bCollide = false;

		// Results.

		bool bBroken = false;

		/** The most it had to hold, in newtons, on average over a step. Needs FSimulationSettings::bTrackLinks, or a link that can break. 0 if its bodies started asleep and never woke up. */
		double PeakForce = 0;

		PCGEXELEMENTSBOX3D_API bool IsValid(int32 InNumBodies) const;

		/**
		 * Puts the anchors where the line between the two locations leaves the bounds of each body, or where the bounds meet if they
		 * overlap. The anchors of a ball are both halfway between these.
		 */
		PCGEXELEMENTSBOX3D_API void AttachToBounds(TConstArrayView<FBody> InBodies);

		/** Between the anchors as the bodies are now. */
		PCGEXELEMENTSBOX3D_API double GetAnchorDistance(TConstArrayView<FBody> InBodies) const;
	};

	/** Everything the bodies can hit. It never moves. */
	struct FColliders
	{
		struct FPlacement
		{
			TSharedPtr<const FGeometry> Geometry;
			FTransform Transform = FTransform::Identity;
		};

		TArray<FBoundsShape> Shapes;
		TArray<FPlacement> Placements;

		double Friction = 0.6;
		double Restitution = 0;
	};

	/** Prepares colliders for any number of simulations, which can run at the same time. Any thread. */
	PCGEXELEMENTSBOX3D_API TSharedRef<const FBakedColliders> BakeColliders(const FColliders& InColliders);

	/** Where a body was at some point of the simulation. */
	struct FTrajectorySample
	{
		/** Seconds. */
		double Time = 0;

		FVector Location = FVector::ZeroVector;
		FQuat Rotation = FQuat::Identity;

		/** cm/s. */
		double Speed = 0;

		/** Hardest impact since the previous sample, in cm/s. */
		double ImpactSpeed = 0;
	};

	/** Bodies that are simulated together with those of the other groups, and the links between them. */
	struct FGroup
	{
		TArrayView<FBody> Bodies;
		TArrayView<FLink> Links;

		/**
		 * Result: the way every body went, same order. Only with FSimulationSettings::TrajectorySpacing. Empty for bodies that never
		 * moved, and a single sample for those that only turned.
		 */
		TArray<TArray<FTrajectorySample>> Trajectories;
	};

	/** Pushes bodies around while they are simulated. */
	class IPushField
	{
	public:
		virtual ~IPushField() = default;

		/**
		 * The acceleration to add to gravity for a body where it is now, in cm/s2. Called once per step for each body that is awake,
		 * from several threads at once. Must only depend on its parameters, or results are not repeatable.
		 */
		virtual FVector GetAcceleration(int32 InGroupIndex, int32 InBodyIndex, const FTransform& InTransform) const = 0;
	};

	struct FSimulationSettings
	{
		/** cm/s2. */
		FVector Gravity = FVector(0, 0, -980);

		double LinearDamping = 0;
		double AngularDamping = 0;

		int32 StepsPerSecond = 60;
		int32 SubSteps = 4;

		/** Seconds. */
		double MaxDuration = 30;

		bool bStopWhenSettled = true;

		/** cm/s. Bodies come to rest when everything they are in contact or linked with stays slower than this for half a second. */
		double RestSpeed = 5;

		bool bTrackContacts = false;
		bool bTrackImpacts = false;

		/** Only costs something once, at the end. */
		bool bFindSupport = true;

		/** Fills FLink::PeakForce. Always on when a link can break. Slower, and the result can be slightly different. */
		bool bTrackLinks = false;

		/**
		 * Records trajectories when set. A body is sampled once it is this far from its previous sample, in centimeters, and where it
		 * starts, stops, or hits something. Does not change the result.
		 */
		TOptional<double> TrajectorySpacing;

		/** Threads that can work on the simulation at the same time, the calling one included. Never changes the result. */
		int32 NumWorkers = 1;
	};

	/**
	 * How many workers a simulation of InNumBodies is worth, when simulations running at the same time have InTotalBodies
	 * between them. Small simulations get slower with too many.
	 */
	PCGEXELEMENTSBOX3D_API int32 GetBestNumWorkers(int32 InNumBodies, int32 InTotalBodies);

	struct FSimulation
	{
		FSimulationSettings Settings;

		TArray<FGroup> Groups;

		/** Nothing to hit when null. */
		const FBakedColliders* Colliders = nullptr;

		const IPushField* PushField = nullptr;

		/** Polled before every step. Never cancelled when unset. */
		TFunction<bool()> IsCancelled;

		/** Result: simulated seconds before everything was at rest, or the time ran out. */
		double Duration = 0;
	};

	/**
	 * Simulates all groups together in one world, then writes the final placement and the results into the bodies and the links.
	 * Disabled and invalid bodies are left out and unchanged, and so are links that are invalid or attached to them. Same input in the same order gives the same result, to the bit.
	 * Any thread. False if cancelled: bodies and links are then unchanged.
	 * A push does not wake up bodies that are at rest.
	 */
	PCGEXELEMENTSBOX3D_API bool Simulate(FSimulation& InOutSimulation);
}
