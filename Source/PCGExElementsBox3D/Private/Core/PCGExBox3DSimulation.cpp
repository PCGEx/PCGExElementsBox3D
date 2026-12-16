// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DSimulation.h"

#include "PCGExBox3DWorld.h"
#include "Box3D/Box3DConversion.h"
#include "Async/Fundamental/Scheduler.h"
#include "Async/ParallelFor.h"
#include "Core/PCGExBox3DBakedColliders.h"
#include "Core/PCGExBox3DGeometry.h"

namespace PCGExBox3D
{
	namespace Simulation
	{
		// A moving body needs some mass.
		constexpr double MinDensity = 0.01;

		// Box3D needs some distance between the ends of a link, in centimeters.
		constexpr double MinLinkLength = 0.01;

		// Ropes and rods shorter than this hold their ends together instead: they have no direction to pull along, and shake.
		constexpr double MinPullLength = 0.5;

		// In Hertz. Out of reach: the sub step rate is what limits it.
		constexpr float MaxLinkStiffness = 100000;

		// Box3D cannot limit twisting past this, in degrees.
		constexpr double MaxBallTwist = 178;

		// Slower impacts are not reported, in cm/s.
		constexpr double MinImpactSpeed = 10;

		// Samples of a trajectory closer than this are the same one, in centimeters.
		constexpr double MinSampleDistance = 0.1;

		// Cosine between "up" and the contact direction from which a contact holds the body up.
		constexpr double MinSupport = 0.1;

		float LimitToFloat(const double V, const double Min)
		{
			return static_cast<float>(FMath::Clamp(V, Min, MaxValue));
		}

		/** Huge masses overflow inside Box3D, whose steps can then never end. */
		bool IsWithinReach(const b3BodyId BodyId)
		{
			const b3AABB Box = b3Body_ComputeAABB(BodyId);
			const b3Vec3 Size = b3Sub(Box.upperBound, Box.lowerBound);
			const b3Matrix3 InverseInertia = b3Body_GetWorldInverseRotationalInertia(BodyId);
			return b3IsValidFloat(b3Body_GetMass(BodyId))
				&& b3IsValidVec3(InverseInertia.cx) && b3IsValidVec3(InverseInertia.cy) && b3IsValidVec3(InverseInertia.cz)
				&& b3IsValidVec3(Size) && FMath::Max3(Size.x, Size.y, Size.z) <= B3_HUGE;
		}

		/** Trajectories also tell where bodies hit something. */
		bool TracksImpacts(const FSimulationSettings& InSettings)
		{
			return InSettings.bTrackImpacts || InSettings.TrajectorySpacing.IsSet();
		}

		/** Null if Box3D cannot simulate it. */
		b3BodyId AddBody(const b3WorldId WorldId, const FBody& Body, const FSimulationSettings& InSettings, void* UserData)
		{
			b3BodyDef BodyDef = b3DefaultBodyDef();
			BodyDef.type = Body.bFixed ? b3_staticBody : b3_dynamicBody;
			BodyDef.userData = UserData;
			BodyDef.position = Convert::Position(Body.Location);
			BodyDef.rotation = Convert::Rotation(Body.Rotation.GetNormalized());
			BodyDef.linearVelocity = Convert::Vector(Body.GetStartLinearVelocity());
			if (!Body.bStartAsleep)
			{
				BodyDef.angularVelocity = Convert::AngularVelocity(Body.AngularVelocity);
			}
			BodyDef.motionLocks.linearX = Body.LockedPosition.X;
			BodyDef.motionLocks.linearY = Body.LockedPosition.Y;
			BodyDef.motionLocks.linearZ = Body.LockedPosition.Z;
			BodyDef.motionLocks.angularX = Body.LockedRotation.X;
			BodyDef.motionLocks.angularY = Body.LockedRotation.Y;
			BodyDef.motionLocks.angularZ = Body.LockedRotation.Z;
			BodyDef.gravityScale = LimitToFloat(Body.GravityScale, -MaxValue);
			BodyDef.linearDamping = LimitToFloat(InSettings.LinearDamping, 0);
			BodyDef.angularDamping = LimitToFloat(InSettings.AngularDamping, 0);
			BodyDef.sleepThreshold = LimitToFloat(InSettings.RestSpeed * Convert::ToMeters, 0);

			b3ShapeDef ShapeDef = b3DefaultShapeDef();
			ShapeDef.density = LimitToFloat(Body.Density, MinDensity);
			ShapeDef.baseMaterial.friction = LimitToFloat(Body.Friction, 0);
			ShapeDef.baseMaterial.restitution = static_cast<float>(FMath::Clamp(Body.Restitution, 0.0, 1.0));
			ShapeDef.baseMaterial.rollingResistance = LimitToFloat(Body.RollingResistance, 0);
			ShapeDef.enableContactEvents = InSettings.bTrackContacts;
			ShapeDef.enableHitEvents = TracksImpacts(InSettings);

			const b3BodyId BodyId = b3CreateBody(WorldId, &BodyDef);
			FBodySink Sink(BodyId, ShapeDef);
			if (Body.Geometry && FGeometry::HasVolume(Body.Scale))
			{
				Body.Geometry->AddTo(Sink, Body.Scale);
			}

			// Box3D can refuse an extreme hull. Without a shape, the body would fall through everything.
			if (b3Body_GetShapeCount(BodyId) == 0)
			{
				AddBounds(Sink, Body);
			}

			if (!IsWithinReach(BodyId))
			{
				b3DestroyBody(BodyId);
				return b3_nullBodyId;
			}
			return BodyId;
		}

		/** What is followed during the simulation, kept apart from the bodies so that cancelling leaves them alone. */
		struct FTracked
		{
			FBody* Body = nullptr;

			/** Where the body is in the groups. */
			int32 GroupIndex = 0;
			int32 BodyIndex = 0;

			/** Null until the body is in the world, and for good if Box3D cannot simulate it. */
			b3BodyId Id = b3_nullBodyId;

			/** Null unless trajectories are recorded. */
			TArray<FTrajectorySample>* Trajectory = nullptr;

			double SettleTime = -1;
			double MaxImpactSpeed = 0;

			/** Since the last time the trajectory was sampled. */
			double RecentImpactSpeed = 0;

			/** Steps that ended at a speed Box3D does not allow. */
			int32 NumRunawaySteps = 0;

			bool bBlewUp = false;
			bool bMoved = false;
			bool bTouchedCollider = false;
			bool bTouchedBody = false;
		};

		FTracked* GetTracked(const b3BodyId BodyId)
		{
			return static_cast<FTracked*>(b3Body_GetUserData(BodyId));
		}

		void TrackContacts(const b3WorldId WorldId)
		{
			const b3ContactEvents Events = b3World_GetContactEvents(WorldId);

			for (int32 i = 0; i < Events.beginCount; i++)
			{
				// Only colliders have no tracking data, and two colliders never touch.
				FTracked* A = GetTracked(b3Shape_GetBody(Events.beginEvents[i].shapeIdA));
				FTracked* B = GetTracked(b3Shape_GetBody(Events.beginEvents[i].shapeIdB));
				if (A)
				{
					(B ? A->bTouchedBody : A->bTouchedCollider) = true;
				}
				if (B)
				{
					(A ? B->bTouchedBody : B->bTouchedCollider) = true;
				}
			}

			for (int32 i = 0; i < Events.hitCount; i++)
			{
				const b3ContactHitEvent& Hit = Events.hitEvents[i];
				for (const b3ShapeId ShapeId : {Hit.shapeIdA, Hit.shapeIdB})
				{
					if (FTracked* Tracked = GetTracked(b3Shape_GetBody(ShapeId)))
					{
						const double Speed = Hit.approachSpeed * Convert::ToCentimeters;
						Tracked->MaxImpactSpeed = FMath::Max(Tracked->MaxImpactSpeed, Speed);
						Tracked->RecentImpactSpeed = FMath::Max(Tracked->RecentImpactSpeed, Speed);
					}
				}
			}
		}

		void TrackSettling(const b3WorldId WorldId, const double Time)
		{
			const b3BodyEvents Events = b3World_GetBodyEvents(WorldId);
			for (int32 i = 0; i < Events.moveCount; i++)
			{
				FTracked* Tracked = static_cast<FTracked*>(Events.moveEvents[i].userData);
				Tracked->bMoved = true;
				if (Events.moveEvents[i].fellAsleep)
				{
					Tracked->SettleTime = Time;
				}
			}
		}

		/** Samples where bodies went during the last step. Once its contacts are tracked. */
		void RecordTrajectories(const b3WorldId WorldId, const double Spacing, const double StartTime, const double EndTime)
		{
			const b3BodyEvents Events = b3World_GetBodyEvents(WorldId);
			for (int32 i = 0; i < Events.moveCount; i++)
			{
				const b3BodyMoveEvent& Move = Events.moveEvents[i];
				FTracked& Tracked = *static_cast<FTracked*>(Move.userData);
				TArray<FTrajectorySample>& Samples = *Tracked.Trajectory;

				if (Samples.IsEmpty())
				{
					const FBody& Body = *Tracked.Body;
					Samples.Add({StartTime, Body.Location, Body.Rotation, Body.GetStartLinearVelocity().Size()});
				}

				const FVector Location = Convert::Position(Move.transform.p);
				const double Distance = FVector::Dist(Samples.Last().Location, Location);
				const double ImpactSpeed = Tracked.RecentImpactSpeed;
				if (Distance >= FMath::Max(Spacing, MinSampleDistance) || (ImpactSpeed > 0 && Distance >= MinSampleDistance))
				{
					const double Speed = Convert::Vector(b3Body_GetLinearVelocity(Move.bodyId)).Size();
					Samples.Add({EndTime, Location, Convert::Rotation(Move.transform.q), Speed, ImpactSpeed});
				}
				else if (ImpactSpeed > 0)
				{
					Samples.Last().ImpactSpeed = FMath::Max(Samples.Last().ImpactSpeed, ImpactSpeed);
				}
				Tracked.RecentImpactSpeed = 0;
			}
		}

		/** Ends every trajectory exactly where its body is. Once the results are in the bodies. */
		void FinishTrajectories(const TArray<FTracked>& Tracked, const double EndTime)
		{
			for (const FTracked& Result : Tracked)
			{
				const FBody& Body = *Result.Body;
				TArray<FTrajectorySample>& Samples = *Result.Trajectory;
				if (Samples.IsEmpty())
				{
					continue;
				}
				if (!Body.HasResult())
				{
					Samples.Reset();
					continue;
				}

				const double Speed = Body.EndLinearVelocity.Size();
				if (FVector::Dist(Samples.Last().Location, Body.Location) >= MinSampleDistance)
				{
					Samples.Add({Body.bSettled ? Body.SettleTime : EndTime, Body.Location, Body.Rotation, Speed});
				}
				else if (Samples.Num() > 1)
				{
					// It has been here since then, so the time stays.
					FTrajectorySample& Last = Samples.Last();
					Last.Location = Body.Location;
					Last.Rotation = Body.Rotation;
					Last.Speed = Speed;
				}
			}
		}

		/** Applies a push field. */
		class FPusher
		{
		public:
			FPusher(const IPushField& InField, const TArray<FTracked>& InTracked, const int32 InNumWorkers)
				: Field(InField), Tracked(InTracked), bParallel(InNumWorkers > 1)
			{
				Forces.SetNumUninitialized(Tracked.Num());
			}

			/** Reads the field where bodies are now. */
			void Update()
			{
				ParallelFor(
					TEXT("PCGExBox3D::Push"), Tracked.Num(), MinPushBatch,
					[this](const int32 i) { Forces[i] = GetForce(Tracked[i]); },
					bParallel ? EParallelForFlags::None : EParallelForFlags::ForceSingleThread);
			}

			/** Box3D forgets forces after each step. */
			void Apply() const
			{
				for (int32 i = 0; i < Tracked.Num(); i++)
				{
					if (b3LengthSquared(Forces[i]) > 0)
					{
						b3Body_ApplyForceToCenter(Tracked[i].Id, Forces[i], /*wake=*/false);
					}
				}
			}

		private:
			// Fewer are not worth another thread.
			static constexpr int32 MinPushBatch = 64;

			const IPushField& Field;
			const TArray<FTracked>& Tracked;
			const bool bParallel;
			TArray<b3Vec3> Forces;

			b3Vec3 GetForce(const FTracked& InTracked) const
			{
				if (InTracked.Body->bFixed || B3_IS_NULL(InTracked.Id) || !b3Body_IsAwake(InTracked.Id))
				{
					return b3Vec3_zero;
				}

				const b3WorldTransform Transform = b3Body_GetTransform(InTracked.Id);
				const FVector Acceleration = Field.GetAcceleration(
					InTracked.GroupIndex, InTracked.BodyIndex,
					FTransform(Convert::Rotation(Transform.q), Convert::Position(Transform.p), InTracked.Body->Scale));

				const b3Vec3 Force = b3MulSV(b3Body_GetMass(InTracked.Id), Convert::Vector(Acceleration));
				return b3IsValidVec3(Force) ? Force : b3Vec3_zero;
			}
		};

		void SetupLink(b3JointDef& Def, const FLink& InLink, const b3BodyId A, const b3BodyId B)
		{
			Def.bodyIdA = A;
			Def.bodyIdB = B;
			Def.localFrameA.p = Convert::Vector(InLink.AnchorA);
			Def.localFrameB.p = Convert::Vector(InLink.AnchorB);
			Def.collideConnected = InLink.bCollide;
			// Box3D lowers this to a quarter of the sub step rate, so more sub steps make links stretch less.
			Def.constraintHertz = MaxLinkStiffness;
		}

		b3JointId AddBall(const b3WorldId WorldId, const FLink& InLink, const FTracked& A, const FTracked& B)
		{
			b3SphericalJointDef Def = b3DefaultSphericalJointDef();
			SetupLink(Def.base, InLink, A.Id, B.Id);

			// Bending and twisting are measured from the Z axis of the joint: put it along the link.
			const FVector Axis = (B.Body->Location - A.Body->Location).GetSafeNormal(UE_SMALL_NUMBER, FVector::UpVector);
			const FQuat Frame = FQuat::FindBetweenNormals(FVector::UpVector, Axis);
			Def.base.localFrameA.q = Convert::Rotation((A.Body->Rotation.GetNormalized().Inverse() * Frame).GetNormalized());
			Def.base.localFrameB.q = Convert::Rotation((B.Body->Rotation.GetNormalized().Inverse() * Frame).GetNormalized());

			Def.enableTwistLimit = InLink.MaxTwist < 180;
			Def.upperTwistAngle = static_cast<float>(FMath::DegreesToRadians(FMath::Clamp(InLink.MaxTwist, 0.0, MaxBallTwist)));
			Def.lowerTwistAngle = -Def.upperTwistAngle;

			// Box3D's twist limit is undefined when the bodies are folded back on each other.
			Def.enableConeLimit = InLink.MaxBend < 90 || Def.enableTwistLimit;
			Def.coneAngle = static_cast<float>(FMath::DegreesToRadians(FMath::Clamp(InLink.MaxBend, 0.0, 90.0)));

			return b3CreateSphericalJoint(WorldId, &Def);
		}

		b3JointId AddLink(const b3WorldId WorldId, const FLink& InLink, const FTracked& A, const FTracked& B)
		{
			if (InLink.Type == ELinkType::Ball)
			{
				return AddBall(WorldId, InLink, A, B);
			}
			if (InLink.Type != ELinkType::Spring && InLink.Length < MinPullLength)
			{
				b3SphericalJointDef Def = b3DefaultSphericalJointDef();
				SetupLink(Def.base, InLink, A.Id, B.Id);
				return b3CreateSphericalJoint(WorldId, &Def);
			}

			b3DistanceJointDef Def = b3DefaultDistanceJointDef();
			SetupLink(Def.base, InLink, A.Id, B.Id);
			Def.length = static_cast<float>(FMath::Clamp(InLink.Length, MinLinkLength, MaxValue) * Convert::ToMeters);

			switch (InLink.Type)
			{
			case ELinkType::Rod:
				break;

			case ELinkType::Spring:
				Def.enableSpring = true;
				Def.hertz = LimitToFloat(InLink.Stiffness, 0);
				Def.dampingRatio = LimitToFloat(InLink.Damping, 0);
				break;

			default:
				ensureMsgf(false, TEXT("Unknown Box3D link, using a rope."));
				[[fallthrough]];
			case ELinkType::Rope:
				// Box3D ignores the limits of a joint that is not a spring. This one has no strength of its own.
				Def.enableSpring = true;
				Def.hertz = 0;
				Def.enableLimit = true;
				Def.minLength = 0;
				Def.maxLength = Def.length;
				break;
			}

			return b3CreateDistanceJoint(WorldId, &Def);
		}

		/** Which tracked bodies hold together. */
		class FBodySets
		{
		public:
			explicit FBodySets(const int32 InNum)
			{
				Parents.SetNumUninitialized(InNum);
				for (int32 i = 0; i < InNum; i++)
				{
					Parents[i] = i;
				}
			}

			/** The same for every body of a set. */
			int32 Find(int32 Index)
			{
				while (Parents[Index] != Index)
				{
					Parents[Index] = Parents[Parents[Index]];
					Index = Parents[Index];
				}
				return Index;
			}

			void Join(const int32 A, const int32 B) { Parents[Find(A)] = Find(B); }

		private:
			TArray<int32> Parents;
		};

		struct FTrackedLink
		{
			FLink* Link = nullptr;

			/** In Tracked. */
			int32 A = INDEX_NONE;
			int32 B = INDEX_NONE;

			b3JointId Id = b3_nullJointId;
			bool bAdded = false;
			bool bBroken = false;

			/** Of the sub steps since the last EndStep. */
			double SumForce = 0;
			double PeakForce = 0;
		};

		/** The links of every group whose two bodies are simulated. */
		class FLinker
		{
		public:
			FLinker(const TArray<FGroup>& InGroups, const TArray<FTracked>& InTracked)
				: Groups(InGroups), Tracked(InTracked)
			{
				// Bodies are tracked in the order of the groups.
				int32 FirstTracked = 0;
				for (int32 GroupIndex = 0; GroupIndex < Groups.Num(); GroupIndex++)
				{
					const FGroup& Group = Groups[GroupIndex];

					// In Tracked, for each body of the group.
					TArray<int32> Indices;
					if (!Group.Links.IsEmpty())
					{
						Indices.Init(INDEX_NONE, Group.Bodies.Num());
					}
					for (; FirstTracked < Tracked.Num() && Tracked[FirstTracked].GroupIndex == GroupIndex; FirstTracked++)
					{
						if (!Indices.IsEmpty())
						{
							Indices[Tracked[FirstTracked].BodyIndex] = FirstTracked;
						}
					}

					for (FLink& Link : Group.Links)
					{
						if (Link.IsValid(Group.Bodies.Num()) && Indices[Link.A] != INDEX_NONE && Indices[Link.B] != INDEX_NONE)
						{
							Links.Add({&Link, Indices[Link.A], Indices[Link.B]});
						}
					}
				}
			}

			/** Adds the links whose two bodies are in the world, once each. */
			void Add(const b3WorldId WorldId)
			{
				for (FTrackedLink& Entry : Links)
				{
					const FTracked& A = Tracked[Entry.A];
					const FTracked& B = Tracked[Entry.B];
					if (!Entry.bAdded && B3_IS_NON_NULL(A.Id) && B3_IS_NON_NULL(B.Id))
					{
						Entry.bAdded = true;
						if (!(A.Body->bFixed && B.Body->bFixed))
						{
							Entry.Id = AddLink(WorldId, *Entry.Link, A, B);
						}
					}
				}
			}

			bool CanBreak() const
			{
				return Links.ContainsByPredicate([](const FTrackedLink& Entry) { return Entry.Link->MaxForce > 0; });
			}

			bool IsEmpty() const { return Links.IsEmpty(); }

			/** Joins the bodies that links hold together. Fixed bodies hold others without joining them. */
			void Join(FBodySets& Sets) const
			{
				for (const FTrackedLink& Entry : Links)
				{
					if (B3_IS_NON_NULL(Entry.Id) && !Tracked[Entry.A].Body->bFixed && !Tracked[Entry.B].Body->bFixed)
					{
						Sets.Join(Entry.A, Entry.B);
					}
				}
			}

			/** Forgets the links of the bodies that blew up, whose joints go with them. */
			void RemoveBlownUp()
			{
				for (FTrackedLink& Entry : Links)
				{
					if (Tracked[Entry.A].bBlewUp || Tracked[Entry.B].bBlewUp)
					{
						Entry.Id = b3_nullJointId;
						Entry.bBroken = false;
						Entry.SumForce = Entry.PeakForce = 0;
					}
				}
			}

			/** Call after each sub step. */
			void AddForces()
			{
				for (FTrackedLink& Entry : Links)
				{
					if (B3_IS_NON_NULL(Entry.Id))
					{
						Entry.SumForce += b3Length(b3Joint_GetConstraintForce(Entry.Id));
					}
				}
			}

			/** Breaks the links that had to hold too much during the last step. */
			void EndStep(const int32 NumSubSteps)
			{
				for (FTrackedLink& Entry : Links)
				{
					if (B3_IS_NULL(Entry.Id))
					{
						continue;
					}

					const double Force = Entry.SumForce / NumSubSteps;
					Entry.SumForce = 0;
					Entry.PeakForce = FMath::Max(Entry.PeakForce, Force);

					if (Entry.Link->MaxForce > 0 && Force > Entry.Link->MaxForce)
					{
						Entry.bBroken = true;
						b3DestroyJoint(Entry.Id, /*wakeAttached=*/true);
						Entry.Id = b3_nullJointId;
					}
				}
			}

			/** Writes the results into the links. */
			void Finish() const
			{
				for (const FGroup& Group : Groups)
				{
					for (FLink& Link : Group.Links)
					{
						Link.bBroken = false;
						Link.PeakForce = 0;
					}
				}
				for (const FTrackedLink& Entry : Links)
				{
					Entry.Link->bBroken = Entry.bBroken;
					Entry.Link->PeakForce = Entry.PeakForce;
				}
			}

		private:
			const TArray<FGroup>& Groups;
			const TArray<FTracked>& Tracked;
			TArray<FTrackedLink> Links;
		};

		/**
		 * Takes out what blows up, with everything that links hold to it. Links under too much tension can throw bodies around faster
		 * and faster: their speeds then stop being numbers, and Box3D soon never returns from a step. Call after each step.
		 */
		void TakeOutBlownUp(const b3WorldId WorldId, const float MaxSpeed, TArray<FTracked>& Tracked, FLinker& Linker)
		{
			// Can still calm down by itself for that long.
			constexpr int32 MaxRunawaySteps = 10;

			bool bAny = false;
			const b3BodyEvents Events = b3World_GetBodyEvents(WorldId);
			for (int32 i = 0; i < Events.moveCount; i++)
			{
				const b3BodyMoveEvent& Move = Events.moveEvents[i];
				const b3Vec3 Speed = b3Body_GetLinearVelocity(Move.bodyId);

				const bool bValid = b3IsValidVec3(Speed) && b3IsValidVec3(b3Body_GetAngularVelocity(Move.bodyId)) && b3IsValidPosition(Move.transform.p);
				if (bValid && b3LengthSquared(Speed) <= MaxSpeed * MaxSpeed)
				{
					continue;
				}

				FTracked& Body = *static_cast<FTracked*>(Move.userData);
				Body.NumRunawaySteps++;
				Body.bBlewUp = !bValid || Body.NumRunawaySteps >= MaxRunawaySteps;
				bAny |= Body.bBlewUp;
			}

			if (!bAny)
			{
				return;
			}

			FBodySets Sets(Tracked.Num());
			Linker.Join(Sets);

			TSet<int32> BlownUp;
			for (int32 i = 0; i < Tracked.Num(); i++)
			{
				if (Tracked[i].bBlewUp)
				{
					BlownUp.Add(Sets.Find(i));
				}
			}
			for (int32 i = 0; i < Tracked.Num(); i++)
			{
				if (B3_IS_NON_NULL(Tracked[i].Id) && BlownUp.Contains(Sets.Find(i)))
				{
					Tracked[i].bBlewUp = true;
					b3DestroyBody(Tracked[i].Id);
					Tracked[i].Id = b3_nullBodyId;
				}
			}
			Linker.RemoveBlownUp();
		}

		/**
		 * Puts to rest the bodies that do not go anywhere, even if they shake or a few of them still move. Box3D looks at the speed of
		 * each one at every step instead, so a single one keeps everything it touches or is linked to awake.
		 */
		class FRestFinder
		{
		public:
			/** InStepsPerSecond is how often Update is called. */
			FRestFinder(const TArray<FTracked>& InTracked, const FLinker& InLinker, const double InRestSpeed, const double InMaxRestless, const int32 InStepsPerSecond)
				: Tracked(InTracked)
				, Linker(InLinker)
				, MaxDistance(InRestSpeed * Period * Convert::ToMeters)
				, MaxRestless(InMaxRestless)
				, PeriodSteps(FMath::Max(FMath::CeilToInt32(InStepsPerSecond * Period), 1))
				, CheckSteps(FMath::Max(PeriodSteps / 2, 1))
			{
				States.SetNum(Tracked.Num());
				for (int32 i = 0; i < Tracked.Num(); i++)
				{
					const FBody& Body = *Tracked[i].Body;
					States[i].Radius = (Body.Center.Size() + Body.HalfSize.Size()) * Convert::ToMeters;
				}
			}

			/** Call after each step, before its body events are read: they also tell who was put to rest. */
			void Update(const b3WorldId WorldId)
			{
				Step++;

				const b3BodyEvents Events = b3World_GetBodyEvents(WorldId);
				for (int32 i = 0; i < Events.moveCount; i++)
				{
					const b3BodyMoveEvent& Move = Events.moveEvents[i];
					FState& State = States[static_cast<int32>(static_cast<const FTracked*>(Move.userData) - Tracked.GetData())];

					const bool bWasAsleep = State.LastSeen != Step - 1;
					State.Near.Update(Move.transform, State.Radius, bWasAsleep ? -1 : MaxDistance, Step);
					State.Far.Update(Move.transform, State.Radius, bWasAsleep ? -1 : MaxDistance * MaxRestlessSpeed, Step);
					State.LastSeen = Step;
				}

				if (Step % CheckSteps == 0)
				{
					PutToRest();
				}
			}

		private:
			/** Seconds. As long as Box3D waits before it puts slow bodies to sleep. */
			static constexpr double Period = 0.5;

			/** Times the rest speed. What goes further than that still falls or slides, and keeps all the others awake. */
			static constexpr double MaxRestlessSpeed = 20;

			struct FReference
			{
				/** Where the body was when it last went too far from its previous place. */
				b3WorldTransform Place;
				int64 LastMoved = 0;

				void Update(const b3WorldTransform& Transform, const double Radius, const double InMaxDistance, const int64 InStep)
				{
					if (InMaxDistance < 0 || GetDistance(Place, Transform, Radius) > InMaxDistance)
					{
						Place = Transform;
						LastMoved = InStep;
					}
				}
			};

			struct FState
			{
				FReference Near;
				FReference Far;

				/** The last step that moved the body at all. */
				int64 LastSeen = -1;

				/** How far from its location the body can reach, in meters. */
				double Radius = 0;
			};

			const TArray<FTracked>& Tracked;
			const FLinker& Linker;
			const double MaxDistance;
			const double MaxRestless;
			const int32 PeriodSteps;
			const int32 CheckSteps;

			TArray<FState> States;
			int64 Step = 0;

			/** How far the farthest point of the body went, in meters. */
			static double GetDistance(const b3WorldTransform& From, const b3WorldTransform& To, const double Radius)
			{
				const b3Quat Turn = b3MulQuat(b3Conjugate(From.q), To.q);
				return b3Length(b3SubPos(To.p, From.p)) + 2.0 * b3Length(Turn.v) * Radius;
			}

			bool IsAwake(const int32 Index) const { return States[Index].LastSeen == Step && B3_IS_NON_NULL(Tracked[Index].Id) && b3Body_IsAwake(Tracked[Index].Id); }
			bool IsCalm(const int32 Index) const { return Step - States[Index].Near.LastMoved >= PeriodSteps; }
			bool IsOnItsWay(const int32 Index) const { return Step - States[Index].Far.LastMoved < PeriodSteps; }

			/** Box3D puts whole islands to sleep: bodies that touch or are linked. */
			void PutToRest() const
			{
				TArray<int32> Awake;
				bool bAnyCalm = false;
				for (int32 i = 0; i < Tracked.Num(); i++)
				{
					if (IsAwake(i))
					{
						Awake.Add(i);
						bAnyCalm |= IsCalm(i);
					}
				}
				if (!bAnyCalm)
				{
					return;
				}

				FBodySets Islands(Tracked.Num());
				Linker.Join(Islands);

				TArray<b3ContactData> Contacts;
				for (const int32 i : Awake)
				{
					Contacts.SetNum(b3Body_GetContactCapacity(Tracked[i].Id), EAllowShrinking::No);
					const int32 Num = Contacts.IsEmpty() ? 0 : b3Body_GetContactData(Tracked[i].Id, Contacts.GetData(), Contacts.Num());
					for (int32 c = 0; c < Num; c++)
					{
						for (const b3ShapeId ShapeId : {Contacts[c].shapeIdA, Contacts[c].shapeIdB})
						{
							const FTracked* Other = GetTracked(b3Shape_GetBody(ShapeId));
							if (Other && !Other->Body->bFixed)
							{
								Islands.Join(i, static_cast<int32>(Other - Tracked.GetData()));
							}
						}
					}
				}

				struct FIsland
				{
					int32 Num = 0;
					int32 NumRestless = 0;
					bool bOnItsWay = false;
				};
				TMap<int32, FIsland> Counts;
				for (const int32 i : Awake)
				{
					FIsland& Island = Counts.FindOrAdd(Islands.Find(i));
					Island.Num++;
					Island.NumRestless += !IsCalm(i);
					Island.bOnItsWay |= IsOnItsWay(i);
				}
				for (const int32 i : Awake)
				{
					// The first body of an island takes the others with it.
					const FIsland& Island = Counts[Islands.Find(i)];
					if (!Island.bOnItsWay && Island.NumRestless <= Island.Num * MaxRestless && b3Body_IsAwake(Tracked[i].Id))
					{
						b3Body_SetAwake(Tracked[i].Id, false);
					}
				}
			}
		};

		/** Grows the damping once the fall is over: more damping during it would change where bodies land. */
		class FDampingGrower
		{
		public:
			FDampingGrower(const TArray<FTracked>& InTracked, const FSimulationSettings& InSettings)
				: Tracked(InTracked)
				, Settings(InSettings)
				, StepsPerSecond(FMath::Max(InSettings.StepsPerSecond, 1))
				, Interval(FMath::Max(StepsPerSecond / 10, 1))
			{
			}

			/** Call before each step. */
			void Update(const b3WorldId WorldId, const int64 Step)
			{
				if (bDone)
				{
					return;
				}
				if (StartStep < 0)
				{
					StartStep = IsFallOver(WorldId) ? Step : -1;
				}
				else if ((Step - StartStep) % Interval == 0)
				{
					Grow(static_cast<double>(Step - StartStep) / StepsPerSecond);
				}
			}

		private:
			const TArray<FTracked>& Tracked;
			const FSimulationSettings& Settings;
			const int32 StepsPerSecond;
			const int32 Interval;

			double Peak = 0;
			int64 StartStep = -1;
			bool bDone = false;

			/** Once little is left of the most that bodies ever moved together. */
			bool IsFallOver(const b3WorldId WorldId)
			{
				constexpr double MaxLeft = 0.03;

				double Energy = 0;
				const b3BodyEvents Events = b3World_GetBodyEvents(WorldId);
				for (int32 i = 0; i < Events.moveCount; i++)
				{
					Energy += b3LengthSquared(b3Body_GetLinearVelocity(Events.moveEvents[i].bodyId));
				}
				Peak = FMath::Max(Peak, Energy);
				return Energy < Peak * MaxLeft;
			}

			void Grow(const double Time)
			{
				const double Growth = Settings.DampingGrowth * Time;
				auto Add = [Growth](const double Damping)
				{
					return LimitToFloat(FMath::Max(Damping, FMath::Min(Damping + Growth, FSimulationSettings::MaxGrownDamping)), 0);
				};
				const float Linear = Add(Settings.LinearDamping);
				const float Angular = Add(Settings.AngularDamping);

				for (const FTracked& Body : Tracked)
				{
					if (!Body.Body->bFixed && B3_IS_NON_NULL(Body.Id))
					{
						b3Body_SetLinearDamping(Body.Id, Linear);
						b3Body_SetAngularDamping(Body.Id, Angular);
					}
				}
				bDone = FMath::Min(Settings.LinearDamping, Settings.AngularDamping) + Growth >= FSimulationSettings::MaxGrownDamping;
			}
		};

		bool StartsAtRest(const FBody& Body)
		{
			return Body.bFixed || Body.bStartAsleep;
		}

		/**
		 * Adds the bodies that are fixed or start asleep. Box3D can create bodies asleep, but such bodies know nothing of each
		 * other: they are added awake instead, and put to sleep once in contact, so that they wake up together and know what they
		 * rest on.
		 */
		void AddBodiesAtRest(FWorld& World, TArray<FTracked>& Tracked, FLinker& Linker, const FSimulationSettings& InSettings)
		{
			bool bAnyAsleep = false;
			for (FTracked& Body : Tracked)
			{
				if (StartsAtRest(*Body.Body))
				{
					Body.Id = AddBody(World.GetId(), *Body.Body, InSettings, &Body);
					Body.SettleTime = 0;
					bAnyAsleep |= !Body.Body->bFixed && B3_IS_NON_NULL(Body.Id);
				}
			}

			if (!bAnyAsleep)
			{
				return;
			}

			Linker.Add(World.GetId());

			// Without any time to spend, a step finds the contacts and moves nothing.
			World.Step(0, 1);
			TrackContacts(World.GetId());

			for (const FTracked& Body : Tracked)
			{
				if (Body.Body->bStartAsleep && !Body.Body->bFixed && B3_IS_NON_NULL(Body.Id))
				{
					b3Body_SetAwake(Body.Id, false);
				}
			}
		}

		void FindSupport(const FTracked& Tracked, const b3Vec3 WorldUp, TArray<b3ContactData>& Scratch)
		{
			// What falls upward rests on ceilings, and what does not fall is held by anything.
			const b3Vec3 Up = b3MulSV(static_cast<float>(FMath::Sign(Tracked.Body->GravityScale)), WorldUp);

			Scratch.SetNum(b3Body_GetContactCapacity(Tracked.Id), EAllowShrinking::No);
			const int32 Num = Scratch.IsEmpty() ? 0 : b3Body_GetContactData(Tracked.Id, Scratch.GetData(), Scratch.Num());

			for (int32 i = 0; i < Num; i++)
			{
				const b3BodyId BodyA = b3Shape_GetBody(Scratch[i].shapeIdA);
				const bool bIsA = B3_ID_EQUALS(BodyA, Tracked.Id);
				const b3BodyId Other = bIsA ? b3Shape_GetBody(Scratch[i].shapeIdB) : BodyA;

				for (int32 m = 0; m < Scratch[i].manifoldCount; m++)
				{
					// Normals go from A to B, so they push B away.
					const float Support = b3Dot(Scratch[i].manifolds[m].normal, Up) * (bIsA ? -1.0f : 1.0f);
					if (b3LengthSquared(Up) == 0.0f || Support > MinSupport)
					{
						(GetTracked(Other) ? Tracked.Body->bRestsOnBody : Tracked.Body->bRestsOnCollider) = true;
						break;
					}
				}
			}
		}
	}

	int32 GetBestNumWorkers(const int32 InNumBodies, const int32 InTotalBodies)
	{
		// From PCGEx.Performance.Box3D.Workers on 16 cores: sharing costs more than it saves below 50 bodies, 4 workers are best
		// up to a few hundred, 8 at 1000, and 16 still help at 4000.
		constexpr int32 MinBodies = 50;
		constexpr int32 MinWorkers = 4;
		constexpr int32 MaxWorkers = 16;
		constexpr int32 BodiesPerWorker = 125;

		if (InNumBodies < MinBodies)
		{
			return 1;
		}

		// The thread that runs the simulation is one of Unreal's workers.
		const double Available = FMath::Max(static_cast<int32>(LowLevelTasks::FScheduler::Get().GetNumWorkers()), 1);
		const double Share = static_cast<double>(InNumBodies) / FMath::Max(InTotalBodies, InNumBodies);
		const int32 Budget = FMath::Max(FMath::RoundToInt32(Available * Share), 1);

		return FMath::Min(FMath::Clamp(InNumBodies / BodiesPerWorker, MinWorkers, MaxWorkers), Budget);
	}

#pragma region Bodies

	bool FBody::IsValid() const
	{
		using namespace Simulation;
		return FPlacedCollision::IsValid()
			&& IsWithinReach(LinearVelocity) && IsWithinReach(AngularVelocity)
			&& FMath::IsFinite(Density) && FMath::IsFinite(Friction) && FMath::IsFinite(Restitution)
			&& FMath::IsFinite(RollingResistance) && FMath::IsFinite(GravityScale);
	}

	FVector FBody::GetStartLinearVelocity() const
	{
		return bStartAsleep
			? FVector::ZeroVector
			: FVector(LockedPosition.X ? 0 : LinearVelocity.X, LockedPosition.Y ? 0 : LinearVelocity.Y, LockedPosition.Z ? 0 : LinearVelocity.Z);
	}

	bool FLink::IsValid(const int32 InNumBodies) const
	{
		return A >= 0 && A < InNumBodies && B >= 0 && B < InNumBodies && A != B && !AnchorA.ContainsNaN() && !AnchorB.ContainsNaN()
			&& FMath::IsFinite(Length) && FMath::IsFinite(Stiffness) && FMath::IsFinite(Damping)
			&& FMath::IsFinite(MaxBend) && FMath::IsFinite(MaxTwist) && FMath::IsFinite(MaxForce);
	}

	void FLink::AttachToBounds(const TConstArrayView<FBody> InBodies)
	{
		const FBody& BodyA = InBodies[A];
		const FBody& BodyB = InBodies[B];
		const FVector Line = BodyB.Location - BodyA.Location;
		const double Distance = Line.Size();
		if (Distance < UE_KINDA_SMALL_NUMBER)
		{
			return;
		}
		const FVector Direction = Line / Distance;

		// How far along the line a body goes. 0 if its location is outside of its own bounds.
		auto GetReach = [Distance](const FBody& Body, const FVector& InDirection)
		{
			const FVector Local = Body.Rotation.GetNormalized().UnrotateVector(InDirection);
			double Reach = Distance;
			for (int32 Axis = 0; Axis < 3; Axis++)
			{
				if (FMath::Abs(Body.Center[Axis]) > Body.HalfSize[Axis])
				{
					return 0.0;
				}
				if (FMath::Abs(Local[Axis]) > UE_SMALL_NUMBER)
				{
					Reach = FMath::Min(Reach, (Body.HalfSize[Axis] + FMath::Sign(Local[Axis]) * Body.Center[Axis]) / FMath::Abs(Local[Axis]));
				}
			}
			return Reach;
		};

		double FromA = GetReach(BodyA, Direction);
		double ToB = Distance - GetReach(BodyB, -Direction);
		if (FromA > ToB || Type == ELinkType::Ball)
		{
			FromA = ToB = (FromA + ToB) * 0.5;
		}

		AnchorA = BodyA.Rotation.GetNormalized().UnrotateVector(Direction * FromA);
		AnchorB = BodyB.Rotation.GetNormalized().UnrotateVector(Direction * (ToB - Distance));
	}

	double FLink::GetAnchorDistance(const TConstArrayView<FBody> InBodies) const
	{
		auto GetLocation = [](const FBody& Body, const FVector& Anchor) { return Body.Location + Body.Rotation.GetNormalized().RotateVector(Anchor); };
		return FVector::Dist(GetLocation(InBodies[A], AnchorA), GetLocation(InBodies[B], AnchorB));
	}

#pragma endregion

	bool Simulate(FSimulation& InOutSimulation)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::Simulate);

		using namespace Simulation;

		const FSimulationSettings& Settings = InOutSimulation.Settings;
		TArray<FGroup>& Groups = InOutSimulation.Groups;
		auto IsCancelled = [&InOutSimulation] { return InOutSimulation.IsCancelled && InOutSimulation.IsCancelled(); };

		TArray<FTracked> Tracked;
		for (int32 GroupIndex = 0; GroupIndex < Groups.Num(); GroupIndex++)
		{
			FGroup& Group = Groups[GroupIndex];
			Group.Trajectories.Reset();
			if (Settings.TrajectorySpacing)
			{
				Group.Trajectories.SetNum(Group.Bodies.Num());
			}

			Tracked.Reserve(Tracked.Num() + Group.Bodies.Num());
			for (int32 BodyIndex = 0; BodyIndex < Group.Bodies.Num(); BodyIndex++)
			{
				if (Group.Bodies[BodyIndex].IsSimulated())
				{
					FTracked& Body = Tracked.AddDefaulted_GetRef();
					Body.Body = &Group.Bodies[BodyIndex];
					Body.GroupIndex = GroupIndex;
					Body.BodyIndex = BodyIndex;
					Body.Trajectory = Settings.TrajectorySpacing ? &Group.Trajectories[BodyIndex] : nullptr;
				}
			}
		}

		InOutSimulation.Duration = 0;
		if (Tracked.IsEmpty())
		{
			return true;
		}

		b3WorldDef Def = b3DefaultWorldDef();
		Def.gravity = Convert::Vector(Settings.Gravity.BoundToCube(MaxValue));
		Def.hitEventThreshold = static_cast<float>(MinImpactSpeed * Convert::ToMeters);
		Def.workerCount = FMath::Clamp(Settings.NumWorkers, 1, B3_MAX_WORKERS);
		Def.capacity.dynamicBodyCount = Def.capacity.dynamicShapeCount = Tracked.Num();
		Def.capacity.staticBodyCount = Def.capacity.staticShapeCount = InOutSimulation.Colliders ? InOutSimulation.Colliders->GetNumBodies() : 0;

		FWorld World(Def, IsCancelled);
		if (!World.IsValid())
		{
			return false;
		}

		if (InOutSimulation.Colliders)
		{
			InOutSimulation.Colliders->AddTo(World.GetId());
		}

		// Tracked must not grow from here: the bodies point into it.
		FLinker Linker(Groups, Tracked);
		AddBodiesAtRest(World, Tracked, Linker, Settings);
		for (FTracked& Body : Tracked)
		{
			if (!StartsAtRest(*Body.Body))
			{
				Body.Id = AddBody(World.GetId(), *Body.Body, Settings, &Body);
			}
		}
		Linker.Add(World.GetId());

		TOptional<FPusher> Pusher;
		if (InOutSimulation.PushField)
		{
			Pusher.Emplace(*InOutSimulation.PushField, Tracked, Settings.NumWorkers);
		}

		const int32 StepsPerSecond = FMath::Max(Settings.StepsPerSecond, 1);
		const int32 SubSteps = FMath::Max(Settings.SubSteps, 1);

		// Box3D only tells what a joint held during the last sub step, which misses sudden pulls. To measure them, every sub step
		// becomes a step of its own for Box3D.
		const bool bMeasureLinks = !Linker.IsEmpty() && (Settings.bTrackLinks || Linker.CanBreak());
		const int32 NumParts = bMeasureLinks ? SubSteps : 1;
		const float TimeStep = 1.0f / static_cast<float>(StepsPerSecond * NumParts);
		const int64 NumSteps = FMath::CeilToInt64(FMath::Clamp(Settings.MaxDuration, 0.0, MaxValue) * StepsPerSecond);

		// Box3D limits speeds before it solves a sub step, so only bodies that are blowing up end one much faster than that.
		const float RunawaySpeed = Def.maximumLinearSpeed * 1.5f;

		TOptional<FRestFinder> RestFinder;
		if (Settings.MaxRestless && Settings.RestSpeed > 0)
		{
			RestFinder.Emplace(Tracked, Linker, Settings.RestSpeed, *Settings.MaxRestless, StepsPerSecond * NumParts);
		}

		TOptional<FDampingGrower> DampingGrower;
		if (Settings.DampingGrowth > 0)
		{
			DampingGrower.Emplace(Tracked, Settings);
		}

		int64 Step = 0;
		for (; Step < NumSteps; ++Step)
		{
			if (IsCancelled())
			{
				return false;
			}

			if (DampingGrower)
			{
				DampingGrower->Update(World.GetId(), Step);
			}

			if (Pusher)
			{
				Pusher->Update();
			}

			for (int32 Part = 0; Part < NumParts; Part++)
			{
				if (Pusher)
				{
					Pusher->Apply();
				}

				World.Step(TimeStep, SubSteps / NumParts);

				if (Settings.bTrackContacts || TracksImpacts(Settings))
				{
					TrackContacts(World.GetId());
				}

				if (RestFinder)
				{
					RestFinder->Update(World.GetId());
				}
				TrackSettling(World.GetId(), static_cast<double>(Step + 1) / StepsPerSecond);
				if (Settings.TrajectorySpacing)
				{
					const double NumDone = static_cast<double>(Step * NumParts + Part);
					const double NumPerSecond = static_cast<double>(StepsPerSecond) * NumParts;
					RecordTrajectories(World.GetId(), *Settings.TrajectorySpacing, NumDone / NumPerSecond, (NumDone + 1) / NumPerSecond);
				}
				if (bMeasureLinks)
				{
					Linker.AddForces();
				}
				TakeOutBlownUp(World.GetId(), RunawaySpeed, Tracked, Linker);
			}
			if (bMeasureLinks)
			{
				Linker.EndStep(NumParts);
			}

			if (Settings.bStopWhenSettled && b3World_GetAwakeBodyCount(World.GetId()) == 0)
			{
				break;
			}
		}

		InOutSimulation.Duration = static_cast<double>(FMath::Min(Step + 1, NumSteps)) / StepsPerSecond;

		const b3Vec3 WorldUp = Convert::Vector(-Settings.Gravity.GetSafeNormal() * Convert::ToCentimeters);
		TArray<b3ContactData> Contacts;

		for (const FTracked& Result : Tracked)
		{
			FBody& Body = *Result.Body;
			Body.bBlewUp = Result.bBlewUp;
			Body.bRefused = B3_IS_NULL(Result.Id) && !Body.bBlewUp;
			if (Body.bRefused || Body.bBlewUp)
			{
				continue;
			}

			// Converting back and forth loses some precision: what never moved must not change at all.
			if (Result.bMoved)
			{
				const b3WorldTransform Transform = b3Body_GetTransform(Result.Id);
				if (!b3IsValidPosition(Transform.p) || !b3IsValidQuat(Transform.q))
				{
					Body.bBlewUp = true;
					continue;
				}
				Body.Location = Convert::Position(Transform.p);
				Body.Rotation = Convert::Rotation(Transform.q);
			}
			Body.bSettled = !b3Body_IsAwake(Result.Id);
			Body.SettleTime = Body.bSettled ? Result.SettleTime : -1;
			Body.EndLinearVelocity = Convert::Vector(b3Body_GetLinearVelocity(Result.Id));
			Body.EndAngularVelocity = Convert::AngularVelocity(b3Body_GetAngularVelocity(Result.Id));
			Body.MaxImpactSpeed = Result.MaxImpactSpeed;
			Body.bTouchedCollider = Result.bTouchedCollider;
			Body.bTouchedBody = Result.bTouchedBody;
			Body.bRestsOnCollider = Body.bRestsOnBody = false;
			if (Settings.bFindSupport)
			{
				FindSupport(Result, WorldUp, Contacts);
			}
		}

		Linker.Finish();
		if (Settings.TrajectorySpacing)
		{
			FinishTrajectories(Tracked, InOutSimulation.Duration);
		}

		return true;
	}
}
