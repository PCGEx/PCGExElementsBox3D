// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DSimulation.h"

#include "PCGExBox3DWorld.h"
#include "Box3D/Box3DConversion.h"
#include "Async/Fundamental/Scheduler.h"
#include "Async/ParallelFor.h"
#include "Core/PCGExBox3DGeometry.h"

namespace PCGExBox3D
{
	namespace Simulation
	{
		// A moving body needs some mass.
		constexpr double MinDensity = 0.01;

		// Box3D needs some distance between the ends of a link, in centimeters.
		constexpr double MinLinkLength = 0.01;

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

		void AddShape(const b3BodyId BodyId, const b3ShapeDef& Def, const FBoundsShape& InShape)
		{
			const FVector HalfSize = InShape.HalfSize.ComponentMax(FVector(MinHalfSize));

			switch (InShape.Shape)
			{
			case EPCGExBox3DShape::Sphere:
				AddSphere(BodyId, Def, InShape.Center, HalfSize.GetMax());
				break;

			case EPCGExBox3DShape::Capsule:
				{
					const int32 Axis = HalfSize.X >= HalfSize.Y && HalfSize.X >= HalfSize.Z ? 0 : HalfSize.Y >= HalfSize.Z ? 1 : 2;
					const double Radius = FMath::Max(HalfSize[(Axis + 1) % 3], HalfSize[(Axis + 2) % 3]);

					FVector Offset = FVector::ZeroVector;
					Offset[Axis] = HalfSize[Axis] - Radius;
					AddCapsule(BodyId, Def, InShape.Center - Offset, InShape.Center + Offset, Radius);
					break;
				}

			default:
				ensureMsgf(false, TEXT("Unknown Box3D shape, using a box."));
				[[fallthrough]];
			case EPCGExBox3DShape::Box:
				{
					const FVector Half = HalfSize * Convert::ToMeters;
					const b3BoxHull Hull = b3MakeOffsetBoxHull(
						static_cast<float>(Half.X), static_cast<float>(Half.Y), static_cast<float>(Half.Z),
						Convert::Vector(InShape.Center));
					b3CreateHullShape(BodyId, &Def, &Hull.base);
					break;
				}
			}
		}

		void AddColliders(const b3WorldId WorldId, const FColliders& InColliders)
		{
			b3ShapeDef ShapeDef = b3DefaultShapeDef();
			ShapeDef.baseMaterial.friction = static_cast<float>(FMath::Max(InColliders.Friction, 0.0));
			ShapeDef.baseMaterial.restitution = static_cast<float>(FMath::Max(InColliders.Restitution, 0.0));

			b3BodyDef BodyDef = b3DefaultBodyDef();
			BodyDef.type = b3_staticBody;

			for (const FBoundsShape& Shape : InColliders.Shapes)
			{
				if (Shape.IsValid())
				{
					BodyDef.position = Convert::Position(Shape.Location);
					BodyDef.rotation = Convert::Rotation(Shape.Rotation.GetNormalized());
					AddShape(b3CreateBody(WorldId, &BodyDef), ShapeDef, Shape);
				}
			}

			for (const FColliders::FPlacement& Placement : InColliders.Placements)
			{
				if (Placement.Geometry && Placement.Transform.IsValid() && FGeometry::HasVolume(Placement.Transform.GetScale3D()))
				{
					BodyDef.position = Convert::Position(Placement.Transform.GetLocation());
					BodyDef.rotation = b3MulQuat(Convert::Rotation(Placement.Transform.GetRotation()), Placement.Geometry->GetLocalRotation());
					Placement.Geometry->AddTo(b3CreateBody(WorldId, &BodyDef), ShapeDef, Placement.Transform.GetScale3D());
				}
			}
		}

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
			BodyDef.gravityScale = static_cast<float>(Body.GravityScale);
			BodyDef.linearDamping = static_cast<float>(FMath::Max(InSettings.LinearDamping, 0.0));
			BodyDef.angularDamping = static_cast<float>(FMath::Max(InSettings.AngularDamping, 0.0));
			BodyDef.sleepThreshold = static_cast<float>(FMath::Max(InSettings.RestSpeed, 0.0) * Convert::ToMeters);

			b3ShapeDef ShapeDef = b3DefaultShapeDef();
			ShapeDef.density = static_cast<float>(FMath::Max(Body.Density, MinDensity));
			ShapeDef.baseMaterial.friction = static_cast<float>(FMath::Max(Body.Friction, 0.0));
			ShapeDef.baseMaterial.restitution = static_cast<float>(FMath::Max(Body.Restitution, 0.0));
			ShapeDef.baseMaterial.rollingResistance = static_cast<float>(FMath::Max(Body.RollingResistance, 0.0));
			ShapeDef.enableContactEvents = InSettings.bTrackContacts;
			ShapeDef.enableHitEvents = InSettings.bTrackImpacts;

			const b3BodyId BodyId = b3CreateBody(WorldId, &BodyDef);
			if (Body.Geometry && FGeometry::HasVolume(Body.Scale))
			{
				Body.Geometry->AddTo(BodyId, ShapeDef, Body.Scale);
			}

			// Box3D can refuse an extreme hull. Without a shape, the body would fall through everything.
			if (b3Body_GetShapeCount(BodyId) == 0)
			{
				AddShape(BodyId, ShapeDef, Body);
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

			b3BodyId Id = b3_nullBodyId;
			double SettleTime = -1;
			double MaxImpactSpeed = 0;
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
						Tracked->MaxImpactSpeed = FMath::Max(Tracked->MaxImpactSpeed, Hit.approachSpeed * Convert::ToCentimeters);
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

		/** Samples where bodies go, after each step. */
		class FRecorder
		{
		public:
			FRecorder(FTrajectories& OutTrajectories, const TArray<FTracked>& InTracked, const TConstArrayView<TArrayView<FBody>> Groups)
				: Trajectories(OutTrajectories), Tracked(InTracked)
			{
				int32 NumBodies = 0;
				TArray<int32> GroupStarts;
				for (const TArrayView<FBody>& Group : Groups)
				{
					GroupStarts.Add(NumBodies);
					NumBodies += Group.Num();
				}

				Indices.Reserve(Tracked.Num());
				for (const FTracked& Body : Tracked)
				{
					Indices.Add(GroupStarts[Body.GroupIndex] + Body.BodyIndex);
				}

				ImpactSpeeds.SetNumZeroed(Tracked.Num());
				Trajectories.Bodies.Reset();
				Trajectories.Bodies.SetNum(NumBodies);
			}

			void Record(const b3WorldId WorldId, const double StartTime, const double EndTime)
			{
				const b3ContactEvents Contacts = b3World_GetContactEvents(WorldId);
				for (int32 i = 0; i < Contacts.hitCount; i++)
				{
					const b3ContactHitEvent& Hit = Contacts.hitEvents[i];
					for (const b3ShapeId ShapeId : {Hit.shapeIdA, Hit.shapeIdB})
					{
						if (const FTracked* Body = GetTracked(b3Shape_GetBody(ShapeId)))
						{
							double& ImpactSpeed = ImpactSpeeds[GetIndex(Body)];
							ImpactSpeed = FMath::Max(ImpactSpeed, Hit.approachSpeed * Convert::ToCentimeters);
						}
					}
				}

				const b3BodyEvents Moves = b3World_GetBodyEvents(WorldId);
				for (int32 i = 0; i < Moves.moveCount; i++)
				{
					const b3BodyMoveEvent& Move = Moves.moveEvents[i];
					const int32 Index = GetIndex(static_cast<const FTracked*>(Move.userData));
					TArray<FTrajectorySample>& Samples = Trajectories.Bodies[Indices[Index]];

					if (Samples.IsEmpty())
					{
						const FBody& Body = *Tracked[Index].Body;
						Samples.Add({StartTime, Body.Location, Body.Rotation, Body.GetStartLinearVelocity().Size()});
					}

					const FVector Location = Convert::Position(Move.transform.p);
					const double Distance = FVector::Dist(Samples.Last().Location, Location);
					const double ImpactSpeed = ImpactSpeeds[Index];
					if (Distance >= FMath::Max(Trajectories.Spacing, MinSampleDistance) || (ImpactSpeed > 0 && Distance >= MinSampleDistance))
					{
						const double Speed = Convert::Vector(b3Body_GetLinearVelocity(Move.bodyId)).Size();
						Samples.Add({EndTime, Location, Convert::Rotation(Move.transform.q), Speed, ImpactSpeed});
					}
					else if (ImpactSpeed > 0)
					{
						Samples.Last().ImpactSpeed = FMath::Max(Samples.Last().ImpactSpeed, ImpactSpeed);
					}
					ImpactSpeeds[Index] = 0;
				}
			}

			/** Ends every trajectory exactly where its body is. Once the results are in the bodies. */
			void Finish(const double EndTime)
			{
				for (int32 i = 0; i < Tracked.Num(); i++)
				{
					const FBody& Body = *Tracked[i].Body;
					TArray<FTrajectorySample>& Samples = Trajectories.Bodies[Indices[i]];
					if (Samples.IsEmpty())
					{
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

		private:
			FTrajectories& Trajectories;
			const TArray<FTracked>& Tracked;

			/** For each tracked body, where it is in the trajectories. */
			TArray<int32> Indices;

			/** For each tracked body, since its last move. */
			TArray<double> ImpactSpeeds;

			int32 GetIndex(const FTracked* InTracked) const { return static_cast<int32>(InTracked - Tracked.GetData()); }
		};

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
				if (InTracked.Body->bFixed || !b3Body_IsAwake(InTracked.Id))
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

		void SetupLink(b3JointDef& Def, FLink& InLink, const b3BodyId A, const b3BodyId B)
		{
			Def.bodyIdA = A;
			Def.bodyIdB = B;
			Def.localFrameA.p = Convert::Vector(InLink.AnchorA);
			Def.localFrameB.p = Convert::Vector(InLink.AnchorB);
			Def.collideConnected = InLink.bCollide;
			// Box3D lowers this to a quarter of the sub step rate, so more sub steps make links stretch less.
			Def.constraintHertz = MaxLinkStiffness;
		}

		b3JointId AddBall(const b3WorldId WorldId, FLink& InLink, const b3BodyId A, const b3BodyId B)
		{
			b3SphericalJointDef Def = b3DefaultSphericalJointDef();
			SetupLink(Def.base, InLink, A, B);

			// Bending and twisting are measured from the Z axis of the joint: put it along the link.
			const FVector Axis = (InLink.B->Location - InLink.A->Location).GetSafeNormal(UE_SMALL_NUMBER, FVector::UpVector);
			const FQuat Frame = FQuat::FindBetweenNormals(FVector::UpVector, Axis);
			Def.base.localFrameA.q = Convert::Rotation((InLink.A->Rotation.GetNormalized().Inverse() * Frame).GetNormalized());
			Def.base.localFrameB.q = Convert::Rotation((InLink.B->Rotation.GetNormalized().Inverse() * Frame).GetNormalized());

			Def.enableTwistLimit = InLink.MaxTwist < 180;
			Def.upperTwistAngle = static_cast<float>(FMath::DegreesToRadians(FMath::Clamp(InLink.MaxTwist, 0.0, MaxBallTwist)));
			Def.lowerTwistAngle = -Def.upperTwistAngle;

			// Box3D's twist limit is undefined when the bodies are folded back on each other.
			Def.enableConeLimit = InLink.MaxBend < 90 || Def.enableTwistLimit;
			Def.coneAngle = static_cast<float>(FMath::DegreesToRadians(FMath::Clamp(InLink.MaxBend, 0.0, 90.0)));

			return b3CreateSphericalJoint(WorldId, &Def);
		}

		b3JointId AddLink(const b3WorldId WorldId, FLink& InLink, const b3BodyId A, const b3BodyId B)
		{
			if (InLink.Type == ELinkType::Ball)
			{
				return AddBall(WorldId, InLink, A, B);
			}

			b3DistanceJointDef Def = b3DefaultDistanceJointDef();
			SetupLink(Def.base, InLink, A, B);
			Def.length = static_cast<float>(FMath::Max(InLink.Length, MinLinkLength) * Convert::ToMeters);

			switch (InLink.Type)
			{
			case ELinkType::Rod:
				break;

			case ELinkType::Spring:
				Def.enableSpring = true;
				Def.hertz = static_cast<float>(FMath::Max(InLink.Stiffness, 0.0));
				Def.dampingRatio = static_cast<float>(FMath::Max(InLink.Damping, 0.0));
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

		/** Adds the links whose two bodies are in the world, once each. */
		struct FLinker
		{
			struct FResult
			{
				b3JointId Id = b3_nullJointId;
				bool bBroken = false;

				/** Of the sub steps since the last EndStep. */
				double SumForce = 0;
				double PeakForce = 0;
			};

			TArrayView<FLink> Links;
			TMap<const FBody*, const FTracked*> Bodies;
			TBitArray<> Added;

			/** Kept apart from the links, so that cancelling leaves them alone. */
			TArray<FResult> Results;

			FLinker(const TArrayView<FLink> InLinks, const TArray<FTracked>& Tracked)
				: Links(InLinks), Added(false, InLinks.Num())
			{
				Results.SetNum(Links.Num());
				if (!Links.IsEmpty())
				{
					Bodies.Reserve(Tracked.Num());
					for (const FTracked& Body : Tracked)
					{
						Bodies.Add(Body.Body, &Body);
					}
				}
			}

			void Add(const b3WorldId WorldId)
			{
				for (int32 i = 0; i < Links.Num(); i++)
				{
					if (Added[i] || !Links[i].IsValid())
					{
						continue;
					}

					const FTracked* const* A = Bodies.Find(Links[i].A);
					const FTracked* const* B = Bodies.Find(Links[i].B);
					if (A && B && B3_IS_NON_NULL((*A)->Id) && B3_IS_NON_NULL((*B)->Id))
					{
						Added[i] = true;
						if (!(Links[i].A->bFixed && Links[i].B->bFixed))
						{
							Results[i].Id = AddLink(WorldId, Links[i], (*A)->Id, (*B)->Id);
						}
					}
				}
			}

			/** Call after each sub step. */
			void AddForces()
			{
				for (FResult& Result : Results)
				{
					if (B3_IS_NON_NULL(Result.Id))
					{
						Result.SumForce += b3Length(b3Joint_GetConstraintForce(Result.Id));
					}
				}
			}

			/** Breaks the links that had to hold too much during the last step. */
			void EndStep(const int32 NumSubSteps)
			{
				for (int32 i = 0; i < Results.Num(); i++)
				{
					FResult& Result = Results[i];
					if (B3_IS_NULL(Result.Id))
					{
						continue;
					}

					const double Force = Result.SumForce / NumSubSteps;
					Result.SumForce = 0;
					Result.PeakForce = FMath::Max(Result.PeakForce, Force);

					if (Links[i].MaxForce > 0 && Force > Links[i].MaxForce)
					{
						Result.bBroken = true;
						b3DestroyJoint(Result.Id, /*wakeAttached=*/true);
						Result.Id = b3_nullJointId;
					}
				}
			}

			void Finish()
			{
				for (int32 i = 0; i < Links.Num(); i++)
				{
					Links[i].bBroken = Results[i].bBroken;
					Links[i].PeakForce = Results[i].PeakForce;
				}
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
					bAnyAsleep |= !Body.Body->bFixed;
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
				if (Body.Body->bStartAsleep && !Body.Body->bFixed)
				{
					b3Body_SetAwake(Body.Id, false);
				}
			}
		}

		void FindSupport(const FTracked& Tracked, const b3Vec3 Up, TArray<b3ContactData>& Scratch)
		{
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

	void FBoundsShape::Set(const FTransform& InTransform, const FVector& InBoundsMin, const FVector& InBoundsMax)
	{
		const FVector Scale = InTransform.GetScale3D();
		Location = InTransform.GetLocation();
		Rotation = InTransform.GetRotation();
		Center = (InBoundsMin + InBoundsMax) * 0.5 * Scale;
		HalfSize = ((InBoundsMax - InBoundsMin) * 0.5 * Scale).GetAbs();
	}

	bool FBoundsShape::IsValid() const
	{
		return !Location.ContainsNaN() && !Rotation.ContainsNaN() && Rotation.SizeSquared() > UE_SMALL_NUMBER
			&& !Center.ContainsNaN() && !HalfSize.ContainsNaN();
	}

	bool FBody::IsValid() const
	{
		return FBoundsShape::IsValid()
			&& !Scale.ContainsNaN() && !LinearVelocity.ContainsNaN() && !AngularVelocity.ContainsNaN()
			&& FMath::IsFinite(Density) && FMath::IsFinite(Friction) && FMath::IsFinite(Restitution)
			&& FMath::IsFinite(RollingResistance) && FMath::IsFinite(GravityScale);
	}

	FVector FBody::GetStartLinearVelocity() const
	{
		return bStartAsleep
			? FVector::ZeroVector
			: FVector(LockedPosition.X ? 0 : LinearVelocity.X, LockedPosition.Y ? 0 : LinearVelocity.Y, LockedPosition.Z ? 0 : LinearVelocity.Z);
	}

	bool FLink::IsValid() const
	{
		return A && B && A != B && !AnchorA.ContainsNaN() && !AnchorB.ContainsNaN()
			&& FMath::IsFinite(Length) && FMath::IsFinite(Stiffness) && FMath::IsFinite(Damping)
			&& FMath::IsFinite(MaxBend) && FMath::IsFinite(MaxTwist) && FMath::IsFinite(MaxForce);
	}

	void FLink::AttachToBounds()
	{
		const FVector Line = B->Location - A->Location;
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

		double FromA = GetReach(*A, Direction);
		double ToB = Distance - GetReach(*B, -Direction);
		if (FromA > ToB || Type == ELinkType::Ball)
		{
			FromA = ToB = (FromA + ToB) * 0.5;
		}

		AnchorA = A->Rotation.GetNormalized().UnrotateVector(Direction * FromA);
		AnchorB = B->Rotation.GetNormalized().UnrotateVector(Direction * (ToB - Distance));
	}

	double FLink::GetAnchorDistance() const
	{
		return FVector::Dist(A->Location + A->Rotation.GetNormalized().RotateVector(AnchorA), B->Location + B->Rotation.GetNormalized().RotateVector(AnchorB));
	}

#pragma endregion

	ESimulationResult Simulate(
		const FSimulationSettings& InSettings,
		const TConstArrayView<TArrayView<FBody>> Groups,
		const FColliders& InColliders,
		const TFunctionRef<bool()> IsCancelled,
		const TArrayView<FLink> InOutLinks,
		FTrajectories* OutTrajectories,
		const IPushField* InPushField)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::Simulate);

		using namespace Simulation;

		TArray<FTracked> Tracked;
		for (int32 GroupIndex = 0; GroupIndex < Groups.Num(); GroupIndex++)
		{
			const TArrayView<FBody>& Group = Groups[GroupIndex];
			Tracked.Reserve(Tracked.Num() + Group.Num());
			for (int32 BodyIndex = 0; BodyIndex < Group.Num(); BodyIndex++)
			{
				if (Group[BodyIndex].IsSimulated())
				{
					FTracked& Body = Tracked.AddDefaulted_GetRef();
					Body.Body = &Group[BodyIndex];
					Body.GroupIndex = GroupIndex;
					Body.BodyIndex = BodyIndex;
				}
			}
		}

		if (Tracked.IsEmpty())
		{
			return ESimulationResult::Success;
		}

		b3WorldDef Def = b3DefaultWorldDef();
		Def.gravity = Convert::Vector(InSettings.Gravity);
		Def.hitEventThreshold = static_cast<float>(MinImpactSpeed * Convert::ToMeters);
		Def.workerCount = FMath::Clamp(InSettings.NumWorkers, 1, B3_MAX_WORKERS);
		Def.capacity.dynamicBodyCount = Def.capacity.dynamicShapeCount = Tracked.Num();
		Def.capacity.staticBodyCount = Def.capacity.staticShapeCount = InColliders.Shapes.Num() + InColliders.Placements.Num();

		FWorld World(Def);
		if (!World.IsValid())
		{
			return ESimulationResult::TooManyWorlds;
		}

		AddColliders(World.GetId(), InColliders);

		// Tracked must not grow from here: the bodies point into it.
		FLinker Linker(InOutLinks, Tracked);
		AddBodiesAtRest(World, Tracked, Linker, InSettings);
		for (FTracked& Body : Tracked)
		{
			if (!StartsAtRest(*Body.Body))
			{
				Body.Id = AddBody(World.GetId(), *Body.Body, InSettings, &Body);
			}
		}
		Linker.Add(World.GetId());

		TOptional<FRecorder> Recorder;
		if (OutTrajectories)
		{
			Recorder.Emplace(*OutTrajectories, Tracked, Groups);
		}

		TOptional<FPusher> Pusher;
		if (InPushField)
		{
			Pusher.Emplace(*InPushField, Tracked, InSettings.NumWorkers);
		}

		const int32 StepsPerSecond = FMath::Max(InSettings.StepsPerSecond, 1);
		const int32 SubSteps = FMath::Max(InSettings.SubSteps, 1);

		// Box3D only tells what a joint held during the last sub step, which misses sudden pulls. To measure them, every sub step
		// becomes a step of its own for Box3D.
		const bool bMeasureLinks = !InOutLinks.IsEmpty()
			&& (InSettings.bTrackLinks || InOutLinks.ContainsByPredicate([](const FLink& Link) { return Link.MaxForce > 0; }));
		const int32 NumParts = bMeasureLinks ? SubSteps : 1;
		const float TimeStep = 1.0f / static_cast<float>(StepsPerSecond * NumParts);
		const int64 NumSteps = FMath::CeilToInt64(FMath::Max(InSettings.MaxDuration, 0.0) * StepsPerSecond);

		int64 Step = 0;
		for (; Step < NumSteps; ++Step)
		{
			if (IsCancelled())
			{
				return ESimulationResult::Cancelled;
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

				if (InSettings.bTrackContacts || InSettings.bTrackImpacts)
				{
					TrackContacts(World.GetId());
				}

				TrackSettling(World.GetId(), static_cast<double>(Step + 1) / StepsPerSecond);
				if (Recorder)
				{
					const double NumDone = static_cast<double>(Step * NumParts + Part);
					const double NumPerSecond = static_cast<double>(StepsPerSecond) * NumParts;
					Recorder->Record(World.GetId(), NumDone / NumPerSecond, (NumDone + 1) / NumPerSecond);
				}
				if (bMeasureLinks)
				{
					Linker.AddForces();
				}
			}
			if (bMeasureLinks)
			{
				Linker.EndStep(NumParts);
			}

			if (InSettings.bStopWhenSettled && b3World_GetAwakeBodyCount(World.GetId()) == 0)
			{
				break;
			}
		}

		const b3Vec3 Up = Convert::Vector(-InSettings.Gravity.GetSafeNormal() * Convert::ToCentimeters);
		TArray<b3ContactData> Contacts;

		for (const FTracked& Result : Tracked)
		{
			FBody& Body = *Result.Body;
			// Converting back and forth loses some precision: what never moved must not change at all.
			if (Result.bMoved)
			{
				const b3WorldTransform Transform = b3Body_GetTransform(Result.Id);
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
			FindSupport(Result, Up, Contacts);
		}
		Linker.Finish();
		if (Recorder)
		{
			Recorder->Finish(static_cast<double>(FMath::Min(Step + 1, NumSteps)) / StepsPerSecond);
		}

		return ESimulationResult::Success;
	}
}
