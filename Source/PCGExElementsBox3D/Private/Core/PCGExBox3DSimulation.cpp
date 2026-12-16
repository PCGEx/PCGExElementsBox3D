// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DSimulation.h"

#include "PCGExBox3DWorld.h"
#include "Box3D/Box3DConversion.h"
#include "Async/Fundamental/Scheduler.h"
#include "Core/PCGExBox3DGeometry.h"

namespace PCGExBox3D
{
	namespace Simulation
	{
		// A moving body needs some mass.
		constexpr double MinDensity = 0.01;

		// Slower impacts are not reported, in cm/s.
		constexpr double MinImpactSpeed = 10;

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
			BodyDef.type = b3_dynamicBody;
			BodyDef.userData = UserData;
			BodyDef.position = Convert::Position(Body.Location);
			BodyDef.rotation = Convert::Rotation(Body.Rotation.GetNormalized());
			if (!Body.bStartAsleep)
			{
				BodyDef.linearVelocity = Convert::Vector(Body.LinearVelocity);
				BodyDef.angularVelocity = Convert::AngularVelocity(Body.AngularVelocity);
			}
			BodyDef.gravityScale = static_cast<float>(Body.GravityScale);
			BodyDef.linearDamping = static_cast<float>(FMath::Max(InSettings.LinearDamping, 0.0));
			BodyDef.angularDamping = static_cast<float>(FMath::Max(InSettings.AngularDamping, 0.0));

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

		/**
		 * Adds the bodies that start asleep. Box3D can create bodies asleep, but such bodies know nothing of each other: they are
		 * added awake instead, and put to sleep once in contact, so that they wake up together and know what they rest on.
		 */
		void AddSleepingBodies(FWorld& World, TArray<FTracked>& Tracked, const FSimulationSettings& InSettings)
		{
			bool bAny = false;
			for (FTracked& Body : Tracked)
			{
				if (Body.Body->bStartAsleep)
				{
					Body.Id = AddBody(World.GetId(), *Body.Body, InSettings, &Body);
					Body.SettleTime = 0;
					bAny = true;
				}
			}

			if (!bAny)
			{
				return;
			}

			// Without any time to spend, a step finds the contacts and moves nothing.
			World.Step(0, 1);
			TrackContacts(World.GetId());

			for (const FTracked& Body : Tracked)
			{
				if (Body.Body->bStartAsleep)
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

#pragma endregion

	ESimulationResult Simulate(
		const FSimulationSettings& InSettings,
		const TConstArrayView<TArrayView<FBody>> Groups,
		const FColliders& InColliders,
		const TFunctionRef<bool()> IsCancelled)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::Simulate);

		using namespace Simulation;

		TArray<FTracked> Tracked;
		for (const TArrayView<FBody>& Group : Groups)
		{
			Tracked.Reserve(Tracked.Num() + Group.Num());
			for (FBody& Body : Group)
			{
				if (Body.IsSimulated())
				{
					Tracked.AddDefaulted_GetRef().Body = &Body;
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
		AddSleepingBodies(World, Tracked, InSettings);
		for (FTracked& Body : Tracked)
		{
			if (!Body.Body->bStartAsleep)
			{
				Body.Id = AddBody(World.GetId(), *Body.Body, InSettings, &Body);
			}
		}

		const int32 StepsPerSecond = FMath::Max(InSettings.StepsPerSecond, 1);
		const float TimeStep = 1.0f / static_cast<float>(StepsPerSecond);
		const int32 SubSteps = FMath::Max(InSettings.SubSteps, 1);
		const int64 NumSteps = FMath::CeilToInt64(FMath::Max(InSettings.MaxDuration, 0.0) * StepsPerSecond);

		for (int64 Step = 0; Step < NumSteps; ++Step)
		{
			if (IsCancelled())
			{
				return ESimulationResult::Cancelled;
			}

			World.Step(TimeStep, SubSteps);

			if (InSettings.bTrackContacts || InSettings.bTrackImpacts)
			{
				TrackContacts(World.GetId());
			}

			TrackSettling(World.GetId(), static_cast<double>(Step + 1) / StepsPerSecond);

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

		return ESimulationResult::Success;
	}
}
