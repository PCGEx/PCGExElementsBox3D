// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DCollisionInputs.h"

#include "Core/PCGExBox3DCollisionResolver.h"
#include "Data/PCGExData.h"
#include "Data/PCGExPointIO.h"
#include "Details/PCGExBox3DDetails.h"

namespace PCGExBox3D
{
	FCollisionInputs::FCollisionInputs(FPCGExContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, const FPCGExBox3DSurfaceDetails& InSurfaces)
		: Context(InContext), Collision(InCollision), Surfaces(InSurfaces)
	{
	}

	FCollisionInputs::~FCollisionInputs() = default;

	bool FCollisionInputs::NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InCollision, const FName InPointsPin)
	{
		return FCollisionResolver::NeedsGameThread(InContext, InCollision, InPointsPin, Labels::SourceCollidersLabel)
			|| FColliderSources::NeedsGameThread(InContext, Labels::SourceCollidersLabel);
	}

	void FCollisionInputs::Boot(const PCGExData::FPointIOCollection& InPoints, const bool bInPointsFall)
	{
		ColliderSources.Gather(Context, Labels::SourceCollidersLabel);
		ColliderSources.SetSurfaceAreas(InPoints, Surfaces.SurfaceMargin, Surfaces.SurfaceResolution, bInPointsFall);

		Resolver = MakeUnique<FCollisionResolver>(Context, Collision);
		Resolver->Boot();
		for (const TSharedPtr<PCGExData::FPointIO>& IO : InPoints.Pairs)
		{
			ResolvedInputs.Add(Resolver->Add(IO.ToSharedRef(), /*bInColliders=*/false));
		}
		ColliderSources.Resolve(Context, *Resolver);
	}

	void FCollisionInputs::AddAssetDependencies() const
	{
		Resolver->AddDependencies();
	}

	void FCollisionInputs::Finish()
	{
		Resolver->Finish();
	}

	TArray<uint64> FCollisionInputs::PrepareSurfaces() const
	{
		return ColliderSources.PrepareSurfaces(Context);
	}

	void FCollisionInputs::Bake(const double InFriction, const double InRestitution)
	{
		Resolver->Build();

		FColliders Sources;
		Sources.Friction = InFriction;
		Sources.Restitution = InRestitution;
		ColliderSources.Bake(Context, {Collision.ColliderFallback, Surfaces.SurfaceResolution}, *Resolver, Sources);
		Colliders = BakeColliders(Sources);
	}

	void FCollisionInputs::Get(const int32 InIOIndex, const TFunctionRef<FPlacedCollision&(int32)> InGetPoint) const
	{
		const TConstArrayView<FPointCollision> Collisions = Resolver->Get(ResolvedInputs[InIOIndex]);
		for (int32 i = 0; i < Collisions.Num(); i++)
		{
			FPlacedCollision& Point = InGetPoint(i);
			Point.Geometry = Resolver->GetGeometry(Collisions[i].Geometry);
			Point.Shape = GetBoundsShape(Collisions[i].Shape);
			Point.bEnabled &= Point.Geometry || Collisions[i].Shape != EPCGExBox3DFallback::LeaveOut;
		}
	}

	TArray<FName> FCollisionInputs::GetSourceNames(const int32 InIOIndex) const
	{
		const TConstArrayView<FPointCollision> Collisions = Resolver->Get(ResolvedInputs[InIOIndex]);

		TArray<FName> Names;
		Names.Reserve(Collisions.Num());
		for (const FPointCollision& PointCollision : Collisions)
		{
			Names.Add(Resolver->GetSourceName(PointCollision.Source));
		}
		return Names;
	}
}
