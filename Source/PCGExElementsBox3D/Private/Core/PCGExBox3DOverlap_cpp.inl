// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#include "Core/PCGExBox3DOverlap.h"

#include <atomic>

#include "Async/ParallelFor.h"
#include "Box3D/Box3DConversion.h"
#include "Core/PCGExBox3DBakedColliders.h"
#include "Core/PCGExBox3DGeometry.h"
#include "Core/PCGExBox3DNarrowPhase.h"

namespace PCGExBox3D
{
	namespace Overlap
	{
		// Points that a thread takes at once.
		constexpr int32 ChunkSize = 64;

		/** A point, ready to be tested. */
		struct FItem
		{
			b3WorldTransform Transform = b3WorldTransform_identity;

			/** Empty when the point is left out. */
			TConstArrayView<FConvex> Shapes;

			/** In the world, rounded outward. */
			b3AABB Bounds = {};
		};

		/** What a thread works on. Owns the shapes of its points. */
		struct FChunk
		{
			TArray<FConvex> Shapes;
			FHullStore Hulls;

			TArray<FOverlapPair> Pairs;
		};

		/** What is found about a point, by any thread. Only counts and maximums, so that their order does not matter. */
		struct FFound
		{
			std::atomic<int32> NumPoints{0};
			std::atomic<float> Depth{0};
			bool bCollider = false;

			void AddDepth(const float InDepth)
			{
				float Current = Depth.load(std::memory_order_relaxed);
				while (InDepth > Current && !Depth.compare_exchange_weak(Current, InDepth, std::memory_order_relaxed))
				{
				}
			}
		};

		/** Between two points. 0 when they do not overlap. */
		float GetDepth(const FItem& A, const FItem& B, const float InEnough)
		{
			const b3Transform BToA = b3InvMulWorldTransforms(A.Transform, B.Transform);

			// Points made of many hulls would otherwise test every pair of them.
			const bool bCheckBounds = A.Shapes.Num() > 1 || B.Shapes.Num() > 1;

			float Depth = 0;
			for (const FConvex& ShapeB : B.Shapes)
			{
				const b3AABB BoundsB = bCheckBounds ? ShapeB.GetBounds(BToA) : b3AABB{};
				for (const FConvex& ShapeA : A.Shapes)
				{
					if (bCheckBounds && !b3AABB_Overlaps(ShapeA.GetBounds(b3Transform_identity), BoundsB))
					{
						continue;
					}
					Depth = b3MaxFloat(Depth, PCGExBox3D::GetDepth(ShapeA, ShapeB, BToA, InEnough));
					if (Depth > InEnough)
					{
						return Depth;
					}
				}
			}
			return Depth;
		}

		/** Fills the items of the points of a chunk. */
		void Prepare(FChunk& OutChunk, const TConstArrayView<const FOverlapPoint*> InPoints, const TArrayView<FItem> OutItems)
		{
			// Views into the shapes only hold once they are all there.
			TArray<int32, TInlineAllocator<ChunkSize + 1>> FirstShapes;
			FConvexSink Sink(OutChunk.Shapes, OutChunk.Hulls);
			for (const FOverlapPoint* Point : InPoints)
			{
				const int32 FirstShape = OutChunk.Shapes.Num();
				FirstShapes.Add(FirstShape);
				if (!Point->IsTested())
				{
					continue;
				}

				if (Point->Geometry && FGeometry::HasVolume(Point->Scale))
				{
					Point->Geometry->AddTo(Sink, Point->Scale);
				}
				// As in a simulation, Box3D can refuse an extreme hull.
				if (OutChunk.Shapes.Num() == FirstShape)
				{
					AddBounds(Sink, *Point);
				}
			}
			FirstShapes.Add(OutChunk.Shapes.Num());

			for (int32 i = 0; i < InPoints.Num(); i++)
			{
				const int32 NumShapes = FirstShapes[i + 1] - FirstShapes[i];
				if (NumShapes == 0)
				{
					continue;
				}

				FItem& Item = OutItems[i];
				Item.Transform = {Convert::Position(InPoints[i]->Location), Convert::Rotation(InPoints[i]->Rotation.GetNormalized())};

				const TConstArrayView<FConvex> Shapes = MakeArrayView(OutChunk.Shapes).Slice(FirstShapes[i], NumShapes);
				const b3Transform Turn = {b3Vec3_zero, Item.Transform.q};
				b3AABB Bounds = Shapes[0].GetBounds(Turn);
				for (const FConvex& Shape : Shapes)
				{
					Bounds = b3AABB_Union(Bounds, Shape.GetBounds(Turn));
				}

				// Same limit as the bodies of a simulation.
				const b3Vec3 Size = b3Sub(Bounds.upperBound, Bounds.lowerBound);
				if (b3IsValidVec3(Size) && FMath::Max3(Size.x, Size.y, Size.z) <= B3_HUGE)
				{
					Item.Shapes = Shapes;
					Item.Bounds = b3OffsetAABB(Bounds, Item.Transform.p);
				}
			}
		}

		FBox GetBox(const b3AABB& InBounds)
		{
			const FVector A = Convert::Vector(InBounds.lowerBound);
			const FVector B = Convert::Vector(InBounds.upperBound);
			return FBox(A.ComponentMin(B), A.ComponentMax(B));
		}

		/** The points, sorted by where they are. */
		class FTree
		{
		public:
			FTree(const TConstArrayView<FItem> InItems)
				: Tree(b3DynamicTree_Create(InItems.Num()))
			{
				for (int32 i = 0; i < InItems.Num(); i++)
				{
					if (!InItems[i].Shapes.IsEmpty())
					{
						b3DynamicTree_CreateProxy(&Tree, InItems[i].Bounds, B3_DEFAULT_CATEGORY_BITS, i);
					}
				}
				b3DynamicTree_Rebuild(&Tree, /*fullBuild=*/true);
			}

			~FTree()
			{
				b3DynamicTree_Destroy(&Tree);
			}

			FTree(const FTree&) = delete;
			FTree& operator=(const FTree&) = delete;

			/** Any number of threads at once. */
			template <typename T>
			void ForEach(const b3AABB& InBounds, T&& InCallback) const
			{
				(void)b3DynamicTree_Query(
					&Tree, InBounds, B3_DEFAULT_MASK_BITS, false,
					[](int, const uint64_t InIndex, void* InContext)
					{
						(*static_cast<std::remove_reference_t<T>*>(InContext))(static_cast<int32>(InIndex));
						return true;
					},
					&InCallback);
			}

		private:
			b3DynamicTree Tree;
		};
	}

	bool FindOverlaps(FOverlapQuery& InOutQuery)
	{
		using namespace Overlap;

		TRACE_CPUPROFILER_EVENT_SCOPE(PCGExBox3D::FindOverlaps);

		InOutQuery.Pairs.Reset();

		TArray<FOverlapPoint*> Points;
		for (const TArrayView<FOverlapPoint>& Group : InOutQuery.Groups)
		{
			Points.Reserve(Points.Num() + Group.Num());
			for (FOverlapPoint& Point : Group)
			{
				Points.Add(&Point);
			}
		}
		if (Points.IsEmpty())
		{
			return true;
		}

		const float MinDepth = static_cast<float>(FMath::Max(InOutQuery.MinDepth, 0.0) * Convert::ToMeters);
		const float Enough = InOutQuery.bFindDepth ? MAX_flt : MinDepth;

		TArray<FItem> Items;
		Items.SetNum(Points.Num());

		const int32 NumChunks = FMath::DivideAndRoundUp(Points.Num(), ChunkSize);
		const TUniquePtr<FChunk[]> Chunks = MakeUnique<FChunk[]>(NumChunks);

		auto ForEachChunk = [&](const TCHAR* InName, auto&& InBody)
		{
			ParallelFor(
				InName, NumChunks, 1,
				[&](const int32 ChunkIndex)
				{
					const int32 First = ChunkIndex * ChunkSize;
					InBody(Chunks[ChunkIndex], First, FMath::Min(ChunkSize, Points.Num() - First));
				},
				InOutQuery.bSingleThread ? EParallelForFlags::ForceSingleThread : EParallelForFlags::Unbalanced);
		};

		ForEachChunk(TEXT("PCGExBox3D::Overlap::Prepare"), [&](FChunk& Chunk, const int32 First, const int32 Num)
		{
			Prepare(Chunk, MakeArrayView(Points).Slice(First, Num), MakeArrayView(Items).Slice(First, Num));
		});

		const TUniquePtr<FFound[]> Found = MakeUnique<FFound[]>(Points.Num());
		const TUniquePtr<const FTree> Tree = InOutQuery.bTestPoints ? MakeUnique<const FTree>(Items) : nullptr;
		std::atomic<bool> bCancelled{false};

		ForEachChunk(TEXT("PCGExBox3D::Overlap::Test"), [&](FChunk& Chunk, const int32 First, const int32 Num)
		{
			for (int32 i = First; i < First + Num; i++)
			{
				if (bCancelled || (InOutQuery.IsCancelled && InOutQuery.IsCancelled()))
				{
					bCancelled = true;
					return;
				}

				const FItem& Item = Items[i];
				if (Item.Shapes.IsEmpty())
				{
					continue;
				}

				if (InOutQuery.Colliders)
				{
					if (const float Depth = InOutQuery.Colliders->GetDepth(Item.Shapes, Item.Transform, InOutQuery.bCountEnclosed, Enough); Depth > MinDepth)
					{
						Found[i].bCollider = true;
						Found[i].AddDepth(Depth);
					}
				}

				if (Tree)
				{
					const int32 FirstPair = Chunk.Pairs.Num();
					Tree->ForEach(Item.Bounds, [&](const int32 Other)
					{
						// The other way around is up to the other point. The order also makes the result the same for both.
						if (Other <= i)
						{
							return;
						}
						const float Depth = Overlap::GetDepth(Item, Items[Other], Enough);
						if (Depth > MinDepth)
						{
							for (const int32 Index : {i, Other})
							{
								Found[Index].NumPoints.fetch_add(1, std::memory_order_relaxed);
								Found[Index].AddDepth(Depth);
							}
							if (InOutQuery.bFindPairs)
							{
								Chunk.Pairs.Add({i, Other});
							}
						}
					});

					// The tree has its own order.
					MakeArrayView(Chunk.Pairs).RightChop(FirstPair).Sort([](const FOverlapPair& A, const FOverlapPair& B) { return A.B < B.B; });
				}
			}
		});

		if (bCancelled)
		{
			return false;
		}

		for (int32 i = 0; i < Points.Num(); i++)
		{
			FOverlapPoint& Point = *Points[i];
			Point.bOverlapsCollider = Found[i].bCollider;
			Point.NumPoints = Found[i].NumPoints;
			Point.Depth = InOutQuery.bFindDepth ? Found[i].Depth * Convert::ToCentimeters : 0;
			Point.Bounds = Items[i].Shapes.IsEmpty() ? FBox(ForceInit) : GetBox(Items[i].Bounds);
		}
		for (int32 i = 0; i < NumChunks; i++)
		{
			InOutQuery.Pairs.Append(Chunks[i].Pairs);
		}
		return true;
	}

	void PruneOverlaps(const TConstArrayView<FOverlapPair> InPairs, const TConstArrayView<int32> InOrder, const TArrayView<int8> InOutKeep)
	{
		// Neighbors of point i: from FirstNeighbors[i] to FirstNeighbors[i + 1].
		TArray<int32> FirstNeighbors;
		FirstNeighbors.SetNumZeroed(InOutKeep.Num() + 1);
		for (const FOverlapPair& Pair : InPairs)
		{
			FirstNeighbors[Pair.A + 1]++;
			FirstNeighbors[Pair.B + 1]++;
		}
		for (int32 i = 0; i < InOutKeep.Num(); i++)
		{
			FirstNeighbors[i + 1] += FirstNeighbors[i];
		}

		TArray<int32> Neighbors;
		Neighbors.SetNumUninitialized(InPairs.Num() * 2);
		TArray<int32> Next(FirstNeighbors);
		for (const FOverlapPair& Pair : InPairs)
		{
			Neighbors[Next[Pair.A]++] = Pair.B;
			Neighbors[Next[Pair.B]++] = Pair.A;
		}

		for (const int32 Point : InOrder)
		{
			if (!InOutKeep[Point])
			{
				continue;
			}

			// A neighbor that came before was not kept, or this point would not be either.
			for (int32 i = FirstNeighbors[Point]; i < FirstNeighbors[Point + 1]; i++)
			{
				InOutKeep[Neighbors[i]] = 0;
			}
		}
	}
}
