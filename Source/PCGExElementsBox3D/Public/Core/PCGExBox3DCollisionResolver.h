// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DShapes.h"
#include "Details/PCGExBox3DCollisionDetails.h"
#include "UObject/SoftObjectPath.h"

class UPCGData;
struct FPCGContext;
struct FPCGExContext;

namespace PCGExCollections
{
	class FPickUnpacker;
}

namespace PCGExData
{
	class FPointIO;
}

namespace PCGExBox3D
{
	class FGeometry;
	struct FGeometrySource;

	/** A box for LeaveOut. */
	EShape GetBoundsShape(EPCGExBox3DFallback InShape);

	/** What a point collides as: a geometry if it has one, else a shape fitted to its bounds. */
	struct FPointCollision
	{
		/** In the list of sources. INDEX_NONE for the fallback. */
		int32 Source = INDEX_NONE;

		/** For GetGeometry. */
		int32 Geometry = INDEX_NONE;

		EPCGExBox3DFallback Shape = EPCGExBox3DFallback::Box;
	};

	/**
	 * Finds the collision of points, from the sources in the settings. Every mesh and actor is only read and built once.
	 *
	 * In order: Boot, Add for each input, AddDependencies, Finish once the assets are loaded, and Build. Only Build and what comes
	 * after may run off the game thread, unless NeedsGameThread says otherwise. The details must outlive this.
	 */
	class FCollisionResolver
	{
	public:
		FCollisionResolver(FPCGExContext* InContext, const FPCGExBox3DCollisionDetails& InDetails);
		~FCollisionResolver();

		/** Whether a data on these pins has something that only the game thread can read. */
		static bool NeedsGameThread(const FPCGContext* InContext, const FPCGExBox3DCollisionDetails& InDetails, FName InPointsPin, FName InCollidersPin);

		/** Reads the Map pin. */
		void Boot();

		/** Finds what the points refer to. Returns the index of the input for Get. */
		int32 Add(const TSharedRef<PCGExData::FPointIO>& InPoints, bool bInColliders);

		void AddDependencies() const;

		/** Copies what Build needs, sends points whose source turned out unusable to the next one, and warns about those. */
		void Finish();

		void Build();

		/** One per point, same order. Once finished. */
		TConstArrayView<FPointCollision> Get(int32 InInput) const;

		/** Null for INDEX_NONE, and if nothing could be built. */
		TSharedPtr<const FGeometry> GetGeometry(int32 InIndex) const;

		/** For the output attribute. */
		FName GetSourceName(int32 InSource) const;

	private:
		enum class EKind : uint8
		{
			StaticMesh,
			Actor,
			DynamicMesh,

			/** Several of the others, in one piece. */
			Compound,
		};

		struct FEntry
		{
			EKind Kind = EKind::StaticMesh;
			FSoftObjectPath Path;

			/** Whose options apply to actors. INDEX_NONE for the other kinds. */
			int32 ActorSource = INDEX_NONE;

			/** Moving bodies and colliders get different geometry out of the same thing. */
			bool bMoving = false;

			/** Colliders only: triangles before simple collision. */
			bool bComplex = false;

			/** Compounds only. */
			TArray<int32> Parts;

			bool bCaptured = false;
			bool bUsed = false;
			TSharedPtr<const FGeometrySource> Source;
			TSharedPtr<const FGeometry> Geometry;
		};

		struct FInput
		{
			TSharedPtr<PCGExData::FPointIO> Points;
			bool bColliders = false;

			/** Sources this data has the attribute of, in order. */
			TArray<int32> Matches;

			TArray<FPointCollision> Collisions;

			/** In Matches, per point: where the point is at. */
			TArray<int32> Cursors;
		};

		/** Gives these points the first value they have from InMatch on, or the fallback. */
		void Resolve(FInput& InInput, int32 InMatch, TArray<int32> InPending);

		/** Keeps in InOutPending the points without a value. */
		void ReadSource(FInput& InInput, int32 InMatch, TArray<int32>& InOutPending);

		int32 Register(EKind InKind, const FSoftObjectPath& InPath, bool bInMoving, bool bInComplex, int32 InActorSource = INDEX_NONE);
		int32 RegisterCompound(TArray<int32>&& InParts, bool bInMoving);

		/** Null if it has no collision, or does not exist. */
		TSharedPtr<const FGeometrySource> Capture(const FEntry& InEntry) const;

		/** Whether the geometry exists, and the scale leaves it some volume. Only says so once captured. */
		bool IsUsable(int32 InEntry, const FVector& InScale) const;

		void Report() const;

		FPCGExContext* Context = nullptr;
		const FPCGExBox3DCollisionDetails& Details;

		/** Null when no valid map is connected. */
		TSharedPtr<PCGExCollections::FPickUnpacker> Unpacker;

		TArray<FInput> Inputs;
		TArray<FEntry> Entries;
		TMap<uint32, TArray<int32>> EntriesByHash;

		/** Meshes found once the others were loaded. */
		TArray<FSoftObjectPath> LateMeshes;
		bool bLoaded = false;

		// For Report.
		bool bStagedWithoutMap = false;
		int32 NumUnmapped = 0;
		int32 NumOtherEntries = 0;
		int32 NumUnknownShapes = 0;
		FString UnknownShape;
	};
}
