// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Core/PCGExBox3DShapes.h"
#include "Templates/Function.h"

namespace PCGExBox3D
{
	/** A point whose overlaps are looked for. */
	struct FOverlapPoint : FPlacedCollision
	{
		// Results. Only overlaps deeper than FOverlapQuery::MinDepth count.

		bool bOverlapsCollider = false;

		/** Other points that it overlaps. */
		int32 NumPoints = 0;

		/** Of the deepest overlap, in centimeters. Needs FOverlapQuery::bFindDepth, and is 0 without it. */
		double Depth = 0;

		/** Around its collision, in the world. Invalid if the point was left out. */
		FBox Bounds = FBox(ForceInit);

		/** Enabled and valid. */
		bool IsTested() const { return bEnabled && IsValid(); }
	};

	/** Two points that overlap, A before B. Indices go through the groups in order. */
	struct FOverlapPair
	{
		int32 A = INDEX_NONE;
		int32 B = INDEX_NONE;
	};

	struct FOverlapQuery
	{
		/** In centimeters. Overlaps that are not deeper do not count. */
		double MinDepth = 1;

		/** Points that are fully below a surface or inside a mesh overlap it. Otherwise, only crossing its triangles counts. */
		bool bCountEnclosed = true;

		/** Whether points are tested against each other. */
		bool bTestPoints = true;

		/** Fills FOverlapPoint::Depth. Slower: without it, the search stops as soon as something is deep enough. */
		bool bFindDepth = false;

		/** Fills Pairs. */
		bool bFindPairs = false;

		/** Never changes the result. */
		bool bSingleThread = false;

		/** Points of different groups are tested against each other too. */
		TArray<TArrayView<FOverlapPoint>> Groups;

		/** Nothing to overlap when null. */
		const FBakedColliders* Colliders = nullptr;

		/** Polled now and then, from several threads. Never cancelled when unset. */
		TFunction<bool()> IsCancelled;

		/** Result, sorted by A then B. */
		TArray<FOverlapPair> Pairs;
	};

	/**
	 * Finds which points really overlap each other and the colliders, from the same shapes as a simulation would use. Nothing moves.
	 * Disabled and invalid points overlap nothing. Same input in the same order gives the same result, to the bit. Any thread. False if
	 * cancelled: points are then unchanged.
	 */
	PCGEXELEMENTSBOX3D_API bool FindOverlaps(FOverlapQuery& InOutQuery);

	/**
	 * Goes through the points in order, and clears the flag of those that overlap a point kept before them. Points whose flag is already
	 * cleared remove nothing. InOrder has every point once.
	 */
	PCGEXELEMENTSBOX3D_API void PruneOverlaps(TConstArrayView<FOverlapPair> InPairs, TConstArrayView<int32> InOrder, TArrayView<int8> InOutKeep);
}
