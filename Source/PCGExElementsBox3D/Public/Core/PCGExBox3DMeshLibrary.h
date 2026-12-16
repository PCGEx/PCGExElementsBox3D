// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "UObject/SoftObjectPath.h"

#include "PCGExBox3DMeshLibrary.generated.h"

struct FPCGExContext;

namespace PCGExCollections
{
	class FPickUnpacker;
}

namespace PCGExData
{
	class FPointIO;
}

UENUM()
enum class EPCGExBox3DCollisionSource : uint8
{
	Bounds        = 0 UMETA(DisplayName = "Bounds", ToolTip="A simple shape fitted to the point bounds."),
	CollectionMap = 1 UMETA(DisplayName = "Collection Map", ToolTip="The collision of the mesh each point was staged with."),
	MeshAttribute = 2 UMETA(DisplayName = "Mesh Attribute", ToolTip="The collision of the static mesh an attribute points to."),
};

UENUM()
enum class EPCGExBox3DFallback : uint8
{
	Bounds = 0 UMETA(DisplayName = "Use Bounds", ToolTip="Use a simple shape fitted to the point bounds instead."),
	Skip   = 1 UMETA(DisplayName = "Leave Out", ToolTip="Leave the point where it is, and let the others go through it."),
};

namespace PCGExBox3D
{
	class FGeometry;
	struct FGeometrySource;

	/** Where the mesh of a point comes from. */
	struct FMeshSelection
	{
		EPCGExBox3DCollisionSource Source = EPCGExBox3DCollisionSource::Bounds;

		/** Holds the staged entry, or the mesh path. */
		FName AttributeName = NAME_None;
	};

	/**
	 * The collision of every mesh used by the points of a node, each built once. In order: ReadPoints, AddDependencies, then
	 * Capture once the meshes are loaded, and Build. Only Build and Get may run off the game thread.
	 */
	class FMeshLibrary
	{
	public:
		FMeshLibrary();
		~FMeshLibrary();

		/**
		 * Gives each point the index of its mesh, INDEX_NONE if it has none. Moving bodies and colliders get different geometry
		 * out of the same mesh. InUnpacker is only needed for collection maps.
		 */
		TArray<int32> ReadPoints(
			FPCGExContext* InContext, const TSharedRef<PCGExData::FPointIO>& InPoints, const FMeshSelection& InSelection,
			PCGExCollections::FPickUnpacker* InUnpacker, bool bInMoving);

		void AddDependencies(FPCGExContext* InContext) const;

		/** Copies what Build needs out of the loaded meshes. Warns about those without collision. */
		void Capture(FPCGExContext* InContext);

		void Build();

		/** Null for INDEX_NONE, for a mesh without usable collision, and when the scale leaves it no volume. */
		TSharedPtr<const FGeometry> Get(int32 InIndex, const FVector& InScale) const;

	private:
		struct FMesh
		{
			FSoftObjectPath Path;
			bool bMoving = false;
			TUniquePtr<FGeometrySource> Source;
			TSharedPtr<const FGeometry> Geometry;
		};

		int32 Register(const FSoftObjectPath& InPath, bool bInMoving);

		TArray<FMesh> Meshes;
		TMap<TPair<FSoftObjectPath, bool>, int32> Indices;
	};
}
