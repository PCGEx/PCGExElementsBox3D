// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

#pragma once

#include "CoreMinimal.h"
#include "Details/PCGExInputShorthandsDetails.h"

#include "PCGExBox3DCollisionDetails.generated.h"

UENUM()
enum class EPCGExBox3DSourceType : uint8
{
	Shape       = 0 UMETA(DisplayName = "Shape", ToolTip="A simple shape fitted to the point bounds, named by an attribute: Box, Sphere, Capsule, or LeaveOut. Numbers work too, 0 to 3 in that order."),
	Staged      = 1 UMETA(DisplayName = "Staged", ToolTip="The collision of the mesh each point was staged with. Needs the Map pin."),
	MeshPath    = 2 UMETA(DisplayName = "Mesh Path", ToolTip="The collision of the static mesh an attribute points to."),
	Actor       = 3 UMETA(DisplayName = "Actor", ToolTip="The collision of every component of the actor an attribute points to, or of a single component. Taken relative to the actor, then placed on the point."),
	DynamicMesh = 4 UMETA(DisplayName = "Dynamic Mesh", ToolTip="The triangles of the dynamic mesh object, component or actor an attribute points to. Wrapped in a hull for points that move."),
};

UENUM()
enum class EPCGExBox3DSourceUse : uint8
{
	Both      = 0 UMETA(DisplayName = "Points and Colliders", ToolTip="Used on both sides."),
	Points    = 1 UMETA(DisplayName = "Points", ToolTip="Only for the points that are simulated."),
	Colliders = 2 UMETA(DisplayName = "Colliders", ToolTip="Only for points on the Colliders pin."),
};

UENUM()
enum class EPCGExBox3DFallback : uint8
{
	Box      = 0 UMETA(DisplayName = "Box", ToolTip="Fills the bounds."),
	Sphere   = 1 UMETA(DisplayName = "Sphere", ToolTip="As wide as the longest side of the bounds."),
	Capsule  = 2 UMETA(DisplayName = "Capsule", ToolTip="Along the longest side of the bounds."),
	LeaveOut = 3 UMETA(DisplayName = "Leave Out", ToolTip="Leave the point where it is, and let the others go through it."),
};

/** One place to look for the collision of points. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DCollisionSource
{
	GENERATED_BODY()

	FPCGExBox3DCollisionSource() = default;

	explicit FPCGExBox3DCollisionSource(const EPCGExBox3DSourceType InType)
		: Type(InType)
	{
	}

	/** What to look for. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DSourceType Type = EPCGExBox3DSourceType::Staged;

	/** Which points can use this source. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable))
	EPCGExBox3DSourceUse AppliesTo = EPCGExBox3DSourceUse::Both;

	/** Attribute that names the shape. On the points, or else on the data. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Attribute", EditCondition="Type == EPCGExBox3DSourceType::Shape", EditConditionHides))
	FName ShapeAttributeName = FName("CollisionShape");

	/** Staging layers to read. None is the default layer. A point staged on several of them gets the collision of all its meshes together. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_NotOverridable, EditCondition="Type == EPCGExBox3DSourceType::Staged", EditConditionHides))
	TArray<FName> StagingLayers = {NAME_None};

	/** Attribute that holds the path of a static mesh. On the points, or else on the data. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Attribute", EditCondition="Type == EPCGExBox3DSourceType::MeshPath", EditConditionHides))
	FName MeshAttributeName = FName("AssetPath");

	/** Attribute that points to an actor, or to one of its components. On the points, or else on the data. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Attribute", EditCondition="Type == EPCGExBox3DSourceType::Actor", EditConditionHides))
	FName ActorAttributeName = FName("ActorReference");

	/** Only use components whose collision is enabled for physics, so that triggers are left out. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, EditCondition="Type == EPCGExBox3DSourceType::Actor", EditConditionHides))
	bool bOnlyPhysicsCollision = true;

	/** Only use components with this tag. None uses them all. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, EditCondition="Type == EPCGExBox3DSourceType::Actor", EditConditionHides))
	FName ComponentTag = NAME_None;

	/** Also use the actors attached to the actor, and those attached to them. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, EditCondition="Type == EPCGExBox3DSourceType::Actor", EditConditionHides))
	bool bIncludeAttachedActors = false;

	/** Attribute that points to a dynamic mesh object, or to the component or the actor that has it. On the points, or else on the data. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, DisplayName="Attribute", EditCondition="Type == EPCGExBox3DSourceType::DynamicMesh", EditConditionHides))
	FName DynamicMeshAttributeName = FName("DynamicMesh");

	/** For points on the Colliders pin only: use the triangles of the mesh instead of its simple collision, which is often too coarse for small props. More precise, and slower with dense meshes. Triangles only stop what hits their front. Meshes without triangles keep their simple collision, and so do the points that are simulated: triangles cannot move. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = Settings, meta=(PCG_Overridable, EditCondition="AppliesTo != EPCGExBox3DSourceUse::Points && (Type == EPCGExBox3DSourceType::Staged || Type == EPCGExBox3DSourceType::MeshPath || Type == EPCGExBox3DSourceType::Actor)", EditConditionHides))
	FPCGExInputShorthandSelectorBoolean UseComplexCollision = FPCGExInputShorthandSelectorBoolean(FName("UseComplexCollision"), false, false);

	/** Attributes this source reads, by order of use. Only Staged can have several. */
	TArray<FName, TInlineAllocator<2>> GetAttributeNames() const;

	bool IsUsedFor(bool bColliders) const;

	/** Whether this type of source has both kinds of collision to choose from. */
	bool CanUseComplexCollision() const;
};

/** How each point finds its collision. */
USTRUCT(BlueprintType)
struct PCGEXELEMENTSBOX3D_API FPCGExBox3DCollisionDetails
{
	GENERATED_BODY()

	FPCGExBox3DCollisionDetails()
		: Sources({FPCGExBox3DCollisionSource(EPCGExBox3DSourceType::Shape), FPCGExBox3DCollisionSource(EPCGExBox3DSourceType::Staged)})
	{
	}

	/** Where points find their collision, for points and for points on the Colliders pin. Each data uses the first source whose attribute it has. Points without a usable value there go on to the next one their data has, then to the fallback. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Collision", meta=(PCG_Overridable, TitleProperty="Type"))
	TArray<FPCGExBox3DCollisionSource> Sources;

	/** Shape of the points that no source gave a collision to. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Collision", meta=(PCG_Overridable))
	EPCGExBox3DFallback PointFallback = EPCGExBox3DFallback::Box;

	/** Same, for points on the Colliders pin. */
	UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Settings|Collision", meta=(PCG_Overridable))
	EPCGExBox3DFallback ColliderFallback = EPCGExBox3DFallback::Box;

	bool HasStagedSource() const;
};
