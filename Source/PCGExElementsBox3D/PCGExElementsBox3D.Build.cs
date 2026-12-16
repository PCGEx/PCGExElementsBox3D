// Copyright 2026 Timothé Lapetite and contributors
// Released under the MIT license https://opensource.org/license/MIT/

using System;
using System.IO;
using UnrealBuildTool;

public class PCGExElementsBox3D : ModuleRules
{
	public PCGExElementsBox3D(ReadOnlyTargetRules Target) : base(Target)
	{
		bool bNoPCH = System.Environment.GetEnvironmentVariable("PCGEX_NO_PCH") == "1" || File.Exists(Path.Combine(ModuleDirectory, "..", "..", "Config", ".noPCH"));
		PCHUsage = bNoPCH ? PCHUsageMode.NoPCHs : PCHUsageMode.UseExplicitOrSharedPCHs;

		// C++ only: Box3D repeats static function names across its C files.
		UnityFileTypes = UnityFileType.Cpp;
		bUseUnity = false; // PCGEx Minify: sources ship as merged translation units
		MinSourceFilesForUnityBuildOverride = 4;
		PrecompileForTargets = PrecompileTargetsType.Any;
		ShortName = "PCGExBox3D";

		CStandard = CStandardVersion.C17;

		// Simulations are only reproducible with precise maths, and game targets default to fast maths on MSVC.
		FPSemantics = FPSemanticsMode.Precise;

		string ThirdPartyPath = Path.Combine(ModuleDirectory, "..", "ThirdParty");
		PrivateIncludePaths.AddRange(
			new string[]
			{
				Path.Combine(ModuleDirectory, "Private"),
				ThirdPartyPath,
				Path.Combine(ThirdPartyPath, "Box3D", "include"),
			}
		);

		PublicDependencyModuleNames.AddRange(
			new[]
			{
				"Chaos", // triangle meshes of complex collision
				"Core",
				"CoreUObject",
				"Engine",
				"PCG",
				"PCGExCollections",
				"PCGExCore",
				"PCGExElementsTensors",
				"PCGExFilters",
				"PCGExFoundations",
				"PCGExGraphs",
			}
		);

		PrivateDependencyModuleNames.AddRange(
			new string[]
			{
				"GeometryCore", // FDynamicMesh3
				"GeometryFramework", // UDynamicMesh
				"PhysicsCore", // UBodySetupCore
			}
		);
	}
}
