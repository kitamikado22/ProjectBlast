// Copyright Epic Games, Inc. All Rights Reserved.

using UnrealBuildTool;
using System.IO;

public class ProjectBlast : ModuleRules
{
	public ProjectBlast(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDefinitions.Add("_CRT_SECURE_NO_WARNINGS");

        PublicDependencyModuleNames.AddRange(new string[] {
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"EnhancedInput",
			"AIModule",
			"StateTreeModule",
			"GameplayStateTreeModule",
			"UMG",
			"Slate",
            "ProceduralMeshComponent",
            "TetGen"
        });

		PrivateDependencyModuleNames.AddRange(new string[] { });

		PublicIncludePaths.AddRange(new string[] {
			"ProjectBlast",
			"ProjectBlast/Variant_Horror",
			"ProjectBlast/Variant_Horror/UI",
			"ProjectBlast/Variant_Shooter",
			"ProjectBlast/Variant_Shooter/AI",
			"ProjectBlast/Variant_Shooter/UI",
			"ProjectBlast/Variant_Shooter/Weapons"
		});

        // Eigen Library
        string EigenPath = Path.Combine(
            ModuleDirectory,
            "..",
            "ThirdParty",
            "Eigen",
            "Include"
        );

        PrivateIncludePaths.Add(EigenPath);

        // Uncomment if you are using Slate UI
        // PrivateDependencyModuleNames.AddRange(new string[] { "Slate", "SlateCore" });

        // Uncomment if you are using online features
        // PrivateDependencyModuleNames.Add("OnlineSubsystem");

        // To include OnlineSubsystemSteam, add it to the plugins section in your uproject file with the Enabled attribute set to true
    }
}
