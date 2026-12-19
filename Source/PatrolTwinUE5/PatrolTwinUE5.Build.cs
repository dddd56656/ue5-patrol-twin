// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

using UnrealBuildTool;

public class PatrolTwinUE5 : ModuleRules
{
    public PatrolTwinUE5(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[]
        {
            "Core",
            "CoreUObject",
            "Engine",
            "InputCore",
            "EnhancedInput",
            "PatrolTwinBridge"
        });

        PrivateDependencyModuleNames.AddRange(new string[]
        {
            "Json",
            "JsonUtilities"
        });
    }
}
