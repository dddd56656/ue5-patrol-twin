// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

using System.IO;
using UnrealBuildTool;

public class PatrolTwinBridge : ModuleRules
{
    public PatrolTwinBridge(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[]
        {
            "Core",
            "CoreUObject",
            "Engine",
            "Json",
            "JsonUtilities"
        });

        PrivateDependencyModuleNames.AddRange(new string[]
        {
            "Slate",
            "SlateCore"
        });

        // Locate project Plugins/ directory (this file sits in Plugins/PatrolTwinBridge/Source/PatrolTwinBridge/)
        string ProjectPluginsDir = Path.GetFullPath(Path.Combine(ModuleDirectory, "..", "..", ".."));

        // Optional rclUE (rapyuta-robotics/rclUE) native ROS 2 rcl client integration
        string RclUeDescriptor = Path.Combine(ProjectPluginsDir, "rclUE", "rclUE.uplugin");
        if (File.Exists(RclUeDescriptor))
        {
            PublicDefinitions.Add("WITH_RCLUE=1");
            PrivateDependencyModuleNames.Add("rclUE");
        }
        else
        {
            PublicDefinitions.Add("WITH_RCLUE=0");
        }

        // Optional Colosseum (codexlabsllc/Colosseum) UE5 AirSim fork integration
        string ColosseumDescriptor = Path.Combine(ProjectPluginsDir, "Colosseum", "Unreal", "Plugins", "AirSim", "AirSim.uplugin");
        string AirSimDescriptor = Path.Combine(ProjectPluginsDir, "AirSim", "AirSim.uplugin");
        if (File.Exists(AirSimDescriptor) || File.Exists(ColosseumDescriptor))
        {
            PublicDefinitions.Add("WITH_COLOSSEUM=1");
            PrivateDependencyModuleNames.Add("AirSim");
        }
        else
        {
            PublicDefinitions.Add("WITH_COLOSSEUM=0");
        }

        // Optional Cesium for Unreal (CesiumGS/cesium-unreal) 3D Tiles georeferencing
        string CesiumDescriptor = Path.Combine(ProjectPluginsDir, "CesiumForUnreal", "CesiumForUnreal.uplugin");
        string CesiumAltDescriptor = Path.Combine(ProjectPluginsDir, "cesium-unreal", "CesiumForUnreal.uplugin");
        if (File.Exists(CesiumDescriptor) || File.Exists(CesiumAltDescriptor))
        {
            PublicDefinitions.Add("WITH_CESIUM=1");
        }
        else
        {
            PublicDefinitions.Add("WITH_CESIUM=0");
        }
    }
}
