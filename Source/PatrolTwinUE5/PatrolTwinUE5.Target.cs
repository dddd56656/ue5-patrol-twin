// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

using UnrealBuildTool;
using System.Collections.Generic;

public class PatrolTwinUE5Target : TargetRules
{
    public PatrolTwinUE5Target(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V5;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_4;
        ExtraModuleNames.AddRange(new string[] { "PatrolTwinUE5" });
    }
}
