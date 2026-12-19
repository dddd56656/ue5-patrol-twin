// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

using UnrealBuildTool;
using System.Collections.Generic;

public class PatrolTwinUE5EditorTarget : TargetRules
{
    public PatrolTwinUE5EditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.V5;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_4;
        ExtraModuleNames.AddRange(new string[] { "PatrolTwinUE5" });
    }
}
