// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "PatrolTwinBridgeModule.h"

DEFINE_LOG_CATEGORY(LogPatrolTwinBridge);

void FPatrolTwinBridgeModule::StartupModule()
{
    UE_LOG(
        LogPatrolTwinBridge,
        Log,
        TEXT("PatrolTwinBridge loaded (WITH_RCLUE=%d, WITH_COLOSSEUM=%d, WITH_CESIUM=%d)."),
        WITH_RCLUE,
        WITH_COLOSSEUM,
        WITH_CESIUM
    );
}

void FPatrolTwinBridgeModule::ShutdownModule()
{
    UE_LOG(LogPatrolTwinBridge, Log, TEXT("PatrolTwinBridge shutdown."));
}

IMPLEMENT_MODULE(FPatrolTwinBridgeModule, PatrolTwinBridge);
