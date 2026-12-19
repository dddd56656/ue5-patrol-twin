// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "PatrolTwinUE5.h"

DEFINE_LOG_CATEGORY(LogPatrolTwinUE5);

void FPatrolTwinUE5Module::StartupModule()
{
    UE_LOG(LogPatrolTwinUE5, Log, TEXT("PatrolTwinUE5 game module started."));
}

void FPatrolTwinUE5Module::ShutdownModule()
{
    UE_LOG(LogPatrolTwinUE5, Log, TEXT("PatrolTwinUE5 game module shutdown."));
}

IMPLEMENT_PRIMARY_GAME_MODULE(FPatrolTwinUE5Module, PatrolTwinUE5, "PatrolTwinUE5");
