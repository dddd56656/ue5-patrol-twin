// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

DECLARE_LOG_CATEGORY_EXTERN(LogPatrolTwinUE5, Log, All);

class FPatrolTwinUE5Module : public FDefaultGameModuleImpl
{
public:
    virtual void StartupModule() override;
    virtual void ShutdownModule() override;
};
