// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "PatrolRobotTwinComponent.h"

#include "CoordinateBridge.h"
#include "PatrolTwinBridgeModule.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

#if WITH_RCLUE
// Include rapyuta-robotics/rclUE headers when cloned into Plugins/rclUE
// #include "ROS2NodeComponent.h"
// #include "ROS2Publisher.h"
// #include "ROS2Subscriber.h"
#endif

#if WITH_COLOSSEUM
// Include codexlabsllc/Colosseum headers when cloned into Plugins/Colosseum or Plugins/AirSim
// #include "AirBlueprintLib.h"
#endif

UPatrolRobotTwinComponent::UPatrolRobotTwinComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
}

void UPatrolRobotTwinComponent::BeginPlay()
{
    Super::BeginPlay();
    InitializeTransportBackends();

    // Auto-load canonical mission layout if inspector arrays are empty
    if (Waypoints.Num() == 0 && GeoFenceZones.Num() == 0)
    {
        LoadMissionFromSceneLayout(TEXT("data/scene_layout.json"));
    }
}

void UPatrolRobotTwinComponent::InitializeTransportBackends()
{
#if WITH_RCLUE
    UE_LOG(LogPatrolTwinBridge, Log, TEXT("UPatrolRobotTwinComponent: WITH_RCLUE=1; attach UROS2NodeComponent to bind %s, %s, %s."),
        *CmdVelTopic, *OdomTopic, *RobotStatusTopic);
#else
    UE_LOG(LogPatrolTwinBridge, Log, TEXT("UPatrolRobotTwinComponent: WITH_RCLUE=0; running in offline/JSON-bridge mirror mode."));
#endif

#if WITH_COLOSSEUM
    UE_LOG(LogPatrolTwinBridge, Log, TEXT("UPatrolRobotTwinComponent: WITH_COLOSSEUM=1; Colosseum bridge hook enabled."));
#endif
}

void UPatrolRobotTwinComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    TimeSinceLastCmdVelSec += DeltaTime;
    if (TimeSinceLastCmdVelSec > CmdVelTimeoutSec || CurrentStatus.bEstopActive || CurrentStatus.bObstacleBlocked)
    {
        PendingCmdVel = FPatrolTwistRos{};
    }

    StepKinematics(DeltaTime);
    CheckBatteryAndHealth(DeltaTime);

    TelemetryAccumSec += DeltaTime;
    const float PublishInterval = (StatusPublishRateHz > 0.0f) ? (1.0f / StatusPublishRateHz) : 0.2f;
    if (TelemetryAccumSec >= PublishInterval)
    {
        TelemetryAccumSec = 0.0f;
        OnRobotStatusUpdated.Broadcast(CurrentStatus);
    }
}

void UPatrolRobotTwinComponent::StepKinematics(float DeltaTime)
{
    AActor* Owner = GetOwner();
    if (!Owner)
    {
        return;
    }

    const float LinearX = PendingCmdVel.LinearMps.X;
    const float AngularZ = PendingCmdVel.AngularRadS.Z;
    if (FMath::Abs(LinearX) <= KINDA_SMALL_NUMBER && FMath::Abs(AngularZ) <= KINDA_SMALL_NUMBER)
    {
        CurrentStatus.LinearVelocityMps = 0.0f;
        CurrentStatus.AngularVelocityRadS = 0.0f;
        return;
    }

    FVector RosPosM;
    FQuat RosQuat;
    GetCurrentRosOdomPose(RosPosM, RosQuat);

    const PatrolTwinCoord::RosRpyRad Rpy = PatrolTwinCoord::RosQuatToRosRpyRad({RosQuat.X, RosQuat.Y, RosQuat.Z, RosQuat.W});
    const double NewYaw = Rpy.Yaw + static_cast<double>(AngularZ) * static_cast<double>(DeltaTime);
    const FVector ProposedPosM(
        RosPosM.X + static_cast<double>(LinearX) * FMath::Cos(NewYaw) * static_cast<double>(DeltaTime),
        RosPosM.Y + static_cast<double>(LinearX) * FMath::Sin(NewYaw) * static_cast<double>(DeltaTime),
        RosPosM.Z
    );

    FString ViolatedZone;
    if (!IsRosPositionAllowedByGeoFence(ProposedPosM, ViolatedZone))
    {
        PendingCmdVel = FPatrolTwistRos{};
        CurrentStatus.bEstopActive = true;
        CurrentStatus.Mode = TEXT("emergency_stop");
        CurrentStatus.LinearVelocityMps = 0.0f;
        CurrentStatus.AngularVelocityRadS = 0.0f;
        if (!bHasLastGeoFenceViolation || LastViolatedZoneId != ViolatedZone)
        {
            bHasLastGeoFenceViolation = true;
            LastViolatedZoneId = ViolatedZone;
            OnGeoFenceViolation.Broadcast(ViolatedZone, ProposedPosM);
        }
        return;
    }

    bHasLastGeoFenceViolation = false;
    LastViolatedZoneId.Reset();

    const PatrolTwinCoord::Quatd NewRosQuat = PatrolTwinCoord::RosRpyRadToRosQuat({Rpy.Roll, Rpy.Pitch, NewYaw});
    ApplyRosOdomPose(ProposedPosM, FQuat(NewRosQuat.X, NewRosQuat.Y, NewRosQuat.Z, NewRosQuat.W), PendingCmdVel);
}

void UPatrolRobotTwinComponent::CheckBatteryAndHealth(float DeltaTime)
{
    // Simple deterministic discharge model matching OriginBot 3S LiPo range (10.5V..12.6V)
    const bool bMoving = FMath::Abs(CurrentStatus.LinearVelocityMps) > 1e-3f || FMath::Abs(CurrentStatus.AngularVelocityRadS) > 1e-3f;
    const float DrainPctPerSec = bMoving ? 0.025f : 0.004f;
    CurrentStatus.BatteryPercent = FMath::Clamp(CurrentStatus.BatteryPercent - DrainPctPerSec * DeltaTime, 0.0f, 100.0f);
    CurrentStatus.BatteryVoltage = FMath::Lerp(10.5f, 12.6f, CurrentStatus.BatteryPercent / 100.0f);
}

void UPatrolRobotTwinComponent::ApplyRosOdomPose(const FVector& RosPositionM, const FQuat& RosOrientation, const FPatrolTwistRos& RosTwist)
{
    AActor* Owner = GetOwner();
    if (!Owner)
    {
        return;
    }

    const FTransform UeTransform = UCoordinateBridgeLibrary::RosPoseToUeTransform(RosPositionM, RosOrientation);
    Owner->SetActorLocationAndRotation(UeTransform.GetLocation(), UeTransform.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);

    CurrentStatus.LinearVelocityMps = static_cast<float>(RosTwist.LinearMps.X);
    CurrentStatus.AngularVelocityRadS = static_cast<float>(RosTwist.AngularRadS.Z);

    FString ViolatedZone;
    if (!IsRosPositionAllowedByGeoFence(RosPositionM, ViolatedZone))
    {
        OnGeoFenceViolation.Broadcast(ViolatedZone, RosPositionM);
    }
}

void UPatrolRobotTwinComponent::ApplyRosCmdVel(const FPatrolTwistRos& RosTwist)
{
    if (!FMath::IsFinite(RosTwist.LinearMps.X) || !FMath::IsFinite(RosTwist.AngularRadS.Z))
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("Ignoring non-finite /cmd_vel command."));
        PendingCmdVel = FPatrolTwistRos{};
        return;
    }

    PendingCmdVel.LinearMps.X = FMath::Clamp(static_cast<float>(RosTwist.LinearMps.X), -MaxLinearSpeedMps, MaxLinearSpeedMps);
    PendingCmdVel.LinearMps.Y = 0.0;
    PendingCmdVel.LinearMps.Z = 0.0;
    PendingCmdVel.AngularRadS.X = 0.0;
    PendingCmdVel.AngularRadS.Y = 0.0;
    PendingCmdVel.AngularRadS.Z = FMath::Clamp(static_cast<float>(RosTwist.AngularRadS.Z), -MaxAngularSpeedRadS, MaxAngularSpeedRadS);
    TimeSinceLastCmdVelSec = 0.0f;
}

void UPatrolRobotTwinComponent::UpdateRobotStatus(const FPatrolRobotStatusMsg& InStatus)
{
    CurrentStatus = InStatus;
    OnRobotStatusUpdated.Broadcast(CurrentStatus);
}

void UPatrolRobotTwinComponent::GetCurrentRosOdomPose(FVector& OutRosPositionM, FQuat& OutRosOrientation) const
{
    const AActor* Owner = GetOwner();
    if (!Owner)
    {
        OutRosPositionM = FVector::ZeroVector;
        OutRosOrientation = FQuat::Identity;
        return;
    }

    UCoordinateBridgeLibrary::UeTransformToRosPose(Owner->GetActorTransform(), OutRosPositionM, OutRosOrientation);
}

FString UPatrolRobotTwinComponent::BuildTelemetryJson() const
{
    FVector RosPosM;
    FQuat RosQuat;
    GetCurrentRosOdomPose(RosPosM, RosQuat);

    const TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
    Root->SetStringField(TEXT("frame_id"), MapFrameId);
    Root->SetStringField(TEXT("odom_frame_id"), OdomFrameId);
    Root->SetStringField(TEXT("child_frame_id"), BaseFrameId);

    const TSharedRef<FJsonObject> PoseObj = MakeShared<FJsonObject>();
    PoseObj->SetNumberField(TEXT("x"), RosPosM.X);
    PoseObj->SetNumberField(TEXT("y"), RosPosM.Y);
    PoseObj->SetNumberField(TEXT("z"), RosPosM.Z);
    PoseObj->SetNumberField(TEXT("qx"), RosQuat.X);
    PoseObj->SetNumberField(TEXT("qy"), RosQuat.Y);
    PoseObj->SetNumberField(TEXT("qz"), RosQuat.Z);
    PoseObj->SetNumberField(TEXT("qw"), RosQuat.W);
    Root->SetObjectField(TEXT("odom_pose"), PoseObj);

    const TSharedRef<FJsonObject> StatusObj = MakeShared<FJsonObject>();
    StatusObj->SetStringField(TEXT("mode"), CurrentStatus.Mode);
    StatusObj->SetNumberField(TEXT("battery_voltage"), CurrentStatus.BatteryVoltage);
    StatusObj->SetNumberField(TEXT("battery_percent"), CurrentStatus.BatteryPercent);
    StatusObj->SetBoolField(TEXT("buzzer_on"), CurrentStatus.bBuzzerOn);
    StatusObj->SetBoolField(TEXT("led_on"), CurrentStatus.bLedOn);
    StatusObj->SetBoolField(TEXT("estop_active"), CurrentStatus.bEstopActive);
    StatusObj->SetBoolField(TEXT("obstacle_blocked"), CurrentStatus.bObstacleBlocked);
    StatusObj->SetNumberField(TEXT("min_obstacle_dist"), CurrentStatus.MinObstacleDistM);
    StatusObj->SetNumberField(TEXT("linear_velocity"), CurrentStatus.LinearVelocityMps);
    StatusObj->SetNumberField(TEXT("angular_velocity"), CurrentStatus.AngularVelocityRadS);
    StatusObj->SetNumberField(TEXT("current_waypoint_index"), CurrentStatus.CurrentWaypointIndex);
    StatusObj->SetStringField(TEXT("active_target"), CurrentStatus.ActiveTarget);
    Root->SetObjectField(TEXT("robot_status"), StatusObj);

    TArray<TSharedPtr<FJsonValue>> WpArray;
    for (const FPatrolWaypointRos& Wp : Waypoints)
    {
        const TSharedRef<FJsonObject> WpObj = MakeShared<FJsonObject>();
        WpObj->SetStringField(TEXT("name"), Wp.Name);
        WpObj->SetNumberField(TEXT("x"), Wp.X);
        WpObj->SetNumberField(TEXT("y"), Wp.Y);
        WpObj->SetNumberField(TEXT("yaw_rad"), Wp.YawRad);
        WpObj->SetStringField(TEXT("expected_target"), Wp.ExpectedTarget);
        WpObj->SetNumberField(TEXT("dwell_sec"), Wp.DwellSec);
        WpArray.Add(MakeShared<FJsonValueObject>(WpObj));
    }
    Root->SetArrayField(TEXT("waypoints"), WpArray);

    FString Output;
    const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Output);
    FJsonSerializer::Serialize(Root, Writer);
    return Output;
}

bool UPatrolRobotTwinComponent::IsPointInPolygon2D(const FVector2D& Point, const TArray<FVector2D>& Polygon)
{
    const int32 Count = Polygon.Num();
    if (Count < 3)
    {
        return false;
    }

    bool bInside = false;
    for (int32 i = 0, j = Count - 1; i < Count; j = i++)
    {
        const FVector2D& A = Polygon[i];
        const FVector2D& B = Polygon[j];
        const bool bCrossesY = (A.Y > Point.Y) != (B.Y > Point.Y);
        if (bCrossesY)
        {
            const double IntersectX = (B.X - A.X) * (Point.Y - A.Y) / (B.Y - A.Y) + A.X;
            if (Point.X < IntersectX)
            {
                bInside = !bInside;
            }
        }
    }
    return bInside;
}

bool UPatrolRobotTwinComponent::IsRosPositionAllowedByGeoFence(const FVector& RosPositionM, FString& OutViolatedZoneId) const
{
    OutViolatedZoneId.Reset();
    const FVector2D Pt(RosPositionM.X, RosPositionM.Y);

    bool bInsideAnyAllowedZone = false;
    bool bHasAllowedZone = false;

    for (const FGeoFenceZoneRos& Zone : GeoFenceZones)
    {
        if (Zone.PolygonXYMeters.Num() < 3)
        {
            continue;
        }
        const bool bInside = IsPointInPolygon2D(Pt, Zone.PolygonXYMeters);
        if (!Zone.bAllowEntry && bInside)
        {
            OutViolatedZoneId = Zone.ZoneId;
            return false;
        }
        if (Zone.bAllowEntry)
        {
            bHasAllowedZone = true;
            if (bInside)
            {
                bInsideAnyAllowedZone = true;
            }
        }
    }

    if (bHasAllowedZone && !bInsideAnyAllowedZone)
    {
        OutViolatedZoneId = TEXT("outside_allowed_geofence");
        return false;
    }
    return true;
}

bool UPatrolRobotTwinComponent::LoadMissionFromSceneLayout(const FString& RelativeOrAbsoluteJsonPath)
{
    const FString FullPath = FPaths::IsRelative(RelativeOrAbsoluteJsonPath)
        ? FPaths::Combine(FPaths::ProjectDir(), RelativeOrAbsoluteJsonPath)
        : RelativeOrAbsoluteJsonPath;

    FString JsonText;
    if (!FFileHelper::LoadFileToString(JsonText, *FullPath))
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("Failed to read scene layout JSON: %s"), *FullPath);
        return false;
    }

    TSharedPtr<FJsonObject> Root;
    const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(JsonText);
    if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("Failed to parse scene layout JSON: %s"), *FullPath);
        return false;
    }

    Waypoints.Reset();
    const TArray<TSharedPtr<FJsonValue>>* WpArr = nullptr;
    if (Root->TryGetArrayField(TEXT("waypoints"), WpArr) && WpArr)
    {
        for (const TSharedPtr<FJsonValue>& Val : *WpArr)
        {
            const TSharedPtr<FJsonObject> Obj = Val->AsObject();
            if (!Obj.IsValid())
            {
                continue;
            }
            FPatrolWaypointRos Wp;
            Obj->TryGetStringField(TEXT("name"), Wp.Name);
            Obj->TryGetNumberField(TEXT("x"), Wp.X);
            Obj->TryGetNumberField(TEXT("y"), Wp.Y);
            Obj->TryGetNumberField(TEXT("yaw_rad"), Wp.YawRad);
            Obj->TryGetStringField(TEXT("expected_target"), Wp.ExpectedTarget);
            double Dwell = 2.0;
            if (Obj->TryGetNumberField(TEXT("dwell_sec"), Dwell))
            {
                Wp.DwellSec = static_cast<float>(Dwell);
            }
            Waypoints.Add(Wp);
        }
    }

    GeoFenceZones.Reset();
    const TArray<TSharedPtr<FJsonValue>>* ZoneArr = nullptr;
    if (Root->TryGetArrayField(TEXT("geofence_zones"), ZoneArr) && ZoneArr)
    {
        for (const TSharedPtr<FJsonValue>& Val : *ZoneArr)
        {
            const TSharedPtr<FJsonObject> Obj = Val->AsObject();
            if (!Obj.IsValid())
            {
                continue;
            }
            FGeoFenceZoneRos Zone;
            Obj->TryGetStringField(TEXT("zone_id"), Zone.ZoneId);
            Obj->TryGetStringField(TEXT("zone_type"), Zone.ZoneType);
            Obj->TryGetBoolField(TEXT("allow_entry"), Zone.bAllowEntry);

            const TArray<TSharedPtr<FJsonValue>>* PolyArr = nullptr;
            if (Obj->TryGetArrayField(TEXT("polygon"), PolyArr) && PolyArr)
            {
                for (const TSharedPtr<FJsonValue>& PtVal : *PolyArr)
                {
                    const TArray<TSharedPtr<FJsonValue>>* Pair = nullptr;
                    if (PtVal->TryGetArray(Pair) && Pair && Pair->Num() >= 2)
                    {
                        Zone.PolygonXYMeters.Add(FVector2D((*Pair)[0]->AsNumber(), (*Pair)[1]->AsNumber()));
                    }
                }
            }
            GeoFenceZones.Add(Zone);
        }
    }

    UE_LOG(LogPatrolTwinBridge, Log, TEXT("Loaded %d waypoints and %d geo-fence zones from %s"),
        Waypoints.Num(), GeoFenceZones.Num(), *FullPath);
    return true;
}
