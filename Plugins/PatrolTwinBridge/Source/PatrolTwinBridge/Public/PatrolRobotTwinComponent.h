// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "PatrolRobotTwinComponent.generated.h"

/**
 * Mirrors patrol_interfaces/msg/RobotStatus (superset of OriginBot OriginbotStatus.msg).
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FPatrolRobotStatusMsg
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    FString Mode = TEXT("idle");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    float BatteryVoltage = 12.2f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    float BatteryPercent = 96.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    bool bBuzzerOn = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    bool bLedOn = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    bool bEstopActive = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    bool bObstacleBlocked = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    float MinObstacleDistM = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    float LinearVelocityMps = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    float AngularVelocityRadS = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    int32 CurrentWaypointIndex = 0;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Status")
    FString ActiveTarget;
};

/**
 * Mirrors patrol_route.yaml / data/scene_layout.json waypoint entries (ROS REP-103 meters/radians).
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FPatrolWaypointRos
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    FString Name;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    double X = 0.0;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    double Y = 0.0;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    double YawRad = 0.0;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    FString ExpectedTarget;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    float DwellSec = 2.0f;
};

/**
 * Polygonal Geo-Fence zone in ROS 2 map frame (meters, XY plane).
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FGeoFenceZoneRos
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    FString ZoneId;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    FString ZoneType = TEXT("corridor");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    bool bAllowEntry = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    TArray<FVector2D> PolygonXYMeters;
};

/**
 * Mirrors geometry_msgs/msg/Twist (unstamped — matching Jazzy/Humble parity invariant).
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FPatrolTwistRos
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Motion")
    FVector LinearMps = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Motion")
    FVector AngularRadS = FVector::ZeroVector;
};

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnGeoFenceViolation, const FString&, ZoneId, const FVector&, RosPositionM);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnRobotStatusUpdated, const FPatrolRobotStatusMsg&, Status);

/**
 * ActorComponent bridging a UE5 patrol robot actor with ROS 2 topics:
 *   - Subscribes/applies: /cmd_vel (geometry_msgs/msg/Twist)
 *   - Mirrors/publishes:  /odom (nav_msgs/msg/Odometry), /robot_status (patrol_interfaces/msg/RobotStatus)
 *   - Enforces:           OriginBot-style 0.5s cmd_vel watchdog + polygonal Geo-Fence checks
 *
 * Transport hooks for rapyuta-robotics/rclUE and codexlabsllc/Colosseum are guarded
 * by WITH_RCLUE / WITH_COLOSSEUM so the plugin compiles cleanly even before upstream
 * third-party plugins are cloned.
 */
UCLASS(ClassGroup = (PatrolTwin), meta = (BlueprintSpawnableComponent))
class PATROLTWINBRIDGE_API UPatrolRobotTwinComponent : public UActorComponent
{
    GENERATED_BODY()

public:
    UPatrolRobotTwinComponent();

    // ROS 2 contract topics & frames (single source aligned with Config/ros2_topics.yaml)
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString CmdVelTopic = TEXT("/cmd_vel");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString OdomTopic = TEXT("/odom");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString RobotStatusTopic = TEXT("/robot_status");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString MapFrameId = TEXT("map");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString OdomFrameId = TEXT("odom");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|ROS2")
    FString BaseFrameId = TEXT("base_footprint");

    // Safety limits matching patrol-bot-ros2 real_originbot_x5 / sim_gazebo profiles
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    float MaxLinearSpeedMps = 0.35f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    float MaxAngularSpeedRadS = 1.20f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    float CmdVelTimeoutSec = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    float MinObstacleStopDistM = 0.20f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Safety")
    TArray<FGeoFenceZoneRos> GeoFenceZones;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Mission")
    TArray<FPatrolWaypointRos> Waypoints;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Telemetry")
    float StatusPublishRateHz = 5.0f;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|Telemetry")
    FPatrolRobotStatusMsg CurrentStatus;

    UPROPERTY(BlueprintAssignable, Category = "PatrolTwin|Events")
    FOnGeoFenceViolation OnGeoFenceViolation;

    UPROPERTY(BlueprintAssignable, Category = "PatrolTwin|Events")
    FOnRobotStatusUpdated OnRobotStatusUpdated;

    /** Apply incoming /odom pose in ROS 2 REP-103 meters/quaternion to the owning UE5 Actor. */
    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|ROS2")
    void ApplyRosOdomPose(const FVector& RosPositionM, const FQuat& RosOrientation, const FPatrolTwistRos& RosTwist);

    /** Submit incoming /cmd_vel command (clamped to safety limits, resets watchdog). */
    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|ROS2")
    void ApplyRosCmdVel(const FPatrolTwistRos& RosTwist);

    /** Mirror /robot_status telemetry payload into local twin state. */
    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|ROS2")
    void UpdateRobotStatus(const FPatrolRobotStatusMsg& InStatus);

    /** Export current owning Actor pose to ROS 2 REP-103 meters/quaternion. */
    UFUNCTION(BlueprintPure, Category = "PatrolTwin|ROS2")
    void GetCurrentRosOdomPose(FVector& OutRosPositionM, FQuat& OutRosOrientation) const;

    /** Serialize waypoints + current telemetry/battery status to JSON for rclUE or companion bridge. */
    UFUNCTION(BlueprintPure, Category = "PatrolTwin|ROS2")
    FString BuildTelemetryJson() const;

    /** Ray-casting point-in-polygon check against configured Geo-Fence zones. */
    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Safety")
    bool IsRosPositionAllowedByGeoFence(const FVector& RosPositionM, FString& OutViolatedZoneId) const;

    /** Load waypoints and Geo-Fence zones from data/scene_layout.json. */
    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|Mission")
    bool LoadMissionFromSceneLayout(const FString& RelativeOrAbsoluteJsonPath);

    static bool IsPointInPolygon2D(const FVector2D& Point, const TArray<FVector2D>& Polygon);

protected:
    virtual void BeginPlay() override;
    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
    FPatrolTwistRos PendingCmdVel;
    float TimeSinceLastCmdVelSec = 999.0f;
    float TelemetryAccumSec = 0.0f;
    bool bHasLastGeoFenceViolation = false;
    FString LastViolatedZoneId;

    void InitializeTransportBackends();
    void StepKinematics(float DeltaTime);
    void CheckBatteryAndHealth(float DeltaTime);
};
