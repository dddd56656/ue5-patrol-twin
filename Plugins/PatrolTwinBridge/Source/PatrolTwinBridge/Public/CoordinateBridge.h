// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#pragma once

#include <cmath>

/**
 * Exact pure-math coordinate conversion between:
 *   - ROS 2 REP-103 (ENU / base_footprint): Right-handed, Z-up, meters
 *       +X forward/east, +Y left/north, +Z up
 *       Intrinsic Z-Y-X Euler (roll about +X, pitch about +Y, yaw about +Z) in radians
 *   - Unreal Engine 5 (UE5 world): Left-handed, Z-up, centimeters
 *       +X forward, +Y right, +Z up
 *       FRotator(Pitch, Yaw, Roll) in degrees (R_z(Yaw) * R_y(Pitch) * R_x(Roll))
 *
 * Reflection matrix S = diag(1, -1, 1), scale k = 100.0 cm/m:
 *   Position / linear vel / linear accel:
 *     p_ue = 100 * S * p_ros = (x_ros * 100, -y_ros * 100, z_ros * 100)
 *     p_ros = 0.01 * S * p_ue = (x_ue * 0.01, -y_ue * 0.01, z_ue * 0.01)
 *   Rotation similarity R_ue = S * R_ros * S:
 *     yaw_ue_deg   = -rad2deg(yaw_ros_rad)
 *     pitch_ue_deg = -rad2deg(pitch_ros_rad)
 *     roll_ue_deg  = +rad2deg(roll_ros_rad)
 *   Quaternion (Hamilton, matching UE5 FQuat::MakeFromRotator):
 *     q_ue  = (-q_ros.x, +q_ros.y, -q_ros.z, +q_ros.w)
 *     q_ros = (-q_ue.x,  +q_ue.y,  -q_ue.z,  +q_ue.w)
 *   Angular velocity pseudovector:
 *     w_ue_rad_s = (-w_ros.x, +w_ros.y, -w_ros.z)
 *
 * Compile with -DPATROL_TWIN_STANDALONE_MATH=1 to unit-test the exact formulas
 * without Unreal Header Tool / UE5 headers (used in Docker g++ verification).
 */
namespace PatrolTwinCoord
{
    static constexpr double kMetersToCm = 100.0;
    static constexpr double kCmToMeters = 0.01;
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kRadToDeg = 180.0 / kPi;
    static constexpr double kDegToRad = kPi / 180.0;

    struct Vec3d
    {
        double X = 0.0;
        double Y = 0.0;
        double Z = 0.0;
    };

    struct Quatd
    {
        double X = 0.0;
        double Y = 0.0;
        double Z = 0.0;
        double W = 1.0;
    };

    struct RosRpyRad
    {
        double Roll = 0.0;
        double Pitch = 0.0;
        double Yaw = 0.0;
    };

    struct UeRotatorDeg
    {
        double Pitch = 0.0;
        double Yaw = 0.0;
        double Roll = 0.0;
    };

    struct PoseRos
    {
        Vec3d PositionM;
        Quatd Orientation;
    };

    struct PoseUe
    {
        Vec3d PositionCm;
        Quatd Orientation;
    };

    Vec3d RosPosToUeCm(const Vec3d& RosMeters);
    Vec3d UeCmToRosPos(const Vec3d& UeCentimeters);

    Vec3d RosDirToUe(const Vec3d& RosUnitOrDir);
    Vec3d UeDirToRos(const Vec3d& UeUnitOrDir);

    Vec3d RosAngularVelToUeRadS(const Vec3d& RosOmegaRadS);
    Vec3d UeAngularVelToRosRadS(const Vec3d& UeOmegaRadS);

    double RosYawRadToUeYawDeg(double RosYawRad);
    double UeYawDegToRosYawRad(double UeYawDeg);

    UeRotatorDeg RosRpyRadToUeRotatorDeg(const RosRpyRad& RosRpy);
    RosRpyRad UeRotatorDegToRosRpyRad(const UeRotatorDeg& UeRot);

    Quatd NormalizeQuat(const Quatd& Q);
    Quatd RosQuatToUeQuat(const Quatd& QRos);
    Quatd UeQuatToRosQuat(const Quatd& QUe);

    Quatd RosRpyRadToRosQuat(const RosRpyRad& Rpy);
    RosRpyRad RosQuatToRosRpyRad(const Quatd& Q);

    Quatd UeRotatorDegToUeQuat(const UeRotatorDeg& Rot);
    UeRotatorDeg UeQuatToUeRotatorDeg(const Quatd& Q);

    PoseUe RosPoseToUePose(const PoseRos& RosPose);
    PoseRos UePoseToRosPose(const PoseUe& UePose);
} // namespace PatrolTwinCoord

#if !defined(PATROL_TWIN_STANDALONE_MATH)

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "CoordinateBridge.generated.h"

/**
 * Blueprint & C++ UE5 wrapper around PatrolTwinCoord pure-math conversions.
 */
UCLASS()
class PATROLTWINBRIDGE_API UCoordinateBridgeLibrary : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()

public:
    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector RosPositionToUe(const FVector& RosMeters);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector UePositionToRos(const FVector& UeCentimeters);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector RosDirectionToUe(const FVector& RosDirection);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector UeDirectionToRos(const FVector& UeDirection);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector RosAngularVelocityToUe(const FVector& RosOmegaRadS);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FRotator RosRpyRadToUeRotator(double RollRad, double PitchRad, double YawRad);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FVector UeRotatorToRosRpyRad(const FRotator& UeRotator);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FQuat RosQuatToUeQuat(const FQuat& RosQuat);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FQuat UeQuatToRosQuat(const FQuat& UeQuat);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static FTransform RosPoseToUeTransform(const FVector& RosPositionM, const FQuat& RosOrientation);

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Coordinates")
    static void UeTransformToRosPose(const FTransform& UeTransform, FVector& OutRosPositionM, FQuat& OutRosOrientation);
};

#endif // !PATROL_TWIN_STANDALONE_MATH
