// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "CoordinateBridge.h"

#include <algorithm>
#include <cmath>

namespace PatrolTwinCoord
{
    Vec3d RosPosToUeCm(const Vec3d& RosMeters)
    {
        return Vec3d{
            RosMeters.X * kMetersToCm,
            -RosMeters.Y * kMetersToCm,
            RosMeters.Z * kMetersToCm
        };
    }

    Vec3d UeCmToRosPos(const Vec3d& UeCentimeters)
    {
        return Vec3d{
            UeCentimeters.X * kCmToMeters,
            -UeCentimeters.Y * kCmToMeters,
            UeCentimeters.Z * kCmToMeters
        };
    }

    Vec3d RosDirToUe(const Vec3d& RosUnitOrDir)
    {
        return Vec3d{RosUnitOrDir.X, -RosUnitOrDir.Y, RosUnitOrDir.Z};
    }

    Vec3d UeDirToRos(const Vec3d& UeUnitOrDir)
    {
        return Vec3d{UeUnitOrDir.X, -UeUnitOrDir.Y, UeUnitOrDir.Z};
    }

    Vec3d RosAngularVelToUeRadS(const Vec3d& RosOmegaRadS)
    {
        return Vec3d{-RosOmegaRadS.X, RosOmegaRadS.Y, -RosOmegaRadS.Z};
    }

    Vec3d UeAngularVelToRosRadS(const Vec3d& UeOmegaRadS)
    {
        return Vec3d{-UeOmegaRadS.X, UeOmegaRadS.Y, -UeOmegaRadS.Z};
    }

    double RosYawRadToUeYawDeg(double RosYawRad)
    {
        return -RosYawRad * kRadToDeg;
    }

    double UeYawDegToRosYawRad(double UeYawDeg)
    {
        return -UeYawDeg * kDegToRad;
    }

    UeRotatorDeg RosRpyRadToUeRotatorDeg(const RosRpyRad& RosRpy)
    {
        return UeRotatorDeg{
            -RosRpy.Pitch * kRadToDeg,
            -RosRpy.Yaw * kRadToDeg,
            RosRpy.Roll * kRadToDeg
        };
    }

    RosRpyRad UeRotatorDegToRosRpyRad(const UeRotatorDeg& UeRot)
    {
        return RosRpyRad{
            UeRot.Roll * kDegToRad,
            -UeRot.Pitch * kDegToRad,
            -UeRot.Yaw * kDegToRad
        };
    }

    Quatd NormalizeQuat(const Quatd& Q)
    {
        const double NormSq = Q.X * Q.X + Q.Y * Q.Y + Q.Z * Q.Z + Q.W * Q.W;
        if (NormSq <= 1e-24 || !std::isfinite(NormSq))
        {
            return Quatd{0.0, 0.0, 0.0, 1.0};
        }
        const double InvNorm = 1.0 / std::sqrt(NormSq);
        return Quatd{Q.X * InvNorm, Q.Y * InvNorm, Q.Z * InvNorm, Q.W * InvNorm};
    }

    Quatd RosQuatToUeQuat(const Quatd& QRos)
    {
        const Quatd N = NormalizeQuat(QRos);
        return Quatd{-N.X, N.Y, -N.Z, N.W};
    }

    Quatd UeQuatToRosQuat(const Quatd& QUe)
    {
        const Quatd N = NormalizeQuat(QUe);
        return Quatd{-N.X, N.Y, -N.Z, N.W};
    }

    Quatd RosRpyRadToRosQuat(const RosRpyRad& Rpy)
    {
        const double HR = 0.5 * Rpy.Roll;
        const double HP = 0.5 * Rpy.Pitch;
        const double HY = 0.5 * Rpy.Yaw;
        const double SR = std::sin(HR), CR = std::cos(HR);
        const double SP = std::sin(HP), CP = std::cos(HP);
        const double SY = std::sin(HY), CY = std::cos(HY);

        // Intrinsic Z-Y-X: R = Rz(yaw) * Ry(pitch) * Rx(roll)
        return NormalizeQuat(Quatd{
            SR * CP * CY - CR * SP * SY,
            CR * SP * CY + SR * CP * SY,
            CR * CP * SY - SR * SP * CY,
            CR * CP * CY + SR * SP * SY
        });
    }

    RosRpyRad RosQuatToRosRpyRad(const Quatd& Q)
    {
        const Quatd N = NormalizeQuat(Q);
        const double SinR = 2.0 * (N.W * N.X + N.Y * N.Z);
        const double CosR = 1.0 - 2.0 * (N.X * N.X + N.Y * N.Y);
        const double Roll = std::atan2(SinR, CosR);

        const double SinP = std::clamp(2.0 * (N.W * N.Y - N.Z * N.X), -1.0, 1.0);
        const double Pitch = std::asin(SinP);

        const double SinY = 2.0 * (N.W * N.Z + N.X * N.Y);
        const double CosY = 1.0 - 2.0 * (N.Y * N.Y + N.Z * N.Z);
        const double Yaw = std::atan2(SinY, CosY);

        return RosRpyRad{Roll, Pitch, Yaw};
    }

    Quatd UeRotatorDegToUeQuat(const UeRotatorDeg& Rot)
    {
        // Matches Unreal Engine 5 FQuat::FQuat(const FRotator&) exact formula.
        const double HP = 0.5 * Rot.Pitch * kDegToRad;
        const double HY = 0.5 * Rot.Yaw * kDegToRad;
        const double HR = 0.5 * Rot.Roll * kDegToRad;
        const double SP = std::sin(HP), CP = std::cos(HP);
        const double SY = std::sin(HY), CY = std::cos(HY);
        const double SR = std::sin(HR), CR = std::cos(HR);

        return NormalizeQuat(Quatd{
            CR * SP * SY - SR * CP * CY,
            -CR * SP * CY - SR * CP * SY,
            CR * CP * SY - SR * SP * CY,
            CR * CP * CY + SR * SP * SY
        });
    }

    UeRotatorDeg UeQuatToUeRotatorDeg(const Quatd& Q)
    {
        const RosRpyRad Rpy = RosQuatToRosRpyRad(UeQuatToRosQuat(Q));
        return RosRpyRadToUeRotatorDeg(Rpy);
    }

    PoseUe RosPoseToUePose(const PoseRos& RosPose)
    {
        return PoseUe{
            RosPosToUeCm(RosPose.PositionM),
            RosQuatToUeQuat(RosPose.Orientation)
        };
    }

    PoseRos UePoseToRosPose(const PoseUe& UePose)
    {
        return PoseRos{
            UeCmToRosPos(UePose.PositionCm),
            UeQuatToRosQuat(UePose.Orientation)
        };
    }
} // namespace PatrolTwinCoord

#if !defined(PATROL_TWIN_STANDALONE_MATH)

FVector UCoordinateBridgeLibrary::RosPositionToUe(const FVector& RosMeters)
{
    const PatrolTwinCoord::Vec3d Out = PatrolTwinCoord::RosPosToUeCm({RosMeters.X, RosMeters.Y, RosMeters.Z});
    return FVector(Out.X, Out.Y, Out.Z);
}

FVector UCoordinateBridgeLibrary::UePositionToRos(const FVector& UeCentimeters)
{
    const PatrolTwinCoord::Vec3d Out = PatrolTwinCoord::UeCmToRosPos({UeCentimeters.X, UeCentimeters.Y, UeCentimeters.Z});
    return FVector(Out.X, Out.Y, Out.Z);
}

FVector UCoordinateBridgeLibrary::RosDirectionToUe(const FVector& RosDirection)
{
    const PatrolTwinCoord::Vec3d Out = PatrolTwinCoord::RosDirToUe({RosDirection.X, RosDirection.Y, RosDirection.Z});
    return FVector(Out.X, Out.Y, Out.Z);
}

FVector UCoordinateBridgeLibrary::UeDirectionToRos(const FVector& UeDirection)
{
    const PatrolTwinCoord::Vec3d Out = PatrolTwinCoord::UeDirToRos({UeDirection.X, UeDirection.Y, UeDirection.Z});
    return FVector(Out.X, Out.Y, Out.Z);
}

FVector UCoordinateBridgeLibrary::RosAngularVelocityToUe(const FVector& RosOmegaRadS)
{
    const PatrolTwinCoord::Vec3d Out = PatrolTwinCoord::RosAngularVelToUeRadS({RosOmegaRadS.X, RosOmegaRadS.Y, RosOmegaRadS.Z});
    return FVector(Out.X, Out.Y, Out.Z);
}

FRotator UCoordinateBridgeLibrary::RosRpyRadToUeRotator(double RollRad, double PitchRad, double YawRad)
{
    const PatrolTwinCoord::UeRotatorDeg Out = PatrolTwinCoord::RosRpyRadToUeRotatorDeg({RollRad, PitchRad, YawRad});
    return FRotator(Out.Pitch, Out.Yaw, Out.Roll);
}

FVector UCoordinateBridgeLibrary::UeRotatorToRosRpyRad(const FRotator& UeRotator)
{
    const PatrolTwinCoord::RosRpyRad Out = PatrolTwinCoord::UeRotatorDegToRosRpyRad({UeRotator.Pitch, UeRotator.Yaw, UeRotator.Roll});
    return FVector(Out.Roll, Out.Pitch, Out.Yaw);
}

FQuat UCoordinateBridgeLibrary::RosQuatToUeQuat(const FQuat& RosQuat)
{
    const PatrolTwinCoord::Quatd Out = PatrolTwinCoord::RosQuatToUeQuat({RosQuat.X, RosQuat.Y, RosQuat.Z, RosQuat.W});
    return FQuat(Out.X, Out.Y, Out.Z, Out.W);
}

FQuat UCoordinateBridgeLibrary::UeQuatToRosQuat(const FQuat& UeQuat)
{
    const PatrolTwinCoord::Quatd Out = PatrolTwinCoord::UeQuatToRosQuat({UeQuat.X, UeQuat.Y, UeQuat.Z, UeQuat.W});
    return FQuat(Out.X, Out.Y, Out.Z, Out.W);
}

FTransform UCoordinateBridgeLibrary::RosPoseToUeTransform(const FVector& RosPositionM, const FQuat& RosOrientation)
{
    return FTransform(
        RosQuatToUeQuat(RosOrientation),
        RosPositionToUe(RosPositionM),
        FVector::OneVector
    );
}

void UCoordinateBridgeLibrary::UeTransformToRosPose(const FTransform& UeTransform, FVector& OutRosPositionM, FQuat& OutRosOrientation)
{
    OutRosPositionM = UePositionToRos(UeTransform.GetLocation());
    OutRosOrientation = UeQuatToRosQuat(UeTransform.GetRotation());
}

#endif // !PATROL_TWIN_STANDALONE_MATH
