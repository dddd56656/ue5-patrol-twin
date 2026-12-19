// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "PatrolLiDARComponent.h"

#include "CoordinateBridge.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

UPatrolLiDARComponent::UPatrolLiDARComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
}

void UPatrolLiDARComponent::BeginPlay()
{
    Super::BeginPlay();
    DeterministicRng.Initialize(RandomSeed);
    bHasSpareNormal = false;
}

void UPatrolLiDARComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    AccumSec += DeltaTime;
    const float PeriodSec = (UpdateRateHz > 0.0f) ? (1.0f / UpdateRateHz) : 0.1f;
    if (AccumSec >= PeriodSec)
    {
        AccumSec = 0.0f;
        CaptureScan();
    }
}

float UPatrolLiDARComponent::SampleGaussianNoise(float StdDev)
{
    if (StdDev <= 0.0f)
    {
        return 0.0f;
    }

    if (bHasSpareNormal)
    {
        bHasSpareNormal = false;
        return SpareNormal * StdDev;
    }

    // Box-Muller transform driven strictly by DeterministicRng
    const float U1 = FMath::Max(DeterministicRng.FRand(), 1e-6f);
    const float U2 = DeterministicRng.FRand();
    const float Mag = FMath::Sqrt(-2.0f * FMath::Loge(U1));
    const float Theta = 2.0f * PI * U2;
    SpareNormal = Mag * FMath::Sin(Theta);
    bHasSpareNormal = true;
    return Mag * FMath::Cos(Theta) * StdDev;
}

FLaserScanFrameRos UPatrolLiDARComponent::CaptureScan()
{
    FLaserScanFrameRos Frame;
    Frame.FrameId = LaserFrameId;
    Frame.RangeMinM = RangeMinM;
    Frame.RangeMaxM = RangeMaxM;
    Frame.AngleMinRad = -PI;
    Frame.AngleMaxRad = PI;

    UWorld* World = GetWorld();
    const int32 HCount = FMath::Max(HorizontalSamples, 1);
    const int32 VCount = FMath::Max(VerticalChannels, 1);
    Frame.AngleIncrementRad = (HCount > 1) ? ((Frame.AngleMaxRad - Frame.AngleMinRad) / static_cast<float>(HCount)) : 0.0f;
    Frame.StampSec = World ? World->GetTimeSeconds() : 0.0;
    Frame.RangesM.SetNum(HCount);
    Frame.Intensities.SetNum(HCount);

    LastPointCloudRosM.Reset();
    LastPointIntensities.Reset();
    LastPointCloudRosM.Reserve(HCount * VCount);
    LastPointIntensities.Reserve(HCount * VCount);

    if (!World)
    {
        for (int32 i = 0; i < HCount; ++i)
        {
            Frame.RangesM[i] = TNumericLimits<float>::Infinity();
            Frame.Intensities[i] = 0.0f;
        }
        LastLaserScan = Frame;
        return Frame;
    }

    const FVector OriginUe = GetComponentLocation();
    const FQuat SensorRotUe = GetComponentQuat();
    const float MaxRangeCm = RangeMaxM * static_cast<float>(PatrolTwinCoord::kMetersToCm);
    const float MinRangeCm = RangeMinM * static_cast<float>(PatrolTwinCoord::kMetersToCm);

    FCollisionQueryParams QueryParams(SCENE_QUERY_STAT(PatrolLiDARTrace), false);
    if (const AActor* Owner = GetOwner())
    {
        QueryParams.AddIgnoredActor(Owner);
    }

    const int32 EquatorialChannel = VCount / 2;

    for (int32 v = 0; v < VCount; ++v)
    {
        const float ElevDeg = (VCount == 1)
            ? 0.0f
            : FMath::Lerp(VerticalMinDeg, VerticalMaxDeg, static_cast<float>(v) / static_cast<float>(VCount - 1));
        const float ElevRad = FMath::DegreesToRadians(ElevDeg);
        const float CosElev = FMath::Cos(ElevRad);
        const float SinElev = FMath::Sin(ElevRad);

        for (int32 h = 0; h < HCount; ++h)
        {
            // Sweep azimuth in ROS REP-103 convention (+CCW around +Z) then map to UE5 sensor frame
            const float AzimuthRosRad = Frame.AngleMinRad + static_cast<float>(h) * Frame.AngleIncrementRad;
            const FVector LocalDirRos(
                CosElev * FMath::Cos(AzimuthRosRad),
                CosElev * FMath::Sin(AzimuthRosRad),
                SinElev
            );
            const FVector LocalDirUe = UCoordinateBridgeLibrary::RosDirectionToUe(LocalDirRos);
            const FVector WorldDirUe = SensorRotUe.RotateVector(LocalDirUe);
            const FVector EndUe = OriginUe + WorldDirUe * MaxRangeCm;

            FHitResult Hit;
            const bool bHit = World->LineTraceSingleByChannel(Hit, OriginUe, EndUe, TraceChannel, QueryParams);

            float RangeM = TNumericLimits<float>::Infinity();
            float Intensity = 0.0f;

            if (bHit && Hit.Distance >= MinRangeCm)
            {
                const float NoisyM = (Hit.Distance * static_cast<float>(PatrolTwinCoord::kCmToMeters))
                    + SampleGaussianNoise(GaussianNoiseStdDevM);
                RangeM = FMath::Clamp(NoisyM, RangeMinM, RangeMaxM);
                Intensity = 1.0f;

                LastPointCloudRosM.Add(LocalDirRos * RangeM);
                LastPointIntensities.Add(Intensity);

                if (bDrawDebugRays && v == EquatorialChannel && (h % 6 == 0))
                {
                    DrawDebugLine(World, OriginUe, Hit.ImpactPoint, FColor::Green, false, 0.12f, 0, 0.5f);
                }
            }
            else if (bDrawDebugRays && v == EquatorialChannel && (h % 12 == 0))
            {
                DrawDebugLine(World, OriginUe, EndUe, FColor(80, 80, 120), false, 0.12f, 0, 0.25f);
            }

            if (v == EquatorialChannel)
            {
                Frame.RangesM[h] = RangeM;
                Frame.Intensities[h] = Intensity;
            }
        }
    }

    LastLaserScan = Frame;
    return Frame;
}

TArray<uint8> UPatrolLiDARComponent::PackPointCloud2XYZIBytes() const
{
    const int32 NumPoints = LastPointCloudRosM.Num();
    constexpr int32 PointStepBytes = 16; // float32 x, y, z, intensity
    TArray<uint8> Buffer;
    Buffer.SetNumUninitialized(NumPoints * PointStepBytes);

    for (int32 i = 0; i < NumPoints; ++i)
    {
        float Values[4];
        Values[0] = static_cast<float>(LastPointCloudRosM[i].X);
        Values[1] = static_cast<float>(LastPointCloudRosM[i].Y);
        Values[2] = static_cast<float>(LastPointCloudRosM[i].Z);
        Values[3] = LastPointIntensities.IsValidIndex(i) ? LastPointIntensities[i] : 0.0f;
        FMemory::Memcpy(Buffer.GetData() + i * PointStepBytes, Values, sizeof(Values));
    }
    return Buffer;
}
