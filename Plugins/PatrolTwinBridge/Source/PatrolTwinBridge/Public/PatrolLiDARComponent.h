// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "PatrolLiDARComponent.generated.h"

/**
 * sensor_msgs/msg/LaserScan-compatible output frame (ROS REP-103 meters / radians).
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FLaserScanFrameRos
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    FString FrameId = TEXT("laser_link");

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    double StampSec = 0.0;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    float AngleMinRad = -PI;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    float AngleMaxRad = PI;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    float AngleIncrementRad = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    float RangeMinM = 0.10f;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    float RangeMaxM = 10.0f;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    TArray<float> RangesM;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    TArray<float> Intensities;
};

/**
 * Multi-channel LineTraceSingleByChannel LiDAR simulator.
 * Defaults mirror patrol-bot-ros2 sensors.xacro / gazebo_plugins.xacro:
 *   - 360 horizontal beams, 10 Hz update rate, range [0.10, 10.0] m, Gaussian stddev 0.01 m.
 *   - Set VerticalChannels > 1 to generate PointCloud2-compatible XYZ+Intensity arrays.
 */
UCLASS(ClassGroup = (PatrolTwin), meta = (BlueprintSpawnableComponent))
class PATROLTWINBRIDGE_API UPatrolLiDARComponent : public USceneComponent
{
    GENERATED_BODY()

public:
    UPatrolLiDARComponent();

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    FString LaserFrameId = TEXT("laser_link");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    FString ScanTopic = TEXT("/scan");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    FString PointCloudTopic = TEXT("/lidar/points");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR", meta = (ClampMin = "16", ClampMax = "2048"))
    int32 HorizontalSamples = 360;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR", meta = (ClampMin = "1", ClampMax = "64"))
    int32 VerticalChannels = 1;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float VerticalMinDeg = -15.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float VerticalMaxDeg = 15.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float RangeMinM = 0.10f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float RangeMaxM = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float UpdateRateHz = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    float GaussianNoiseStdDevM = 0.01f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    int32 RandomSeed = 42;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    TEnumAsByte<ECollisionChannel> TraceChannel = ECC_Visibility;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|LiDAR")
    bool bDrawDebugRays = false;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    FLaserScanFrameRos LastLaserScan;

    /** Latest 3D hit cloud in ROS REP-103 sensor frame (meters), packed for PointCloud2. */
    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    TArray<FVector> LastPointCloudRosM;

    UPROPERTY(BlueprintReadOnly, Category = "PatrolTwin|LiDAR")
    TArray<float> LastPointIntensities;

    /** Perform one deterministic multi-channel raycast sweep immediately. */
    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|LiDAR")
    FLaserScanFrameRos CaptureScan();

    /** Pack LastPointCloudRosM into little-endian float32 XYZI bytes (16 bytes/point, PointCloud2 ready). */
    TArray<uint8> PackPointCloud2XYZIBytes() const;

protected:
    virtual void BeginPlay() override;
    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
    FRandomStream DeterministicRng;
    float AccumSec = 0.0f;
    bool bHasSpareNormal = false;
    float SpareNormal = 0.0f;

    float SampleGaussianNoise(float StdDev);
};
