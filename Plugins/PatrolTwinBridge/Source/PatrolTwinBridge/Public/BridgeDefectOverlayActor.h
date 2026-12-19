// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "BridgeDefectOverlayActor.generated.h"

class UStaticMesh;
class UStaticMeshComponent;
class UTextRenderComponent;

UENUM(BlueprintType)
enum class EBridgeDefectType : uint8
{
    Crack         UMETA(DisplayName = "Crack"),
    Spalling      UMETA(DisplayName = "Spalling"),
    Corrosion     UMETA(DisplayName = "Corrosion"),
    RebarExposed  UMETA(DisplayName = "Rebar Exposed"),
    Seepage       UMETA(DisplayName = "Seepage")
};

/**
 * Mirrors dddd56656/civil-twin-inspector SCD2 + crack_cv defect schema.
 * Note: all severities are EDUCATIONAL_MOCK_* demo values, NOT certified structural evaluations.
 */
USTRUCT(BlueprintType)
struct PATROLTWINBRIDGE_API FBridgeDefectRecord
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString DefectKey;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString AssetId;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    EBridgeDefectType DefectType = EBridgeDefectType::Crack;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString State = TEXT("HAIRLINE");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString SeverityTier = TEXT("EDUCATIONAL_MOCK_LOW");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    float MaxWidthMm = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    float LengthMm = 0.0f;

    /** Position in ROS 2 REP-103 meters (converted to UE5 cm LH on spawn). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FVector RosPositionM = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FVector RosSurfaceNormal = FVector(-1.0, 0.0, 0.0);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString EffectiveFrom;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString Notes;
};

/**
 * Spawns color-coded 3D inspection markers for civil-twin-inspector bridge defects.
 * Color mapping (RGB linear-friendly):
 *   - Crack:         Amber/Orange (critical overrides to Crimson)
 *   - Spalling:      Golden Yellow
 *   - Corrosion:     Rust Brown / Teal-Copper indicator
 *   - RebarExposed:  Crimson Red
 *   - Seepage:       Cyan Blue
 */
UCLASS(Blueprintable)
class PATROLTWINBRIDGE_API ABridgeDefectOverlayActor : public AActor
{
    GENERATED_BODY()

public:
    ABridgeDefectOverlayActor();

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    FString SceneLayoutJsonPath = TEXT("data/scene_layout.json");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    bool bAutoLoadOnBeginPlay = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    float BaseMarkerRadiusCm = 14.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PatrolTwin|Defects")
    TArray<FBridgeDefectRecord> Defects;

    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|Defects")
    bool LoadDefectsFromJson(const FString& RelativeOrAbsoluteJsonPath);

    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|Defects")
    void RebuildMarkers();

    UFUNCTION(BlueprintCallable, Category = "PatrolTwin|Defects")
    void ClearMarkers();

    UFUNCTION(BlueprintPure, Category = "PatrolTwin|Defects")
    static FLinearColor GetColorForDefect(const FBridgeDefectRecord& Record);

    static EBridgeDefectType ParseDefectType(const FString& TypeString);

protected:
    virtual void BeginPlay() override;

private:
    UPROPERTY(VisibleAnywhere, Category = "PatrolTwin|Defects")
    TObjectPtr<USceneComponent> RootScene;

    UPROPERTY(Transient)
    TObjectPtr<UStaticMesh> SphereMeshAsset;

    UPROPERTY(Transient)
    TArray<TObjectPtr<UStaticMeshComponent>> SpawnedMeshComponents;

    UPROPERTY(Transient)
    TArray<TObjectPtr<UTextRenderComponent>> SpawnedLabelComponents;
};
