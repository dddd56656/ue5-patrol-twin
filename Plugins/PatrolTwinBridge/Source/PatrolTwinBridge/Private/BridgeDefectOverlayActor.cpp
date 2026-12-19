// Copyright (c) 2026 PatrolTwinUE5 Contributors. MIT License.

#include "BridgeDefectOverlayActor.h"

#include "CoordinateBridge.h"
#include "PatrolTwinBridgeModule.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/ConstructorHelpers.h"

ABridgeDefectOverlayActor::ABridgeDefectOverlayActor()
{
    PrimaryActorTick.bCanEverTick = false;

    RootScene = CreateDefaultSubobject<USceneComponent>(TEXT("RootScene"));
    SetRootComponent(RootScene);

    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereFinder(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    if (SphereFinder.Succeeded())
    {
        SphereMeshAsset = SphereFinder.Object;
    }
}

void ABridgeDefectOverlayActor::BeginPlay()
{
    Super::BeginPlay();

    if (bAutoLoadOnBeginPlay && Defects.Num() == 0)
    {
        LoadDefectsFromJson(SceneLayoutJsonPath);
    }
    RebuildMarkers();
}

EBridgeDefectType ABridgeDefectOverlayActor::ParseDefectType(const FString& TypeString)
{
    const FString Lower = TypeString.ToLower();
    if (Lower == TEXT("spalling"))
    {
        return EBridgeDefectType::Spalling;
    }
    if (Lower == TEXT("corrosion"))
    {
        return EBridgeDefectType::Corrosion;
    }
    if (Lower == TEXT("rebar_exposed") || Lower == TEXT("rebar"))
    {
        return EBridgeDefectType::RebarExposed;
    }
    if (Lower == TEXT("seepage"))
    {
        return EBridgeDefectType::Seepage;
    }
    return EBridgeDefectType::Crack;
}

FLinearColor ABridgeDefectOverlayActor::GetColorForDefect(const FBridgeDefectRecord& Record)
{
    if (Record.State.Equals(TEXT("REPAIRED"), ESearchCase::IgnoreCase))
    {
        return FLinearColor(0.15f, 0.78f, 0.36f, 1.0f); // Green verified repair
    }
    if (Record.State.Equals(TEXT("CRITICAL"), ESearchCase::IgnoreCase) || Record.DefectType == EBridgeDefectType::RebarExposed)
    {
        return FLinearColor(0.92f, 0.14f, 0.14f, 1.0f); // Crimson critical / rebar exposed
    }

    switch (Record.DefectType)
    {
    case EBridgeDefectType::Crack:
        return FLinearColor(0.96f, 0.56f, 0.08f, 1.0f); // Amber/Orange
    case EBridgeDefectType::Spalling:
        return FLinearColor(0.95f, 0.80f, 0.12f, 1.0f); // Golden Yellow
    case EBridgeDefectType::Corrosion:
        return FLinearColor(0.72f, 0.32f, 0.12f, 1.0f); // Rust Copper
    case EBridgeDefectType::Seepage:
        return FLinearColor(0.12f, 0.62f, 0.94f, 1.0f); // Cyan Blue
    default:
        return FLinearColor(0.92f, 0.14f, 0.14f, 1.0f);
    }
}

bool ABridgeDefectOverlayActor::LoadDefectsFromJson(const FString& RelativeOrAbsoluteJsonPath)
{
    const FString FullPath = FPaths::IsRelative(RelativeOrAbsoluteJsonPath)
        ? FPaths::Combine(FPaths::ProjectDir(), RelativeOrAbsoluteJsonPath)
        : RelativeOrAbsoluteJsonPath;

    FString JsonText;
    if (!FFileHelper::LoadFileToString(JsonText, *FullPath))
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("BridgeDefectOverlayActor: could not read %s"), *FullPath);
        return false;
    }

    TSharedPtr<FJsonObject> Root;
    const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(JsonText);
    if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("BridgeDefectOverlayActor: invalid JSON in %s"), *FullPath);
        return false;
    }

    const TArray<TSharedPtr<FJsonValue>>* DefectArray = nullptr;
    if (!Root->TryGetArrayField(TEXT("defects"), DefectArray) || !DefectArray)
    {
        return false;
    }

    Defects.Reset();
    for (const TSharedPtr<FJsonValue>& Val : *DefectArray)
    {
        const TSharedPtr<FJsonObject> Obj = Val->AsObject();
        if (!Obj.IsValid())
        {
            continue;
        }
        FBridgeDefectRecord Rec;
        Obj->TryGetStringField(TEXT("defect_key"), Rec.DefectKey);
        Obj->TryGetStringField(TEXT("asset_id"), Rec.AssetId);

        FString TypeStr;
        Obj->TryGetStringField(TEXT("defect_type"), TypeStr);
        Rec.DefectType = ParseDefectType(TypeStr);

        Obj->TryGetStringField(TEXT("state"), Rec.State);
        Obj->TryGetStringField(TEXT("severity_tier"), Rec.SeverityTier);
        Obj->TryGetStringField(TEXT("effective_from"), Rec.EffectiveFrom);
        Obj->TryGetStringField(TEXT("notes"), Rec.Notes);

        double MaxW = 0.0, Len = 0.0, X = 0.0, Y = 0.0, Z = 0.0;
        Obj->TryGetNumberField(TEXT("max_width_mm"), MaxW);
        Obj->TryGetNumberField(TEXT("length_mm"), Len);
        Obj->TryGetNumberField(TEXT("x"), X);
        Obj->TryGetNumberField(TEXT("y"), Y);
        Obj->TryGetNumberField(TEXT("z"), Z);
        Rec.MaxWidthMm = static_cast<float>(MaxW);
        Rec.LengthMm = static_cast<float>(Len);
        Rec.RosPositionM = FVector(X, Y, Z);

        const TArray<TSharedPtr<FJsonValue>>* NormalArr = nullptr;
        if (Obj->TryGetArrayField(TEXT("normal"), NormalArr) && NormalArr && NormalArr->Num() >= 3)
        {
            Rec.RosSurfaceNormal = FVector(
                (*NormalArr)[0]->AsNumber(),
                (*NormalArr)[1]->AsNumber(),
                (*NormalArr)[2]->AsNumber()
            );
        }

        Defects.Add(Rec);
    }

    UE_LOG(LogPatrolTwinBridge, Log, TEXT("Loaded %d synthetic defect markers from %s (EDUCATIONAL_MOCK only)."),
        Defects.Num(), *FullPath);
    return true;
}

void ABridgeDefectOverlayActor::ClearMarkers()
{
    for (UStaticMeshComponent* Comp : SpawnedMeshComponents)
    {
        if (Comp)
        {
            Comp->DestroyComponent();
        }
    }
    SpawnedMeshComponents.Reset();

    for (UTextRenderComponent* Label : SpawnedLabelComponents)
    {
        if (Label)
        {
            Label->DestroyComponent();
        }
    }
    SpawnedLabelComponents.Reset();
}

void ABridgeDefectOverlayActor::RebuildMarkers()
{
    ClearMarkers();

    if (!SphereMeshAsset)
    {
        UE_LOG(LogPatrolTwinBridge, Warning, TEXT("BridgeDefectOverlayActor: SphereMeshAsset unavailable."));
        return;
    }

    for (int32 Idx = 0; Idx < Defects.Num(); ++Idx)
    {
        const FBridgeDefectRecord& Rec = Defects[Idx];
        const FVector UePosCm = UCoordinateBridgeLibrary::RosPositionToUe(Rec.RosPositionM);
        const FVector UeNormal = UCoordinateBridgeLibrary::RosDirectionToUe(Rec.RosSurfaceNormal).GetSafeNormal();
        const FLinearColor Color = GetColorForDefect(Rec);

        const FName MeshName(*FString::Printf(TEXT("DefectMarker_%d"), Idx));
        UStaticMeshComponent* Marker = NewObject<UStaticMeshComponent>(this, MeshName);
        if (Marker)
        {
            Marker->SetupAttachment(RootScene);
            Marker->SetStaticMesh(SphereMeshAsset);
            Marker->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Marker->SetWorldLocation(UePosCm + UeNormal * 4.0f);

            const float ScaleFactor = FMath::Clamp(BaseMarkerRadiusCm / 50.0f, 0.1f, 2.0f); // BasicShapes/Sphere radius = 50cm
            const float SeverityBoost = Rec.State.Equals(TEXT("CRITICAL"), ESearchCase::IgnoreCase) ? 1.35f : 1.0f;
            Marker->SetWorldScale3D(FVector(ScaleFactor * SeverityBoost));

            if (UMaterialInterface* BaseMat = Marker->GetMaterial(0))
            {
                if (UMaterialInstanceDynamic* DynMat = UMaterialInstanceDynamic::Create(BaseMat, Marker))
                {
                    DynMat->SetVectorParameterValue(TEXT("Color"), Color);
                    DynMat->SetVectorParameterValue(TEXT("BaseColor"), Color);
                    Marker->SetMaterial(0, DynMat);
                }
            }

            Marker->RegisterComponent();
            SpawnedMeshComponents.Add(Marker);
        }

        const FName LabelName(*FString::Printf(TEXT("DefectLabel_%d"), Idx));
        UTextRenderComponent* Label = NewObject<UTextRenderComponent>(this, LabelName);
        if (Label)
        {
            Label->SetupAttachment(RootScene);
            Label->SetWorldLocation(UePosCm + UeNormal * 18.0f + FVector(0.0f, 0.0f, 18.0f));
            Label->SetWorldRotation(UeNormal.Rotation());
            Label->SetWorldSize(14.0f);
            Label->SetHorizontalAlignment(EHTA_Center);
            Label->SetTextRenderColor(Color.ToFColor(true));
            Label->SetText(FText::FromString(FString::Printf(
                TEXT("%s [%s]\nw=%.2fmm L=%.1fmm (DEMO)"),
                *Rec.DefectKey, *Rec.State, Rec.MaxWidthMm, Rec.LengthMm)));
            Label->RegisterComponent();
            SpawnedLabelComponents.Add(Label);
        }
    }
}
