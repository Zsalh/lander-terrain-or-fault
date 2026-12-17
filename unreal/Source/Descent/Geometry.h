#pragma once

#include "CoreMinimal.h"
#include "ProceduralMeshComponent.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"

// Model in flight coordinates (metres), converting once at the mesh boundary.
namespace Lunar
{
inline FLinearColor Color(uint32 RGB)
{
    return FLinearColor::FromSRGBColor(FColor(RGB >> 16, RGB >> 8, RGB));
}

inline AActor* Group(UWorld* World)
{
    AActor* Actor = World->SpawnActor<AActor>();
    auto* Root = NewObject<USceneComponent>(Actor);
    Actor->SetRootComponent(Root);
    Root->RegisterComponent();
    return Actor;
}

inline UProceduralMeshComponent* Part(AActor* Actor, bool Lit)
{
    auto* Mesh = NewObject<UProceduralMeshComponent>(Actor);
    Mesh->SetupAttachment(Actor->GetRootComponent());
    Mesh->SetCastShadow(Lit);
    Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Mesh->RegisterComponent();
    Mesh->SetMaterial(0, LoadObject<UMaterialInterface>(nullptr, Lit ?
        TEXT("/Game/Lunar/M_Flight.M_Flight") :
        TEXT("/Engine/EngineDebugMaterials/VertexColorViewMode_ColorOnly.VertexColorViewMode_ColorOnly")));
    return Mesh;
}

struct MeshData
{
    TArray<FVector> V, N;
    TArray<int32> I;
    TArray<FLinearColor> C;

    void Put(UProceduralMeshComponent* Mesh)
    {
        Mesh->CreateMeshSection_LinearColor(0, V, I, N, {}, C, {}, false, false);
    }

    void Point(FVector P, FVector Normal, FLinearColor Col)
    {
        V.Add(P * 100);
        N.Add(Normal);
        C.Add(Col);
    }

    void Triangle(FVector A, FVector B, FVector D, FLinearColor Col)
    {
        const FVector Normal = ((B-A) ^ (D-A)).GetSafeNormal();
        int Base = V.Num();
        Point(A, Normal, Col);
        Point(B, Normal, Col);
        Point(D, Normal, Col);
        I.Append({Base, Base+2, Base+1});
    }

    // Tapered tube with flat caps. The optional variation gives foil a faceted finish.
    void Tube(FVector A, FVector B, double R, double S, FLinearColor Col, int Count = 12, double Variation = 0)
    {
        FVector X, Y;
        const FVector Z = (B-A).GetSafeNormal();
        if (Z.IsNearlyZero()) return;
        Z.FindBestAxisVectors(X, Y);
        Y = Z ^ X;
        auto Rim = [&](int j)
        {
            const double T = j * 2 * UE_PI / Count;
            return X * FMath::Cos(T) + Y * FMath::Sin(T);
        };
        for (int j = 0; j < Count; ++j)
        {
            FVector P = Rim(j), Q = Rim(j+1);
            FLinearColor Face = Col * (1 + Variation * FMath::Sin(117.2*j));
            Triangle(A+R*P, A+R*Q, B+S*Q, Face);
            Triangle(A+R*P, B+S*Q, B+S*P, Face * (1 + Variation * FMath::Cos(48.13*j)));
            Triangle(A, A+R*Q, A+R*P, Col);
            Triangle(B, B+S*P, B+S*Q, Col);
        }
    }

    void Drum(double Bottom, double Top, double R, double S, uint32 RGB, int Count = 12, double Variation = 0)
    {
        Tube({0,0,Bottom}, {0,0,Top}, R, S, Color(RGB), Count, Variation);
    }
};
}
