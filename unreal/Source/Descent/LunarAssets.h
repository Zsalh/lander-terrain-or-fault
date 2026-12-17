#pragma once

#include "CoreMinimal.h"
#include "Engine/Texture2D.h"
#if WITH_EDITOR
#include "EditorFramework/AssetImportData.h"
#endif
#include "Kismet/BlueprintFunctionLibrary.h"
#include "LunarAssets.generated.h"

UCLASS()
class ULunarAssets : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
#if WITH_EDITOR
    UFUNCTION(BlueprintCallable, Category="Lunar materials")
    static void PrepareOrbitalTexture(UTexture2D* Texture)
    {
        if (!Texture) return;
        Texture->Modify();
        // Interchange embeds the absolute path of the temporary PDS conversion.
        Texture->AssetImportData = nullptr;
        Texture->SRGB = false;
        Texture->CompressionSettings = TC_Grayscale;
        Texture->NeverStream = true;
        Texture->PostEditChange();
    }
#endif
};
