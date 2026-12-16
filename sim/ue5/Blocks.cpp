#include "Blocks.h"
#include "EngineUtils.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Pawn.h"
#include "Misc/FileHelper.h"
#include "Modules/ModuleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ImageUtils.h"
#include "PhysicsEngine/BodySetup.h"
#include "Engine/Texture2D.h"
#include "Engine/Engine.h"

class FWarehouseModule : public FDefaultGameModuleImpl
{
    FString Plan;
    bool Ready = false;
    bool Injected = false;
    FVector Origin;
    // The file uses metres above floor. Mesh pivots and UE bounds are in centimetres.
    void Build(UWorld* World, const FString& File)
    {
        TArray<FString> Lines;
        if (!FFileHelper::LoadFileToStringArray(Lines, *File)) return;
        auto Owner = World->SpawnActor<AActor>();
        auto Root = NewObject<USceneComponent>(Owner);
        Owner->SetRootComponent(Root);
        Root->RegisterComponent();
        for (auto& Line : Lines)
        {
            TArray<FString> V;
            Line.ParseIntoArrayWS(V);
            if (V.Num() != 11) continue;
            auto C = NewObject<UStaticMeshComponent>(Owner);
            {
                C->SetupAttachment(Root);
                auto Mesh = LoadObject<UStaticMesh>(nullptr, *V[0]);
                check(Mesh);
                C->SetStaticMesh(Mesh);
                if (V[1].EndsWith(".png"))
                {
                    auto Tex = FImageUtils::ImportFileAsTexture2D(FPaths::GetPath(Plan) / V[1]);
                    check(Tex);
                    auto Mat = LoadObject<UMaterialInterface>(nullptr, TEXT("/AirSim/HUDAssets/DomainRandomizationMaterial.DomainRandomizationMaterial"));
                    auto Dyn = UMaterialInstanceDynamic::Create(Mat,C);
                    Dyn->SetTextureParameterValue(TEXT("TextureParameter"), Tex);
                    C->SetMaterial(0, Dyn);
                    C->SetCastShadow(false);
                }
                else if (V[1] != "-")
                {
                    auto Mat = LoadObject<UMaterialInterface>(nullptr, *V[1]);
                    check(Mat);
                    C->SetMaterial(0, Mat);
                }
                C->SetCollisionProfileName(V[2]=="1" ? TEXT("BlockAll") : TEXT("NoCollision"));

            }
            const auto Box = C->GetStaticMesh()->GetBoundingBox();
            const auto Num = [&](int I){ return FCString::Atod(*V[I]); };
            const FVector Size(Num(6), Num(7), Num(8));
            const FVector Scale = Size * 100.0 / Box.GetSize();
            const FRotator Rot(0, Num(9), Num(10));
            const FVector Pos = Origin + FVector(Num(3),Num(4),Num(5))*100.0 - Rot.RotateVector(Box.GetCenter()*Scale);
            C->SetWorldTransform(FTransform(Rot,Pos,Scale));
            C->RegisterComponent();
        }
        UE_LOG(LogTemp, Display, TEXT("WHS %d parts"), Lines.Num());
    }
public:
    void StartupModule() override
    {
        if (FParse::Value(FCommandLine::Get(), TEXT("Warehouse="), Plan))
            FWorldDelegates::OnWorldPostActorTick.AddRaw(this, &FWarehouseModule::Tick);
    }
    void ShutdownModule() override
    {
        FWorldDelegates::OnWorldPostActorTick.RemoveAll(this);
    }

    void Tick(UWorld* World, ELevelTick, float)
    {
        if (!World->IsGameWorld()) return;
        if (Ready)
        {
            if (!Injected && FPaths::FileExists(Plan + ".go"))
            {
                Injected = true;
                Build(World, Plan + ".fixture");
            }
            return;
        }
        for (TActorIterator<APawn> It(World); It; ++It)
        {
            APawn* P = *It;
            if (!P->GetName().Contains(TEXT("Survey"))) continue;
            Ready = true;
            UE_LOG(LogTemp, Display, TEXT("WHS %s %s root=%s"), *P->GetClass()->GetPathName(), *P->GetActorLocation().ToString(), *P->GetRootComponent()->GetName());
            GNearClippingPlane = 0.8f;
            // Keep the requested metric extrinsics for custom cameras on the scaled root.
            constexpr double K = 0.33;
            P->SetActorScale3D(P->GetActorScale3D()*K);
            for (TActorIterator<AActor> A(World); A; ++A)
                if (A->GetAttachParentActor() == P && !A->IsChildActor() && A->GetName().Contains(TEXT("PIPCamera")))
                    A->SetActorRelativeLocation(A->GetRootComponent()->GetRelativeLocation()/K);
            auto Body = CastChecked<UStaticMeshComponent>(P->GetRootComponent());
            FTransform Relative = Body->GetComponentTransform();
            Relative.SetLocation(FVector::ZeroVector);
            UE_LOG(LogTemp, Display, TEXT("WHS mesh=%s collision=%s"), *Body->GetStaticMesh()->GetPathName(), *Body->GetBodySetup()->AggGeom.CalcAABB(Relative).ToString());
            TInlineComponentArray<UPrimitiveComponent*> Comps(P);
            for (auto C : Comps)
                UE_LOG(LogTemp, Display, TEXT("WHS %s %s offset=%s size=%s coll=%d"), *C->GetName(), *C->GetClass()->GetName(), *(C->Bounds.Origin - P->GetActorLocation()).ToString(), *(C->Bounds.BoxExtent*2).ToString(), int(C->GetCollisionEnabled()));
            for (TActorIterator<AActor> A(World); A; ++A)
                if (A->GetAttachParentActor() == P)
                    UE_LOG(LogTemp, Display, TEXT("WHS child %s %s"), *A->GetName(), *(A->GetActorLocation() - P->GetActorLocation()).ToString());
            FString Spawn;
            FFileHelper::LoadFileToString(Spawn, *(Plan + ".origin"));
            FVector Offset;
            if (!Offset.InitFromString(Spawn)) return;
            Origin = P->GetActorLocation() - Offset*100.;
            Build(World, Plan);
            FFileHelper::SaveStringToFile(TEXT("ready"), *(Plan + ".ready"));
        }
    }
};
IMPLEMENT_PRIMARY_GAME_MODULE(FWarehouseModule, Blocks, "Blocks");
