#include "DescentMode.h"
#include "Geometry.h"
#include "Engine/DirectionalLight.h"
#include "Components/DirectionalLightComponent.h"

using namespace Lunar;

namespace
{
double NoiseAt(double X, double Y)
{
    return FMath::PerlinNoise2D({X+14.363, Y+28.471});
}

// A synthetic lunar panorama. Only the level flight corridor and its step
// are physical terrain. Keep the simulated path and landing area unobstructed.
double Relief(double X, double Y)
{
    const double Fade = FMath::SmoothStep(9., 65., FMath::Abs(Y));
    double Z = 0;
    for (double Scale : {7., 38., 137., 400.})
    {
        Z += Scale*.052 * NoiseAt(X/Scale,Y/Scale);
        double GX = FMath::Floor(X/Scale), GY = FMath::Floor(Y/Scale);
        const double R = .13 + .24*FMath::Abs(NoiseAt(GX*7.1,GY*2.7));
        const double U = (X/Scale-GX-.5-.15*NoiseAt(GX,GY)) / R;
        const double V = (Y/Scale-GY-.5-.13*NoiseAt(GY,GX)) / R;
        const double D = FMath::Sqrt(U*U+V*V);
        if (D < 1.6)
            Z += R*Scale*(.16*FMath::Exp(-25*(D-1)*(D-1))-.35*FMath::Max(0.,1-D*D));
    }
    const double Dist = FMath::Sqrt(FMath::Square(X-300)+Y*Y);
    Z += FMath::SmoothStep(850., 3000., Dist) * (410 + 460*NoiseAt(X/850,Y/850)
        + 170*NoiseAt(X/320,Y/320) + 55*NoiseAt(X/110,Y/110));
    return Fade*Z;
}

TArray<double> Axis(double Origin)
{
    TArray<double> Values;
    auto Spacing = [](double Distance)
    {
        return FMath::Clamp(Distance*.034,.13,54.);
    };
    for (double D = 0; D < 9000; D += Spacing(D)) Values.Add(Origin-D);
    Algo::Reverse(Values);
    for (double D = Spacing(0); D < 9000; D += Spacing(D)) Values.Add(Origin+D);
    return Values;
}

// The refinement replaces whole cells. Shared boundary heights come from
// the coarse triangles and the inset is sampled by the same C++ ray caster.
void AtlasSurface(AActor* Actor, const HeightGrid& G)
{
    auto* Mat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Lunar/M_Atlas.M_Atlas"));
    constexpr int Tile = 128;
    const bool Verify = FParse::Param(FCommandLine::Get(), TEXT("DescentSmoke"));
    int Checked = 0, Replaced = 0;
    double Worst = 0.;
    for (int r = 0; r < G.Height-1; r += Tile)
    for (int c = 0; c < G.Width-1; c += Tile)
    {
        MeshData M;
        for (int j = r; j <= r+Tile; ++j)
        for (int i = c; i <= c+Tile; ++i)
        {
            int left = FMath::Max(0,i-1), right = FMath::Min(i+1,G.Width-1);
            int up = FMath::Max(0,j-1), down = FMath::Min(j+1,G.Height-1);
            double dx = (G.At(right,j)-G.At(left,j))/(G.X(right)-G.X(left));
            double dy = (G.At(i,down)-G.At(i,up))/(G.Y(down)-G.Y(up));
            FVector Normal = FVector(-dx,-dy,1).GetSafeNormal();
            double relief = G.At(i,j) - .25*(G.At(left,j)+G.At(right,j)+G.At(i,up)+G.At(i,down));
            float Grey = FMath::Clamp(.117 + .001*relief + .011*NoiseAt(G.X(i)/54,G.Y(j)/54),.06,.18);
            M.Point({G.X(i),G.Y(j),G.At(i,j)},Normal,{Grey,Grey*.993f,Grey*.986f});
            if (i > c && j > r)
            {
                if (G.Inset && G.Inset->Contains(G.X(i)-.5*G.Dx,G.Y(j)-.5*G.Dy))
                {
                    Replaced += 2;
                    continue;
                }
                const int SE = M.V.Num()-1, NW = SE-Tile-2;
                M.I.Append({NW,SE-1,SE, NW,SE,NW+1});
            }
        }
        auto* Mesh = Part(Actor,true);
        Mesh->SetMaterial(0,Mat);
        M.Put(Mesh);
        if (Verify)
        {
            // Read back the actual Unreal section, including winding and
            // centimetre conversion, and check both faces in every cell.
            const FProcMeshSection* Section = Mesh->GetProcMeshSection(0);
            const auto& Indices = Section->ProcIndexBuffer;
            auto Vertex = [&](int Index){return Section->ProcVertexBuffer[Indices[Index]].Position;};
            for (int k=0; k<Indices.Num(); k+=3)
            {
                FVector P = (Vertex(k)+Vertex(k+1)+Vertex(k+2))/300.;
                Worst = FMath::Max(Worst,FMath::Abs(P.Z-G.Sample(P.X,P.Y)));
                ++Checked;
            }
        }
    }
    if (Verify)
    {
        UE_LOG(LogTemp,Display,TEXT("Atlas mesh %d faces, max centroid difference %.12g m"),Checked,Worst);
        if (Checked+Replaced != 2*(G.Width-1)*(G.Height-1) || Worst > 1.e-6)
            UE_LOG(LogTemp,Fatal,TEXT("Atlas rendering differs from physics"));
    }
    if (G.Inset) AtlasSurface(Actor,*G.Inset);
}

void SurfaceGrid(MeshData& M, const Terrain& Ground, double Target)
{
    TArray<double> X = Axis(Target), Y = Axis(0);
    // Extra resolution along the braking corridor and along the cliff.
    for (double A = -250; A < Target-60; A += 2.5)
        if (FMath::Abs(A-Ground.X0) > .1) X.Add(A);
    X.Add(Ground.X0-.01);
    X.Add(Ground.X0);
    X.Sort();
    const int Stride = Y.Num();
    for (int i = 0; i < X.Num(); ++i)
    {
        const double A = X[i];
        for (int j = 0; j < Stride; ++j)
        {
            const double B = Y[j];
            double H = TerrainHeight(Ground,A) + Relief(A,B);
            double Grey = .32 + .105*NoiseAt(A/43,B/43) + .077*NoiseAt(A/7,B/7)
                         + .045*NoiseAt(A/1.5,B/1.5) + .057*NoiseAt(A/.21,B/.21);
            Grey *= .227;
            M.Point({A,B,H},FVector::ZeroVector,{float(Grey*.93),float(Grey*.97),float(Grey*1.06)});
            if (i && j)
            {
                int K = M.V.Num()-1;
                M.I.Append({K-Stride-1,K-Stride,K, K-Stride-1,K,K-1});
            }
        }
    }
    for (int i = 0; i < M.I.Num(); i += 3)
    {
        int A = M.I[i], B = M.I[i+1], D = M.I[i+2];
        FVector N = ((M.V[D]-M.V[A]) ^ (M.V[B]-M.V[A])).GetSafeNormal();
        M.N[A] += N; M.N[B] += N; M.N[D] += N;
    }
    for (FVector& N : M.N) N.Normalize();
}

void SetSun(UWorld* World, FRotator Angle, double Intensity, FColor Tint, bool Shadows)
{
    auto* Sun = World->SpawnActor<ADirectionalLight>();
    auto* Lamp = CastChecked<UDirectionalLightComponent>(Sun->GetLightComponent());
    Lamp->SetMobility(EComponentMobility::Movable);
    Lamp->SetForwardShadingPriority(Shadows ? 2 : Angle.Pitch < 0 ? 1 : 0);
    Lamp->SetIntensity(Intensity);
    Lamp->SetLightColor(Tint);
    Lamp->SetCastShadows(Shadows);
    Lamp->SetLightSourceAngle(.53f);
    Lamp->SetDynamicShadowDistanceMovableLight(340000);
    Lamp->SetDynamicShadowCascades(4);
    Lamp->SetCascadeDistributionExponent(4);
    Sun->SetActorRotation(Angle);
}

// Fractured rock faces above a buried base, with clusters of smaller ejecta.
void Scatter(AActor* Owner, const Terrain& G, double Target)
{
    FRandomStream Rand(78476);
    MeshData M;
    auto Rock = [&](double X, double Y, double R)
    {
        if (FMath::Abs(Y)<3.6+R || (G.Type==TerrainType::Step && FMath::Abs(X-G.X0)<R)) return;
        FVector P(X,Y,TerrainHeight(G,X,Y)+(G.Grid ? 0 : Relief(X,Y)));
        double A = Rand.FRand()*2*UE_PI;
        FVector U(FMath::Cos(A),FMath::Sin(A),0), V(-U.Y,U.X,0);
        double W = Rand.FRandRange(.53,.96), B = Rand.FRandRange(.42,1.34);
        double Albedo = Rand.FRandRange(.042,.142);
        int Count = R>.22 ? 10 : R>.065 ? 7 : 5;
        FVector Ring[3][10];
        for (int i=0; i<Count; ++i)
        {
            double Angle = (i+Rand.FRandRange(-.24,.24))*2*UE_PI/Count;
            FVector Edge = (U*FMath::Cos(Angle)+W*V*FMath::Sin(Angle))*Rand.FRandRange(.8,1.2);
            Ring[0][i] = P+R*(.86*Edge-FVector(0,0,.58));
            Ring[1][i] = P+R*(Edge+FVector(0,0,B*Rand.FRandRange(.08,.38)));
            Ring[2][i] = P+R*(.21*U+Edge*Rand.FRandRange(.35,.82)+FVector(0,0,B*Rand.FRandRange(.54,.92)));
        }
        // Split large facets twice with a continuous, world-anchored
        // fracture field. Shared edge midpoints receive identical offsets.
        auto Face = [&](auto&& Self, FVector A0, FVector A1, FVector A2, int Depth) -> void {
            if (Depth>0)
            {
                auto Split = [&](FVector A3,FVector A4) {
                    FVector Mid=(A3+A4)*.5;
                    FVector Q=(Mid-P)/R;
                    double Noise=NoiseAt((Q.X+.7*Q.Z)*6+X,(Q.Y-.64*Q.Z)*6+Y);
                    return Mid+(Mid-P).GetSafeNormal()*(A3-A4).Size()*(.052+.16*Noise);
                };
                FVector A01=Split(A0,A1), A12=Split(A1,A2), A20=Split(A2,A0);
                Self(Self,A0,A01,A20,Depth-1);
                Self(Self,A1,A12,A01,Depth-1);
                Self(Self,A2,A20,A12,Depth-1);
                Self(Self,A01,A12,A20,Depth-1);
                return;
            }
            M.Triangle(A0,A1,A2,FLinearColor::White);
            for(int K=M.V.Num()-3;K<M.V.Num();++K)
            {
                FVector Q=(M.V[K]*.01-P)/R;
                FVector Smooth=(Q-.22*FVector::UpVector).GetSafeNormal();
                M.N[K]=(M.N[K]+.85*Smooth).GetSafeNormal();
                float Grey=Albedo*(.37+.55*FMath::SmoothStep(-.13,.58,Q.Z/B)+.19*NoiseAt(X+Q.X*5,Y+Q.Y*5));
                M.C[K]={Grey,Grey*.98f,Grey*.95f};
            }
        };
        const int Depth=R>.21 && FMath::Abs(X-Target)<45 && FMath::Abs(Y)<45 ? 2 : R>.075 && FMath::Abs(Y)<80 ? 1 : 0;
        for (int i=0;i<Count;++i)
        {
            int j=(i+1)%Count;
            for(int k=0;k<2;++k)
            {
                Face(Face,Ring[k][i],Ring[k][j],Ring[k+1][j],Depth);
                Face(Face,Ring[k][i],Ring[k+1][j],Ring[k+1][i],Depth);
            }
            Face(Face,Ring[2][i],Ring[2][j],P+R*(.17*U+FVector(0,0,B)),Depth);
        }
    };
    for (int i=0;i<2400;++i)
    {
        double Range = i<850 ? 21. : i<1750 ? 85. : 980.;
        double X=Target+Rand.FRandRange(-Range,Range);
        double Y=Rand.FRandRange(-Range,Range);
        double R = FMath::Min(Range,145.)*(.00074+.013*FMath::Pow(Rand.FRand(),5.));
        Rock(X,Y,R);
        if (i%4==0)
            for(int j=0;j<6;++j)
                Rock(X+Rand.FRandRange(-4,4)*R,Y+Rand.FRandRange(-4,4)*R,R*Rand.FRandRange(.08,.37));
    }
    Rock(Target+6,-7,1.1);
    Rock(Target+4.2,-6.2,.44);
    Rock(Target-6.8,-4.6,.55);
    auto* Mesh=Part(Owner,true);
    Mesh->SetMaterial(0,LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Lunar/M_Regolith.M_Regolith")));
    M.Put(Mesh);
}
}

// Synthetic local craters registered to parent cells, outside the flight corridor.
std::shared_ptr<const HeightGrid> RefineSite(std::shared_ptr<const HeightGrid> Source)
{
    constexpr int N=384;
    auto Grid=std::make_shared<HeightGrid>();
    Grid->Width=Grid->Height=2*N+1;
    Grid->CenterX=13*Source->Dx;
    Grid->Dx=Source->Dx/N;
    Grid->Dy=Source->Dy/N;
    for(int j=0;j<Grid->Height;++j)
    for(int i=0;i<Grid->Width;++i)
        Grid->Z.push_back(Source->Sample(Grid->X(i),Grid->Y(j)));
    FRandomStream Stream(926);
    auto Bowl=[&](double X,double Y,double R)
    {
        if(FMath::Abs(Y)<3.6+1.65*R || !Grid->Contains(X-1.65*R,Y-1.65*R) ||
           !Grid->Contains(X+1.65*R,Y+1.65*R)) return;
        int I=FMath::RoundToInt((X-Grid->CenterX)/Grid->Dx)+N, J=FMath::RoundToInt(Y/Grid->Dy)+N;
        int W=FMath::CeilToInt(1.62*R/Grid->Dx), D=FMath::CeilToInt(1.62*R/Grid->Dy);
        double Depth=Stream.FRandRange(.16,.38);
        for(int j=FMath::Max(1,J-D);j<=FMath::Min(2*N-1,J+D);++j)
        for(int i=FMath::Max(1,I-W);i<=FMath::Min(2*N-1,I+W);++i)
        {
            double U=(Grid->X(i)-X)/R, V=(Grid->Y(j)-Y)/R;
            double Rough=NoiseAt(U*3+X,V*3+Y);
            double Q=FMath::Sqrt(U*U+V*V)*(1+.062*Rough);
            double Lip=.091*FMath::Exp(-30*(Q-1)*(Q-1))*(1+.5*Rough);
            Grid->Z[j*Grid->Width+i]+=R*(Lip-Depth*FMath::Max(0.,1.-Q*Q))*(1.-FMath::SmoothStep(1.24,1.5,Q));
        }
    };
    Bowl(512,-15,6.4);
    Bowl(498,-9,2.7);
    Bowl(491,12,4.1);
    for(int k=0;k<680;++k)
        Bowl(518+Stream.FRandRange(-39,39),Stream.FRandRange(-58,58),.34+3.5*FMath::Pow(Stream.FRand(),7.));
    auto Base=std::make_shared<HeightGrid>(*Source);
    Base->Inset=Grid;
    return Base;
}

void BuildMoon(UWorld* World, const Terrain& Ground, const GuidanceConfig& Guidance, AActor*& Surface)
{
    if (!Surface)
    {
        SetSun(World,{-17,-74,0},7.2,FColor(255,251,244),true);
        SetSun(World,{-40,62,0},.32,FColor(203,218,246),false);
        SetSun(World,{66,10,0},.24,FColor(195,204,222),false);
        // Sunlit exposure leaves the sky black.
    }
    else Surface->Destroy();
    Surface = Group(World);
    if (Ground.Type == TerrainType::Elevation)
    {
        AtlasSurface(Surface,*Ground.Grid);
        Scatter(Surface,Ground,Guidance.TargetX);
        return;
    }
    MeshData Moon;
    SurfaceGrid(Moon,Ground,Guidance.TargetX);
    auto* Floor = Part(Surface,true);
    Floor->SetMaterial(0, LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Lunar/M_Regolith.M_Regolith")));
    Moon.Put(Floor);

    Scatter(Surface,Ground,Guidance.TargetX);

    if(FParse::Param(FCommandLine::Get(),TEXT("DescentCompare"))) return;
    MeshData Zone;
    FVector Aim(Guidance.TargetX,Guidance.TargetY,TerrainHeight(Ground,Guidance.TargetX)+.035);
    for (int i = 0; i < 60; i++)
    {
        double A = i * UE_PI / 30;
        auto Point = [&](double T) { return Aim + FVector(FMath::Cos(T),FMath::Sin(T),0)*5; };
        Zone.Tube(Point(A), Point(A+.079),.022,.022,Color(0x74EDE8),4);
    }
    Zone.Put(Part(Surface,false));
}
