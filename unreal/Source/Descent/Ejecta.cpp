#include "DescentMode.h"
#include "Geometry.h"
#include "sensors/slantrange.h"
#include <algorithm>
#include "Camera/CameraActor.h"

// Stateless reconstruction from the last 1.25 seconds of actual commands.
// Emission stops at cutoff or first contact. Seeking and pausing do not
// advance any particle clock. This is an optical effect, not a force model.
void FDescentLane::Ejecta(double Time, const ADescentMode& Mode)
{
    const auto& Result=Simulation->Result();
    const double Strike=Contact && Replay.HullTime>=0 ? Time-Result.Time-Replay.HullTime : -1.;
    if (Sample.AglTrue>19. || (Contact && Time-Result.Time>1.25 && (Strike<0 || Strike>2.8)))
    {
        Dust->SetVisibility(false);
        return;
    }
    const FVector Eye=Camera->GetActorLocation()*.01;
    TArray<FVector> Vertices;
    TArray<FLinearColor> Colors;
    TArray<FVector2D> UVs;
    TArray<int32> Indices;
    const int Latest=FMath::FloorToInt(Time*32.);
    for(int n=FMath::Max(0,Latest-40);n<=Latest;++n)
    {
        double Birth=n/32., Age=Time-Birth;
        if (Age>=1.25 || (Result.Landed && Birth>=Result.Time)) continue;
        auto Next=std::upper_bound(Result.Log.begin(),Result.Log.end(),Birth,
            [](double T,const FlightRow& Row){ return T<Row.Time; });
        if (Next==Result.Log.begin()) continue;
        const auto& Row=*(Next-1);
        if (Row.Thrust<=0 || Row.AglTrue>19.) continue;
        const double dt=Birth-Row.Time;
        Vec3 Source=Row.Pos+dt*Row.Vel;
        Vec3 Axis=Rotate(Row.Att,{0,0,-1});
        const double Range=CastToGround(Mode.Ground,Source,Axis,22.);
        double Flux=(Row.Thrust/1600.)*(1.-FMath::SmoothStep(1.,18.,Range))/(1.+.065*Range*Range);
        if (Flux<.003) continue;
        Vec3 Hit=Source+Range*Axis;
        FRandomStream R(9217+n*571);
        for(int k=0;k<40;++k)
        {
            const double Theta=(k+R.FRand())*2*UE_PI/40.;
            FVector D(FMath::Cos(Theta),FMath::Sin(Theta),0);
            double Speed=R.FRandRange(8,26), Vertical=Speed*R.FRandRange(.025,.103);
            double Radius=R.FRandRange(.24,.75)+Age*Speed;
            FVector P=FVector(Hit.X,Hit.Y,Hit.Z)+D*Radius;
            P.Z+=.045+Vertical*Age-.81*Age*Age;
            double Width=R.FRandRange(.065,.21)*(1.+Age*3.);
            double Length=R.FRandRange(.53,1.28)*(1.+Age*2.);
            float Shade=R.FRandRange(.44,.91), SeedPhase=R.FRand();
            const double Gap=P.Z-TerrainHeight(Mode.Ground,P.X,P.Y);
            if(Gap < -Width || (P-Eye).SizeSquared()<.4) continue;
            double Density=Flux*FMath::SmoothStep(0.,.08,Age)*(1.-FMath::SmoothStep(.47,1.25,Age));
            Density*=FMath::Clamp((Gap+Width)/Width,0.,1.)/(1.+Age*2.8);
            if (Density<.01) continue;
            FVector Ray=(P-Eye).GetSafeNormal();
            FVector Along=(D+FVector(0,0,(Vertical-1.62*Age)/Speed)).GetSafeNormal();
            FVector Across=(Ray^Along).GetSafeNormal()*Width;
            Along*=Length;
            int Id=Vertices.Num();
            Vertices.Append({100.*(P-Along-Across),100.*(P+Along-Across),
                             100.*(P+Along+Across),100.*(P-Along+Across)});
            UVs.Append({{0,0},{1,0},{1,1},{0,1}});
            for(int i=0;i<4;++i) Colors.Add({float(.32*Density),Shade,SeedPhase,1});
            Indices.Append({Id,Id+1,Id+2,Id,Id+2,Id+3});
        }
    }
    // A hull strike throws a second, wider fan even when the engine is off.
    if(Strike>=0 && Strike<=2.8)
    {
        FRandomStream R(1821);
        const double Severity=FMath::Clamp(Result.VerticalSpeed/11.,.15,1.4);
        for(int k=0;k<640;++k)
        {
            const double A=R.FRandRange(0.,6.283185);
            const double Speed=Severity*R.FRandRange(1.4,9.8);
            const double Up=Severity*R.FRandRange(.32,2.48);
            const float Phase=R.FRand(), Shade=R.FRandRange(.34,.84);
            const double T=Strike-.085*Phase;
            if(T<0) continue;
            const FVector D(FMath::Cos(A),FMath::Sin(A),0);
            FVector P=FVector(Result.Touchdown.Pos.X,Result.Touchdown.Pos.Y,0)+(.55+T*Speed)*D;
            P.Z=TerrainHeight(Mode.Ground,Result.Touchdown.Pos.X,Result.Touchdown.Pos.Y)+.08+T*(Up-.81*T);
            if(P.Z<TerrainHeight(Mode.Ground,P.X,P.Y)) continue;
            const double Spread=.12+T*(.23+.18*Phase);
            FVector U=(D+FVector(0,0,(Up-1.62*T)/Speed)).GetSafeNormal();
            FVector V=((P-Eye)^U).GetSafeNormal()*Spread;
            U*=Spread*(1.5+Phase);
            int Id=Vertices.Num();
            Vertices.Append({100.*(P-U-V),100.*(P+U-V),100.*(P+U+V),100.*(P-U+V)});
            UVs.Append({{0,0},{1,0},{1,1},{0,1}});
            const double Density=.61*Severity*(1.-FMath::SmoothStep(1.,2.8,T))/(1.+2.5*T);
            for(int j=0;j<4;++j) Colors.Add({float(Density),Shade,Phase,1});
            Indices.Append({Id,Id+1,Id+2,Id,Id+2,Id+3});
        }
    }
    Dust->SetVisibility(!Vertices.IsEmpty());
    if (!Vertices.IsEmpty())
    {
        const FTransform Frame=Craft->GetActorTransform();
        for (auto& Point : Vertices) Point=Frame.InverseTransformPosition(Point);
        Dust->CreateMeshSection_LinearColor(0,Vertices,Indices,{},UVs,Colors,{},false,false);
    }
}
