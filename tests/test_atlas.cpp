#include <algorithm>
#include <cmath>
#include <iostream>
#include "../src/experiments/flight.h"
#include "../src/experiments/runner.h"
#include "../src/experiments/scenarios.h"
#include "../src/sensors/slantrange.h"

int main(int argc, char** argv)
{
    int errors = 0;
    auto check = [&](bool pass, const char* name) {
        if (!pass) ++errors;
        std::cout << (pass ? "ok " : "FAIL ") << name << '\n';
    };
    // Non-planar cell distinguishes the actual mesh diagonal from bilinear
    // interpolation. A grazing ray must see the first ridge, not the far plain.
    auto grid = std::make_shared<HeightGrid>(HeightGrid{3,3,1.,1.,{0,0,0,0,10,0,0,0,0}});
    Terrain peak{TerrainType::Elevation,0,0,grid};
    check(grid->Sample(-.25,-.75)==2.5 && grid->Sample(-.75,-.25)==2.5, "both triangle interiors");
    check(std::abs(CastToGround(peak, {0,-1,5}, {0,1,-.1}, 100) -
                   5*std::sqrt(1.01)/10.1)<1e-9, "crossrange first hit");
    check(CastToGround(peak, {1,1,10}, {0,0,-1}, 3)==3, "range limit");
    auto base = std::make_shared<HeightGrid>(HeightGrid{5,5,2.,2.,std::vector<float>(25)});
    auto inset = std::make_shared<HeightGrid>(HeightGrid{5,5,1.,1.,std::vector<float>(25)});
    inset->CenterX = 2;
    inset->Z[12] = 10;
    base->Inset = inset;
    Terrain refined{TerrainType::Elevation,3,0,base};
    check(std::abs(CastToGround(refined, {1,0,5}, {1,0,0}, 9)-3.5)<1e-9 &&
          std::abs(CastToGround(refined, {5,0,11}, {0,0,-1}, 9)-1.)<1e-9,
          "nearest hit inside an offset refined patch");
    auto dem = LoadAtlas("data/atlas.f32");
    if (!dem) { std::cerr << "missing or corrupt Atlas grid\n"; return 1; }
    check(dem->Sample(0,0)==0 && std::abs(dem->Sample(dem->Dx,0)+7.26309)<.001,
          "PDS registration, units and datum");
    Scenario s = BaseScenario(1);
    s.Ground = {TerrainType::Elevation,0,0,dem};
    s.MapHeightError = 5;
    s.MapPositionError = 20;
    auto onboard = BuildMap(s);
    check(onboard.Mapped.Grid != dem && onboard.Mapped.Grid->Dx == 4*dem->Dx, "separate onboard map");
    FlightConfig fc;
    s = ToFlight(s,fc);
    const bool sweep = argc == 2 && std::string(argv[1]) == "--sweep";
    for (int mode = 0; mode < 3; ++mode)
    {
        const bool adaptive = mode > 0;
        fc.MapCompensation = mode == 2;
        s.Seed = 1;
        s.TwoBeams = adaptive;
        s.BeamSpacing = adaptive ? 25 : 0;
        auto cfg = ConfigFor(s, adaptive ? InfoSet::E : InfoSet::A, adaptive ? Policy::ThreeState : Policy::Latch);
        auto result = RunFlight(s,cfg,ControlConfig{},fc,200,true);
        check(result.Landed, "flight reached surface");
        double worst = 0.;
        for (const auto& sample : result.Log)
            for (const Vec3& hit : {sample.Hit1,sample.Hit2})
                worst = std::max(worst,std::abs(hit.Z-dem->Sample(hit.X,hit.Y)));
        check(worst < 1e-6, "every beam endpoint lies on the DEM");
        double height = 1e20;
        for (int i=0; i<4; ++i)
        {
            auto& pose = result.Touchdown;
            auto pad = pose.Pos + Rotate(pose.Att, PadOffset(i,fc.Vehicle));
            height = std::min(height,pad.Z-dem->Sample(pad.X,pad.Y));
        }
        check(height <= 0 && height > -1e-5, "first pad contacts terrain within 10 micrometers");
        const char* name = !adaptive ? "latch" : mode == 1 ? "adaptive" : "map compensated";
        std::cout << name << " time " << result.Time
                  << " speed " << result.VerticalSpeed << " cutoff " << result.CutoffAgl
                  << " safe " << result.Safe << " max ray error " << worst << '\n';
        if (mode == 2)
        {
            check(result.Safe, "map compensation lands seed 1 safely");
            // If the map is absent, enabling the option must have no effect.
            auto missing = s;
            missing.MapMissesFeature = true;
            auto one = RunFlight(missing,cfg,ControlConfig{},fc);
            FlightConfig plain = fc;
            plain.MapCompensation = false;
            auto two = RunFlight(missing,cfg,ControlConfig{},plain);
            check(one.Time == two.Time && one.VerticalSpeed == two.VerticalSpeed,
                  "no relief correction without the onboard grid");
        }
        if (sweep)
        {
            int safe = 0;
            double maxSpeed = 0.;
            for (s.Seed=1; s.Seed<=200; ++s.Seed)
            {
                auto trialCfg = ConfigFor(s,cfg.Disc.Set,cfg.Rule);
                auto trial = RunFlight(s,trialCfg,ControlConfig{},fc);
                safe += trial.Safe;
                maxSpeed = std::max(maxSpeed,trial.VerticalSpeed);
            }
            std::cout << name << " | safe " << safe << "/200 | peak touchdown speed " << maxSpeed << '\n';
        }
    }
    std::cout << (errors ? "atlas: FAIL" : "atlas: PASS") << '\n';
    return errors != 0;
}
