#include "../ground.hpp"
#include "mission.hpp"
#include "snapshot_file.hpp"
#include "world.hpp"

#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
using namespace viewer;
using namespace std::chrono_literals;

void require(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

void same(const Atlas& a,const Atlas& b) {
    require(a.blueprint==b.blueprint,"Blueprint changed");
    if (a.blueprint) return;
    require(a.SolarSnapshot::encode()==b.SolarSnapshot::encode(),"Solar history or map camera changed");
    require(a.mapVehicle==b.mapVehicle && a.mapStage==b.mapStage,"Map lost the launched stack");
    require(bool(a.ground)==bool(b.ground) && bool(a.ascent)==bool(b.ascent) &&
            bool(a.orbital)==bool(b.orbital) && bool(a.entry)==bool(b.entry),"Different flight mode");
    if (a.surface()) {
        require(a.chase.yaw==b.chase.yaw && a.chase.elevation==b.chase.elevation &&
                a.chase.zoom==b.chase.zoom && a.chase.lift==b.chase.lift,"Chase camera changed");
        require(a.design==b.design && a.launchInclination==b.launchInclination,"Pad settings changed");
    }
    if (a.ground) {
        const auto& x=*a.ground;
        const auto& y=*b.ground;
        require(x.phase==y.phase && x.rate==y.rate && x.steps==y.steps && x.fraction==y.fraction &&
                x.x==y.x && x.y==y.y && x.z==y.z && x.vx==y.vx && x.vy==y.vy && x.vz==y.vz &&
                x.peak==y.peak && x.fuel==y.fuel && x.throttle==y.throttle && x.tilt==y.tilt &&
                x.bank==y.bank && x.automatic==y.automatic && x.approaching==y.approaching,"Hop diverged");
    }
    if (a.ascent) {
        const auto& x=*a.ascent;
        const auto& y=*b.ascent;
        require(x.phase==y.phase && x.seconds()==y.seconds() && x.rate==y.rate && x.terrain &&
                x.state==y.state && x.path==y.path && x.design==y.design && x.stage()==y.stage() &&
                x.waiting==y.waiting && x.mass()==y.mass() && x.stageFuel()==y.stageFuel() &&
                x.lastSeparationTime==y.lastSeparationTime && x.planeDegrees==y.planeDegrees &&
                x.autopilot==y.autopilot && x.throttle==y.throttle && x.heatLoad==y.heatLoad &&
                x.joint==y.joint && x.joints==y.joints && x.jets.momentum==y.jets.momentum &&
                x.jets.propellant==y.jets.propellant && x.sas==y.sas && x.stick==y.stick && x.pitchRate==y.pitchRate &&
                x.yawRate==y.yawRate && x.rollRate==y.rollRate &&
                a.debrisFocus==b.debrisFocus && a.flightData==b.flightData &&
                x.localBasis()==y.localBasis() && x.attitude.omega==y.attitude.omega &&
                x.gimbalEnabled==y.gimbalEnabled && x.deflection==y.deflection && x.stress==y.stress,"Ascent diverged");
        solar::StateWriter first,second;
        x.debris.write(first); y.debris.write(second);
        require(first.bytes==second.bytes,"Debris physics changed");
    }
    if (a.orbital) {
        const auto& x=*a.orbital;
        const auto& y=*b.orbital;
        require(x.vehicle==y.vehicle && x.active==y.active && x.provisional==y.provisional &&
                x.startTime==y.startTime && x.rate()==y.rate() && x.fraction==y.fraction &&
                x.time.currentTicks()==y.time.currentTicks() && x.time.latestTicks()==y.time.latestTicks() &&
                x.pilot.attitude.orientation.w==y.pilot.attitude.orientation.w &&
                x.pilot.attitude.orientation.v==y.pilot.attitude.orientation.v &&
                x.pilot.attitude.omega==y.pilot.attitude.omega && x.pilot.fuel==y.pilot.fuel &&
                x.pilot.remainder==y.pilot.remainder && x.pilot.jets.momentum==y.pilot.jets.momentum &&
                x.pilot.jets.propellant==y.pilot.jets.propellant &&
                x.time.displayCraft()==y.time.displayCraft(),"Orbital coast diverged");
    }
    if (a.entry) {
        const auto& x=*a.entry;
        const auto& y=*b.entry;
        require(x.terrain && x.phase==y.phase && x.rate==y.rate && x.seconds()==y.seconds() &&
                x.state==y.state && x.height()==y.height() && x.canopyFraction()==y.canopyFraction() &&
                x.heatLoad==y.heatLoad && x.peakHeatRate==y.peakHeatRate && x.peakLoad==y.peakLoad &&
                x.peakQ==y.peakQ && x.burn.prograde==y.burn.prograde,"Reentry diverged");
    }
}

bool paused(const Atlas& a) {
    if (a.entry) return a.entry->paused;
    if (a.orbital) return a.orbital->paused;
    if (a.ascent) return a.ascent->paused;
    if (a.ground) return a.ground->paused;
    return a.time.paused();
}

struct Fixtures {
    NSURL* folder;
    bool writing;

    NSURL* file(NSString* name) const { return [folder URLByAppendingPathComponent:name]; }

    // Both processes run the same uninterrupted reference. Only the reader
    // opens the previous process's files, always in a fresh Display.
    void checkpoint(NSString* name,Display& reference,auto next) const {
        std::cout << (writing?"Writing ":"Reopening ") << name.UTF8String << std::endl;
        auto& a=reference.atlas.value();
        if (a.mission() || a.ground) a.chase={-.73,.42,1.39,.25};
        if (writing) {
            saveFile(file(name),reference);
            next(reference);
            return;
        }
        Display loaded;
        openFile(file(name),loaded);
        auto& b=loaded.atlas.value();
        same(b,a);
        if (!a.blueprint) {
            require(paused(b),"Reopened while running");
            if (b.mission()) missionView::advance(b,1s);
            else if (b.ground) groundView::advance(b,1s);
            else b.time.advance(1s);
            same(b,a);
            if (!paused(a)) loaded.perform(Action::play);
            require(paused(b)==paused(a),"Could not resume");
        }
        next(reference);
        next(loaded);
        same(loaded.atlas.value(),reference.atlas.value());
    }

    void damage(NSString* source,NSString* bad,bool truncate,Display& current) const {
        if (writing) {
            auto* data=[NSMutableData dataWithContentsOfURL:file(source)];
            require(data.length>32,"Missing source fixture");
            if (truncate) data.length/=2;
            else static_cast<unsigned char*>(data.mutableBytes)[data.length/2]^=1;
            require([data writeToURL:file(bad) atomically:YES],"Cannot write damaged fixture");
            return;
        }
        require([NSFileManager.defaultManager fileExistsAtPath:file(bad).path],"Missing damaged fixture");
        const auto before=current.atlas.value();
        try { openFile(file(bad),current); }
        catch (const std::exception&) {
            same(current.atlas.value(),before);
            require(paused(current.atlas.value())==paused(before),"Rejected file changed playback");
            return;
        }
        throw std::runtime_error("Accepted damaged file");
    }
};

void workshopAndRange(const Fixtures& f) {
    Display rocket;
    rocket.perform(Action::buildRocket);
    rocket.perform(Action::engine3);
    rocket.perform(Action::morePayload);
    rocket.perform(Action::autoStage);
    require(rocket.atlas->blueprint->twr()<1,"Expected a heavy draft");
    f.checkpoint(@"draft.perirocket",rocket,[](Display& d) {
        d.perform(Action::buildLaunch);
        require(d.atlas->blueprint && !d.atlas->ascent,"Low thrust draft launched");
        d.perform(Action::engine4);
    });

    Display hop;
    hop.perform(Action::groundSite);
    hop.perform(Action::faster);
    hop.perform(Action::groundLaunch);
    hop.perform(Action::bankRight);
    hop.perform(Action::steerLeft);
    groundView::advance(*hop.atlas,1003ms);
    f.checkpoint(@"hop.perihelion",hop,[](Display& d) {
        const auto steps=d.atlas->ground->steps;
        groundView::advance(*d.atlas,2ms);
        require(d.atlas->ground->steps==steps+1,"Lost partial hop step");
    });
    f.damage(@"draft.perirocket",@"short.perirocket",true,hop);
    f.damage(@"hop.perihelion",@"damaged.perihelion",false,hop);
    f.damage(@"hop.perihelion",@"short.perihelion",true,hop);
}

void staging(const Fixtures& f) {
    Display d;
    d.perform(Action::buildRocket);
    d.perform(Action::autoStage);
    d.perform(Action::buildLaunch);
    d.perform(Action::bankRight);
    d.perform(Action::faster);
    d.perform(Action::groundLaunch);
    auto& a=*d.atlas;
    for (int i=0;i<250 && a.ascent && !a.ascent->waiting;++i) missionView::advance(a,125ms);
    require(a.ascent && a.ascent->waiting,"Expected a spent booster");
    missionView::advance(a,12ms); // At 8x, 16 ms straddles the next 125 ms step.
    f.checkpoint(@"burnout.perihelion",d,[](Display& d) {
        auto& a=*d.atlas;
        const double start=a.ascent->seconds();
        d.perform(Action::separate);
        d.perform(Action::rollLeft);
        d.perform(Action::throttleDown);
        missionView::advance(a,4ms);
        require(a.ascent->stage()==2 && !a.ascent->waiting && a.ascent->seconds()==start+.125,
                "Manual staging or partial ascent step lost");
    });
    f.checkpoint(@"upper.perihelion",d,[](Display& d) { missionView::advance(*d.atlas,450ms); });
}

void recovery(const Fixtures& f) {
    Display d;
    d.perform(Action::buildRocket);
    d.perform(Action::lessPayload);
    d.perform(Action::autoStage);
    const auto rocket=*d.atlas->blueprint;
    auto design=f.file(@"vehicle.perirocket");
    auto named=f.file(@"named.perihelion");
    auto bookmark=f.file(@"last-path.txt");
    if (f.writing) saveFile(design,d);
    else {
        d.perform(Action::buildCancel);
        openFile(design,d);
        require(d.atlas->blueprint==rocket,"Changed custom stack");
    }
    d.perform(Action::buildLaunch);
    require(d.atlas->ascent && d.atlas->design==rocket && !activeFlight(d),"Rollout or pad recovery");
    d.perform(Action::groundLaunch);
    require(d.atlas->pick({1236,761},{1280,800})==Action::flightSettings &&
            d.atlas->pick({1147,761},{1280,800})==Action::orbitalMap,"Compact flight controls");
    d.perform(Action::flightSettings);
    require(d.atlas->pick({1160,416},{1280,800})==Action::save,"Missing flight save");
    d.perform(Action::flightSettings);
    missionView::advance(*d.atlas,3221ms);
    auto first=*d.atlas;
    if (f.writing) {
        saveFile(named,d);
        auto url=saveRecovery(f.folder,nil,d);
        require(url && [url.path writeToURL:bookmark atomically:YES encoding:NSUTF8StringEncoding error:nullptr],
                "Missing recovery file");
    }
    auto path=[NSString stringWithContentsOfURL:bookmark encoding:NSUTF8StringEncoding error:nullptr];
    require(path.length,"Missing recovery path");
    auto url=[NSURL fileURLWithPath:path];
    missionView::advance(*d.atlas,2901ms);
    d.perform(Action::play);
    if (f.writing) {
        NSString* token=url.URLByDeletingPathExtension.lastPathComponent;
        openFile(design,d);
        auto updated=saveRecovery(f.folder,token,d);
        require(d.atlas->blueprint==rocket,"Recovery changed the parked design");
        require([updated.path isEqualToString:path],"Did not reuse recovery slot");
        Display idle;
        require(!saveRecovery(f.folder,token,idle),"Idle quit replaced a flight");
        return;
    }
    Display resumed;
    openFile(named,resumed);
    same(*resumed.atlas,first);
    openFile(url,resumed);
    same(*resumed.atlas,*d.atlas);
    require(paused(*resumed.atlas),"Recovery advanced without pilot input");
    openFile(design,resumed);
    resumed.perform(Action::buildCancel);
    same(*resumed.atlas,*d.atlas);
    for (auto flight:{&d,&resumed}) {
        flight->perform(Action::play);
        missionView::advance(*flight->atlas,20s);
    }
    same(*resumed.atlas,*d.atlas);
}

void flight(const Fixtures& f) {
    Display d;
    d.perform(Action::orbitMission);
    d.perform(Action::groundLaunch);
    auto& a=*d.atlas;
    missionView::advance(a,285s);
    d.perform(Action::faster);
    missionView::advance(a,10001ns);
    require(a.orbital && a.orbital->fraction && a.orbital->vehicle && a.orbital->provisional,
            "Expected fractional provisional orbit");
    f.checkpoint(@"coast.perihelion",d,[](Display& d) { missionView::advance(*d.atlas,350s); });
    d.perform(Action::keepOrbit);
    require(a.mapVehicle && a.mapStage==1 && a.time.paused(),"Lost upper stage accepting orbit");
    f.checkpoint(@"map.perihelion",d,[](Display& d) {
        d.perform(Action::followFlight);
        const auto& a=*d.atlas;
        require(a.orbital && a.orbital->vehicle==a.mapVehicle && a.orbital->active==1 &&
                a.orbital->time.displayCraft()==a.time.displayCraft(),"Map to Z lost the vehicle");
    });
    d.perform(Action::returnMission);
    require(a.entry && a.entry->valid,"Return unavailable");
    d.perform(Action::groundLaunch);
    for (int i=0;i<400 && a.entry->heatRate<350000;++i) missionView::advance(a,250ms);
    require(a.entry->phase==solar::EntryFlight::Phase::entry,"No atmospheric descent");
    missionView::advance(a,1703us);
    f.checkpoint(@"entry.perihelion",d,[](Display& d) { missionView::advance(*d.atlas,1ms); });
    for (int i=0;i<400 && a.entry->canopyFraction()<.2;++i) missionView::advance(a,250ms);
    require(a.entry->canopyFraction()>=.2 && a.entry->canopyFraction()<1,"No partial canopy");
    f.checkpoint(@"chute.perihelion",d,[](Display& d) {
        missionView::advance(*d.atlas,400s);
        const auto& e=*d.atlas->entry;
        const auto up=solar::earth::rotate((1/norm(e.state.position))*e.state.position,-(e.epoch+e.seconds()));
        require(e.success() && std::abs(e.altitude()-world::height(solar::earthIndex,up))<.01,
                "Recovery missed terrain");
    });
}

void burns(const Fixtures& f) {
    Display d;
    d.perform(Action::atlas);
    auto& t=d.atlas->time;
    t.place({});
    t.advance(512s); // The default spacecraft map rate is 1/512 day per second.
    require(t.run().state().steps()==solar::Timeline::perDay &&
            t.execute({0,20,0,0}) && t.execute({0,0,5,0}),"Day boundary impulses");
    t.singleStep(-1);
    f.checkpoint(@"rewound.perihelion",d,[](Display& d) {
        auto& t=d.atlas->time;
        require(t.currentTicks()<t.latestTicks(),"Lost the recorded future");
        t.singleStep(1);
    });
    f.checkpoint(@"burns.perihelion",d,[](Display& d) {
        auto& t=d.atlas->time;
        const auto after=t.displayCraft();
        t.singleStep(-1);
        t.singleStep(1);
        require(t.displayCraft()==after,"Impulse replay changed velocity");
        t.singleStep(-1);
        require(t.execute({0,10,0,0}) && t.run().flight()->burns.size()==1 &&
                t.latestTicks()==t.currentTicks(),"Retained superseded future after branching");
    });
}
} // namespace

int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            const std::string_view mode=argc==2?argv[1]:"";
            require(mode=="write" || mode=="read","Expected write or read");
            Fixtures f{[NSURL fileURLWithPath:@"ResumeChecks" isDirectory:YES],mode=="write"};
            if (f.writing)
                require([NSFileManager.defaultManager createDirectoryAtURL:f.folder
                    withIntermediateDirectories:YES attributes:nil error:nullptr],"Cannot create ResumeChecks");
            workshopAndRange(f);
            staging(f);
            recovery(f);
            flight(f);
            burns(f);
        } catch (const std::exception& e) {
            std::cerr << "Resume check failed: " << e.what() << '\n';
            return 1;
        }
    }
}
