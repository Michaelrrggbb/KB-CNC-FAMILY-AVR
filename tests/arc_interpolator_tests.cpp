#include "motion/arc_interpolator.h"
#include <math.h>
#include <cstdlib>
#include <iostream>
#include <string>
using namespace KB::Motion;
static int passed=0, failed=0;
static void check(bool ok,const char* name){ if(ok){++passed;std::cout<<"[PASS] "<<name<<"\n";}else{++failed;std::cout<<"[FAIL] "<<name<<"\n";} }
int main(){
    ArcInterpolator arc; ArcDefinition d{}; d.start={10,0,0}; d.target={0,10,0}; d.offsetI=-10; d.offsetJ=0; d.direction=ArcDirection::CounterClockwise; d.chordToleranceMm=0.25f;
    check(arc.prepare(d),"quarter-circle CCW prepares");
    check(arc.segmentCount()>1,"arc subdivides into linear segments");
    Position p{}; check(arc.point(arc.segmentCount(),p) && p.x==0 && p.y==10,"last point equals exact target");
    check(arc.point(1,p) && std::isfinite(p.x) && std::isfinite(p.y),"intermediate point is finite");
    check(std::abs(arc.radius()-10.0)<1e-8,"radius calculation");
    check(std::abs(arc.lengthMm()-5.0*std::acos(-1.0))<1e-5,"quarter-circle length");
    d.direction=ArcDirection::Clockwise; check(arc.prepare(d),"clockwise arc prepares");
    check(arc.sweepRadians()<0 && std::abs(arc.sweepRadians())>4.7,"clockwise sweep chooses long direction");
    d.target=d.start; d.direction=ArcDirection::CounterClockwise; check(arc.prepare(d),"full circle prepares");
    check(std::abs(arc.sweepRadians()-2.0*std::acos(-1.0))<1e-8,"same XY endpoint creates full circle");
    check(!arc.point(0,p),"index zero rejected");
    check(!arc.point(static_cast<uint16_t>(arc.segmentCount()+1),p),"index past end rejected");
    d.target={0,11,0}; check(!arc.prepare(d) && arc.lastError()==ArcError::RadiusMismatch,"mismatched endpoint radius rejected");
    d.target={0,10,0}; d.offsetI=0; d.offsetJ=0; check(!arc.prepare(d) && arc.lastError()==ArcError::InvalidRadius,"zero radius rejected");
    d.offsetI=-10; d.chordToleranceMm=0; check(!arc.prepare(d),"zero chord tolerance rejected");
    d.chordToleranceMm=0.000001f; d.maxSegments=4; check(!arc.prepare(d) && arc.lastError()==ArcError::TooManySegments,"segment limit enforced");
    d.maxSegments=512; d.start.x=NAN; check(!arc.prepare(d),"non-finite coordinates rejected");
    check(!arc.point(1,p),"points unavailable after failed prepare");
    std::cout<<"\nRESULT: "<<passed<<" passed, "<<failed<<" failed\n";
    return failed==0?0:1;
}
