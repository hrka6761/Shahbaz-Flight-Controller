#include <cassert>
#include "shahbaz/modules/commander/Commander.hpp"
using namespace shahbaz::modules::commander;
int main(){
 FailsafeMachine f; FailsafeInput i{}; i.now=3000000; i.last_heartbeat=0;
 assert(f.update(i).state==FailsafeState::Normal); i.now=3000001;
 assert(f.update(i).state==FailsafeState::CommsLostHold); const auto entered=f.hold_start();
 i.now=entered+299999999; assert(f.update(i).state==FailsafeState::CommsLostHold);
 i.now=entered+300000000; assert(f.update(i).state==FailsafeState::LandAfterTimeout);
 FailsafeMachine baro; i={}; i.baro_valid=false; i.tof_valid=false;
 assert(baro.update(i).state==FailsafeState::CriticalUndefined);
 FailsafeMachine descend; i.tof_valid=true; i.tof_distance_m=1; i.tof_sample_time=100; i.now=100;
 const auto o=descend.update(i); assert(o.state==FailsafeState::TofFinalLand && o.tof_used);
 i.tof_sample_time=0; i.now=300000; assert(!descend.update(i).tof_used);
 Commander c; HealthResult healthy{}; assert(c.arm(healthy,10));
 FailsafeInput flight{}; flight.now=100; flight.landed=true; c.tick(flight);
 flight.now=200; flight.landed=false; c.tick(flight); flight.now=1200; c.tick(flight);
 assert(c.status().flight_time_ms==1);
 flight.now=2200; flight.landed=true; c.tick(flight); assert(!c.armed().armed && c.status().flight_time_ms==2);
}
