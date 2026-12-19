// Gravity LUT behavior against measured pitch, with synthetic Nm fixtures only.
#include <float.h>
#include <math.h>
#include <stdio.h>
#include "pitch_gravity_ff.h"

static int failures;
#define CHECK(x,s) do {if(!(x)){printf("FAIL: %s (%d)\n",s,__LINE__);++failures;}}while(0)
#define NEAR(x,y) (fabsf((x)-(y)) < 0.00002f)
static float rad(float deg) {return deg*0.017453292519943295f;}
static void zero_table(void) {
    unsigned i;
    for(i=0;i<PITCH_GRAVITY_POINT_COUNT;++i) pitch_gravity_torque_table_nm[i]=0;
    pitch_gravity_enabled=1;
    pitch_gravity_gain=1;
}
int main(void) {
    unsigned i;
    // The shipping table must apply no invented compensation before calibration.
    for(i=0;i<PITCH_GRAVITY_POINT_COUNT;++i)
        CHECK(NEAR(pitch_gravity_lookup_nm(rad(-180.0f+10.0f*i)),0),"uncalibrated table produces zero at every angle");
    zero_table();
    pitch_gravity_torque_table_nm[17]=-1; // -10deg
    pitch_gravity_torque_table_nm[18]=1;  //   0deg
    pitch_gravity_torque_table_nm[19]=3;  // +10deg
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(-10)),-1),"negative angle knot");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(0)),1),"zero angle knot");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(10)),3),"positive angle knot");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),2),"interpolate halfway through a 10-degree interval");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(-5)),0),"signed interpolation across zero torque");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(2.5f)),1.5f),"quarter-interval uses measured radians, not degrees directly");
    pitch_gravity_gain=.5f;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),1),"gain scales interpolated torque");
    pitch_gravity_enabled=0;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),0),"disabled compensation returns zero");
    pitch_gravity_enabled=1;pitch_gravity_gain=0;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),0),"gain zero disables compensation");
    zero_table();pitch_gravity_torque_table_nm[0]=-.3f;
    pitch_gravity_torque_table_nm[PITCH_GRAVITY_POINT_COUNT-1]=.4f;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(-180)),-.3f),"lower endpoint lookup");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(180)),.4f),"upper endpoint lookup");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(-200)),-.3f),"below grid clamps to first entry");
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(200)),.4f),"above grid clamps to final entry");
    CHECK(NEAR(pitch_gravity_lookup_nm(FLT_MAX),.4f),"large finite radians cannot overflow index conversion");
    CHECK(NEAR(pitch_gravity_lookup_nm(-FLT_MAX),-.3f),"negative large finite radians cannot overflow index conversion");
    CHECK(NEAR(pitch_gravity_lookup_nm(NAN),0),"NaN pitch produces no compensation");
    CHECK(NEAR(pitch_gravity_lookup_nm(INFINITY),0),"infinite pitch produces no compensation");
    CHECK(NEAR(pitch_gravity_lookup_nm(-INFINITY),0),"negative infinite pitch produces no compensation");
    zero_table();pitch_gravity_torque_table_nm[18]=NAN;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),0),"invalid lower sample cannot contaminate torque");
    zero_table();pitch_gravity_torque_table_nm[19]=INFINITY;
    CHECK(NEAR(pitch_gravity_lookup_nm(rad(5)),0),"invalid upper sample cannot contaminate torque");
    zero_table();pitch_gravity_torque_table_nm[18]=1;pitch_gravity_gain=NAN;
    CHECK(NEAR(pitch_gravity_lookup_nm(0),0),"invalid gain produces no compensation");
    pitch_gravity_gain=INFINITY;
    CHECK(NEAR(pitch_gravity_lookup_nm(0),0),"infinite gain produces no compensation");
    zero_table();pitch_gravity_torque_table_nm[18]=FLT_MAX;pitch_gravity_gain=2;
    CHECK(NEAR(pitch_gravity_lookup_nm(0),0),"overflowing torque result cannot propagate infinity");
    printf("%s: 10-degree gravity lookup and invalid-data handling\n",failures?"FAILED":"PASS");
    return failures?1:0;
}
