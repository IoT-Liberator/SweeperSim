/* SPDX-License-Identifier: Apache-2.0 */
/* Public, synthetic test for the shared presentation API. Link with sweepersim_engine. */
#include "../../crates/sim-core/src/abi/view/view.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static int line(void *v, const char *s) {
    return sweepersim_native_view_map_line_v1(v, (const uint8_t *)s, (uint32_t)strlen(s));
}
int main(int argc, char **argv) {
    void *v = sweepersim_native_view_create_v1();
    SweeperSimPhysicsV1 row = {0}, out[3] = {0};
    SweeperSimViewStatsV1 stats = {0};
    SweeperSimViewMapV1 map = {0};
    SweeperSimViewSweepV1 marks[2] = {0};
    SweeperSimViewElectricalV1 power = {0};
    assert(v && sizeof(row)==232 && sizeof(stats)==56 && sizeof(map)==112);
    assert(sizeof(power)==168 && sizeof(marks[0])==40);
    stats.size = sizeof(stats); map.size = sizeof(map); power.size = sizeof(power);
    marks[0].size = sizeof(marks[0]);
    assert(sweepersim_native_view_cursor_v1(v,0,out)<0);
    row.size = out[0].size = sizeof(row);
    row.abi = row.run = 1; row.rim[0] = 0.1;
    for (unsigned model=1; model<=4; model++) {
        if (model==3) continue; /* Reserved: no robot has it, so it paints no coverage. */
        assert(!sweepersim_native_view_reset_v1(v));
        assert(sweepersim_native_view_cursor_v1(v,UINT64_MAX,out)==0);
        assert(!sweepersim_native_view_cleaning_v1(v,1));
        row.model = model;
        for (unsigned i=1;i<=48003;i++) {
            row.sequence=i; row.ticks=(uint64_t)i*180000;
            assert(!sweepersim_native_view_push_v1(v,&row,1,i==6 ? 7 : 0));
            if (i%10==0) assert(!sweepersim_native_view_observe_v1(v,i*.0025,i*.0001,1,0));
        }
        assert(!sweepersim_native_view_stats_v1(v,&stats));
        assert(stats.count==48000 && stats.first_tick==720000 && stats.dropped==7);
        assert(sweepersim_native_view_history_v1(v,0,UINT64_MAX,out,3)==3);
        assert(out[0].sequence==4 && out[2].sequence==48003);
        assert(sweepersim_native_view_cursor_v1(v,1800001,out)==1 && out[0].sequence==10);
        double seconds=0;
        assert(sweepersim_native_view_brush_time_v1(v,1800001,&seconds)==1 && fabs(seconds-.0225)<1e-8);
        assert(sweepersim_native_view_coverage_at_v1(v,1800000,0,marks,2)==1);
        assert(sweepersim_native_view_coverage_at_v1(v,1800000,1,marks,2)==(model==4));
        assert(sweepersim_native_view_coverage_v1(v,marks,2)==2 && marks[1].join);
        row.epoch++; row.sequence++; row.ticks=0;
        assert(!sweepersim_native_view_push_v1(v,&row,1,0));
        assert(!sweepersim_native_view_stats_v1(v,&stats) && stats.count==1 && stats.brush_seconds==0);
        assert(!sweepersim_native_view_coverage_v1(v,marks,2));
    }
    SweeperSimViewRangeV1 range = {0};
    SweeperSimViewSweep3V1 sweep = {0};
    range.size = sizeof(range); sweep.size = sizeof(sweep);
    assert(sizeof(sweep)==56 && sizeof(range)==32);
    assert(!sweepersim_native_view_cleaning_v1(v,1));
    for (unsigned i=1;i<=36004;i++) {
        row.sequence++; row.ticks=(uint64_t)i*180000;
        assert(!sweepersim_native_view_push_v1(v,&row,1,0));
        assert(!sweepersim_native_view_observe_3d_v1(v,i*.0025,1,2,0,.1,.2,.3));
    }
    assert(!sweepersim_native_view_sweeps_v1(v,UINT64_MAX,0,0,NULL,0,&range));
    assert(range.first==4 && range.end==36004);
    assert(sweepersim_native_view_sweeps_v1(v,UINT64_MAX,1,36003,&sweep,1,&range)==1);
    assert(sweep.tick==row.ticks && sweep.az>sweep.bz && sweep.tz!=0);
    uint64_t revision=range.revision;
    assert(!sweepersim_native_view_clear_coverage_v1(v));
    assert(!sweepersim_native_view_sweeps_v1(v,UINT64_MAX,0,0,NULL,0,&range));
    assert(!range.end && range.revision!=revision);
    for (int i=0;i<8;i++) {
        char text[128];
        assert(!sweepersim_native_view_observe_3d_v1(v,100+i,1,1,0,0,0,0));
        assert(!sweepersim_native_view_observe_map_v1(v,i+.25,.8,1+i*.15,0));
        assert(!sweepersim_native_view_observe_map_v1(v,i+.35,.8,1+i*.15,0));
        snprintf(text,sizeof(text),"ROBOT_MAP_POSE t=%d valid=1 x_mm=%d y_mm=0 yaw=0 path=6",i+1,150*i);
        assert(!line(v,text));
    }
    assert(!line(v,"ROBOT_MAP_GRID x=512 y=512 w=3 h=2 walls=3 free=3 size=1024 cell_mm=50 rle=QoI="));
    assert(line(v,"ROBOT_MAP_GRID x=512 y=512 w=3 h=2 walls=3 free=3 size=1024 cell_mm=50 rle=Qo")<0);
    assert(!line(v,"ROBOT_MAP_PATH from=0 to=3 pts=1.5,0;150,0;300,0"));
    assert(!sweepersim_native_view_map_v1(v,&map) && (map.flags&4) && map.rms<1e-8 && fabs(sin(map.angle)-1)<1e-9);
    uint8_t cells[6]; float route[6];
    assert(sweepersim_native_view_cells_v1(v,cells,5)<0);
    assert(sweepersim_native_view_cells_v1(v,cells,6)==6 && cells[0]==1 && cells[5]==2);
    assert(sweepersim_native_view_route_v1(v,route,3)==3 && route[0]==1.5f);
    assert(!line(v,"ROBOT_MAP_STATUS state=none"));
    assert(!sweepersim_native_view_map_v1(v,&map) && !map.flags && !map.route_count && !map.width);
    uint8_t buf[16+92+40+40+16] = "RSimTLM2";
    uint32_t hz=72000000; double gain=12.5;
    memcpy(buf+8,&hz,4); buf[12]=60;
    buf[16]=5; buf[18]=76; buf[32]=9;
    for (int i=0;i<2;i++){
        uint8_t *p=buf+108+40*i;
        p[0]=(uint8_t)(6+i); p[2]=24; p[30]=13; p[31]=33;
        memcpy(p+32,&gain,8);
    }
    buf[188]=255;
    for(size_t i=0;i<sizeof(buf);i++) assert(!sweepersim_native_view_telemetry_v1(v,buf+i,1));
    assert(!sweepersim_native_view_electrical_v1(v,&power));
    assert(power.available==15 && power.power_count==1 && power.flags==9 && power.compass[1].gain==gain);
    assert(!sweepersim_native_view_reset_v1(v));
    for (int i=0;i<16;++i) {
        char text[128];
        snprintf(text,sizeof(text),"CORE virtual=%.3f",2.0+i*.2);
        assert(!sweepersim_native_view_clock_line_v1(v,(uint8_t*)text,(uint32_t)strlen(text)));
        snprintf(text,sizeof(text),"POSE x=%.3f y=0 yaw=0 rays=1",i*.15);
        assert(!sweepersim_native_view_clock_line_v1(v,(uint8_t*)text,(uint32_t)strlen(text)));
        if (i>=4) {
            snprintf(text,sizeof(text),"ROBOT_MAP_POSE t=%.3f valid=1 x_mm=%d y_mm=0 yaw=0 path=6",2.1+i*.2,150*(i-3));
            assert(!sweepersim_native_view_clock_line_v1(v,(uint8_t*)text,(uint32_t)strlen(text)));
            assert(!line(v,text));
        }
    }
    assert(!sweepersim_native_view_map_v1(v,&map) && (map.flags&4) && map.rms<1e-8);
    assert(!sweepersim_native_view_reset_v1(v));
    assert(!sweepersim_native_view_cleaning_v1(v,1));
    for (unsigned i=0;i<81;++i){
        row.sequence++; row.ticks=(uint64_t)i*180000;
        assert(!sweepersim_native_view_push_v1(v,&row,1,0));
    }
    assert(!sweepersim_native_view_observe_3d_v1(v,0,1,2,0,.1,0,0));
    assert(!sweepersim_native_view_observe_3d_v1(v,.2,1,2,0,.1,0,0));
    assert(!sweepersim_native_view_sweeps_v1(v,7200000,0,0,NULL,0,&range));
    assert(range.end>=8 && range.end<=10);
    SweeperSimViewScanV1 scan={0};scan.size=sizeof(scan);
    assert(sweepersim_native_view_scan_v1(NULL,4,2,.05,NULL,.097,&scan,NULL,0)==8);
    assert(scan.width==4 && scan.height==2 && scan.cell==.05);
    if(argc==2){
        const unsigned char expected[8]={2,1,2,1,2,1,2,0};
        unsigned char actual[8]={0};
        assert(sweepersim_native_view_scan_v1(argv[1],4,2,.05,"........",.097,&scan,actual,7)<0);
        assert(sweepersim_native_view_scan_v1(argv[1],4,2,.05,"........",.097,&scan,actual,8)==8);
        assert(!memcmp(actual,expected,8));
    }
    sweepersim_native_view_free_v1(v);
    puts("PASS shared view ABI, history, cursor, 4 brush sets, SLAM, partial TLM2, power and both compasses");
    return 0;
}
