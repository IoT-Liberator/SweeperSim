/* SPDX-License-Identifier: Apache-2.0 */
/* Public, synthetic test for the shared presentation API. Link with sweepersim_engine. */
#include "../src/abi/view/view.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv) {
    void *v = sweepersim_native_view_create_v1();
    SweeperSimPhysicsV1 row = {0}, out[3] = {0};
    SweeperSimViewStatsV1 stats = {0};
    SweeperSimViewRangeV1 range = {0};
    SweeperSimViewSweep3V1 sweeps[2] = {{0}};
    assert(v && sizeof(row)==232 && sizeof(stats)==56);
    assert(sizeof(sweeps[0])==56 && sizeof(range)==32);
    stats.size = sizeof(stats); range.size = sizeof(range); sweeps[0].size = sizeof(sweeps[0]);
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
            if (i%10==0) assert(!sweepersim_native_view_observe_3d_v1(v,i*.0025,i*.0001,1,0,0,0,0));
        }
        assert(!sweepersim_native_view_stats_v1(v,&stats));
        assert(stats.count==48000 && stats.first_tick==720000 && stats.dropped==7);
        assert(sweepersim_native_view_history_v1(v,0,UINT64_MAX,out,3)==3);
        assert(out[0].sequence==4 && out[2].sequence==48003);
        assert(sweepersim_native_view_cursor_v1(v,1800001,out)==1 && out[0].sequence==10);
        double seconds=0;
        assert(sweepersim_native_view_brush_time_v1(v,1800001,&seconds)==1 && fabs(seconds-.0225)<1e-8);
        assert(!sweepersim_native_view_sweeps_v1(v,1800000,0,0,NULL,0,&range) && range.end-range.first==1);
        assert(!sweepersim_native_view_sweeps_v1(v,1800000,1,0,NULL,0,&range));
        assert(range.end-range.first==(model==4));
        assert(!sweepersim_native_view_sweeps_v1(v,UINT64_MAX,0,0,NULL,0,&range));
        assert(sweepersim_native_view_sweeps_v1(v,UINT64_MAX,0,range.end-2,sweeps,2,&range)==2 && sweeps[1].join);
        row.epoch++; row.sequence++; row.ticks=0;
        assert(!sweepersim_native_view_push_v1(v,&row,1,0));
        assert(!sweepersim_native_view_stats_v1(v,&stats) && stats.count==1 && stats.brush_seconds==0);
        assert(!sweepersim_native_view_sweeps_v1(v,UINT64_MAX,0,0,NULL,0,&range) && range.end==range.first);
    }
    SweeperSimViewSweep3V1 sweep = {0};
    sweep.size = sizeof(sweep);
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
    puts("PASS shared view ABI, history, cursor, 4 brush sets and the reference scan");
    return 0;
}
