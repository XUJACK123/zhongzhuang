#include "gain1.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <assert.h>
int main(void) {
    Gain1 s={0};
    assert(gain1_selftest(&s));
    FILE *f=fopen("model_bundles/gain1/reference.bin","rb");
    assert(f);
    float row[178],a[6],worst=0,req=0;
    int cases=0,folds=0,delay=0,at=0,lane=0;
    double sum=0;
    while(fread(row,sizeof(float),178,f)==178) {
        memset(&s,0,sizeof(s));
        for(int t=0;t<650;t++) {
            if(t) assert(fread(row,sizeof(float),178,f)==178);
            assert(gain1_step(&s,row,a));
            assert(gain1_request(&s,row+166));
            for(int j=0;j<6;j++) {
                float d=fabsf(a[j]-row[160+j]);
                assert(isfinite(d) && fabsf(a[j])<=1);
                sum+=d;
                if(d>worst) {worst=d; at=t; lane=cases;}
                req=fmaxf(req,fabsf(row[166+j]-row[172+j]));
            }
        }
        folds+=s.fold_on; delay+=s.pred[0]>.5f; cases++;
    }
    assert(feof(f)); fclose(f);
    printf("cases=%d fold=%d delay=%d action max=%g (lane %d tick %d) mean=%g request max=%g\n",
           cases,folds,delay,worst,lane,at,sum/(cases*650*6),req);
    row[12]=NAN;
    assert(!gain1_step(&s,row,a));
    return cases!=16 || !folds || !delay || worst>.001f || req>.00001f;
}
