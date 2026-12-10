#include "box2d/box2d.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
static double now(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;}
int main(int argc,char**argv){
  int base=argc>1?atoi(argv[1]):40, steps=argc>2?atoi(argv[2]):300;
  double best=1e9; double sy=0; int contacts=0, awake=0;
  for(int trial=0;trial<5;++trial){
    b2WorldDef wd=b2DefaultWorldDef(); wd.workerCount=1; b2WorldId w=b2CreateWorld(&wd);
    b2BodyDef bd=b2DefaultBodyDef(); b2BodyId g=b2CreateBody(w,&bd);
    b2ShapeDef sd=b2DefaultShapeDef(); b2Polygon gp=b2MakeBox(200.0f,1.0f);
    bd.position=(b2Pos){0.0,-1.0}; b2DestroyBody(g); g=b2CreateBody(w,&bd); b2CreatePolygonShape(g,&sd,&gp);
    b2Polygon box=b2MakeBox(0.5f,0.5f); b2BodyId last=g;
    for(int i=0;i<base;++i) for(int j=i;j<base;++j){
      b2BodyDef d=b2DefaultBodyDef(); d.type=b2_dynamicBody;
      d.position=(b2Pos){ (double)((float)(j-i)*1.0f + (float)i*0.5f - (float)base*0.5f), (double)(0.5f+(float)i*1.0f) };
      last=b2CreateBody(w,&d); b2CreatePolygonShape(last,&sd,&box);}
    double t0=now(); for(int s=0;s<steps;++s) b2World_Step(w,1.0f/60.0f,4); double dt=(now()-t0)/steps;
    if(dt<best)best=dt; sy=b2Body_GetPosition(last).y; b2Counters c=b2World_GetCounters(w); contacts=c.contactCount; awake=b2World_GetAwakeBodyCount(w);
    b2DestroyWorld(w);}
  printf("C: %.1f us/step  (top y %.9g, contacts %d, awake %d)\n",best*1e6,sy,contacts,awake);}
