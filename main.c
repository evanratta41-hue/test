#include <3ds.h>
#include <citro2d.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HW 40.f
#define HL 60.f
#define CEIL 22.f
#define GW 11.f
#define GH 8.f
#define BR 2.4f
#define CR 1.6f
#define DT (1.f/60.f)

typedef struct { float x,y,z; } V;
typedef struct { V p,v; float yaw,pitch,boost; int team,jumps,ground; } Car;
typedef struct { int fwd,turnx,turny,back,jump,jumpd,boost,drift; float steer,tilt; } In;

enum { ACC,BRK,JMP,BST,DRF,CAM,NACT };
static const char *actName[NACT]={"Accelerate","Brake/reverse","Jump","Boost","Drift","Ball cam"};
static u32 bind[NACT]={KEY_R,KEY_L,KEY_B,KEY_A,KEY_X,KEY_Y};
static const u32 btn[]={KEY_A,KEY_B,KEY_X,KEY_Y,KEY_L,KEY_R,KEY_ZL,KEY_ZR,KEY_DUP,KEY_DDOWN,KEY_DLEFT,KEY_DRIGHT,KEY_SELECT};
static const char *btnName[]={"A","B","X","Y","L","R","ZL","ZR","Up","Down","Left","Right","Select"};
#define NBTN 13
#define CFG "sdmc:/turbopitch.cfg"

static Car car[6]; static int ncar, size=2, skill=1, score[2], ballcam=1;
static V ball, bv; static float roll, clockT, pauseT;
static float padT[6]; static const V pad[6]={{-32,0,-42},{32,0,-42},{-34,0,0},{34,0,0},{-32,0,42},{32,0,42}};

static V add(V a,V b){return (V){a.x+b.x,a.y+b.y,a.z+b.z};}
static V sub(V a,V b){return (V){a.x-b.x,a.y-b.y,a.z-b.z};}
static V mul(V a,float s){return (V){a.x*s,a.y*s,a.z*s};}
static float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static float len(V a){return sqrtf(dot(a,a));}
static float clampf(float v,float a,float b){return v<a?a:v>b?b:v;}
static float wrap(float a){while(a>3.14159f)a-=6.28318f;while(a<-3.14159f)a+=6.28318f;return a;}

static void kickoff(void){
    ball=(V){0,BR,0}; bv=(V){0,0,0};
    for(int i=0;i<ncar;i++){
        Car *c=&car[i]; int t=i&1, s=i/2; float side=t?1:-1;
        float x=s==0?0:(s==1?-16:16);
        *c=(Car){.p={x,0,side*(s?34:26)},.yaw=t?3.14159f:0,.boost=34,.team=t,.ground=1};
    }
    pauseT=2;
}
static void start(void){ ncar=size*2; score[0]=score[1]=0; clockT=300; memset(padT,0,sizeof padT); kickoff(); }

/* Arena bounds. The end walls are open inside the goal mouth. */
static void walls(V *p,V *v,float r,float e){
    if(fabsf(p->x)>HW-r){ p->x=copysignf(HW-r,p->x); v->x*=-e; }
    int mouth=fabsf(p->x)<GW-r*.5f && p->y<GH;
    float lim=mouth?HL+6:HL-r;
    if(fabsf(p->z)>lim){ p->z=copysignf(lim,p->z); v->z*=-e; }
    if(p->y>CEIL-r){ p->y=CEIL-r; v->y*=-e; }
}

static void drive(Car *c,In in){
    float fx=sinf(c->yaw), fz=cosf(c->yaw);
    int boosting=in.boost && c->boost>0;
    if(boosting) c->boost-=33*DT;
    if(c->ground){
        float f=c->v.x*fx+c->v.z*fz, s=c->v.x*fz-c->v.z*fx;
        if(in.fwd) f+=(f<30?28:0)*DT;
        if(in.back) f-=(f>0?50:(f>-16?20:0))*DT;
        if(boosting) f+=38*DT;
        f*=1-.35f*DT; f=clampf(f,-20,46);
        s*=1-(in.drift?1.2f:11.f)*DT;
        c->yaw+=-in.steer*(in.drift?3.6f:2.5f)*clampf(f/12,-1,1)*DT;
        fx=sinf(c->yaw); fz=cosf(c->yaw);
        c->v.x=fx*f+fz*s; c->v.z=fz*f-fx*s; c->pitch=0;
        if(in.jumpd){ c->v.y=13; c->ground=0; c->jumps=1; }
    } else {
        c->yaw-=in.steer*3*DT;
        c->pitch=clampf(c->pitch+in.tilt*3*DT,-1.4f,1.4f);
        if(boosting){ float k=36*DT, cp=cosf(c->pitch);
            c->v=add(c->v,(V){fx*cp*k,sinf(c->pitch)*k,fz*cp*k}); }
        if(in.jumpd && c->jumps){ c->jumps=0;
            float st=in.steer, tl=in.tilt;
            if(fabsf(st)+fabsf(tl)>.4f){ /* dodge: stick up is forward */
                float fw=-tl, rt=st;
                c->v.x+=(fx*fw-fz*rt)*14; c->v.z+=(fz*fw+fx*rt)*14; c->v.y=2;
            } else c->v.y+=11;
        }
    }
    c->v.y-=25*DT;
    float sp=len(c->v); if(sp>48) c->v=mul(c->v,48/sp);
    c->p=add(c->p,mul(c->v,DT));
    if(c->p.y<=0){ c->p.y=0; c->v.y=0; c->ground=1; c->jumps=0; } else c->ground=0;
    V q=add(c->p,(V){0,CR,0}); walls(&q,&c->v,CR,.2f); c->p=sub(q,(V){0,CR,0});
}

static In bot(int i){
    Car *c=&car[i]; In in={0};
    float goal=c->team?-HL:HL, mine=sqrtf(powf(ball.x-c->p.x,2)+powf(ball.z-c->p.z,2));
    int rank=0;
    for(int j=c->team;j<ncar;j+=2) if(j!=i && len(sub(ball,car[j].p))<len(sub(ball,c->p))) rank++;
    float lead=clampf(mine/40,0,1)*(skill*.3f);
    V b=add(ball,mul(bv,lead)), t;
    if(rank==0){
        V d=sub((V){0,0,goal},(V){b.x,0,b.z}); d=mul(d,1/(len(d)+.01f));
        t=sub(b,mul(d,mine>9?6:0));
    } else t=(V){b.x*.5f+(rank==1?-9:0),0,rank==1?b.z-(c->team?-22:22):-goal*.8f};
    float a=wrap(atan2f(t.x-c->p.x,t.z-c->p.z)-c->yaw);
    in.steer=clampf(-a*2,-1,1);
    float far=sqrtf(powf(t.x-c->p.x,2)+powf(t.z-c->p.z,2));
    in.fwd=rank==0||far>7;
    if(skill==0 && len(c->v)>18) in.fwd=0;
    in.drift=fabsf(a)>2 && len(c->v)>8;
    in.boost=skill>0 && fabsf(a)<.25f && far>(skill==2?12:25);
    in.jumpd=rank==0 && c->ground && mine<7 && ball.y>3.5f && ball.y<4+skill*3 && rand()%8<=skill*2;
    return in;
}

static void step(In me){
    if(pauseT>0){ pauseT-=DT; return; }
    for(int i=0;i<ncar;i++){
        Car *c=&car[i]; drive(c,i?bot(i):me);
        for(int k=0;k<6;k++) if(padT[k]<=0 && c->boost<100 && fabsf(c->p.x-pad[k].x)<4 && fabsf(c->p.z-pad[k].z)<4 && c->p.y<2){ c->boost=100; padT[k]=8; }
        V n=sub(ball,add(c->p,(V){0,CR*.6f,0})); float d=len(n);
        if(d<BR+CR && d>.01f){
            n=mul(n,1/d); ball=add(ball,mul(n,BR+CR-d));
            float rel=dot(sub(c->v,bv),n);
            if(rel>0){ bv=add(bv,mul(n,rel*1.5f+2)); bv.y+=rel*.12f; c->v=sub(c->v,mul(n,rel*.25f)); }
        }
    }
    for(int i=0;i<ncar;i++) for(int j=i+1;j<ncar;j++){
        V n=sub(car[j].p,car[i].p); float d=len(n);
        if(d<CR*2 && d>.01f){ n=mul(n,1/d); V push=mul(n,(CR*2-d)/2);
            car[i].p=sub(car[i].p,push); car[j].p=add(car[j].p,push);
            float rel=dot(sub(car[i].v,car[j].v),n);
            if(rel>0){ car[i].v=sub(car[i].v,mul(n,rel*.6f)); car[j].v=add(car[j].v,mul(n,rel*.6f)); } }
    }
    bv.y-=17*DT; bv=mul(bv,1-.08f*DT);
    float sp=len(bv); if(sp>60) bv=mul(bv,60/sp);
    ball=add(ball,mul(bv,DT)); roll+=len(bv)*DT/BR;
    if(ball.y<BR){ ball.y=BR; bv.y=bv.y<-2?-bv.y*.65f:0; bv.x*=1-.3f*DT; bv.z*=1-.3f*DT; }
    walls(&ball,&bv,BR,.75f);
    for(int k=0;k<6;k++) if(padT[k]>0) padT[k]-=DT;
    if(fabsf(ball.z)>HL+BR){ score[ball.z>0?0:1]++; kickoff(); }
    if(clockT>0) clockT-=DT;
}

/* PS1-style renderer: flat polygons, whole-pixel vertex snapping, painter's sort */
typedef struct { float x[3],y[3],d; u32 c; } Tri;
static Tri tri[1400]; static int ntri;
static V cam; static float cy_,sy_;
static V view(V p){ V d=sub(p,cam); V r={-d.x*cy_+d.z*sy_,d.y,d.x*sy_+d.z*cy_};
    return (V){r.x, r.y*.97f+r.z*.243f, r.z*.97f-r.y*.243f}; }
static u32 shade(int r,int g,int b,float k){ return C2D_Color32(r*k,g*k,b*k,255); }

static void poly(const V *w,int n,u32 col,float bias){
    V in[4],out[8]; int m=0; float depth=0;
    for(int i=0;i<n;i++) in[i]=view(w[i]);
    for(int i=0;i<n;i++){ V a=in[i], b=in[(i+1)%n];
        if(a.z>1) out[m++]=a;
        if((a.z>1)!=(b.z>1)) out[m++]=add(a,mul(sub(b,a),(1-a.z)/(b.z-a.z))); }
    if(m<3) return;
    float sx[8],sy[8];
    for(int i=0;i<m;i++){ sx[i]=floorf((200+out[i].x*250/out[i].z)/2)*2; sy[i]=floorf((110-out[i].y*250/out[i].z)/2)*2; depth+=out[i].z; }
    for(int i=1;i+1<m && ntri<1400;i++)
        tri[ntri++]=(Tri){{sx[0],sx[i],sx[i+1]},{sy[0],sy[i],sy[i+1]},depth/m+bias,col};
}
static void flush(int sort);
static int cmp(const void *a,const void *b){ float d=((const Tri*)b)->d-((const Tri*)a)->d; return d>0?1:d<0?-1:0; }
static void flush(int sort){
    if(sort) qsort(tri,ntri,sizeof(Tri),cmp);
    for(int i=0;i<ntri;i++){ Tri *t=&tri[i];
        C2D_DrawTriangle(t->x[0],t->y[0],t->c,t->x[1],t->y[1],t->c,t->x[2],t->y[2],t->c,0); }
    ntri=0;
}
static void quad(V a,V b,V c,V d,u32 col){ V q[4]={a,b,c,d}; poly(q,4,col,0); }

static void box(V o,float yaw,float pitch,V mid,V h,int r,int g,int b){
    V p[8];
    for(int i=0;i<8;i++){
        V l={mid.x+((i&1)?h.x:-h.x), mid.y+((i&2)?h.y:-h.y), mid.z+((i&4)?h.z:-h.z)};
        float y=l.y*cosf(pitch)+l.z*sinf(pitch), z=l.z*cosf(pitch)-l.y*sinf(pitch);
        p[i]=add(o,(V){l.x*cosf(yaw)+z*sinf(yaw), y, z*cosf(yaw)-l.x*sinf(yaw)});
    }
    static const int f[6][4]={{2,3,7,6},{0,1,3,2},{4,5,7,6},{0,2,6,4},{1,3,7,5},{0,1,5,4}};
    static const float k[6]={1,.6f,.85f,.7f,.75f,.4f};
    V cen={0,0,0}; for(int i=0;i<8;i++) cen=add(cen,mul(p[i],.125f));
    for(int i=0;i<6;i++){ V q[4], fc={0,0,0};
        for(int j=0;j<4;j++){ q[j]=p[f[i][j]]; fc=add(fc,mul(q[j],.25f)); }
        if(dot(sub(fc,cen),sub(cam,fc))>0) poly(q,4,shade(r,g,b,k[i]),0);
    }
}

static void render(void){
    Car *me=&car[0];
    float yaw=ballcam?atan2f(ball.x-me->p.x,ball.z-me->p.z):me->yaw;
    cy_=cosf(yaw); sy_=sinf(yaw);
    cam=add(me->p,(V){-sy_*13,6,-cy_*13});
    cam.x=clampf(cam.x,-HW+1,HW-1); cam.z=clampf(cam.z,-HL-4,HL+4);
    for(int i=0;i<8;i++) for(int j=0;j<12;j++){
        float x=-HW+i*10, z=-HL+j*10;
        quad((V){x,0,z},(V){x+10,0,z},(V){x+10,0,z+10},(V){x,0,z+10},(i+j)&1?shade(52,120,60,1):shade(44,102,52,1));
    }
    for(int k=0;k<6;k++){ V p=pad[k]; quad(add(p,(V){-2,0,0}),add(p,(V){0,0,2}),add(p,(V){2,0,0}),add(p,(V){0,0,-2}),padT[k]>0?shade(90,90,60,1):shade(255,200,40,1)); }
    for(int s=-1;s<=1;s+=2){
        for(int j=0;j<12;j++){ float z=-HL+j*10, x=s*HW;
            quad((V){x,0,z},(V){x,3,z},(V){x,3,z+10},(V){x,0,z+10},shade(80,80,110,(j&1)?1:.8f)); }
        float z=s*HL; u32 wc=shade(80,80,110,.9f), gc=s>0?shade(230,120,30,1):shade(40,110,230,1);
        quad((V){-HW,0,z},(V){-GW,0,z},(V){-GW,3,z},(V){-HW,3,z},wc);
        quad((V){GW,0,z},(V){HW,0,z},(V){HW,3,z},(V){GW,3,z},wc);
        for(int x=-1;x<=1;x+=2) quad((V){x*GW,0,z},(V){x*(GW+1),0,z},(V){x*(GW+1),GH,z},(V){x*GW,GH,z},gc);
        quad((V){-GW,GH,z},(V){GW,GH,z},(V){GW,GH+1,z},(V){-GW,GH+1,z},gc);
    }
    flush(0);
    quad((V){ball.x-2,.05f,ball.z},(V){ball.x,.05f,ball.z+2},(V){ball.x+2,.05f,ball.z},(V){ball.x,.05f,ball.z-2},shade(15,40,20,1));
    flush(0);
    for(int i=0;i<ncar;i++){ Car *c=&car[i]; int r=c->team?230:40,g=c->team?120:110,b=c->team?30:230;
        box(c->p,c->yaw,c->pitch,(V){0,.9f,0},(V){1.3f,.5f,2},r,g,b);
        box(c->p,c->yaw,c->pitch,(V){0,1.7f,-.3f},(V){.9f,.35f,.8f},i?190:250,i?190:250,i?200:250);
    }
    for(int i=0;i<8;i++) for(int j=0;j<5;j++){
        V q[4]; for(int k=0;k<4;k++){
            float a=(i+(k==1||k==2))*.785398f+roll, e=-1.5708f+(j+(k>1))*.628318f;
            q[k]=add(ball,(V){BR*cosf(e)*sinf(a),BR*sinf(e),BR*cosf(e)*cosf(a)}); }
        V fc=mul(add(q[0],q[2]),.5f);
        if(dot(sub(fc,ball),sub(cam,fc))>0) poly(q,4,shade(235,235,225,((i+j)&1)?.55f+j*.1f:.35f+j*.1f),0);
    }
    flush(1);
    C2D_DrawRectSolid(290,222,0,100,10,shade(30,30,30,1));
    C2D_DrawRectSolid(290,222,0,me->boost,10,shade(255,180,30,1));
}

static void save(void){ FILE *f=fopen(CFG,"wb"); if(f){ fwrite(bind,sizeof bind,1,f); fclose(f); } }
static void load(void){ u32 t[NACT]; FILE *f=fopen(CFG,"rb"); if(f){ if(fread(t,sizeof t,1,f)==1) memcpy(bind,t,sizeof t); fclose(f); } }
static const char *nameOf(u32 k){ for(int i=0;i<NBTN;i++) if(btn[i]==k) return btnName[i]; return "?"; }

int main(void){
    gfxInitDefault(); C3D_Init(C3D_DEFAULT_CMDBUF_SIZE); C2D_Init(C2D_DEFAULT_MAX_OBJECTS); C2D_Prepare();
    consoleInit(GFX_BOTTOM,NULL);
    C3D_RenderTarget *top=C2D_CreateScreenTarget(GFX_TOP,GFX_LEFT);
    load(); start();
    int menu=1, sel=0, waiting=-1;
    static const char *lv[3]={"Rookie","Pro","Ace"};
    while(aptMainLoop()){
        hidScanInput(); u32 down=hidKeysDown(), held=hidKeysHeld();
        circlePosition cp; hidCircleRead(&cp);
        if(menu){
            int rows=3+NACT;
            if(waiting>=0){
                for(int i=0;i<NBTN;i++) if(down&btn[i]){
                    for(int a=0;a<NACT;a++) if(bind[a]==btn[i]) bind[a]=bind[waiting];
                    bind[waiting]=btn[i]; waiting=-1; save(); break; }
            } else {
                if(down&KEY_DDOWN) sel=(sel+1)%rows;
                if(down&KEY_DUP) sel=(sel+rows-1)%rows;
                if(down&KEY_A){
                    if(sel==0) size=size%3+1;
                    else if(sel==1) skill=(skill+1)%3;
                    else if(sel==2){ start(); menu=0; }
                    else waiting=sel-3;
                }
            }
        } else {
            if(down&KEY_START) menu=1;
            if(down&bind[CAM]) ballcam=!ballcam;
            In in={0};
            in.steer=clampf(cp.dx/140.f,-1,1); if(fabsf(in.steer)<.12f) in.steer=0;
            in.tilt=clampf(-cp.dy/140.f,-1,1); if(fabsf(in.tilt)<.15f) in.tilt=0;
            in.fwd=!!(held&bind[ACC]); in.back=!!(held&bind[BRK]); in.boost=!!(held&bind[BST]);
            in.drift=!!(held&bind[DRF]); in.jumpd=!!(down&bind[JMP]);
            if(clockT>0 || score[0]==score[1]) step(in);
        }
        printf("\x1b[1;1H\x1b[2J TURBO PITCH\n\n");
        if(menu){
            const char *m=" ";
            printf("%c Teams: %dv%d\n",sel==0?'>':*m,size,size);
            printf("%c Bots: %s\n",sel==1?'>':*m,lv[skill]);
            printf("%c Play match\n\n Controls\n",sel==2?'>':*m);
            for(int a=0;a<NACT;a++) printf("%c %-14s %s\n",sel==3+a?'>':*m,actName[a],waiting==a?"press a button":nameOf(bind[a]));
            printf("\n D-Pad: move   A: choose\n");
        } else {
            int t=clockT>0?(int)ceilf(clockT):0;
            printf(" Blue (you) %d  -  %d Orange\n\n %d:%02d\n",score[0],score[1],t/60,t%60);
            if(t==0) printf("\n %s\n",score[0]==score[1]?"Overtime! Next goal wins":"Full time");
            printf("\n START: menu\n");
        }
        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C2D_TargetClear(top,C2D_Color32(40,30,70,255)); C2D_SceneBegin(top);
        render();
        C3D_FrameEnd(0);
    }
    C2D_Fini(); C3D_Fini(); gfxExit(); return 0;
}
