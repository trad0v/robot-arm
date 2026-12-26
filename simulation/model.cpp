#include <cmath>
#include <cstdio>
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <cstring>
using namespace std;
const float PI=3.14159265f;
struct V{
 float x,y,z;
 V operator+(V b)const{return{x+b.x,y+b.y,z+b.z};}
 V operator-(V b)const{return{x-b.x,y-b.y,z-b.z};}
 V operator-()const{return{-x,-y,-z};}
 V operator*(float s)const{return{x*s,y*s,z*s};}
 float dot(V b)const{return x*b.x+y*b.y+z*b.z;}
 V cross(V b)const{return{y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
 float len()const{return sqrtf(dot(*this));}
 V norm()const{return *this*(1.f/len());}
};
const V X={1,0,0},Y={0,1,0},Z={0,0,1};
struct Tri {V a,b,c,na,nb,nc,col;};
vector<Tri> M;
void quad(V a,V b,V c,V d,V na,V nb,V nc,V nd,V col){
 M.push_back({a,b,c,na,nb,nc,col});M.push_back({a,c,d,na,nc,nd,col});
}
V orange={246,139,36},gold={252,164,51},burnt={181,78,17},shell={60,74,85},graphite={39,50,62},dark={25,33,45},black={15,22,30},steel={146,161,173},alu={204,215,221},chrome={236,241,243},aqua={4,175,148},mint={25,238,183},blue={18,91,149};
void cyl(V a,V b,float r,V co,float bevel=.5,int N=48,float spin=0){
 V dir=(b-a).norm(),e=(fabsf(dir.z)>.999f?X:dir.cross(Z).norm()),f=dir.cross(e);
 float v=min({bevel,r*.35f,(b-a).len()*.46f});
 V nprev={};
 for(int i=0;i<=N;i++){
  float t=2*PI*i/N+spin;V n=e*cosf(t)+f*sinf(t);if(i){
   V p=nprev,q=n;V s=N>=16?p:(p+q).norm(),k=N>=16?q:s;
   V ap=a+p*(r-v),aq=a+q*(r-v),bp=b+p*(r-v),bq=b+q*(r-v);
   V A=a+dir*v+p*r,B=a+dir*v+q*r,C=b-dir*v+q*r,D=b-dir*v+p*r;
   M.push_back({a,ap,aq,-dir,-dir,-dir,co});M.push_back({b,bp,bq,dir,dir,dir,co});
   quad(A,B,C,D,s,k,k,s,co);
   if(v>0){
    quad(ap,aq,B,A,-dir,-dir,k,s,co);quad(bp,bq,C,D,dir,dir,k,s,co);
   }
  }nprev=n;
 }
}
void box(V o,V x,V y,V z,V co,float r=.6){
 V axes[]={x,y,z};
 r=max(.004f,min({r,x.len()*.9f,y.len()*.9f,z.len()*.9f}));
 for(int a=0;a<3;a++){
  V i=axes[(a+1)%3],j=axes[(a+2)%3],k=axes[a],ix=i.norm(),jy=j.norm(),kz=k.norm();
  float p=i.len(),q=j.len(),u[]={-p,-p+r,p-r,p},v[]={-q,-q+r,q-r,q};
  for(float sign:{1.f,-1.f}){
   V A[4][4],N[4][4];for(int m=0;m<4;m++)for(int n=0;n<4;n++){
    float U=clamp(u[m],-p+r,p-r),W=clamp(v[n],-q+r,q-r);
    N[m][n]=(ix*(u[m]-U)+jy*(v[n]-W)+kz*(r*sign)).norm();
    A[m][n]=o+ix*U+jy*W+(k-kz*r)*sign+N[m][n]*r;
   }
   for(int m=0;m<3;m++)for(int n=0;n<3;n++)
     quad(A[m][n],A[m+1][n],A[m+1][n+1],A[m][n+1],N[m][n],N[m+1][n],N[m+1][n+1],N[m][n+1],co);
  }
 }
}
void screw(V top,V d,float r=2.8){
 cyl(top-d*1.f,top,r,steel,.35,18);cyl(top,top+d*.12f,r*.55f,black,0,6);
}
void hinge(V c,V n,float R,float len){
 V e=Z,f=n.cross(e);
 cyl(c-n*len,c+n*len,R,graphite,1.8,56);
 for(float s:{-1.f,1.f}){
  V h=n*s,p=c+h*len;
  cyl(p-h*1,p+h*2,R*.9f,orange,.9);
  cyl(p+h*1.5,p+h*3,R*.76f,dark,1);
  cyl(p+h*3,p+h*4,R*.57f,steel,.5);
  cyl(p+h*4,p+h*5,R*.45f,shell,.5);
  cyl(p+h*5,p+h*6,R*.21f,black,.45,32);
  for(int i=0;i<6;i++){
   float a=i*PI/3.f;
   screw(p+h*3.55f+(e*sinf(a)+f*cosf(a))*(.663f*R),h,R*.071f);
  }
 }
}
void beam(V a,V b,V n,float h,float w){
 V u=(b-a).norm(),k=u.cross(n),c=(a+b)*.5f;float l=(b-a).len()*.5;
 box(c,u*l,n*(w-2),k*(h-2),graphite,3);
 for(float side:{-1.f,1.f}){
  V d=n*side;
  box(c+d*(w-1.5),u*(l-2),d*3.5,k*h,orange,2.1);
  box(c+d*(w+2),u*(l-35),d*.45,k*(h*.53),burnt,.32);
  box(c+d*(w+2.4),u*(l-36),d*.45,k*(h*.46),graphite,.3);
  box(c+d*(w+2.82),u*(l-40),d*.28,k*(h*.31),shell,.25);
  for(float sign:{-1.f,1.f})screw(c+d*(w+3.5)+u*((l-32)*sign),d,1.9);
  for(int i=0;i<4;i++)box(c+d*(w+3.3)+u*(l-46-i*5),u*1.1,d*.25,k*(h*.26),dark,.2);
  box(c+k*((h-2)*side),u*(l-28),n*(w-4),k*2,gold,1.5);
 }
}
struct State{int t,p;float x,y,z,g,f,yaw,b,c,d;int held;};
// Store meshes in the initial world pose. Godot applies rigid transforms relative to it.
// Each block is a triangle count followed by float32 vertices, normals and one RGB triple.
static_assert(sizeof(Tri) == 21*sizeof(float));
void part(){
 unsigned count=M.size();
 fwrite(&count,4,1,stdout);
 fwrite(M.data(),sizeof(Tri),count,stdout);
 M.clear();
}
void model(State s){
 M.clear();V U={cosf(s.yaw),sinf(s.yaw),0},N=Z.cross(U);
 V sh=Z*100,el=sh+(U*cosf(s.b)+Z*sinf(s.b))*200,wr=el+(U*cosf(s.b+s.c)+Z*sinf(s.b+s.c))*180;
 for(float i:{-1.f,1.f})for(float j:{-1.f,1.f}){
  V l={i*50,j*50,0};cyl(l,l+Z*6,11,dark,1.3);screw(l+Z*22,Z,4.3);
 }
 box(Z*11,X*65,Y*65,Z*7,graphite,4.5);
 box(Z*18.5,X*63,Y*63,Z*2.6,orange,1.9);
 cyl(Z*21,Z*28,53,dark,1.5,72);
 cyl(Z*28,Z*43,49,shell,1,72);
 cyl(Z*41,Z*44,49,black,.5,72);
 cyl(Z*43,Z*50,49,orange,1.4,72);
 for(int i=0;i<24;i++){
  V e={cosf(PI*i/12),sinf(PI*i/12),0};box(e*49+Z*35,e*.4,Z*3.8,Z.cross(e)*(i%3?.55:1.3),i%3?steel:alu,.2);
 }
 part(); // fixed base
 cyl(Z*50,Z*53,43,graphite,1,72);
 box(Z*64,U*31,N*29,Z*12,graphite,4);
 for(float i:{-1.f,1.f}){
  box(Z*77+N*(i*26),U*25,N*6,Z*24,orange,3);
  box(Z*66+N*(i*32),U*16,N*.6,Z*3,dark,.6);
  box(Z*66+N*(i*32.8f),U*9,N*.3,Z*1.15,mint,.3);
 }
 hinge(sh,N,28,33);part(); // rotating base
 beam(sh,el,N,19,19);hinge(el,N,25,25);part();
 beam(el,wr,N,16,16);hinge(wr,N,17,20);part();
 // The controller models an 80 mm vertical tool offset.
 V tip={s.x,s.y,s.z};
 box(tip+Z*60,U*14,N*16,Z*11,shell,2.6);
 box(tip+Z*50,U*12,N*34,Z*6.4,orange,2.2);
 box(tip+Z*43,U*11,N*32,Z*2,graphite,1);
 box(tip+Z*50+U*12,N*29,U*.7,Z*3.5,dark,.6);
 box(tip+Z*50+U*12.72,N*27,U*.2,Z*.8,steel,.2);
 for(float i:{-1.f,1.f}){
  part(); // hand, then negative jaw
  V f=N*i,base=tip+f*(.5*s.g);
  box(base+f*5.5+Z*40,U*9,N*6,Z*4,steel,1);
  box(base+f*6+Z*23,U*8,N*3.5,Z*16.8,orange,1.5);
  box(base+f*6+Z*7,U*8,N*3.5,Z*10,orange,1.5);
  box(base+f*1.45+Z*7,U*9,N*1.45,Z*11,dark,1);
  screw(base+f*6.2+Z*32+U*8.6,U,2);
  screw(base+f*6.2+Z*8+U*8.6,U,2);
 }
 part(); // positive jaw
 // Teal test piece with a socket and two machined bands.
 V o=s.held?tip-Z*20:V{250,50,0};
 cyl(o,o+Z*35,15,aqua,1.8,72);
 cyl(o+Z*3,o+Z*5,15.08,{5,111,108},.3,72);
 cyl(o+Z*30,o+Z*32,15.08,{5,116,107},.3,72);
 cyl(o+Z*35,o+Z*35.3,9,{3,112,107},.15,6);cyl(o+Z*35.3,o+Z*35.5,7.4,dark,.05,6);

 part(); // workpiece
 // Sensor carrier and optical windows. Nominal front faces have a 10 mm lateral offset.
 V D=-U*sinf(24*PI/180)-Z*cosf(24*PI/180),L=N.cross(-D);
 box(tip+U*18+Z*54,U*7,N*14,Z*3,graphite,1);
 box(tip+U*25+Z*52,U*2,N*15,Z*8,{15,108,87},.65);
 V cam=tip+U*23-N*5+Z*41,tof=tip+U*23+N*5+Z*48;
 cyl(cam-D*11,cam-D*.1,4,dark,.45);
 cyl(cam-D*.1,cam,3,blue,.03);
 box(tof-D*2,N*4,L*3,D*2,dark,.2);
 box(tof-D*.09,N*3,L*2,D*.09,aqua,.04);
 part();
}
int main(){
 State s;
 if(scanf("%d%d%f%f%f%f%f%f%f%f%f%d",&s.t,&s.p,&s.x,&s.y,&s.z,&s.g,&s.f,&s.yaw,&s.b,&s.c,&s.d,&s.held)!=12)return 1;
 model(s);
 return ferror(stdout);
}
