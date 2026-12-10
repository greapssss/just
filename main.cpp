#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <windowsx.h>
#include <GL/gl.h>
#include <mmsystem.h>
#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>
#include <random>

#pragma comment(lib,"opengl32.lib")
#pragma comment(lib,"winmm.lib")

static constexpr float PI=3.14159265358979323846f;
struct V3 { float x,y,z; };
static V3 operator+(V3 a,V3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
static V3 operator-(V3 a,V3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
static V3 operator*(V3 a,float s){return {a.x*s,a.y*s,a.z*s};}
static V3 operator/(V3 a,float s){return a*(1.0f/s);}
static float dot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static V3 cross(V3 a,V3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
static float len(V3 a){return std::sqrt(dot(a,a));}
static V3 norm(V3 a){float l=len(a);return l>1e-6f?a/l:V3{0,1,0};}
static float clampf(float x,float a,float b){return std::max(a,std::min(b,x));}
static float rnd(){static std::mt19937 g(0x4a555354);static std::uniform_real_distribution<float>d(0,1);return d(g);}
static float rangef(float a,float b){return a+(b-a)*rnd();}

struct Vertex { V3 p,n; float u,v; };
struct Face { std::vector<V3> p; };
struct Shard {
    std::vector<Vertex> mesh;
    V3 pos{},vel{},rot{},spin{};
    float life=0;
};
struct Particle { V3 p,v; float age,life,size; int type; };
static std::vector<Shard> shards;
static std::vector<Particle> particles;
static bool exploded=false, dragging=false;
static int downX=0,downY=0,lastX=0,lastY=0;
static bool moved=false;
static float yaw=0.72f,pitch=0.32f,camDist=6.2f;
static int winW=1280,winH=800;
static HDC dc=nullptr; static HGLRC rc=nullptr; static HWND wnd=nullptr;
static GLuint stoneTex=0,smokeTex=0;
static std::vector<unsigned char> soundData;
static bool soundReady=false;
static float elapsed=0;

static V3 rotateEuler(V3 p,V3 r){
    float cx=cosf(r.x),sx=sinf(r.x),cy=cosf(r.y),sy=sinf(r.y),cz=cosf(r.z),sz=sinf(r.z);
    V3 a={p.x,p.y*cx-p.z*sx,p.y*sx+p.z*cx};
    V3 b={a.x*cy+a.z*sy,a.y,-a.x*sy+a.z*cy};
    return {b.x*cz-b.y*sz,b.x*sz+b.y*cz,b.z};
}
static void addTri(std::vector<Vertex>& out,V3 a,V3 b,V3 c){
    V3 n=norm(cross(b-a,c-a));
    auto put=[&](V3 p){out.push_back({p,n,p.x*0.72f+0.5f,p.z*0.72f+0.5f});};
    put(a);put(b);put(c);
}
static void triangulateFaces(const std::vector<Face>& faces,std::vector<Vertex>& out){
    for(const Face& f:faces) if(f.p.size()>=3)
        for(size_t k=1;k+1<f.p.size();++k) addTri(out,f.p[0],f.p[k],f.p[k+1]);
}
static std::vector<Face> cubePoly(float h){
    std::vector<Face> f(6);
    f[0].p={{-h,-h,-h},{-h,-h,h},{-h,h,h},{-h,h,-h}};
    f[1].p={{h,-h,h},{h,-h,-h},{h,h,-h},{h,h,h}};
    f[2].p={{-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h}};
    f[3].p={{h,-h,-h},{-h,-h,-h},{-h,h,-h},{h,h,-h}};
    f[4].p={{-h,h,h},{h,h,h},{h,h,-h},{-h,h,-h}};
    f[5].p={{-h,-h,-h},{h,-h,-h},{h,-h,h},{-h,-h,h}};
    return f;
}
// Clips a convex polyhedron against dot(x,n) <= d and creates its cut face.
static std::vector<Face> clipPoly(const std::vector<Face>& in,V3 n,float d){
    std::vector<Face> out; std::vector<V3> cap;
    for(const Face& face:in){
        Face nf;
        for(size_t i=0;i<face.p.size();++i){
            V3 a=face.p[i],b=face.p[(i+1)%face.p.size()];
            float da=dot(a,n)-d, db=dot(b,n)-d;
            bool ia=da<=1e-5f, ib=db<=1e-5f;
            if(ia) nf.p.push_back(a);
            if(ia!=ib){
                float t=da/(da-db); V3 q=a+(b-a)*t;
                nf.p.push_back(q); cap.push_back(q);
            }
        }
        if(nf.p.size()>=3) out.push_back(std::move(nf));
    }
    std::vector<V3> unique;
    for(V3 p:cap){bool found=false;for(V3 q:unique)if(len(p-q)<1e-4f){found=true;break;}if(!found)unique.push_back(p);}
    if(unique.size()>=3){
        V3 c{};for(V3 p:unique)c=c+p;c=c/(float)unique.size();
        V3 u=norm(cross(n,{0,1,0}));if(len(u)<0.1f)u=norm(cross(n,{1,0,0}));
        V3 v=cross(n,u);
        std::sort(unique.begin(),unique.end(),[&](V3 a,V3 b){
            V3 da=a-c,db=b-c;
            return atan2f(dot(da,v),dot(da,u))<atan2f(dot(db,v),dot(db,u));
        });
        // The clipping plane's outward normal points toward +n.
        Face cf;cf.p=unique;
        if(dot(cross(cf.p[1]-cf.p[0],cf.p[2]-cf.p[0]),n)<0)std::reverse(cf.p.begin(),cf.p.end());
        out.push_back(std::move(cf));
    }
    return out;
}
static void buildFracture(){
    shards.clear();
    constexpr float h=0.92f;
    std::vector<V3> seeds; seeds.reserve(34);
    for(int i=0;i<34;i++) seeds.push_back({rangef(-h*.91f,h*.91f),rangef(-h*.91f,h*.91f),rangef(-h*.91f,h*.91f)});
    for(size_t i=0;i<seeds.size();i++){
        std::vector<Face> poly=cubePoly(h);
        for(size_t j=0;j<seeds.size()&&!poly.empty();j++)if(i!=j){
            V3 n=seeds[j]-seeds[i];
            float d=(dot(seeds[j],seeds[j])-dot(seeds[i],seeds[i]))*0.5f;
            poly=clipPoly(poly,n,d);
        }
        if(poly.empty())continue;
        V3 center{};int count=0;
        for(const Face& f:poly)for(V3 p:f.p){center=center+p;count++;}
        if(!count)continue;center=center/(float)count;
        Shard s;triangulateFaces(poly,s.mesh);
        if(s.mesh.size()<3)continue;
        for(Vertex& v:s.mesh)v.p=v.p-center;
        s.pos=center;
        V3 dir=norm(center+V3{rangef(-.18f,.18f),rangef(.05f,.35f),rangef(-.18f,.18f)});
        s.vel=dir*rangef(2.2f,5.8f)+V3{rangef(-1,1),rangef(1.0f,4.0f),rangef(-1,1)};
        s.spin={rangef(-5,5),rangef(-5,5),rangef(-5,5)};
        shards.push_back(std::move(s));
    }
}
static void addBurst(){
    particles.clear();
    for(int i=0;i<100;i++){
        V3 d=norm({rangef(-1,1),rangef(-.3f,1),rangef(-1,1)});
        particles.push_back({d*.25f,d*rangef(1.0f,5.5f)+V3{0,rangef(.5f,3.0f),0},0,rangef(.35f,1.0f),rangef(.025f,.09f),0});
    }
    for(int i=0;i<46;i++){
        V3 d=norm({rangef(-1,1),rangef(-.15f,1),rangef(-1,1)});
        particles.push_back({d*.2f,d*rangef(.35f,1.35f)+V3{0,rangef(.5f,1.8f),0},0,rangef(1.1f,2.4f),rangef(.18f,.48f),1});
    }
}
static void makeSound(){
    const int rate=22050, samples=rate*2;
    soundData.resize(44+samples*2);
    auto w16=[&](int p,uint16_t v){soundData[p]=(unsigned char)v;soundData[p+1]=(unsigned char)(v>>8);};
    auto w32=[&](int p,uint32_t v){for(int i=0;i<4;i++)soundData[p+i]=(unsigned char)(v>>(i*8));};
    soundData[0]='R';soundData[1]='I';soundData[2]='F';soundData[3]='F';w32(4,36+samples*2);
    soundData[8]='W';soundData[9]='A';soundData[10]='V';soundData[11]='E';
    soundData[12]='f';soundData[13]='m';soundData[14]='t';soundData[15]=' ';
    w32(16,16);w16(20,1);w16(22,1);w32(24,rate);w32(28,rate*2);w16(32,2);w16(34,16);
    soundData[36]='d';soundData[37]='a';soundData[38]='t';soundData[39]='a';w32(40,samples*2);
    for(int i=0;i<samples;i++){
        float t=(float)i/rate;
        float env=expf(-t*3.8f);
        float low=sinf(2*PI*(48+20*expf(-t*8))*t)*.62f;
        float noise=rangef(-1,1)*expf(-t*11)*.48f;
        float crack=(sinf(2*PI*145*t)+sinf(2*PI*231*t))*.10f*expf(-t*8);
        float x=clampf((low+noise+crack)*env,-1,1);
        int16_t v=(int16_t)(x*26000);
        w16(44+i*2,(uint16_t)v);
    }
    soundReady=true;
}
static void playBoom(){if(soundReady)PlaySoundA((LPCSTR)soundData.data(),nullptr,SND_MEMORY|SND_ASYNC|SND_NODEFAULT);}
static void resetCube(){exploded=false;shards.clear();particles.clear();}
static void explodeCube(){if(exploded)return;exploded=true;buildFracture();addBurst();playBoom();}

static void makeTextures(){
    const int n=128;std::vector<unsigned char> pix(n*n*3);
    for(int y=0;y<n;y++)for(int x=0;x<n;x++){
        float broad=sinf(x*.17f+y*.09f)*.5f+sinf(y*.31f-x*.07f)*.25f;
        float fine=rangef(-1,1)*.08f;
        float v=clampf(.62f+broad*.12f+fine,.25f,.9f);
        int k=(y*n+x)*3;
        pix[k]=(unsigned char)(v*185);pix[k+1]=(unsigned char)(v*190);pix[k+2]=(unsigned char)(v*198);
    }
    glGenTextures(1,&stoneTex);glBindTexture(GL_TEXTURE_2D,stoneTex);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGB,n,n,0,GL_RGB,GL_UNSIGNED_BYTE,pix.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    const int m=64;std::vector<unsigned char> smoke(m*m*4);
    for(int y=0;y<m;y++)for(int x=0;x<m;x++){
        float dx=(x+0.5f)/m*2-1,dy=(y+0.5f)/m*2-1;
        float r=sqrtf(dx*dx+dy*dy);
        float a=powf(clampf(1-r,0,1),1.7f)*.65f;
        int k=(y*m+x)*4;smoke[k]=smoke[k+1]=smoke[k+2]=255;smoke[k+3]=(unsigned char)(a*255);
    }
    glGenTextures(1,&smokeTex);glBindTexture(GL_TEXTURE_2D,smokeTex);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,m,m,0,GL_RGBA,GL_UNSIGNED_BYTE,smoke.data());
}
static void perspective(float fov,float aspect,float znear,float zfar){
    float top=znear*tanf(fov*PI/360.0f);
    glFrustum(-top*aspect,top*aspect,-top,top,znear,zfar);
}
static V3 cameraPos(){
    return {camDist*cosf(pitch)*sinf(yaw),camDist*sinf(pitch),camDist*cosf(pitch)*cosf(yaw)};
}
static void setCamera(){
    V3 eye=cameraPos();V3 f=norm(V3{0,0,0}-eye),right=norm(cross(f,{0,1,0})),up=cross(right,f);
    glMatrixMode(GL_MODELVIEW);glLoadIdentity();
    // Equivalent to a compact look-at transform.
    float m[16]={right.x,up.x,-f.x,0,right.y,up.y,-f.y,0,right.z,up.z,-f.z,0,0,0,0,1};
    glMultMatrixf(m);glTranslatef(-eye.x,-eye.y,-eye.z);
}
static void material(float r,float g,float b,float shine){
    GLfloat d[]={r,g,b,1},s[]={shine,shine,shine,1};
    glMaterialfv(GL_FRONT_AND_BACK,GL_AMBIENT_AND_DIFFUSE,d);
    glMaterialfv(GL_FRONT_AND_BACK,GL_SPECULAR,s);glMaterialf(GL_FRONT_AND_BACK,GL_SHININESS,42);
}
static void drawCube(){
    glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,stoneTex);
    material(.88f,.9f,.94f,.28f);
    glBegin(GL_QUADS);
    const float h=.92f;
    auto face=[](V3 n,V3 a,V3 b,V3 c,V3 d){
        glNormal3f(n.x,n.y,n.z);
        glTexCoord2f(0,0);glVertex3f(a.x,a.y,a.z);
        glTexCoord2f(1,0);glVertex3f(b.x,b.y,b.z);
        glTexCoord2f(1,1);glVertex3f(c.x,c.y,c.z);
        glTexCoord2f(0,1);glVertex3f(d.x,d.y,d.z);
    };
    face({0,0,1},{-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h});
    face({0,0,-1},{h,-h,-h},{-h,-h,-h},{-h,h,-h},{h,h,-h});
    face({1,0,0},{h,-h,h},{h,-h,-h},{h,h,-h},{h,h,h});
    face({-1,0,0},{-h,-h,-h},{-h,-h,h},{-h,h,h},{-h,h,-h});
    face({0,1,0},{-h,h,h},{h,h,h},{h,h,-h},{-h,h,-h});
    face({0,-1,0},{-h,-h,-h},{h,-h,-h},{h,-h,h},{-h,-h,h});
    glEnd();glDisable(GL_TEXTURE_2D);
}
static void drawGround(){
    glDisable(GL_TEXTURE_2D);material(.105f,.12f,.15f,.05f);
    glBegin(GL_QUADS);glNormal3f(0,1,0);
    glVertex3f(-100,-.94f,-100);glVertex3f(-100,-.94f,100);glVertex3f(100,-.94f,100);glVertex3f(100,-.94f,-100);
    glEnd();
    // Subtle circular presentation plinth.
    material(.19f,.22f,.27f,.18f);
    glPushMatrix();glTranslatef(0,-.89f,0);glScalef(1.65f,.06f,1.65f);
    GLUquadric* q=nullptr;
    // Avoid GLU dependency: low-poly cylinder.
    glBegin(GL_TRIANGLE_FAN);glNormal3f(0,1,0);glVertex3f(0,0,0);
    for(int i=0;i<=64;i++){float a=i*2*PI/64;glVertex3f(cosf(a),0,sinf(a));}glEnd();
    glBegin(GL_QUAD_STRIP);
    for(int i=0;i<=64;i++){float a=i*2*PI/64;glNormal3f(cosf(a),0,sinf(a));glVertex3f(cosf(a),0,sinf(a));glVertex3f(cosf(a),-.8f,sinf(a));}
    glEnd();glPopMatrix();
}
static void drawShards(){
    glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,stoneTex);
    material(.92f,.94f,.98f,.3f);
    for(const Shard& s:shards){
        glPushMatrix();glTranslatef(s.pos.x,s.pos.y,s.pos.z);
        glRotatef(s.rot.y*57.2958f,0,1,0);glRotatef(s.rot.x*57.2958f,1,0,0);glRotatef(s.rot.z*57.2958f,0,0,1);
        glBegin(GL_TRIANGLES);
        for(const Vertex& v:s.mesh){glNormal3f(v.n.x,v.n.y,v.n.z);glTexCoord2f(v.u,v.v);glVertex3f(v.p.x,v.p.y,v.p.z);}
        glEnd();glPopMatrix();
    }
    glDisable(GL_TEXTURE_2D);
}
static void drawParticles(){
    V3 eye=cameraPos();V3 forward=norm(V3{0,0,0}-eye);
    V3 right=norm(cross(forward,{0,1,0})),up=norm(cross(right,forward));
    glDepthMask(GL_FALSE);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_TEXTURE_2D);glBindTexture(GL_TEXTURE_2D,smokeTex);glDisable(GL_LIGHTING);
    for(const Particle& p:particles){
        float t=p.age/p.life;float size=p.size*(p.type==1?1.0f+t*2.7f:1.0f);
        float alpha=(1-t)*(p.type==1?.34f:.8f);
        if(p.type==1)glColor4f(.48f,.52f,.58f,alpha);else glColor4f(1.0f,.68f,.32f,alpha);
        V3 a=p.p-right*size-up*size,b=p.p+right*size-up*size,c=p.p+right*size+up*size,d=p.p-right*size+up*size;
        glBegin(GL_QUADS);
        glTexCoord2f(0,0);glVertex3f(a.x,a.y,a.z);glTexCoord2f(1,0);glVertex3f(b.x,b.y,b.z);
        glTexCoord2f(1,1);glVertex3f(c.x,c.y,c.z);glTexCoord2f(0,1);glVertex3f(d.x,d.y,d.z);
        glEnd();
    }
    glColor4f(1,1,1,1);glEnable(GL_LIGHTING);glDisable(GL_TEXTURE_2D);glDisable(GL_BLEND);glDepthMask(GL_TRUE);
}
static void update(float dt){
    elapsed+=dt;
    for(Shard& s:shards){
        s.vel.y-=9.8f*dt;s.pos=s.pos+s.vel*dt;s.rot=s.rot+s.spin*dt;
        if(s.pos.y<-.90f){s.pos.y=-.90f;if(s.vel.y<0)s.vel.y*=-.28f;s.vel.x*=.78f;s.vel.z*=.78f;s.spin=s.spin*.88f;}
    }
    for(Particle& p:particles){p.age+=dt;p.p=p.p+p.v*dt;if(p.type==1){p.v=p.v*.985f+V3{0,.34f,0}*dt;}else{p.v=p.v*.96f+V3{0,-1.7f,0}*dt;}}
    particles.erase(std::remove_if(particles.begin(),particles.end(),[](const Particle&p){return p.age>=p.life;}),particles.end());
}
static void render(){
    glViewport(0,0,winW,winH);glClearColor(.035f,.047f,.067f,1);glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);glLoadIdentity();perspective(48.0f,(float)winW/(float)std::max(1,winH),.08f,120.0f);
    setCamera();
    GLfloat amb[]={.28f,.3f,.36f,1};glLightModelfv(GL_LIGHT_MODEL_AMBIENT,amb);
    GLfloat pos[]={-3.5f,7.0f,4.0f,0};GLfloat diff[]={1.0f,.91f,.78f,1};GLfloat spec[]={1,1,1,1};
    glLightfv(GL_LIGHT0,GL_POSITION,pos);glLightfv(GL_LIGHT0,GL_DIFFUSE,diff);glLightfv(GL_LIGHT0,GL_SPECULAR,spec);
    drawGround();
    if(!exploded)drawCube();else drawShards();
    drawParticles();
    SwapBuffers(dc);
}
static LRESULT CALLBACK WndProc(HWND h,UINT m,WPARAM w,LPARAM l){
    switch(m){
    case WM_SIZE:winW=LOWORD(l);winH=HIWORD(l);return 0;
    case WM_LBUTTONDOWN:
        dragging=true;moved=false;downX=lastX=GET_X_LPARAM(l);downY=lastY=GET_Y_LPARAM(l);SetCapture(h);return 0;
    case WM_MOUSEMOVE:
        if(dragging&&(w&MK_LBUTTON)){
            int x=GET_X_LPARAM(l),y=GET_Y_LPARAM(l);
            if(abs(x-downX)+abs(y-downY)>4)moved=true;
            if(moved){yaw+=(x-lastX)*.008f;pitch=clampf(pitch-(y-lastY)*.008f,-.15f,1.35f);}
            lastX=x;lastY=y;
        }return 0;
    case WM_LBUTTONUP:
        if(dragging){dragging=false;ReleaseCapture();if(!moved)explodeCube();}return 0;
    case WM_MOUSEWHEEL:camDist=clampf(camDist-(GET_WHEEL_DELTA_WPARAM(w)/120.0f)*.45f,2.7f,12.0f);return 0;
    case WM_KEYDOWN:if(w=='R')resetCube();if(w==VK_ESCAPE)PostQuitMessage(0);return 0;
    case WM_DESTROY:PostQuitMessage(0);return 0;
    }
    return DefWindowProc(h,m,w,l);
}
int WINAPI WinMain(HINSTANCE inst,HINSTANCE,LPSTR,int){
    WNDCLASSA wc{};wc.style=CS_OWNDC;wc.lpfnWndProc=WndProc;wc.hInstance=inst;wc.hCursor=LoadCursor(nullptr,IDC_ARROW);wc.lpszClassName="JUST_WINDOW";
    RegisterClassA(&wc);
    RECT r{0,0,1280,800};AdjustWindowRect(&r,WS_OVERLAPPEDWINDOW,FALSE);
    wnd=CreateWindowA("JUST_WINDOW","JUST - Procedural Destruction",WS_OVERLAPPEDWINDOW|WS_VISIBLE,CW_USEDEFAULT,CW_USEDEFAULT,r.right-r.left,r.bottom-r.top,nullptr,nullptr,inst,nullptr);
    dc=GetDC(wnd);PIXELFORMATDESCRIPTOR pfd{};pfd.nSize=sizeof(pfd);pfd.nVersion=1;pfd.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL|PFD_DOUBLEBUFFER;pfd.iPixelType=PFD_TYPE_RGBA;pfd.cColorBits=32;pfd.cDepthBits=24;pfd.iLayerType=PFD_MAIN_PLANE;
    int pf=ChoosePixelFormat(dc,&pfd);SetPixelFormat(dc,pf,&pfd);rc=wglCreateContext(dc);wglMakeCurrent(dc,rc);
    glEnable(GL_DEPTH_TEST);glEnable(GL_NORMALIZE);glEnable(GL_LIGHTING);glEnable(GL_LIGHT0);glShadeModel(GL_SMOOTH);
    glEnable(GL_CULL_FACE);glCullFace(GL_BACK);glHint(GL_PERSPECTIVE_CORRECTION_HINT,GL_NICEST);
    makeTextures();makeSound();
    MSG msg{};LARGE_INTEGER freq{},last{};QueryPerformanceFrequency(&freq);QueryPerformanceCounter(&last);
    bool running=true;
    while(running){
        while(PeekMessage(&msg,nullptr,0,0,PM_REMOVE)){if(msg.message==WM_QUIT){running=false;break;}TranslateMessage(&msg);DispatchMessage(&msg);}
        if(!running)break;
        LARGE_INTEGER now{};QueryPerformanceCounter(&now);float dt=clampf((float)(now.QuadPart-last.QuadPart)/freq.QuadPart,0,.04f);last=now;
        update(dt);render();
    }
    PlaySoundA(nullptr,nullptr,0);
    wglMakeCurrent(nullptr,nullptr);wglDeleteContext(rc);ReleaseDC(wnd,dc);return 0;
}
