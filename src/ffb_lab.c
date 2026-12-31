/* Wheel Test 18. Standalone bench for one verified X actuator.
   No game data, no settings file, no automatic motor tests. */
#define COBJMACROS
#define SDL_MAIN_HANDLED
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdio.h>
#include <math.h>
#include <stdarg.h>
#include <assert.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_syswm.h>
#include "wheel_input.h"
static void record(const char *fmt,...);
#define WT_DI_TRACE(...) record(__VA_ARGS__)
#include "lindberghrecomp/src/runtime/or2_direct.h"

enum { STEER, X_AXIS, NATIVE };
static const char *methods[]={"SDL steering","SDL Cartesian X","DirectInput X"};
static SDL_Window *window;
static HWND hwnd;
static SDL_Joystick *js;
static SDL_Haptic *haptic;
static SDL_HapticEffect effect;
static WTNative native;
static int effectId=-1,method=X_AXIS,limit=2,kind,stage,active,cut,device=-1,driver=-1;
static int model,vid,pid,peak,checked,played,held,observed=-1,priorTest;
static Uint32 start,last,stopAt,warningAt;
static int proposed,quickRequest,pulseOnce,testLimit,lowPulseOK;
static int pulseCap(void){return pulseOnce&&!kind?20:limit;}
static int validLabLimit(int cap){return cap==2||(cap>=5&&cap<=30&&cap%5==0);}
static void clearPulse(void){quickRequest=pulseOnce=lowPulseOK=0;}
static void resetLimit(void){limit=2;proposed=0;clearPulse();}
static char history[16384],message[160],saved[128];
static size_t used;
static int scanOnly,axisSeen,axisLo[16],axisHi[16],lastButton;
static void sampleInputs(void){
 if(!scanOnly||!js||!SDL_JoystickGetAttached(js))return;
 for(int i=0;i<SDL_JoystickNumAxes(js)&&i<16;i++){
   int v=SDL_JoystickGetAxis(js,i);
   if(!(axisSeen&(1<<i))||v<axisLo[i])axisLo[i]=v;
   if(!(axisSeen&(1<<i))||v>axisHi[i])axisHi[i]=v;
   axisSeen|=1<<i;
 }
}

static void record(const char *fmt,...){
 char s[400];va_list a;va_start(a,fmt);vsnprintf(s,sizeof s,fmt,a);va_end(a);
 size_t n=strlen(s);if(used+n+2>=sizeof history){
  char *skip=strchr(history+1024,'\n');if(!skip)return;
  used-=skip+1-history;memmove(history,skip+1,used);
 }
 memcpy(history+used,s,n);used+=n;history[used++]='\r';history[used++]='\n';history[used]=0;
}
static void note(const char *s){snprintf(message,sizeof message,"%s",s);}
static void saveReport(void){
 if(scanOnly){
  sampleInputs();
  record("Input scan only / no force tests / last button %d",lastButton);
  for(int i=0;i<16;i++)if(axisSeen&(1<<i))record("axis %d min %d max %d",i,axisLo[i],axisHi[i]);
 }
 wchar_t path[32768];DWORD n=GetModuleFileNameW(NULL,path,32768);
 strcpy(saved,"Could not save. Extract to a writable folder.");
 if(!n||n>32600||!wcsrchr(path,L'\\'))return;
 wchar_t *base=wcsrchr(path,L'\\')+1;
 for(int i=1;i<=999;i++){
  swprintf(base,80,scanOnly?L"FFB-input-%03d.txt":L"FFB-report-%03d.txt",i);
  HANDLE f=CreateFileW(path,GENERIC_WRITE,0,NULL,CREATE_NEW,FILE_ATTRIBUTE_NORMAL,NULL);
  if(f==INVALID_HANDLE_VALUE){if(GetLastError()==ERROR_FILE_EXISTS)continue;return;}
  const char header[]="SDX Wheel Test 18 / FFB Lab / driver status is not a torque measurement\r\n";
  DWORD w;int ok=WriteFile(f,header,sizeof header-1,&w,NULL)&&w==sizeof header-1&&
     WriteFile(f,history,(DWORD)used,&w,NULL)&&w==used&&FlushFileBuffers(f);
  CloseHandle(f);
  if(ok)snprintf(saved,sizeof saved,"Saved FFB-%s-%03d.txt next to FFB-Lab.exe",scanOnly?"input":"report",i);
  return;
 }
}
static int safeId(int v,int p,const char *name){
 int m=wtOutputModel(v,p,name);
 if(!m||m==WT_GENERIC||!v||!p)return 0;
 return wtIdentify(v,p,NULL)==m||(v==0x046d&&p==0xc272&&m==WT_RS50)?m:0;
}
static int entries; /* controller entries belonging to the selected wheel */
static int uniqueWheel(void){
 if(!js||!SDL_JoystickGetAttached(js))return 0;
 int ix=-1;
 for(int j=0;j<SDL_NumJoysticks();j++)
  if(SDL_JoystickGetDeviceInstanceID(j)==SDL_JoystickInstanceID(js))ix=j;
 if(ix<0)return 0;
 entries=1;
 for(int j=0;j<SDL_NumJoysticks();j++)if(j!=ix&&
    SDL_JoystickGetDeviceVendor(j)==vid&&SDL_JoystickGetDeviceProduct(j)==pid){
  if(!wtSibling(ix,j))return 0;
  entries++;
 }
 return wtCanForce(ix)&&SDL_JoystickNumAxes(js)>0;
}
static int focused(void){
 return hwnd&&GetForegroundWindow()==hwnd&&!IsIconic(hwnd)&&!cut&&!(GetAsyncKeyState(VK_F8)&0x8000);
}
static float position(void){return js?SDL_JoystickGetAxis(js,0)/32768.f:0;}
static int confirm(int step,float x){
 if(!isfinite(x)||fabsf(x)>1)return 0;
 if(step==0||step==3)return fabsf(x)<.04f;
 return step==1?x<-.10f:step==2&&x>.10f;
}
static int pose(int spring,float x){
 return isfinite(x)&&(spring?(fabsf(x)>=.045f&&fabsf(x)<=.28f):fabsf(x)<.04f);
}
static int allowed(int calibrated,int ready,int focus,int key,int tripped,Uint32 age,int spring){
 return calibrated==4&&ready&&focus&&key&&!tripped&&age<(spring?550u:160u);
}
static float demand(int spring,Uint32 age,float x,int cap){
 if(!validLabLimit(cap)||!isfinite(x)||fabsf(x)>1||age>=(spring?550u:160u))return 0;
 float strength=cap*.01f;
 if(!spring)return strength*sinf(age*.15707963f);
 float ramp=fminf(1.f,fminf(age/80.f,(550.f-age)/80.f));
 return -strength*ramp*fmaxf(-1.f,fminf(1.f,x*7.f));
}
static int canQuickPulse(void){
 return !scanOnly&&model>WT_GENERIC&&stage==4&&!kind&&limit<=5&&lowPulseOK&&
        (model!=WT_LINK||(method==NATIVE&&limit==2&&observed==1));
}
static void finish(const char *why){
 int ok=1;
 if(native.effect)ok=wtDIStop(&native);
 if(haptic){
  if(effectId>=0){
   if(SDL_HapticStopEffect(haptic,effectId)<0&&SDL_HapticStopAll(haptic)<0)ok=0;
   SDL_HapticDestroyEffect(haptic,effectId);
  }
  SDL_HapticClose(haptic);haptic=NULL;effectId=-1;
 }
 wtDIRelease(&native);
 if(active){
  record("end %s / elapsed %u ms / peak command %.2f%% / status samples %d, playing %d / stop %s",
    why,SDL_GetTicks()-start,peak*.01,checked,played,ok?"ok":"failed");
  lowPulseOK=ok&&!kind&&testLimit<=5&&peak>0&&played>0&&!strncmp(why,"Complete.",9);
  stopAt=SDL_GetTicks();priorTest=peak>0;active=0;
 }
 pulseOnce=0;
 if(!ok){cut=1;record("stop failed / disabled");}
 note(cut?"Output disabled. Close and reopen the lab.":why);
}
static void choose(int next){
 resetLimit();
 finish("No supported wheel. Connect in PC mode and press R.");
 if(js)SDL_JoystickClose(js);
 js=NULL;stage=model=vid=pid=priorTest=0;observed=driver=-1;peak=0;
 int count=SDL_NumJoysticks();
 axisSeen=lastButton=0;
 if(scanOnly)for(int i=0;i<count;i++){
   int v=SDL_JoystickGetDeviceVendor(i),p=SDL_JoystickGetDeviceProduct(i);
   record("input %d USB %04x:%04x / model %d",i,v,p,wtModel(i));
 }
 for(int k=0;k<count;k++){
  int i=(next+k)%count;
  int v=SDL_JoystickGetDeviceVendor(i),p=SDL_JoystickGetDeviceProduct(i);
  int id=safeId(v,p,SDL_JoystickNameForIndex(i));
  if(!id&&v==0x346e&&p==5&&wtDeviceModel(i,1)==WT_R3)id=WT_R3;
  if(!scanOnly&&v==0x16d0&&p==0x0d66){
   id=wtDeviceModel(i,1);
   if(!id){record("Link 16d0:0d66 / no verified haptic steering interface");continue;}
  }
  if(scanOnly)id=wtModel(i)?wtModel(i):WT_GENERIC;
  if(!id)continue;
  if(!(js=SDL_JoystickOpen(i)))continue;
  device=i;vid=v;pid=p;model=id;
  if(!scanOnly&&(!model||!uniqueWheel())){
   record("blocked %04x:%04x / duplicate or invalid input",v,p);
   SDL_JoystickClose(js);js=NULL;model=0;note("Ambiguous wheel. Disconnect duplicate devices and press R.");continue;
  }
  record("selected %04x:%04x %s / %d axes / %d buttons",v,p,wtPreset(model)->name,SDL_JoystickNumAxes(js),SDL_JoystickNumButtons(js));
  if(scanOnly){note("Input only. Turn the wheel and press both pedals, then S.");break;}
  if(id==WT_KD3){method=NATIVE;limit=2;note("KD3: DirectInput only. Check steering X before testing.");}
  else if(id==WT_LINK){method=NATIVE;limit=2;note("Link: verify X. Start with a 2% DirectInput pulse.");}
  else if(entries>1){
   record("entry %d / one USB wheel with %d controller entries",i,entries);
   note("This wheel has several entries. If X does not move, press Tab.");
  }
  else note("Check the axis. No force during calibration.");
  break;
 }
}
static int connectOutput(void){
 if((pulseOnce&&!canQuickPulse())||scanOnly||proposed||!validLabLimit(limit)||(limit>5&&model<=WT_GENERIC))return 0;
 if((model==WT_KD3||(vid==0x10f5&&pid==0x7130))&&method!=NATIVE)return 0;
 if(model==WT_LINK&&(method!=NATIVE||limit!=2))return 0;
 if(method==NATIVE){
  if(!wtDIOpen(&native,hwnd,vid,pid,SDL_JoystickPath(js)))return 0;
  record("DirectInput dynamic %d / renewal %lu ms",native.continuous,native.renewMs);
  return 1;
 }
 if(SDL_JoystickIsHaptic(js)!=1||!(haptic=SDL_HapticOpenFromJoystick(js)))return 0;
 unsigned caps=SDL_HapticQuery(haptic);int axes=SDL_HapticNumAxes(haptic);
 record("SDL %04x / force axes %d / status available %d",caps,axes,!!(caps&SDL_HAPTIC_STATUS));
 if(axes!=1){record("Blocked: expected one force axis, found %d",axes);return 0;}
 if(!(caps&SDL_HAPTIC_CONSTANT))return 0;
 SDL_zero(effect);effect.type=SDL_HAPTIC_CONSTANT;
 effect.constant.direction.type=method==X_AXIS?SDL_HAPTIC_CARTESIAN:SDL_HAPTIC_STEERING_AXIS;
 effect.constant.direction.dir[0]=method==X_AXIS;
 effect.constant.length=100;
 effectId=SDL_HapticNewEffect(haptic,&effect);
 if(effectId<0)return 0;
 if(caps&SDL_HAPTIC_AUTOCENTER)record("autocentre off request %d",SDL_HapticSetAutocenter(haptic,0));
 return 1;
}
static void expirePulse(void){
 if(pulseOnce&&SDL_GetTicks()-warningAt>=10000){
  clearPulse();note("Pulse expired. Base limit restored.");
 }
}
static void begin(void){
 if(scanOnly||active||proposed||!focused()||!uniqueWheel()||stage!=4||!held)return;
 if(stopAt&&SDL_GetTicks()-stopAt<750){note("Wait a second before repeating.");return;}
 if(!pose(kind,position())){note(kind?"Hold slightly off centre (5 to 28%).":"Centre the rim before the pulse.");return;}
 if(pulseOnce&&(!canQuickPulse()||SDL_GetTicks()-warningAt>=10000)){clearPulse();return;}
 testLimit=pulseCap();
 record("request %s / %s / cap %d%% / X %.3f",methods[method],kind?"spring":"pulse",testLimit,position());
 if(!connectOutput()){
  record("unavailable / no compatible output opened");
  clearPulse();priorTest=peak=played=checked=0;observed=driver=-1;
  finish("Unavailable. No output. Press S for the force report.");return;
 }
 clearPulse();priorTest=peak=played=checked=0;observed=driver=-1;
 start=SDL_GetTicks();last=start-10;active=1;note("Testing. Release SPACE to stop.");
}
static void step(void){
 if(!active)return;
 Uint32 now=SDL_GetTicks(),age=now-start;
 if(!allowed(stage,js&&SDL_JoystickGetAttached(js),focused(),held&&(GetAsyncKeyState(VK_SPACE)&0x8000),cut,age,kind)){
  finish(age>=(kind?550u:160u)&&focused()&&held&&(GetAsyncKeyState(VK_SPACE)&0x8000)&&js&&SDL_JoystickGetAttached(js)?"Complete. Mark what you felt with Y or N.":"Stopped.");return;
 }
 if(now-last>50){finish("Timing gap. Stopped.");return;}
 if(now-last<10)return;
 float x=position();
 if(fabsf(x)>(kind?.34f:.12f)){finish("Axis left the test range.");return;}
 float v=demand(kind,age,x,testLimit);int ok=0;
 if(method==NATIVE){
  int raw;
  ok=wtDIAxis(&native,&raw)&&fabsf(raw/32768.f-x)<.12f&&wtDIWrite(&native,v,testLimit,now);
  driver=native.running?native.lastStatus:-1;
 }else{
  effect.constant.level=(Sint16)(-32767*v);
  ok=SDL_HapticUpdateEffect(haptic,effectId,&effect)>=0&&SDL_HapticRunEffect(haptic,effectId,1)>=0;
  driver=ok&&(SDL_HapticQuery(haptic)&SDL_HAPTIC_STATUS)?SDL_HapticGetEffectStatus(haptic,effectId):-1;
 }
 if(!ok){record("write failed or X mismatch");finish("Write failed or axis mismatch. Check device.");return;}
 int amp=(int)lroundf(10000*fabsf(v));if(amp>peak)peak=amp;
 if(driver>=0){checked++;if(driver>0)played++;}
 last=now;
}
static void key(SDL_Keycode k){
 if(k==SDLK_F8){resetLimit();cut=1;finish("F8");return;}
 if(k==SDLK_s&&!active){saveReport();return;}
 if(cut||!focused()||active)return;
 if(proposed){
  if(k==SDLK_F10&&SDL_GetTicks()-warningAt>=1000&&!held&&!(GetAsyncKeyState(VK_SPACE)&0x8000)&&
     !scanOnly&&stage==4&&model>WT_GENERIC&&uniqueWheel()&&
     (quickRequest?(proposed==20&&canQuickPulse()):(model!=WT_LINK&&proposed==limit+5&&validLabLimit(proposed)))){
   if(quickRequest){
    quickRequest=proposed=0;pulseOnce=1;warningAt=SDL_GetTicks();
    record("Warning accepted / one 20%% pulse / base %d%%",limit);
    note("20% armed for 10 s. Hold SPACE once or K to cancel.");return;
   }
   clearPulse();
   limit=proposed;proposed=0;priorTest=peak=played=checked=0;observed=driver=-1;
   record("Warning accepted / limit %d%%",limit);
   note("Limit changed. No force until you hold SPACE.");return;
  }
  if(k==SDLK_F10)return;
  quickRequest=proposed=0;note("Cancelled. Limit unchanged.");return;
 }
 if(k==SDLK_TAB||k==SDLK_r){choose(k==SDLK_TAB?device+1:0);return;}
 if(scanOnly||!js)return;
 if(pulseOnce&&k!=SDLK_SPACE){
  clearPulse();note("20% pulse cancelled. Base limit restored.");return;
 }
 if(k==SDLK_t){
  if(!canQuickPulse()){note("First complete a 2% or 5% pulse with Playing status. Link also needs Y.");return;}
  if(held||(GetAsyncKeyState(VK_SPACE)&0x8000)||!uniqueWheel())return;
  proposed=20;quickRequest=1;warningAt=SDL_GetTicks();return;
 }
 if(k==SDLK_RETURN&&stage<4){
  float pos=position();
  if(!confirm(stage,pos)){note("Check the rim position and X direction before continuing.");return;}
  record("axis check %d / X %+.3f",stage+1,pos);stage++;
  note(stage==4?"Ready. Select a method, then hold SPACE.":"Position confirmed. Continue with the next step.");return;
 }
 if((k==SDLK_y||k==SDLK_n)&&!priorTest){note("No command sent. Y / N needs a test with output.");return;}
 if((k==SDLK_y||k==SDLK_n)&&priorTest){
  observed=k==SDLK_y;
  record("driver's physical observation: %s",observed?"felt":"not felt");return;
 }
 if(k==SDLK_SPACE){held=1;begin();return;}
 if(model==WT_KD3&&(k==SDLK_1||k==SDLK_2)){note("KD3: DirectInput only.");return;}
 if(model==WT_LINK&&(k==SDLK_l||k==SDLK_k||k==SDLK_1||k==SDLK_2)){note("Link: 2% base. T requests one verified pulse.");return;}
 if(k>=SDLK_1&&k<=SDLK_3)method=k-SDLK_1;
 else if(k==SDLK_p||k==SDLK_c)kind=k==SDLK_c;
 else if(k==SDLK_k)limit=limit<=5?2:limit-5;
 else if(k==SDLK_l){
  if(limit==2)limit=5;
  else if(model<=WT_GENERIC||limit==30){note("Maximum for this device. K lowers the limit.");return;}
  else if(stage!=4||!uniqueWheel()){note("Complete the steering checks first.");return;}
  else if(held||(GetAsyncKeyState(VK_SPACE)&0x8000)){note("Release SPACE before changing the limit.");return;}
  else{proposed=limit+5;warningAt=SDL_GetTicks();return;}
 }
 else return;
 clearPulse();priorTest=peak=0;observed=driver=-1;played=checked=0;note("Selection changed. No force until you hold SPACE.");
}
static HFONT title,body,small;
static COLORREF ink=RGB(14,18,47),gold=RGB(255,209,71),ice=RGB(125,231,245),paper=RGB(249,249,255),pink=RGB(255,101,132);
static void bar(HDC dc,int x,int y,int w,int h,COLORREF color){
 RECT r={x,y,x+w,y+h};SetDCBrushColor(dc,color);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));
}
static void label(HDC dc,HFONT font,int x,int y,COLORREF color,const char *fmt,...){
 char s[400];va_list a;va_start(a,fmt);vsnprintf(s,sizeof s,fmt,a);va_end(a);
 SelectObject(dc,font);SetTextColor(dc,color);TextOutA(dc,x,y,s,(int)strlen(s));
}
static void paint(void){
 HDC screen=GetDC(hwnd),dc=CreateCompatibleDC(screen);
 HBITMAP buffer=CreateCompatibleBitmap(screen,840,602);HGDIOBJ old=SelectObject(dc,buffer);
 SetBkMode(dc,TRANSPARENT);bar(dc,0,0,840,602,ink);
 label(dc,small,34,14,ice,"O U T R U N   2   S P     /     S D X                                      W H E E L   T E S T   1 8");
 label(dc,title,33,40,RGB(218,32,115),"Force feedback lab");
 label(dc,title,31,37,paper,"Force feedback lab");
 for(int k=0;k<8;k++)bar(dc,597+24*k,45-3*k,14,36+3*k,k<3?ice:k<6?gold:pink);
 bar(dc,0,102,840,3,ice);
 label(dc,body,34,120,gold,"%s   %04X : %04X",model?wtPreset(model)->name:"No verified wheel",vid,pid);
 label(dc,small,586,124,paper,"Tab   Next wheel     R   Scan");
 const char *instructions[]={"Centre the rim, then press Enter.","Turn left past -10% and press Enter.","Turn right past +10% and press Enter.","Return to centre and press Enter."};
 label(dc,body,34,159,paper,"%s",!js?"Connect a supported wheel in PC mode.":scanOnly?"Live steering input    /    X axis":stage<4?instructions[stage]:kind?"Hold the rim 5 to 28% off centre.":"Centre the rim and hold it steady.");
 float x=position();
 bar(dc,36,207,660,12,RGB(48,58,98));bar(dc,365,201,2,24,paper);bar(dc,361+(int)(x*325),200,10,26,gold);
 label(dc,body,717,197,ice,"%+.1f%%",x*100);
 if(scanOnly){
  label(dc,body,34,250,gold,"Input scan    /    No force commands");
  label(dc,small,34,290,paper,"Move one control at a time. Tab selects a device. S saves the ranges. Esc closes.");
  int n=0;
  for(int j=0;j<16&&n<8;j++)if((axisSeen&(1<<j))&&axisHi[j]-axisLo[j]>256){
    label(dc,small,34+(n%2)*380,320+(n/2)*22,ice,"Axis %d     %d  to  %d",j,axisLo[j],axisHi[j]);n++;
  }
 }else{
 for(int i=0;i<3;i++){
  if((model==WT_KD3||model==WT_LINK)&&i!=NATIVE)continue;
  int left=(model==WT_KD3||model==WT_LINK)?34:34+i*260;
  bar(dc,left,248,250,42,i==method?gold:RGB(34,40,79));
  label(dc,body,left+15,255,i==method?ink:paper,"%d   %s",i+1,methods[i]);
 }
 if(model==WT_KD3||model==WT_LINK)label(dc,small,305,256,ice,"DirectInput only    /    Steering X");
 label(dc,body,34,307,kind?ice:gold,"P   Pulse  /  160 ms");
 label(dc,body,290,307,kind?gold:ice,"C   Spring  /  550 ms");
 label(dc,body,573,307,pulseOnce||active?gold:ice,pulseOnce?"Once   20%%":active?"Active   %d%%":model==WT_LINK?"Base   2%%":"K / L   Limit   %d%%",active?testLimit:limit);
 label(dc,small,34,353,paper,"Hold SPACE for one test. Release to stop. Use low driver strength and close the game first.");
 label(dc,small,34,380,pink,"F8   Disable forces for this session. Stop immediately if the rim pulls away from centre.");
 }
 bar(dc,33,420,774,96,RGB(30,37,74));
 label(dc,body,45,430,cut?pink:gold,"%s",cut?"Output disabled for this session.":message);
 if(scanOnly)label(dc,small,45,465,ice,"Last button  %d       /       No motor test available here",lastButton);
 else label(dc,small,45,465,ice,"Peak command %.2f%%    /    Driver %s    /    Felt at rim %s",peak*.01,played?"reported playing":checked?"idle":"unknown",observed<0?"unmarked":observed?"yes":"no");
 if(!scanOnly)label(dc,small,45,490,paper,"Y   Felt it       N   No force       S   Save report       Esc   Quit");
 label(dc,small,34,538,ice,"%s",*saved?saved:"Reports contain test settings and results. No game files or personal paths.");
 if(!scanOnly)label(dc,small,34,564,canQuickPulse()?gold:paper,"T   One 20%% pulse after a verified low pulse   /   Driver status does not measure torque.");
 if(proposed){
  bar(dc,20,228,800,308,ink);bar(dc,20,228,800,4,pink);
  label(dc,body,40,250,gold,quickRequest?"One 20%% pulse  /  160 ms  /  Back to %d%% afterwards":"Raise force limit from %d%% to %d%%?",limit,proposed);
  label(dc,body,40,291,pink,"Sudden wheel motion can cause injury.");
  label(dc,small,40,337,paper,"Secure the wheel. Start with low driver torque. Keep the hardware stop within reach.");
  label(dc,small,40,369,paper,"Actual torque depends on your base. F8 stops software output only.");
  label(dc,small,40,401,paper,"For this session only. Confirming does not start the motor.");
  label(dc,body,40,449,ice,SDL_GetTicks()-warningAt<1000?"Read the warning before confirming.":"F10   I accept the risk and want the higher limit");
  label(dc,small,40,489,paper,"K   Cancel      /      Release SPACE before confirming.");
 }
 BitBlt(screen,0,0,840,602,dc,0,0,SRCCOPY);
 SelectObject(dc,old);DeleteObject(buffer);DeleteDC(dc);ReleaseDC(hwnd,screen);
}
static HFONT type(int pixels,int heavy){
 return CreateFontA(-pixels,0,0,0,heavy?900:500,heavy,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,"Segoe UI");
}
static int selftest(void){
 #define HIDP(id,col,inst) "\\\\?\\HID#VID_0EB7&PID_" id "&Col" col "#" inst "#{4d1e55b2}"
 assert(wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","02","6&172dec84&1&0001")));
 assert(wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),"\\\\?\\hid#vid_0eb7&pid_0020&col02#6&172DEC84&1&0001#{4d1e55b2}"));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","02","6&99999999&1&0001")));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0004","02","6&172dec84&1&0001")));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","01","6&172dec84&1&0000")));
 assert(!wtSameUsb("\\\\?\\HID#VID_0EB7&PID_0020#6&1&0&0000#{a}","\\\\?\\HID#VID_0EB7&PID_0020#6&1&0&0001#{a}"));
 assert(!wtSameUsb(NULL,NULL)&&!wtSameUsb("","")&&!wtSameUsb("XInput#0","XInput#1"));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","01","6&172dec84&1&0001")));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","02","6&172dec84&1&0007")));
 assert(!wtSameUsb(HIDP("0020","01","6&172dec84&1&0000"),HIDP("0020","02","6&172dec84&1&0001") "x"));
 assert(!wtSameUsb(HIDP("0004","01","6&172dec84&1&0000"),HIDP("0004","02","6&172dec84&1&0001")));
 #undef HIDP
 assert(safeId(0x10f5,0x7130,NULL)==WT_KD3&&!safeId(0x10f5,0x7077,"VelocityOne Race KD3"));
 assert(safeId(0xeb7,0x20,NULL)==WT_FANATEC&&!safeId(0xeb7,4,NULL)&&!safeId(0xeb7,0xe07,NULL)&&!safeId(0xeb7,0x183b,NULL));
 assert(safeId(0x044f,0xb66e,NULL)==300&&safeId(0x346e,5,NULL)==WT_R3);
 assert(!safeId(0x044f,0xb660,NULL)&&!safeId(0x346e,1,"MOZA CRP2")&&!safeId(0x044f,0xb65d,"T300"));
 assert(confirm(0,0)&&confirm(1,-.2f)&&confirm(2,.2f)&&confirm(3,0));
 assert(!confirm(1,.2f)&&!confirm(2,-.2f)&&!pose(0,.1f)&&!pose(1,0));
 for(int i=0;i<32;i++)assert(allowed(i&1?4:0,i&2,i&4,i&8,i&16,15,0)==(i==15));
 for(int cap=2;cap<=30;cap=cap==2?5:cap+5)for(int spring=0;spring<2;spring++)
 for(int ms=0;ms<650;ms++)for(int x=-100;x<=100;x++){
  float f=demand(spring,ms,x*.01f,cap);
  assert(isfinite(f)&&fabsf(f)<=cap*.01f+.000001f);
  if(spring)assert(f*x<=0);
  if(ms>=(spring?550:160))assert(!f&&!allowed(4,1,1,1,0,ms,spring));
 }
 assert(!demand(1,200,.5f,35)&&!demand(1,200,.5f,7)&&!demand(1,200,NAN,5));
 assert(demand(1,150,.25f,5)<-.049f&&demand(0,10,0,2)>.019f);
 for(int i=0;i<3000;i++)record("test record %d",i);
 assert(used<sizeof history&&strstr(history,"test record 2999"));
 return 0;
}
int WINAPI WinMain(HINSTANCE instance,HINSTANCE prior,LPSTR args,int show){
 if(!strcmp(args,"--self-test"))return selftest();
 scanOnly=!strcmp(args,"--scan")||!strcmp(args,"--check-scan");
 int preview=!strcmp(args,"--check-ui")||!strcmp(args,"--check-scan");
 SDL_SetMainReady();
 if(SDL_Init(SDL_INIT_VIDEO|SDL_INIT_EVENTS|(preview?0:SDL_INIT_JOYSTICK|(scanOnly?0:SDL_INIT_HAPTIC))))return 2;
 window=SDL_CreateWindow("OutRun 2 SP SDX  /  Wheel Test 18",SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,840,602,preview?SDL_WINDOW_HIDDEN:SDL_WINDOW_SHOWN);
 SDL_SysWMinfo info;SDL_VERSION(&info.version);
 if(!window||!SDL_GetWindowWMInfo(window,&info))return 3;
 hwnd=info.info.win.window;
 title=type(44,1);body=type(21,1);small=type(17,0);
 if(!preview)choose(0);
 int quit=preview;Uint32 next=0;
 do{
  SDL_Event e;
  if(!cut&&(GetAsyncKeyState(VK_F8)&0x8000)){cut=1;finish("F8");}
  while(SDL_PollEvent(&e)){
   if(e.type==SDL_QUIT||(e.type==SDL_KEYDOWN&&e.key.keysym.sym==SDLK_ESCAPE)){quit=1;break;}
   if(e.type==SDL_WINDOWEVENT&&e.window.event==SDL_WINDOWEVENT_FOCUS_LOST){
    held=0;if(active)finish("Focus lost.");resetLimit();note("Focus lost. Limit reset to 2%.");
   }
   if(scanOnly&&js&&e.type==SDL_JOYBUTTONDOWN&&e.jbutton.which==SDL_JoystickInstanceID(js))lastButton=1+e.jbutton.button;
   if(e.type==SDL_JOYDEVICEREMOVED||e.type==SDL_JOYDEVICEADDED){
    if(active)finish("Device change.");resetLimit();held=0;stage=0;note("Device change. Repeat the X checks.");
    if(js&&!(scanOnly?SDL_JoystickGetAttached(js):uniqueWheel())){SDL_JoystickClose(js);js=NULL;model=stage=0;note("Device change. Press R to scan.");}
   }
   if(e.type==SDL_KEYUP&&e.key.keysym.sym==SDLK_SPACE){held=0;if(active)finish("Stopped.");}
   if(!preview&&e.type==SDL_KEYDOWN&&!e.key.repeat)key(e.key.keysym.sym);
  }
  if(!quit){if(scanOnly)sampleInputs();else{expirePulse();step();}}
  if(preview||(Sint32)(SDL_GetTicks()-next)>=0){paint();next=SDL_GetTicks()+33;}
  SDL_Delay(active?1:7);
 }while(!quit);
 finish("Closed.");if(js)SDL_JoystickClose(js);
 DeleteObject(title);DeleteObject(body);DeleteObject(small);
 SDL_DestroyWindow(window);SDL_Quit();return 0;
}
