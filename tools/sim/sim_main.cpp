/*
 * Host-Simulator fuer die Oberflaeche von OBD.ino
 * Baut den echten Sketch gegen LVGL (Arduino/ESP32/FreeRTOS werden durch
 * Stubs in stub/ ersetzt), rendert alle Seiten als Bild und prueft, ob
 * Beschriftungen/Buttons ausserhalb des runden 480x480-Displays liegen.
 * Aufruf: tools/sim/build.sh  (siehe README.md daneben)
 */
#include "sketch.cpp"
#include <vector>
SerialC Serial; TwoWire Wire;
const char* (*elmReply)(const char*)=nullptr;
volatile uint8_t Touch_interrupts=0; CST820_Touch touch_data={0};
uint8_t Touch_Read_Data(void){return 1;} uint8_t Touch_Init(void){return 1;} void Touch_CST820_ISR(void){}
void LCD_Init(void){} void LCD_Sleep(void){} void CST820_AutoSleep(bool){} void Set_Backlight(uint8_t){}
static uint32_t fakeMs=0; uint32_t millis(){return fakeMs;}
static uint16_t fb[480*480];
void LCD_DrawBitmap(uint16_t x,uint16_t y,uint16_t w,uint16_t h,uint8_t*c){
  uint16_t*p=(uint16_t*)c; for(int j=0;j<h;j++)for(int i=0;i<w;i++)fb[(y+j)*480+x+i]=p[j*w+i];}
static void save(const char*fn){FILE*f=fopen(fn,"wb");fprintf(f,"P6 480 480 255\n");
  for(int i=0;i<480*480;i++){uint16_t v=fb[i];unsigned char rgb[3]={(unsigned char)((v>>11)<<3),(unsigned char)(((v>>5)&63)<<2),(unsigned char)((v&31)<<3)};fwrite(rgb,1,3,f);}fclose(f);}
static const float R=230; // sichtbarer Radius abzueglich Rand-Ring (Ring bei 233..237 px)
static int check(lv_obj_t*o,const char*page){
  int bad=0; uint32_t n=lv_obj_get_child_count(o);
  for(uint32_t i=0;i<n;i++){lv_obj_t*c=lv_obj_get_child(o,i);
    if(lv_obj_has_flag(c,LV_OBJ_FLAG_HIDDEN)) continue;
    bad+=check(c,page);
    if(!lv_obj_check_type(c,&lv_label_class) && !lv_obj_check_type(c,&lv_button_class)) continue;
    lv_area_t a; lv_obj_get_coords(c,&a);
    float worst=0; int xs[2]={a.x1,a.x2+1}, ys[2]={a.y1,a.y2+1};
    for(int xi=0;xi<2;xi++)for(int yi=0;yi<2;yi++){float dx=xs[xi]-240.f,dy=ys[yi]-240.f;float d=sqrtf(dx*dx+dy*dy);if(d>worst)worst=d;}
    if(worst>R){bad++;printf("  [%s] AUSSERHALB r=%.0f  (%d,%d)-(%d,%d)  '%s'\n",page,worst,a.x1,a.y1,a.x2,a.y2,
        lv_obj_check_type(c,&lv_label_class)?lv_label_get_text(c):"<button>");}
  }
  return bad;
}
int main(){
  dataMutex=xSemaphoreCreateMutex();
  lv_init(); lv_tick_set_cb(millis);
  static uint8_t buf[480*480*2];
  display=lv_display_create(480,480);
  lv_display_set_flush_cb(display,lvgl_flush_cb);
  lv_display_set_buffers(display,buf,NULL,sizeof(buf),LV_DISPLAY_RENDER_MODE_FULL);
  gMpuOK=true;
  build_page_dtc(); build_page_main(); build_page_brightness(); build_page_boost(); build_page_accel(); build_page_oilscan(); build_page_trip();
  // Beispieldaten (Worst Case fuer Textbreiten)
  gBatt=14.4f; gOilTemp=105; gCatTemp=742; gCatOK=true; gTiming=-3.5f; gTimingOK=true; gIntakeTemp=54; gIntakeOK=true; gOilOK=true; gCoolant=90; gRPM=6500; gBoostBar=1.85f; gElmOK=gEcuOK=true;
  gAz=-0.45f; gAy=0.62f; gAxMax=-0.9f; gAyMax=0.8f;
  dtcCount=3; dtcList[0]="P0123"; dtcList[1]="U0100"; dtcList[2]="P0420"; gDtcState=DTC_DONE;
  pendCount=3; pendList[0]="P0301"; pendList[1]="P0420"; pendList[2]="P0171";   // P0420 ist schon gespeichert
  { // Auswertung Mode 07 (anstehende Codes): gleicher Aufbau wie Mode 03, Kennung 47
    char c[DTC_MAX][6];
    int n=dtc_parse("47 02 03 01 01 71 00", "47", true, c, DTC_MAX);
    if(n!=2||strcmp(c[0],"P0301")||strcmp(c[1],"P0171")){printf("FEHLER dtc_parse 47 (%d)\n",n);return 2;}
    if(dtc_parse("47 00", "47", true, c, DTC_MAX)!=0||dtc_parse("NO DATA", "47", true, c, DTC_MAX)!=0){printf("FEHLER dtc_parse 47 leer\n");return 2;}
    if(dtc_parse("43 01 01 23", "47", true, c, DTC_MAX)!=-1||dtc_parse("43 01 01 23", "43", true, c, DTC_MAX)!=1){printf("FEHLER dtc_parse Kennung\n");return 2;}
    if(dtc_parse("00A\n0: 47 04 01 23 04 56\n1: 07 89 0A BC 00 00", "47", true, c, DTC_MAX)!=4){printf("FEHLER dtc_parse 47 Multi-Frame\n");return 2;}
  }
  { // Schlaf-Entscheidung: Zuendung seit 4 min aus, Display wird gerade angetippt -> wach bleiben
    fakeMs=1000000; sEcuAliveMs=fakeMs-240000; gLastTouchMs=0;
    if(!sleepDue(false,12.4f)){printf("FEHLER schlaeft nicht ein\n");return 2;}
    gLastTouchMs=fakeMs;
    if(sleepDue(false,12.4f)){printf("FEHLER Antippen haelt nicht wach\n");return 2;}
    fakeMs+=SLEEP_TOUCH_MS+1;
    if(!sleepDue(false,12.4f)){printf("FEHLER schlaeft nach dem Antippen nie ein\n");return 2;}
    if(sleepDue(false,14.1f)){printf("FEHLER schlaeft trotz Ladespannung\n");return 2;}
    fakeMs=0; sEcuAliveMs=0; gLastTouchMs=0; gSleepIn=-1; }
  { // Fehlercodes lesen: "NO DATA" bei Zuendung aus ist kein leerer Fehlerspeicher
    static bool ign; int cnt=dtcCount, st=gDtcState;
    elmReply=[](const char*c)->const char*{ return !strncmp(c,"AT",2)?"OK": !strncmp(c,"010C",4)&&ign?"410C0FA0":"NO DATA"; };
    ign=false; elmFetchDTC(false);
    if(gDtcState!=DTC_ERROR||dtcCount!=cnt){printf("FEHLER Zuendung aus gilt als fehlerfrei\n");return 2;}
    ign=true; elmFetchDTC(false);
    if(gDtcState!=DTC_DONE||dtcCount!=0){printf("FEHLER leerer Fehlerspeicher nicht erkannt\n");return 2;}
    elmReply=nullptr; dtcCount=cnt; gDtcState=st; gNewDTC=false; sEcuFail=0; pendCount=3; }
  if(elmParseVolt("12.6V")<12.5f||elmParseVolt("410C1AF8")!=0||elmParseVolt("NO DATA")!=0){printf("FEHLER elmParseVolt\n");return 2;}
  // Oel-Suche: Live-Phase mit Beispiel-Kandidaten
  gScan.phase=SCAN_LIVE; gScan.hits=212; gScan.nCand=3; gOilDid=0x1002; gOilFml=0;
  snprintf(gScan.msg,sizeof(gScan.msg),"3 Kandidat(en), KW kalt 14 / warm 91 C.\nOel ist warm meist etwas ueber KW.\nKandidat LANG druecken = speichern.");
  gScan.cand[0]={0x1002,0,16,104,false}; gScan.cand[1]={0x2A1F,2,15.3f,107.9f,false}; gScan.cand[2]={0x1001,0,14,91,true};
  for(int i=0;i<3;i++){gScan.candNow[i]=-12.5f+i;gScan.candNowOk[i]=true;}
  // Fahrt-Statistik (Worst Case fuer Textbreiten)
  trip={83u*60000u,112.4f,187,6350,1.85f,124,108,0.95f,0.48f,1.12f};
  // Spitzenwert-Striche: Spitze 1.55 bar, aktuell 1.20 bar
  boost_peak_sample(1.55f); boostNowCb=120;
  const char* names[]={"dtc","main","bright","boost","accel","oilscan","trip"};
  int total=0;
  for(int p=0;p<PAGE_TOTAL;p++){
    curPage=p;
    if(p==PAGE_MAIN)  refresh_main();
    if(p==PAGE_BOOST){ refresh_boost(); gBoostBar=1.20f; refresh_boost(); boost_smooth_cb(nullptr); shift_blink_cb(nullptr); boostPeakMs=fakeMs; boost_peak_cb(nullptr); }
    if(p==PAGE_TRIP)  refresh_trip();  // Max-Strich bei 1.85, Schaltblitz einmal "an"
    if(p==PAGE_DTC)   refresh_dtc_ui();
    if(p==PAGE_ACCEL) refresh_accel();
    if(p==PAGE_OILSCAN) refresh_oilscan();
    lv_screen_load(screens[p]); fakeMs+=1000; lv_refr_now(display);
    char fn[64]; snprintf(fn,64,"out_%s.ppm",names[p]); save(fn);
    printf("Seite %s:\n",names[p]); total+=check(screens[p],names[p]);
  }
  gDtcState=DTC_ERROR; gElmOK=false; curPage=PAGE_DTC; refresh_dtc_ui(); refresh_main();
  lv_screen_load(screens[PAGE_DTC]); fakeMs+=1000; lv_refr_now(display); save("out_dtc_fehler.ppm");
  printf("Seite dtc_fehler:\n"); total+=check(screens[PAGE_DTC],"dtc_fehler");
  lv_screen_load(screens[PAGE_MAIN]); fakeMs+=1000; lv_refr_now(display); save("out_main_elm.ppm");
  gDtcState=DTC_DONE; gElmOK=true;
  // Warn-Hinweisfeld (oberste Ebene) ueber der Hauptseite: zu heisses Oel
  build_warn_box();
  gOilTemp=123; warn_check_temps(); warn_update();
  curPage=PAGE_MAIN; refresh_main(); lv_screen_load(screens[PAGE_MAIN]); fakeMs+=1000; lv_refr_now(display);
  save("out_warn_oil.ppm"); printf("Seite warn_oil:\n"); total+=check(lv_layer_top(),"warn_oil");
  // Neuer Fehlercode ueber der Ladedruckseite (Kuehlwasser/Oel wieder normal)
  gOilTemp=95; gCoolant=90; warn_check_temps();
  dtcCount=2; dtcList[0]="P0301"; dtcList[1]="P0420"; dtc_check_new(); warn_update();
  curPage=PAGE_BOOST; refresh_boost(); boost_smooth_cb(nullptr); lv_screen_load(screens[PAGE_BOOST]); fakeMs+=1000; lv_refr_now(display);
  save("out_warn_dtc.ppm"); printf("Seite warn_dtc:\n"); total+=check(lv_layer_top(),"warn_dtc");
  // Ladedruck-Glaettung: Sprung 0.20 -> 1.20 bar, Anzeige alle 30 ms
  printf("Ladedruck-Sprung 0.20 -> 1.20 bar:");
  curPage=PAGE_BOOST; gEcuOK=true; gBoostBar=0.20f; refresh_boost(); boost_smooth_cb(nullptr);
  gBoostBar=1.20f; refresh_boost();
  for(int i=1;i<=14;i++){ fakeMs+=30; boost_smooth_cb(nullptr); printf(" %dms=%.2f",i*30,boostShownCb/100.0f); }
  printf("\n");
  // Ladedruckseite bei mehreren Werten (Farbverlauf ansehen)
  { const float v[]={-0.40f,0.50f,1.20f,1.95f}; shiftActive=false; lv_obj_add_flag(warn_box,LV_OBJ_FLAG_HIDDEN); shift_blink_cb(nullptr);
    for(int i=0;i<4;i++){ gBoostBar=v[i]; gRPM=2000; refresh_boost(); boostSnap=true; boost_smooth_cb(nullptr);
      shift_blink_cb(nullptr); lv_screen_load(screens[PAGE_BOOST]); fakeMs+=1000; lv_refr_now(display);
      char fn[64]; snprintf(fn,64,"out_boost_v%d.ppm",i); save(fn); } }
  // Rundinstrument mit Zeiger (Tipp auf die Ladedruck-Zahl)
  { boost_set_analog(true,false); const float v[]={-0.60f,0.80f,1.65f};
    for(int i=0;i<3;i++){ gBoostBar=v[i]; gOilTemp = i<2 ? 38 : 95; gOilOK=true; refresh_boost(); boostSnap=true; boost_smooth_cb(nullptr);
      lv_screen_load(screens[PAGE_BOOST]); fakeMs+=1000; lv_refr_now(display);
      char fn[64]; snprintf(fn,64,"out_boost_ana%d.ppm",i); save(fn); }
    printf("Seite boost_analog:\n"); total+=check(screens[PAGE_BOOST],"boost_analog");
    boost_set_analog(false,false); gOilTemp=95; }
#if MOTOR_DIESEL
  // Diesel: Russmenge + Regenerations-Laempchen in allen Zustaenden
  { gDpfSootG=21.4f; gDpfSootOK=true; gDpfRegenS=312; gDpfRegenOK=true; gSpeedOK=true;
    const int rpm[]={2300,1600,850}, spd[]={90,60,0};
    for(int i=0;i<3;i++){ gRPM=rpm[i]; gSpeed=spd[i]; regen_update(); regenBlinkOn=false; regen_blink_cb(nullptr);
      curPage=PAGE_MAIN; refresh_main(); lv_screen_load(screens[PAGE_MAIN]); fakeMs+=1000; lv_refr_now(display);
      char fn[64]; snprintf(fn,64,"out_diesel_main%d.ppm",i); save(fn);
      printf("Seite diesel_main%d:\n",i); total+=check(screens[PAGE_MAIN],"diesel_main");
      curPage=PAGE_BOOST; gBoostBar=0.9f; refresh_boost(); boostSnap=true; boost_smooth_cb(nullptr);
      lv_screen_load(screens[PAGE_BOOST]); fakeMs+=1000; lv_refr_now(display);
      snprintf(fn,64,"out_diesel_boost%d.ppm",i); save(fn);
      printf("Seite diesel_boost%d:\n",i); total+=check(screens[PAGE_BOOST],"diesel_boost");
      boost_set_analog(true,false); boostSnap=true; boost_smooth_cb(nullptr); lv_refr_now(display);
      snprintf(fn,64,"out_diesel_ana%d.ppm",i); save(fn);
      printf("Seite diesel_ana%d:\n",i); total+=check(screens[PAGE_BOOST],"diesel_ana");
      boost_set_analog(false,false); }
    gDpfRegenS=0; regen_update();
    if(regenState!=0||!lv_obj_has_flag(regenBox[0],LV_OBJ_FLAG_HIDDEN)){printf("FEHLER Laempchen geht nicht aus\n");return 2;}
    gDpfSootOK=false; refresh_main(); }
#endif
  printf("Gesamt ausserhalb: %d\n",total);
  return total ? 1 : 0;
}
