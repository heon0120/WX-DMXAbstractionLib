/* SPDX-License-Identifier: GPL-3.0-only */
#include "dmx_ft232.h"
#include "hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mock_port.h"
#define CHECK(c,msg) do{ if(!(c)){ printf("FAIL: %s\n",msg); fails++; } else printf("ok  : %s\n",msg);}while(0)
static int fails;
static void msleep(int ms){ hal_delay_us((uint32_t)ms * 1000); }
int main(void){
  mock_lock = hal_mutex_create();
  if (!mock_lock) return 1;
  /* 1) 1채널 최소 주기: Break 간격 >= 1204us, 프레임 순서 break->write 교대 */
  dmx_context_t* c = dmx_create("mock", 1);
  CHECK(c!=NULL,"create");
  CHECK(dmx_set_timing(c,92,12,1204)==DMX_OK,"min timing accepted for 1ch");
  CHECK(dmx_start(c)==DMX_OK,"start");
  msleep(300);
  uint32_t lp,mp,bc; dmx_get_timing_stats(c,&lp,&mp,&bc);
  CHECK(mp>=1204,"min observed break-to-break >= 1204us");
  printf("   period last=%u min=%u break_call=%u\n",lp,mp,bc);
  int st; uint64_t rc,ms; dmx_get_link_status(c,&st,&rc,&ms);
  CHECK(st==DMX_LINK_OK,"link OK"); 
  CHECK(dmx_stop(c)==DMX_OK,"stop");
  dmx_get_link_status(c,&st,NULL,NULL); CHECK(st==DMX_LINK_STOPPED,"link STOPPED after stop");
  dmx_destroy(c);

  /* 2) 512ch: 다음 Break 는 직전 write 시작 + 513*44 + margin 이후 */
  g_nev=0;
  c = dmx_create("mock",512);
  dmx_set_timing(c,120,16,25000);
  dmx_start(c); msleep(400); dmx_stop(c);
  int viol=0, frames=0; 
  for(int i=0;i+2<g_nev;i++){
    if(g_ev[i].kind==2 && g_ev[i+1].kind==1){
      frames++;
      uint64_t need = g_ev[i].t + 513u*44u + 2000u;   /* margin = mock 2000 */
      if (g_ev[i+1].t + 50 < need) viol++;  /* 50us 측정오차 허용 */
    }
  }
  printf("   frames=%d violations=%d\n",frames,viol);
  CHECK(frames>5 && viol==0,"Break never starts before previous frame end+margin (512ch)");
  dmx_destroy(c);

  /* 3) 연속 실패 -> 재연결, open 실패 백오프, 복구 */
  g_nev=0; g_opens=g_closes=0; mock_fail(0,0);
  c = dmx_create("mock",16); dmx_set_timing(c,120,16,2000);
  dmx_start(c); msleep(100);
  mock_fail(1,0);  msleep(150);
  dmx_get_link_status(c,&st,&rc,&ms);
  CHECK(st==DMX_LINK_RECONNECTING || st==DMX_LINK_ERROR,"link degraded on write failures");
  mock_fail(1,1); msleep(1200);
  mock_fail(0,0); msleep(2600);
  dmx_get_link_status(c,&st,&rc,&ms);
  printf("   state=%d reconnects=%llu\n",st,(unsigned long long)rc);
  CHECK(rc>=1 && st==DMX_LINK_OK,"auto-reconnect recovered");
  uint64_t fr,er; dmx_get_stats(c,&fr,&er); CHECK(er>=5,"errors counted");
  char eb[256]; dmx_last_error(c,eb,sizeof eb); printf("   last_error='%s'\n",eb);
  dmx_stop(c); CHECK(g_opens==g_closes,"every opened port closed (no leak)");
  dmx_destroy(c);

  /* 4) stop_with_blackout: 마지막으로 나간 프레임은 전부 0 */
  g_nev=0; g_opens=g_closes=0;
  c = dmx_create("mock",8);
  dmx_set_timing(c,120,16,3000);
  uint8_t v[8]={255,255,255,255,255,255,255,255}; dmx_set_channels(c,1,v,8);
  dmx_start(c); msleep(100);
  CHECK(dmx_stop_with_blackout(c,3)==DMX_OK,"stop_with_blackout ok");
  int allzero=1; for(size_t i=0;i<g_last_len;i++) if(g_last_frame[i]) allzero=0;
  CHECK(allzero && g_last_len==9,"last transmitted frame is all zero");
  CHECK(dmx_stop_with_blackout(c,3)==DMX_ERR_NOT_RUNNING,"second stop -> NOT_RUNNING");
  /* 링크 장애 중 blackout 은 타임아웃 후 IO 오류로 정지 */
  dmx_start(c); mock_fail(1,0); msleep(30);
  int r = dmx_stop_with_blackout(c,1); mock_fail(0,0);
  CHECK(r==DMX_ERR_IO,"stop_with_blackout reports DMX_ERR_IO when unconfirmed");
  dmx_destroy(c);

  /* 5) 일시정지 중 blackout-stop 은 재개해서 송출 */
  c = dmx_create("mock",4); dmx_set_timing(c,120,16,3000); dmx_start(c); dmx_set_paused(c,1); msleep(50);
  uint64_t f0; dmx_get_stats(c,&f0,NULL);
  CHECK(dmx_stop_with_blackout(c,2)==DMX_OK,"blackout-stop works from paused");
  dmx_destroy(c);

  /* 6) rts mode / 인자 검증 */
  c = dmx_create("mock",4);
  CHECK(dmx_set_rts_mode(c,DMX_RTS_ON)==DMX_OK,"rts set while stopped");
  CHECK(dmx_set_rts_mode(c,7)==DMX_ERR_INVALID_ARG,"rts invalid mode rejected");
  dmx_start(c); CHECK(dmx_set_rts_mode(c,DMX_RTS_OFF)==DMX_ERR_INVALID_ARG,"rts change while running rejected");
  dmx_stop(c);
  CHECK(dmx_set_timing(c,120,16,800001)==DMX_ERR_INVALID_ARG,"interval > 800ms rejected");
  CHECK(dmx_set_timing(c,91,16,25000)==DMX_ERR_INVALID_ARG,"break < 92 rejected");
  CHECK(dmx_stop_with_blackout(c,1001)==DMX_ERR_INVALID_ARG,"frames > max rejected");
  CHECK(dmx_set_channels(c,1,(uint8_t*)"abcd",5)==DMX_ERR_INVALID_ARG,"range overflow rejected");
  dmx_destroy(c);

  /* 7) 시작/정지 반복 + 동시 set_channel (TSAN 대용 스트레스) */
  c = dmx_create("mock",64); dmx_set_timing(c,92,12,3000);
  for(int i=0;i<30;i++){ dmx_start(c); for(int k=0;k<50;k++) dmx_set_channel(c,(uint16_t)(1+k%64),(uint8_t)k); dmx_stop(c);} 
  CHECK(g_opens==g_closes,"30 start/stop cycles balanced");
  dmx_destroy(c);
  printf("\n%s (%d failures)\n", fails? "FAILED":"ALL PASSED", fails);
  hal_mutex_destroy(mock_lock);
  return fails?1:0;
}
