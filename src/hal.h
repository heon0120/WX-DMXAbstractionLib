/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file    hal.h
 * @brief   플랫폼 추상화 계층(HAL) 내부 인터페이스. 외부에 공개하지 않는다.
 *
 * dmx_core.c 는 OS API 를 직접 호출하지 않고 오직 이 헤더의 함수만 사용한다.
 * 구현은 플랫폼별로 하나만 링크된다:
 *    - hal_win32.c : Windows (Win32 Comm API, CRITICAL_SECTION, Event, QPC)
 *    - hal_posix.c : Linux   (termios2/BOTHER, pthread, CLOCK_MONOTONIC)
 *
 * ## 규약
 *  - "int 반환" 함수는 0 = 성공, 비0 = 실패. 실패 시 err 버퍼에 영문 한 줄 메시지.
 *    (err 는 NULL / err_len==0 이어도 안전해야 한다.)
 *  - 포트 핸들(hal_port_t)은 "한 번에 한 스레드"만 사용한다 (TX 스레드).
 *    열기/닫기는 dmx_start/dmx_stop(또는 TX 스레드의 재연결 루틴)이 수행하며,
 *    같은 핸들에 대해 동시에 두 스레드가 접근하는 일은 없다. 따라서 HAL 은 락이 필요 없다.
 *  - mutex/event/thread 는 여러 스레드가 공유하므로 스레드 안전해야 한다.
 *
 * ## 변경 이력 (v1.1.0)
 *  - hal_port_open() 에 rts_on 인자 추가: OS 마다 다르던 RTS 초기 상태를 코어가 명시적으로 지정.
 *  - hal_tx_margin_us() 추가: "write 반환 ~ 마지막 비트가 선로를 떠남" 사이의 플랫폼별 보수적 여유.
 *  - hal_port_send_break(): Break 해제 실패 시 재시도하고, 그래도 실패하면 오류 메시지에 명시.
 *  - hal_thread_start(): 가능한 경우 TX 스레드 우선순위를 높인다 (best-effort).
 */
#ifndef DMX_HAL_H
#define DMX_HAL_H

#include <stddef.h>
#include <stdint.h>

/** 오류 메시지 버퍼 크기 (HAL, core 공통). */
#define DMX_ERRBUF_LEN 256

/* ------------------------------ 시리얼 포트 ------------------------------ */

typedef struct hal_port hal_port_t; /**< 불투명. 구현부가 정의. */

/**
 * 포트를 열고 250000 bps / 8 data / no parity / 2 stop / 흐름제어 없음으로 구성한다.
 * 열린 직후 송수신 버퍼를 비우고 Break 상태를 해제(라인 = Mark/HIGH 유휴)한다.
 *
 * @param rts_on  0: RTS 를 LOW 로 유지, 비0: 포트가 열려 있는 동안 RTS 를 HIGH 로 유지.
 *                (RTS 로 DE 를 제어하는 RS-485 변환기용. DTR 은 항상 LOW.)
 *                Windows/Linux 모두 같은 동작이 되도록 HAL 이 명시적으로 설정한다.
 *
 * 구현은 실제로 적용된 보레이트/프레임 형식을 다시 읽어 검증하고, 다르면 실패를 반환한다.
 */
int  hal_port_open(const char* port_name, int rts_on, hal_port_t** out_port, char* err, size_t err_len);

/** 포트를 닫는다. NULL 허용. 닫기 전 Break 가 걸려 있으면 해제하고, 미전송 송신 큐는 버린다. */
void hal_port_close(hal_port_t* port);

/**
 * Break(LOW) break_us 동안 유지 -> 해제 -> MAB(HIGH) mab_us 동안 유지.
 * 반환 시점에 MAB 가 "경과"한 상태이므로 곧바로 hal_port_write 를 호출하면 된다.
 *
 * 보장: 실제 Break/MAB 는 요청값 "이상"이다 (짧아지는 일은 없다).
 * 실패 시: 라인이 LOW 로 남지 않도록 Break 해제를 재시도한다. 해제 자체가 불가능하면
 *          err 에 "line may be stuck LOW" 가 포함된다. 해제에 성공했더라도 MAB 를 보장할 수 없으므로
 *          (Break 해제 첫 시도 실패 후 재시도 성공 등) 실패(-1)를 반환하고 호출자는 데이터를 쓰지 않는다.
 */
int  hal_port_send_break(hal_port_t* port, uint32_t break_us, uint32_t mab_us,
                         char* err, size_t err_len);

/**
 * 바이트 배열 전체를 쓴다 (부분 쓰기는 내부에서 이어서 쓴다).
 * 가능한 한 "마지막 바이트가 와이어로 나갈 때까지" 블록한다(best-effort drain):
 * 다음 프레임의 Break 가 이전 프레임 끝을 자르지 않도록 하기 위함.
 * 장치가 데이터를 소비하지 않으면 (쓰기 타임아웃 / 전체 1 s 상한) 실패를 반환한다.
 *
 * 주의: drain 이 "정확"하다고 가정하지 말 것. 코어는 hal_tx_margin_us() 를 이용해
 *       별도의 시간 기반 가드를 둔다.
 */
int  hal_port_write(hal_port_t* port, const uint8_t* data, size_t len, char* err, size_t err_len);

/** 오류 후 복구용: 드라이버의 송신 큐를 비우고 Break 를 해제한다. best-effort, 실패는 무시. */
void hal_port_purge_tx(hal_port_t* port);

/**
 * hal_port_write() 가 반환한 시점부터 "마지막 비트가 실제로 선로를 떠났다고 보수적으로 가정할 수 있을 때까지"
 * 추가로 필요한 시간 [us]. 플랫폼/드라이버별 상수.
 *  - Windows(FTDI VCP): 쓰기 완료가 UART 시프트 완료를 보장하지 않으므로 큰 값 (USB 프레임 + FIFO).
 *  - Linux(ftdi_sio)  : TEMT 폴링/tcdrain 으로 거의 정확하므로 작은 값.
 * 코어는 wire_end = (write 시작 시각) + (프레임 바이트 x 44 us) + 이 값 으로 계산해 다음 Break 를 늦춘다.
 */
uint32_t hal_tx_margin_us(void);

/* -------------------------------- 시간 --------------------------------- */

/** 단조 증가 시계 [us]. (QPC / CLOCK_MONOTONIC) 벽시계 변경의 영향을 받지 않는다. */
uint64_t hal_now_us(void);

/**
 * 고해상도 지연 [us]. 긴 구간은 OS sleep, 마지막 약 2 ms 는 스핀 대기.
 * Sleep() 의 수 ms 오차를 피하기 위한 것이며 Break/MAB 용이다. 요청값보다 "일찍" 반환하지 않는다.
 */
void hal_delay_us(uint32_t us);

/* ------------------------------ 동기화 --------------------------------- */

typedef struct hal_mutex  hal_mutex_t;   /**< 비재귀 뮤텍스로 취급할 것 (같은 스레드 재진입 금지). */
typedef struct hal_event  hal_event_t;   /**< 수동 리셋(manual-reset) 이벤트. */
typedef struct hal_thread hal_thread_t;

hal_mutex_t* hal_mutex_create(void);          /**< 실패 시 NULL */
void         hal_mutex_destroy(hal_mutex_t*); /**< NULL 허용 */
void         hal_mutex_lock(hal_mutex_t*);
void         hal_mutex_unlock(hal_mutex_t*);

hal_event_t* hal_event_create(void);          /**< 초기 상태 = 비신호. 실패 시 NULL */
void         hal_event_destroy(hal_event_t*); /**< NULL 허용 */
void         hal_event_set(hal_event_t*);     /**< 신호 상태로. 기다리는 스레드 모두 깨움. */
void         hal_event_reset(hal_event_t*);   /**< 비신호 상태로. */
/**
 * 신호될 때까지 최대 timeout_us 대기. 반환: 1 = 신호됨, 0 = 타임아웃.
 * 이벤트는 manual-reset 이므로 신호 상태는 reset 전까지 유지된다(wait 이 소비하지 않음).
 * timeout_us == 0 이면 즉시 상태만 확인한다.
 */
int          hal_event_wait(hal_event_t*, uint64_t timeout_us);

typedef void (*hal_thread_fn)(void* arg);
/**
 * 스레드를 시작한다. 실패 시 NULL.
 * 가능하면 우선순위를 높여서 시작한다 (Windows: THREAD_PRIORITY_HIGHEST,
 * Linux: 환경변수 DMX_RT_PRIORITY 가 설정된 경우에 한해 SCHED_FIFO 시도). 우선순위 설정 실패는 무시한다.
 */
hal_thread_t* hal_thread_start(hal_thread_fn fn, void* arg, char* err, size_t err_len);
void          hal_thread_join(hal_thread_t* t);  /**< join 후 핸들 해제. NULL 허용. */

#endif /* DMX_HAL_H */
