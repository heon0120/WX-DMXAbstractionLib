/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file    dmx_core.c
 * @brief   Protocol & Buffer Core: 채널 버퍼, 프레임 조립, Refresh 스레드, 통계, 오류 기록,
 *          링크 감시/자동 재연결.
 *
 * 이 파일은 OS API 를 직접 쓰지 않는다 (hal.h 만 사용).
 *
 * ============================================================================
 *  데이터 구조와 동시성 모델
 * ============================================================================
 *
 *   [호출 스레드(Python)]                         [TX 스레드]
 *   dmx_set_channel(s) ──┐                      ┌── 매 주기:
 *   dmx_blackout         │  lock                │   lock
 *                        ▼                      │     active[0..N] <- staging[0..N]   (스냅샷)
 *                   staging[513] ───────────────┘     타이밍/paused/rts 값도 같이 복사
 *                                                   unlock               ← 락은 여기서 끝!
 *                                                   (가드 대기) Break -> MAB -> write(active)  (락 밖)
 *
 *  - staging / active 는 "채널 번호 == 배열 인덱스" 인 513 바이트 배열이다.
 *      index 0      : Start Code (항상 0x00, 절대 수정되지 않음; API 가 ch 0 을 거부)
 *      index 1..N   : 채널 1..N
 *    덕분에 memcpy(active, staging, 1+N) 한 번이 곧 "와이어 프레임"이고,
 *    1-based 채널 번호를 -1 보정 없이 그대로 인덱스로 쓴다.
 *  - 락은 "메모리 복사 몇 백 바이트" 동안만 잡는다. 직렬 I/O(최대 ~23 ms)는 락 밖에서 하므로
 *    dmx_set_channel 이 I/O 에 막히지 않는다.
 *  - 한 프레임은 항상 "스냅샷 시점"의 일관된 값이다 (반쯤 갱신된 프레임 = Tearing 없음).
 *
 *  락 규칙(데드락 방지):
 *   * ctx->lock      : staging, 타이밍, paused, rts, 통계, 링크 상태, last_error 보호. 매우 짧게만 잡는다.
 *   * ctx->lifecycle : start/stop 직렬화 + running/thread/stop_event 보호.
 *   * 순서: lifecycle -> lock 만 허용. (lock 을 잡은 채 lifecycle 을 잡지 말 것)
 *   * ctx->lock 을 잡은 채로 set_err() 를 호출하지 말 것 (set_err 도 lock 을 잡는다; 뮤텍스는 비재귀).
 *
 *  포트 핸들(ctx->port) 소유권:
 *   * dmx_start 가 열어서 스레드 시작 "전에" 설정한다.
 *   * 스레드 실행 중에는 TX 스레드만 사용/교체(재연결)/NULL 화 한다.
 *   * dmx_stop 은 스레드를 join 한 "뒤에" 읽고 닫는다. (join 이 메모리 가시성을 보장)
 *
 * ============================================================================
 *  v1.1.0 에서 추가된 안전 장치 (요약)
 * ============================================================================
 *  1) TX 종료 가드    : 다음 Break 는 "직전 프레임이 선로를 떠났다고 보수적으로 볼 수 있는 시각" 이후에만 건다
 *                       (WriteFile/write 반환 != UART 송신 완료).
 *  2) Break 간격 가드 : 실제 Break 호출 시각 기준으로 최소 1204 us 간격을 보장 (스케줄링 지터 방어).
 *  3) 링크 감시       : 연속 실패 시 포트를 닫고 백오프 후 재열기 (USB 재열거/케이블 분리 복구).
 *  4) 안전 정지       : dmx_stop_with_blackout().
 *  5) RTS 모드        : dmx_set_rts_mode() 로 OS 무관하게 명시 (이전엔 Windows/Linux 기본 동작이 달랐다).
 *  6) 배너            : 로드 시(로더 락 구간) 출력 -> 최초 dmx_create 시 1회, stderr.
 */

#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#  define _CRT_SECURE_NO_WARNINGS 1   /* getenv 경고 억제 */
#endif

#include "dmx_ft232.h"
#include "hal.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_MSC_VER)
#  include <intrin.h>
#endif

/* ------------------------------------------------------------------------- */
/* 상수                                                                       */
/* ------------------------------------------------------------------------- */

/** 8N2 한 바이트의 전송 시간 [us]: 11 bit (start 1 + data 8 + stop 2) x 4 us/bit @250 kbps. */
#define DMX_BYTE_TIME_US 44u

/** 포트 이름 최대 길이(NUL 포함). "\\.\COM12" 나 "/dev/ttyUSB0" 에 충분. */
#define DMX_PORT_NAME_MAX 128

/** 와이어 프레임 최대 길이: Start Code 1 + 채널 512. */
#define DMX_FRAME_MAX (DMX_MAX_CHANNELS + 1)

/** 이 횟수만큼 "연속" 프레임 송신이 실패하면 포트를 닫고 재연결을 시도한다. */
#define DMX_RECONNECT_THRESHOLD 5u
/** 재연결 백오프 (실패할 때마다 2배, 상한까지). */
#define DMX_RECONNECT_BACKOFF_MIN_US 500000ull
#define DMX_RECONNECT_BACKOFF_MAX_US 2000000ull

/** 가드 대기 1회 상한 [us]. 정상이라면 수 ms 이하이며, 시계 이상 시 스레드가 오래 멈추는 것을 막는다. */
#define DMX_GUARD_MAX_US 10000ull

/** RTS 기본값 (구버전 빌드 옵션 호환). */
#ifndef DMX_HAL_RTS_ENABLE
#  define DMX_HAL_RTS_ENABLE 0
#endif

/* 스레드 로컬 저장소 키워드 (컴파일러별) */
#if defined(_MSC_VER)
#  define DMX_TLS __declspec(thread)
#else
#  define DMX_TLS __thread
#endif

/* ------------------------------------------------------------------------- */
/* 라이선스 표시 (프로세스당 정확히 1회, 최초 dmx_create 시)                       */
/* ------------------------------------------------------------------------- */

/*
 * 설계 노트:
 *  - v1.0 은 라이브러리 "로드 시" (.CRT$XCU / constructor) stdout 에 출력했다. 이는
 *      * DllMain 과 같은 로더 락 구간에서 콘솔/파일 I/O 를 하게 되고 (드물게 교착/지연 위험),
 *      * pythonw / GUI 에서는 stdout 이 유효하지 않으며,
 *      * stdout 을 파싱하는 호스트 프로그램의 출력을 오염시킨다.
 *    그래서 "최초 dmx_create 호출 시 1회, stderr" 로 옮겼다. 환경변수 DMX_NO_BANNER 가 비어 있지 않으면
 *    출력하지 않는다.
 *  - 한 번만 출력되도록 원자적 교환을 쓴다 (컴파일러 내장 함수; OS API 아님).
 */
#define DMX_LICENSE_BANNER \
    "DMXAbstractionLib v" DMX_VERSION_STRING " by AVUX LABORATORY, 2026\n" \
    "Copyright (c) 2026 AVUX LABORATORY.\n" \
    "Developer: Sung Heon Cho\n" \
    "License: GPL-3.0-only\n" \
    "============================================================================\n"
#if defined(_MSC_VER)
static volatile long g_banner_done = 0;
#elif defined(__GNUC__) || defined(__clang__)
static volatile int  g_banner_done = 0;
#else
static int           g_banner_done = 0;   /* 원자성 없음: 드물게 2회 출력될 수 있을 뿐 안전하다 */
#endif

static void dmx_banner_once(void)
{
    const char* off;
    int already;

#if defined(_MSC_VER)
    already = (_InterlockedExchange(&g_banner_done, 1) != 0);
#elif defined(__GNUC__) || defined(__clang__)
    already = (__atomic_exchange_n(&g_banner_done, 1, __ATOMIC_SEQ_CST) != 0);
#else
    already = g_banner_done;
    g_banner_done = 1;
#endif
    if (already) {
        return;
    }
    off = getenv("DMX_NO_BANNER");
    if (off != NULL && off[0] != '\0') {
        return;
    }
    (void)fputs(DMX_LICENSE_BANNER, stderr);
    (void)fflush(stderr);
}

/* ------------------------------------------------------------------------- */
/* 컨텍스트                                                                    */
/* ------------------------------------------------------------------------- */

struct dmx_context {
    /* --- 생성 후 불변 (락 불필요) --- */
    char     port_name[DMX_PORT_NAME_MAX];
    uint16_t channel_count;               /* 1..512 */

    hal_mutex_t* lock;                    /* 데이터 락 (짧게) */
    hal_mutex_t* lifecycle;               /* start/stop 직렬화 */

    /* --- [lock] 으로 보호 --- */
    uint8_t  staging[DMX_FRAME_MAX];      /* 쓰기용 버퍼. [0] = Start Code(0x00) 고정 */
    uint32_t break_us;
    uint32_t mab_us;
    uint32_t frame_interval_us;
    int      paused;
    int      rts_on;                      /* 다음 포트 오픈(시작/재연결)부터 적용 */
    uint64_t frames_tx;                   /* 성공 프레임 */
    uint64_t tx_errors;                   /* 실패 프레임 */
    uint64_t reconnects;                  /* 자동 재연결 성공 횟수 */
    uint64_t last_ok_us;                  /* 마지막 성공 프레임 시각 (hal_now_us), 0 = 없음 */
    int      link_state;                  /* DMX_LINK_* */
    uint32_t period_last_us;              /* 직전 Break 호출 간격, 0 = 없음 */
    uint32_t period_min_us;               /* UINT32_MAX = 없음 */
    uint32_t break_call_last_us;          /* 직전 프레임 Break+MAB 호출 소요, 0 = 없음 */
    char     last_error[DMX_ERRBUF_LEN];

    /* --- [lifecycle] 으로 보호 (+ 위의 포트 소유권 규칙) --- */
    int            running;
    hal_port_t*    port;                  /* start 에서 열고 stop 에서 닫는다. 실행 중에는 TX 스레드 전용. */
    hal_thread_t*  thread;
    hal_event_t*   stop_event;            /* 신호 = "TX 스레드 종료" (manual-reset) */

    /* --- TX 스레드 전용 (락 불필요) --- */
    uint8_t  active[DMX_FRAME_MAX];       /* 와이어로 나가는 스냅샷. [0] = 0x00 */
};

/* ------------------------------------------------------------------------- */
/* 오류 기록                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * ctx == NULL 일 때(생성 실패, NULL 핸들 호출)의 오류 슬롯. 스레드마다 따로 있어
 * errno / GetLastError 처럼 다른 스레드의 오류를 덮어쓰지 않는다.
 */
static DMX_TLS char g_thread_error[DMX_ERRBUF_LEN];

/** printf 형식으로 오류를 기록한다. ctx==NULL 이면 스레드 슬롯, 아니면 ctx 슬롯. (lock 을 잡은 채 호출 금지) */
static void set_err(dmx_context_t* ctx, const char* fmt, ...)
{
    char    tmp[DMX_ERRBUF_LEN];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(tmp, sizeof tmp, fmt, ap);
    va_end(ap);

    if (ctx == NULL) {
        snprintf(g_thread_error, sizeof g_thread_error, "%s", tmp);
    } else {
        hal_mutex_lock(ctx->lock);
        snprintf(ctx->last_error, sizeof ctx->last_error, "%s", tmp);
        hal_mutex_unlock(ctx->lock);
    }
}

/* ------------------------------------------------------------------------- */
/* 타이밍 계산                                                                 */
/* ------------------------------------------------------------------------- */

uint32_t dmx_min_frame_interval_us(uint16_t channel_count, uint32_t break_us, uint32_t mab_us)
{
    uint32_t n = channel_count;
    uint32_t computed;

    if (n == 0u || n > DMX_MAX_CHANNELS) {
        n = DMX_MAX_CHANNELS;             /* 보수적으로 최악의 경우를 가정 */
    }
    /* Break + MAB + (Start Code + N 바이트) x 44 us.
     * 512채널, 120/16 us 기준: 120 + 16 + 513*44 = 22708 us (약 44 Hz 가 이론 최대 속도). */
    computed = break_us + mab_us + (1u + n) * DMX_BYTE_TIME_US;
    /* ANSI E1.11-2008 §8.2: 연속한 두 BREAK 의 시작 하강 에지 사이는 최소 1204 us 이상.
     * 채널 수가 적으면 계산값이 이 바닥보다 작아질 수 있으므로(예: 1ch, 92/12 = 192 us)
     * 규격 최소 간격을 하한으로 강제한다. */
    if (computed < DMX_MIN_BREAK_TO_BREAK_US) {
        return DMX_MIN_BREAK_TO_BREAK_US;
    }
    return computed;
}

const char* dmx_version(void)
{
    return DMX_VERSION_STRING;
}

/* ------------------------------------------------------------------------- */
/* TX (Refresh) 스레드                                                         */
/* ------------------------------------------------------------------------- */

/**
 * Refresh 루프.
 *
 * 한 주기의 순서:
 *   0) (포트가 닫혀 있고 백오프가 지났으면) 재연결 시도
 *   1) [lock] 타이밍/paused/rts 읽기 + staging -> active 스냅샷 [unlock]
 *   2) paused 가 아니면:
 *        a) 가드 대기: max(직전 프레임 종료 예상 시각, 직전 Break 시각 + 1204 us)
 *        b) Break -> MAB -> Start Code + 채널 데이터 write   (락 밖)
 *   3) [lock] 통계/링크 상태 갱신 [unlock]; 실패 시 purge, 연속 실패면 포트 닫고 재연결 대기
 *   4) 절대 시각 기반으로 다음 주기까지 "stop 이벤트 대기" (= 슬립 겸 종료 신호 감시)
 *
 * 주기는 "프레임 시작 ~ 다음 프레임 시작" 이다. 프레임 전송 시간(~23 ms)은 주기에서 차감되므로
 * 25 ms 주기에서 실제 대기 시간은 약 2 ms 이다.
 * 절대 시각(next_us)을 누적하므로 sleep 오차가 쌓여 주기가 늘어지는 drift 가 없다.
 * 프레임이 주기보다 오래 걸리면(Windows 의 Break/MAB 지연 등) 밀린 만큼 연속 송출하지 않고
 * 기준 시각을 "지금"으로 재설정한다 -> 실제 주기 = 프레임 소요 시간.
 */
static void tx_main(void* arg)
{
    dmx_context_t* ctx        = (dmx_context_t*)arg;
    const size_t   frame_len  = (size_t)ctx->channel_count + 1u;     /* Start Code + 채널 */
    const uint64_t frame_wire = (uint64_t)frame_len * DMX_BYTE_TIME_US;
    hal_port_t*    port       = ctx->port;                           /* 시작 시 소유권 이전 */
    uint64_t       next_us    = hal_now_us();                        /* 첫 프레임은 즉시 */
    uint64_t       last_break_us   = 0;      /* 직전 Break 호출 시각 (0 = 없음) */
    uint64_t       wire_end_us     = 0;      /* 직전 프레임이 선로를 떠났다고 볼 수 있는 보수적 시각 */
    unsigned       consecutive_err = 0;
    uint64_t       reopen_at_us    = 0;
    uint64_t       backoff_us      = DMX_RECONNECT_BACKOFF_MIN_US;

    for (;;) {
        uint32_t brk, mab, interval;
        int      paused, rts_on;

        /* 1) 스냅샷 -------------------------------------------------------- */
        hal_mutex_lock(ctx->lock);
        brk      = ctx->break_us;
        mab      = ctx->mab_us;
        interval = ctx->frame_interval_us;
        paused   = ctx->paused;
        rts_on   = ctx->rts_on;
        if (!paused) {
            memcpy(ctx->active, ctx->staging, frame_len);  /* active[0] 은 항상 0x00 */
        }
        hal_mutex_unlock(ctx->lock);

        if (!paused) {
            /* 0) 재연결 ---------------------------------------------------- */
            if (port == NULL && hal_now_us() >= reopen_at_us) {
                char        oerr[DMX_ERRBUF_LEN];
                hal_port_t* np = NULL;

                if (hal_port_open(ctx->port_name, rts_on, &np, oerr, sizeof oerr) == 0) {
                    port      = np;
                    ctx->port = np;
                    consecutive_err = 0;
                    backoff_us      = DMX_RECONNECT_BACKOFF_MIN_US;
                    last_break_us   = 0;                 /* 새 포트: 이전 프레임 이력 폐기 */
                    wire_end_us     = 0;
                    hal_mutex_lock(ctx->lock);
                    ctx->reconnects++;
                    ctx->link_state = DMX_LINK_STARTING;
                    hal_mutex_unlock(ctx->lock);
                } else {
                    set_err(ctx, "reconnect: cannot open '%s': %s", ctx->port_name, oerr);
                    reopen_at_us = hal_now_us() + backoff_us;
                    backoff_us  *= 2u;
                    if (backoff_us > DMX_RECONNECT_BACKOFF_MAX_US) {
                        backoff_us = DMX_RECONNECT_BACKOFF_MAX_US;
                    }
                }
            }

            /* 2) 송출 (락 밖) ---------------------------------------------- */
            if (port != NULL) {
                char     err[DMX_ERRBUF_LEN];
                uint64_t now      = hal_now_us();
                uint64_t earliest = wire_end_us;
                uint64_t t_break, t_after_break, prev_break;
                int      rc;

                err[0] = '\0';

                /* 2a) 가드: (i) 직전 프레임의 마지막 비트가 나간 뒤 (ii) Break 간격 >= 1204 us */
                if (last_break_us != 0 &&
                    last_break_us + DMX_MIN_BREAK_TO_BREAK_US > earliest) {
                    earliest = last_break_us + DMX_MIN_BREAK_TO_BREAK_US;
                }
                if (earliest > now) {
                    uint64_t d = earliest - now;
                    if (d > DMX_GUARD_MAX_US) {
                        d = DMX_GUARD_MAX_US;
                    }
                    hal_delay_us((uint32_t)d);
                }

                /* 2b) Break -> MAB -> 데이터 */
                prev_break    = last_break_us;
                t_break       = hal_now_us();
                last_break_us = t_break;               /* 실패해도 보수적으로 기록 */
                rc            = hal_port_send_break(port, brk, mab, err, sizeof err);
                t_after_break = hal_now_us();
                if (rc == 0) {
                    uint64_t t_w0 = hal_now_us();
                    uint64_t t_w1;
                    rc   = hal_port_write(port, ctx->active, frame_len, err, sizeof err);
                    t_w1 = hal_now_us();
                    wire_end_us = t_w0 + frame_wire + hal_tx_margin_us();
                    if (wire_end_us < t_w1) {
                        wire_end_us = t_w1;
                    }
                }

                /* 3) 통계/링크 -------------------------------------------- */
                hal_mutex_lock(ctx->lock);
                if (prev_break != 0) {
                    uint64_t p = t_break - prev_break;
                    uint32_t p32 = (p > 0xFFFFFFFFull) ? 0xFFFFFFFFu : (uint32_t)p;
                    ctx->period_last_us = p32;
                    if (p32 < ctx->period_min_us) {
                        ctx->period_min_us = p32;
                    }
                }
                {
                    uint64_t bc = t_after_break - t_break;
                    ctx->break_call_last_us = (bc > 0xFFFFFFFFull) ? 0xFFFFFFFFu : (uint32_t)bc;
                }
                if (rc == 0) {
                    ctx->frames_tx++;
                    ctx->last_ok_us = hal_now_us();
                    ctx->link_state = DMX_LINK_OK;
                } else {
                    ctx->tx_errors++;
                    ctx->link_state = DMX_LINK_ERROR;
                    snprintf(ctx->last_error, sizeof ctx->last_error, "%s", err);
                }
                hal_mutex_unlock(ctx->lock);

                if (rc == 0) {
                    consecutive_err = 0;
                } else {
                    /* 중간에 끊긴 바이트가 다음 프레임에 섞이지 않도록 큐를 비우고 Break 도 해제한다. */
                    hal_port_purge_tx(port);
                    consecutive_err++;
                    if (consecutive_err >= DMX_RECONNECT_THRESHOLD) {
                        hal_port_close(port);
                        port      = NULL;
                        ctx->port = NULL;
                        reopen_at_us = hal_now_us() + backoff_us;
                        hal_mutex_lock(ctx->lock);
                        ctx->link_state = DMX_LINK_RECONNECTING;
                        hal_mutex_unlock(ctx->lock);
                    }
                }
            }
        }

        /* 4) 다음 주기까지 대기 -------------------------------------------- */
        next_us += interval;
        {
            uint64_t now_us  = hal_now_us();
            uint64_t wait_us = 0;
            if (next_us > now_us) {
                wait_us = next_us - now_us;
            } else {
                /* 이번 프레임이 주기보다 오래 걸렸거나 스케줄링 지연.
                 * 밀린 만큼 연속 송출(burst)하지 않고 기준 시각을 "지금"으로 재설정한다. */
                next_us = now_us;
            }
            if (hal_event_wait(ctx->stop_event, wait_us)) {
                break;                      /* dmx_stop() 이 깨웠다 */
            }
        }
    }
}

/* ------------------------------------------------------------------------- */
/* 수명 관리                                                                   */
/* ------------------------------------------------------------------------- */

/** 부분적으로 만들어진 컨텍스트도 안전하게 해제한다 (hal_*_destroy 는 NULL 허용). */
static void ctx_free(dmx_context_t* ctx)
{
    hal_event_destroy(ctx->stop_event);
    hal_mutex_destroy(ctx->lifecycle);
    hal_mutex_destroy(ctx->lock);
    free(ctx);
}

dmx_context_t* dmx_create(const char* port_name, uint16_t channel_count)
{
    dmx_context_t* ctx;

    dmx_banner_once();

    if (port_name == NULL || port_name[0] == '\0') {
        set_err(NULL, "dmx_create: port_name is NULL or empty");
        return NULL;
    }
    if (strlen(port_name) >= DMX_PORT_NAME_MAX) {
        set_err(NULL, "dmx_create: port_name is too long (max %d chars)", DMX_PORT_NAME_MAX - 1);
        return NULL;
    }
    if (channel_count == 0u || channel_count > DMX_MAX_CHANNELS) {
        set_err(NULL, "dmx_create: channel_count %u out of range 1..%d",
                (unsigned)channel_count, DMX_MAX_CHANNELS);
        return NULL;
    }

    ctx = (dmx_context_t*)calloc(1, sizeof *ctx);   /* calloc: staging/active/통계 모두 0 */
    if (ctx == NULL) {
        set_err(NULL, "dmx_create: out of memory");
        return NULL;
    }

    snprintf(ctx->port_name, sizeof ctx->port_name, "%s", port_name);
    ctx->channel_count      = channel_count;
    ctx->break_us           = DMX_DEFAULT_BREAK_US;
    ctx->mab_us             = DMX_DEFAULT_MAB_US;
    ctx->frame_interval_us  = DMX_DEFAULT_FRAME_INTERVAL_US;
    ctx->paused             = 0;
    ctx->rts_on             = DMX_HAL_RTS_ENABLE ? DMX_RTS_ON : DMX_RTS_OFF;
    ctx->link_state         = DMX_LINK_STOPPED;
    ctx->period_min_us      = 0xFFFFFFFFu;
    /* staging[0] / active[0] == 0x00 (Start Code) 는 calloc 으로 이미 보장됨. */

    ctx->lock       = hal_mutex_create();
    ctx->lifecycle  = hal_mutex_create();
    ctx->stop_event = hal_event_create();
    if (ctx->lock == NULL || ctx->lifecycle == NULL || ctx->stop_event == NULL) {
        set_err(NULL, "dmx_create: failed to create synchronization objects");
        ctx_free(ctx);
        return NULL;
    }
    return ctx;
}

void dmx_destroy(dmx_context_t* ctx)
{
    if (ctx == NULL) {
        return;                              /* 명세: NULL 이면 안전하게 리턴 */
    }
    (void)dmx_stop(ctx);                     /* 실행 중이 아니면 NOT_RUNNING 이 나오지만 무시 */
    ctx_free(ctx);
}

int dmx_start(dmx_context_t* ctx)
{
    char          err[DMX_ERRBUF_LEN];
    hal_port_t*   port = NULL;
    hal_thread_t* thr  = NULL;
    int           rts_on;

    if (ctx == NULL) {
        set_err(NULL, "dmx_start: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lifecycle);

    if (ctx->running) {                      /* 멱등: 이미 실행 중이면 성공 */
        hal_mutex_unlock(ctx->lifecycle);
        return DMX_OK;
    }

    hal_mutex_lock(ctx->lock);
    rts_on = ctx->rts_on;
    hal_mutex_unlock(ctx->lock);

    /* 포트는 "호출 스레드"에서 연다 -> 실패를 호출자에게 동기적으로 알릴 수 있다. */
    if (hal_port_open(ctx->port_name, rts_on, &port, err, sizeof err) != 0) {
        set_err(ctx, "dmx_start: cannot open '%s': %s", ctx->port_name, err);
        hal_mutex_unlock(ctx->lifecycle);
        return DMX_ERR_PORT_OPEN;
    }

    hal_event_reset(ctx->stop_event);        /* 이전 stop 의 신호 상태 제거 */
    ctx->port = port;                        /* 스레드 시작 "전"에 설정 (스레드가 읽는다) */

    /* 스레드가 통계를 갱신하기 "전에" 초기화한다. */
    hal_mutex_lock(ctx->lock);
    ctx->link_state         = DMX_LINK_STARTING;
    ctx->last_ok_us         = 0;
    ctx->period_last_us     = 0;
    ctx->period_min_us      = 0xFFFFFFFFu;
    ctx->break_call_last_us = 0;
    hal_mutex_unlock(ctx->lock);

    thr = hal_thread_start(tx_main, ctx, err, sizeof err);
    if (thr == NULL) {
        hal_port_close(port);
        ctx->port = NULL;
        hal_mutex_lock(ctx->lock);
        ctx->link_state = DMX_LINK_STOPPED;
        hal_mutex_unlock(ctx->lock);
        set_err(ctx, "dmx_start: cannot start TX thread: %s", err);
        hal_mutex_unlock(ctx->lifecycle);
        return DMX_ERR_THREAD;
    }

    ctx->thread  = thr;
    ctx->running = 1;
    hal_mutex_unlock(ctx->lifecycle);
    return DMX_OK;
}

int dmx_stop(dmx_context_t* ctx)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_stop: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lifecycle);

    if (!ctx->running) {
        hal_mutex_unlock(ctx->lifecycle);
        set_err(ctx, "dmx_stop: not running");
        return DMX_ERR_NOT_RUNNING;
    }

    /* 순서가 중요: (1) 종료 신호 -> (2) join -> (3) 그 다음에야 포트 닫기.
     * TX 스레드가 포트를 쓰는 도중에 닫으면 안 된다. (재연결 중이면 ctx->port 는 NULL 일 수 있다) */
    hal_event_set(ctx->stop_event);
    hal_thread_join(ctx->thread);
    ctx->thread = NULL;

    hal_port_close(ctx->port);               /* NULL 허용. 닫으면 라인은 유휴(Mark/HIGH) 로 돌아간다 */
    ctx->port    = NULL;
    ctx->running = 0;

    hal_mutex_lock(ctx->lock);
    ctx->link_state = DMX_LINK_STOPPED;
    hal_mutex_unlock(ctx->lock);

    hal_mutex_unlock(ctx->lifecycle);
    return DMX_OK;
}

int dmx_stop_with_blackout(dmx_context_t* ctx, unsigned int frames)
{
    int      running, ok = 1, rc;
    uint64_t base, target, deadline;
    uint32_t interval;

    if (ctx == NULL) {
        set_err(NULL, "dmx_stop_with_blackout: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    if (frames == 0u) {
        return dmx_stop(ctx);
    }
    if (frames > DMX_MAX_STOP_BLACKOUT_FRAMES) {
        set_err(ctx, "dmx_stop_with_blackout: frames %u exceeds %u",
                frames, DMX_MAX_STOP_BLACKOUT_FRAMES);
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lifecycle);
    running = ctx->running;
    hal_mutex_unlock(ctx->lifecycle);
    if (!running) {
        set_err(ctx, "dmx_stop_with_blackout: not running");
        return DMX_ERR_NOT_RUNNING;
    }

    /* 값을 0 으로 만들고 (필요하면 일시정지 해제), 그 시점의 성공 프레임 수를 기준으로 삼는다. */
    hal_mutex_lock(ctx->lock);
    memset(&ctx->staging[1], 0, ctx->channel_count);
    ctx->paused = 0;
    base        = ctx->frames_tx;
    interval    = ctx->frame_interval_us;
    hal_mutex_unlock(ctx->lock);

    /* base 이후 "처음 완료되는" 프레임은 스냅샷이 blackout 이전일 수 있으므로 frames + 1 개를 기다린다. */
    target   = base + (uint64_t)frames + 1u;
    deadline = hal_now_us() + ((uint64_t)frames + 2u) * ((uint64_t)interval + 50000ull) + 1000000ull;

    for (;;) {
        uint64_t cur;
        hal_mutex_lock(ctx->lock);
        cur = ctx->frames_tx;
        hal_mutex_unlock(ctx->lock);
        if (cur >= target) {
            break;
        }
        if (hal_now_us() > deadline) {
            ok = 0;
            break;
        }
        /* stop_event 는 실행 중에는 비신호이므로 5 ms 슬립으로 동작한다.
         * 다른 스레드가 동시에 dmx_stop 을 호출해 신호되면 즉시 빠져나온다. */
        if (hal_event_wait(ctx->stop_event, 5000u)) {
            break;
        }
    }

    rc = dmx_stop(ctx);
    if (rc == DMX_ERR_NOT_RUNNING) {
        return DMX_OK;                       /* 동시에 다른 스레드가 이미 정지시킴 */
    }
    if (rc == DMX_OK && !ok) {
        set_err(ctx, "dmx_stop_with_blackout: blackout frames were not confirmed before timeout "
                     "(link problem?); stopped anyway");
        return DMX_ERR_IO;
    }
    return rc;
}

/* ------------------------------------------------------------------------- */
/* 설정                                                                       */
/* ------------------------------------------------------------------------- */

int dmx_set_timing(dmx_context_t* ctx, uint32_t break_us, uint32_t mab_us, uint32_t frame_interval_us)
{
    uint32_t min_interval;

    if (ctx == NULL) {
        set_err(NULL, "dmx_set_timing: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    if (break_us < DMX_MIN_BREAK_US || break_us > DMX_MAX_BREAK_MAB_US) {
        set_err(ctx, "dmx_set_timing: break_us %lu out of range %u..%u",
                (unsigned long)break_us, DMX_MIN_BREAK_US, DMX_MAX_BREAK_MAB_US);
        return DMX_ERR_INVALID_ARG;
    }
    if (mab_us < DMX_MIN_MAB_US || mab_us > DMX_MAX_BREAK_MAB_US) {
        set_err(ctx, "dmx_set_timing: mab_us %lu out of range %u..%u",
                (unsigned long)mab_us, DMX_MIN_MAB_US, DMX_MAX_BREAK_MAB_US);
        return DMX_ERR_INVALID_ARG;
    }

    /* channel_count 는 생성 후 불변이므로 락 없이 읽어도 된다. */
    min_interval = dmx_min_frame_interval_us(ctx->channel_count, break_us, mab_us);
    if (frame_interval_us < min_interval || frame_interval_us > DMX_MAX_FRAME_INTERVAL_US) {
        set_err(ctx, "dmx_set_timing: frame_interval_us %lu out of range %lu..%u "
                     "(min = break + mab + (1+%u channels)*44us)",
                (unsigned long)frame_interval_us, (unsigned long)min_interval,
                DMX_MAX_FRAME_INTERVAL_US, (unsigned)ctx->channel_count);
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lock);                /* 세 값을 "한 번에" 바꾼다 (TX 가 섞어 읽지 않도록) */
    ctx->break_us          = break_us;
    ctx->mab_us            = mab_us;
    ctx->frame_interval_us = frame_interval_us;
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_set_paused(dmx_context_t* ctx, int paused)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_set_paused: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    hal_mutex_lock(ctx->lock);
    ctx->paused = (paused != 0);
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_set_rts_mode(dmx_context_t* ctx, int mode)
{
    int running;

    if (ctx == NULL) {
        set_err(NULL, "dmx_set_rts_mode: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    if (mode != DMX_RTS_OFF && mode != DMX_RTS_ON) {
        set_err(ctx, "dmx_set_rts_mode: invalid mode %d (use DMX_RTS_OFF=0 or DMX_RTS_ON=1)", mode);
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lifecycle);          /* start/stop 과 직렬화 */
    running = ctx->running;
    if (!running) {
        hal_mutex_lock(ctx->lock);
        ctx->rts_on = (mode == DMX_RTS_ON);
        hal_mutex_unlock(ctx->lock);
    }
    hal_mutex_unlock(ctx->lifecycle);

    if (running) {
        set_err(ctx, "dmx_set_rts_mode: cannot change while running (stop first)");
        return DMX_ERR_INVALID_ARG;
    }
    return DMX_OK;
}

/* ------------------------------------------------------------------------- */
/* 채널 데이터                                                                 */
/* ------------------------------------------------------------------------- */

int dmx_set_channel(dmx_context_t* ctx, uint16_t ch_1_based, uint8_t value)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_set_channel: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    if (ch_1_based < 1u || ch_1_based > ctx->channel_count) {
        set_err(ctx, "dmx_set_channel: channel %u out of range 1..%u",
                (unsigned)ch_1_based, (unsigned)ctx->channel_count);
        return DMX_ERR_INVALID_ARG;
    }
    hal_mutex_lock(ctx->lock);
    ctx->staging[ch_1_based] = value;         /* 1-based 번호가 곧 인덱스 (index 0 = Start Code) */
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_set_channels(dmx_context_t* ctx, uint16_t start_ch_1_based, const uint8_t* values, size_t count)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_set_channels: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    if (values == NULL || count == 0u) {
        set_err(ctx, "dmx_set_channels: values is NULL or count is 0");
        return DMX_ERR_INVALID_ARG;
    }
    if (start_ch_1_based < 1u) {
        set_err(ctx, "dmx_set_channels: start channel must be >= 1");
        return DMX_ERR_INVALID_ARG;
    }
    /* 명세의 (start - 1 + count) > channel_count 검사를 "덧셈 없이" 한다.
     * count 가 SIZE_MAX 근처일 때 덧셈이 wrap-around 되어 검사를 통과하는 것을 막기 위함. */
    if (count > ctx->channel_count ||
        (size_t)(start_ch_1_based - 1u) > (size_t)ctx->channel_count - count) {
        set_err(ctx, "dmx_set_channels: range %u..+%lu exceeds channel_count %u",
                (unsigned)start_ch_1_based, (unsigned long)count, (unsigned)ctx->channel_count);
        return DMX_ERR_INVALID_ARG;
    }

    hal_mutex_lock(ctx->lock);                /* 하나의 락 구간 = TX 스냅샷이 반쪽만 보지 않는다 */
    memcpy(&ctx->staging[start_ch_1_based], values, count);
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_blackout(dmx_context_t* ctx)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_blackout: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    hal_mutex_lock(ctx->lock);
    memset(&ctx->staging[1], 0, ctx->channel_count);   /* [0] Start Code 는 건드리지 않는다 */
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

/* ------------------------------------------------------------------------- */
/* 진단                                                                       */
/* ------------------------------------------------------------------------- */

int dmx_get_stats(dmx_context_t* ctx, uint64_t* out_frames_tx, uint64_t* out_tx_errors)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_get_stats: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    hal_mutex_lock(ctx->lock);                /* 64비트 카운터의 torn read 를 막기 위해 락 사용 */
    if (out_frames_tx != NULL) *out_frames_tx = ctx->frames_tx;
    if (out_tx_errors != NULL) *out_tx_errors = ctx->tx_errors;
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_get_link_status(dmx_context_t* ctx, int* out_state, uint64_t* out_reconnects,
                        uint64_t* out_ms_since_ok)
{
    uint64_t now;

    if (ctx == NULL) {
        set_err(NULL, "dmx_get_link_status: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    now = hal_now_us();
    hal_mutex_lock(ctx->lock);
    if (out_state != NULL)      *out_state      = ctx->link_state;
    if (out_reconnects != NULL) *out_reconnects = ctx->reconnects;
    if (out_ms_since_ok != NULL) {
        if (ctx->last_ok_us == 0u) {
            *out_ms_since_ok = UINT64_MAX;
        } else {
            *out_ms_since_ok = (now > ctx->last_ok_us) ? (now - ctx->last_ok_us) / 1000u : 0u;
        }
    }
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

int dmx_get_timing_stats(dmx_context_t* ctx, uint32_t* out_last_period_us,
                         uint32_t* out_min_period_us, uint32_t* out_last_break_call_us)
{
    if (ctx == NULL) {
        set_err(NULL, "dmx_get_timing_stats: ctx is NULL");
        return DMX_ERR_INVALID_ARG;
    }
    hal_mutex_lock(ctx->lock);
    if (out_last_period_us != NULL)     *out_last_period_us     = ctx->period_last_us;
    if (out_min_period_us != NULL)      *out_min_period_us      = ctx->period_min_us;
    if (out_last_break_call_us != NULL) *out_last_break_call_us = ctx->break_call_last_us;
    hal_mutex_unlock(ctx->lock);
    return DMX_OK;
}

size_t dmx_last_error(dmx_context_t* ctx, char* out_buf, size_t buf_len)
{
    char   tmp[DMX_ERRBUF_LEN];
    size_t n, copy;

    if (ctx == NULL) {
        snprintf(tmp, sizeof tmp, "%s", g_thread_error);
    } else {
        hal_mutex_lock(ctx->lock);
        snprintf(tmp, sizeof tmp, "%s", ctx->last_error);
        hal_mutex_unlock(ctx->lock);
    }
    n = strlen(tmp);

    if (out_buf == NULL || buf_len == 0u) {
        return n + 1u;                        /* 크기 조회 모드: NUL 포함 필요 길이 */
    }
    copy = (n < buf_len - 1u) ? n : (buf_len - 1u);
    memcpy(out_buf, tmp, copy);
    out_buf[copy] = '\0';
    return copy;
}
