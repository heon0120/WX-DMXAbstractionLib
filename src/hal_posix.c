/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file    hal_posix.c
 * @brief   Platform HAL (Linux): termios2 임의 보레이트, TIOCSBRK, pthread, CLOCK_MONOTONIC.
 *
 * 메모:
 *  - 250000 bps 는 표준 termios 보레이트 상수(Bxxxx)에 없다 -> termios2 + BOTHER 로 지정한다.
 *    ftdi_sio 드라이버는 3 MHz/12 = 250000 을 정확히 만들 수 있다.
 *  - <termios.h> 와 <asm/termbits.h> 는 동시에 include 하면 struct 재정의 충돌이 나므로
 *    termios.h 를 쓰지 않는다 (tcdrain 대신 ioctl(TCSBRK,1) 사용).
 *  - 사용자가 /dev/ttyUSB* 를 열려면 dialout 그룹 권한이 필요하다.
 *  - Linux 에서도 TIOCSBRK/TIOCCBRK 는 USB 전송이라 Break/MAB 가 ~수백 us~ms 로 늘어날 수 있다
 *    (hal_win32.c 상단 설명과 동일한 제약). 요청값보다 짧아지지는 않는다.
 *
 * v1.1.0 변경점:
 *  - 포트를 O_NONBLOCK 으로 열고 쓰기는 poll(200 ms) 타임아웃을 둔다
 *    (장치가 멈춰도 dmx_stop 이 영원히 블록되지 않도록. 이전엔 블로킹 write/tcdrain 이라 무한 대기 가능).
 *  - 송신 완료 확인은 TIOCSERGETLSR(TEMT) 폴링을 우선 사용하고, 미지원이면 TCSBRK(tcdrain) 로 폴백.
 *  - close() 전에 미전송 큐를 버린다 (tty close 는 기본 closing_wait(최대 30 s) 동안 drain 을 기다릴 수 있다).
 *  - RTS/DTR 을 명시적으로 설정 (Windows 와 동일 동작; 이전엔 Linux 가 open 시 RTS=HIGH 였다).
 *  - 실제 적용된 보레이트 + 8N2 검증, Break 해제 재시도, strerror_r(스레드 안전) 사용.
 *  - 환경변수 DMX_RT_PRIORITY=N 이면 TX 스레드를 SCHED_FIFO(N) 으로 시도 (권한 없으면 조용히 일반 스케줄링).
 */

#ifndef _GNU_SOURCE
#  define _GNU_SOURCE
#endif

#include "hal.h"

#if !defined(__linux__)
#  error "hal_posix.c currently supports Linux only (needs termios2/BOTHER)."
#endif

#include <asm/termbits.h>       /* struct termios2, TCGETS2, TCSETS2, BOTHER (termios.h 와 같이 쓰지 말 것) */
#include <errno.h>
#include <fcntl.h>
#include <linux/serial.h>       /* struct serial_struct, ASYNC_LOW_LATENCY */
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define DMX_BAUD 250000

/** poll/쓰기 개별 타임아웃 [ms] (Windows 의 WriteTotalTimeout 과 동일). */
#define DMX_WRITE_TIMEOUT_MS 200
/** hal_port_write 전체 상한 [us]. */
#define DMX_WRITE_TOTAL_LIMIT_US 1000000ull
/** TEMT 폴링 상한 [ms]. FTDI 상태 패킷이 latency timer(1 ms 로 낮춘 상태)마다 갱신되므로 넉넉히. */
#define DMX_DRAIN_TIMEOUT_MS 100
/** Break 해제 재시도 횟수. */
#define DMX_BREAK_RELEASE_RETRIES 5
/** write/drain 반환 후 여유 [us]. TEMT 를 확인했거나 tcdrain 이 반환했으므로 작게. */
#define DMX_POSIX_TX_MARGIN_US 300u

/* 일부 libc/헤더 조합에서 누락될 수 있는 ioctl 상수의 안전망 (리눅스 일반 아키텍처 값). */
#ifndef TIOCSERGETLSR
#  define TIOCSERGETLSR 0x5459
#endif
#ifndef TIOCSER_TEMT
#  define TIOCSER_TEMT 0x01
#endif
#ifndef TIOCMBIS
#  define TIOCMBIS 0x5416
#endif
#ifndef TIOCMBIC
#  define TIOCMBIC 0x5417
#endif
#ifndef TIOCM_DTR
#  define TIOCM_DTR 0x002
#endif
#ifndef TIOCM_RTS
#  define TIOCM_RTS 0x004
#endif

static void set_errno_error(char* err, size_t err_len, const char* api, int code)
{
    if (err != NULL && err_len > 0) {
        char        buf[96];
        const char* s;
        buf[0] = '\0';
        s = strerror_r(code, buf, sizeof buf);       /* _GNU_SOURCE: char* 를 반환하는 GNU 버전 (스레드 안전) */
        snprintf(err, err_len, "%s failed (errno=%d): %s", api, code, s != NULL ? s : "?");
    }
}

static void set_text_error(char* err, size_t err_len, const char* text)
{
    if (err != NULL && err_len > 0) {
        snprintf(err, err_len, "%s", text);
    }
}

/* ------------------------------------------------------------------------- */
/* 시간                                                                       */
/* ------------------------------------------------------------------------- */

uint64_t hal_now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull;
}

void hal_delay_us(uint32_t us)
{
    const uint64_t target = hal_now_us() + us;
    for (;;) {
        uint64_t now = hal_now_us();
        if (now >= target) {
            break;
        }
        if (target - now > 2000u) {
            struct timespec ts;                       /* 긴 구간: 커널 sleep (목표 1.5 ms 전까지만) */
            uint64_t sleep_us = target - now - 1500u;
            ts.tv_sec  = (time_t)(sleep_us / 1000000u);
            ts.tv_nsec = (long)((sleep_us % 1000000u) * 1000u);
            nanosleep(&ts, NULL);
        } else {
            sched_yield();                            /* 마지막 2 ms 이하: 스핀 */
        }
    }
}

/** 짧은 커널 슬립 (폴링 루프용. 스핀하지 않는다). */
static void sleep_short_us(uint32_t us)
{
    struct timespec ts;
    ts.tv_sec  = 0;
    ts.tv_nsec = (long)us * 1000L;
    nanosleep(&ts, NULL);
}

uint32_t hal_tx_margin_us(void)
{
    return DMX_POSIX_TX_MARGIN_US;
}

/* ------------------------------------------------------------------------- */
/* 시리얼 포트                                                                 */
/* ------------------------------------------------------------------------- */

struct hal_port {
    int fd;
};

int hal_port_open(const char* port_name, int rts_on, hal_port_t** out_port, char* err, size_t err_len)
{
    struct termios2      t;
    struct serial_struct ss;
    hal_port_t*          p;
    int                  fd;
    int                  bits;

    *out_port = NULL;

    /* O_NONBLOCK: (1) 캐리어(DCD) 대기로 open 이 블록되지 않게, (2) 쓰기를 poll 타임아웃으로 제어하기 위해. */
    fd = open(port_name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        set_errno_error(err, err_len, "open", errno);
        return -1;
    }
    (void)ioctl(fd, TIOCEXCL);                 /* 독점 (Windows 의 공유모드 0 에 대응). 실패 무시 */

    if (ioctl(fd, TCGETS2, &t) < 0) {
        set_errno_error(err, err_len, "ioctl(TCGETS2)", errno);   /* 일반 파일/비 tty 이면 ENOTTY */
        close(fd);
        return -1;
    }

    /* raw 모드: 입력/출력/로컬 처리 전부 끔 (0x0D/0x0A 변환, 에코 등이 DMX 데이터를 망치지 않도록) */
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_lflag = 0;
    t.c_cflag &= ~(unsigned)(CBAUD | CIBAUD | CSIZE | PARENB | PARODD | CRTSCTS);
    t.c_cflag |= BOTHER | CS8 | CSTOPB | CREAD | CLOCAL;     /* 8 data, no parity, 2 stop(CSTOPB), 흐름제어 없음 */
    t.c_ispeed = DMX_BAUD;
    t.c_ospeed = DMX_BAUD;
    t.c_cc[VMIN]  = 0;
    t.c_cc[VTIME] = 0;

    if (ioctl(fd, TCSETS2, &t) < 0) {
        set_errno_error(err, err_len, "ioctl(TCSETS2, 250000 8N2)", errno);
        close(fd);
        return -1;
    }

    /* 드라이버가 보레이트/프레임 형식을 다른 값으로 "조용히" 바꾸지 않았는지 확인 (±1%, 8N2) */
    if (ioctl(fd, TCGETS2, &t) == 0) {
        long diff = (long)t.c_ospeed - DMX_BAUD;
        if (diff < 0) diff = -diff;
        if (diff > DMX_BAUD / 100) {
            char msg[96];
            snprintf(msg, sizeof msg, "driver set baud to %lu instead of %d", (unsigned long)t.c_ospeed, DMX_BAUD);
            set_text_error(err, err_len, msg);
            close(fd);
            return -1;
        }
        if ((t.c_cflag & CSIZE) != CS8 || (t.c_cflag & PARENB) != 0 || (t.c_cflag & CSTOPB) == 0) {
            set_text_error(err, err_len, "driver did not apply 8N2 frame format");
            close(fd);
            return -1;
        }
    }

    /* DTR = LOW, RTS = 요청값. (open 직후 Linux 는 보통 둘 다 HIGH 이므로 명시적으로 맞춘다.
     * Windows HAL 과 동일한 상태가 되게 하기 위함. 일부 드라이버에서 실패해도 무시.) */
    bits = TIOCM_DTR;
    (void)ioctl(fd, TIOCMBIC, &bits);
    bits = TIOCM_RTS;
    (void)ioctl(fd, rts_on ? TIOCMBIS : TIOCMBIC, &bits);

    /* FTDI latency timer 를 1 ms 로 (best-effort). Windows 의 Latency Timer 설정에 해당. */
    if (ioctl(fd, TIOCGSERIAL, &ss) == 0) {
        ss.flags |= ASYNC_LOW_LATENCY;
        (void)ioctl(fd, TIOCSSERIAL, &ss);
    }

    (void)ioctl(fd, TIOCCBRK);                 /* 남아 있는 Break 해제 */
    (void)ioctl(fd, TCFLSH, TCIOFLUSH);        /* 송수신 큐 비우기 */

    p = (hal_port_t*)malloc(sizeof *p);
    if (p == NULL) {
        set_text_error(err, err_len, "out of memory");
        close(fd);
        return -1;
    }
    p->fd = fd;
    *out_port = p;
    return 0;
}

void hal_port_close(hal_port_t* port)
{
    if (port == NULL) {
        return;
    }
    (void)ioctl(port->fd, TIOCCBRK);
    (void)ioctl(port->fd, TCFLSH, TCOFLUSH);   /* 미전송 데이터 버림: close() 가 closing_wait 동안 막히지 않도록 */
    close(port->fd);
    free(port);
}

int hal_port_send_break(hal_port_t* port, uint32_t break_us, uint32_t mab_us, char* err, size_t err_len)
{
    int code, i;

    if (ioctl(port->fd, TIOCSBRK) < 0) {       /* 라인 LOW */
        set_errno_error(err, err_len, "ioctl(TIOCSBRK)", errno);
        return -1;
    }
    hal_delay_us(break_us);
    if (ioctl(port->fd, TIOCCBRK) == 0) {      /* 라인 HIGH */
        hal_delay_us(mab_us);
        return 0;
    }

    /* 해제 실패: 라인이 LOW 로 고착될 수 있으므로 재시도한다. */
    code = errno;
    for (i = 0; i < DMX_BREAK_RELEASE_RETRIES; i++) {
        hal_delay_us(200);
        if (ioctl(port->fd, TIOCCBRK) == 0) {
            /* 해제는 됐지만 MAB 를 보장할 수 없으므로 이번 프레임은 실패(데이터 미전송). */
            char api[96];
            snprintf(api, sizeof api, "ioctl(TIOCCBRK) (released on retry %d, frame dropped)", i + 1);
            set_errno_error(err, err_len, api, code);
            return -1;
        }
    }
    set_errno_error(err, err_len, "ioctl(TIOCCBRK) (line may be stuck LOW)", code);
    return -1;
}

/**
 * TEMT(송신 시프트 레지스터까지 비었음) 가 될 때까지 폴링한다.
 * @return 1 = 비었음, 0 = 타임아웃, -1 = TIOCSERGETLSR 미지원
 */
static int wait_tx_empty(int fd, uint32_t timeout_ms)
{
    const uint64_t deadline = hal_now_us() + (uint64_t)timeout_ms * 1000u;
    for (;;) {
        int lsr = 0;
        if (ioctl(fd, TIOCSERGETLSR, &lsr) < 0) {
            return -1;
        }
        if (lsr & TIOCSER_TEMT) {
            return 1;
        }
        if (hal_now_us() >= deadline) {
            return 0;
        }
        sleep_short_us(200);
    }
}

int hal_port_write(hal_port_t* port, const uint8_t* data, size_t len, char* err, size_t err_len)
{
    size_t   done = 0;
    uint64_t t0   = hal_now_us();
    int      r;

    while (done < len) {
        ssize_t n = write(port->fd, data + done, len - done);
        if (n > 0) {
            done += (size_t)n;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n == 0 || (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))) {
            /* 드라이버 버퍼가 가득 참(정상: 513 바이트 > 버퍼) -> 쓰기 가능해질 때까지 대기 (타임아웃 있음) */
            struct pollfd pfd;
            int           pr;
            pfd.fd      = port->fd;
            pfd.events  = POLLOUT;
            pfd.revents = 0;
            pr = poll(&pfd, 1, DMX_WRITE_TIMEOUT_MS);
            if (pr == 0) {
                set_text_error(err, err_len, "write timed out (device not draining)");
                return -1;
            }
            if (pr < 0 && errno != EINTR) {
                set_errno_error(err, err_len, "poll", errno);
                return -1;
            }
            if (pr > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                set_text_error(err, err_len, "write failed: device error/hangup (removed?)");
                return -1;
            }
        } else {
            set_errno_error(err, err_len, "write", errno);
            return -1;
        }
        if (done < len && hal_now_us() - t0 > DMX_WRITE_TOTAL_LIMIT_US) {
            set_text_error(err, err_len, "write exceeded 1 s total (device draining too slowly)");
            return -1;
        }
    }

    /* 송신 완료 대기: TEMT 폴링 (정확) -> 미지원이면 tcdrain 동등 호출(TCSBRK,1)로 폴백.
     * TEMT 타임아웃은 오류로 보지 않는다 (코어의 시간 기반 가드 + hal_tx_margin_us 가 보강). */
    r = wait_tx_empty(port->fd, DMX_DRAIN_TIMEOUT_MS);
    if (r < 0) {
        (void)ioctl(port->fd, TCSBRK, 1);
    }
    return 0;
}

void hal_port_purge_tx(hal_port_t* port)
{
    if (port != NULL) {
        (void)ioctl(port->fd, TCFLSH, TCOFLUSH);
        (void)ioctl(port->fd, TIOCCBRK);
    }
}

/* ------------------------------------------------------------------------- */
/* 동기화 / 스레드                                                              */
/* ------------------------------------------------------------------------- */

struct hal_mutex  { pthread_mutex_t m; };
struct hal_event  { pthread_mutex_t m; pthread_cond_t c; int signaled; };
struct hal_thread { pthread_t t; hal_thread_fn fn; void* arg; };

hal_mutex_t* hal_mutex_create(void)
{
    hal_mutex_t* m = (hal_mutex_t*)malloc(sizeof *m);
    if (m != NULL && pthread_mutex_init(&m->m, NULL) != 0) {
        free(m);
        return NULL;
    }
    return m;
}

void hal_mutex_destroy(hal_mutex_t* m)
{
    if (m != NULL) {
        pthread_mutex_destroy(&m->m);
        free(m);
    }
}

void hal_mutex_lock(hal_mutex_t* m)   { pthread_mutex_lock(&m->m); }
void hal_mutex_unlock(hal_mutex_t* m) { pthread_mutex_unlock(&m->m); }

hal_event_t* hal_event_create(void)
{
    hal_event_t*       e = (hal_event_t*)malloc(sizeof *e);
    pthread_condattr_t ca;

    if (e == NULL) {
        return NULL;
    }
    if (pthread_mutex_init(&e->m, NULL) != 0) {
        free(e);
        return NULL;
    }
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);   /* 벽시계 변경(NTP 등)에 흔들리지 않게 */
    if (pthread_cond_init(&e->c, &ca) != 0) {
        pthread_condattr_destroy(&ca);
        pthread_mutex_destroy(&e->m);
        free(e);
        return NULL;
    }
    pthread_condattr_destroy(&ca);
    e->signaled = 0;
    return e;
}

void hal_event_destroy(hal_event_t* e)
{
    if (e != NULL) {
        pthread_cond_destroy(&e->c);
        pthread_mutex_destroy(&e->m);
        free(e);
    }
}

void hal_event_set(hal_event_t* e)
{
    pthread_mutex_lock(&e->m);
    e->signaled = 1;
    pthread_cond_broadcast(&e->c);
    pthread_mutex_unlock(&e->m);
}

void hal_event_reset(hal_event_t* e)
{
    pthread_mutex_lock(&e->m);
    e->signaled = 0;
    pthread_mutex_unlock(&e->m);
}

int hal_event_wait(hal_event_t* e, uint64_t timeout_us)
{
    int result;

    pthread_mutex_lock(&e->m);
    if (!e->signaled && timeout_us > 0) {
        struct timespec abs;
        uint64_t ns;

        if (timeout_us > 86400ull * 1000000ull) {
            timeout_us = 86400ull * 1000000ull;      /* time_t 오버플로 방지 상한 (1 일) */
        }
        clock_gettime(CLOCK_MONOTONIC, &abs);
        ns = (uint64_t)abs.tv_nsec + (timeout_us % 1000000u) * 1000u;
        abs.tv_sec += (time_t)(timeout_us / 1000000u) + (time_t)(ns / 1000000000u);
        abs.tv_nsec = (long)(ns % 1000000000u);

        /* 가짜 깨어남(spurious wakeup) 대비 루프: signaled 가 켜지거나 타임아웃일 때만 탈출 */
        while (!e->signaled) {
            if (pthread_cond_timedwait(&e->c, &e->m, &abs) == ETIMEDOUT) {
                break;
            }
        }
    }
    result = e->signaled;
    pthread_mutex_unlock(&e->m);
    return result;
}

static void* thread_trampoline(void* p)
{
    hal_thread_t* t = (hal_thread_t*)p;
    t->fn(t->arg);
    return NULL;
}

hal_thread_t* hal_thread_start(hal_thread_fn fn, void* arg, char* err, size_t err_len)
{
    int            rc;
    int            use_attr = 0;
    pthread_attr_t attr;
    const char*    rt_env;
    hal_thread_t*  t = (hal_thread_t*)malloc(sizeof *t);

    if (t == NULL) {
        set_text_error(err, err_len, "out of memory");
        return NULL;
    }
    t->fn  = fn;
    t->arg = arg;

    /* 선택적 실시간 우선순위 (opt-in): 권한이 없으면(EPERM) 아래에서 일반 스케줄링으로 재시도한다. */
    rt_env = getenv("DMX_RT_PRIORITY");
    if (rt_env != NULL && rt_env[0] != '\0' && pthread_attr_init(&attr) == 0) {
        struct sched_param sp;
        int prio = atoi(rt_env);
        int pmax = sched_get_priority_max(SCHED_FIFO);
        if (prio < 1) prio = 1;
        if (prio > 50) prio = 50;
        if (pmax > 0 && prio > pmax) prio = pmax;
        memset(&sp, 0, sizeof sp);
        sp.sched_priority = prio;
        if (pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) == 0 &&
            pthread_attr_setschedpolicy(&attr, SCHED_FIFO) == 0 &&
            pthread_attr_setschedparam(&attr, &sp) == 0) {
            use_attr = 1;
        } else {
            pthread_attr_destroy(&attr);
        }
    }

    rc = pthread_create(&t->t, use_attr ? &attr : NULL, thread_trampoline, t);
    if (rc != 0 && use_attr) {
        rc = pthread_create(&t->t, NULL, thread_trampoline, t);   /* RT 거부(EPERM 등) -> 일반 스케줄링 */
    }
    if (use_attr) {
        pthread_attr_destroy(&attr);
    }
    if (rc != 0) {
        set_errno_error(err, err_len, "pthread_create", rc);
        free(t);
        return NULL;
    }
    return t;
}

void hal_thread_join(hal_thread_t* t)
{
    if (t != NULL) {
        pthread_join(t->t, NULL);
        free(t);
    }
}
