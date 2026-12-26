/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file    hal_win32.c
 * @brief   Platform HAL (Windows): COM 포트, Break/MAB, 고해상도 대기, 스레드/뮤텍스/이벤트.
 *
 * ============================================================================
 *  Windows + FTDI(FT232RL) 에서 알아둘 현실적인 제약 (매우 중요)
 * ============================================================================
 *  1) Break/MAB 정밀도
 *     SetCommBreak()/ClearCommBreak() 는 FTDI VCP 드라이버에서 USB 제어 전송으로 구현된다.
 *     USB 프레임(1 ms) 단위로 처리되므로 "120 us" 를 요청해도 실제 Break 는 대략 1~2 ms,
 *     MAB 도 비슷하게 늘어난다. 이것은 DMX512 에서 허용 범위(Break/MAB 상한은 1 s)이므로
 *     수신기는 정상 동작하지만, 오실로스코프에서 120/16 us 가 그대로 보이지는 않는다.
 *     (정확한 Break 가 필요하면 보레이트를 낮춰 0x00 을 보내는 방식 또는 D2XX/libftdi 의
 *      비트뱅 모드를 써야 한다. 이 라이브러리는 명세대로 Comm API 방식을 구현한다.)
 *     ※ 이 구현은 Break/MAB 가 요청값보다 "짧아지지" 않도록 보장한다 (항상 이상).
 *  2) FTDI Latency Timer
 *     장치 관리자 -> 포트 속성 -> 고급 -> "Latency Timer" 를 기본 16 ms 에서 1 ms 로 낮춰야
 *     프레임 주기 지터가 줄어든다. (코드로는 VCP 에서 설정 불가)
 *     같은 창의 "USB Selective Suspend" 도 끄고, 전원 옵션의 "USB 선택적 절전"도 끌 것
 *     (절전 진입 시 송신이 수백 ms 멈출 수 있다).
 *  3) 타이머 해상도
 *     기본 Windows 타이머는 ~15.6 ms 이다. hal_port_open 에서 timeBeginPeriod(1) 을 호출해
 *     1 ms 로 올리고 hal_port_close 에서 되돌린다 (winmm.lib 필요).
 *     Windows 11 은 창을 가진 프로세스가 최소화/가려지면 이 요청을 무시할 수 있으므로,
 *     열려 있는 포트가 하나라도 있는 동안 프로세스에 "타이머 해상도 무시 안 함 + 실행 속도 스로틀링 해제"
 *     (PROCESS_POWER_THROTTLING) 를 적용하고 마지막 포트가 닫히면 시스템 관리 상태로 되돌린다.
 *     (Win8 이전에는 해당 API 가 없으므로 동적 로드로 무시)
 *  4) RS-485 방향 제어
 *     ADAM-4561 / FTDI USB-RS485 케이블은 자동 방향 전환이라 DTR/RTS 가 필요 없다.
 *     RTS 로 DE 를 제어하는 변환기를 쓴다면 dmx_set_rts_mode(ctx, DMX_RTS_ON) 을 호출한다
 *     (이전 버전의 빌드 옵션 -DDMX_HAL_RTS_ENABLE 는 기본값으로만 남아 있다).
 *  5) 쓰기 완료 != 전송 완료
 *     WriteFile 반환은 "드라이버/칩으로 넘어갔다"는 뜻이지 UART 가 마지막 비트를 내보냈다는 뜻이 아니다.
 *     FlushFileBuffers 도 FTDI VCP 에서 보장이 약하다. 그래서 hal_tx_margin_us() 로 코어가
 *     시간 기반 가드를 추가한다.
 *  6) 스레드 우선순위
 *     TX 스레드는 THREAD_PRIORITY_HIGHEST 로 시작한다 (TIME_CRITICAL 은 스핀 대기와 맞물려 비권장).
 */

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>        /* timeBeginPeriod / timeEndPeriod (winmm) */

#include "hal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _MSC_VER
#  pragma comment(lib, "winmm.lib")
#endif

/** WriteFile 개별 타임아웃 [ms]. 513 바이트는 ~23 ms 이므로 충분히 넉넉하고, 케이블이 뽑혀도 영원히 안 막힌다. */
#define DMX_WRITE_TIMEOUT_MS 200

/** hal_port_write 전체 상한 [us]. 부분 쓰기가 계속 "조금씩" 성공하는 비정상 상태에서도 무한정 돌지 않게 한다. */
#define DMX_WRITE_TOTAL_LIMIT_US 1000000ull

/** Break 해제(ClearCommBreak) 재시도 횟수. */
#define DMX_BREAK_RELEASE_RETRIES 5

/** write 반환 후 마지막 비트가 나갈 때까지의 보수적 여유 [us]: USB 프레임(1 ms) + FIFO 처리 + 여유. */
#define DMX_WIN_TX_MARGIN_US 2000u

/* ------------------------------------------------------------------------- */
/* 오류 메시지 헬퍼                                                            */
/* ------------------------------------------------------------------------- */

/**
 * @brief   Win32 오류 코드를 "<api> failed (GetLastError=<n>): <영문 메시지>[ hint]" 로 기록한다.
 * @details 메시지를 영어(LANG_ENGLISH)로 고정하는 이유: 한국어 Windows 의 CP949 문자열을
 *          Python 에서 UTF-8 로 디코드하면 깨지기 때문 (ASCII 만 반환 = 어디서나 안전).
 *          자주 만나는 코드에는 짧은 영문 힌트를 덧붙인다.
 */
static void set_win_error(char* err, size_t err_len, const char* api, DWORD code)
{
    char        msg[160];
    const char* hint = "";
    DWORD       n;

    if (err == NULL || err_len == 0) {
        return;
    }
    msg[0] = '\0';
    n = FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, NULL, code,
                       MAKELANGID(LANG_ENGLISH, SUBLANG_ENGLISH_US), msg, (DWORD)sizeof msg, NULL);
    if (n == 0) {
        snprintf(msg, sizeof msg, "(no system message)");
    }
    /* FormatMessage 는 끝에 "\r\n" 과 마침표를 붙인다 -> 제거 */
    n = (DWORD)strlen(msg);
    while (n > 0 && (msg[n - 1] == '\r' || msg[n - 1] == '\n' || msg[n - 1] == ' ' || msg[n - 1] == '.')) {
        msg[--n] = '\0';
    }

    switch (code) {
    case ERROR_FILE_NOT_FOUND:
    case ERROR_PATH_NOT_FOUND: hint = " [hint: no such COM port]"; break;
    case ERROR_ACCESS_DENIED:  hint = " [hint: port in use by another program, or device removed]"; break;
    case ERROR_GEN_FAILURE:
    case ERROR_DEVICE_NOT_CONNECTED:
    case ERROR_OPERATION_ABORTED: hint = " [hint: device removed or driver reset]"; break;
    default: break;
    }
    snprintf(err, err_len, "%s failed (GetLastError=%lu): %s%s", api, (unsigned long)code, msg, hint);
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

static volatile LONGLONG g_qpc_freq = 0;   /* QPC 주파수는 부팅 후 불변 -> 한 번만 조회해 캐시 */

static LONGLONG qpc_freq(void)
{
    LONGLONG f = InterlockedCompareExchange64(&g_qpc_freq, 0, 0);   /* 32비트에서도 torn read 없는 읽기 */
    if (f == 0) {
        LARGE_INTEGER li;
        li.QuadPart = 0;
        QueryPerformanceFrequency(&li);
        f = (li.QuadPart > 0) ? li.QuadPart : 1;
        InterlockedExchange64(&g_qpc_freq, f);
    }
    return f;
}

uint64_t hal_now_us(void)
{
    LARGE_INTEGER t;
    uint64_t      f = (uint64_t)qpc_freq();
    uint64_t      sec, rem;

    QueryPerformanceCounter(&t);
    /* t * 1e6 을 바로 계산하면 부팅 후 오래된 PC 에서 64비트가 넘칠 수 있어 초/나머지로 분리 */
    sec = (uint64_t)t.QuadPart / f;
    rem = (uint64_t)t.QuadPart % f;
    return sec * 1000000ull + rem * 1000000ull / f;
}

void hal_delay_us(uint32_t us)
{
    LARGE_INTEGER t0, t;
    LONGLONG      f = qpc_freq();
    LONGLONG      ticks;

    QueryPerformanceCounter(&t0);
    ticks = (LONGLONG)us * f / 1000000LL;
    if (ticks == 0 && us > 0) {
        ticks = 1;                          /* 올림: 요청보다 짧아지지 않게 */
    } else if ((ticks * 1000000LL) / f < (LONGLONG)us) {
        ticks += 1;
    }

    for (;;) {
        LONGLONG elapsed, remain_us;
        QueryPerformanceCounter(&t);
        elapsed = t.QuadPart - t0.QuadPart;
        if (elapsed >= ticks) {
            break;
        }
        remain_us = (ticks - elapsed) * 1000000LL / f;
        if (remain_us > 2000) {
            Sleep(1);               /* 아직 한참 남음: CPU 를 양보 (timeBeginPeriod(1) 덕분에 ~1 ms) */
        } else {
            YieldProcessor();       /* 마지막 2 ms 이하: 스핀으로 us 단위 정밀도 확보 */
        }
    }
}

/* ------------------------------------------------------------------------- */
/* 프로세스 전원 스로틀링 (Windows 11 타이머 해상도 무시 대응)                       */
/* ------------------------------------------------------------------------- */

/* SDK 헤더 버전에 의존하지 않도록 구조체/상수를 직접 정의하고 SetProcessInformation 은 동적 로드한다. */
typedef struct dmx_power_throttling_state {
    ULONG Version;
    ULONG ControlMask;
    ULONG StateMask;
} dmx_power_throttling_state_t;

#define DMX_PT_CURRENT_VERSION        1UL
#define DMX_PT_EXECUTION_SPEED        0x1UL   /* PROCESS_POWER_THROTTLING_EXECUTION_SPEED */
#define DMX_PT_IGNORE_TIMER_RES       0x4UL   /* PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION */
#define DMX_PROCESS_POWER_THROTTLING  4       /* PROCESS_INFORMATION_CLASS::ProcessPowerThrottling */

typedef BOOL (WINAPI *dmx_set_process_info_fn)(HANDLE, int, LPVOID, DWORD);

static volatile LONG g_open_ports = 0;

/**
 * @param disable_throttling 1: 스로틀링/타이머 해상도 무시를 "명시적으로 끔",
 *                           0: 시스템 관리 상태로 복원 (ControlMask = 0).
 */
static void apply_power_throttling(int disable_throttling)
{
    HMODULE                      k32 = GetModuleHandleA("kernel32.dll");
    dmx_set_process_info_fn      fn  = NULL;
    dmx_power_throttling_state_t st;

    if (k32 != NULL) {
        FARPROC p = GetProcAddress(k32, "SetProcessInformation");
        memcpy(&fn, &p, sizeof fn < sizeof p ? sizeof fn : sizeof p);
    }
    if (fn == NULL) {
        return;                              /* Win8 이전: 해당 없음 */
    }
    st.Version     = DMX_PT_CURRENT_VERSION;
    st.ControlMask = disable_throttling ? (DMX_PT_EXECUTION_SPEED | DMX_PT_IGNORE_TIMER_RES) : 0UL;
    st.StateMask   = 0UL;                    /* 제어하는 비트를 모두 "OFF(스로틀링 안 함)" 로 */
    (void)fn(GetCurrentProcess(), DMX_PROCESS_POWER_THROTTLING, &st, (DWORD)sizeof st);
}

/* ------------------------------------------------------------------------- */
/* 시리얼 포트                                                                 */
/* ------------------------------------------------------------------------- */

struct hal_port {
    HANDLE h;
    int    timer_period_set;   /* timeBeginPeriod(1) 이 성공했을 때만 close 에서 timeEndPeriod(1) (쌍 맞추기) */
};

uint32_t hal_tx_margin_us(void)
{
    return DMX_WIN_TX_MARGIN_US;
}

int hal_port_open(const char* port_name, int rts_on, hal_port_t** out_port, char* err, size_t err_len)
{
    char          path[160];
    HANDLE        h;
    DCB           dcb, chk;
    COMMTIMEOUTS  to;
    hal_port_t*   p;

    *out_port = NULL;

    /* COM10 이상은 "\\.\COM10" 형식이 "필수" 이고, COM1~9 에도 그대로 동작하므로 항상 접두사를 붙인다.
     * 사용자가 이미 "\\.\COM12" 를 줬다면 그대로 사용한다. */
    if (strncmp(port_name, "\\\\.\\", 4) == 0) {
        snprintf(path, sizeof path, "%s", port_name);
    } else {
        snprintf(path, sizeof path, "\\\\.\\%s", port_name);
    }

    /* 독점(공유 모드 0) 으로 연다: 다른 프로그램(터미널 등)이 같은 포트를 잡고 있으면 ACCESS_DENIED. */
    h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        set_win_error(err, err_len, "CreateFile", GetLastError());
        return -1;
    }

    /* 드라이버 버퍼를 넉넉히 (513 바이트 프레임이 한 번에 들어가도록). 힌트일 뿐이라 실패해도 무시. */
    (void)SetupComm(h, 4096, 4096);

    /* --- DCB: 250000 bps, 8N2, 흐름제어 없음 --- */
    memset(&dcb, 0, sizeof dcb);
    dcb.DCBlength = (DWORD)sizeof dcb;
    if (!GetCommState(h, &dcb)) {                         /* 현재 값을 기반으로 수정 (예약 필드 보존) */
        set_win_error(err, err_len, "GetCommState", GetLastError());
        CloseHandle(h);
        return -1;
    }
    dcb.BaudRate         = 250000;          /* CBR_* 상수에는 없지만 FTDI 드라이버는 임의 보레이트 지원 */
    dcb.ByteSize         = 8;
    dcb.Parity           = NOPARITY;
    dcb.StopBits         = TWOSTOPBITS;     /* DMX512: 2 stop bits */
    dcb.fBinary          = TRUE;
    dcb.fParity          = FALSE;
    dcb.fOutxCtsFlow     = FALSE;           /* 하드웨어 흐름제어 끔 */
    dcb.fOutxDsrFlow     = FALSE;
    dcb.fDsrSensitivity  = FALSE;
    dcb.fDtrControl      = DTR_CONTROL_DISABLE;
    dcb.fRtsControl      = rts_on ? RTS_CONTROL_ENABLE : RTS_CONTROL_DISABLE;
    dcb.fOutX            = FALSE;           /* 소프트웨어 흐름제어 끔 (0x11/0x13 데이터가 먹히면 안 됨!) */
    dcb.fInX             = FALSE;
    dcb.fErrorChar       = FALSE;
    dcb.fNull            = FALSE;
    dcb.fAbortOnError    = FALSE;           /* 오류 후 ClearCommError 없이도 계속 쓸 수 있게 */
    if (!SetCommState(h, &dcb)) {
        set_win_error(err, err_len, "SetCommState(250000 8N2)", GetLastError());
        CloseHandle(h);
        return -1;
    }

    /* 드라이버가 값을 조용히 바꿔 적용하지 않았는지 다시 읽어 검증한다 (250000 +-1%, 8N2). */
    memset(&chk, 0, sizeof chk);
    chk.DCBlength = (DWORD)sizeof chk;
    if (GetCommState(h, &chk)) {
        DWORD diff = (chk.BaudRate > 250000u) ? (chk.BaudRate - 250000u) : (250000u - chk.BaudRate);
        if (diff > 2500u || chk.ByteSize != 8 || chk.Parity != NOPARITY || chk.StopBits != TWOSTOPBITS) {
            char msg[128];
            snprintf(msg, sizeof msg, "driver applied %lu baud, %u data, parity %u, stop %u instead of 250000 8N2",
                     (unsigned long)chk.BaudRate, (unsigned)chk.ByteSize, (unsigned)chk.Parity,
                     (unsigned)chk.StopBits);
            set_text_error(err, err_len, msg);
            CloseHandle(h);
            return -1;
        }
    }

    /* --- 타임아웃: 읽기는 하지 않으므로 즉시 반환, 쓰기는 200 ms 상한 --- */
    memset(&to, 0, sizeof to);
    to.ReadIntervalTimeout         = MAXDWORD;   /* MAXDWORD + 0 + 0 = 논블로킹 읽기 */
    to.ReadTotalTimeoutMultiplier  = 0;
    to.ReadTotalTimeoutConstant    = 0;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant   = DMX_WRITE_TIMEOUT_MS;
    if (!SetCommTimeouts(h, &to)) {
        set_win_error(err, err_len, "SetCommTimeouts", GetLastError());
        CloseHandle(h);
        return -1;
    }

    (void)ClearCommBreak(h);                                   /* 혹시 남아 있는 Break 해제 */
    (void)PurgeComm(h, PURGE_TXCLEAR | PURGE_RXCLEAR | PURGE_TXABORT | PURGE_RXABORT);

    p = (hal_port_t*)malloc(sizeof *p);
    if (p == NULL) {
        set_text_error(err, err_len, "out of memory");
        CloseHandle(h);
        return -1;
    }
    p->h = h;
    p->timer_period_set = (timeBeginPeriod(1) == TIMERR_NOERROR);   /* close 에서 쌍으로 timeEndPeriod(1) */

    if (InterlockedIncrement(&g_open_ports) == 1) {
        apply_power_throttling(1);                             /* 첫 포트가 열릴 때만 */
    }

    *out_port = p;
    return 0;
}

void hal_port_close(hal_port_t* port)
{
    if (port == NULL) {
        return;
    }
    (void)ClearCommBreak(port->h);                 /* Break 로 끝나면 라인이 LOW 로 남으므로 반드시 해제 */
    (void)PurgeComm(port->h, PURGE_TXCLEAR | PURGE_TXABORT);   /* 미전송 데이터 버림 (닫기 지연 방지) */
    (void)CloseHandle(port->h);
    if (port->timer_period_set) {
        timeEndPeriod(1);
    }
    if (InterlockedDecrement(&g_open_ports) == 0) {
        apply_power_throttling(0);                 /* 마지막 포트: 시스템 관리 상태로 복원 */
    }
    free(port);
}

int hal_port_send_break(hal_port_t* port, uint32_t break_us, uint32_t mab_us, char* err, size_t err_len)
{
    DWORD code;
    int   i;

    /* Break: 라인을 LOW(Space) 로 */
    if (!SetCommBreak(port->h)) {
        set_win_error(err, err_len, "SetCommBreak", GetLastError());
        return -1;
    }
    hal_delay_us(break_us);

    /* MAB: 라인을 다시 HIGH(Mark) 로 올리고 mab_us 유지 */
    if (ClearCommBreak(port->h)) {
        hal_delay_us(mab_us);
        return 0;
    }

    /* 해제 실패: 라인이 LOW 로 고착될 수 있으므로 재시도한다. */
    code = GetLastError();
    for (i = 0; i < DMX_BREAK_RELEASE_RETRIES; i++) {
        hal_delay_us(200);
        if (ClearCommBreak(port->h)) {
            /* 해제는 됐지만 MAB 를 보장할 수 없으므로 이번 프레임은 실패로 처리한다 (데이터를 쓰지 않음). */
            char api[96];
            snprintf(api, sizeof api, "ClearCommBreak (released on retry %d, frame dropped)", i + 1);
            set_win_error(err, err_len, api, code);
            return -1;
        }
    }
    {
        char api[96];
        snprintf(api, sizeof api, "ClearCommBreak (line may be stuck LOW)");
        set_win_error(err, err_len, api, code);
    }
    return -1;
}

int hal_port_write(hal_port_t* port, const uint8_t* data, size_t len, char* err, size_t err_len)
{
    size_t   done = 0;
    uint64_t t0   = hal_now_us();

    while (done < len) {
        DWORD wrote = 0;
        if (!WriteFile(port->h, data + done, (DWORD)(len - done), &wrote, NULL)) {
            set_win_error(err, err_len, "WriteFile", GetLastError());
            return -1;
        }
        if (wrote == 0) {
            /* 오류는 아닌데 한 바이트도 못 썼다 = WriteTotalTimeout 만료 (장치 응답 없음) */
            set_text_error(err, err_len, "WriteFile timed out (device not draining)");
            return -1;
        }
        done += wrote;
        if (done < len && hal_now_us() - t0 > DMX_WRITE_TOTAL_LIMIT_US) {
            set_text_error(err, err_len, "WriteFile exceeded 1 s total (device draining too slowly)");
            return -1;
        }
    }

    /* best-effort drain: 드라이버 큐가 비워질 때까지 기다려 마지막 바이트가 나가기 전에
     * 다음 Break 가 시작되는 일을 줄인다. 일부 드라이버는 이 호출을 지원하지 않거나 즉시 반환하므로
     * 실패는 무시하고, 정확한 보장은 코어의 시간 기반 가드(hal_tx_margin_us)가 담당한다. */
    (void)FlushFileBuffers(port->h);
    return 0;
}

void hal_port_purge_tx(hal_port_t* port)
{
    if (port != NULL) {
        (void)PurgeComm(port->h, PURGE_TXCLEAR | PURGE_TXABORT);
        (void)ClearCommBreak(port->h);
    }
}

/* ------------------------------------------------------------------------- */
/* 동기화 / 스레드                                                              */
/* ------------------------------------------------------------------------- */

struct hal_mutex  { CRITICAL_SECTION cs; };
struct hal_event  { HANDLE h; };
struct hal_thread { HANDLE h; hal_thread_fn fn; void* arg; };

hal_mutex_t* hal_mutex_create(void)
{
    hal_mutex_t* m = (hal_mutex_t*)malloc(sizeof *m);
    if (m != NULL) {
        InitializeCriticalSection(&m->cs);
    }
    return m;
}

void hal_mutex_destroy(hal_mutex_t* m)
{
    if (m != NULL) {
        DeleteCriticalSection(&m->cs);
        free(m);
    }
}

void hal_mutex_lock(hal_mutex_t* m)   { EnterCriticalSection(&m->cs); }
void hal_mutex_unlock(hal_mutex_t* m) { LeaveCriticalSection(&m->cs); }

hal_event_t* hal_event_create(void)
{
    hal_event_t* e = (hal_event_t*)malloc(sizeof *e);
    if (e == NULL) {
        return NULL;
    }
    e->h = CreateEventA(NULL, TRUE /*manual-reset*/, FALSE /*초기 비신호*/, NULL);
    if (e->h == NULL) {
        free(e);
        return NULL;
    }
    return e;
}

void hal_event_destroy(hal_event_t* e)
{
    if (e != NULL) {
        CloseHandle(e->h);
        free(e);
    }
}

void hal_event_set(hal_event_t* e)   { (void)SetEvent(e->h); }
void hal_event_reset(hal_event_t* e) { (void)ResetEvent(e->h); }

int hal_event_wait(hal_event_t* e, uint64_t timeout_us)
{
    /* WaitForSingleObject 는 ms 단위 -> 올림. 항상 약간 늦게 깨지만 core 가 절대 시각으로
     * 주기를 관리하므로 오차가 누적되지 않는다. */
    uint64_t ms = (timeout_us + 999u) / 1000u;
    if (ms > 0x7FFFFFFFull) {
        ms = 0x7FFFFFFFull;            /* INFINITE(0xFFFFFFFF) 를 실수로 만들지 않도록 상한 */
    }
    return WaitForSingleObject(e->h, (DWORD)ms) == WAIT_OBJECT_0 ? 1 : 0;
}

static DWORD WINAPI thread_trampoline(LPVOID p)
{
    hal_thread_t* t = (hal_thread_t*)p;
    t->fn(t->arg);
    return 0;
}

hal_thread_t* hal_thread_start(hal_thread_fn fn, void* arg, char* err, size_t err_len)
{
    hal_thread_t* t = (hal_thread_t*)malloc(sizeof *t);
    if (t == NULL) {
        set_text_error(err, err_len, "out of memory");
        return NULL;
    }
    t->fn  = fn;
    t->arg = arg;
    /* 일시정지 상태로 만들고 -> 우선순위 설정 -> 재개: 낮은 우선순위로 한 순간도 돌지 않게 한다. */
    t->h   = CreateThread(NULL, 0, thread_trampoline, t, CREATE_SUSPENDED, NULL);
    if (t->h == NULL) {
        set_win_error(err, err_len, "CreateThread", GetLastError());
        free(t);
        return NULL;
    }
    (void)SetThreadPriority(t->h, THREAD_PRIORITY_HIGHEST);   /* best-effort */
    if (ResumeThread(t->h) == (DWORD)-1) {
        set_win_error(err, err_len, "ResumeThread", GetLastError());
        (void)TerminateThread(t->h, 1);                        /* 한 번도 실행되지 않은 스레드 */
        (void)CloseHandle(t->h);
        free(t);
        return NULL;
    }
    return t;
}

void hal_thread_join(hal_thread_t* t)
{
    if (t != NULL) {
        (void)WaitForSingleObject(t->h, INFINITE);
        (void)CloseHandle(t->h);
        free(t);
    }
}
