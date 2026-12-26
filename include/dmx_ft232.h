/* SPDX-License-Identifier: GPL-3.0-only */
/**
 * @file    dmx_ft232.h
 * @brief   FT232RL(USB-RS485) 기반 DMX512 송신 라이브러리 - 공개 C API
 *
 * 이 헤더가 외부(Python ctypes, C/C++ 앱)에 노출되는 "유일한" 인터페이스이다.
 *
 * ## 설계 원칙 (ctypes 친화)
 *  - 모든 함수는 C ABI(cdecl). 구조체 값 전달, 중첩 포인터, 콜백 없음.
 *  - 컨텍스트는 불투명 포인터(dmx_context_t*). Python에서는 반드시
 *    `restype = c_void_p` 로 받을 것 (기본 restype=int 는 64비트에서 포인터를 잘라 먹는다).
 *  - 상태 코드는 int 로 반환(음수 = 오류). 상세 문자열은 dmx_last_error().
 *  - 채널 번호는 1-based (DMX 채널 1..512). 0 은 Start Code 자리이므로 거부한다.
 *  - Python 에서는 반드시 ctypes.CDLL 로 로드할 것 (GIL 을 놓는다).
 *    PyDLL 은 dmx_stop() 이 블록되는 동안(최대 수백 ms) 인터프리터 전체가 멈춘다.
 *
 * ## 스레드 안전성 요약
 *  - 하나의 컨텍스트에 대해 dmx_set_* / dmx_blackout / dmx_get_* /
 *    dmx_last_error / dmx_set_paused 는 서로, 그리고 내부 TX 스레드와 동시에 호출해도 안전.
 *  - dmx_start / dmx_stop / dmx_stop_with_blackout / dmx_set_rts_mode 는 내부 락으로 직렬화된다.
 *  - dmx_destroy 는 같은 컨텍스트에 대한 "다른 어떤 호출과도" 동시에 호출하면 안 된다
 *    (호출 후 핸들은 무효). 일반적인 C 객체 수명 규칙과 동일.
 *
 * ## 안전 관련 동작 (반드시 읽을 것)
 *  1) 시작: dmx_start() 직후 첫 프레임은 "그때까지 설정된 값"이며, 한 번도 설정하지 않았다면 전 채널 0 이다.
 *  2) 정지: dmx_stop() / dmx_destroy() 는 신호 자체를 끊는다 (라인 = 유휴 Mark).
 *     수신 장비는 이를 "신호 소실"로 보고 장비별로 마지막 값을 유지하거나 블랙아웃한다.
 *     스트로브/안개기/모터 등 "켜진 채 남으면 위험한" 채널이 있다면 dmx_stop_with_blackout() 을 쓸 것.
 *  3) 일시정지(dmx_set_paused): 마찬가지로 신호 소실로 취급된다.
 *  4) 케이블 분리/USB 재열거: TX 스레드가 연속 실패를 감지하면 포트를 닫고 자동 재연결을 시도한다.
 *     상태는 dmx_get_link_status() 로 확인. 재연결 중에는 당연히 신호가 나가지 않는다.
 *  5) 전기적 안전: 비절연 USB-RS485 변환기를 접지 전위가 다른 조명 장비에 직결하면 PC 포트가 손상될 수 있다.
 *     절연형 변환기를 권장하며 선로 끝에는 120 ohm 종단이 필요하다 (코드로는 보장할 수 없는 항목).
 *
 * ## 환경변수
 *  - DMX_NO_BANNER=1     : 라이선스 배너(최초 dmx_create 시 stderr 로 1회 출력)를 끈다.
 *  - DMX_RT_PRIORITY=N   : (Linux) TX 스레드를 SCHED_FIFO 우선순위 N(1..50)으로 시도. 권한 없으면 무시.
 *
 * See docs/ARCHITECTURE.md for timing and platform details.
 */
#ifndef DMX_FT232_H
#define DMX_FT232_H

#include <stddef.h>
#include <stdint.h>

/* ------------------------------------------------------------------------- */
/* 내보내기(export) 매크로                                                    */
/*  - 라이브러리 빌드 시 DMX_BUILDING_DLL 정의(CMake가 자동 처리) -> dllexport  */
/*  - 사용하는 쪽은 아무것도 정의하지 않으면 dllimport                          */
/*  - 정적 링크로 쓰려면 양쪽 모두 DMX_STATIC 정의                              */
/* ------------------------------------------------------------------------- */
#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(DMX_STATIC)
#    define DMX_API
#  elif defined(DMX_BUILDING_DLL)
#    define DMX_API __declspec(dllexport)
#  else
#    define DMX_API __declspec(dllimport)
#  endif
#elif defined(__GNUC__) || defined(__clang__)
#  define DMX_API __attribute__((visibility("default")))
#else
#  define DMX_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* 상수                                                                       */
/* ------------------------------------------------------------------------- */

/** 라이브러리 버전 문자열. dmx_version()과 동일. */
#define DMX_VERSION_STRING "1.1.0"

/** 한 유니버스의 최대 채널 수 (DMX512 규격). */
#define DMX_MAX_CHANNELS 512

/** 기본 Break 길이 [us]. 규격 최소 88(DMX512-1990)/92(DMX512-A) us 보다 여유를 둔 값. */
#define DMX_DEFAULT_BREAK_US 120u
/** 기본 MAB 길이 [us]. 규격 최소 8(1990)/12(-A) us 보다 여유를 둔 값. */
#define DMX_DEFAULT_MAB_US 16u
/** 기본 프레임 주기 [us] (시작~시작). 25 ms = 40 Hz. 512채널 프레임(약 22.7 ms)이 들어가는 값.
 *  Windows(FTDI VCP)에서는 Break/MAB 가 각각 1~2 ms 로 늘어나므로 실제 주기는 이보다 길어질 수 있다
 *  (코어가 이전 프레임 종료/Break 간격 하한을 보장하므로 규격 위반은 아니다). */
#define DMX_DEFAULT_FRAME_INTERVAL_US 25000u

/** dmx_set_timing()이 받아들이는 최소 Break [us]. ANSI E1.11-2008 송신기 최소 92 us
 *  (DMX512-1990 은 88 us, 수신기는 88 us 를 인식해야 함). */
#define DMX_MIN_BREAK_US 92u
/** dmx_set_timing()이 받아들이는 최소 MAB [us]. ANSI E1.11-2008 송신기 최소 12 us
 *  (수신기는 8 us 를 인식해야 함). */
#define DMX_MIN_MAB_US 12u
/** ANSI E1.11-2008 §8.2 송신기 최소 break-to-break 간격 [us].
 *  연속한 두 BREAK 의 하강 에지 사이가 이 값보다 짧으면 안 된다. */
#define DMX_MIN_BREAK_TO_BREAK_US 1204u
/** Break / MAB 상한 [us]. 오타(단위 착각)로 라인이 수 초씩 묶이는 것을 막는 안전 상한. */
#define DMX_MAX_BREAK_MAB_US 1000000u
/** 프레임 주기 상한 [us]. 규격 break-to-break 최대는 1 s 이지만, 스케줄링 지터/Break 지연이 더해져도
 *  1 s 를 넘지 않도록 여유(200 ms)를 둔 값. 수신기는 보통 ~1 s 이상 신호가 없으면 "신호 끊김"으로 본다. */
#define DMX_MAX_FRAME_INTERVAL_US 800000u

/** dmx_stop_with_blackout() 의 frames 상한. */
#define DMX_MAX_STOP_BLACKOUT_FRAMES 1000u

/** dmx_set_rts_mode() 값. */
#define DMX_RTS_OFF 0  /**< 포트가 열려 있는 동안 RTS = LOW (기본값). */
#define DMX_RTS_ON  1  /**< 포트가 열려 있는 동안 RTS = HIGH (RTS 로 DE 를 제어하는 변환기용). */

/** dmx_get_link_status() 의 상태 값. */
#define DMX_LINK_STOPPED      0 /**< dmx_start 전 / dmx_stop 후. */
#define DMX_LINK_STARTING     1 /**< 시작했고 아직 성공한 프레임이 없음 (또는 재연결 직후). */
#define DMX_LINK_OK           2 /**< 가장 최근 프레임 송신 성공. */
#define DMX_LINK_ERROR        3 /**< 최근 프레임 송신 실패, 재시도 중. */
#define DMX_LINK_RECONNECTING 4 /**< 포트를 닫았고 재열기를 시도 중 (신호 없음). */

/* ------------------------------------------------------------------------- */
/* 타입                                                                       */
/* ------------------------------------------------------------------------- */

/** 불투명 컨텍스트 핸들. 내부 구조는 dmx_core.c 에만 존재한다. */
typedef struct dmx_context dmx_context_t;

/**
 * 상태 코드. 함수들은 이 값을 int 로 반환한다 (ctypes 에서 c_int 로 받으면 된다).
 * 0 = 성공, 음수 = 실패.
 */
typedef enum dmx_status {
    DMX_OK                =  0, /**< 성공 */
    DMX_ERR_INVALID_ARG   = -1, /**< NULL 포인터, 범위 밖 채널, 허용되지 않는 타이밍/상태 등 */
    DMX_ERR_PORT_OPEN     = -2, /**< 시리얼 포트 열기/설정 실패 (없는 포트, 사용 중, 보레이트 미지원 등) */
    DMX_ERR_IO            = -3, /**< dmx_stop_with_blackout: blackout 프레임 송출을 확인하지 못한 채 정지함.
                                     (TX 스레드의 I/O 오류 자체는 통계/링크 상태로 집계된다) */
    DMX_ERR_THREAD        = -4, /**< TX 스레드/동기화 객체 생성 실패 */
    DMX_ERR_NOT_RUNNING   = -5  /**< 실행 중이 아닌데 정지 등을 요청 */
} dmx_status_t;

/* ------------------------------------------------------------------------- */
/* 수명 관리                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief 컨텍스트를 생성한다. 포트는 아직 열지 않는다(dmx_start 에서 연다).
 *
 * 기본값: break=120us, mab=16us, frame_interval=25000us, 모든 채널 0, paused=0, RTS=OFF.
 * (RTS 기본값은 빌드 옵션 -DDMX_HAL_RTS_ENABLE=1 로 바꿀 수 있으나 dmx_set_rts_mode() 를 권장.)
 * 최초 호출 시 프로세스당 1회 라이선스 배너를 stderr 로 출력한다 (DMX_NO_BANNER 로 끔).
 *
 * @param port_name     Windows: "COM3", "COM12", "\\\\.\\COM12" 모두 가능.
 *                      Linux: "/dev/ttyUSB0". 최대 127자. 내부로 복사되므로 호출 후 해제해도 된다.
 * @param channel_count 송신할 채널 수 1..512. 프레임 길이 = 1 + channel_count 바이트.
 * @return 새 컨텍스트, 인자가 잘못되었거나 메모리/동기화 객체 생성 실패 시 NULL.
 *         NULL 의 원인은 dmx_last_error(NULL, ...) 로 조회(호출 스레드 전용 오류 슬롯).
 */
DMX_API dmx_context_t* dmx_create(const char* port_name, uint16_t channel_count);

/**
 * @brief 컨텍스트를 파괴한다. 실행 중이면 먼저 dmx_stop() 한다 (blackout 없이 즉시 신호 중단).
 *
 * ctx == NULL 이면 아무 것도 하지 않는다. 호출 후 ctx 는 무효.
 * 안전 정지가 필요하면 destroy 전에 dmx_stop_with_blackout() 을 호출할 것.
 */
DMX_API void dmx_destroy(dmx_context_t* ctx);

/**
 * @brief 포트를 열고(250000 8N2) 백그라운드 Refresh TX 스레드를 시작한다.
 *
 * - 이미 실행 중이면 아무 것도 하지 않고 DMX_OK (멱등).
 * - 시작 직후 첫 프레임을 즉시 송출하고, 이후 frame_interval_us 주기로 계속 송출한다.
 * - 채널 값이 한 번도 설정되지 않았다면 전부 0 인 프레임이 나간다.
 * - 링크 상태는 DMX_LINK_STARTING 으로 시작해 첫 프레임이 성공하면 DMX_LINK_OK 가 된다.
 *
 * @return DMX_OK / DMX_ERR_INVALID_ARG(ctx NULL) / DMX_ERR_PORT_OPEN / DMX_ERR_THREAD
 */
DMX_API int dmx_start(dmx_context_t* ctx);

/**
 * @brief TX 스레드를 종료시키고 join 한 뒤 포트를 닫는다. 신호는 즉시 끊긴다 (안전 정지 아님).
 *
 * 스레드는 "대기 이벤트"로 깨어나므로 frame_interval_us 가 길어도 현재 진행 중인
 * 프레임 하나(512채널 기준 약 25 ms)만 끝내고 종료한다.
 * 예외: 포트가 drain 되지 않는 상황(송신 직후 케이블 분리, USB 일시 정지 등)에는
 * 드라이버 쓰기 타임아웃까지 지연될 수 있다 (Windows VCP: 최대 200 ms, Linux: poll 타임아웃 200 ms).
 *
 * @return DMX_OK / DMX_ERR_INVALID_ARG(ctx NULL) / DMX_ERR_NOT_RUNNING(실행 중 아님)
 */
DMX_API int dmx_stop(dmx_context_t* ctx);

/**
 * @brief 안전 정지: 전 채널을 0 으로 만들고, 그 값이 "완전히 담긴" 프레임이 frames 개 송출된 것을
 *        확인한 뒤 dmx_stop() 한다.
 *
 * - frames == 0 이면 dmx_stop() 과 동일.
 * - 일시정지(paused) 중이면 해제하고 송출을 재개한다.
 * - 스냅샷 시점 때문에 이미 진행 중이던 프레임은 세지 않는다 (frames + 1 개의 성공 프레임을 기다림).
 * - 링크 장애로 확인하지 못하면 제한 시간 후 그래도 정지하고 DMX_ERR_IO 를 반환한다.
 * - 블랙아웃(전 채널 0)이 모든 장비에서 "안전한 상태"를 뜻하는 것은 아니다. 장비 특성을 확인할 것.
 *
 * @param frames 0..DMX_MAX_STOP_BLACKOUT_FRAMES. 권장 3 이상 (수신기 노이즈 대비).
 * @return DMX_OK / DMX_ERR_INVALID_ARG(NULL, frames 초과) / DMX_ERR_NOT_RUNNING / DMX_ERR_IO(미확인 정지)
 */
DMX_API int dmx_stop_with_blackout(dmx_context_t* ctx, unsigned int frames);

/* ------------------------------------------------------------------------- */
/* 설정                                                                       */
/* ------------------------------------------------------------------------- */

/**
 * @brief Break / MAB / 프레임 주기를 변경한다. 실행 중이면 "다음 프레임"부터 적용.
 *
 * 검증 규칙 (하나라도 어기면 아무 것도 바꾸지 않고 DMX_ERR_INVALID_ARG):
 *  - DMX_MIN_BREAK_US <= break_us <= DMX_MAX_BREAK_MAB_US
 *  - DMX_MIN_MAB_US   <= mab_us   <= DMX_MAX_BREAK_MAB_US
 *  - dmx_min_frame_interval_us(channel_count, break_us, mab_us) <= frame_interval_us
 *                                                         <= DMX_MAX_FRAME_INTERVAL_US
 *
 * 512채널 프레임은 데이터 전송에만 22.572 ms가 필요하다.
 *
 * 참고: 설정값은 "요청"이다. 실제 Break 간격은 코어가 직전 프레임 종료와
 * DMX_MIN_BREAK_TO_BREAK_US 를 보장하는 범위에서만 앞당겨지며, 늦어지는 것은 허용된다.
 * 실측은 dmx_get_timing_stats() 와 로직 분석기로 확인할 것.
 */
DMX_API int dmx_set_timing(dmx_context_t* ctx, uint32_t break_us, uint32_t mab_us,
                           uint32_t frame_interval_us);

/**
 * @brief 주어진 채널 수/Break/MAB 에서 가능한 "최소 프레임 주기"[us]를 계산한다 (순수 함수).
 *
 *   max( break_us + mab_us + (1 + channel_count) * 44 ,  DMX_MIN_BREAK_TO_BREAK_US )
 *
 * 44 us = 8N2 한 바이트 = 11비트 x 4 us (start 1 + data 8 + stop 2).
 * channel_count 가 0 이거나 512 초과면 512 로 간주해 보수적으로 계산한다.
 */
DMX_API uint32_t dmx_min_frame_interval_us(uint16_t channel_count, uint32_t break_us,
                                           uint32_t mab_us);

/**
 * @brief 와이어 송출을 일시 중단/재개한다.
 *
 * - paused != 0: TX 스레드는 살아 있지만 Break/데이터를 보내지 않는다 (라인은 Mark=HIGH 유휴).
 *   주의: DMX 수신기는 신호 끊김으로 판단하여 조명이 "마지막 값 유지" 또는 "블랙아웃"
 *   등 장비별 동작을 한다. 값만 0 으로 만들고 싶다면 dmx_blackout()을 쓸 것.
 * - paused == 0: 다음 주기부터 Refresh 송출 재개.
 * 실행 중이 아니어도 호출할 수 있고, 값은 다음 dmx_start() 때에도 유지된다.
 */
DMX_API int dmx_set_paused(dmx_context_t* ctx, int paused);

/**
 * @brief RTS 신호 모드를 설정한다. 실행 중이 아닐 때만 호출할 수 있다 (다음 dmx_start 부터 적용).
 *
 * RTS 로 RS-485 DE(드라이버 인에이블)를 제어하는 변환기는 DMX_RTS_ON, 자동 방향 전환 변환기
 * (ADAM-4561, FTDI USB-RS485 케이블 등)는 DMX_RTS_OFF. Windows/Linux 에서 동일하게 동작한다.
 * DTR 은 항상 LOW.
 *
 * @return DMX_OK / DMX_ERR_INVALID_ARG(ctx NULL, 잘못된 모드, 실행 중)
 */
DMX_API int dmx_set_rts_mode(dmx_context_t* ctx, int mode);

/* ------------------------------------------------------------------------- */
/* 채널 데이터                                                                 */
/* ------------------------------------------------------------------------- */

/**
 * @brief 채널 하나의 값을 설정한다 (스테이징 버퍼). 실제 송출은 다음 프레임에 반영.
 * @param ch_1_based 1..channel_count. 범위 밖이면 DMX_ERR_INVALID_ARG.
 */
DMX_API int dmx_set_channel(dmx_context_t* ctx, uint16_t ch_1_based, uint8_t value);

/**
 * @brief 연속 채널을 한 번에 설정한다. 하나의 락 구간에서 복사하므로
 *        TX 스레드는 이 구간의 "일부만 반영된 프레임"을 볼 수 없다(Tearing 없음).
 * @param start_ch_1_based 시작 채널(1-based)
 * @param values           count 바이트 배열 (NULL 불가)
 * @param count            1.. (start-1+count) <= channel_count
 * @return 인자 오류(NULL, count==0, start<1, 범위 초과, size_t 오버플로)는 DMX_ERR_INVALID_ARG
 */
DMX_API int dmx_set_channels(dmx_context_t* ctx, uint16_t start_ch_1_based,
                             const uint8_t* values, size_t count);

/** @brief 1..channel_count 전체 채널을 0 으로 만든다. (송출 자체는 계속된다) */
DMX_API int dmx_blackout(dmx_context_t* ctx);

/* ------------------------------------------------------------------------- */
/* 진단                                                                       */
/* ------------------------------------------------------------------------- */

/**
 * @brief 송신 통계를 읽는다. 값은 컨텍스트 생성 이후 누적(dmx_stop/start 로 초기화되지 않음).
 * @param out_frames_tx  [out] Break + 데이터 쓰기가 모두 성공한 프레임 수. NULL 허용(무시).
 * @param out_tx_errors  [out] 프레임 송신 중 I/O 오류 횟수.            NULL 허용(무시).
 */
DMX_API int dmx_get_stats(dmx_context_t* ctx, uint64_t* out_frames_tx, uint64_t* out_tx_errors);

/**
 * @brief 링크 상태를 읽는다.
 * @param out_state          [out] DMX_LINK_* 값. NULL 허용.
 * @param out_reconnects     [out] 자동 재연결 성공 누적 횟수. NULL 허용.
 * @param out_ms_since_ok    [out] 마지막 성공 프레임 이후 경과 [ms]. 시작 후 성공이 없으면 UINT64_MAX.
 *                                 NULL 허용.
 */
DMX_API int dmx_get_link_status(dmx_context_t* ctx, int* out_state, uint64_t* out_reconnects,
                                uint64_t* out_ms_since_ok);

/**
 * @brief 소프트웨어로 측정한 타이밍 통계 (dmx_start 마다 초기화). 모두 NULL 허용.
 * @param out_last_period_us     [out] 직전 두 프레임의 Break 시작 호출 시각 간격 [us]. 없으면 0.
 * @param out_min_period_us      [out] 시작 이후 관측된 최소 간격 [us]. 없으면 UINT32_MAX.
 *                                     (정상이라면 항상 DMX_MIN_BREAK_TO_BREAK_US 이상)
 * @param out_last_break_call_us [out] 직전 프레임의 "Break+MAB 호출 총 소요" [us]. 없으면 0.
 *                                     Windows 에서 실제 Break/MAB 가 얼마나 늘어났는지 가늠하는 상한값.
 * 주의: 이 값들은 OS 호출 시각 기준이며 와이어 실측(로직 분석기)을 대체하지 않는다.
 */
DMX_API int dmx_get_timing_stats(dmx_context_t* ctx, uint32_t* out_last_period_us,
                                 uint32_t* out_min_period_us, uint32_t* out_last_break_call_us);

/**
 * @brief 마지막 오류 메시지(NUL 종료, ASCII/영문)를 복사한다.
 *
 * - ctx != NULL: 해당 컨텍스트의 마지막 오류. 성공 호출은 이 값을 지우지 않는다
 *   (errno 와 같은 규칙: "실패 직후"에만 의미가 있다).
 * - ctx == NULL: 호출 "스레드"의 마지막 오류 (dmx_create 실패, ctx==NULL 인자 오류 등).
 *
 * @param out_buf  대상 버퍼. NULL 이거나 buf_len==0 이면 복사 없이
 *                 "NUL 을 포함해 필요한 버퍼 길이"를 반환한다.
 * @return 복사된 문자열 길이(NUL 제외). 버퍼가 작으면 잘려서 복사된 길이.
 *         오류가 없었다면 0 (빈 문자열).
 */
DMX_API size_t dmx_last_error(dmx_context_t* ctx, char* out_buf, size_t buf_len);

/** @brief 라이브러리 버전 문자열 (정적 저장소, 해제 금지). ctypes 로드 확인용 스모크 테스트에 편리. */
DMX_API const char* dmx_version(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* DMX_FT232_H */
