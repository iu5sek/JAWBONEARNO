/*
 * test_scheduler.c - simulazione su PC dell'intero percorso "fix -> perdita del fix -> fallback":
 * orologio e guardia (main.c), scheduler WSPR (WSPRbeacon.c, fino all'avvio della trasmissione)
 * e controllo dei quadranti (utilities.c) sono il CODICE REALE del firmware, estratto da
 * extract_for_sim.py. Sono simulati solo GPS, flash e hardware.
 * Il loop riproduce quello di main(): mezzo secondo per giro, prima la guardia poi lo scheduler.
 */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>

/* ---- flash simulata ---- */
#define PICO_FLASH_SIZE_BYTES (2u * 1024u * 1024u)
static uint8_t g_flash[PICO_FLASH_SIZE_BYTES];
#define XIP_BASE ((uintptr_t)g_flash)
#define FLASH_TARGET_OFFSET (256 * 1024)
static void flash_range_erase(uint32_t off, size_t n) { memset(g_flash + off, 0xFF, n); }
static void flash_range_program(uint32_t off, const uint8_t *d, size_t n) { for (size_t i = 0; i < n; i++) g_flash[off + i] &= d[i]; }
static uint32_t save_and_disable_interrupts(void) { return 0; }
static void restore_interrupts(uint32_t s) { (void)s; }
static void watchdog_update(void) {}
static void watchdog_enable(uint32_t a, int b) { (void)a; (void)b; }

/* ---- tempo e hardware ---- */
static uint64_t g_now_us = 0;
static uint64_t GetUptime64(void) { return g_now_us; }
typedef uint64_t absolute_time_t;
static absolute_time_t get_absolute_time(void) { return g_now_us; }
static int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) { return (int64_t)b - (int64_t)a; }
static uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000); }
static void sleep_ms(uint32_t ms) { (void)ms; }
#define VFO_ENABLE_PIN 1
#define GPS_ENABLE_PIN 2
#define TIMER_IRQ_0 0
static int g_vfo_pin = 1, g_gps_pin = 0;
static void gpio_put(int pin, int v) { if (pin == VFO_ENABLE_PIN) g_vfo_pin = v; if (pin == GPS_ENABLE_PIN) g_gps_pin = v; }
static void irq_set_enabled(int n, int e) { (void)n; (void)e; }
static void gps_power_on(void) {}
static void stdio_flush(void) {}
#define PICO_ERROR_TIMEOUT (-1)
static absolute_time_t make_timeout_time_ms(uint32_t ms) { return ms; }
static int time_reached(absolute_time_t t) { (void)t; return 1; }
static int getchar_timeout_us(uint32_t us) { (void)us; return PICO_ERROR_TIMEOUT; }
static char g_msg[4096];            /* ultimo messaggio di "TX suppressed" ecc. per le verifiche */
static int  g_n_suppressed = 0;
#define printf(...) do { snprintf(g_msg, sizeof g_msg, __VA_ARGS__); if (strstr(g_msg, "suppressed")) g_n_suppressed++; } while (0)

char _callsign[7] = "IU5SEK", _id13[3], _start_minute[2], _lane[2], _suffix[2], _verbosity[2],
     _Optional_Debug[3], _DEXT_config[5], _Klock_speed[4], _Datalog_mode[2],
     _Datalog_sleep_minutes[4], _U4B_chan[4], _band[2];

/* ---- strutture dati (superset di quelle reali, solo i campi usati) ---- */
#define JAWBONE_FALLBACK_TX 1
typedef struct {
    struct {
        uint8_t _u8_is_solution_active, sat_count; char _u8_last_digit_minutes; uint8_t _seconds;
        int64_t _i64_lat_100k, _i64_lon_100k;
        volatile uint32_t gga_seq, gga_sod, gga_us32; volatile uint8_t gga_time_ok;
    } _time_data;
    float _altitude; uint32_t message_count; uint32_t Optional_Debug;
} GPStimeContext;
typedef struct { GPStimeContext *_pGPStime; } Oscillator;
typedef struct { Oscillator *_p_oscillator; } TxChannel;
typedef struct {
    TxChannel *_pTX;
    struct { uint32_t minutes_since_boot; int led_mode; double seconds_for_lock, voltage, voltage_at_idle; } _txSched;
    char _pu8_locator[8]; char grid7, grid8, grid9, grid10;
} WSPRbeaconContext;

static GPStimeContext g_gps; static Oscillator g_osc = { &g_gps }; static TxChannel g_tx = { &g_osc };
static WSPRbeaconContext g_wb = { &g_tx, {0}, {0}, 0, 0, 0, 0 };

/* ---- stato statico che nel file reale sta in testa a WSPRbeacon.c ---- */
static int SEQ, current_minute, current_second, first_broadcast_of_the_day, schedule[10];
static uint8_t tx_is_fallback = 0;
static float altitude_snapshot;
static char grid5, grid6, grid7, grid8, grid9, grid10, _4_char_version_of_locator[5];
static absolute_time_t start_time, start_time_of_GPS_search;
int xmit_count; int32_t seconds_for_lock_previous; int gps_state;
static int WSPRbeaconIsTransmitting(void) { return SEQ >= 60; }

char* get_mh(double lat, double lon, int size);
#include "util_extract.inc"        /* utilities.c reale */
#include "mission_block.inc"       /* main.c reale: guardia, orologio, fallback */
#undef printf
#define printf(...) do { snprintf(g_msg, sizeof g_msg, __VA_ARGS__); if (strstr(g_msg, "suppressed")) g_n_suppressed++; } while (0)
#include "sched_extract.inc"       /* WSPRbeacon.c reale: scheduler fino all'avvio della TX */
#undef printf

/* ===================== simulazione ===================== */
static int fallite = 0;
#define VERIFICA(cond, msg) do { if (cond) printf("  OK    %s\n", msg); else { printf("  ERRORE %s\n", msg); fallite++; } } while (0)
#define OUT(...) fprintf(stdout, __VA_ARGS__)
#undef VERIFICA
#define VERIFICA(cond, msg) do { if (cond) OUT("  OK    %s\n", msg); else { OUT("  ERRORE %s\n", msg); fallite++; } } while (0)

enum { FIX, NOFIX_SENZA_ORARIO, NOFIX_ORARIO, GPS_SPENTO };
static int modo; static uint32_t sod0;
static double lat_deg, lon_deg;
static int n_tx, n_tx_fallback, tx_non_allineate; static uint64_t busy_until_us;
static uint32_t ultimo_tx_sod; static int64_t ultima_tx_lat, primo_tx_lat;
#define SOD_VERO() ((uint32_t)((sod0 + g_now_us / 1000000ULL) % 86400ULL))

static void reset_mondo(uint32_t sod_iniziale, double lat, double lon, int geofence_primo) {
    memset(g_flash, 0xFF, sizeof g_flash);
    memset(&g_gps, 0, sizeof g_gps); memset(&g_wb._txSched, 0, sizeof g_wb._txSched);
    g_now_us = 0; sod0 = sod_iniziale; lat_deg = lat; lon_deg = lon;
    g_clk_valid = g_clk_seen = g_fb_active = 0; g_clk_last_us32 = 0; g_fb_trust_boot_time = 0;
    g_mission_loaded = 0; mission_state_load();
    memset(schedule, 0, sizeof schedule); schedule[0] = 1; schedule[2] = 2;   /* U4B: pacchetto 1 al minuto 0 */
    SEQ = geofence_primo ? 30 : 40; first_broadcast_of_the_day = geofence_primo; gps_state = 0;
    tx_is_fallback = 0; n_tx = n_tx_fallback = tx_non_allineate = 0; busy_until_us = 0; g_n_suppressed = 0; primo_tx_lat = -1;
    g_gps.message_count = 5; g_gps._altitude = 60; g_gps._time_data.sat_count = 8;
}
static void sentenza(void) {          /* una frase GGA al secondo, come farebbe l'ISR del GPS */
    uint32_t sod = SOD_VERO();
    g_gps._time_data.gga_seq++;
    g_gps._time_data.gga_sod = sod; g_gps._time_data.gga_us32 = (uint32_t)g_now_us;
    g_gps._time_data.gga_time_ok = (modo == FIX || modo == NOFIX_ORARIO);
    g_gps._time_data._u8_is_solution_active = (modo == FIX);
    if (modo == NOFIX_SENZA_ORARIO) {   /* campo orario vuoto: il vero parser legge byte a caso dal resto della frase */
        g_gps._time_data._u8_last_digit_minutes = '7'; g_gps._time_data._seconds = 33;
    } else {
        g_gps._time_data._u8_last_digit_minutes = (char)('0' + (sod / 60) % 10);
        g_gps._time_data._seconds = (uint8_t)(sod % 60);
    }
    if (modo == FIX) { g_gps._time_data._i64_lat_100k = (int64_t)llround(lat_deg * 1e7); g_gps._time_data._i64_lon_100k = (int64_t)llround(lon_deg * 1e7); }
    g_gps._time_data.gga_seq++;
}
static void gira(uint64_t durata_s) {  /* il loop di main(): mezzo secondo, guardia poi scheduler */
    for (uint64_t k = 0; k < durata_s * 2; k++) {
        g_now_us += 500000ULL;
        if (modo != GPS_SPENTO && g_now_us % 1000000ULL == 0) sentenza();
        mission_guard_step(&g_gps, &g_wb);
        if (g_now_us < busy_until_us) continue;           /* trasmissione/ciclo in corso: lo scheduler e' negli stati 70-90 */
        if (busy_until_us) { busy_until_us = 0; SEQ = 40; } /* ciclo finito: si riparte dal controllo GPS */
        WSPRbeaconTxScheduler(&g_wb, 0);
        if (SEQ == 70) {                                   /* trasmissione partita */
            n_tx++; if (tx_is_fallback) n_tx_fallback++;
            uint32_t s = SOD_VERO();
            if (s % 600 != 0) tx_non_allineate++;          /* deve partire a un minuto con ultima cifra 0 e secondo 0 */
            ultimo_tx_sod = s; ultima_tx_lat = g_gps._time_data._i64_lat_100k; if (primo_tx_lat < 0) primo_tx_lat = ultima_tx_lat;
            busy_until_us = g_now_us + 240ULL * 1000000ULL; first_broadcast_of_the_day = 0;
        }
    }
}
#define H(n) ((uint64_t)(n) * 3600ULL)

int main(void) {
    OUT("S1) Percorso normale con fix: trasmette allo slot, bit GPS valido\n");
    reset_mondo(10 * 3600 + 2 * 60, 43.77, 10.95, 0); modo = FIX; gira(30 * 60);
    VERIFICA(n_tx == 3 && n_tx_fallback == 0 && tx_non_allineate == 0, "3 trasmissioni in 30 minuti (una ogni 10), allineate allo slot, nessuna in fallback");

    OUT("S2) Primo invio dopo l'accensione in un quadrante vietato (Kyiv)\n");
    reset_mondo(10 * 3600 + 2 * 60, 50.45, 30.52, 1); modo = FIX; gira(30 * 60);
    VERIFICA(n_tx == 0 && g_n_suppressed > 0, "bloccato (prima della rev.5 questo percorso trasmetteva)");

    OUT("S3) Invio successivo in un quadrante vietato\n");
    reset_mondo(10 * 3600 + 2 * 60, 50.45, 30.52, 0); modo = FIX; gira(30 * 60);
    VERIFICA(n_tx == 0 && g_n_suppressed > 0, "bloccato");

    OUT("S4) Fix perso: nessuna trasmissione per 3 ore, poi fallback allineato allo slot\n");
    reset_mondo(10 * 3600 + 2 * 60, 43.77, 10.95, 0); modo = FIX; gira(12 * 60);   /* include lo slot delle 10:10 */
    int tx_con_fix = n_tx; n_tx = 0;
    modo = NOFIX_SENZA_ORARIO; gira(H(3) - 600);
    VERIFICA(tx_con_fix == 1 && n_tx == 0, "fix perso: ultima trasmissione con fix, poi silenzio fino a 3 h");
    gira(2 * H(1));                                        /* 3h10 .. 5h */
    VERIFICA(n_tx >= 10 && n_tx == n_tx_fallback, "dopo 3 ore: trasmette a ogni slot, tutte marcate come fallback");
    VERIFICA(tx_non_allineate == 0, "tutte le trasmissioni partono a un minuto con ultima cifra 0 e secondo 0 UTC");
    VERIFICA(ultima_tx_lat == (int64_t)llround(43.77 * 1e7), "posizione trasmessa = ultima posizione valida");

    OUT("S5) Orologio scaduto: dopo 6 ore dall'ultima sincronizzazione il fallback tace\n");
    n_tx = 0; gira(H(2));                                  /* fino a ~7 h */
    int dopo_scadenza = n_tx; n_tx = 0; gira(H(1));
    VERIFICA(dopo_scadenza <= 7 && n_tx == 0, "oltre il limite non trasmette piu' (meglio il silenzio di slot sbagliati)");

    OUT("S6) Il GPS dà l'orario anche senza fix: il fallback prosegue a lungo\n");
    reset_mondo(10 * 3600 + 2 * 60, 43.77, 10.95, 0); modo = FIX; gira(5 * 60); n_tx = 0;
    modo = NOFIX_ORARIO; gira(H(10));
    VERIFICA(n_tx > 40 && n_tx == n_tx_fallback && tx_non_allineate == 0, "10 ore senza fix, orario GPS coerente: trasmette ancora, allineato");

    OUT("S7) Fallback con ultima posizione in un quadrante vietato\n");
    reset_mondo(10 * 3600 + 2 * 60, 50.45, 30.52, 0); modo = FIX; gira(5 * 60);
    modo = NOFIX_SENZA_ORARIO; gira(H(4));
    VERIFICA(n_tx == 0 && g_n_suppressed > 0, "bloccato anche in fallback");

    OUT("S8) Ritorno del fix: si riprende il percorso normale\n");
    reset_mondo(10 * 3600 + 2 * 60, 43.77, 10.95, 0); modo = FIX; gira(5 * 60);
    modo = NOFIX_SENZA_ORARIO; gira(H(4)); n_tx = n_tx_fallback = 0;
    modo = FIX; gira(35 * 60);
    VERIFICA(n_tx >= 3 && n_tx_fallback == 0, "con il fix tornato le trasmissioni non sono piu' marcate fallback");

    OUT("S9) Primo invio dopo la riaccensione: niente fallback senza orologio\n");
    reset_mondo(10 * 3600 + 2 * 60, 43.77, 10.95, 1);
    g_mission.have_last = 1; g_mission.last_lat_100k = 437700000; g_mission.last_lon_100k = 109500000;
    g_mission.nofix_accum_us = H(5) * 1000000ULL;
    modo = NOFIX_ORARIO; gira(H(1));
    VERIFICA(n_tx == 0, "senza una sincronizzazione dopo l'avvio non trasmette (orario non verificabile)");
    g_fb_trust_boot_time = 1; gira(30 * 60);
    VERIFICA(n_tx >= 2 && n_tx == n_tx_fallback && tx_non_allineate == 0, "con FALLBACK_TRUST_GPS_TIME_AT_BOOT: trasmette dal primo invio, allineato");
    VERIFICA(primo_tx_lat == 437700000, "dopo il riavvio la PRIMA trasmissione usa la posizione salvata in flash (in RAM non c'era nulla)");

    OUT("\n%s: %d verifiche fallite\n", fallite ? "PROVE NON SUPERATE" : "TUTTE LE PROVE SUPERATE", fallite);
    return fallite ? 1 : 0;
}
