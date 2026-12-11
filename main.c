/////////////////////////////////////////////////////////////////////////////
//
//  PROJECT PAGE
//  https://github.com/EngineerGuy314/JAWBONE
//
//  Much of the code forked from work by
//  Roman Piksaykin [piksaykin@gmail.com], R2BDY
//  https://github.com/RPiks/pico-WSPR-tx
///////////////////////////////////////////////////////////////////////////////
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include "pico/multicore.h"
#include "hardware/flash.h"
#include "defines.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "hardware/uart.h"
#include "pico/sleep.h"
#include "hardware/rtc.h"
#include "hardware/structs/scb.h"
#include "hardware/regs/clocks.h"
#include "onewire/onewire_library.h"    // onewire library functions
#include "onewire/ow_rom.h"             // onewire ROM command codes
#include "onewire/ds18b20.h"            // ds18b20 function codes
#include "gpslog.h"


WSPRbeaconContext *pWSPR;

char _callsign[7];        //these get set via terminal, and then from NVRAM on boot
char _id13[3];
char _start_minute[2];
char _lane[2];
char _suffix[2];
char _verbosity[2];
char _Optional_Debug[4];
char _DEXT_config[5];
char _Klock_speed[4];
char _Datalog_mode[2];
char _Datalog_sleep_minutes[4];   // "1"-"999", minutes between datalog samples
char _U4B_chan[4];
char _band[2];


static uint32_t telen_values[4];  //consolodate in an array to make coding easier
static absolute_time_t LED_sequence_start_time;
static int GPS_PPS_PIN;     //these get set based on values in defines.h, and also if custom PCB selected in user menu
int RFOUT_PIN;            //will be fixed at 21 to use Kazu's fraction-pll
int Main_System_Clock_Speed;
uint gpio_for_onewire;
int force_transmit = 0;
uint32_t fader; //for creating "breathing" effect on LED to indicate corruption of NVRAM
uint32_t fade_counter;
int maxdevs = 10;
uint64_t OW_romcodes[10];
float onewire_values[10];
int number_of_onewire_devs;
OW one_wire_interface;   //onewire interface
RfGenStruct RfGen = {0};
static float volts=0;
static float tempC=0;
uint32_t XMIT_FREQUENCY;
uint32_t XMIT_FREQUENCY_10_METER;  //deprecated
int xmit_count=0;
int gps_state;
int32_t seconds_for_lock_previous=0;
double lat_delta;
double lon_delta;


static uint32_t crash_pc = 0;
static uint32_t crash_lr = 0;
static int had_crash = 0;

const uint32_t freqs[14] =   							//A:LF,B:MF,C:160,D:80,E:60,F:40,G:30,H:20,I:17,J:15,K:12,L:10,M=6,N:2
    {137500,475700,1838100,3570100,5288700,7040100,10140200,14097100,18106100,21096100,24926100,28126100,50294500,144490500};


/* >>> MODIFICA (rev.4): guardia missione, stato persistente in flash (ring a record) <<<
 *
 * Scopo: dopo un volo (quota alta confermata) e un atterraggio (sotto 3000 m), se il
 * tracker resta fermo per 2 giorni cancella configurazione (nominativo compreso) e log,
 * cosi' chi lo ritrova non puo' trasmettere con il nostro nominativo.
 *
 * Revisione 4 rispetto alla rev.3 (8/12/2026):
 *  - Lo stato vive solo in flash. Tolta la copia in watchdog_hw->scratch[3..7]:
 *    scratch[4..7] sono riservati al bootrom e watchdog_enable() dell'SDK scrive
 *    scratch[4], per cui dopo ogni reset da watchdog l'ancora veniva letta corrotta.
 *  - Quota alta confermata solo dopo ALT_HIGH_CONFIRM_US continui sopra 7000 m con
 *    almeno MIN_SATS_ALT satelliti: un singolo fix errato non arma piu' la guardia.
 *  - Distanza in longitudine corretta con cos(latitudine) (prima 0.7 fisso).
 *  - Scrittura periodica rimandata se e' in corso una trasmissione WSPR (la cancellazione
 *    di un settore ferma gli interrupt per 45-400 ms). I cambi di stato si scrivono subito.
 *  - Fallback "trasmissione senza fix": nella rev.3 il flag non era letto da nessuno e
 *    non trasmetteva mai. Rev.5: dopo 3 h senza fix lo scheduler trasmette l'ultima
 *    posizione nota (o Vinci se non c'e' mai stato un fix), con orario da un orologio interno
 *    sincronizzato dall'ultima frase GPS valida (vedi sotto e docs/MODIFICHE_rev5.md).
 *  - Prima della cancellazione totale: trasmissione fermata, oscillatore e GPS spenti.
 *  - Comando G del menu: stato della guardia e azzeramento con conferma.
 *
 * Formato del record invariato rispetto alla rev.3 (40 byte, magic 'MIS1'): lo stato gia'
 * salvato su un tracker con la rev.3 viene riletto correttamente.
 *
 * Mappa della flash: 0..63 programma (controllato all'avvio), 64 NVRAM, 65..320 log GPS,
 * 321..324 stato della guardia (ring di 4 settori x 16 record da 256 byte).
 */
#define ALT_HIGH_THRESHOLD_M      7000.0f
#define ALT_HIGH_CONFIRM_US       (10ULL * 60ULL * 1000000ULL)           // 10 minuti continui sopra soglia
#define MIN_SATS_ALT              5                                      // satelliti minimi per credere alla quota
#define ALT_LOW_THRESHOLD_M       3000.0f
#define STATIONARY_WINDOW_US      (2ULL * 24ULL * 3600ULL * 1000000ULL)  // 2 giorni di fermo accumulato
#define STATIONARY_MOVE_M         100.0f
#define DEG2RAD_F                 0.017453292519943f

/* ---- Fallback senza fix (rev.5) ---- */
#ifndef FALLBACK_NOFIX_MIN
#define FALLBACK_NOFIX_MIN        180                                    // minuti senza fix prima di trasmettere (3 ore). Per provare sul banco: -DFALLBACK_NOFIX_MIN=10
#endif
#define FALLBACK_NOFIX_US         ((uint64_t)FALLBACK_NOFIX_MIN * 60ULL * 1000000ULL)
#ifndef FALLBACK_CLOCK_MAX_H
#define FALLBACK_CLOCK_MAX_H      6                                      // ore massime di orologio interno senza una nuova sincronizzazione
#endif
#define FALLBACK_CLOCK_MAX_US     ((uint64_t)FALLBACK_CLOCK_MAX_H * 3600ULL * 1000000ULL)
#define FALLBACK_SYNC_TOL_S       1                                      // un orario GPS senza fix e' accettato solo se coerente entro +-1 s
#ifndef FALLBACK_TRUST_GPS_TIME_AT_BOOT
#define FALLBACK_TRUST_GPS_TIME_AT_BOOT 0                                // 1 = dopo un riavvio accetta anche un orario GPS senza fix
#endif
#define VINCI_LAT_100K            437708333LL                            // 43.770833 N (centro JN53LS), usata se non c'e' mai stato un fix
#define VINCI_LON_100K            109583333LL                            // 10.958333 E
#define VINCI_LOCATOR6            "JN53LS"

#define MISSION_FLASH_SEC0        321u
#define MISSION_FLASH_SECTORS     4u
#define MISSION_SLOTS_PER_SEC     (4096u / 256u)                         // 16
#define MISSION_SLOTS             (MISSION_FLASH_SECTORS * MISSION_SLOTS_PER_SEC)
#define MISSION_REC_MAGIC         0x4D495331u                            // 'MIS1'
#define MISSION_FLASH_PERIOD_US   (60ULL * 1000000ULL)                   // scrittura periodica: 1/min

#define MF_REACHED    (1u << 0)   // quota alta confermata
#define MF_ARMED      (1u << 1)   // sceso sotto 3000 m dopo il volo
#define MF_ANCHOR     (1u << 2)   // punto di fermo impostato
#define MF_HAVE_LAST  (1u << 4)   // ultima posizione valida presente (bit 3 non piu' usato)

#if defined(PICO_FLASH_SIZE_BYTES)
#if ((MISSION_FLASH_SEC0 + MISSION_FLASH_SECTORS) * 4096u) > PICO_FLASH_SIZE_BYTES
#error "Area stato missione oltre la dimensione della flash"
#endif
#endif

/* Record di stato in flash: una pagina (256 byte) per record, protetto da CRC32. */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;               // numero progressivo, cresce ad ogni scrittura
    uint8_t  flags;             // MF_*
    uint8_t  _r[3];
    int32_t  anchor_lat_100k;   // coordinate in 1e-7 gradi (come il parser GPS)
    int32_t  anchor_lon_100k;
    uint32_t anchor_accum_s;
    uint32_t nofix_accum_s;
    int32_t  last_lat_100k;     // ultima posizione valida
    int32_t  last_lon_100k;
    uint32_t crc;               // CRC32 dei byte precedenti
} MissionRecord;

_Static_assert(sizeof(MissionRecord) == 40, "MissionRecord deve essere 40 byte");

/* Stato in RAM. Nessun timestamp assoluto: il timer si azzera ad ogni avvio, quindi si
   salvano solo DURATE accumulate. */
typedef struct {
    uint8_t  reached_7000m;
    uint8_t  below_3000m_armed;
    uint8_t  anchor_set;
    uint8_t  have_last;
    int32_t  anchor_lat_100k;
    int32_t  anchor_lon_100k;
    int32_t  last_lat_100k;
    int32_t  last_lon_100k;
    uint64_t anchor_accum_us;
    uint64_t nofix_accum_us;      // solo informativo
    uint64_t high_accum_us;       // solo RAM: tempo continuo sopra la quota alta
    uint64_t last_tick_us;        // solo RAM
} MissionGuardState;

static MissionGuardState g_mission = {0};
static uint32_t g_mission_seq = 1;
static uint32_t g_mission_slot_next = 0;
static uint8_t  g_mission_last_flags = 0xFF;
static uint64_t g_mission_last_flash_us = 0;
static uint8_t  g_mission_loaded = 0;

/* ---------- CRC32 (bit a bit, poche chiamate) ---------- */
static uint32_t crc32_buf(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

/* ---------- flash ---------- */
static uint32_t mission_slot_off(uint32_t slot) {
    return MISSION_FLASH_SEC0 * 4096u + slot * 256u;     // offset dalla base flash
}

static int mission_slot_blank(uint32_t slot) {
    const uint8_t *p = (const uint8_t *)(XIP_BASE + mission_slot_off(slot));
    for (size_t i = 0; i < sizeof(MissionRecord); i++)
        if (p[i] != 0xFF) return 0;
    return 1;
}

/* Restituisce 1 e riempie *out se esiste un record valido; prende il piu' recente. */
static int mission_flash_scan(MissionRecord *out, uint32_t *best_slot) {
    int found = 0;
    uint32_t best_seq = 0;
    for (uint32_t slot = 0; slot < MISSION_SLOTS; slot++) {
        const MissionRecord *r = (const MissionRecord *)(XIP_BASE + mission_slot_off(slot));
        if (r->magic != MISSION_REC_MAGIC) continue;
        if (crc32_buf((const uint8_t *)r, offsetof(MissionRecord, crc)) != r->crc) continue;
        if (!found || (int32_t)(r->seq - best_seq) > 0) {
            found = 1;
            best_seq = r->seq;
            *out = *r;
            *best_slot = slot;
        }
    }
    return found;
}

static uint8_t mission_flags(void) {
    return (uint8_t)((g_mission.reached_7000m     ? MF_REACHED   : 0)
                   | (g_mission.below_3000m_armed ? MF_ARMED     : 0)
                   | (g_mission.anchor_set        ? MF_ANCHOR    : 0)
                   | (g_mission.have_last         ? MF_HAVE_LAST : 0));
}

/* Scrive un record nel prossimo slot. Il primo slot di ogni settore cancella il settore:
   gli altri 3 settori conservano i record precedenti, quindi un'interruzione di corrente
   durante la scrittura non perde lo stato (il record incompleto ha CRC errato). */
static void mission_flash_write(void) {
    uint32_t slot = g_mission_slot_next;
    uint32_t off  = mission_slot_off(slot);

    MissionRecord r;
    memset(&r, 0, sizeof(r));
    r.magic           = MISSION_REC_MAGIC;
    r.seq             = g_mission_seq;
    r.flags           = mission_flags();
    r.anchor_lat_100k = g_mission.anchor_lat_100k;
    r.anchor_lon_100k = g_mission.anchor_lon_100k;
    r.anchor_accum_s  = (uint32_t)(g_mission.anchor_accum_us / 1000000ULL);
    r.nofix_accum_s   = (uint32_t)(g_mission.nofix_accum_us / 1000000ULL);
    r.last_lat_100k   = g_mission.last_lat_100k;
    r.last_lon_100k   = g_mission.last_lon_100k;
    r.crc = crc32_buf((const uint8_t *)&r, offsetof(MissionRecord, crc));

    uint8_t page[256];
    memset(page, 0xFF, sizeof(page));
    memcpy(page, &r, sizeof(r));

    uint32_t ints = save_and_disable_interrupts();
    if ((slot % MISSION_SLOTS_PER_SEC) == 0)
        flash_range_erase(off & ~(4096u - 1u), 4096u);
    flash_range_program(off, page, sizeof(page));
    restore_interrupts(ints);

    g_mission_slot_next = (slot + 1) % MISSION_SLOTS;
    g_mission_seq++;
    g_mission_last_flags    = r.flags;
    g_mission_last_flash_us = GetUptime64();
}

/* Cambi di stato: scrittura immediata. Periodica (ogni 60 s): rimandata se e' in corso
   una trasmissione, per non disturbare la temporizzazione dei simboli WSPR. */
static void mission_persist(int force) {
    uint8_t  fl  = mission_flags();
    uint64_t now = GetUptime64();
    if (force || fl != g_mission_last_flags) {
        mission_flash_write();
    } else if ((now - g_mission_last_flash_us) >= MISSION_FLASH_PERIOD_US &&
               !WSPRbeaconIsTransmitting()) {
        mission_flash_write();
    }
}

static void mission_flash_erase_all(void) {
    for (uint32_t s = 0; s < MISSION_FLASH_SECTORS; s++) {
        uint32_t ints = save_and_disable_interrupts();
        flash_range_erase((MISSION_FLASH_SEC0 + s) * 4096u, 4096u);
        restore_interrupts(ints);
        watchdog_update();
    }
}

static void mission_apply_flags(uint8_t flags) {
    g_mission.reached_7000m     = (flags & MF_REACHED)   ? 1 : 0;
    g_mission.below_3000m_armed = (flags & MF_ARMED)     ? 1 : 0;
    g_mission.anchor_set        = (flags & MF_ANCHOR)    ? 1 : 0;
    g_mission.have_last         = (flags & MF_HAVE_LAST) ? 1 : 0;
}

/* Al boot: stato dal record flash piu' recente con CRC valido. */
static void mission_state_load(void) {
    memset(&g_mission, 0, sizeof(g_mission));

    MissionRecord fr;
    uint32_t best_slot = 0;
    int have_flash = mission_flash_scan(&fr, &best_slot);

    /* Posizione di scrittura: dopo l'ultimo record valido, saltando slot non vuoti. */
    uint32_t next = have_flash ? (best_slot + 1) % MISSION_SLOTS : 0;
    for (uint32_t i = 0; i < MISSION_SLOTS &&
                         (next % MISSION_SLOTS_PER_SEC) != 0 &&
                         !mission_slot_blank(next); i++)
        next = (next + 1) % MISSION_SLOTS;
    g_mission_slot_next = next;
    g_mission_seq = have_flash ? (fr.seq + 1) : 1;

    if (have_flash) {
        mission_apply_flags(fr.flags);
        g_mission.anchor_lat_100k = fr.anchor_lat_100k;
        g_mission.anchor_lon_100k = fr.anchor_lon_100k;
        g_mission.anchor_accum_us = (uint64_t)fr.anchor_accum_s * 1000000ULL;
        g_mission.nofix_accum_us  = (uint64_t)fr.nofix_accum_s * 1000000ULL;
        if (g_mission.have_last) {
            g_mission.last_lat_100k = fr.last_lat_100k;
            g_mission.last_lon_100k = fr.last_lon_100k;
        }
    }

    g_mission.last_tick_us  = GetUptime64();
    g_mission_last_flags    = mission_flags();
    g_mission_last_flash_us = GetUptime64();
    g_mission_loaded        = 1;
}

/* Azzeramento manuale (comando G): cancella lo stato in flash e in RAM. */
static void mission_reset(void) {
    mission_flash_erase_all();
    memset(&g_mission, 0, sizeof(g_mission));
    g_mission.last_tick_us  = GetUptime64();
    g_mission_seq           = 1;
    g_mission_slot_next     = 0;
    g_mission_last_flags    = mission_flags();
    g_mission_last_flash_us = GetUptime64();
}

static void erase_everything_including_callsign(void) {
    /* Prima di tutto si smette di trasmettere: ISR dei simboli ferma, oscillatore e GPS
       spenti (pin attivi bassi), altrimenti l'MS5351 resterebbe sull'ultima frequenza
       per tutta la durata della cancellazione. */
    irq_set_enabled(TIMER_IRQ_0, false);
    gpio_put(VFO_ENABLE_PIN, 1);
    gpio_put(GPS_ENABLE_PIN, 1);

    printf("\n[GUARD] volo -> atterraggio -> fermo 2gg: CANCELLAZIONE TOTALE (incluso nominativo)!\n");
    stdio_flush();

    memset(_callsign, 0, sizeof(_callsign));
    memset(_id13, 0, sizeof(_id13));
    memset(_start_minute, 0, sizeof(_start_minute));
    memset(_lane, 0, sizeof(_lane));
    memset(_suffix, 0, sizeof(_suffix));
    memset(_verbosity, 0, sizeof(_verbosity));
    memset(_Optional_Debug, 0, sizeof(_Optional_Debug));
    memset(_DEXT_config, 0, sizeof(_DEXT_config));
    memset(_Klock_speed, 0, sizeof(_Klock_speed));
    memset(_Datalog_mode, 0, sizeof(_Datalog_mode));
    memset(_Datalog_sleep_minutes, 0, sizeof(_Datalog_sleep_minutes));
    memset(_U4B_chan, 0, sizeof(_U4B_chan));
    memset(_band, 0, sizeof(_band));

    /* 1) Log GPS, settore per settore (interrupt riattivati e watchdog tra un settore e l'altro). */
    for (uint32_t sec = 65; sec < 321; sec++) {
        uint32_t ints = save_and_disable_interrupts();
        flash_range_erase(sec * 4096u, 4096u);
        restore_interrupts(ints);
        watchdog_update();
    }

    /* 2) NVRAM: senza configurazione valida il firmware all'avvio non trasmette. */
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(FLASH_TARGET_OFFSET, 4096u);
    restore_interrupts(ints);
    watchdog_update();

    /* 3) Stato missione: ultimo, cosi' un'interruzione lascia la guardia armata e la
          cancellazione riparte al primo fix successivo. */
    mission_flash_erase_all();

    watchdog_enable(100, 1);
    for (;;) {}
}

/* ======================= Fallback senza fix (rev.5) =======================
 * Perche' serve un orologio: lo slot WSPR parte quando i secondi UTC sono 0 a un minuto pari.
 * Senza fix il GPS non da' un orario affidabile (e viene spento a ogni trasmissione), quindi
 * l'orario si ricava da un orologio interno: ad ogni frase GGA con orario valido si memorizzano
 * l'orario UTC e l'istante di arrivo; poi il tempo si estrapola con il timer del processore.
 *   - Con un fix valido l'orologio si risincronizza a ogni frase (1 volta al secondo).
 *   - Senza fix un orario GPS e' accettato solo se coincide entro +-1 s con quello interno.
 *   - L'orologio e' usato al massimo FALLBACK_CLOCK_MAX_H ore dall'ultima sincronizzazione
 *     (un quarzo da 30 ppm deriva di circa 0,65 s in 6 ore).
 *   - Dopo un riavvio senza fix l'orologio non e' sincronizzato: il fallback aspetta un fix.
 */
static uint8_t  g_clk_valid = 0;          // orologio interno sincronizzato almeno una volta dall'avvio
static uint32_t g_clk_sod = 0;            // secondi dall'inizio del giorno UTC al momento della sincronizzazione
static uint64_t g_clk_us = 0;             // GetUptime64() al momento della sincronizzazione
static uint32_t g_clk_last_us32 = 0;      // ultima frase gia' elaborata
static uint8_t  g_clk_seen = 0;
static uint8_t  g_fb_active = 0;          // 1 = lo scheduler puo' trasmettere senza fix
static uint8_t  g_fb_trust_boot_time = FALLBACK_TRUST_GPS_TIME_AT_BOOT;

static int32_t sod_diff(uint32_t a, uint32_t b) {      // a - b in secondi, nel giro di 24 ore
    int32_t d = (int32_t)a - (int32_t)b;
    if (d >  43200) d -= 86400;
    if (d < -43200) d += 86400;
    return d;
}

static uint32_t clk_now_sod(uint64_t now_us) {
    return (uint32_t)((g_clk_sod + (now_us - g_clk_us) / 1000000ULL) % 86400ULL);
}

static int clk_is_fresh(uint64_t now_us) {
    return g_clk_valid && (now_us - g_clk_us) <= FALLBACK_CLOCK_MAX_US;
}

/* Lettura coerente dell'ultima frase GGA scritta dall'interrupt del GPS (sequence lock).
   Restituisce 0 se l'interrupt stava scrivendo: si riprova al giro successivo. */
static int gps_time_snapshot(const GPStimeContext *g, uint32_t *sod, uint32_t *us32, uint8_t *fix, uint8_t *ok) {
    uint32_t s1 = g->_time_data.gga_seq;
    if (s1 & 1u) return 0;
    *sod  = g->_time_data.gga_sod;
    *us32 = g->_time_data.gga_us32;
    *ok   = g->_time_data.gga_time_ok;
    *fix  = g->_time_data._u8_is_solution_active;
    __asm volatile ("" ::: "memory");
    return s1 == g->_time_data.gga_seq;
}

static void fallback_clock_update(const GPStimeContext *gps, uint64_t now_us) {
    uint32_t sod, us32; uint8_t fix, ok;
    if (!gps_time_snapshot(gps, &sod, &us32, &fix, &ok)) return;
    if (g_clk_seen && us32 == g_clk_last_us32) return;          // frase gia' elaborata
    g_clk_seen = 1;
    g_clk_last_us32 = us32;
    if (!ok) return;                                            // campo orario vuoto o malformato

    uint64_t t_rx = now_us - (uint32_t)((uint32_t)now_us - us32);   // istante di arrivo della frase
    int accept;
    if (fix)                accept = 1;
    else if (g_clk_valid)   { int32_t d = sod_diff(sod, clk_now_sod(t_rx));
                              accept = (d >= -FALLBACK_SYNC_TOL_S && d <= FALLBACK_SYNC_TOL_S); }
    else                    accept = g_fb_trust_boot_time;
    if (accept) { g_clk_sod = sod; g_clk_us = t_rx; g_clk_valid = 1; }
}

static void fallback_update(const GPStimeContext *gps, uint64_t now_us) {
#if JAWBONE_FALLBACK_TX
    uint8_t want = (!gps->_time_data._u8_is_solution_active &&
                    g_mission.nofix_accum_us >= FALLBACK_NOFIX_US &&
                    clk_is_fresh(now_us)) ? 1 : 0;
    if (want && !g_fb_active)
        printf("\n[GPS] Nessun fix da %d min: trasmissione con l'ultima posizione nota.\n", FALLBACK_NOFIX_MIN);
    if (!want && g_fb_active)
        printf("\n[GPS] Fallback terminato (fix tornato o orologio interno scaduto).\n");
    g_fb_active = want;
#else
    (void)gps; (void)now_us;
    g_fb_active = 0;
#endif
}

/* ---- interfaccia verso lo scheduler (WSPRbeacon.c) ---- */
int fallback_tx_active(void) { return g_fb_active; }

void fallback_slot_time(int *minute_digit, int *second) {
    uint32_t sod = clk_now_sod(GetUptime64());
    *minute_digit = (int)((sod / 60u) % 10u);
    *second       = (int)(sod % 60u);
}

void fallback_apply_position(GPStimeContext *gps) {
    int32_t lat = g_mission.have_last ? g_mission.last_lat_100k : (int32_t)VINCI_LAT_100K;
    int32_t lon = g_mission.have_last ? g_mission.last_lon_100k : (int32_t)VINCI_LON_100K;
    gps->_time_data._i64_lat_100k = lat;
    gps->_time_data._i64_lon_100k = lon;
}
/* =========================================================================== */

/* Passo di guardia: una volta per ciclo del loop principale (~0,5 s). */
static void mission_guard_step(GPStimeContext *gps, WSPRbeaconContext *wb) {
    (void)wb;
    if (!gps) return;

    uint64_t now_us = GetUptime64();
    uint64_t dt_us  = now_us - g_mission.last_tick_us;   // monotono nel singolo boot
    g_mission.last_tick_us = now_us;

    fallback_clock_update(gps, now_us);   /* rev.5: orologio interno per il fallback */

    if (gps->_time_data._u8_is_solution_active) {
        float   alt  = gps->_altitude;
        int     sats = gps->_time_data.sat_count;
        int64_t lat  = gps->_time_data._i64_lat_100k;
        int64_t lon  = gps->_time_data._i64_lon_100k;

        /* Ultima posizione valida e tempo senza fix */
        g_mission.last_lat_100k = (int32_t)lat;
        g_mission.last_lon_100k = (int32_t)lon;
        g_mission.have_last     = 1;
        g_mission.nofix_accum_us = 0;

        if (alt >= ALT_HIGH_THRESHOLD_M && sats >= MIN_SATS_ALT) {
            /* Quota alta: conta solo se continua per ALT_HIGH_CONFIRM_US */
            g_mission.high_accum_us += dt_us;
            if (g_mission.high_accum_us >= ALT_HIGH_CONFIRM_US) {
                g_mission.reached_7000m     = 1;
                g_mission.below_3000m_armed = 0;
                g_mission.anchor_set        = 0;
                g_mission.anchor_accum_us   = 0;
            }
        } else {
            g_mission.high_accum_us = 0;

            if (g_mission.reached_7000m && alt < ALT_LOW_THRESHOLD_M) {
                g_mission.below_3000m_armed = 1;

                if (!g_mission.anchor_set) {
                    g_mission.anchor_set      = 1;
                    g_mission.anchor_lat_100k = (int32_t)lat;
                    g_mission.anchor_lon_100k = (int32_t)lon;
                    g_mission.anchor_accum_us = 0;
                } else {
                    /* coordinate in 1e-7 gradi: 1 unita' = 0,0111 m in latitudine */
                    float coslat = cosf((float)g_mission.anchor_lat_100k * 1e-7f * DEG2RAD_F);
                    float dlat_m = fabsf((float)(lat - g_mission.anchor_lat_100k)) * 0.0111111f;
                    float dlon_m = fabsf((float)(lon - g_mission.anchor_lon_100k)) * 0.0111111f * coslat;

                    if ((dlat_m + dlon_m) > STATIONARY_MOVE_M) {
                        g_mission.anchor_lat_100k = (int32_t)lat;
                        g_mission.anchor_lon_100k = (int32_t)lon;
                        g_mission.anchor_accum_us = 0;
                    } else {
                        g_mission.anchor_accum_us += dt_us;
                        if (g_mission.anchor_accum_us >= STATIONARY_WINDOW_US) {
                            mission_persist(1);                    // stato finale su flash prima di cancellare
                            erase_everything_including_callsign(); /* non ritorna */
                        }
                    }
                }
            }
        }
    } else {
        g_mission.nofix_accum_us += dt_us;
        g_mission.high_accum_us   = 0;
    }

    fallback_update(gps, now_us);   /* rev.5: a questo punto nofix_accum_us e' aggiornato */

    mission_persist(0);   /* flash: subito sui cambi di stato, altrimenti ogni 60 s fuori dalla TX */
}

/* Comando G del menu: stato della guardia e azzeramento con conferma. */
static void mission_menu(void) {
    if (!g_mission_loaded)        /* menu aperto all'avvio, prima del loop principale */
        mission_state_load();
    printf("\n--- Guardia missione ---\n");
    printf("  Quota %.0f m confermata (volo avvenuto): %s\n", ALT_HIGH_THRESHOLD_M,
           g_mission.reached_7000m ? "SI" : "no");
    printf("  Sceso sotto %.0f m dopo il volo:        %s\n", ALT_LOW_THRESHOLD_M,
           g_mission.below_3000m_armed ? "SI" : "no");
    if (g_mission.anchor_set) {
        printf("  Punto di fermo: %s, fermo da %lu h %02lu min (cancellazione a 48 h)\n",
               get_mh(1e-7 * (double)g_mission.anchor_lat_100k, 1e-7 * (double)g_mission.anchor_lon_100k, 6),
               (unsigned long)(g_mission.anchor_accum_us / 3600000000ULL),
               (unsigned long)((g_mission.anchor_accum_us / 60000000ULL) % 60ULL));
    } else {
        printf("  Punto di fermo: non impostato\n");
    }
    if (g_mission.have_last) {
        printf("  Ultima posizione valida: %s (lat %.5f lon %.5f), senza fix da %lu min\n",
               get_mh(1e-7 * (double)g_mission.last_lat_100k, 1e-7 * (double)g_mission.last_lon_100k, 6),
               1e-7 * (double)g_mission.last_lat_100k, 1e-7 * (double)g_mission.last_lon_100k,
               (unsigned long)(g_mission.nofix_accum_us / 60000000ULL));
    } else {
        printf("  Ultima posizione valida: nessuna\n");
    }
#if JAWBONE_FALLBACK_TX
    {
        uint64_t nf = g_mission.nofix_accum_us;
        uint64_t age = g_clk_valid ? (GetUptime64() - g_clk_us) : 0;
        printf("  Fallback senza fix: %s\n", g_fb_active ? "ATTIVO (trasmette l'ultima posizione nota)" : "non attivo");
        printf("    senza fix da %lu h %02lu min (soglia %d min); orologio interno: %s",
               (unsigned long)(nf / 3600000000ULL), (unsigned long)((nf / 60000000ULL) % 60ULL), FALLBACK_NOFIX_MIN,
               !g_clk_valid ? "non sincronizzato (serve un fix dopo l'avvio)"
                            : (age <= FALLBACK_CLOCK_MAX_US ? "valido" : "SCADUTO"));
        if (g_clk_valid)
            printf(", sincronizzato %lu min fa (limite %d h)", (unsigned long)(age / 60000000ULL), FALLBACK_CLOCK_MAX_H);
        printf("\n    posizione trasmessa: %s\n", g_mission.have_last ? "ultima nota" : "Vinci " VINCI_LOCATOR6 " (nessun fix dall'accensione)");
    }
#else
    printf("  Fallback senza fix: disattivato in compilazione\n");
#endif
    printf("  Flash: prossimo slot %lu, sequenza %lu\n",
           (unsigned long)g_mission_slot_next, (unsigned long)g_mission_seq);

    printf("\nAzzerare lo stato della guardia (prima di un nuovo lancio)? Premi Y per confermare: ");
    int c = PICO_ERROR_TIMEOUT;
    absolute_time_t limite = make_timeout_time_ms(30000);
    while (!time_reached(limite)) {
        watchdog_update();
        c = getchar_timeout_us(1000000);
        if (c != PICO_ERROR_TIMEOUT) break;
    }
    if (c == 'Y' || c == 'y') {
        mission_reset();
        printf("Y\nStato della guardia azzerato.\n");
    } else {
        printf("\nNessuna modifica.\n");
    }
}
/* >>> FINE MODIFICA <<< */


void hardfault_handler_c(uint32_t *stack) {
    watchdog_hw->scratch[0] = 0xDEADBEEF;
    watchdog_hw->scratch[1] = stack[6]; // PC at time of fault
    watchdog_hw->scratch[2] = stack[5]; // LR at time of fault
    watchdog_enable(100, 1);
    for(;;) {}
}

__attribute__((naked)) void isr_hardfault(void) {
    __asm volatile (
        "movs r0, #4\n"
        "mov  r1, lr\n"
        "tst  r0, r1\n"
        "beq  1f\n"
        "mrs  r0, psp\n"
        "b    hardfault_handler_c\n"
        "1:\n"
        "mrs  r0, msp\n"
        "b    hardfault_handler_c\n"
    );
}


int main()
{
	
	StampPrintf("\n");DoLogPrint(); srand((unsigned int)time(NULL));// needed asap to wake up the USB stdio port (because StampPrintf includes stdio_init_all();). why though?
	for (int i=0;i < 5;i++) {printf("*");sleep_ms(100);}

	if (watchdog_hw->scratch[0] == 0xDEADBEEF) {
		had_crash = 1;
		crash_pc  = watchdog_hw->scratch[1];
		crash_lr  = watchdog_hw->scratch[2];
		watchdog_hw->scratch[0] = 0;
	}

	/* rev.4: il programma deve stare sotto la NVRAM (FLASH_TARGET_OFFSET = 256 KB). Oltre,
	   le scritture di configurazione, log e guardia sovrascriverebbero il codice stesso. */
	{
		extern char __flash_binary_end;
		const uint32_t prog_bytes = (uint32_t)((uintptr_t)&__flash_binary_end - XIP_BASE);
		if (prog_bytes > FLASH_TARGET_OFFSET) {
			for (;;) {
				printf("\nERRORE: programma di %lu byte oltre il limite di %lu: avvio bloccato, nessuna scrittura in flash.\n",
				       (unsigned long)prog_bytes, (unsigned long)FLASH_TARGET_OFFSET);
				sleep_ms(2000);
			}
		}
	}

	read_NVRAM();				//reads values of _callsign,  _verbosity etc from NVRAM. MUST READ THESE *BEFORE* InitPicoPins
	gpio_init(LED_PIN);	gpio_set_dir(LED_PIN, GPIO_OUT); //initialize LED output
	for (int i=0;i < 40;i++)     //do some blinky on startup, allows time for power supply to stabilize before GPS unit enabled, give user chance to interrupt boot
		{gpio_put(LED_PIN, 1); printf(" %d",(60-i));
		 if (i == 20 && had_crash)
				printf("\n*** CRASH DETECTED! PC=0x%08X  LR=0x%08X  (press Z in menu to recall) ***\n", crash_pc, crash_lr);
		 {int _ch=getchar_timeout_us(0); if (_ch>=0x20 && _ch<=0x7E)   //printable ASCII only — filters spurious CDC control bytes sent by terminal on connect
				{if (RfGen._pGPStime) RfGen._pGPStime->user_setup_menu_active=1;	user_interface();}}
					sleep_ms(100);gpio_put(LED_PIN, 0);sleep_ms(100);}

	if (check_data_validity()==-1)  //if data was bad, breathe LED for 15 seconds and reboot. or if user presses a key enter setup
		{
			printf("\nBAD values in NVRAM detected! will reboot in 10 seconds... press any key to enter user-setup menu..\n");
			fader=0;
			absolute_time_t _nvram_reboot_at = make_timeout_time_ms(10000);
					while (getchar_timeout_us(0)==PICO_ERROR_TIMEOUT)
						{
							 fader+=1;
							 if ((fader%5000)>(fader/100))
								 gpio_put(LED_PIN, 1);
									else
								 gpio_put(LED_PIN, 0);
							 if (time_reached(_nvram_reboot_at)) { watchdog_enable(100, 1);for(;;) {} }
						}
			if (RfGen._pGPStime) RfGen._pGPStime->user_setup_menu_active=1;
			user_interface();
		}
	process_chan_num(); //sets minute/lane/id from chan number. usually redundant at this point, but can't hurt

	{int _ch=getchar_timeout_us(0); if (_ch>=0x20 && _ch<=0x7E)
		{
		if (RfGen._pGPStime) RfGen._pGPStime->user_setup_menu_active=1;
		user_interface();
		}
	}
		
	set_sys_clock_khz( Main_System_Clock_Speed* 1000, true);
	
	InitPicoPins();			// Sets GPIO pins roles and directions and also ADC for voltage and temperature measurements (NVRAM must be read BEFORE this, otherwise dont know how to map IO)
	I2C_init();
    printf("\nThe JAWBONE version: %s %s\nWSPR beacon init ..",__DATE__ ,__TIME__);	//messages are sent to USB serial port, 115200 baud
	int band_as_int=_band[0]-'A';   
	XMIT_FREQUENCY=freqs[band_as_int];
	switch(_lane[0])                             //following lines set lane frequencies for u4b operation. The center freuency for Zactkep (wspr 3) xmitions is hard set in WSPRBeacon.c to 14097100UL
		{
			case '1':XMIT_FREQUENCY-=80;break;
			case '2':XMIT_FREQUENCY-=40;break;
			case '3':XMIT_FREQUENCY+=40;break;
			case '4':XMIT_FREQUENCY+=80;break;

		}

	// Datalog mode needs only GPS, ADC, and flash — not the WSPR TX chain.
	if (_Datalog_mode[0] == '1' || _Datalog_mode[0] == '2') {
		gpio_put(VFO_ENABLE_PIN, 1);   // VFO off (active-low)
		gps_power_on();
		RfGen._pGPStime = GPStimeInitAutobaud();
		RfGen._pGPStime->Optional_Debug = (uint8_t)atoi(_Optional_Debug);
		RfGen._pGPStime->user_setup_menu_active = 0;
		RfGen._pGPStime->verbosity = (uint8_t)_verbosity[0] - '0';
		sleep_ms(100);
		datalog_loop();
		reboot_now();
	}

	 WSPRbeaconContext *pWB = WSPRbeaconInit(
        _callsign,/** the Callsign. */
        CONFIG_LOCATOR4,/**< the default QTH locator if GPS isn't used. */
        10,             /**< Tx power, dbm. */
        XMIT_FREQUENCY,
        0,           /**< the carrier freq. shift relative to dial freq. */ //not used
        RFOUT_PIN,       /**< RF output GPIO pin. */
		(uint8_t)_start_minute[0]-'0',   /**< convert ASCI digits to ints  */
		(uint8_t)_id13[0]-'0',   
		(uint8_t)_suffix[0]-'0',
		_DEXT_config,
		&RfGen
        );
    pWSPR = pWB;  //this lets things outside this routine access the WB context
    pWB->_txSched.force_xmit_for_testing = force_transmit;
	pWB->_txSched.led_mode = 0;  //0 means no serial comms from  GPS (critical fault if it remains that way)
	pWB->_txSched.verbosity=(uint8_t)_verbosity[0]-'0';       /**< convert ASCI digit to int  */
	pWB->_txSched.suffix=(uint8_t)_suffix[0]-'0';    /**< convert ASCI digit to int (value 253 if dash was entered) */
	pWB->_txSched.Optional_Debug=(uint8_t)atoi(_Optional_Debug);
	sleep_ms(100);
	RfGen._pGPStime = GPStimeInitAutobaud();
	sleep_ms(100);
	RfGen._pGPStime->Optional_Debug=(uint8_t)atoi(_Optional_Debug);
	strcpy(pWB->_txSched.id13,_id13);
	RfGen._pGPStime->user_setup_menu_active=0;
	RfGen._pGPStime->verbosity=(uint8_t)_verbosity[0]-'0';   
    int tick = 0;int tick2 = 0;int tickd = 0;  //used for timing various messages
	LED_sequence_start_time = get_absolute_time();
	watchdog_enable(5000, 1);  // 5-second watchdog; must call watchdog_update() in main loop
	if (!g_mission_loaded) mission_state_load();

    for(;;)   //loop every ~ half second
    {
		watchdog_update();
		mission_guard_step(RfGen._pGPStime, pWB);
		if (RfGen._pGPStime->_debug_print_pending) {
			RfGen._pGPStime->_debug_print_pending = 0;
			printf("%s", (char*)RfGen._pGPStime->_debug_print_buff);
		}
		onewire_read();
		I2C_read();
		/* all this stuff redundnat and unneeded
		if(WSPRbeaconIsGPSsolutionActive(pWB))
			{
				char *pgps_qth = WSPRbeaconGetLastQTHLocator(pWB);  //GET MAIDENHEAD       - this code in original fork wasnt working due to error in WSPRbeacon.c
				if(pgps_qth)
					strncpy(pWB->_pu8_locator, pgps_qth, 6);     //does full 6 char maidenhead 									 
			if (pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count > pWSPR->_txSched.max_sats_seen_today) pWSPR->_txSched.max_sats_seen_today=pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count;
			}   */     
 
		WSPRbeaconTxScheduler(pWB, YES);   
                
															if (pWB->_txSched.verbosity>=5)
															{
																	if(0 == ++tick % 20)      //every ~20 secs dumps context.  
																	 WSPRbeaconDumpContext(pWB);
															}	

															if (pWSPR->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))
																	{
																	if(0 == ++tickd % 40)      //every ~5 secs dumps context.  
																	 misc_dump(pWB);

																	}	

		if (getchar_timeout_us(0)>0)   //looks for input on USB serial port only. Note: getchar_timeout_us(0) returns a -2 (as of sdk 2) if no keypress. But if you force it into a Char type, becomes something else
			{
			RfGen._pGPStime->user_setup_menu_active=1;	
			user_interface();   
			}

		const float conversionFactor = 3.3f / (1 << 12);          //read temperature
		adc_select_input(4);	
		float adc = (float)adc_read() * conversionFactor;
		float tempC_raw = 27.0f - (adc - 0.706f) / 0.001721f;		
		if (tempC==0) tempC=tempC_raw;  //if tempC still uninitialized, preload its value
		tempC= (0.99*tempC) + (0.01*tempC_raw);  // implements a 1st order IIR lowpass filter (aka "one-line DSP")
		pWB->_txSched.temp_in_Celsius=tempC;           
		RfGen._pGPStime->temp_in_Celsius=tempC;
		
		adc_select_input(3);  //if setup correctly, ADC3 reads Vsys   // read voltage
		float volts_raw = 3*(float)adc_read() * conversionFactor;         //times 3 because of onboard voltage divider
		if (volts==0) volts=volts_raw; //if volts still uninitialized, preload its value
		volts=	(0.99*volts)+(0.01*volts_raw);	// implements a 1st order IIR lowpass filter (aka "one-line DSP")
		pWB->_txSched.voltage=volts;

 		process_TELEN_data();                          //if needed, this puts data into DEXT variables. You can remove this and set the data yourself as shown in the next few lines
				if(0 == ++tick2 % 10)      //every ~5 sec
				{
				if (pWB->_txSched.verbosity>=1) {
					double _lat = 1e-7 * (double)RfGen._pGPStime->_time_data._i64_lat_100k;
					double _lon = 1e-7 * (double)RfGen._pGPStime->_time_data._i64_lon_100k;
					char ow_buf[48] = "";
					if (number_of_onewire_devs > 0) {
						int pos = snprintf(ow_buf, sizeof(ow_buf), "(");
						for (int _i = 0; _i < number_of_onewire_devs && pos < (int)sizeof(ow_buf)-2; _i++)
							pos += snprintf(ow_buf+pos, sizeof(ow_buf)-pos, "%s%0.1f", _i?",":"", onewire_values[_i]);
						snprintf(ow_buf+pos, sizeof(ow_buf)-pos, ")");
					}
					char tx_status[48];
					WSPRbeaconGetTxStatus(pWB, tx_status, sizeof(tx_status));
					GPStimeData *_gtd = &RfGen._pGPStime->_time_data;
					char sat_buf[64];
					snprintf(sat_buf, sizeof(sat_buf), "%d used / %d view [GP:%d GL:%d GA:%d GB:%d QZ:%d]",
					         _gtd->sat_count, _gtd->sats_in_view,
					         _gtd->sats_gps, _gtd->sats_glonass,
					         _gtd->sats_galileo, _gtd->sats_beidou, _gtd->sats_qzss);
					StampPrintf("Temp: %0.1f%s  Volts: %0.1f  Alt: %0.0f  Sats: %s  Lat: %0.4f  Lon: %0.4f  Grid: %s  %s\n",
						tempU, ow_buf, volts, RfGen._pGPStime->_altitude, sat_buf,
						_lat, _lon,
						_gtd->_u8_is_solution_active ? get_mh(_lat, _lon, 6) : "------",
						tx_status);
				}
		
				handle_LED(pWB->_txSched.led_mode); 
				sleep_ms(50); 
				}
		DoLogPrint(); 	
	}
}
///////////////////////////////////
static void sleep_callback(void) {
    printf("RTC woke us up\n");
}

/*****************************************************************************************************************/
/*****************************************************************************************************************/
/*****************************************************************************************************************/
/*****************************************************************************************************************/

void process_TELEN_data(void)
{
		const float conversionFactor = 33.0f / (1 << 12);   //. the 3.3 is from vref, the 10 is to convert to volt tenths the 12 bit shift is because thats resolution of ADC
		int randomm;

		for (int i=2;i < 5;i++) //i is slot # (2,3,4)
		{			
		   switch(_DEXT_config[i-2])   //see end for traquito site scaling  
			{
				case '-':  break; //do nothing, telen chan is disabled
				case '0': 			//Minutes Since Boot, Minutes since GPS fix, GPS Valid, Sat Count (max: 1000,1000,1,60)
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){pWSPR->_txSched.minutes_since_boot,1001}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){pWSPR->_txSched.seconds_for_lock,1001}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data._u8_is_solution_active,2}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,61}; 
							break;
	
				case '1': 			//ADC 0, 1, 2 (in tenths) (max: 350, 350, 350)
							adc_select_input(0); pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							adc_select_input(1); pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							adc_select_input(2); pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							break;

				case '2': 			//bus volts ADC3 (in hundreth, scaled), Dallas 1 (and sign), sat count (max: 900,120,1,60)
							adc_select_input(3); 
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor * 3.0f * 10),901};
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){round(fabs(onewire_values[0])),121}; 					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(onewire_values[0]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,61};
							break;
							
				case '3': 			//Dallas OneWire temp 1, 2 (and signs) (max 120,1,120,1)

							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round(fabs(onewire_values[1])),121}; 					
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){(onewire_values[1]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round(fabs(onewire_values[2])),121}; 					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(onewire_values[2]<0),2}; 		//negative sign column					
							break;
				case '4': 			// Dallas OneWire temp 3, 4 (and signs) (max 120,1,120,1)

							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round(fabs(onewire_values[3])),121}; 					
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){(onewire_values[3]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round(fabs(onewire_values[4])),121}; 					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(onewire_values[4]<0),2}; 		//negative sign column					
							break;
				case '5': 			//(must be used in first DEXT slot) sends additional 4 chars of Maidenhead 
		
							//printf("chars 7-10 %d %d %d %d and as chars %c%c%c%c   \n",pWSPR->grid7,pWSPR->grid8,pWSPR->grid9,pWSPR->grid10,pWSPR->grid7,pWSPR->grid8,pWSPR->grid9,pWSPR->grid10);
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){pWSPR->grid7-'0' ,10}; 
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){pWSPR->grid8 -'0',10};
							pWSPR->telem_vals_and_ranges[i][2 ]=(v_and_r){pWSPR->grid9 -'A',24}; 
							pWSPR->telem_vals_and_ranges[i][3 ]=(v_and_r){pWSPR->grid10-'A',24}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot/10.0),101}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){(int)round(pWSPR->_txSched.seconds_for_lock/10.0),101}; 			
							break;
							
				case '6': 			//idle and xmit volts, some low res times            
		
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){ (int)round(100*pWSPR->_txSched.voltage_at_idle) ,501}; 
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){ (int)round(100*pWSPR->_txSched.voltage_at_xmit) ,501}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot/10.0),61}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(int)round(pWSPR->_txSched.seconds_for_lock/40.0),61}; 			
							
							break;

				case '7':   // "NEWSTYLE" 7 for Generic ET
		
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){pWSPR->grid7-'0' ,10}; 
							pWSPR->telem_vals_and_ranges[i][3 ]=(v_and_r){pWSPR->grid8 -'0',10};
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){pWSPR->grid9 -'A',24}; 
							pWSPR->telem_vals_and_ranges[i][2 ]=(v_and_r){pWSPR->grid10-'A',24}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot),1440}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){xmit_count,420}; 			
							break;

				case '8': 			//"NEWSTYLE" 8 for Generic ET (see end for new format as of May 2026)
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor * 3.0f * 10),600}; 									
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){pWSPR->_txSched.seconds_for_lock,6000}; //10X increase
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(int)(seconds_for_lock_previous/10),60};  //10X DECREASE, because hardly needed anyway..
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,59};
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(gps_state==2),2};  //if gps was flaky (in and out) sets the previously-known-as-deadReckoning bit to 1
							//pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){dead_reckoning,2};


							break;

				case 'A': 			//GET testing
							/*pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){0,13}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){0,200}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){0,3}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){0,1024}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){0,16}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){0,5}; 
							pWSPR->telem_vals_and_ranges[i][6]=(v_and_r){0,55}; */
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){12,13}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){199,200}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){2,3}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){1023,1024}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){15,16}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){4,5}; 
							pWSPR->telem_vals_and_ranges[i][6]=(v_and_r){54,55}; 
							
							
								//printf("slot 2 values: ");
						/*		for (int ii=0;ii < 7;ii++)
								{
									randomm= rand() % pWSPR->telem_vals_and_ranges[i][ii].range;
									//printf("%d ,",randomm);
									pWSPR->telem_vals_and_ranges[i][ii].value=randomm;
									//stuff
								}
								//printf("\n");
							*/
							
							break;

				case 'B': 			//GET testing
							/*pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){0,199}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){0,1000}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){0,501}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){0,18}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){0,21}; */
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){198,199}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){999,1000}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){500,501}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){17,18}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){20,21}; 



								//printf("slot 3 values: ");
							/*	for (int ii=0;ii < 5;ii++)
								{
									randomm= rand() % pWSPR->telem_vals_and_ranges[i][ii].range;
									//printf("%d ,",randomm);
									pWSPR->telem_vals_and_ranges[i][ii].value=randomm;
									//stuff
								}
								//printf("\n");
*/

					
							break;

			}	
		}
}

//////////////////////////////////////////////////////////////////////////////////////////////////////
void handle_LED(int led_state)
/**
 * @brief Handles setting LED to display mode.
 * 
 * @param led_state 1,2 or 3to indicate the number of LED pulses. 0 is a special case indicating serial comm failure to GPS
 */
 			//////////////////////// LED HANDLING /////////////////////////////////////////////////////////
			
			/*
			LED MODE:
				0 - no serial comms to GPS module
				1 - No valid GPS, not transmitting
				2 - Valid GPS, waiting for time to transmitt
				3 - Transmitting (GPS disabled)

				x brief pulses to indicate mode, followed by pause. 0 is special case, continous rapid blink
				there is also "breathing" to indicate corrupted NVRAM
			*/

{
 static int tik;
 uint64_t t = absolute_time_diff_us(LED_sequence_start_time, get_absolute_time());
 int i = t / 400000ULL;     //400mS total period of a LED flash

  if (led_state==0) 						//special case indicating serial comm failure from GPS. blink as rapidly as possible 
		  {
			if(0 == ++tik % 2) gpio_put(LED_PIN, 1); else gpio_put(LED_PIN, 0);     //very rapid
		  }
  else
  {
		  if (i<(led_state+1))
				{
				 if(t -(i*400000ULL) < 50000ULL)           //400mS total period of a LED flash, 50mS on pulse duration
							gpio_put(LED_PIN, 1);
				 else 
							gpio_put(LED_PIN, 0);
				}
		  if (t > 2500000ULL) 	LED_sequence_start_time = get_absolute_time();     //resets every 2.5 secs (total repeat length of led sequence).
  }
}
/////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Prints out hex listing of the settings NVRAM to stdio
 * 
 * @param buf Address of NVRAM to list
 * @param len Length of storage to list
 */
void print_buf(const uint8_t *buf, size_t len) {	

	printf(CLEAR_SCREEN);printf(BRIGHT);
	printf(BOLD_ON);printf(UNDERLINE_ON);
	printf("\nNVRAM dump: \n");printf(BOLD_OFF); printf(UNDERLINE_OFF);
 for (size_t i = 0; i < len; ++i) {
        printf("%02x", buf[i]);
        if (i % 16 == 15)
            printf("\n");
        else
            printf(" ");
    }
	printf(NORMAL);
}
////////////////////////////////////////////////////////////////////////////////////////////////////
void display_intro(void)
{
printf(CLEAR_SCREEN);
printf(CURSOR_HOME);
printf(BRIGHT);
printf("\n\n\n\n\n\n\n\n\n\n\n\n");
printf("================================================================================\n\n");printf(UNDERLINE_ON);
printf("JAWBONE (Just Another Wspr Beacon Of Noisy Electronics) by KC3LBR,  version: %s %s\n\n",__DATE__ ,__TIME__);printf(UNDERLINE_OFF);printf(NORMAL); 
printf("Instructions and source: https://github.com/EngineerGuy314/JAWBONE\n");
printf("Consult https://traquito.github.io/channelmap/ to find and reserve an open channel \n\n");printf(BRIGHT);printf(UNDERLINE_ON);
printf("BAND ENUMERATION:\n");printf(UNDERLINE_OFF);
printf("(default is 'H' 20 Meter) F:40,G:30,H:20,I:17,J:15,K:12,L:10,M:6 \n\n");



printf("System clock: %.2f MHz (defaults to 125Mhz if interrrupted boot process) \n", clock_get_hz(clk_sys)/1000000.0);
printf("USB clock: %.2f MHz\n", clock_get_hz(clk_usb)/1000000.0);
printf("ADC clock: %.2f MHz\n", clock_get_hz(clk_adc)/1000000.0);
printf("rtc clock: %.4f MHz\n", clock_get_hz(clk_rtc)/1000000.0);
printf("ref clock: %.2f MHz\n", clock_get_hz(clk_ref)/1000000.0);
printf("Peri clock: %.2f MHz (UART,I2C, etc) GETS FORCED by the SDK TO 48MHZ whenever main sys is changed, because of reasons Grok cant explain\n", clock_get_hz(clk_peri)/1000000.0);

printf("\n================================================================================\n");

printf(RED);printf("press anykey to continue");printf(NORMAL); 
char c=getchar_timeout_us(60000000);	//wait 
printf(CLEAR_SCREEN);

}
/////////////////////////////////////////////////////////////////////////////////////////////////////////
void show_TELEN_msg()
{
printf(BRIGHT); printf(UNDERLINE_ON);
printf("\n\nGET (Generic Extended Telemetry) CONFIG:\n"); printf(UNDERLINE_OFF); printf(NORMAL);
printf("Enter 3 chars for slots 2, 3, 4.  Use '-' to disable a slot.\n");
printf("Default: '78-'   Example: '78-' = type 7 in slot 2, type 8 in slot 3, slot 4 off.\n\n");
printf(BRIGHT); printf(UNDERLINE_ON);
printf("Type  Contents\n"); printf(UNDERLINE_OFF); printf(NORMAL);
printf(" -    disabled\n");
printf(" 0    min-since-boot, min-since-GPS-fix, GPS-valid(0/1), sat-count\n");
printf(" 1    ADC0, ADC1, ADC2  (in 0.1 V units, range 0-3.5 V each)\n");
printf(" 2    bus-voltage (ADC3, 0-90.0 V), Dallas-1 temp (0-120), sign, sat-count\n");
printf(" 3    Dallas-1 temp + sign, Dallas-2 temp + sign  (0-120 deg, sign 0=pos)\n");
printf(" 4    Dallas-3 temp + sign, Dallas-4 temp + sign  (0-120 deg, sign 0=pos)\n");
printf(" 5    extended Maidenhead chars 7-10, boot-mins/10, GPS-acq-secs/10\n");
printf("      (MUST be in first slot)\n");
printf(" 6    idle-voltage*100, TX-voltage*100, boot-mins/10, GPS-acq-secs/40\n");
printf(" 7    extended Maidenhead chars 7-10, min-since-boot, TX-count\n");
printf(" 8    solar/bus-voltage, GPS-acq-secs, prev-GPS-acq-secs/10,\n");
printf("      sat-count, flaky-GPS-flag\n\n");
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Function that implements simple user interface via UART
 * 
 * For every new config variable to be added to the interface:
	1: create a global character array at top of main.c 
	2: add entry in read_NVRAM()
	3: add entry in write_NVRAM()
	4: add limit checking in check_data_validity()
	5: add limit checking in check_data_validity_and_set_defaults()
	6: add TWO entries in show_values() (to display name and value, and also to display which key is used to change it)
	7: add CASE statement entry in user_interface()
	8: Either do something with the variable locally in Main.c, or if needed elsewhere:
		-- add a member to the GPStimeContext or WSPRbeaconContext structure
		-- add code in main.c to move the data from the local _tag to the context structure
		-- do something with the data elsewhere in the program
 */
void user_interface(void)                                //called if keystroke from terminal on USB detected during operation.
{
int c;
char str[10];
gpio_put(GPS_ENABLE_PIN,1);gpio_put(VFO_ENABLE_PIN,1);
sleep_ms(100);
gpio_put(LED_PIN, 1); //LED on.	

display_intro();
printf(CLEAR_SCREEN);
show_values();          /* shows current VALUES  AND list of Valid Commands */

    for(;;)
	{
		printf(UNDERLINE_ON);printf(BRIGHT);
		printf("\nEnter the command (X,C,S,U,B,V,T,F,O,Z,G):");printf(UNDERLINE_OFF);printf(NORMAL);
		{
			absolute_time_t _menu_deadline = make_timeout_time_ms(60000);
			c = PICO_ERROR_TIMEOUT;
			while (!time_reached(_menu_deadline)) {
				watchdog_update();
				c = getchar_timeout_us(1000000);
				if (c != PICO_ERROR_TIMEOUT) break;
			}
		}
		printf("%c\n", c);
		if (c==PICO_ERROR_TIMEOUT) {printf(CLEAR_SCREEN);printf("\n\n TIMEOUT WAITING FOR INPUT, REBOOTING FOR YOUR OWN GOOD!\n");sleep_ms(100);watchdog_enable(100, 1);for(;;)	{}}
		if (c>90) c-=32; //make it capital either way
		switch(c)
		{
			case 'X':printf(CLEAR_SCREEN);printf("\n\nGOODBYE");watchdog_enable(100, 1);for(;;)	{}
			case 'G':mission_menu(); break;   /* rev.4: stato e azzeramento della guardia missione */
			//case 'R':printf(CLEAR_SCREEN);printf("\n\nCorrupting data..");strncpy(_callsign,"!^&*(",6);write_NVRAM();watchdog_enable(100, 1);for(;;)	{}  //used for testing NVRAM check on boot feature
			case 'C':get_user_input("Enter callsign: ",_callsign,sizeof(_callsign)); convertToUpperCase(_callsign); write_NVRAM(); break;
			case 'S':get_user_input("Enter single digit numeric suffix: ", _suffix, sizeof(_suffix)); convertToUpperCase(_suffix); write_NVRAM(); break;
			case 'U':get_user_input("Enter U4B channel: ", _U4B_chan, sizeof(_U4B_chan)); process_chan_num(); write_NVRAM(); break;
			case 'B':get_user_input("Band (F-M): ", _band, sizeof(_band));   convertToUpperCase(_band); process_chan_num(); write_NVRAM(); break;
/*			case 'I':get_user_input("Enter id13: ", _id13,sizeof(_id13)); convertToUpperCase(_id13); write_NVRAM(); break; //still possible but not listed or recommended
			case 'M':get_user_input("Enter starting Minute: ", _start_minute, sizeof(_start_minute)); write_NVRAM(); break; //still possible but not listed or recommended. i suppose needed for when to start standalone beacon or Zachtek
			case 'L':get_user_input("Enter Lane (1,2,3,4): ", _lane, sizeof(_lane)); write_NVRAM(); break; //still possible but not listed or recommended 
*/
			case 'V':get_user_input("Verbosity level (0-9): ", _verbosity, sizeof(_verbosity)); write_NVRAM(); break;
			case 'O':get_user_input("Optional debug (0-255 bitmapped): ", _Optional_Debug, sizeof(_Optional_Debug)); write_NVRAM(); break;
			case 'T':show_TELEN_msg();get_user_input("Telemetry (GET) config: ", _DEXT_config, sizeof(_DEXT_config)-1); convertToUpperCase(_DEXT_config); write_NVRAM(); break;
			case 'D':get_user_input("Data-log mode (0=off, 1=circular, 2=stop-full, W=wipe, D=dump): ", _Datalog_mode, sizeof(_Datalog_mode));
						convertToUpperCase(_Datalog_mode);
						if (_Datalog_mode[0]=='D') { gpslog_dump_csv(); _Datalog_mode[0]='0'; }
						else if (_Datalog_mode[0]=='W') { datalog_special_functions(); _Datalog_mode[0]='0'; }
						else if (_Datalog_mode[0]=='1' || _Datalog_mode[0]=='2') {
							get_user_input("Sleep between samples in minutes (1-999): ", _Datalog_sleep_minutes, sizeof(_Datalog_sleep_minutes));
							if ((atoi(_Datalog_sleep_minutes)<1) || (atoi(_Datalog_sleep_minutes)>999)) strcpy(_Datalog_sleep_minutes,"20");
						}
						write_NVRAM();
						break;

			//case 'K':get_user_input("Klock speed: ", _Klock_speed, sizeof(_Klock_speed)); write_NVRAM(); break;
			
			case 'F':
				printf("Fixed Frequency output (antenna tuning mode). Enter frequency (for example 14.097) or 0 for exit.\n\t");
				char _tuning_freq[12];
				float frequency;
				while(1)
				{
					get_user_input("Frequency to generate (MHz):  ", _tuning_freq, sizeof(_tuning_freq));  //blocking until next input
					frequency = 1000000*atof(_tuning_freq);
					if (!frequency) {break;}
					InitPicoPins();			// Sets GPIO pins roles and directions and also ADC for voltage and temperature measurements (NVRAM must be read BEFORE this, otherwise dont know how to map IO)
					gpio_put(VFO_ENABLE_PIN,0);  //turns on VFO
					I2C_init();sleep_ms(2);
					printf("Generating %f Hz.   Press any key to stop. \n", frequency);
					si5351aSetFrequency((uint64_t)(frequency*(uint64_t)100));
					do { watchdog_update(); c = getchar_timeout_us(1000000); } while (c == PICO_ERROR_TIMEOUT);
					getchar_timeout_us(10000); // drain possible CR/LF pair
					si5351_stop();				
					gpio_put(VFO_ENABLE_PIN,1);  //turns off VFO										
					break;
				}
				break;

			/*case '<': {printf("< was pressed");InitPicoPins();gpio_put(VFO_ENABLE_PIN,0);I2C_init();sleep_ms(2);si5351aSetFrequency(1400000000);} break;
			case '>': {printf("> was pressed");InitPicoPins();gpio_put(GPS_ENABLE_PIN,0);} break;
			case '?': {printf("? was pressed");InitPicoPins();gpio_put(VFO_ENABLE_PIN,1);gpio_put(GPS_ENABLE_PIN,1);} break;
			case 'M': {	InitPicoPins();		gpio_put(GPS_ENABLE_PIN,0);		gpio_put(VFO_ENABLE_PIN,0);I2C_init();sleep_ms(2);si5351aSetFrequency(1400000000);} break;*/
			case 'Z':
				if (had_crash)
					printf("\nLast crash: PC=0x%08X  LR=0x%08X\n", crash_pc, crash_lr);
				else
					printf("\nNo crash recorded.\n");
				break;
			case 13:  break;
			case 10:  break;
			default: printf(CLEAR_SCREEN); printf("\nYou pressed: %c - (0x%02x), INVALID choice!! ",c,c);sleep_ms(1000);break;
		}
		check_data_validity_and_set_defaults();
		show_values();
	}
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Reads part of the program memory where the user settings are saved
 * prints hexa listing of data and calls function which check data validity
 * 
 */
void read_NVRAM(void)
{
const uint8_t *flash_target_contents = (const uint8_t *) (XIP_BASE + FLASH_TARGET_OFFSET); //a pointer to a safe place after the program memory

if (flash_target_contents[11] >= '1')   // verbosity offset 11; only dump if >= 1
    print_buf(flash_target_contents, FLASH_PAGE_SIZE); //256

strncpy(_callsign, flash_target_contents, 6);
strncpy(_id13, flash_target_contents+6, 2);
strncpy(_start_minute, flash_target_contents+8, 1);
strncpy(_lane, flash_target_contents+9, 1);
strncpy(_suffix, flash_target_contents+10, 1);
strncpy(_verbosity, flash_target_contents+11, 1);
//strncpy(_Optional_Debug, flash_target_contents+12, 1); MOVED TO END BNECAUSE IT SBIGGER NOW
//offset 13 unused (was custom_PCB, removed)
strncpy(_DEXT_config, flash_target_contents+14, 4); //only needs 3, kept at 4 for historical ease
//offset 18 unused (was battery_mode/low_power_mode, removed — '0'=normal '1'=low power)
strncpy(_Klock_speed, flash_target_contents+19, 3); _Klock_speed[3]=0; //null terminate cause later will use atoi
Main_System_Clock_Speed = atoi(_Klock_speed);  // was hardcoded for Kazu PLL method at 48
strncpy(_Datalog_mode, flash_target_contents+22, 1);
strncpy(_U4B_chan, flash_target_contents+23, 3); _U4B_chan[3]=0; //null terminate cause later will use atoi
//offset 26 unused (was band_hop, removed — '0'=off '1'=auto-rotate bands each TX cycle)
strncpy(_band, flash_target_contents+27, 1);
strncpy(_Optional_Debug, flash_target_contents+28, 3); _Optional_Debug[3]=0;
strncpy(_Datalog_sleep_minutes, flash_target_contents+31, 3); _Datalog_sleep_minutes[3]=0;
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Writes the user entered data into NVRAM
 * 
 */
void write_NVRAM(void)
{
    uint8_t data_chunk[FLASH_PAGE_SIZE];  //256 bytes

	strncpy(data_chunk,_callsign, 6);
	strncpy(data_chunk+6,_id13,  2);
	strncpy(data_chunk+8,_start_minute, 1);
	strncpy(data_chunk+9,_lane, 1);
	strncpy(data_chunk+10,_suffix, 1);
	strncpy(data_chunk+11,_verbosity, 1);
	//strncpy(data_chunk+12,_Optional_Debug, 1);  MOVED TO END BECAUSE ITS BIGGER NOW
	//offset 13 unused (was custom_PCB, removed)
	strncpy(data_chunk+14,_DEXT_config, 4);  //only needs 3, kept at 4 for historical ease
	//offset 18 unused (was battery_mode, removed)
	strncpy(data_chunk+19,_Klock_speed, 3);
	strncpy(data_chunk+22,_Datalog_mode, 1);
	strncpy(data_chunk+23,_U4B_chan, 3);
	//offset 26 unused (was band_hop, removed)
	strncpy(data_chunk+27,_band, 1);
	strncpy(data_chunk+28,_Optional_Debug, 3);
	strncpy(data_chunk+31,_Datalog_sleep_minutes, 3);

	uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(FLASH_TARGET_OFFSET, FLASH_SECTOR_SIZE);  //a "Sector" is 4096 bytes             FLASH_TARGET_OFFSET,FLASH_SECTOR_SIZE,FLASH_PAGE_SIZE = 040000x, 4096, 256
	flash_range_program(FLASH_TARGET_OFFSET, data_chunk, FLASH_PAGE_SIZE);  //writes 256 bytes (one "page") (16 pages per sector)
	restore_interrupts (ints);												//you could theoretically write 16 pages at once (a whole sector)

}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Checks validity of user settings and if something is wrong, it sets "factory defaults"
 * This is ONLY called when explicitly enterring the user-setup menu. It will NOT be called, and no values will be changed, on regular reboot
 * this is to give a bad EEPROM read in morning a chance to reboot and still work correctly
 */
void check_data_validity_and_set_defaults(void)
{
//do some basic plausibility checking on data, set reasonable defaults if memory was uninitialized
	if ( ((_callsign[0]<'A') || (_callsign[0]>'Z')) && ((_callsign[0]<'0') || (_callsign[0]>'9'))    ) {   strncpy(_callsign,"AB1CDE",6);     ; write_NVRAM();}
	if ( ((_suffix[0]<'0') || (_suffix[0]>'9')) && (_suffix[0]!='X') ) {_suffix[0]='-'; write_NVRAM();} //by default, disable zachtek suffix
	if ( (_id13[0]!='0') && (_id13[0]!='1') && (_id13[0]!='Q')&& (_id13[0]!='-')) {strncpy(_id13,"Q0",2); write_NVRAM();}
	if ( (_start_minute[0]!='0') && (_start_minute[0]!='2') && (_start_minute[0]!='4')&& (_start_minute[0]!='6')&& (_start_minute[0]!='8')) {_start_minute[0]='0'; write_NVRAM();}
	if ( (_lane[0]!='1') && (_lane[0]!='2') && (_lane[0]!='3')&& (_lane[0]!='4')) {_lane[0]='2'; write_NVRAM();}
	if ( (_verbosity[0]<'0') || (_verbosity[0]>'9')) {_verbosity[0]='1'; write_NVRAM();} //set default verbosity to 1
	if ( (atoi(_Optional_Debug)<0) || (atoi(_Optional_Debug)>255)) {strcpy(_Optional_Debug,"0"); _Optional_Debug[1]=0;write_NVRAM();}
	if (atoi(_Optional_Debug)==0) {strcpy(_Optional_Debug,"0"); _Optional_Debug[1]=0;}  //this is an anti-stupid in case _Optional_Debug has alpha (non numeric) content. atoi still evalues any alpha as zero, this makes damn sure that if its zero, its really a zero character in the variable. Doesnt do write_NVRAM, because somethig else will prolly do it anyway.
	if ( (_DEXT_config[0]!='-') && ((_DEXT_config[0]<'0') || (_DEXT_config[0]>'F'))) {strncpy(_DEXT_config,"78-",3); write_NVRAM();}
	if ( (atoi(_Klock_speed)<5) || (atoi(_Klock_speed)>300)) {strcpy(_Klock_speed,"18"); write_NVRAM();}
	if ( (atoi(_U4B_chan)<0) || (atoi(_U4B_chan)>599)) {strcpy(_U4B_chan,"599"); write_NVRAM();}
	if ( (_Datalog_mode[0]!='0') && (_Datalog_mode[0]!='1') && (_Datalog_mode[0]!='2') && (_Datalog_mode[0]!='D') && (_Datalog_mode[0]!='W')) {_Datalog_mode[0]='0'; write_NVRAM();}
	if ( (atoi(_Datalog_sleep_minutes)<1) || (atoi(_Datalog_sleep_minutes)>999)) {strcpy(_Datalog_sleep_minutes,"20"); write_NVRAM();}
	if ( (_band[0]<'F') || (_band[0]>'M')) {_band[0]='H'; write_NVRAM();}

//certain modes have been locked out; force safe values regardless of NVRAM content
strcpy(_Klock_speed,"18");
_suffix[0]='-';  //removed type-3 (zachtek mode) Dec 202
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Checks validity of user settings and returns -1 if something wrong. Does NOT set defaults or alter NVRAM.
 * 
 */
int check_data_validity(void)
{
int result=1;
//do some basic plausibility checking on data
	if ( ((_callsign[0]<'A') || (_callsign[0]>'Z')) && ((_callsign[0]<'0') || (_callsign[0]>'9'))    ) { result=-1;}
	if ( ((_suffix[0]<'0') || (_suffix[0]>'9')) && (_suffix[0]!='-') && (_suffix[0]!='X') ) { result=-1;}
	if ( (_id13[0]!='0') && (_id13[0]!='1') && (_id13[0]!='Q')&& (_id13[0]!='-')) { result=-1;}
	if ( (_start_minute[0]!='0') && (_start_minute[0]!='2') && (_start_minute[0]!='4')&& (_start_minute[0]!='6')&& (_start_minute[0]!='8')) { result=-1;}
	if ( (_lane[0]!='1') && (_lane[0]!='2') && (_lane[0]!='3')&& (_lane[0]!='4')) { result=-1;}
	if ( (_verbosity[0]<'0') || (_verbosity[0]>'9')) { result=-1;}
	if ( (atoi(_Optional_Debug)<0) || (atoi(_Optional_Debug)>255)) { result=-1;}
	if ( ((_DEXT_config[0]<'0') || (_DEXT_config[0]>'F'))&& (_DEXT_config[0]!='-')) { result=-1;}
	if ( (atoi(_Klock_speed)<5) || (atoi(_Klock_speed)>300)) { result=-1;}
	if ( (_Datalog_mode[0]!='0') && (_Datalog_mode[0]!='1') && (_Datalog_mode[0]!='2') && (_Datalog_mode[0]!='D') && (_Datalog_mode[0]!='W')) { result=-1;}
	if ( (atoi(_Datalog_sleep_minutes)<1) || (atoi(_Datalog_sleep_minutes)>999)) { result=-1;}
	if ( (atoi(_U4B_chan)<0) || (atoi(_U4B_chan)>599)) { result=-1;}
	if ( (_band[0]<'F') || (_band[0]>'M')) { result=-1;}

return result;
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Function that writes out the current set values of parameters
 * 
 */
void show_values(void) /* shows current VALUES  AND list of Valid Commands */
{
check_data_validity_and_set_defaults(); //added may 2025, will this cause problems? with fresh out of box pico?

int band_as_int=_band[0]-'A';
printf("JAWBONE (Just Another Wspr Beacon Of Noisy Electronics) by KC3LBR,  version (new CT may 2026): %s %s\n\n",__DATE__ ,__TIME__);
printf(UNDERLINE_ON);printf(BRIGHT);
printf("\n\nCurrent values:\n");printf(UNDERLINE_OFF);printf(NORMAL);

printf("\n\tCallsign:%s\n\t",_callsign);
printf("U4b channel:%s",_U4B_chan);
printf(" (Id13:%s",_id13);
printf(" Start Minute:%s",_start_minute);
printf(" Lane:%s)\n\t",_lane);
printf("Band:%s (%d Hz)\n\t",_band,freqs[band_as_int]);
printf("Verbosity:%s\n\t",_verbosity);
printf("Optional debug:%s\n\t",_Optional_Debug);
printf("Telemetry config:%s   (please set to '---' if unused)\n",_DEXT_config);
{
    uint32_t gl_used, gl_total;
    gpslog_stats(&gl_used, &gl_total);
    printf("Datalog mode:%s  sleep:%s min  [GPS log: %lu / %lu records  (%.0f KB / %.0f KB used)]\n\t",
           _Datalog_mode, _Datalog_sleep_minutes,
           (unsigned long)gl_used, (unsigned long)gl_total,
           (double)gl_used  * GPSLOG_RECORD_BYTES / 1024.0,
           (double)gl_total * GPSLOG_RECORD_BYTES / 1024.0);
}

							printf(UNDERLINE_ON);printf(BRIGHT);
printf("VALID commands: ");printf(UNDERLINE_OFF);printf(NORMAL);

printf("\n\n\tX: eXit configuraiton and reboot\n\tC: change Callsign (6 char max)\n\t");
printf("U: change U4b channel # (0-599)\n\t");
printf("B: change Band F:40,G:30,H:20,I:17,J:15,K:12,L:10,M:6\n\t");
printf("V: Verbosity level (0 for no messages, 9 for too many) \n\t");
printf("O: Optional debug functions (bitmapped 0 - 255) \n\t");
printf("T: generic extended Telemetry config\n\t");
printf("D: Datalog mode (0=off, 1=circular, 2=stop-full, W=wipe, D=dump)\n\t");
printf("F: Frequency output (antenna tuning mode)\n\t");
printf("Z: show last crash info\n\t");
printf("G: guardia missione (stato / azzeramento prima del lancio)\n\t");

}
/**
 * @brief Converts string to upper case
 * 
 * @param str string to convert
 * @return No return value, string is converted directly in the parameter *str  
 */
void convertToUpperCase(char *str) {
    while (*str) {
        *str = toupper((unsigned char)*str);
        str++;
    }
}
/**
 * @brief Initializes Pico pins
 * 
 */
void InitPicoPins(void)
{
/*  gpio_init(18); 
	gpio_set_dir(18, GPIO_OUT); //GPIO 18 used for fan control when testing TCXO stability */

			gpio_for_onewire=ONEWIRE_bus_pin_pcb;			
			gpio_init(GPS_ENABLE_PIN); gpio_set_dir(GPS_ENABLE_PIN, GPIO_OUT); //initialize GPS enable output (INVERSE LOGIC on custom PCB, so just initialize it, leave it at zero state)	
			gpio_init(VFO_ENABLE_PIN); gpio_set_dir(VFO_ENABLE_PIN, GPIO_OUT); //initialize VFO synth enable output (INVERSE LOGIC on custom PCB)
			gpio_put(GPS_ENABLE_PIN,1);
			gpio_put(VFO_ENABLE_PIN,1);
			//this turn them BOTH off, must turn on later as needed
	
	dallas_setup();  //configures one-wire interface. Enabled pullup on one-wire gpio. must do this here, in case they want to use analog instead, because then pullup needs to be disabled below.
	for (int i=0;i < 3;i++)   //init ADC(s) as needed for TELEN
		{			
/* 		removed (temporarily) Jane 2025 because 0 1 and 2 are used for custome DEXT messages, NOT actual ADC channel reads. ADC chan initiation needs to be done if/when you use a DEXt that includes analog. I dont think thats implemented yet

		 switch(_DEXT_config[i])
			{
				case '-':  break; //do nothing, telen chan is disabled
				case '0': gpio_init(26);gpio_set_dir(26, GPIO_IN);gpio_set_pulls(26,0,0);break;
				case '1': gpio_init(27);gpio_set_dir(27, GPIO_IN);gpio_set_pulls(27,0,0);break;
				case '2': gpio_init(28);gpio_set_dir(28, GPIO_IN);gpio_set_pulls(28,0,0);break; 
			}
			*/
		}
	
	gpio_init(PICO_VSYS_PIN);  		//Prepare ADC 3 to read Vsys
	gpio_set_dir(PICO_VSYS_PIN, GPIO_IN);
	gpio_set_pulls(PICO_VSYS_PIN,0,0);
    adc_init();
    adc_set_temp_sensor_enabled(true); 	//Enable the onboard temperature sensor

}


void I2C_init(void)   
{
	
	sleep_ms(5);
	

	i2c_init(i2c0, 100 * 1000); 			 //init at 100kHz
    gpio_set_function(0, GPIO_FUNC_I2C);     //i2c1 on gpio 2 and 3
    gpio_set_function(1, GPIO_FUNC_I2C);
    gpio_pull_up(0);
    gpio_pull_up(1);
	
/*   //scanning bus example
  printf("Scanning I2C bus...\n");
	uint8_t dummy = 0;
	for (uint8_t addr = 1; addr < 127; addr++) {
		int ret = i2c_write_blocking(i2c0, addr, &dummy, 1, false);
		if (ret >= 0) {
			printf("Found device at 0x%02X\n", addr);
		}
	}
    printf("Scan complete.\n"); */

//writing a register example
/*
	uint8_t i2c_buf[6];
    uint8_t config_buf[2];
	uint8_t write_config_buf[2];
    uint8_t reg; 
	config_buf[0]=26;  
	config_buf[1]=3;  
	i2c_write_blocking(i2c0, SI5351_ADDR, config_buf, 2, false);  
*/

/*   //Reading a bunch of regs example
for (uint8_t gar = 1; gar < 50; gar++) {

    // Write the register address we want to read
	config_buf[0]=gar;  
	i2c_write_blocking(i2c0, SI5351_ADDR, config_buf, 1, true);  // fails
    // Read 1 byte from the register
    i2c_read_blocking(i2c0, SI5351_ADDR, i2c_buf, 1, false);
	printf("register %d:  %d\n",	config_buf[0],i2c_buf[0]);
} */
	
		//this was used for testing HMC5883L compass module. keeping it here as a template for future I2C use
   /* i2c_init(i2c_default, 100 * 1000);
    gpio_set_function(20, GPIO_FUNC_I2C);    //pins 20 and 21 for original Pi PIco  (20 Data, 21 Clk) , Custom PCB will use gpio 0,1 instead
    gpio_set_function(21, GPIO_FUNC_I2C);
    gpio_pull_up(20);
    gpio_pull_up(21);

	uint8_t i2c_buf[6];
    uint8_t config_buf[2];
	uint8_t write_config_buf[2];
	uint8_t reg;
	#define ADDR _u(0x1E)   //address of compass module

    config_buf[0] = 0x00; //config register A	
    config_buf[1] =0b00100;  //1.5Hz max update rate
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    config_buf[0] = 0x01; //config register B	
    config_buf[1] =0b00000000;  //max gain
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    config_buf[0] = 0x02; //Mode register
    config_buf[1] =0x00;  //normal mode
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    printf("Done I2C config \n");
*/
}
void I2C_read(void)  //this was used for testing HMC5883L compass module. keeping it here as a template for future I2C use
{
	/*
	write_config_buf[0]=0x3;  											//reg number to start reading at
	i2c_write_blocking(i2c_default, ADDR, write_config_buf , 1, true);  // send 3 to tell it we about to READ from register 3, and keep Bus control true
    i2c_read_blocking(i2c_default, ADDR, i2c_buf, 6, false);            //reads six bytes of registers, starting at address you used above
	int16_t x_result = (int16_t)((i2c_buf[0]<<8)|i2c_buf[1]);           //not bothering with Z axis, because assume sensor board is horizontal
	int16_t y_result = (int16_t)((i2c_buf[4]<<8)|i2c_buf[5]);
	printf("X: %d\n Y: %d\n",x_result,y_result);    //to make a useful "compass", you would need to keep track of max/min X,y values, scale them against those limits, take ratio of the two scaled values, and that corresponds to heading. direction (to direction)
	*/
}

void onewire_read()
{
                if ((ow_read(&one_wire_interface) != 0)&&(number_of_onewire_devs>0))   //if conversions ready, read it
				{
                // read the result from each device                   
                for (int i = 0; i < number_of_onewire_devs; i += 1) 
					{				
						ow_reset (&one_wire_interface);
						ow_send (&one_wire_interface, OW_MATCH_ROM);
							for (int b = 0; b < 64; b += 8) {
								ow_send (&one_wire_interface, OW_romcodes[i] >> b);
							   }
						ow_send (&one_wire_interface, DS18B20_READ_SCRATCHPAD);
						int16_t temp = 0;
						temp = ow_read (&one_wire_interface) | (ow_read (&one_wire_interface) << 8);
						if (temp!=-1)
						onewire_values[i]= 32.0 + ((temp / 16.0)*1.8);
						else printf("\nOneWire device read failure!! re-using previous value\n");
						//printf ("\t%d: %f", i,onewire_values[i]);
					}
					  // start temperature conversion in parallel on all devices so they will be ready for the next time i try to read them
					  // (see ds18b20 datasheet)
					  ow_reset (&one_wire_interface);
					  ow_send (&one_wire_interface, OW_SKIP_ROM);
					  ow_send (&one_wire_interface, DS18B20_CONVERT_T);
				}

}
//sets up OneWire interface
void dallas_setup() {  

    PIO pio = pio0;
    uint offset;
	gpio_init(gpio_for_onewire);
	gpio_pull_up(gpio_for_onewire);  //with this you dont need external pull up resistor on data line (phantom power still won't work though)

    // add the program to the PIO shared address space
    if (pio_can_add_program (pio, &onewire_program)) {
        offset = pio_add_program (pio, &onewire_program);
		
		if (ow_init (&one_wire_interface, pio, offset, gpio_for_onewire))  // claim a state machine and initialise a driver instance
		 {
            // find and display 64-bit device addresses

            number_of_onewire_devs = ow_romsearch (&one_wire_interface, OW_romcodes, maxdevs, OW_SEARCH_ROM);

            printf("Found %d one-wire (dallas) temp sensors\n", number_of_onewire_devs);      
            for (int i = 0; i < number_of_onewire_devs; i += 1) {
                printf("\t%d: 0x%llx\n", i, OW_romcodes[i]);
            }
            putchar ('\n');
         
		  // start temperature conversion in parallel on all devices right now so the values will be ready to read as soon as i try to
          // (see ds18b20 datasheet)
          ow_reset (&one_wire_interface);
          ow_send (&one_wire_interface, OW_SKIP_ROM);
          ow_send (&one_wire_interface, DS18B20_CONVERT_T);

		} else	puts ("could not initialise the onewire driver");
     }
}
/////////////////////////////////////////////////////////////////////////////////////////////////
void datalog_special_functions()   //this called only from user-setup menu
{
/*		FLASH_TARGET_OFFSET(0x4 0000): a pointer to a safe place after the program memory  (
		xip_base offset (0x1000 0000) only needed when READING, not writing)
	    FLASH_TARGET_OFFSET = 040000x
		FLASH_SECTOR_SIZE,   4096
		FLASH_PAGE_SIZE       256 */		

uint8_t *pointer_to_byte;
char c;
uint32_t byte_counter;
uint32_t sector_count; //65- 321  //add xip_base offset ONLY when reading, each sector is 4096 bytes. this is 1MB of data in a safe place (could go close to 2MB theoreticallY). sector 64 is where NBRAM (user settings) are
	
if (_Datalog_mode[0]=='D') //Dumps memory to usb serial port
{
			printf("About to dump...\n");

			for (sector_count=65;sector_count<(321-1);sector_count+=1)   //sector 64 is  where user settings are, so start at 65			
			{
				for (byte_counter=0;byte_counter<(FLASH_SECTOR_SIZE-1);byte_counter+=1)   
				{
					pointer_to_byte=(char *)(XIP_BASE+byte_counter+(sector_count*FLASH_SECTOR_SIZE));
					c = *pointer_to_byte;
					if (c==255) break;    //255 is uninitialized or blank					
					printf("%c",c);
				//sleep_ms(5);                     //may or may not be needed for very large transfers?
				}  
				if (c==255) break;
			}
			printf("\nDone dumping memory, zero reached at %d bytes in sector %d\n",byte_counter,sector_count);
}

if(_Datalog_mode[0]=='W')   
{
	printf("WIPING EVERYTHING in 5 seconds! press a key to abort....\n");
	int cc=getchar_timeout_us(6000000);		

  if (cc==PICO_ERROR_TIMEOUT)
  {
	printf("wiping in process, please wait...\n");
	/* rev.4: un settore alla volta, interrupt riattivati e watchdog aggiornato tra un
	   settore e l'altro (256 settori ~ 11 s: senza watchdog_update il reset da 5 s
	   interrompeva la cancellazione se il menu era aperto durante il funzionamento). */
	for (uint32_t sec = 65; sec < 321; sec++) {
		uint32_t ints_w = save_and_disable_interrupts();
		flash_range_erase(sec * FLASH_SECTOR_SIZE, FLASH_SECTOR_SIZE);
		restore_interrupts(ints_w);
		watchdog_update();
		if ((sec % 32) == 0) { printf("."); }
	}
	printf("\n");
	printf("* * * Done Wiping! * * * \n");
  }
  else	printf("Wipe aborted. Phew!\n");  
}

}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void write_to_next_avail_flash(char *text)   //text can be a literal, a pointer to char arracy, or a char array
{
uint32_t byte_counter;
uint32_t sector_count;	
uint32_t found_byte_location;
uint32_t found_sector;	
uint8_t current_sector_data[4096];		
uint8_t next_sector_data[4096];		
uint8_t *pointer_to_byte;
char c;
size_t length_of_input = strlen(text);

		for (sector_count=65;sector_count<(321-1);sector_count+=1)     //find next open spot	
			{
				for (byte_counter=0;byte_counter<(FLASH_SECTOR_SIZE-1);byte_counter+=1)   
				{
					pointer_to_byte=(char *)(XIP_BASE+byte_counter+(sector_count*FLASH_SECTOR_SIZE));
					c = *pointer_to_byte;
					if (c==255) break;    //255 is uninitialized or blank					
				}  
				if (c==255) break;
			}
	printf("found opening at byte # %d bytes in sector # 	%d\n",byte_counter,sector_count);
	found_sector=sector_count;
	found_byte_location=byte_counter;

//read the whole sector
	for (byte_counter=0;byte_counter<(FLASH_SECTOR_SIZE-1);byte_counter+=1)   
				{
					pointer_to_byte=(char *)(XIP_BASE+byte_counter+(found_sector*FLASH_SECTOR_SIZE));
					c = *pointer_to_byte;
					current_sector_data[byte_counter]=c;					
				}  

//read the entire NEXT sector (just in case wrapping is needed)
	for (byte_counter=0;byte_counter<(FLASH_SECTOR_SIZE-1);byte_counter+=1)   
				{
					pointer_to_byte=(char *)(XIP_BASE+byte_counter+((found_sector+1)*FLASH_SECTOR_SIZE));
					c = *pointer_to_byte;
					next_sector_data[byte_counter]=c;					
				}  
	
if ( (length_of_input + found_byte_location)>FLASH_SECTOR_SIZE)  //then need to wrap
				//need to span 2 sectors
			{
				for (byte_counter=found_byte_location;byte_counter<FLASH_SECTOR_SIZE;byte_counter+=1)   //first part
				{
					current_sector_data[byte_counter]= *((char *)(text+byte_counter-found_byte_location));					
				}  
				for (byte_counter=0;byte_counter<(length_of_input-(FLASH_SECTOR_SIZE-found_byte_location));byte_counter+=1)   //2nd part part
				{
					next_sector_data[byte_counter]= *((char *)(text+byte_counter + (FLASH_SECTOR_SIZE-found_byte_location)      ));					
				}
				
			}
			else
				//can fit new data in current sector
			{
				for (byte_counter=found_byte_location;byte_counter<(found_byte_location+length_of_input);byte_counter+=1)   
				{
					current_sector_data[byte_counter]= *((char *)(text+byte_counter-found_byte_location));					
				}
			}
	
	uint32_t ints = save_and_disable_interrupts();	
	flash_range_erase(FLASH_SECTOR_SIZE*found_sector,FLASH_SECTOR_SIZE);  	
	flash_range_program(FLASH_SECTOR_SIZE*found_sector, current_sector_data, FLASH_SECTOR_SIZE);  
	flash_range_erase(FLASH_SECTOR_SIZE*(1+found_sector),FLASH_SECTOR_SIZE);  
	flash_range_program(FLASH_SECTOR_SIZE*(1+found_sector), next_sector_data, FLASH_SECTOR_SIZE); 
	restore_interrupts (ints);
	
	printf("size of input string %s is: %d wrote it to byte %d in sector %d\n",text,length_of_input,found_byte_location,found_sector);

}
//////////////////////////
void datalog_loop()
{
	const float kADCscale = 3.3f / (1 << 12);
	absolute_time_t gps_wait_start;
	uint64_t t;

	printf("Entering DATA LOG LOOP. Waiting for GPS fix (up to 65 s)...\n");

	adc_select_input(4);
	float adc       = (float)adc_read() * kADCscale;
	float temp_c_f  = 27.0f - (adc - 0.706f) / 0.001721f;

	adc_select_input(3);
	float v_raw     = 3.0f * (float)adc_read() * kADCscale;

	gps_wait_start = get_absolute_time();

	do {
		t = absolute_time_diff_us(gps_wait_start, get_absolute_time());
		int _ch = getchar_timeout_us(0);
		if (_ch >= 0x20 && _ch <= 0x7E) {
			RfGen._pGPStime->user_setup_menu_active = 1;
			user_interface();
		}
	} while (t < 65000000ULL && RfGen._pGPStime->_time_data.sat_count < 4);

	uint16_t elapsed_s = (uint16_t)(t / 1000000ULL);
	bool fix_ok = RfGen._pGPStime->_time_data.sat_count >= 4;

	if (fix_ok) {
		int64_t snap_lat  = RfGen._pGPStime->_time_data._i64_lat_100k;
		int64_t snap_lon  = RfGen._pGPStime->_time_data._i64_lon_100k;
		int     snap_sats = RfGen._pGPStime->_time_data.sat_count;
		absolute_time_t t_start = get_absolute_time();
		bool confirmed = false;

		while (!confirmed && absolute_time_diff_us(t_start, get_absolute_time()) < 30000000LL) {
			sleep_ms(3000);
			int64_t new_lat  = RfGen._pGPStime->_time_data._i64_lat_100k;
			int64_t new_lon  = RfGen._pGPStime->_time_data._i64_lon_100k;
			int     new_sats = RfGen._pGPStime->_time_data.sat_count;

			float dlat_m = fabsf((float)(new_lat - snap_lat)) * 0.0111111f;
			float dlon_m = fabsf((float)(new_lon - snap_lon)) * 0.0111111f * 0.7f;
			bool moved   = (dlat_m + dlon_m) >= 100.0f;
			bool sats_up = (new_sats > snap_sats);

			if (!moved && !sats_up) {
				printf("GPS stable: sats=%d  delta=%.0f m — holding 5 s\n",
				       new_sats, dlat_m + dlon_m);
				sleep_ms(5000);
				confirmed = true;
			} else {
				printf("GPS stabilising: sats %d->%d  delta=%.0f m\n",
				       snap_sats, new_sats, dlat_m + dlon_m);
				snap_lat  = new_lat;
				snap_lon  = new_lon;
				snap_sats = new_sats;
			}
		}
	}

	GpsLogRecord rec;
	memset(&rec, 0, sizeof(rec));
	rec.lat_1e5     = (int32_t)RfGen._pGPStime->_time_data._i64_lat_100k;
	rec.lon_1e5     = (int32_t)RfGen._pGPStime->_time_data._i64_lon_100k;
	{
		float alt_offset = RfGen._pGPStime->_altitude + 1000.f;
		rec.altitude_m = (uint16_t)(alt_offset < 0.f ? 0.f : alt_offset > 65535.f ? 65535.f : alt_offset);
	}
	rec.ttf_s       = elapsed_s;
	rec.hour        = (uint8_t)RfGen._pGPStime->_time_data.hour;
	rec.minute      = (uint8_t)RfGen._pGPStime->_time_data.minute;
	rec.second      = RfGen._pGPStime->_time_data._seconds;
	rec.day         = RfGen._pGPStime->_time_data.day;
	rec.month       = RfGen._pGPStime->_time_data.month;
	rec.year        = RfGen._pGPStime->_time_data.year;
	rec.sats        = (uint8_t)RfGen._pGPStime->_time_data.sat_count;
	rec.sats_in_view = RfGen._pGPStime->_time_data.sats_in_view;
	rec.temp_c      = (int8_t)(temp_c_f < -128.f ? -128.f :
	                            temp_c_f >  127.f ?  127.f : temp_c_f);
	rec.volt_10ths  = (uint8_t)(v_raw * 10.0f + 0.5f);
	rec.flags       = fix_ok ? 1u : 0u;

	int mode = _Datalog_mode[0] - '0';   // '1'→1, '2'→2
	gpslog_append(&rec, mode);

	gpio_set_dir(GPS_ENABLE_PIN, GPIO_IN);   // let mosfet drive float
	go_to_sleep((uint32_t)atoi(_Datalog_sleep_minutes));
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void reboot_now()
{
printf("\n\nrebooting...");watchdog_enable(100, 1);for(;;)	{}
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
static void rtc_sleep_callback(void) {}

void go_to_sleep(uint32_t minutes)
{
    printf("Sleeping for %lu min.\n", (unsigned long)minutes);
    stdio_flush();

    sleep_run_from_dormant_source(DORMANT_SOURCE_XOSC);

    rtc_init();
    datetime_t t_now = { .year = 2020, .month = 1, .day = 1, .dotw = 3,
                         .hour = 0, .min = 0, .sec = 0 };
    rtc_set_datetime(&t_now);
    sleep_ms(10);

    datetime_t t_alarm = {
        .year = 2020, .month = 1, .day = 1, .dotw = 3,
        .hour = (int8_t)((minutes / 60) % 24),
        .min  = (int8_t)(minutes % 60),
        .sec  = 0
    };
    rtc_set_alarm(&t_alarm, &rtc_sleep_callback);

    clocks_hw->sleep_en0 = CLOCKS_SLEEP_EN0_CLK_RTC_RTC_BITS;
    clocks_hw->sleep_en1 = 0;

    scb_hw->scr |= M0PLUS_SCR_SLEEPDEEP_BITS;
    __wfi();
    scb_hw->scr &= ~M0PLUS_SCR_SLEEPDEEP_BITS;

    sleep_power_up();
    watchdog_enable(100, 1);
    for (;;) {}
}
////////////////////////////////////
void process_chan_num()   
{
	if ( (atoi(_U4B_chan)>=0) && (atoi(_U4B_chan)<600)) 
	{
		
		_id13[0]='1';
		if  (atoi(_U4B_chan)<200) _id13[0]='0';
		if  (atoi(_U4B_chan)>399) _id13[0]='Q';

		int id3 = (atoi(_U4B_chan) % 200) / 20;
		_id13[1]=id3+'0';
		
		int lane = (atoi(_U4B_chan) % 20) / 5;
		_lane[0]=lane+'1';

		int txSlot = atoi(_U4B_chan) % 5;
		

		_start_minute[0] = '0' + (2*((txSlot+4)%5)); //default starting minute for 20M

		if (_band[0]=='L')  //10 Meter
		_start_minute[0] = '0' + (2*((txSlot+2)%5)); 


		if (_band[0]=='F')  // 40 Meter
		_start_minute[0] = '0' + (2*((txSlot+0)%5)); 

		if (_band[0]=='G')  // 30 Meter
		_start_minute[0] = '0' + (2*((txSlot+2)%5)); 

		if (_band[0]=='I')  // 17 Meter
		_start_minute[0] = '0' + (2*((txSlot+1)%5)); 

		if (_band[0]=='J')  // 15 Meter
		_start_minute[0] = '0' + (2*((txSlot+3)%5)); 

		if (_band[0]=='K')  // 12 Meter
		_start_minute[0] = '0' + (2*((txSlot+0)%5)); 

		if (_band[0]=='M')  // 6 Meter
		_start_minute[0] = '0' + (2*((txSlot+4)%5)); 


	}
}
/**
* @note:
* Verbosity notes:
* 0: none
* 1: temp/volts every second, message if no gps
* 2: GPS status every second
* 3:          messages when a xmition started
* 4: x-tended messages when a xmition started 
* 5: dump context every 20 secs
* 6: show PPB every second
* 7: Display GxRMC and GxGGA messages
* 8: display ALL serial input from GPS module
*/

//DEXT definitions:
/*
0:
{ "name": "MinSinceBoot",      "unit": "Count",  "lowValue":   0, "highValue": 1000,    "stepSize": 1 },
{ "name": "MinSinceGPSValid",    "unit": "Count",  "lowValue":   0, "highValue": 1000,    "stepSize": 1 },
{ "name": "GPS_Valid",   "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "SatCount",       "unit": "Count",  "lowValue":   0, "highValue": 60,    "stepSize": 1 },

1:
{ "name": "ADC0",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },
{ "name": "ADC1",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },
{ "name": "ADC2",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },

2:
{ "name": "BusVolts",      "unit": "Count",  "lowValue":   0, "highValue": 900,    "stepSize": 1 },
{ "name": "DALLAS1",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas1_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "SatCount",       "unit": "Count",  "lowValue":   0, "highValue": 60,    "stepSize": 1 },


3:
{ "name": "DALLAS1",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas1_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "DALLAS2",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas2_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },

4:
{ "name": "DALLAS3",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas3_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "DALLAS4",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas4_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },

5:
{ "name": "grid_char7",   "unit": "digit",   "lowValue":   0,    "highValue": 9,    "stepSize": 1   },
{ "name": "grid_char8",   "unit": "digit",    "lowValue":   0,    "highValue":    9,    "stepSize":  1 },
{ "name": "grid_char9",   "unit": "alpha",      "lowValue":   0,    "highValue":   23,    "stepSize":  1 },
{ "name": "grid_char10",  "unit": "alpha",      "lowValue":   0,  "highValue":     23,  "stepSize":  1 },
{ "name": "since_boot",   "unit": "minutes10",    "lowValue":   0,  "highValue":     100,  "stepSize":  1 },
{ "name": "gps_aquisition",  "unit": "seconds10",  "lowValue":   0,  "highValue":     100,  "stepSize":  1 },
:5 (TWITS)
#slot 3 (DExt type 5)
grid7,Count,0,9,1,3
grid8,Count,0,9,1,3
grid8,Count,0,23,1,3
grid10,Count,0,23,1,3
sinceBoot10,Count,0,100,1,3
GPS_aqui_10,Count,0,100,1,3


7:
{ "name": "since_lock",     "unit": "secs",   "lowValue":   0,    "highValue": 3600,    "stepSize": 1   },
{ "name": "since_loss",      "unit": "secs",    "lowValue":   0,    "highValue":    3600,    "stepSize":  1   },
{ "name": "since_boot_tens",      "unit": "mins",    "lowValue":   0,    "highValue":    36,    "stepSize":  1   },


8:
{ "name": "since_boot",      "unit": "mins",  "lowValue":   0, "highValue": 6000,    "stepSize": 1 },
{ "name": "GPS_aquisition","unit": "secs","lowValue":   0, "highValue": 200,    "stepSize": 1 },
{ "name": "Vbus",   "unit": "V_hundreths",  "lowValue":   0, "highValue": 500,    "stepSize": 1 },
8: (TWITS)
#slot 4 (DExt type 0)
mins_since_boot,Count,0,6000,1,4
GPS_aqu_secs,Count,0,200,1,4
vbus,Count,0,500,1,4


 */
 
 /* as of may 2026, wsprtv format for default telen of 78- :
   https://wsprtv.com?cs=AB1ABC&ch=XXX&band=20m&start_date=2026-05-16&ct_dec=ct,s:2_240:t100,240:t101,1440:0:1,420:0:1~ct,s:3_600:0:1,6000:0:1,60:0:1,59:0:1,2:0:1&ct_labels=min_since_boot,xmit_count,solar_hv,GPS_aqui,GPS_aqui_prev,sat_cnt,flaky_gps&show_unattached
 */
 //previous to  may 2026, but still NEWSTYL CT:
 //https://wsprtv.com/?cs=AB1ABC&ch=XXX&band=20m&start_date=2026-05-16&ct_dec=ct,s:2_240:t100,240:t101,1440:0:1,420:0:1~ct,s:3_600:0:1,600:0:1,600:0:1,59:0:1,2:0:1&ct_labels=min_since_boot,xmit_count,solar_hv,GPS_aqui,GPS_aqui_prev,sat_cnt,dead_reckon&show_unattached