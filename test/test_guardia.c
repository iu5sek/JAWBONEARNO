/*
 * test_guardia.c - prove su PC della guardia missione (rev.4) di JAWBONEARNO.
 * Compila il blocco della guardia estratto da main.c con una flash simulata in RAM e
 * funzioni dell'SDK sostitutive. Esecuzione: test/run_test.sh (exit 0 = tutte superate).
 */
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#include <stdbool.h>

/* ---- flash simulata (2 MB, la programmazione puo' solo azzerare bit come quella vera) ---- */
#define PICO_FLASH_SIZE_BYTES (2u * 1024u * 1024u)
static uint8_t g_flash[PICO_FLASH_SIZE_BYTES];
#define XIP_BASE ((uintptr_t)g_flash)
static int n_erase = 0, n_program = 0;
static void flash_range_erase(uint32_t off, size_t n) { memset(g_flash + off, 0xFF, n); n_erase++; }
static void flash_range_program(uint32_t off, const uint8_t *d, size_t n) {
    for (size_t i = 0; i < n; i++) g_flash[off + i] &= d[i];
    n_program++;
}
#define FLASH_TARGET_OFFSET (256 * 1024)

/* ---- sostituti SDK ---- */
static uint64_t g_now_us = 0;
static uint64_t GetUptime64(void) { return g_now_us; }
static uint32_t save_and_disable_interrupts(void) { return 0; }
static void restore_interrupts(uint32_t s) { (void)s; }
static void watchdog_update(void) {}
static jmp_buf g_reboot;
static void watchdog_enable(uint32_t ms, int p) { (void)ms; (void)p; longjmp(g_reboot, 1); }
static int g_tx = 0;
static int WSPRbeaconIsTransmitting(void) { return g_tx; }
#define TIMER_IRQ_0 0
static void irq_set_enabled(int n, int e) { (void)n; (void)e; }
#define VFO_ENABLE_PIN 1
#define GPS_ENABLE_PIN 2
static int g_vfo = 0, g_gps = 0;
static void gpio_put(int pin, int v) { if (pin == VFO_ENABLE_PIN) g_vfo = v; if (pin == GPS_ENABLE_PIN) g_gps = v; }
static void stdio_flush(void) {}
static char *get_mh(double a, double b, int n) { (void)a; (void)b; (void)n; return "JN53LS"; }
#define PICO_ERROR_TIMEOUT (-1)
typedef uint64_t absolute_time_t;
static absolute_time_t make_timeout_time_ms(uint32_t ms) { return ms; }
static int time_reached(absolute_time_t t) { (void)t; return 1; }
static int getchar_timeout_us(uint32_t us) { (void)us; return PICO_ERROR_TIMEOUT; }
#define printf(...) ((void)0)

char _callsign[7] = "IU5SEK", _id13[3], _start_minute[2], _lane[2], _suffix[2], _verbosity[2],
     _Optional_Debug[3], _DEXT_config[5], _Klock_speed[4], _Datalog_mode[2],
     _Datalog_sleep_minutes[4], _U4B_chan[4], _band[2];

typedef struct {
    struct { uint8_t _u8_is_solution_active; int sat_count; int64_t _i64_lat_100k, _i64_lon_100k; } _time_data;
    float _altitude;
} GPStimeContext;
typedef struct { int unused; } WSPRbeaconContext;

#include "mission_block.inc"
#undef printf

/* ---- utilita' di prova ---- */
static int fallite = 0;
#define VERIFICA(cond, msg) do { if (cond) printf("  OK    %s\n", msg); \
                                 else { printf("  ERRORE %s\n", msg); fallite++; } } while (0)
static GPStimeContext gps;
static WSPRbeaconContext wb;
static void fix(double lat, double lon, float alt, int sats) {
    gps._time_data._u8_is_solution_active = 1; gps._time_data.sat_count = sats;
    gps._time_data._i64_lat_100k = (int64_t)llround(lat * 1e7);
    gps._time_data._i64_lon_100k = (int64_t)llround(lon * 1e7);
    gps._altitude = alt;
}
/* avanza il tempo con passi da 0,5 s (come il loop principale); 1 = cancellazione avvenuta */
static int avanza(uint64_t durata_s) {
    if (setjmp(g_reboot)) return 1;
    for (uint64_t t = 0; t < durata_s * 2; t++) { g_now_us += 500000; mission_guard_step(&gps, &wb); }
    return 0;
}
static void riavvio(void) { g_now_us = 0; memset(&g_mission, 0, sizeof(g_mission)); g_mission_loaded = 0; mission_state_load(); }
static void nuova_flash(void) { memset(g_flash, 0xFF, sizeof(g_flash)); strcpy(_callsign, "IU5SEK"); g_tx = 0; riavvio(); }

int main(void) {
    printf("1) Volo: la quota alta conta solo dopo 10 minuti continui\n");
    nuova_flash();
    fix(44.0, 11.0, 12000, 8); avanza(9 * 60);
    VERIFICA(!g_mission.reached_7000m, "dopo 9 min sopra 7000 m: non ancora confermata");
    avanza(2 * 60);
    VERIFICA(g_mission.reached_7000m, "dopo 11 min: quota alta confermata");

    printf("2) Un fix isolato a 8000 m a terra non arma la guardia\n");
    nuova_flash();
    fix(43.77, 10.95, 60, 8); avanza(60);
    fix(43.77, 10.95, 8000, 8); avanza(1);
    fix(43.77, 10.95, 60, 8); avanza(60);
    VERIFICA(!g_mission.reached_7000m, "glitch di quota ignorato");
    fix(43.77, 10.95, 9000, 3); avanza(15 * 60);
    VERIFICA(!g_mission.reached_7000m, "quota alta con soli 3 satelliti ignorata");

    printf("3) Atterraggio, riavvio a meta' e cancellazione dopo 2 giorni di fermo\n");
    nuova_flash();
    fix(45.0, 15.0, 12000, 8); avanza(11 * 60);
    fix(45.5, 16.0, 800, 8);   avanza(60);
    VERIFICA(g_mission.below_3000m_armed && g_mission.anchor_set, "sotto 3000 m: armata, punto di fermo impostato");
    int canc = avanza(24 * 3600);
    VERIFICA(!canc, "dopo 1 giorno: nessuna cancellazione");
    uint64_t prima = g_mission.anchor_accum_us;
    riavvio();
    VERIFICA(g_mission.anchor_set && g_mission.below_3000m_armed, "dopo il riavvio lo stato e' riletto dalla flash");
    VERIFICA(prima - g_mission.anchor_accum_us <= 60000000ULL, "tempo di fermo recuperato (perdita <= 60 s)");
    fix(45.5, 16.00005, 800, 8);   /* rumore GPS di pochi metri */
    canc = avanza(25 * 3600);
    VERIFICA(canc, "dopo altre 25 ore: cancellazione eseguita");
    VERIFICA(_callsign[0] == 0, "nominativo cancellato in RAM");
    VERIFICA(g_flash[FLASH_TARGET_OFFSET] == 0xFF, "NVRAM cancellata in flash");
    VERIFICA(g_vfo == 1 && g_gps == 1, "oscillatore e GPS spenti prima della cancellazione");
    MissionRecord r; uint32_t s;
    VERIFICA(!mission_flash_scan(&r, &s), "stato della guardia cancellato per ultimo");

    printf("4) Correzione con cos(latitudine) a 60 gradi N\n");
    nuova_flash();
    fix(60.0, 20.0, 12000, 8); avanza(11 * 60);
    fix(60.0, 20.0, 500, 8);   avanza(3600);
    uint64_t acc = g_mission.anchor_accum_us;
    fix(60.0, 20.0016, 500, 8); avanza(10);  /* 89 m reali: col vecchio 0,7 fisso sarebbero stati 124 m */
    VERIFICA(g_mission.anchor_accum_us > acc, "spostamento di 89 m: il tempo di fermo continua");
    fix(60.0, 20.0040, 500, 8); avanza(10);  /* ~134 m dal punto: oltre 100 m */
    VERIFICA(g_mission.anchor_accum_us < 60000000ULL, "spostamento oltre 100 m: tempo di fermo azzerato");

    printf("5) Scrittura interrotta a meta' (record incompleto)\n");
    nuova_flash();
    fix(44.0, 11.0, 12000, 8); avanza(11 * 60);
    fix(44.0, 11.0, 900, 8);   avanza(300);
    uint32_t seq_ok = g_mission_seq - 1, slot_ult = (g_mission_slot_next + MISSION_SLOTS - 1) % MISSION_SLOTS;
    g_flash[mission_slot_off(slot_ult) + 20] ^= 0xFF;         /* corrompe l'ultimo record */
    riavvio();
    VERIFICA(mission_flash_scan(&r, &s) && r.seq == seq_ok - 1, "si riparte dal record precedente valido");
    VERIFICA(g_mission.below_3000m_armed, "stato della guardia conservato");

    printf("6) Compatibilita' con un record scritto dalla rev.3 (bit 3 'fallback' impostato)\n");
    nuova_flash();
    MissionRecord v; memset(&v, 0, sizeof v);
    v.magic = MISSION_REC_MAGIC; v.seq = 77; v.flags = 0x1F;
    v.anchor_lat_100k = 437708333; v.anchor_lon_100k = 109583333; v.anchor_accum_s = 3600;
    v.last_lat_100k = 437700000; v.last_lon_100k = 109500000;
    v.crc = crc32_buf((const uint8_t *)&v, offsetof(MissionRecord, crc));
    uint8_t pg[256]; memset(pg, 0xFF, sizeof pg); memcpy(pg, &v, sizeof v);
    flash_range_program(mission_slot_off(5), pg, sizeof pg);
    riavvio();
    VERIFICA(g_mission.reached_7000m && g_mission.anchor_set && g_mission.have_last, "flag letti correttamente");
    VERIFICA(g_mission.anchor_accum_us == 3600ULL * 1000000ULL && g_mission_seq == 78, "durate e sequenza riprese");
    VERIFICA(mission_flags() == (MF_REACHED | MF_ARMED | MF_ANCHOR | MF_HAVE_LAST), "bit 3 ignorato");

    printf("7) Scrittura periodica rimandata durante la trasmissione\n");
    nuova_flash();
    fix(43.77, 10.95, 60, 8); avanza(5);
    int p0 = n_program; g_tx = 1; avanza(5 * 60);
    VERIFICA(n_program == p0, "5 minuti di trasmissione: nessuna scrittura periodica");
    fix(43.77, 10.95, 60, 0); gps._time_data._u8_is_solution_active = 0;
    g_mission.have_last = 0; avanza(1);   /* cambio di stato durante la TX */
    VERIFICA(n_program == p0 + 1, "cambio di stato durante la TX: scritto subito");
    g_tx = 0; avanza(61);
    VERIFICA(n_program > p0 + 1, "fine trasmissione: scrittura periodica ripresa");

    printf("8) Giro completo dell'anello (200 scritture)\n");
    nuova_flash();
    int e0 = n_erase;
    for (int i = 0; i < 200; i++) mission_persist(1);
    VERIFICA(mission_flash_scan(&r, &s) && r.seq == 200, "trovato il record piu' recente (seq 200)");
    VERIFICA(n_erase - e0 == 13, "un settore cancellato ogni 16 scritture");
    riavvio();
    VERIFICA(g_mission_seq == 201 && g_mission_slot_next == 200 % MISSION_SLOTS, "ripresa nella posizione giusta");

    printf("9) Azzeramento manuale (comando G)\n");
    mission_reset();
    VERIFICA(!mission_flash_scan(&r, &s) && !g_mission.reached_7000m, "stato cancellato in flash e in RAM");

    printf("\n%s: %d verifiche fallite\n", fallite ? "PROVE NON SUPERATE" : "TUTTE LE PROVE SUPERATE", fallite);
    return fallite ? 1 : 0;
}
