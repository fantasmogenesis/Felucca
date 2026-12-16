/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* Serial console on the CDC-ACM function (FELUCCA_CDC=1): read-only
 * diagnostics. Runs in the main loop (cdc_task); usb_poll moves the bytes.
 * The baud rate is ignored. Nothing here writes memory or flash; `uboot`
 * does what the SysEx soft key does. */
#define CON_LINE 64u

static struct {
    char line[CON_LINE];
    uint32_t len;
    uint8_t dtr_seen, stalled;   /* stalled: the host stopped reading, drop the rest of this reply */
} con;

static void con_putc(char c)
{
    uint32_t t0 = fm1_ms;
    while (co_w - co_r >= CO_N) {                      /* full: wait for usb_poll, briefly */
        if (!cdc.dtr || con.stalled || fm1_ms - t0 > 20u) {
            con.stalled = 1;
            return;
        }
        fm1_wdt_feed();
    }
    cdc_out[co_w % CO_N] = (uint8_t)c;
    RING_PUBLISH();
    co_w++;
}

static void con_puts(const char *s)
{
    while (*s)
        con_putc(*s++);
}

static void con_hex(uint32_t v, uint32_t digits)
{
    while (digits--)
        con_putc("0123456789ABCDEF"[(v >> (digits * 4u)) & 15u]);
}

static void con_dec(int32_t v)
{
    char b[12];
    uint32_t n = 0, u = v < 0 ? (uint32_t)-v : (uint32_t)v;
    if (v < 0)
        con_putc('-');
    do
        b[n++] = (char)('0' + u % 10u);
    while ((u /= 10u) != 0 && n < sizeof b);
    while (n)
        con_putc(b[--n]);
}

static void con_kv(const char *k, int32_t v)            /* "key value\r\n" */
{
    con_puts(k);
    con_putc(' ');
    con_dec(v);
    con_puts("\r\n");
}

static void con_kx(const char *k, uint32_t v)
{
    con_puts(k);
    con_puts(" 0x");
    con_hex(v, 8);
    con_puts("\r\n");
}

static uint32_t con_num(const char **p, int *ok)        /* decimal or 0x hex */
{
    const char *s = *p;
    uint32_t v = 0, base = 10, d, n = 0;
    while (*s == ' ')
        s++;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
        s += 2, base = 16;
    for (;; s++, n++) {
        char c = *s;
        if (c >= '0' && c <= '9')
            d = (uint32_t)(c - '0');
        else if (base == 16 && c >= 'a' && c <= 'f')
            d = (uint32_t)(c - 'a' + 10);
        else if (base == 16 && c >= 'A' && c <= 'F')
            d = (uint32_t)(c - 'A' + 10);
        else
            break;
        v = v * base + d;
    }
    *ok = n > 0;
    *p = s;
    return v;
}

static int con_word(const char **p, const char *w)       /* match a whole word */
{
    const char *s = *p;
    while (*s == ' ')
        s++;
    while (*w && *s == *w)
        s++, w++;
    if (*w || (*s && *s != ' '))
        return 0;
    *p = s;
    return 1;
}

static void con_memr(const char *p)
{
    int ok, ok2;
    uint32_t a = con_num(&p, &ok), n = con_num(&p, &ok2), i;
    if (!ok) {
        con_puts("usage: memr ADDR [LEN<=256]\r\n");
        return;
    }
    if (!ok2 || !n)
        n = 64;
    if (n > 256u)
        n = 256;
    if (!fm1_mem_readable(a, n)) {
        con_puts("only RAM 01C00000-01C80000 and XIP 02000000-02100000\r\n");
        return;
    }
    for (i = 0; i < n; i++) {
        if (i % 16u == 0) {
            con_hex(a + i, 8);
            con_putc(':');
        }
        con_putc(' ');
        con_hex(fm1_peek8(a + i), 2);
        if (i % 16u == 15u || i + 1u == n)
            con_puts("\r\n");
    }
}

#if FELUCCA_FLASH
static void con_flr(const char *p)                  /* flash read over SPI (no XIP decryption) */
{
    static uint8_t b[256];
    int ok, ok2;
    uint32_t a = con_num(&p, &ok), n = con_num(&p, &ok2), i;
    if (!ok || a < 0x93000u || a >= 0x100000u) {
        con_puts("usage: flr OFFSET [LEN<=256]   (0x93000..0xFFFFF)\r\n");
        return;
    }
    if (!ok2 || !n)
        n = 64;
    if (n > 256u)
        n = 256;
    if (a + n > 0x100000u)
        n = 0x100000u - a;
    if (!flash_ok || st_read(a, b, n)) {
        con_puts("flash not available\r\n");
        return;
    }
    for (i = 0; i < n; i++) {
        if (i % 16u == 0) {
            con_hex(a + i, 6);
            con_putc(':');
        }
        con_putc(' ');
        con_hex(b[i], 2);
        if (i % 16u == 15u || i + 1u == n)
            con_puts("\r\n");
    }
}
#endif

#if FELUCCA_UAC
static void con_uac(void)                              /* USB audio input: stream state and glitches */
{
    uint32_t p = uac.pkts, base = uac.r48 ? 48u : 44u;
    con_kv("uac_alt", uac.alt);
    con_kv("uac_hz", uac.r48 ? 48000 : 44100);      /* the rate the host set (SET_CUR; 44100 until it does) */
    con_kv("uac_rate_sets", (int32_t)uac.rate_sets);
    con_kv("uac_starts", (int32_t)uac.starts);
    con_kv("uac_pkts", (int32_t)p);
    con_kv("uac_rate_hz", p ? (int32_t)base * 1000 + (int32_t)(uac.frames - base * p) * 1000 / (int32_t)p : 0);   /* < 5 h */
    con_kv("uac_underruns", (int32_t)uac.underruns);
    con_kv("uac_overruns", (int32_t)uac.overruns);
    con_kv("uac_missed", (int32_t)uac.missed);
    con_kv("uac_stalls", (int32_t)uac.stalls);
    con_kv("uac_adj_up", (int32_t)uac.adj_up);
    con_kv("uac_adj_down", (int32_t)uac.adj_down);
    con_kv("uac_fill", (int32_t)uac.fill_min);
    con_kv("uac_fill_lo", uac.fill_lo == 0xFFFFFFFFu ? -1 : (int32_t)uac.fill_lo);
    con_kv("uac_fill_hi", (int32_t)uac.fill_hi);
}
#endif

static void con_status(void)
{
#if !FELUCCA_FG
    const engine_t *e = ENGINES[TSEL->eng_req % NENGINES];
#endif
    con_puts("felucca ");
    con_puts(FELUCCA_VERSION);
    con_puts("\r\n");
    con_kv("uptime_ms", (int32_t)fm1_ms);
    con_kv("cpu_pct", (int32_t)(song.cpu_q8 * 100u / 256u));
    con_kv("audio_max_us", (int32_t)felucca_dbg.max_us);
    con_kv("audio_late", (int32_t)felucca_dbg.late);
    con_kv("voices_shed", (int32_t)shed_count);
#if FELUCCA_CPU2
    con_kv("cpu2_set", (ui_prefs2 & (PREF_CPU2_ON >> 16)) != 0u);   /* MENU > 2ND CORE: 1 ON (from power-on), 0 OFF */
    con_kv("cpu2", fm1_c1_on);                          /* the second core renders parts (hal/fm1_cpu1.h) */
    con_kv("cpu2_gave_up", fm1_c1_gave_up);             /* 1: it misread a job, 2: one timed out (then one core) */
    con_kv("cpu2_bad", (int32_t)fm1_c1_mb.bad);
    con_kv("cpu2_blocks", (int32_t)c1_blocks);          /* blocks it took parts of (fx.c mix_block) */
    con_kv("cpu2_wait_max_us", (int32_t)(fm1_c1_wait_max / 24u));
    con_kv("cpu2_stack", (int32_t)fm1_cpu1_stack_used());
#endif
    con_kv("voices_given_up", (int32_t)voice_kills);
    con_kv("track", (int32_t)song.sel + 1);
    con_kv("batt_raw", song.batt_raw);
#if !FELUCCA_FG                                        /* (fg: Felucca's engines are not in the build) */
    con_puts("engine ");
    con_puts(e->name);
    con_puts("\r\n");
    con_puts("preset ");
    con_puts(TSEL->preset < e->npresets ? e->presets[TSEL->preset].name : "-");
    con_puts("\r\n");
#endif
    con_kv("bpm", song.g[G_BPM]);
    con_kv("playing", song.playing);
    con_kv("boots", (int32_t)felucca_dbg.boots);
    con_kv("usb_resets", (int32_t)usb.resets);
    con_kv("usb_sof", (int32_t)usb.sof_seen);
    con_kv("usb_suspends", (int32_t)usb.suspends);
    con_kv("usb_retries", (int32_t)usb.retries);
    con_kv("usb_frame", (int32_t)usb.frame);
    con_kv("usb_frame_stalls", (int32_t)usb.frame_stalls);
    con_kv("usb_max_gap_polls", (int32_t)usb.max_gap);
    con_kv("midi_rx_pkts", (int32_t)usb.rx_pkts);
    con_kv("midi_tx_pkts", (int32_t)usb.tx_pkts);
#if FELUCCA_UAC
    con_uac();
#endif
    con_kv("uart_enabled", FELUCCA_UART);
#if FELUCCA_UART
    con_kv("uart_rx_bytes", (int32_t)um.bytes);
    con_kv("uart_rx_msgs", (int32_t)um.msgs);
    con_kv("uart_rx_drops", (int32_t)um.drops);
#endif
#if FELUCCA_FLASH
    con_kv("flash", flash_ok);
#endif
}

static void con_dbg(void)
{
    const uint32_t *w = (const uint32_t *)&felucca_dbg;
    static const char *const NAMES[] = {"magic", "halves", "max_us", "nested", "in_audio", "late",
                                        "timer_irqs", "ui_frames", "last_us", "cpu_q8", "boots",
                                        "stage", "page", "home", "prev_stage", "prev_page",
                                        "prev_home", "prev_rst", "prev_frames"};
    uint32_t i;
    for (i = 0; i < sizeof NAMES / sizeof NAMES[0] && i < sizeof felucca_dbg / 4u; i++)
        con_kx(NAMES[i], w[i]);
#if FELUCCA_UAC
    con_uac();
#endif
}

/* input scan (hal/fm1_input.h fm1_in_stat) since the last `inp`, then cleared: tick gaps (= LED
 * on-time of a column), per-column LED share in 1/1000, the tick cost, the dim pulse (its average width and the
 * bits of the 595 shift it spans), encoder transitions */
static void con_inp(void)
{
    static uint32_t t_last;
    uint32_t now = fm1_ticks(), win = now - t_last, i, k;
    uint32_t win_us = win / FM1_TICKS_PER_US;
    t_last = now;
    con_kv("window_ms", (int32_t)(win_us / 1000u));
    con_kv("ticks_per_s", (int32_t)(win_us >= 1000u ? fm1_in_stat.ticks * 1000u / (win_us / 1000u) : 0u));
    con_kv("gap_max_us", (int32_t)(fm1_in_stat.gap_max / FM1_TICKS_PER_US));
    con_puts("gap_hist <.15 .3 .6 1.2 2.4 4.8 9.6 more ms:");
    for (i = 0; i < FM1_GAP_BINS; i++) {
        con_putc(' ');
        con_dec((int32_t)fm1_in_stat.gap_hist[i]);
    }
    con_puts("\r\n");
    con_kv("tick_cost_avg_ns", (int32_t)(fm1_in_stat.ticks ? fm1_in_stat.cost_sum / fm1_in_stat.ticks * 1000u / FM1_TICKS_PER_US : 0u));
    con_kv("tick_cost_max_us", (int32_t)(fm1_in_stat.cost_max / FM1_TICKS_PER_US));
    con_kv("tick_cpu_permille", (int32_t)(win >= 1000u ? fm1_in_stat.cost_sum / (win / 1000u) : 0u));
    con_kv("dim_pulse_ns", (int32_t)(fm1_in_stat.dim_n ? fm1_in_stat.dim_sum / fm1_in_stat.dim_n * 1000u / FM1_TICKS_PER_US : 0u));
    con_kv("dim_bits", (int32_t)fm1__dim_k);
    con_puts("led_on_permille:");
    for (i = 0; i < FM1_NCOL; i++) {
        con_putc(' ');
        con_dec((int32_t)(win >= 1000u ? fm1_in_stat.on[i] / (win / 1000u) : 0u));
    }
    con_puts("\r\nled_on_max_us:");
    for (i = 0; i < FM1_NCOL; i++) {
        con_putc(' ');
        con_dec((int32_t)(fm1_in_stat.on_max[i] / FM1_TICKS_PER_US));
    }
    con_puts("\r\nenc moves/lost/detent state:");
    for (k = 0; k < FM1_NENC; k++) {
        con_putc(' ');
        con_dec((int32_t)fm1_in_stat.enc_moves[k]);
        con_putc('/');
        con_dec((int32_t)fm1_in_stat.enc_lost[k]);
        con_putc('/');
        con_dec(fm1_in.enc_rest[k]);
    }
    con_puts("\r\n");
    {   /* note keys, from the first scan that saw the contact (us): debounced press, note-on, DAC out */
        uint32_t n = fm1_in_stat.press_n, m = fm1_in_stat.kb_n;
        con_kv("key_presses", (int32_t)n);
        con_kv("key_press_avg_us", (int32_t)(n ? fm1_in_stat.press_sum / n / FM1_TICKS_PER_US : 0u));
        con_kv("key_press_max_us", (int32_t)(fm1_in_stat.press_max / FM1_TICKS_PER_US));
        con_kv("key_notes", (int32_t)m);
        con_kv("key_noteon_avg_us", (int32_t)(m ? fm1_in_stat.kb_sum / m / FM1_TICKS_PER_US : 0u));
        con_kv("key_noteon_max_us", (int32_t)(fm1_in_stat.kb_max / FM1_TICKS_PER_US));
        con_kv("key_dac_avg_us", (int32_t)(m ? fm1_in_stat.dac_sum / m / FM1_TICKS_PER_US : 0u));
        con_kv("key_dac_max_us", (int32_t)(fm1_in_stat.dac_max / FM1_TICKS_PER_US));
    }
    con_kv("timer_irqs", (int32_t)felucca_dbg.timer_irqs);
    con_kv("nested", (int32_t)felucca_dbg.nested);
    {
        uint32_t k2 = fm1__lock();
        memset((void *)&fm1_in_stat.gap_max, 0, sizeof fm1_in_stat - sizeof fm1_in_stat.last);
        fm1__unlock(k2);
    }
}

static void con_crash(void)
{
    if (fm1_crash.magic != FM1_CRASH_MAGIC) {
        con_puts("no crash record\r\n");
        return;
    }
    con_kv("count", (int32_t)fm1_crash.count);
    con_kx("vec", fm1_crash.vec);
    con_kx("pc", fm1_crash.pc);
    con_kx("rets", fm1_crash.rets);
    con_kx("emu", fm1_crash.emu);
    con_kx("sp", fm1_crash.sp);
    con_kx("psr", fm1_crash.psr);
    con_kv("uptime_ms", (int32_t)fm1_crash.uptime_ms);
    con_kv("early", (int32_t)fm1_crash.early);
}

static void con_params(void)
{
#if FELUCCA_FG
    con_puts("fg: use `fg`\r\n");
#else
    uint32_t i;
    for (i = 0; i < P_COUNT; i++) {
        con_dec((int32_t)i);
        con_putc('=');
        con_dec(TSEL->p[i]);
        con_puts(i % 8u == 7u || i + 1u == P_COUNT ? "\r\n" : " ");
    }
#endif
}

#if FELUCCA_FGBENCH
/* the bench (fgbench.c): per scene and stage, the mean and the worst block in us and in % of a block (128 frames,
 * 2901 us); then the RAM of each piece. `fg reset` clears the counts */
static void con_fg(const char *p)
{
    uint32_t sc, i;
    const fgb_mem_t *m;
    if (con_word(&p, "reset")) {
        fg_bench_reset();
        con_puts("fg: reset\r\n");
        return;
    }
    con_puts("estado ");
    con_puts(FGB_STATE[fgb_state]);
    con_puts("\r\n");
    con_kv("cpu_pct", (int32_t)(song.cpu_q8 * 100u / 256u));
    con_kv("audio_max_us", (int32_t)felucca_dbg.max_us);
    con_kv("audio_late", (int32_t)felucca_dbg.late);
    con_kv("block_us", (int32_t)FGB_BUDGET_US);
    con_kv("nucleo1", fm1_c1_on);                       /* 1: the second core takes the synths */
    con_kv("nucleo1_fallo", fm1_c1_gave_up);            /* 1: it misread a job, 2: one timed out (then one core) */
    con_kv("nucleo1_pila", (int32_t)fm1_cpu1_stack_used());
    for (sc = 0; sc < FGB_SCENES; sc++) {
        const fgb_stats_t *s = fg_bench_stats(sc);
        con_puts("-- ");
        con_puts(fg_bench_scene_name(sc));
        for (i = 0; i < 4u; i++) {
            con_putc(' ');
            con_puts(fg_bench_model_name(sc, i));
        }
        con_puts(sc == fg_bench_scene() ? " (sonando)\r\n" : "\r\n");
        con_kv("blocks", (int32_t)s->blocks);
        con_kv("blocks_nucleo1", (int32_t)s->on_core1);
        con_puts("stage mean_us max_us mean_pct max_pct\r\n");
        for (i = 0; i < FGB_NST; i++) {
            uint32_t mean = s->blocks ? (uint32_t)(s->sum[i] / s->blocks) : 0u, mx = s->max[i];
            con_puts(fg_bench_stage(i));
            con_putc(' ');
            con_dec((int32_t)(mean / FM1_TICKS_PER_US));
            con_putc(' ');
            con_dec((int32_t)(mx / FM1_TICKS_PER_US));
            con_putc(' ');
            con_dec((int32_t)(mean * 100u / FGB_BUDGET_TICKS));
            con_putc(' ');
            con_dec((int32_t)(mx * 100u / FGB_BUDGET_TICKS));
            con_puts("\r\n");
        }
    }
    con_puts("-- ram (bytes)\r\n");
    for (m = fg_bench_mem(); m->name; m++)
        con_kv(m->name, (int32_t)m->bytes);
}
#endif

#if FELUCCA_FG
/* the groovebox (fgbox.c): the audio's load (TIMER4 ticks -> us and % of a half, 2901 us), the screen's frame time,
 * the RAM it takes. `fg reset` clears the maxima */
static void con_fgx(const char *p)
{
    const fg_box_t *b = &fgx_box;
    uint32_t half = HALF_FRAMES * 544u;
    if (con_word(&p, "reset")) {
        fgx_box.t_max = fgx_box.t_core0_max = fgx_box.t_core1_max = 0;
        for (unsigned t = 0; t < 8u; t++) fgx_box.t_trk_max[t] = 0;
        fgx_box.t_n = 0;
        fgx_frame_us_max = 0;
        con_puts("fg: reset\r\n");
        return;
    }
    if (con_word(&p, "reparto")) {                       /* 0 por la carga, 1 por familia, 2 prueba: otro reparto en cada bloque */
        int ok = 0;
        uint32_t v = con_num(&p, &ok);
        if (ok && v <= 2u) { fgx_box.c1_mode = (uint8_t)v; fgx_box.c1_set = 0; }
        con_kv("reparto", fgx_box.c1_mode);
        return;
    }
    con_kv("seguro", fgx_safe);
    con_kv("cpu_pct", (int32_t)(song.cpu_q8 * 100u / 256u));
    con_kv("audio_max_us", (int32_t)felucca_dbg.max_us);
    con_kv("audio_late", (int32_t)felucca_dbg.late);
    con_kv("nucleo1", fm1_c1_on);
    con_kv("nucleo1_fallo", fm1_c1_gave_up);
    con_kv("nucleo1_pila", (int32_t)fm1_cpu1_stack_used());
    con_kv("bloque_prom_pct", (int32_t)(b->t_avg * 100u / half));
    con_kv("bloque_max_pct", (int32_t)(b->t_max * 100u / half));
    con_kv("nucleo0_max_pct", (int32_t)(b->t_core0_max * 100u / half));
    con_kv("nucleo1_max_pct", (int32_t)(b->t_core1_max * 100u / half));
    con_kv("cuadro_us", (int32_t)fgx_frame_us);
    con_kv("cuadro_max_us", (int32_t)fgx_frame_us_max);
    con_kv("cuadros", (int32_t)fgx_frames);
    con_kv("cuadro_visual_us", (int32_t)fgx_vis_us);   /* fg_box_frame: el visual y los textos */
    con_kv("cuadro_bandas_us", (int32_t)fgx_band_us);  /* las 15 bandas a RGB565 (sin esperar al SPI) */
    con_kv("bandas_mandadas", (int32_t)fgx_sent);
    con_kv("tocando", b->playing);
    {   /* voces sonando por pista (8 dígitos, pista 1 a la izquierda; las de percusión, 0) */
        int32_t v = 0;
        for (unsigned t = 0; t < 8u; t++) v = v * 10 + (int32_t)(b->E[t].k == FBX_EK_SYNTH ? fg_synth_voices(&b->E[t].u.synth) : 0u);
        con_kv("voces", v);
    }
    {   /* cada pista: su motor, por mil del bloque (promedio y máximo) y en qué núcleo corre */
        static const char *const KN[FBX_EK_N] = {"bombo", "caja", "metal", "perc", "sinte", "nuevo"};
        char k[24];
        for (unsigned t = 0; t < 8u; t++) {
            k[0] = 'p'; k[1] = 'i'; k[2] = 's'; k[3] = 't'; k[4] = 'a'; k[5] = (char)('1' + t); k[6] = 0;
            con_puts(k); con_puts("_motor "); con_puts(b->E[t].k < FBX_EK_N ? KN[b->E[t].k] : "-"); con_puts("\r\n");
            k[6] = '_'; k[7] = 'p'; k[8] = 'm'; k[9] = 0; con_kv(k, (int32_t)(b->t_trk[t] * 1000u / half));
            k[9] = '_'; k[10] = 'm'; k[11] = 'a'; k[12] = 'x'; k[13] = 0; con_kv(k, (int32_t)(b->t_trk_max[t] * 1000u / half));
            k[6] = '_'; k[7] = 'n'; k[8] = 'u'; k[9] = 'c'; k[10] = 'l'; k[11] = 'e'; k[12] = 'o'; k[13] = 0; con_kv(k, (int32_t)((b->on_c1 >> t) & 1u));
        }
    }
    con_kv("reparto", b->c1_mode);                      /* 0 por la carga, 1 por familia, 2 prueba */
    con_kv("reparto_nucleo1", b->on_c1);                /* bit t: la pista t+1 en el núcleo 1 */
    con_kv("reparto_cambios", (int32_t)b->c1_moves);
    con_kv("nucleo0_antes_mezcla_pct", (int32_t)(b->t_pre0 * 100u / half));
    con_kv("nucleo1_antes_mezcla_pct", (int32_t)(b->t_pre1 * 100u / half));
    con_kv("voces_max", b->maxv);
    con_kv("reloj_bpm", b->a_bpm);                      /* el reloj de fuera: tempo, último desfase corregido */
    con_kv("reloj_desfase_us", (int32_t)((int64_t)b->ck_err * 1000000 / 44100));
    con_kv("reloj_ajustes", (int32_t)b->ck_fix);
    con_kv("reloj_saltos", (int32_t)b->ck_snap);
    con_kv("patron", b->s.cur + 1);
    con_kv("pista", b->sel + 1);
    con_kv("pagina", b->page);
    con_kv("ranuras", b->slots);
    con_kv("sostenidos", b->down);
    con_puts("aviso ");
    con_puts(b->ov.label);
    con_puts(" = ");
    con_puts(b->ov.value);
    con_puts("\r\n");
    con_kv("ram_caja", (int32_t)sizeof fgx_box);
    con_kv("ram_visual", (int32_t)sizeof fgx_vis);
}
/* fgb LABEL 0|1, fgk KEY 0|1, fge ROLE STEPS: the controls, as if touched (tests from the computer) */
static void con_fgin(const char *p, char kind)
{
    int ok1, ok2, neg;
    uint32_t a = con_num(&p, &ok1), v;
    while (*p == ' ')
        p++;
    neg = *p == '-';
    if (neg)
        p++;
    v = con_num(&p, &ok2);
    if (neg)
        v = 0u - v;
    if (!ok1 || !ok2) {
        con_puts("? numbers\r\n");
        return;
    }
    fgx_box.now = fm1_ms;
    if (kind == 'b')
        fg_box_button(&fgx_box, a, (int)v);
    else if (kind == 'k')
        fg_box_key(&fgx_box, a, (int)v);
    else
        fg_box_enc(&fgx_box, a, (int32_t)v);
    con_puts("ok\r\n");
}
/* fgshot BAND (0..14): that band of the screen as it is now, 240x16 RGB565 (panel byte order) in hex, 64 pixels a line */
static void con_fgshot(const char *p)
{
    uint16_t *px;
    int ok;
    uint32_t band = con_num(&p, &ok), i;
    if (!ok || band > 14u) {
        con_puts("? band 0..14\r\n");
        return;
    }
    lcd_sync();                                         /* (the screen's band buffer: its DMA must be done) */
    px = fgx_band[fgx_bk];
    if (band == 0u)
        fg_box_frame(&fgx_box);
    fgx_box.band_sum[band] = 0;                         /* drawn even if unchanged (and sent again next frame) */
    fg_box_band(&fgx_box, band * 16u, px);
    for (i = 0; i < 240u * 16u; i++) {
        con_hex(px[i], 4);
        if (i % 64u == 63u)
            con_puts("\r\n");
    }
    con_puts("\r\n.\r\n");
}
#endif

static void con_exec(const char *p)
{
    if (con_word(&p, "help") || con_word(&p, "?"))
        con_puts("status  dbg  inp  crash  params  memr ADDR [LEN]  flr OFF [LEN]  uboot yes"
#if FELUCCA_FGBENCH
                 "  fg [reset]"
#endif
#if FELUCCA_FG
                 "  fg [reset]  fgb LABEL 0|1  fgk KEY 0|1  fge ROLE STEPS  fgshot BAND"
#endif
                 "\r\n");
    else if (con_word(&p, "status"))
        con_status();
    else if (con_word(&p, "dbg"))
        con_dbg();
    else if (con_word(&p, "crash"))
        con_crash();
    else if (con_word(&p, "inp"))
        con_inp();
    else if (con_word(&p, "params"))
        con_params();
    else if (con_word(&p, "memr"))
        con_memr(p);
#if FELUCCA_FGBENCH
    else if (con_word(&p, "fg"))
        con_fg(p);
#endif
#if FELUCCA_FG
    else if (con_word(&p, "fgshot"))
        con_fgshot(p);
    else if (con_word(&p, "fgb") || con_word(&p, "fgk") || con_word(&p, "fge"))
        con_fgin(p, p[-1]);
    else if (con_word(&p, "fg"))
        con_fgx(p);
#endif
#if FELUCCA_FLASH
    else if (con_word(&p, "flr"))
        con_flr(p);
#endif
    else if (con_word(&p, "uboot")) {
        if (con_word(&p, "yes")) {
            con_puts("entering UBOOT\r\n");
            usb.uboot_req = 1;                         /* main loop: same path as the SysEx key */
        } else {
            con_puts("type 'uboot yes'\r\n");
        }
    } else if (*p)
        con_puts("? (help)\r\n");
}

static void cdc_task(void)                              /* main loop */
{
    if (cdc.dtr && !con.dtr_seen) {
        con_puts("\r\nFelucca ");
        con_puts(FELUCCA_VERSION);
        con_puts(" console - 'help'\r\n> ");
    }
    con.dtr_seen = cdc.dtr;
    while (ci_r != ci_w) {
        char c;
        RING_PUBLISH();                                /* usb_poll (producer) can preempt us */
        c = (char)cdc_in[ci_r % CI_N];
        RING_PUBLISH();
        ci_r++;
        if (c == '\r' || c == '\n') {
            if (c == '\n' && con.len == 0)
                continue;                              /* the LF of a CR LF */
            con_puts("\r\n");
            con.line[con.len] = 0;
            con.stalled = 0;
            con_exec(con.line);
            con.len = 0;
            con_puts("> ");
        } else if (c == 0x7F || c == 0x08) {
            if (con.len) {
                con.len--;
                con_puts("\b \b");
            }
        } else if (c >= ' ' && c < 0x7F && con.len + 1u < CON_LINE) {
            con.line[con.len++] = c;
            con_putc(c);
        }
    }
}
