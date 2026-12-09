#pragma once
// Блиттер ComboLite rev5 в эмуляторе: ядро blit_core (то же, что пойдёт в ESP) + модель ESP и ПЛИС вокруг него.
// Общий для v06x (vga_dbuf.h) и Emu80 (VectorVgaDbuf). Спецификация -- VGA-DBUF-BLIT.md ред. 3.8, разделы 1, 3, 4.
//
// Время ESP (ред. 3.8, как fw/blit_esp.c ветки rev5-blt): ядро копит условное время команд (blit_cost), здесь оно
// идёт часами ESP в тактах машины. Всё детерминировано: фазы считаются от тактов машины, не от реального времени.
//   - Такт платы (board_tick_esp.c) -- раз в take_us (2 мс), в тактах k * take_us. Он забирает очередь ящика ПЛИС
//     (hdl/db_port.v: два слова, третье до забора вытесняет самое старое; пока очередь не забрана -- разряд m) и
//     замечает запрос кадра (журнал 53h, байт 0 разряд 1).
//   - Задача блиттера -- шаг раз в step_us (2 мс), номинально в k * step_us + phase_us (vTaskDelayUntil: шаг, не
//     успевший к сроку, начинается сразу после прошлого). Шаг: слова ящика, забранные тактом до начала шага, ->
//     blit_mbox; карта блоков квазидиска (kd_sync); без запроса кадра -- blit_run(ctx, 64, 0): не больше step_cmds
//     команд, остальное ждёт следующего шага, даже если по цене успели бы; с запросом -- кольцо до конца порциями по
//     step_cmds. Пустое кольцо, таким образом, опрашивается раз в шаг (2 мс).
//   - Задержка ящика от OUT 3Fh до blit_mbox: до такта (0..take_us] плюс phase_us. При phase_us = 1000 (по
//     умолчанию) -- 1..3 мс, в среднем 2; на плате фаза задачи относительно такта любая -- 0..4 мс.
//   - «Кадр готов» с ожиданием ESP (wait_esp): запрос замечает такт, исполняет следующий шаг задачи (кольцо до
//     конца, выгрузка, «досчитала»). Снимок -- в конце этого шага: к счёту кольца добавляется 0..4 мс (при
//     phase_us = 1000 -- 1..3 мс, в среднем 2) до его начала.
//   - Выгрузка строк страницы (row_out) -- 70 мкс на строку (было 42), kd_call 0,65 мс и цена кольца -- прежние.
// Фаза (ред. 3.9): на плате выбирается при включении и дальше не меняется. phase_us = 1000 -- задержка 1..3 мс; при
// phase_us = 0 обе задачи просыпаются в один тик, порядок не определён: blit_first = 0 -- такт раньше блиттера
// (0..2 мс), 1 -- блиттер раньше такта (слово и запрос ждут следующего шага: 2..4 мс). notify = 1 -- задача
// просыпается по уведомлению такта, забравшего слова или запрос (0..2 мс при любой фазе; на плате не решено).
// Шаги, которые эмулятор исполняет в drain() вперёд текущего такта, читают кольцо таким, каким оно было в миг
// запроса; на плате (ред. 3.9) кадр считается до указателя записи на начало шага, увидевшего запрос, 0..4 мс после
// OUT 3Fh,7. Правило для программы: после OUT 3Fh,7 не писать в кольцо и его заголовок, пока «кадр готов» не снят.
// Сторож правила: guard_write() -- запись процессора в кольцо (данные в квазидиске или в зеркале, заголовок) при
// стоящем «кадр готов» со слоем -- нарушение (счётчик, первый адрес и PC). Поля курсора заголовка (7-9, 13) пишет
// прерывание по правилам -- они считаются отдельно, справочно. Из нарушений отдельно: запись указателя записи
// (guardWp) и записи до начала шага, увидевшего запрос (guardEarly, guardEarlyWp): на плате именно указатель,
// записанный до этого мига, меняет состав кадра, а эмулятор такой кадр считает по указателю на миг OUT.
//
// Переключатели: esp_alive (разряд g; 0 -- ящик висит, слой не включается), take_us, step_us, phase_us, step_cmds,
// blit_first, notify (или BLIT_STEP="step_us,phase_us,step_cmds,take_us,blit_first,notify"), wait_esp (ожидание
// ESP перед снимком в двойном буфере). Цены ядра -- BLIT_COST (7 чисел в нс).
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <string>
#include <deque>
#include <functional>
#include "blit_core.h"

struct BlitHost {
    // ---- параметры
    bool esp_alive = true;          // разряд g: ESP с блиттером жива
    int take_us = 2000;             // такт платы: забор ящика и запроса кадра
    int step_us = 2000;             // период задачи блиттера ESP
    int phase_us = 1000;            // шаг задачи -- на столько позже такта платы (0..step_us-1)
    int step_cmds = 64;             // команд за шаг без запроса кадра (и порция при запросе)
    bool blit_first = false;        // при совпадении такта и шага шаг раньше такта: забранное ждёт следующего шага
    bool notify = false;            // такт, забравший слова или запрос, будит задачу сразу
    bool wait_esp = true;           // OUT 3Fh,7: снимок -- после того, как ESP выполнит кольцо
    uint64_t cpu_hz = 3000000;      // такты машины (часы эмулятора)

    // ---- квазидиск: страница 0..7 ({КД, страница}), адрес
    std::function<uint8_t(int, uint16_t)> kd_rd;
    std::function<void(int, uint16_t, uint8_t)> kd_wr;

    blit_ctx ctx;
    bool ready_ = false;
    uint16_t dirty = 0;             // блоки {p, A15}, куда писал процессор, ещё не сообщённые ядру
    // очередь ящика в ПЛИС (до такта платы)
    int mb_n = 0;                   // слов в очереди (0..2)
    uint8_t mb_old = 0, mb_new = 0; // раньше записанное и последнее
    uint64_t mb_wold = 0, mb_wnew = 0;   // когда записаны (для счёта задержки)
    uint64_t mbox_at = 0;           // такт платы, который заберёт очередь
    uint32_t mbox_lost = 0;         // слов, вытесненных третьим до забора
    // очередь ESP: слова, забранные тактом, до шага задачи
    struct Word { uint64_t tick, wr; uint8_t v; };
    std::deque<Word> espq;
    // шаги задачи
    uint64_t step_j = 0;            // номер следующего шага: номинально step_j * step + phase
    uint64_t esp_t = 0;             // конец последнего шага (часы ESP), такты машины
    // запрос кадра
    bool fr_pend = false;
    uint64_t fr_req = 0, fr_tick = 0;

    // ---- счёт (такты машины, кроме команд)
    uint64_t n_steps = 0;           // шагов с работой (кольцо активно, ящик или запрос)
    uint64_t n_full = 0;            // шагов без запроса, упёршихся в step_cmds
    uint32_t step_max = 0;          // наибольшее число команд в шаге без запроса
    uint32_t frame_cmds_max = 0;    // наибольшее число команд в шаге с запросом
    uint64_t n_late = 0;            // шагов, начатых позже номинала (прошлый не успел)
    uint64_t mb_n_given = 0, mb_dmin = ~0ull, mb_dmax = 0, mb_dsum = 0;   // ящик: OUT -> blit_mbox
    uint64_t fs_min = ~0ull, fs_max = 0, fs_sum = 0;                      // запрос кадра -> начало шага
    uint64_t esp_busy_cycles = 0;   // сумма тактов ожидания ESP в «кадр готов»
    uint32_t n_wait = 0;            // «кадр готов» с ожиданием ESP
    uint64_t wait_max = 0;          // наибольшее ожидание (запрос -> «досчитала»), такты
    // сторож правила «после OUT 3Fh,7 не писать в кольцо, пока кадр готов не снят»
    uint64_t g_viol = 0, g_cursor = 0;
    uint64_t g_wp = 0;              // из них -- указатель записи (байты 0-1 заголовка)
    uint64_t g_early = 0, g_early_wp = 0;   // до начала шага, увидевшего запрос: на плате попадает в кадр
    int g_wp_pc = -1;               // первая команда, писавшая указатель
    uint64_t fr_s = 0;              // начало шага, увидевшего последний запрос кадра
    int g_first_page = -1, g_first_pc = -1; uint16_t g_first_addr = 0;
    int g_pcs[8]; int g_npc = 0;    // разные PC нарушений (до 8)

    static void * a_(void *, uint32_t n) { return malloc(n); }
    static void f_(void *, void * p, uint32_t) { free(p); }
    static void r_(void * u, int p, uint16_t a, uint16_t n, uint8_t * b)
    {
        BlitHost * h = (BlitHost *)u;
        for (uint32_t i = 0; i < n; ++i) b[i] = h->kd_rd(p, (uint16_t)(a + i));
    }
    // карта изменённых блоков ПЛИС -> ядро: ядро зовёт после чтения указателя записи, до команд (как ESP)
    static void s_(void * u) { ((BlitHost *)u)->flush_dirty(); }
    static void w_(void * u, int p, uint16_t a, uint16_t n, const uint8_t * b)
    {
        BlitHost * h = (BlitHost *)u;
        for (uint32_t i = 0; i < n; ++i) h->kd_wr(p, (uint16_t)(a + i), b[i]);
    }

    void init()
    {
        if (ready_) blit_done(&ctx);
        blit_io io = { this, a_, f_, r_, w_, s_ };
        blit_cfg cfg;
        memset(&cfg, 0, sizeof cfg);
        blit_default_cost(&cfg.cost);
        cfg.cost.row_out = 70000;           // ред. 3.8: строка страницы в PSRAM платы -- 70 мкс
        const char * e = getenv("BLIT_COST");   // «cmd,ring_byte,kd_byte,px,zx0_byte,row_out,kd_call», нс
        if (e) {
            unsigned v[7] = { 0 };
            if (sscanf(e, "%u,%u,%u,%u,%u,%u,%u", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) == 7) {
                cfg.cost.cmd = v[0]; cfg.cost.ring_byte = v[1]; cfg.cost.kd_byte = v[2]; cfg.cost.px = v[3];
                cfg.cost.zx0_byte = v[4]; cfg.cost.row_out = v[5]; cfg.cost.kd_call = v[6];
            }
        }
        if ((e = getenv("BLIT_STEP"))) {        // «step_us,phase_us,step_cmds,take_us,blit_first,notify»
            int v[6] = { step_us, phase_us, step_cmds, take_us, blit_first, notify };
            sscanf(e, "%d,%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
            step_us = v[0]; phase_us = v[1]; step_cmds = v[2]; take_us = v[3]; blit_first = v[4] != 0; notify = v[5] != 0;
        }
        ready_ = blit_init(&ctx, &io, &cfg) == 0;
        dirty = 0; mb_n = 0; espq.clear(); step_j = 0; esp_t = 0; fr_pend = false;
    }
    ~BlitHost() { if (ready_) blit_done(&ctx); }

    uint64_t cyc(uint64_t ns) const { return ns * cpu_hz / 1000000000ull; }
    uint64_t per(int us) const { uint64_t P = cyc((uint64_t)us * 1000); return P ? P : 1; }
    uint64_t tick_after(uint64_t t) const { uint64_t P = per(take_us); return (t / P + 1) * P; }
    uint64_t nominal(uint64_t j) const { return j * per(step_us) + cyc((uint64_t)phase_us * 1000); }
    // такт t виден шагу с началом s
    bool seen(uint64_t t, uint64_t s) const { return notify ? t <= s : (blit_first ? t < s : t <= s); }
    // уведомление: ближайший такт, забравший слова или запрос
    uint64_t wake_at() const
    {
        if (!notify) return ~0ull;
        uint64_t t = ~0ull;
        if (mb_n && mbox_at < t) t = mbox_at;
        if (fr_pend && fr_tick < t) t = fr_tick;
        if (!espq.empty() && espq.front().tick < t) t = espq.front().tick;
        if (t == ~0ull) return t;
        return t > esp_t ? t : esp_t;
    }
    uint64_t next_start() const
    {
        uint64_t n = nominal(step_j); n = n > esp_t ? n : esp_t;
        uint64_t w = wake_at();
        return w < n ? w : n;
    }

    // процессор писал в квазидиск (страница 0..7, адрес)
    void kd_write(int page, uint32_t addr) { dirty |= (uint16_t)(1u << ((page & 7) * 2 + ((addr >> 15) & 1))); }

    void flush_dirty()
    {
        for (int b = 0; dirty && b < 16; ++b)
            if (dirty & (1u << b)) { blit_kd_dirty(&ctx, b); dirty &= (uint16_t)~(1u << b); }
    }

    // такт платы к моменту t забрал очередь ящика ПЛИС (разряд m снят)
    void tick_mbox(uint64_t t)
    {
        if (!mb_n || t < mbox_at) return;
        if (mb_n == 2) espq.push_back({ mbox_at, mb_wold, mb_old });   // очередь целиком, старшее слово первым
        espq.push_back({ mbox_at, mb_wnew, mb_new });
        while (espq.size() > 16) espq.pop_front();                     // mbq прошивки -- 16 слов
        mb_n = 0;
    }

    // шаг задачи с началом s; вернёт его конец
    uint64_t do_step(uint64_t s)
    {
        tick_mbox(s);
        bool work = false;
        bool extra = s < nominal(step_j);   // шаг по уведомлению, вне расписания
        if (s > nominal(step_j)) ++n_late;
        while (!espq.empty() && seen(espq.front().tick, s)) {
            const Word & w = espq.front();
            blit_mbox(&ctx, w.v);
            uint64_t d = s - w.wr;
            ++mb_n_given; mb_dsum += d; if (d < mb_dmin) mb_dmin = d; if (d > mb_dmax) mb_dmax = d;
            espq.pop_front();
            work = true;
        }
        flush_dirty();                      // kd_sync и без новых команд: кэш не копит старое
        bool fr = fr_pend && seen(fr_tick, s);
        uint64_t c0 = ctx.cost_ns;
        if (fr) {
            fr_pend = false; fr_s = s;
            uint64_t d = s - fr_req;
            fs_sum += d; if (d < fs_min) fs_min = d; if (d > fs_max) fs_max = d;
            uint32_t n = 0;
            int guard = 2000;
            while (!blit_idle(&ctx) && guard--) n += blit_run(&ctx, (uint32_t)step_cmds, 0);
            if (n > frame_cmds_max) frame_cmds_max = n;
            work = true;
        } else if (ctx.active) {
            uint32_t n = blit_run(&ctx, (uint32_t)step_cmds, 0);
            if (n > step_max) step_max = n;
            if (n >= (uint32_t)step_cmds) ++n_full;
            work = true;
        }
        if (work) ++n_steps;
        esp_t = s + cyc(ctx.cost_ns - c0);
        if (!extra) ++step_j;
        return esp_t;
    }

    // ESP живёт до момента now: все шаги с началом не позже now
    void advance(uint64_t now)
    {
        if (!ready_ || !esp_alive) return;
        tick_mbox(now);
        for (;;) {
            uint64_t s = next_start();
            if (s > now) return;
            if (!ctx.active && espq.empty() && !fr_pend && !(notify && mb_n)) {
                // пустые шаги ничего не стоят: сразу к первому шагу после now
                uint64_t P = per(step_us), ph = cyc((uint64_t)phase_us * 1000);
                uint64_t j = now >= ph ? (now - ph) / P + 1 : 0;
                if (j > step_j) step_j = j;
                return;
            }
            do_step(s);
        }
    }

    // следующий миг, когда ESP что-то сделает (для планировщика Emu80); ~0 -- нечего
    uint64_t next_event() const
    {
        if (!ready_ || !esp_alive) return ~0ull;
        if (!ctx.active && espq.empty() && !mb_n && !fr_pend) return ~0ull;
        uint64_t t = next_start();
        if (mb_n && mbox_at < t) t = mbox_at;
        return t;
    }

    // «кадр готов» с ожиданием ESP: когда ESP ответит «досчитала» (такт машины)
    uint64_t drain(uint64_t now)
    {
        advance(now);
        if (!ready_ || !esp_alive) return now;
        fr_pend = true; fr_req = now; fr_tick = tick_after(now);
        uint64_t e = now;
        while (fr_pend) e = do_step(next_start());
        uint64_t w = e > now ? e - now : 0;
        esp_busy_cycles += w; ++n_wait;
        if (w > wait_max) wait_max = w;
        return now + w;
    }

    void mbox_write(uint64_t now, uint8_t v)
    {
        advance(now);
        if (mb_n == 2) ++mbox_lost;
        mb_old = mb_new; mb_wold = mb_wnew;
        mb_new = v; mb_wnew = now;
        if (mb_n < 2) ++mb_n;
        mbox_at = tick_after(now);              // ближайший такт платы (2 мс)
        if (!esp_alive) mbox_at = ~0ull;        // никто не заберёт: m висит
    }

    // разряды IN 3Fh: m (2), g (3)
    int in_bits(uint64_t now)
    {
        advance(now);
        tick_mbox(now);
        return (mb_n ? 4 : 0) | (esp_alive ? 8 : 0);
    }

    // сторож: процессор пишет в page:addr (страница квазидиска 0..7 или BLIT_PAGE_VRAM -- основное ОЗУ 8000h-FFFFh) при
    // стоящем «кадр готов» со слоем (active)
    void guard_write(int page, uint16_t a, int pc, bool active, uint64_t now)
    {
        if (!active || !ctx.active) return;
        bool hdr = page == ctx.page && (uint16_t)(a - ctx.base) < BLIT_RING_HDR;
        bool ring = hdr;
        if (!ring) {
            if (ctx.vn) ring = page == BLIT_PAGE_VRAM && a >= 0x8000 && (uint8_t)((a & 0xff) - ctx.vr0) < ctx.vn;
            else ring = page == ctx.page && (uint16_t)(a - ctx.base) < BLIT_RING_SIZE;
        }
        if (!ring) return;
        bool wp = false;
        if (hdr) {
            int o = (uint16_t)(a - ctx.base);
            if ((o >= 7 && o <= 9) || o == 13) { ++g_cursor; return; }   // курсор -- прерывание, по правилам
            wp = o < 2;
        }
        if (!g_viol) { g_first_page = page; g_first_addr = a; g_first_pc = pc; }
        ++g_viol;
        bool early = now < fr_s;
        if (early) ++g_early;
        if (wp) { if (!g_wp) g_wp_pc = pc; ++g_wp; if (early) ++g_early_wp; }
        bool known = false;
        for (int i = 0; i < g_npc; ++i) known |= g_pcs[i] == pc;
        if (!known && g_npc < 8) g_pcs[g_npc++] = pc;
    }

    // слой блиттера (показываемая страница, с курсором): 256 строк памяти x BLIT_ROW_BYTES байт
    void snapshot(uint8_t * dst)
    {
        if (!ready_) { memset(dst, 0, 256 * BLIT_ROW_BYTES); return; }
        blit_cursor_poll(&ctx);
        int k = blit_shown(&ctx);
        for (int r = 0; r < 256; ++r) blit_row(&ctx, k, r, dst + r * BLIT_ROW_BYTES);
    }

    void reset_machine()
    {
        // сброс машины не трогает ни ESP, ни ящик (hdl/db_port.v): STOP после сброса программа шлёт сама
    }

    // счётчики модели времени одной строкой JSON (времена в мкс)
    std::string stat_json() const
    {
        auto us = [this](uint64_t c) { return (unsigned long long)(c * 1000000ull / cpu_hz); };
        char b[1300], g[420];
        int n = snprintf(g, sizeof g, "\"guardViol\":%llu,\"guardFirst\":\"%d:%04x\",\"guardFirstPc\":\"%04x\",\"guardPcs\":[",
                         (unsigned long long)g_viol, g_first_page, g_first_addr, g_first_pc & 0xffff);
        for (int i = 0; i < g_npc; ++i) n += snprintf(g + n, sizeof g - n, "%s\"%04x\"", i ? "," : "", g_pcs[i] & 0xffff);
        snprintf(g + n, sizeof g - n, "],\"guardCursor\":%llu,\"guardWp\":%llu,\"guardWpPc\":\"%04x\",\"guardEarly\":%llu,"
                 "\"guardEarlyWp\":%llu,\"phase\":%d,\"blitFirst\":%d,\"notify\":%d",
                 (unsigned long long)g_cursor, (unsigned long long)g_wp, g_wp_pc & 0xffff, (unsigned long long)g_early,
                 (unsigned long long)g_early_wp, phase_us, (int)blit_first, (int)notify);
        snprintf(b, sizeof b, "{\"steps\":%llu,\"full64\":%llu,\"stepMax\":%u,\"frameCmdsMax\":%u,\"late\":%llu,"
                 "\"mbox\":%llu,\"mboxUsMin\":%llu,\"mboxUsMax\":%llu,\"mboxUsAvg\":%llu,\"mboxLost\":%u,"
                 "\"waits\":%u,\"frameStartUsMin\":%llu,\"frameStartUsMax\":%llu,\"frameStartUsAvg\":%llu,"
                 "\"waitUsMax\":%llu,\"waitUsAvg\":%llu,\"cmds\":%u,\"errors\":%u,\"err\":%d,\"espMs\":%llu,%s}",
                 (unsigned long long)n_steps, (unsigned long long)n_full, step_max, frame_cmds_max,
                 (unsigned long long)n_late, (unsigned long long)mb_n_given, mb_n_given ? us(mb_dmin) : 0ull,
                 us(mb_dmax), mb_n_given ? us(mb_dsum / mb_n_given) : 0ull, mbox_lost, n_wait,
                 n_wait ? us(fs_min) : 0ull, us(fs_max), n_wait ? us(fs_sum / n_wait) : 0ull, us(wait_max),
                 n_wait ? us(esp_busy_cycles / n_wait) : 0ull, ctx.st.cmds, ctx.st.errors, ctx.err,
                 (unsigned long long)(ctx.cost_ns / 1000000ull), g);
        return b;
    }

    // свод (ред. 3.7): байт плана p колонки c строки памяти = (процессор & ~M) | P; кусок колонки -- {M01, P0, P1,
    // M23, P2, P3}: планы 8000h/A000h под M01, C000h/E000h под M23
    static inline uint8_t merge(uint8_t cpu, const uint8_t * lrow, int col, int plane)
    {
        const uint8_t * q = lrow + col * 6;
        static const int mo[4] = { 0, 0, 3, 3 }, po[4] = { 1, 2, 4, 5 };
        return (uint8_t)((cpu & (uint8_t)~q[mo[plane]]) | q[po[plane]]);
    }

    // горизонтальная прокрутка VGA (порт 3Bh, ред. 3.8): точка экрана x = точка памяти (x + n) mod 256; в кадре
    // 512 точек -- (X + 2n) mod 512. Строка кадра row из w точек (256 или 512) сдвигается на месте
    static inline void hscroll_row(uint8_t * row, int w, int n)
    {
        int s = (w == 512 ? 2 * n : n) % w;
        if (!s) return;
        uint8_t tmp[512];
        for (int x = 0; x < w; ++x) tmp[x] = row[(x + s) % w];
        memcpy(row, tmp, (size_t)w);
    }
};
