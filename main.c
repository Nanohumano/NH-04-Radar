/*
 * Radar — NANOHUMANO LABS app for ESP32_P4_Launcher (M5Stack Tab5, 1280x720).
 *
 * The aircraft around Andratx from ADS-B (adsb.lol: open data, no API key): a radar scope with the coasts of
 * Mallorca, Menorca and Ibiza, each aircraft pointing where it flies (coloured by altitude, with its trail),
 * moved on between updates by its speed. Tap one (on the scope or in the list) for its details.
 * Ranges 50 / 100 / 200 / 400 km. Data every 6 s, fetched by a worker thread.
 *
 * Args (optional): <lat> <lon> <name>   e.g.  39.57 2.42 Andratx
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nh.h"

#define W UI_W
#define H UI_H
#define PI_F 3.14159265f
#define MAXAC 160
#define TRAIL 14
#define FETCH_EVERY_MS 6000
#define STALE_US (75LL * 1000000)

/* the scope */
#define CX 392
#define CY 404
#define R  292

enum { ID_AC = 1, ID_ROW = 170, ID_RANGE = 180 };

static const int RANGES_KM[4] = { 50, 100, 200, 400 };
static const char *const DIR8[8] = { "N", "NE", "E", "SE", "S", "SO", "O", "NO" };

typedef struct {
    char hex[8], flight[10], reg[12], type[8];
    double lat, lon;                 /* at t */
    float alt, gs, track, rate;      /* ft (-1: on the ground), kt, deg, ft/min */
    int squawk;
    bool emerg, has_track;
    int64_t t;                       /* when the position was taken (our clock) */
    float tlat[TRAIL], tlon[TRAIL];  /* the trail, oldest first */
    int ntrail;
} ac_t;

static double s_lat = 39.576, s_lon = 2.420;
static char s_place[40] = "Andratx";
static int s_range = 1;                              /* index in RANGES_KM */

static papp_mutex_t *s_mx;
static ac_t s_ac[MAXAC];
static int s_nac;
static char s_sel[8];                                /* the selected aircraft's hex */
static int64_t s_got_at;                             /* last good data */
static char s_status[48] = "Conectando...";
static volatile bool s_quit, s_refetch;
static papp_sem_t *s_wake;

/* ── Coasts (lon, lat), rough but recognisable ─────────────────────────── */
static const float MALLORCA[][2] = {
    { 3.21f, 39.96f }, { 3.15f, 39.93f }, { 3.09f, 39.90f }, { 3.12f, 39.87f }, { 3.14f, 39.84f }, { 3.13f, 39.80f },
    { 3.16f, 39.77f }, { 3.22f, 39.75f }, { 3.27f, 39.74f }, { 3.33f, 39.76f }, { 3.37f, 39.73f }, { 3.42f, 39.74f },
    { 3.46f, 39.72f }, { 3.48f, 39.70f }, { 3.44f, 39.66f }, { 3.40f, 39.61f }, { 3.37f, 39.57f }, { 3.33f, 39.54f },
    { 3.30f, 39.49f }, { 3.27f, 39.42f }, { 3.24f, 39.37f }, { 3.18f, 39.33f }, { 3.11f, 39.29f }, { 3.05f, 39.26f },
    { 2.99f, 39.31f }, { 2.95f, 39.36f }, { 2.87f, 39.37f }, { 2.79f, 39.36f }, { 2.76f, 39.43f }, { 2.75f, 39.50f },
    { 2.71f, 39.53f }, { 2.65f, 39.56f }, { 2.60f, 39.55f }, { 2.54f, 39.53f }, { 2.52f, 39.46f }, { 2.47f, 39.48f },
    { 2.47f, 39.51f }, { 2.42f, 39.52f }, { 2.38f, 39.54f }, { 2.35f, 39.58f }, { 2.40f, 39.61f }, { 2.48f, 39.65f },
    { 2.51f, 39.69f }, { 2.60f, 39.73f }, { 2.64f, 39.75f }, { 2.69f, 39.80f }, { 2.80f, 39.86f }, { 2.93f, 39.90f },
    { 3.06f, 39.92f }, { 3.12f, 39.94f }, { 3.21f, 39.96f },
};
static const float DRAGONERA[][2] = { { 2.31f, 39.58f }, { 2.34f, 39.60f }, { 2.36f, 39.59f }, { 2.33f, 39.57f }, { 2.31f, 39.58f } };
static const float CABRERA[][2] = { { 2.92f, 39.13f }, { 2.97f, 39.16f }, { 3.00f, 39.14f }, { 2.96f, 39.12f }, { 2.92f, 39.13f } };
static const float MENORCA[][2] = {
    { 3.83f, 40.00f }, { 3.90f, 40.05f }, { 4.00f, 40.06f }, { 4.09f, 40.09f }, { 4.16f, 40.06f }, { 4.22f, 39.98f },
    { 4.30f, 39.90f }, { 4.29f, 39.83f }, { 4.26f, 39.81f }, { 4.15f, 39.85f }, { 4.05f, 39.90f }, { 3.95f, 39.92f },
    { 3.83f, 39.93f }, { 3.79f, 39.96f }, { 3.83f, 40.00f },
};
static const float IBIZA[][2] = {
    { 1.21f, 38.97f }, { 1.30f, 39.02f }, { 1.38f, 39.08f }, { 1.52f, 39.11f }, { 1.60f, 39.03f }, { 1.53f, 38.98f },
    { 1.44f, 38.91f }, { 1.39f, 38.83f }, { 1.30f, 38.86f }, { 1.25f, 38.87f }, { 1.21f, 38.97f },
};
static const float FORMENTERA[][2] = {
    { 1.38f, 38.73f }, { 1.45f, 38.71f }, { 1.54f, 38.67f }, { 1.58f, 38.66f }, { 1.43f, 38.64f }, { 1.39f, 38.68f },
    { 1.38f, 38.73f },
};

/* ── Geometry ─────────────────────────────────────────────────────────── */

static float range_nm(void) { return RANGES_KM[s_range] / 1.852f; }

/* nautical miles east / north of home */
static void to_nm(double lat, double lon, float *ex, float *ny)
{
    *ex = (float)((lon - s_lon) * 60.0 * cos(s_lat * PI_F / 180.0));
    *ny = (float)((lat - s_lat) * 60.0);
}

static void to_px(double lat, double lon, float *x, float *y)
{
    float ex, ny;
    to_nm(lat, lon, &ex, &ny);
    float k = R / range_nm();
    *x = CX + ex * k;
    *y = CY - ny * k;
}

static bool in_scope(float x, float y, float margin) { return (x - CX) * (x - CX) + (y - CY) * (y - CY) <= (R - margin) * (R - margin); }

/* a line clipped to the scope's circle */
static void scope_line(float x0, float y0, float x1, float y1, float w, uint16_t c)
{
    float dx = x1 - x0, dy = y1 - y0, fx = x0 - CX, fy = y0 - CY;
    float a = dx * dx + dy * dy, b = 2 * (fx * dx + fy * dy), cc = fx * fx + fy * fy - (float)R * R;
    if (a < 1e-6f) return;
    float disc = b * b - 4 * a * cc;
    if (disc <= 0) return;
    float sq = sqrtf(disc), t0 = (-b - sq) / (2 * a), t1 = (-b + sq) / (2 * a);
    if (t0 < 0) t0 = 0;
    if (t1 > 1) t1 = 1;
    if (t0 >= t1) return;
    ui_line(x0 + dx * t0, y0 + dy * t0, x0 + dx * t1, y0 + dy * t1, w, c);
}

static void coast(const float (*p)[2], int n, uint16_t c)
{
    float px0, py0;
    to_px(p[0][1], p[0][0], &px0, &py0);
    for (int i = 1; i < n; i++) {
        float x, y;
        to_px(p[i][1], p[i][0], &x, &y);
        scope_line(px0, py0, x, y, 2, c);
        px0 = x; py0 = y;
    }
}

/* where the aircraft is now: its last position moved on by its speed and track */
static void ac_now(const ac_t *a, int64_t now, double *lat, double *lon)
{
    *lat = a->lat; *lon = a->lon;
    if (!a->has_track || a->alt < 0 || a->gs < 30) return;
    float dt = (float)(now - a->t) / 1e6f;
    if (dt > 30) dt = 30;
    float nm = a->gs * dt / 3600.f, tr = a->track * PI_F / 180.f;
    *lat += nm * cosf(tr) / 60.0;
    *lon += nm * sinf(tr) / (60.0 * cos(*lat * PI_F / 180.0));
}

static void dist_dir(double lat, double lon, float *km, int *dir8)
{
    float ex, ny;
    to_nm(lat, lon, &ex, &ny);
    *km = sqrtf(ex * ex + ny * ny) * 1.852f;
    float b = atan2f(ex, ny) * 180.f / PI_F;
    if (b < 0) b += 360;
    *dir8 = ((int)floorf((b + 22.5f) / 45.f)) % 8;
}

static uint16_t alt_color(const ac_t *a)
{
    if (a->emerg) return C_RED;
    if (a->alt < 0) return C_FAINT;
    if (a->alt < 10000) return C_ORANGE;
    if (a->alt < 25000) return C_MINT;
    return C_TEXT;
}

/* ── Data ─────────────────────────────────────────────────────────────── */

static void trim(char *s)
{
    int n = (int)strlen(s);
    while (n > 0 && s[n - 1] == ' ') s[--n] = 0;
}

/* one aircraft object (0-terminated) into a */
static bool parse_ac(const char *o, ac_t *a)
{
    memset(a, 0, sizeof(*a));
    double v;
    if (!nh_jstr(o, "hex", a->hex, sizeof(a->hex))) return false;
    if (!nh_jnum(o, "lat", &a->lat) || !nh_jnum(o, "lon", &a->lon)) return false;
    nh_jstr(o, "flight", a->flight, sizeof(a->flight));
    trim(a->flight);
    nh_jstr(o, "r", a->reg, sizeof(a->reg));
    nh_jstr(o, "t", a->type, sizeof(a->type));
    char s[16];
    if (nh_jstr(o, "alt_baro", s, sizeof(s)) && !strcmp(s, "ground")) a->alt = -1;
    else a->alt = nh_jnum(o, "alt_baro", &v) ? (float)v : (nh_jnum(o, "alt_geom", &v) ? (float)v : 0);
    a->gs = nh_jnum(o, "gs", &v) ? (float)v : 0;
    a->has_track = nh_jnum(o, "track", &v) || nh_jnum(o, "true_heading", &v);
    a->track = a->has_track ? (float)v : 0;
    a->rate = nh_jnum(o, "baro_rate", &v) ? (float)v : (nh_jnum(o, "geom_rate", &v) ? (float)v : 0);
    a->squawk = nh_jstr(o, "squawk", s, sizeof(s)) ? atoi(s) : 0;
    a->emerg = a->squawk == 7500 || a->squawk == 7600 || a->squawk == 7700 ||
               (nh_jstr(o, "emergency", s, sizeof(s)) && strcmp(s, "none") != 0);
    double seen = 0;
    nh_jnum(o, "seen_pos", &seen);
    a->t = papp_time_us() - (int64_t)(seen * 1e6);
    return true;
}

static ac_t s_tmp[MAXAC];

static void fetch(void)
{
    char url[160];
    int nm = (int)ceilf(range_nm() * 1.15f) + 5;
    if (nm > 250) nm = 250;
    snprintf(url, sizeof(url), "https://api.adsb.lol/v2/point/%.4f/%.4f/%d", s_lat, s_lon, nm);
    int st;
    char *js = nh_http_get(url, &st);
    if (st != 200 || !js) {
        papp_mutex_lock(s_mx);
        snprintf(s_status, sizeof(s_status), st < 0 ? "Sin conexion" : "Error %d", st);
        papp_mutex_unlock(s_mx);
        free(js);
        return;
    }
    int n = 0;
    char *p = strstr(js, "\"ac\"");
    p = p ? strchr(p, '[') : NULL;
    while (p && n < MAXAC) {
        char *o = strchr(p, '{');
        if (!o) break;
        char *end = strchr(p, ']');                  /* the list's end (objects hold only flat arrays) */
        int depth = 0;
        char *q = o;
        for (; *q; q++) {
            if (*q == '{') depth++;
            else if (*q == '}' && --depth == 0) break;
            else if (*q == '[') { char *e = strchr(q, ']'); if (e) q = e; }   /* "mlat":[] etc. */
        }
        if (!*q) break;
        if (end && end < o) break;
        char keep = q[1];
        q[1] = 0;
        if (parse_ac(o, &s_tmp[n])) n++;
        q[1] = keep;
        p = q + 1;
    }
    free(js);
    /* merge: keep each aircraft's trail */
    int64_t now = papp_time_us();
    papp_mutex_lock(s_mx);
    for (int i = 0; i < n; i++) {
        ac_t *a = &s_tmp[i];
        for (int j = 0; j < s_nac; j++) {
            ac_t *o = &s_ac[j];
            if (strcmp(o->hex, a->hex)) continue;
            memcpy(a->tlat, o->tlat, sizeof(a->tlat));
            memcpy(a->tlon, o->tlon, sizeof(a->tlon));
            a->ntrail = o->ntrail;
            if (!a->flight[0]) snprintf(a->flight, sizeof(a->flight), "%s", o->flight);
            if (a->lat != o->lat || a->lon != o->lon) {      /* a new point: the old one goes on the trail */
                if (a->ntrail == TRAIL) {
                    memmove(a->tlat, a->tlat + 1, (TRAIL - 1) * sizeof(float));
                    memmove(a->tlon, a->tlon + 1, (TRAIL - 1) * sizeof(float));
                    a->ntrail--;
                }
                a->tlat[a->ntrail] = (float)o->lat;
                a->tlon[a->ntrail] = (float)o->lon;
                a->ntrail++;
            }
            break;
        }
    }
    /* aircraft not in this answer stay a little (a missed message), then go */
    for (int j = 0; j < s_nac && n < MAXAC; j++) {
        bool found = false;
        for (int i = 0; i < n && !found; i++) found = !strcmp(s_tmp[i].hex, s_ac[j].hex);
        if (!found && now - s_ac[j].t < STALE_US) s_tmp[n++] = s_ac[j];
    }
    memcpy(s_ac, s_tmp, n * sizeof(ac_t));
    s_nac = n;
    s_got_at = now;
    s_status[0] = 0;
    papp_mutex_unlock(s_mx);
}

static bool net_up(void)
{
    const papp_if_net_t *net = papp_net();
    if (!net || net->up(15000) != PAPP_E_OK) return false;
    papp_net_event_t e;
    while (net->poll_event(&e)) {}
    return true;
}

static int fetch_thread(void *arg)
{
    (void)arg;
    while (!s_quit && !papp_exit_requested()) {
        if (net_up()) fetch();
        else {
            papp_mutex_lock(s_mx);
            snprintf(s_status, sizeof(s_status), "Sin WiFi");
            papp_mutex_unlock(s_mx);
        }
        papp_sem_take(s_wake, FETCH_EVERY_MS);       /* or sooner, when the range changes */
    }
    return 0;
}

/* ── Drawing ──────────────────────────────────────────────────────────── */

static void draw_plane(float x, float y, float track, float sz, uint16_t c)
{
    float t = track * PI_F / 180.f, sx = sinf(t), cy = -cosf(t);      /* forward, on screen */
    float px = -cy, py = sx;                                           /* to the right */
    float nx = x + sx * sz, ny = y + cy * sz;                          /* the nose */
    float bx = x - sx * sz * .7f, by = y - cy * sz * .7f;              /* the tail */
    nh_tri(nx, ny, bx + px * sz * .75f, by + py * sz * .75f, x - sx * sz * .25f, y - cy * sz * .25f, c);
    nh_tri(nx, ny, bx - px * sz * .75f, by - py * sz * .75f, x - sx * sz * .25f, y - cy * sz * .25f, c);
}

static int s_lab[MAXAC][4], s_nlab;               /* labels drawn this frame: x0 y0 x1 y1 */

/* a label right of (or left of) a point, only where it fits: inside the scope, on no other label */
static void label(float x, float y, const char *t, const ui_font_t *f, uint16_t c, bool force)
{
    int w = ui_text_w(f, t), h = ui_line_h(f) - 6;
    for (int side = 0; side < 2; side++) {
        int lx = side ? (int)x - 16 - w : (int)x + 16, ly = (int)y - 16 - h / 2;
        bool ok = in_scope((float)lx, (float)ly, 2) && in_scope((float)(lx + w), (float)ly, 2) &&
                  in_scope((float)lx, (float)(ly + h), 2) && in_scope((float)(lx + w), (float)(ly + h), 2);
        for (int i = 0; ok && i < s_nlab; i++)
            if (lx < s_lab[i][2] && lx + w > s_lab[i][0] && ly < s_lab[i][3] && ly + h > s_lab[i][1]) ok = false;
        if (!ok && !force) continue;
        ui_text_l(f, lx, ly + h / 2, t, c);
        if (s_nlab < MAXAC) { s_lab[s_nlab][0] = lx; s_lab[s_nlab][1] = ly; s_lab[s_nlab][2] = lx + w; s_lab[s_nlab][3] = ly + h; s_nlab++; }
        return;
    }
}

static void draw_scope(int64_t now, const int *order, int n)
{
    /* the labels keep clear of the N and of home's name */
    s_lab[0][0] = CX - 20; s_lab[0][1] = CY - R; s_lab[0][2] = CX + 20; s_lab[0][3] = CY - R + 36;
    s_lab[1][0] = CX - 10; s_lab[1][1] = CY - 10; s_lab[1][2] = CX + 16 + ui_text_w(ui_small, s_place); s_lab[1][3] = CY + 30;
    s_nlab = 2;
    /* the scope: a dark disc, rings, the cross */
    ui_disc(CX, CY, R + 6, C_BORDER, 255);
    ui_disc(CX, CY, R + 2, UI_RGB(0x07131A), 255);
    for (int i = 1; i <= 4; i++) {
        float r = R * i / 4.f;
        for (int k = 0; k < 120; k++) {                      /* a dotted ring */
            float a = k * 2 * PI_F / 120;
            ui_disc(CX + cosf(a) * r, CY + sinf(a) * r, i == 4 ? 1.6f : 1.2f, i == 4 ? C_MINT : C_BORDER, 255);
        }
        char b[16];
        snprintf(b, sizeof(b), "%d km", RANGES_KM[s_range] * i / 4);
        ui_text_l(ui_small, CX + 8, CY + (int)r - 14, b, C_FAINT);
    }
    ui_line(CX - R, CY, CX + R, CY, 1, C_BORDER);
    ui_line(CX, CY - R, CX, CY + R, 1, C_BORDER);
    ui_text_c(ui_med, CX, CY - R - 18 + 34, "N", C_MINT);

    /* the islands */
    uint16_t land = UI_RGB(0x3D6B5E);
    coast(MALLORCA, sizeof(MALLORCA) / sizeof(MALLORCA[0]), land);
    coast(DRAGONERA, 5, land);
    coast(CABRERA, 5, land);
    coast(MENORCA, sizeof(MENORCA) / sizeof(MENORCA[0]), land);
    coast(IBIZA, sizeof(IBIZA) / sizeof(IBIZA[0]), land);
    coast(FORMENTERA, sizeof(FORMENTERA) / sizeof(FORMENTERA[0]), land);
    float x, y;
    to_px(39.5517, 2.7388, &x, &y);                          /* Palma airport */
    if (in_scope(x, y, 10)) {
        ui_fill((int)x - 5, (int)y - 5, 10, 10, C_DIM);
        if (s_range <= 1) ui_text_l(ui_small, (int)x + 10, (int)y + 1, "PMI", C_DIM);
    }
    ui_disc(CX, CY, 6, C_MINT, 255);                         /* home */
    ui_text_l(ui_small, CX + 12, CY + 16, s_place, C_MINT);

    /* the aircraft: the selected one's label first (the others keep clear of it), the near ones' labels next */
    int sel = -1;
    for (int k = 0; k < n; k++) {
        const ac_t *a = &s_ac[order[k]];
        if (strcmp(a->hex, s_sel)) continue;
        double la, lo;
        ac_now(a, now, &la, &lo);
        to_px(la, lo, &x, &y);
        if (in_scope(x, y, 8)) label(x, y, a->flight[0] ? a->flight : a->hex, ui_med, C_MINT, true);
    }
    for (int k = 0; k < n; k++) {
        const ac_t *a = &s_ac[order[k]];
        if (!strcmp(a->hex, s_sel) || !a->flight[0]) continue;
        double la, lo;
        ac_now(a, now, &la, &lo);
        to_px(la, lo, &x, &y);
        if (in_scope(x, y, 8)) label(x, y, a->flight, ui_small, ui_mix(alt_color(a), C_BG, 60), false);
    }
    for (int k = n - 1; k >= 0; k--) {
        const ac_t *a = &s_ac[order[k]];
        if (!strcmp(a->hex, s_sel)) { sel = order[k]; continue; }
        double la, lo;
        ac_now(a, now, &la, &lo);
        to_px(la, lo, &x, &y);
        if (!in_scope(x, y, 8)) continue;
        uint16_t c = alt_color(a);
        for (int i = 0; i < a->ntrail; i++) {
            float tx, ty;
            to_px(a->tlat[i], a->tlon[i], &tx, &ty);
            if (in_scope(tx, ty, 4)) ui_disc(tx, ty, 1.5f, c, 60 + 140 * i / TRAIL);
        }
        if (a->has_track) draw_plane(x, y, a->track, 13, c);
        else ui_disc(x, y, 6, c, 255);
        ui_hit((int)x - 24, (int)y - 24, 48, 48, ID_AC + order[k], UI_TAP);
    }
    if (sel >= 0) {
        const ac_t *a = &s_ac[sel];
        double la, lo;
        ac_now(a, now, &la, &lo);
        to_px(la, lo, &x, &y);
        if (in_scope(x, y, 8)) {
            for (int i = 0; i < a->ntrail; i++) {
                float tx, ty;
                to_px(a->tlat[i], a->tlon[i], &tx, &ty);
                if (in_scope(tx, ty, 4)) ui_disc(tx, ty, 2.2f, C_MINT, 90 + 160 * i / TRAIL);
            }
            ui_disc(x, y, 24, C_MINT, 50);
            if (a->has_track) draw_plane(x, y, a->track, 17, C_MINT);
            else ui_disc(x, y, 8, C_MINT, 255);
        }
    }
    if (n == 0 && s_got_at) {
        char b[48];
        snprintf(b, sizeof(b), "Sin aviones a menos de %d km", RANGES_KM[s_range]);
        ui_text_c(ui_small, CX, CY - 110, b, C_FAINT);
    }
}

static void draw_side(int64_t now, const int *order, int n)
{
    const int x0 = 724, w = W - 24 - x0;
    /* ranges */
    for (int i = 0; i < 4; i++) {
        int bw = (w - 30) / 4, bx = x0 + i * (bw + 10);
        bool on = i == s_range;
        ui_rrect(bx, 104, bw, 50, 25, ui_pressed_color(ID_RANGE + i, on ? C_MINT : C_RAISED));
        char b[16];
        snprintf(b, sizeof(b), "%d km", RANGES_KM[i]);
        ui_text_c(ui_small, bx + bw / 2, 129, b, on ? C_INK : C_DIM);
        ui_hit(bx, 98, bw, 62, ID_RANGE + i, UI_TAP);
    }

    /* the selected aircraft */
    nh_card(x0, 170, w, 222);
    int si = -1;
    for (int i = 0; i < s_nac; i++) if (s_sel[0] && !strcmp(s_ac[i].hex, s_sel)) si = i;
    char b[96];
    if (si < 0) {
        nh_text_spaced(ui_small, x0 + 24, 200, "AVION", C_MINT, 3);
        ui_text_c(ui_med, x0 + w / 2, 270, "Toca un avion", C_DIM);
        ui_text_c(ui_small, x0 + w / 2, 318, "en el radar o en la lista", C_FAINT);
    } else {
        const ac_t *a = &s_ac[si];
        double la, lo;
        ac_now(a, now, &la, &lo);
        float km;
        int d8;
        dist_dir(la, lo, &km, &d8);
        ui_text_l(ui_large, x0 + 24, 212, a->flight[0] ? a->flight : a->hex, C_TEXT);
        snprintf(b, sizeof(b), "%s%s%s", a->type, a->type[0] && a->reg[0] ? "  -  " : "", a->reg);
        ui_text_r(ui_small, x0 + w - 24, 212, b, C_DIM);
        int y = 268;
        if (a->alt < 0) snprintf(b, sizeof(b), "En tierra");
        else {
            char m[16];
            nh_thousands(m, sizeof(m), (long long)lroundf(a->alt * .3048f));
            snprintf(b, sizeof(b), "FL%03d  %s m", (int)lroundf(a->alt / 100), m);
        }
        ui_text_l(ui_small, x0 + 24, y, "Altitud", C_FAINT);
        ui_text_l(ui_med, x0 + 140, y, b, alt_color(a));
        if (a->alt >= 0 && fabsf(a->rate) > 300) {
            snprintf(b, sizeof(b), "%c%d m/min", a->rate > 0 ? '+' : '-', (int)lroundf(fabsf(a->rate) * .3048f));
            ui_text_r(ui_small, x0 + w - 24, y, b, a->rate > 0 ? C_MINT : C_ORANGE);
        }
        y += 44;
        snprintf(b, sizeof(b), "%d km/h", (int)lroundf(a->gs * 1.852f));
        ui_text_l(ui_small, x0 + 24, y, "Velocidad", C_FAINT);
        ui_text_l(ui_med, x0 + 140, y, b, C_TEXT);
        if (a->has_track) {
            snprintf(b, sizeof(b), "rumbo %d  %s", (int)lroundf(a->track) % 360, DIR8[((int)floorf((a->track + 22.5f) / 45.f)) % 8]);
            ui_text_r(ui_small, x0 + w - 24, y, b, C_DIM);
        }
        y += 44;
        snprintf(b, sizeof(b), "%.0f km al %s", km, DIR8[d8]);
        ui_text_l(ui_small, x0 + 24, y, "Distancia", C_FAINT);
        ui_text_l(ui_med, x0 + 140, y, b, C_TEXT);
        if (a->squawk) {
            snprintf(b, sizeof(b), "%s %04d", a->emerg ? "EMERGENCIA" : "squawk", a->squawk);
            ui_text_r(ui_small, x0 + w - 24, y, b, a->emerg ? C_RED : C_FAINT);
        }
    }

    /* the nearest ones */
    nh_card(x0, 404, w, H - 20 - 404);
    nh_text_spaced(ui_small, x0 + 24, 432, "MAS CERCA", C_MINT, 3);
    snprintf(b, sizeof(b), "%d aviones", n);
    ui_text_r(ui_small, x0 + w - 24, 432, b, C_FAINT);
    int rows = n < 6 ? n : 6;
    for (int r = 0; r < rows; r++) {
        const ac_t *a = &s_ac[order[r]];
        int y = 474 + r * 38;
        bool sel = !strcmp(a->hex, s_sel);
        if (sel) ui_rrect(x0 + 10, y - 18, w - 20, 36, 8, C_RAISED);
        double la, lo;
        ac_now(a, now, &la, &lo);
        float km;
        int d8;
        dist_dir(la, lo, &km, &d8);
        ui_disc(x0 + 30, y, 6, alt_color(a), 255);
        ui_text_l(ui_small, x0 + 46, y, a->flight[0] ? a->flight : a->hex, sel ? C_MINT : C_TEXT);
        ui_text_l(ui_small, x0 + 186, y, a->type, C_FAINT);
        if (a->alt < 0) snprintf(b, sizeof(b), "tierra");
        else snprintf(b, sizeof(b), "FL%03d", (int)lroundf(a->alt / 100));
        ui_text_l(ui_small, x0 + 268, y, b, C_DIM);
        snprintf(b, sizeof(b), "%.0f km", km);
        ui_text_r(ui_small, x0 + w - 24, y, b, C_DIM);
        ui_hit(x0 + 10, y - 19, w - 20, 38, ID_ROW + r, UI_TAP);
    }
    if (n == 0) ui_text_c(ui_small, x0 + w / 2, 520, s_got_at ? "Cielo despejado de aviones" : "Buscando...", C_FAINT);
}

static int s_order[MAXAC], s_norder;

static void draw(papp_surface_t *s)
{
    int64_t now = papp_time_us();
    papp_mutex_lock(s_mx);
    /* nearest first, within the range */
    s_norder = 0;
    float d[MAXAC];
    for (int i = 0; i < s_nac; i++) {
        double la, lo;
        ac_now(&s_ac[i], now, &la, &lo);
        float km;
        int d8;
        dist_dir(la, lo, &km, &d8);
        if (km > RANGES_KM[s_range]) continue;
        d[s_norder] = km;
        int j = s_norder++;
        while (j > 0 && d[j - 1] > km) { d[j] = d[j - 1]; s_order[j] = s_order[j - 1]; j--; }
        d[j] = km;
        s_order[j] = i;
    }
    nh_begin(s);
    char sub[64];
    if (s_status[0]) snprintf(sub, sizeof(sub), "%s", s_status);
    else snprintf(sub, sizeof(sub), "%s  -  datos adsb.lol", s_place);
    nh_header("Radar", sub, NULL);
    draw_scope(now, s_order, s_norder);
    draw_side(now, s_order, s_norder);
    papp_mutex_unlock(s_mx);
    ui_end(s);
}

static void act(int id, int x)
{
    (void)x;
    if (id == NH_ID_CLOSE) { s_quit = true; return; }
    papp_mutex_lock(s_mx);
    if (id >= ID_RANGE && id < ID_RANGE + 4) {
        s_range = id - ID_RANGE;
        papp_sem_give(s_wake);                       /* fetch for the new range now */
    } else if (id >= ID_ROW && id < ID_ROW + 6) {
        int r = id - ID_ROW;
        if (r < s_norder) snprintf(s_sel, sizeof(s_sel), "%s", s_ac[s_order[r]].hex);
    } else if (id >= ID_AC && id < ID_AC + MAXAC) {
        int i = id - ID_AC;
        if (i < s_nac) {
            if (!strcmp(s_sel, s_ac[i].hex)) s_sel[0] = 0;
            else snprintf(s_sel, sizeof(s_sel), "%s", s_ac[i].hex);
        }
    }
    papp_mutex_unlock(s_mx);
}

int main(int argc, char **argv)
{
    if (argc >= 3) { s_lat = atof(argv[1]); s_lon = atof(argv[2]); }
    if (argc >= 4) snprintf(s_place, sizeof(s_place), "%s", argv[3]);
    papp_surface_t *s = ui_open();
    if (!s) return 1;
    s_mx = papp_mutex_create(false);
    s_wake = papp_sem_create(0, 1);
    papp_thread_cfg_t tc = { .name = "radar_net", .stack_size = 12288, .prio = PAPP_PRIO_NORMAL, .core = 0 };
    papp_thread_t *th = papp_thread_create(fetch_thread, NULL, &tc);

    uint32_t prev = 0;
    while (!papp_exit_requested() && !s_quit) {
        ui_touch(s, act);
        papp_gamepad_t g;                            /* a pad: left / right the range, up / down the list */
        uint32_t b = papp_input_gamepad(0, &g) ? g.buttons : 0, hit = b & ~prev;
        prev = b;
        if (hit & PAPP_BTN_LEFT && s_range > 0) act(ID_RANGE + s_range - 1, 0);
        if (hit & PAPP_BTN_RIGHT && s_range < 3) act(ID_RANGE + s_range + 1, 0);
        if (hit & (PAPP_BTN_UP | PAPP_BTN_DOWN)) {
            papp_mutex_lock(s_mx);
            int cur = -1, n = s_norder < 6 ? s_norder : 6;
            for (int r = 0; r < n; r++) if (!strcmp(s_ac[s_order[r]].hex, s_sel)) cur = r;
            papp_mutex_unlock(s_mx);
            if (n > 0) act(ID_ROW + (hit & PAPP_BTN_DOWN ? (cur + 1) % n : (cur <= 0 ? n - 1 : cur - 1)), 0);
        }
        draw(s);
        papp_delay_ms(60);
    }
    s_quit = true;
    papp_sem_give(s_wake);
    if (th) papp_thread_join(th, 20000, NULL);
    return 0;
}
