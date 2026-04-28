/* ============================================================
 * scenario.c  — JSON scenario loader
 *
 * Parses the JSON format required by the problem statement:
 * {
 *   "simulation_parameters": {
 *     "horizon_s": 1800,
 *     "decision_step_s": 10,
 *     "energy_budget_mj": 150000
 *   },
 *   "satellite_initial_state": {
 *     "r_m": 6771000,
 *     "theta_deg": 0.0,
 *     "omega_rad_s": 0.001093,
 *     "semi_major_axis_km": 6771.0,
 *     "eccentricity": 0.001,
 *     "mean_anomaly_rad": 0.0
 *   },
 *   "debris_catalog": [
 *     { "id":1, "r_m":6772000, "theta_deg":10.5,
 *       "vr_cms":-50, "vt_cms":100, "size_cm":5 }, ...
 *   ]
 * }
 * ============================================================ */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "scenario.h"
#include "physics.h"

SimParams g_sim_params = {0};
UplinkEvent g_uplink_events[MAX_UPLINK_EVENTS] = {0};
int         g_uplink_event_count = 0;

/* ---- Tiny JSON helpers ---- */

/* Find next occurrence of key (with surrounding quotes) in buf */
static const char *find_key(const char *buf, const char *key) {
    /* Build search string: "key" */
    char search[128];
    snprintf(search, sizeof(search), "\"%s\"", key);
    return strstr(buf, search);
}

/* Read a double value after "key": in buf */
static double read_double(const char *buf, const char *key, double def) {
    const char *p = find_key(buf, key);
    if (!p) return def;
    /* skip past closing quote and colon */
    p = strchr(p + strlen(key) + 2, ':');
    if (!p) return def;
    /* skip whitespace */
    while (*p == ':' || *p == ' ' || *p == '\t') p++;
    return atof(p);
}

/* Read an integer value after "key": in buf */
static int64_t read_int(const char *buf, const char *key, int64_t def) {
    const char *p = find_key(buf, key);
    if (!p) return def;
    p = strchr(p + strlen(key) + 2, ':');
    if (!p) return def;
    while (*p == ':' || *p == ' ' || *p == '\t') p++;
    return (int64_t)atoll(p);
}

/* Common fields shared by both a debris_catalog entry and an
 * uplink_updates entry — factored out so both parsers agree on
 * exactly the same field names/defaults. */
typedef struct {
    uint32_t id;
    int32_t  r_m;
    int32_t  theta_mdeg;
    int32_t  vr_cms;
    int32_t  vt_cms;
    int32_t  size_cm;
} ParsedDebrisFields;

static void parse_debris_fields(const char *obj, ParsedDebrisFields *out, int64_t default_id) {
    out->id      = (uint32_t)read_int(obj, "id",      default_id);
    out->r_m     = (int32_t) read_int(obj, "r_m",      6772000);
    out->size_cm = (int32_t) read_int(obj, "size_cm",  5);
    out->vr_cms  = (int32_t) read_int(obj, "vr_cms",   0);
    out->vt_cms  = (int32_t) read_int(obj, "vt_cms",   0);

    const char *deg_key = find_key(obj, "theta_deg");
    const char *mdg_key = find_key(obj, "theta_mdeg");
    if (mdg_key) {
        out->theta_mdeg = (int32_t)read_int(obj, "theta_mdeg", 0);
    } else if (deg_key) {
        double deg = read_double(obj, "theta_deg", 0.0);
        out->theta_mdeg = (int32_t)(deg * 1000.0);
    } else {
        out->theta_mdeg = 0;
    }
}

/* ---- Parse debris array ---- */
static void parse_debris_array(const char *buf) {
    const char *arr_start = strstr(buf, "\"debris_catalog\"");
    if (!arr_start) {
        /* try alternate key name used in older scenario files */
        arr_start = strstr(buf, "\"debris_objects\"");
    }
    if (!arr_start) return;

    arr_start = strchr(arr_start, '[');
    if (!arr_start) return;

    /* Bound this scan to the array's own matching ']' — without this,
     * a runaway scan for '{' would spill past debris_catalog into any
     * later JSON section (e.g. uplink_updates) and misparse it as
     * additional catalog entries. */
    int arr_depth = 1;
    const char *arr_end = arr_start + 1;
    while (*arr_end && arr_depth > 0) {
        if (*arr_end == '[') arr_depth++;
        if (*arr_end == ']') arr_depth--;
        arr_end++;
    }

    g_debris_count = 0;
    const char *p = arr_start + 1;

    while (p < arr_end && g_debris_count < MAX_DEBRIS) {
        /* Find next object start */
        p = strchr(p, '{');
        if (!p || p >= arr_end) break;

        /* Extract this object's substring (find matching }) */
        int depth = 1;
        const char *obj_start = p;
        p++;
        while (*p && depth > 0) {
            if (*p == '{') depth++;
            if (*p == '}') depth--;
            p++;
        }
        /* obj_start..p spans the object including braces */
        size_t obj_len = (size_t)(p - obj_start);
        if (obj_len >= 512) obj_len = 511;

        char obj[512];
        memcpy(obj, obj_start, obj_len);
        obj[obj_len] = '\0';

        DebrisEntry *d = &g_debris[g_debris_count];
        memset(d, 0, sizeof(*d));

        ParsedDebrisFields pf;
        parse_debris_fields(obj, &pf, g_debris_count + 1);
        d->id         = pf.id;
        d->r_m        = pf.r_m;
        d->size_cm    = pf.size_cm;
        d->vr_cms     = pf.vr_cms;
        d->vt_cms     = pf.vt_cms;
        d->theta_mdeg = pf.theta_mdeg;
        d->active     = 1;

        /* Also accept debris_initial_distance_km (your original format) */
        {
            const char *dist_key = find_key(obj, "debris_initial_distance_km");
            if (dist_key) {
                double dist_km = read_double(obj, "debris_initial_distance_km", 0.0);
                /* treat as Δr from satellite */
                d->r_m = g_sat.r_m + (int32_t)(dist_km * 1000.0);
            }
        }

        /* eccentricity and mean anomaly offset for Keplerian debris */
        {
            const char *ecc = find_key(obj, "eccentricity");
            const char *mao = find_key(obj, "mean_anomaly_offset_rad");
            (void)ecc; (void)mao;  /* stored but not used in linear model */
        }

        g_debris_count++;
    }
}

/* ---- Parse uplink_updates object: { "10000": [ {...}, ... ], ... } ----
 * Per spec §5.1.4: "dataset ... consisting of the timestamp as the
 * key and the later parameters as a nested object." Each timestamp's
 * value is an array of debris entries (new objects or revised states
 * of existing ones), using the same per-object schema as debris_catalog. */
static void parse_uplink_updates(const char *buf) {
    g_uplink_event_count = 0;

    const char *sec_start = strstr(buf, "\"uplink_updates\"");
    if (!sec_start) return;   /* optional field — absent is fine */

    const char *obj_open = strchr(sec_start, '{');
    if (!obj_open) return;

    /* Find the matching closing brace for the whole uplink_updates object */
    int depth = 1;
    const char *p = obj_open + 1;
    while (*p && depth > 0) {
        if (*p == '{') depth++;
        if (*p == '}') depth--;
        p++;
    }
    const char *sec_end = p;   /* one past the matching '}' */

    p = obj_open + 1;
    while (p < sec_end && g_uplink_event_count < MAX_UPLINK_EVENTS) {
        /* Find next quoted key (the timestamp string) */
        const char *key_start = strchr(p, '"');
        if (!key_start || key_start >= sec_end) break;
        const char *key_end = strchr(key_start + 1, '"');
        if (!key_end || key_end >= sec_end) break;

        char key_buf[16] = {0};
        size_t key_len = (size_t)(key_end - key_start - 1);
        if (key_len >= sizeof(key_buf)) key_len = sizeof(key_buf) - 1;
        memcpy(key_buf, key_start + 1, key_len);
        uint32_t time_ms = (uint32_t)atol(key_buf);

        /* Find this timestamp's array */
        const char *arr_open = strchr(key_end, '[');
        if (!arr_open || arr_open >= sec_end) break;

        int adepth = 1;
        const char *ap = arr_open + 1;
        while (*ap && adepth > 0) {
            if (*ap == '[') adepth++;
            if (*ap == ']') adepth--;
            ap++;
        }
        const char *arr_end = ap;   /* one past matching ']' */

        UplinkEvent *ev = &g_uplink_events[g_uplink_event_count];
        memset(ev, 0, sizeof(*ev));
        ev->time_ms = time_ms;
        ev->entry_count = 0;

        /* Parse each debris object within this timestamp's array */
        const char *op = arr_open;
        while (op < arr_end && ev->entry_count < MAX_UPLINK_ENTRIES_PER_EVENT) {
            op = strchr(op, '{');
            if (!op || op >= arr_end) break;

            int odepth = 1;
            const char *obj_start = op;
            op++;
            while (*op && odepth > 0) {
                if (*op == '{') odepth++;
                if (*op == '}') odepth--;
                op++;
            }
            size_t obj_len = (size_t)(op - obj_start);
            if (obj_len >= 512) obj_len = 511;

            char obj[512];
            memcpy(obj, obj_start, obj_len);
            obj[obj_len] = '\0';

            ParsedDebrisFields pf;
            parse_debris_fields(obj, &pf, ev->entry_count + 1);

            UplinkDebrisUpdate *u = &ev->entries[ev->entry_count];
            u->id         = pf.id;
            u->r_m        = pf.r_m;
            u->theta_mdeg = pf.theta_mdeg;
            u->vr_cms     = pf.vr_cms;
            u->vt_cms     = pf.vt_cms;
            u->size_cm    = pf.size_cm;
            ev->entry_count++;
        }

        g_uplink_event_count++;
        p = arr_end;
    }
}

/* ============================================================
 * PUBLIC: scenario_apply_due_uplinks
 * ============================================================ */
void scenario_apply_due_uplinks(uint32_t sim_time_ms) {
    for (int i = 0; i < g_uplink_event_count; i++) {
        UplinkEvent *ev = &g_uplink_events[i];
        if (ev->applied) continue;
        if (ev->time_ms > sim_time_ms) continue;

        ev->applied = 1;
        int new_count = 0, revised_count = 0, dropped_count = 0;

        for (int j = 0; j < ev->entry_count; j++) {
            UplinkDebrisUpdate *u = &ev->entries[j];

            /* Existing object? Revise its state in place. */
            int found = -1;
            for (int k = 0; k < g_debris_count; k++) {
                if (g_debris[k].active && g_debris[k].id == u->id) { found = k; break; }
            }

            if (found >= 0) {
                g_debris[found].r_m        = u->r_m;
                g_debris[found].theta_mdeg = u->theta_mdeg;
                g_debris[found].vr_cms     = u->vr_cms;
                g_debris[found].vt_cms     = u->vt_cms;
                g_debris[found].size_cm    = u->size_cm;
                revised_count++;
            } else if (g_debris_count < MAX_DEBRIS) {
                DebrisEntry *d = &g_debris[g_debris_count];
                d->id         = u->id;
                d->r_m        = u->r_m;
                d->theta_mdeg = u->theta_mdeg;
                d->vr_cms     = u->vr_cms;
                d->vt_cms     = u->vt_cms;
                d->size_cm    = u->size_cm;
                d->active     = 1;
                g_debris_count++;
                new_count++;
            } else {
                dropped_count++;   /* catalog at MAX_DEBRIS capacity */
            }
        }

        printf("[T=%05ums] T1 [UPLINK] Applied catalog update: new=%d revised=%d",
               sim_time_ms, new_count, revised_count);
        if (dropped_count > 0) {
            printf(" dropped=%d (catalog at MAX_DEBRIS=%d capacity)", dropped_count, MAX_DEBRIS);
        }
        printf("\n");
    }
}

/* ============================================================
 * PUBLIC: scenario_load
 * ============================================================ */
int scenario_load(const char *filename) {
    FILE *f = fopen(filename, "r");
    if (!f) {
        printf("[SCENARIO] Warning: '%s' not found. Using defaults.\n", filename);
        /* sensible defaults so the sim can still run */
        g_sim_params.horizon_ms            = 1800000; /* 30 min */
        g_sim_params.decision_step_ms      = 10000;
        g_sim_params.energy_budget_mj_x100 = 1500000000ULL; /* 150000 mJ * 10000 */

        g_sat.id          = 1;
        g_sat.a           = FLOAT_TO_Q16(6771.0f);
        g_sat.e           = FLOAT_TO_Q16(0.001f);
        g_sat.n           = FLOAT_TO_Q16(0.0011f);
        g_sat.M           = Q16_ZERO;
        g_sat.r_m         = 6771000;
        g_sat.theta_mdeg  = 0;
        g_sat.omega_mdegps = 62; /* ~0.062 deg/s */

        /* Default: 3 debris objects at different angular positions */
        for (int i = 0; i < 3; i++) {
            g_debris[i].id        = (uint32_t)(i + 1);
            g_debris[i].r_m       = 6771000 + (i + 1) * 500;
            g_debris[i].theta_mdeg = (i + 1) * 30000; /* 30°, 60°, 90° */
            g_debris[i].vr_cms    = (i % 2 == 0) ? -20 : 20;
            g_debris[i].vt_cms    = 50 + i * 10;
            g_debris[i].size_cm   = 5 + i * 3;
            g_debris[i].active    = 1;
        }
        g_debris_count = 3;
        return 0;
    }

    /* Read entire file into buffer */
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize <= 0 || fsize > 1048576) { fclose(f); return -1; }

    char *buf = (char *)malloc((size_t)fsize + 1);
    if (!buf) { fclose(f); return -1; }
    if (fread(buf, 1, (size_t)fsize, f) != (size_t)fsize) { free(buf); fclose(f); return -1; }
    buf[fsize] = '\0';
    fclose(f);

    printf("[SCENARIO] Loading from '%s' ...\n", filename);

    /* ---- Simulation parameters ---- */
    {
        double hor_s  = read_double(buf, "horizon_s",       1800.0);
        double step_s = read_double(buf, "decision_step_s",   10.0);
        double bud_mj = read_double(buf, "energy_budget_mj", 150000.0);
        g_sim_params.horizon_ms            = (uint32_t)(hor_s  * 1000.0);
        g_sim_params.decision_step_ms      = (uint32_t)(step_s * 1000.0);
        g_sim_params.energy_budget_mj_x100 = (uint64_t)(bud_mj * 10000.0);
    }

    /* ---- Satellite initial state ---- */
    {
        double r_m    = read_double(buf, "r_m",               6771000.0);
        double th_deg = read_double(buf, "theta_deg",               0.0);
        double a_km   = read_double(buf, "semi_major_axis_km",  6771.0);
        double ecc    = read_double(buf, "eccentricity",          0.001);
        double M_rad  = read_double(buf, "mean_anomaly_rad",       0.0);
        double om_rads= read_double(buf, "omega_rad_s",         0.001093);

        g_sat.id          = 1;
        g_sat.a           = FLOAT_TO_Q16((float)a_km);
        g_sat.e           = FLOAT_TO_Q16((float)ecc);
        /* mean motion from omega_rad_s → Q16 */
        g_sat.n           = FLOAT_TO_Q16((float)om_rads);
        g_sat.M           = FLOAT_TO_Q16((float)M_rad);
        g_sat.r_m         = (int32_t)r_m;
        g_sat.theta_mdeg  = (int32_t)(th_deg * 1000.0);
        g_sat.omega_mdegps = (int32_t)(om_rads * 180000.0 / 3.14159265);
    }

    /* ---- Debris catalog ---- */
    parse_debris_array(buf);

    /* ---- Uplink update schedule (optional field) ---- */
    parse_uplink_updates(buf);

    free(buf);

    printf("[SCENARIO] horizon=%u ms  debris=%d  budget=%.2f mJ\n",
           g_sim_params.horizon_ms, g_debris_count,
           (float)g_sim_params.energy_budget_mj_x100 / 10000.0f);
    if (g_uplink_event_count > 0) {
        printf("[SCENARIO] uplink_updates=%d scheduled event(s)\n", g_uplink_event_count);
    }
    return 0;
}

void scenario_print_params(void) {
    printf("[SCENARIO-PARAMETERS]\n");
    printf("  horizon_ms=%u\n",        g_sim_params.horizon_ms);
    printf("  decision_step_ms=%u\n",  g_sim_params.decision_step_ms);
    printf("  energy_budget_mj=%.2f\n",(float)g_sim_params.energy_budget_mj_x100 / 10000.0f);
    printf("  debris_objects_tracked=%d\n", g_debris_count);
    printf("  satellite_r_m=%d\n",     g_sat.r_m);
    printf("  satellite_theta_mdeg=%d\n", g_sat.theta_mdeg);
}
