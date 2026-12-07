/*
 * THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
 * Engineer:  Thomas Bassett
 * Created:   2026-11-14
 * Modified:  2026-12-06
 *
 * Project:   Smart Grid Test Bench
 * Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
 * Level:     1C - Local Controllers (simulated)
 * File:      Simulated Measurement Nodes & Load Control Unit.
 *
 * Purpose:   Stands in for node hardware on PC, so that host software can be developed and tested
 *            before any board exists. Simulated nodes answer on virtual serial ports exactly as real
 *            nodes would, since firmware's own code (meter, node_app, node_regs, modbus_slave) is run,
 *            fed w/ synthetic 3840 Hz samples in real time.
 *            Two stand-alone test circuits of testing plan are modelled:
 *              12 V circuit   source -> MP-01 shunt -> MP-29 shunt -> eight load control contacts,
 *                             each w/ one-eighth of test load behind it
 *              24 V circuit   source -> MP-04 shunt -> series test resistor (1 ohm; settable, 0 = bypass link)
 *                             -> MP-21 shunt -> test load
 *              MP-03          voltage input for function generator (Case 4), or, in series mode, voltage input
 *                             across 12 V source w/ its shunt in series in 12 V circuit (Case 3)
 *
 * Usage:     simnode [--seg1 LINK] [--seg2 LINK] [--nodes N] [--ideal] [--unwired] [--series24 OHMS]
 *              --seg1 LINK   symlink for node fieldbus port (default /tmp/sgtb-seg1)
 *              --seg2 LINK   symlink for load-control port  (default /tmp/sgtb-seg2)
 *              --nodes N     nodes on seg 1, 1..5 (default 2: NODE-SRC, NODE-SY1)
 *              --ideal       no converter quantization or noise
 *              --unwired     contacts are not wired to test load (as on hardware bench of testing plan Case 7)
 *              --series24 R  series test resistor of 24 V circuit (ohm; default 1; testing plan uses 5);
 *                            feeder_z_ohm of host configuration must be given same value
 *
 * Notes:     stdin commands, one per line (same list is printed by help):
 *              status                                 present settings are printed
 *              help                                   list of commands is printed
 *              load12 open|low|medium|high|<ohms>     12 V test load
 *              load24 open|low|medium|high|<ohms>     24 V test load
 *                                                     level = current level: low 96 ohm, medium 49 ohm, high 22 ohm
 *              contacts wired|unwired                 wired (default): each load control contact switches one-eighth
 *                                                     of 12 V test load; unwired: contacts change no current
 *              series24 <ohms>                        series test resistor of 24 V circuit (0 = bypass link)
 *              pf12 <0..1> [lag|lead]                 power factor of 12 V load (lag when no word is given)
 *              pf24 <0..1> [lag|lead]                 power factor of 24 V load
 *              mp03 input|series                      input (default): MP-03 is function generator input (sync);
 *                                                     series: MP-03 measures 12 V source voltage and 12 V circuit current
 *              power <addr> off|on                    5 V supply of node removed or restored; node restarts w/ energy
 *                                                     totals of its last save (one save per 60 s, as board fw)
 *              volt12 <Vrms> | volt24 <Vrms>          source voltage of that circuit
 *              freq <Hz>                              source frequency of both circuits (one mains)
 *              sync <Vrms> <Hz>                       MP-03 voltage input (0 0 = disconnected)
 *              offline <addr> | online <addr>         slave address stops or resumes answering
 *              trip <addr>                            TRIP edge @ node w/ that slave address
 *              icd4 <addr> <type> [sw trip flisr reason donor restore_ms]
 *                                                     controller frames (ICD-4) to that node @ 10 Hz;
 *                                                     type 0..4 (0 none, 1 short); "icd4 <addr> off" stops them
 *              quit
 *            Earlier forms are still accepted: load = load12, pf = pf12, volt <V12> <V24>.
 *            Test load of 12 V circuit is taken as eight equal branches in parallel (8 x set resistance each),
 *            so that w/ every contact closed its current is that of set resistance.
 */
#define _XOPEN_SOURCE 600
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "lcu_regs.h"
#include "modbus_slave.h"
#include "node_app.h"

#define FS 3840.0   /* sample rate (Hz) */
#define PI 3.14159265358979323846
#define MAX_NODES 5   /* most nodes */
#define R_TEST 1.0    /* series test resistor of 24 V circuit @ start (ohm) */
#define NV_ENERGY_PERIOD_MS 60000u   /* interval between energy saves (ms), as board fw (CAP-M4-13) */
#define R_LOW 96.0    /* test load @ LOW current level (ohm) */
#define R_MEDIUM 49.0 /* test load @ MEDIUM current level (ohm) */
#define R_HIGH 22.0   /* test load @ HIGH current level (ohm) */
#define N_CONTACTS 8   /* contacts of load control unit */

/* one virtual serial port. */
typedef struct {
    int      fd, keep;          /* file descriptors: master side, slave side */
    uint8_t  buf[MB_MAX_ADU];   /* frame being received */
    size_t   len;               /* length of that frame */
    double   last_rx;           /* time of last char received (s) */
} port_t;

/* settings of simulated bench. */
typedef struct {
    double v12, v24, freq, r12, r24, pf, sync_v, sync_f;   /* source voltages (V), frequency (Hz), load resistances (ohm), power factor of 12 V load, MP-03 voltage (V) and frequency (Hz) */
    double pf24;                                           /* power factor of 24 V load */
    int    ideal;                                          /* true = no converter model */
    int    wired;                                          /* true = contacts switch 12 V test load */
    double r_series;                                       /* series test resistor of 24 V circuit (ohm); 0 = bypass link */
    int    lead12, lead24;                                 /* true = current of that load leads its voltage */
    int    mp03_series;                                    /* true = MP-03 is in series in 12 V circuit */
} bench_t;

static node_app_t g_node[MAX_NODES];    /* node applications */
static mb_slave_t g_slave[MAX_NODES];   /* slave descriptions of nodes */
static int        g_offline[256];       /* true = slave address does not answer */
static int        g_nodes = 2;          /* number of nodes */
static lcu_regs_t g_lcu;                /* LCU register bank */
static mb_slave_t g_lcu_slave;          /* slave description of LCU */
static icd4_ctrl_t g_ctrl[MAX_NODES];   /* controller frame sent to each node */
static int        g_ctrl_on[MAX_NODES];  /* true = controller frames are sent to node */
static bench_t    g_b = {12.0, 24.0, 60.0, R_HIGH, R_MEDIUM, 1.0, 0.0, 60.0, 1.0, 0, 1, R_TEST, 0, 0, 0};   /* bench settings */
static int        g_power[MAX_NODES] = {1, 1, 1, 1, 1};             /* true = node has its 5 V supply */
static uint32_t   g_saved[MAX_NODES][REG_MAX_POINTS];               /* energy totals of last save, per node and point (mWh) */
static uint32_t   g_saved_ms[MAX_NODES];                            /* node time of last save (ms) */

/* return time (s). */
static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

/* open virtual serial port and link it @ given path. */
static int open_port(port_t *p, const char *link)
{
    struct termios tio;
    p->fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (p->fd < 0 || grantpt(p->fd) != 0 || unlockpt(p->fd) != 0) {
        perror("pty");
        return -1;
    }
    const char *name = ptsname(p->fd);
    p->keep = open(name, O_RDWR | O_NOCTTY);
    if (p->keep < 0 || tcgetattr(p->keep, &tio) != 0) {
        perror("pty slave");
        return -1;
    }
    cfmakeraw(&tio);
    tcsetattr(p->keep, TCSANOW, &tio);
    unlink(link);
    if (symlink(name, link) != 0) {
        perror(link);
        return -1;
    }
    p->len = 0;
    printf("%s -> %s\n", link, name);
    return 0;
}

/* converter model: return x w/ quantization and noise. */
static float adc(double x, double lsb)
{
    if (g_b.ideal) {
        return (float)x;
    }
    double noise = ((double)rand() / RAND_MAX * 2.0 - 1.0) * lsb;
    return (float)(floor((x + noise) / lsb + 0.5) * lsb);
}

/* converter step sizes (V or A per count) */
#define LSB_V12 0.0032
#define LSB_V24 0.0062
#define LSB_I_LOAD 0.0002      /* load feed */
#define LSB_I_SUBMAIN 0.0005   /* main substation */
#define LSB_I_SRC 0.0010       /* source */

/* return number of closed contacts. */
static int closed_contacts(void)
{
    int n = 0;
    for (int k = 0; k < N_CONTACTS; k++) {
        n += !((g_lcu.contacts >> k) & 1u);
    }
    return n;
}

/* return rms current of 12 V circuit (A): branches behind closed contacts when wired. */
static double i12_rms(void)
{
    double i = (g_b.r12 > 0.0) ? g_b.v12 / g_b.r12 : 0.0;
    return g_b.wired ? i * closed_contacts() / N_CONTACTS : i;
}

/* feed one sample of every point to every node. */
static void bench_sample(double th, double ths)
{
    const double r2 = 1.41421356237309505;
    double phi = g_b.lead12 ? -acos(g_b.pf) : acos(g_b.pf);
    double phi24 = g_b.lead24 ? -acos(g_b.pf24) : acos(g_b.pf24);
    double i12 = i12_rms();                                           /* rms */
    double i24 = (g_b.r24 > 0.0) ? g_b.v24 / (g_b.r24 + g_b.r_series) : 0.0;   /* rms */
    double v12 = r2 * g_b.v12 * sin(th);
    double v24 = r2 * g_b.v24 * sin(th);
    double c12 = r2 * i12 * sin(th - phi);
    double c24 = r2 * i24 * sin(th - phi24);
    double v21 = v24 - g_b.r_series * c24;   /* voltage after test resistor */

    /* NODE-SRC: MAINS (MP-01), PV (MP-02, DC, unused), SYNC (MP-03), SUBMAIN (MP-04) */
    if (g_power[0]) {
        node_app_sample(&g_node[0], PT_SRC_MAINS, adc(v12, LSB_V12), adc(c12, LSB_I_SRC));
        node_app_sample(&g_node[0], PT_SRC_PV, adc(0.0, LSB_V12), adc(0.0, LSB_I_SRC));
        if (g_b.mp03_series) {
            node_app_sample(&g_node[0], PT_SRC_SYNC, adc(v12, LSB_V12), adc(c12, LSB_I_SRC));
        } else {
            node_app_sample(&g_node[0], PT_SRC_SYNC, adc(r2 * g_b.sync_v * sin(ths), LSB_V12), adc(0.0, LSB_I_SRC));
        }
        node_app_sample(&g_node[0], PT_SRC_SUBMAIN, adc(v24, LSB_V24), adc(c24, LSB_I_SUBMAIN));
    }
    /* NODE-SY1: SUB (MP-21), LOAD (MP-29) */
    if (g_nodes > 1 && g_power[1]) {
        node_app_sample(&g_node[1], PT_SY1_SUB, adc(v21, LSB_V24), adc(c24, LSB_I_LOAD));
        node_app_sample(&g_node[1], PT_SY1_LOAD, adc(v12, LSB_V12), adc(c12, LSB_I_LOAD));
    }
    /* further switchyard nodes: energized, no load */
    for (int n = 2; n < g_nodes; n++) {
        if (g_power[n]) {
            node_app_sample(&g_node[n], 0, adc(v24, LSB_V24), adc(0.0, LSB_I_LOAD));
            node_app_sample(&g_node[n], 1, adc(v12, LSB_V12), adc(0.0, LSB_I_LOAD));
        }
    }
}

/* prepare node k as @ power-on; restore = energy totals of its last save are loaded, as board fw does. */
static void node_start(int k, int restore)
{
    static const meter_kind_t src_kinds[4] = {METER_AC, METER_DC, METER_AC, METER_AC};
    if (k == 0) {
        node_app_init(&g_node[0], REG_SRC_POINTS, src_kinds, NULL);
        node_regs_bind(&g_node[0].regs, &g_slave[0], REG_ADDR_SRC);
    } else {
        node_app_init(&g_node[k], 2, NULL, NULL);
        node_regs_bind(&g_node[k].regs, &g_slave[k], (uint8_t)(REG_ADDR_SY1 + (unsigned)k - 1u));
    }
    for (unsigned q = 0; restore && q < g_node[k].regs.npoints; q++) {
        meter_set_energy_mwh(&g_node[k].meter[q], g_saved[k][q]);
    }
    g_saved_ms[k] = 0;
}

/* save energy totals of node k as board fw does: once per 60 s, and @ once after energy reset. */
static void node_save_energy(int k)
{
    int reset = 0;
    for (unsigned q = 0; q < g_node[k].regs.npoints; q++) {
        reset = reset || meter_energy_mwh(&g_node[k].meter[q]) < g_saved[k][q];
    }
    if (reset || (uint32_t)(g_node[k].time_ms - g_saved_ms[k]) >= NV_ENERGY_PERIOD_MS) {
        g_saved_ms[k] = g_node[k].time_ms;
        for (unsigned q = 0; q < g_node[k].regs.npoints; q++) {
            g_saved[k][q] = meter_energy_mwh(&g_node[k].meter[q]);
        }
    }
}

/* answer frame held by port. */
static void serve(port_t *p, int segment)
{
    uint8_t rsp[MB_MAX_ADU];
    size_t n = 0;
    if (segment == 1) {
        for (int k = 0; k < g_nodes && n == 0; k++) {
            if (!g_offline[g_slave[k].address] && g_power[k]) {
                n = mb_slave_process(&g_slave[k], p->buf, p->len, rsp, sizeof rsp, NULL);
                node_app_service(&g_node[k]);
            }
        }
    } else if (!g_offline[REG_ADDR_LCU]) {
        n = mb_slave_process(&g_lcu_slave, p->buf, p->len, rsp, sizeof rsp, NULL);
        g_lcu.contacts = g_lcu.shed;   /* contacts follow command */
        if (g_lcu.shed_changed) {
            g_lcu.shed_changed = false;
            printf("Load control unit: shed command 0x%02X, %d of %d contacts closed, 12 V load current %.3f A\n",
                   (unsigned)g_lcu.shed, closed_contacts(), N_CONTACTS, i12_rms());
        }
    }
    p->len = 0;
    if (n > 0 && write(p->fd, rsp, n) < 0) {
        perror("write");
    }
}

/* read chars from port; answer frame once it has ended. */
static void pump(port_t *p, int segment, double t)
{
    uint8_t tmp[256];
    ssize_t n = read(p->fd, tmp, sizeof tmp);
    if (n > 0) {
        if (p->len + (size_t)n > sizeof p->buf) {
            p->len = 0;   /* overrun */
        } else {
            memcpy(p->buf + p->len, tmp, (size_t)n);
            p->len += (size_t)n;
        }
        p->last_rx = t;
    }
    /* frame ended by silent interval */
    if (p->len > 0 && t - p->last_rx >= 0.002) {
        serve(p, segment);
    }
}

/* print one cell of status table, padded to width. */
static void cell(int width, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void cell(int width, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vprintf(fmt, ap);
    va_end(ap);
    printf("%*s", (n >= 0 && n < width) ? width - n : 2, "");
}

/* print resistance cell, or given word when there is no resistance. */
static void cell_ohm(int width, double r, const char *none)
{
    if (r > 0.0) {
        cell(width, "%.1f ohm", r);
    } else {
        cell(width, "%s", none);
    }
}

/* return load resistance (ohm) named by word or given as number; 0 = open. */
static double load_ohm(const char *w)
{
    return !strcmp(w, "open") ? 0.0 : !strcmp(w, "low") ? R_LOW : !strcmp(w, "medium") ? R_MEDIUM :
           !strcmp(w, "high") ? R_HIGH : atof(w);
}

/* return power factor given as text; 1 when it is out of range. */
static double pf_of(const char *w)
{
    double v = atof(w);
    return (v > 0.0 && v <= 1.0) ? v : 1.0;
}

/* return name of current level of load resistance. */
static const char *level(double r)
{
    return r <= 0.0 ? "open" : r == R_LOW ? "LOW" : r == R_MEDIUM ? "MEDIUM" : r == R_HIGH ? "HIGH" : "custom";
}

/* print one circuit row of status table. */
static void print_circuit(const char *name, double v, int is24, double r_load, double pf, int lead)
{
    double r_series = is24 ? g_b.r_series : 0.0;
    cell(13, "%s", name);
    cell(16, "%.2f V", v);
    cell(12, "%.3f Hz", g_b.freq);
    cell_ohm(17, r_series, is24 ? "bypassed" : "none");
    cell(12, "%s", level(r_load));
    cell_ohm(17, r_load, "open");
    cell(14, pf < 1.0 ? "%.3f %s" : "%.3f", pf, lead ? "lead" : "lag");
    printf("%.3f A\n", is24 ? ((r_load > 0.0) ? v / (r_load + r_series) : 0.0) : i12_rms());
}

/* print state of each contact of load control unit. */
static void print_contacts(void)
{
    printf("Load control contacts (%s): %d of %d closed\n", g_b.wired ? "each switches one-eighth of 12 V test load" :
           "not wired to test load, no effect on current", closed_contacts(), N_CONTACTS);
    printf("%13s", "");
    for (int k = 0; k < N_CONTACTS; k++) {
        printf("%d %-7s", k, ((g_lcu.contacts >> k) & 1u) ? "OPEN" : "closed");
    }
    printf("\n");
}

/* print present settings: one row per circuit, every field named in heading. */
static void print_status(void)
{
    printf("%-13s%-16s%-12s%-17s%-12s%-17s%-14s%s\n", "Circuit", "Source voltage", "Frequency", "Series resistor",
           "Load level", "Load resistance", "Power factor", "Load current");
    print_circuit("12 V", g_b.v12, 0, g_b.r12, g_b.pf, g_b.lead12);
    print_circuit("24 V", g_b.v24, 1, g_b.r24, g_b.pf24, g_b.lead24);
    cell(13, g_b.mp03_series ? "MP-03 series" : "MP-03 input");
    if (g_b.mp03_series) {
        cell(16, "%.2f V", g_b.v12);
        cell(12, "%.3f Hz", g_b.freq);
        printf("in series in 12 V circuit: reads 12 V source voltage and 12 V circuit current\n");
    } else if (g_b.sync_v > 0.0) {
        cell(16, "%.2f V", g_b.sync_v);
        cell(12, "%.3f Hz", g_b.sync_f);
        printf("function generator connected (voltage input only: no load)\n");
    } else {
        printf("disconnected: no voltage, no frequency (connect w/ sync <Vrms> <Hz>)\n");
    }
    print_contacts();
    printf("Answering:   ");
    for (int k = 0; k < g_nodes; k++) {
        printf("address %u %s, ", (unsigned)g_slave[k].address, !g_power[k] ? "POWER OFF" : g_offline[g_slave[k].address] ? "OFFLINE" : "online");
    }
    printf("address %u (load control unit) %s\n", (unsigned)REG_ADDR_LCU, g_offline[REG_ADDR_LCU] ? "OFFLINE" : "online");
    printf("Controller frames (ICD-4):");
    for (int k = 0; k < g_nodes; k++) {
        printf(" address %u %s%s", (unsigned)g_slave[k].address, g_ctrl_on[k] ? "on" : "off", k + 1 < g_nodes ? "," : "\n");
    }
}

/* print list of commands. */
static void print_help(void)
{
    printf("Commands, one per line. <addr> is slave address: 1 NODE-SRC, 2 NODE-SY1, %u load control unit.\n"
           "  status                               print present settings\n"
           "  help                                 print this list\n"
           "  load12 open|low|medium|high|<ohms>   12 V test load\n"
           "  load24 open|low|medium|high|<ohms>   24 V test load\n"
           "                                       level = current level: low %.0f ohm, medium %.0f ohm, high %.0f ohm\n"
           "                                       (least current = most ohms)\n"
           "  contacts wired|unwired               wired: each load control contact switches one-eighth of 12 V test load\n"
           "                                       unwired: contacts change no current (hardware bench of testing plan Case 7)\n"
           "  series24 <ohms>                      series test resistor of 24 V circuit (0 = bypass link)\n"
           "  pf12 <0..1> [lag|lead]               power factor of 12 V load (lag when no word is given)\n"
           "  pf24 <0..1> [lag|lead]               power factor of 24 V load\n"
           "  mp03 input|series                    input: MP-03 is function generator input (see sync)\n"
           "                                       series: MP-03 measures 12 V source voltage and 12 V circuit current\n"
           "  power <addr> off|on                  remove or restore 5 V of node 1 or 2; node restarts w/ energy totals\n"
           "                                       of its last save (one save per 60 s)\n"
           "  volt12 <Vrms>                        source voltage of 12 V circuit\n"
           "  volt24 <Vrms>                        source voltage of 24 V circuit\n"
           "  freq <Hz>                            source frequency of both circuits (one mains)\n"
           "  sync <Vrms> <Hz>                     MP-03 voltage input (sync 0 0 = disconnected)\n"
           "  offline <addr>                       slave address stops answering\n"
           "  online <addr>                        slave address answers again\n"
           "  trip <addr>                          TRIP edge at that node (1 or 2)\n"
           "  icd4 <addr> <type> [sw trip flisr reason donor restore_ms]\n"
           "                                       controller frames (ICD-4) to that node at 10 Hz; type 0..4 (0 none, 1 short)\n"
           "  icd4 <addr> off                      controller frames to that node stop\n"
           "  quit                                 stop simulator\n"
           "Earlier forms are still accepted: load = load12, pf = pf12, volt <V12> <V24>.\n",
           (unsigned)REG_ADDR_LCU, R_LOW, R_MEDIUM, R_HIGH);
}

/* run one stdin command. */
static int command(char *line)
{
    char a[32] = "", b[32] = "", c[32] = "";
    int n = sscanf(line, "%31s %31s %31s", a, b, c);
    if (n < 1) {
        return 0;
    }
    if (!strcmp(a, "quit")) {
        return 1;
    } else if (!strcmp(a, "help")) {
        print_help();
        return 0;
    } else if ((!strcmp(a, "load12") || !strcmp(a, "load")) && n >= 2) {
        g_b.r12 = load_ohm(b);
    } else if (!strcmp(a, "load24") && n >= 2) {
        g_b.r24 = load_ohm(b);
    } else if (!strcmp(a, "contacts") && n >= 2 && (!strcmp(b, "wired") || !strcmp(b, "unwired"))) {
        g_b.wired = !strcmp(b, "wired");
    } else if ((!strcmp(a, "pf12") || !strcmp(a, "pf")) && n >= 2) {
        g_b.pf = pf_of(b);
        g_b.lead12 = !strcmp(c, "lead");
    } else if (!strcmp(a, "pf24") && n >= 2) {
        g_b.pf24 = pf_of(b);
        g_b.lead24 = !strcmp(c, "lead");
    } else if (!strcmp(a, "series24") && n >= 2 && atof(b) >= 0.0) {
        g_b.r_series = atof(b);
    } else if (!strcmp(a, "mp03") && n >= 2 && (!strcmp(b, "series") || !strcmp(b, "input"))) {
        g_b.mp03_series = !strcmp(b, "series");
    } else if (!strcmp(a, "power") && n >= 3 && atoi(b) >= 1 && atoi(b) <= g_nodes && (!strcmp(c, "off") || !strcmp(c, "on"))) {
        int k = atoi(b) - 1;
        if (!strcmp(c, "off") && g_power[k]) {
            g_power[k] = 0;
            printf("Node at address %d: 5 V removed (energy totals are saved once per 60 s; %.1f s since last save or start)\n", k + 1,
                   (double)(g_node[k].time_ms - g_saved_ms[k]) / 1000.0);
        } else if (!strcmp(c, "on") && !g_power[k]) {
            node_start(k, 1);
            g_power[k] = 1;
            printf("Node at address %d: 5 V restored; node restarted w/ energy totals of its last save\n", k + 1);
        }
    } else if (!strcmp(a, "volt12") && n >= 2) {
        g_b.v12 = atof(b);
    } else if (!strcmp(a, "volt24") && n >= 2) {
        g_b.v24 = atof(b);
    } else if (!strcmp(a, "freq") && n >= 2) {
        g_b.freq = atof(b);
    } else if (!strcmp(a, "volt") && n >= 3) {
        g_b.v12 = atof(b);
        g_b.v24 = atof(c);
    } else if (!strcmp(a, "sync") && n >= 3) {
        g_b.sync_v = atof(b);
        g_b.sync_f = atof(c);
    } else if ((!strcmp(a, "offline") || !strcmp(a, "online")) && n >= 2) {
        g_offline[atoi(b) & 0xFF] = !strcmp(a, "offline");
    } else if (!strcmp(a, "trip") && n >= 2 && atoi(b) >= 1 && atoi(b) <= g_nodes) {
        node_app_trip(&g_node[atoi(b) - 1]);
    } else if (!strcmp(a, "icd4") && n >= 3 && atoi(b) >= 1 && atoi(b) <= g_nodes) {
        int k = atoi(b) - 1;
        unsigned f[7] = {0, 0, 0, 0, 0, 0, 0};   /* type, sw, trip, flisr, reason, donor, restore_ms */
        g_ctrl_on[k] = strcmp(c, "off") != 0;
        if (g_ctrl_on[k]) {
            (void)sscanf(line, "%*s %*s %u %u %u %u %u %u %u", &f[0], &f[1], &f[2], &f[3], &f[4], &f[5], &f[6]);
            g_ctrl[k].fault_type = (uint8_t)f[0];
            g_ctrl[k].sw_state = (uint16_t)f[1];
            g_ctrl[k].trip_evt = (uint8_t)f[2];
            g_ctrl[k].flisr_state = (uint8_t)f[3];
            g_ctrl[k].reason_code = (uint8_t)f[4];
            g_ctrl[k].donor_id = (uint8_t)f[5];
            g_ctrl[k].restore_ms = f[6];
            g_ctrl[k].t_ms = g_node[k].time_ms;
        }
    } else if (strcmp(a, "status")) {
        printf("unknown command: %s (type help for list of commands)\n", a);
        return 0;
    }
    print_status();
    return 0;
}

/* run simulator. */
int main(int argc, char **argv)
{
    const char *l1 = "/tmp/sgtb-seg1", *l2 = "/tmp/sgtb-seg2";
    for (int k = 1; k < argc; k++) {
        if (!strcmp(argv[k], "--seg1") && k + 1 < argc) {
            l1 = argv[++k];
        } else if (!strcmp(argv[k], "--seg2") && k + 1 < argc) {
            l2 = argv[++k];
        } else if (!strcmp(argv[k], "--nodes") && k + 1 < argc) {
            g_nodes = atoi(argv[++k]);
        } else if (!strcmp(argv[k], "--ideal")) {
            g_b.ideal = 1;
        } else if (!strcmp(argv[k], "--unwired")) {
            g_b.wired = 0;
        } else if (!strcmp(argv[k], "--series24") && k + 1 < argc && atof(argv[k + 1]) >= 0.0) {
            g_b.r_series = atof(argv[++k]);
        } else {
            fprintf(stderr, "usage: simnode [--seg1 LINK] [--seg2 LINK] [--nodes N] [--ideal] [--unwired] [--series24 OHMS]\n");
            return 2;
        }
    }
    if (g_nodes < 1 || g_nodes > MAX_NODES) {
        fprintf(stderr, "--nodes must be 1 to %d\n", MAX_NODES);
        return 2;
    }

    for (int n = 0; n < g_nodes; n++) {
        node_start(n, 0);
    }
    lcu_regs_bind(&g_lcu, &g_lcu_slave);

    port_t p1, p2;
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (open_port(&p1, l1) != 0 || open_port(&p2, l2) != 0) {
        return 1;
    }
    printf("simnode: %d node(s) on segment 1, load control unit at address %u on segment 2\n", g_nodes, REG_ADDR_LCU);
    print_status();

    double t_prev = now_s(), th = 0.0, ths = 0.0, sample_debt = 0.0, ms_debt = 0.0;
    char line[128];
    size_t ll = 0;
    int quit = 0, stdin_open = 1;
    fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);

    while (!quit) {
        struct pollfd fds[3] = {{p1.fd, POLLIN, 0}, {p2.fd, POLLIN, 0}, {stdin_open ? STDIN_FILENO : -1, POLLIN, 0}};
        poll(fds, 3, 1);
        double t = now_s();
        double dt = t - t_prev;
        t_prev = t;
        if (dt > 0.5) {
            dt = 0.5;   /* replay limited after stall */
        }
        for (sample_debt += dt * FS; sample_debt >= 1.0; sample_debt -= 1.0) {
            bench_sample(th, ths);
            th = fmod(th + 2.0 * PI * g_b.freq / FS, 2.0 * PI);
            ths = fmod(ths + 2.0 * PI * g_b.sync_f / FS, 2.0 * PI);
            g_lcu.seq++;
        }
        for (ms_debt += dt * 1000.0; ms_debt >= 1.0; ms_debt -= 1.0) {
            for (int n = 0; n < g_nodes; n++) {
                if (!g_power[n]) {
                    continue;   /* node w/o 5 V does nothing */
                }
                node_save_energy(n);
                node_app_tick_1ms(&g_node[n]);
                node_app_service(&g_node[n]);   /* as main loop of board fw */
                if (g_ctrl_on[n] && g_node[n].time_ms % 100u == 0u) {   /* controller frame @ 10 Hz */
                    uint8_t frame[ICD4_CTRL_LEN];
                    g_ctrl[n].seq++;
                    (void)node_app_icd4_rx(&g_node[n], frame, icd4_encode_ctrl(&g_ctrl[n], frame));
                }
            }
        }
        pump(&p1, 1, t);
        pump(&p2, 2, t);

        char ch;
        ssize_t r = -1;
        while (stdin_open && (r = read(STDIN_FILENO, &ch, 1)) == 1) {
            if (ch == '\n' || ll + 1 >= sizeof line) {
                line[ll] = '\0';
                ll = 0;
                quit |= command(line);
            } else {
                line[ll++] = ch;
            }
        }
        if (r == 0) {
            stdin_open = 0;   /* stdin closed */
        }
    }
    unlink(l1);
    unlink(l2);
    return 0;
}
