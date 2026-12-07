/* test_ned_tram.c -- unit tests for include/ned_tram.h and for the kins
 * it shares its tip vector with.  No LinuxCNC run: the kins modules are
 * dlopen'ed the way kinematics_user.c does (RTLD_LAZY | RTLD_LOCAL,
 * kinsDescribe, ops[0]).
 *
 *   argv[1]  the module under test (rtlib/ned_ac_kins.so)
 *   argv[2]  optional: the baseline module, the ned_ac_kins.so of the
 *            validated build (fork commit 8da7a9ee87), run with its tram
 *            pins 0; set K compares the two bit for bit.  Without it set
 *            K is skipped, and says so.
 *   env PLANT_K=1  perturbs the pivot of the module under test by one ulp
 *            (set K must then fail)
 *
 * The header's maps are pinned to that same validated build by the frozen
 * rows of reference_table.h.  Exit 0 = every check passed. */
#define _GNU_SOURCE
#include <stdarg.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/wait.h>
#include "kins_module.h"
#include "ned_tram.h"
#include "reference_table.h"

#define TOL 1e-9

typedef int (*describe_fn)(const char *, const char *, kins_module_info *);
typedef int (*pinit_fn)(kins_params *, const kins_module_info *, const char *);

typedef struct {
    void *h;
    kins_module_info info;
    const kins_ops *ops;
    kins_params p;
    kins_scratch s;
} mod;

enum { G_PIVOT, G_AZ, G_SGN, G_TOOL };

static long n_checks, n_fail;
static const char *cur_test = "";

static void fail(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void fail(const char *fmt, ...)
{
    va_list ap;
    n_fail++;
    if (n_fail <= 12) {
        fprintf(stderr, "FAIL [%s] ", cur_test);
        va_start(ap, fmt); vfprintf(stderr, fmt, ap); va_end(ap);
        fputc('\n', stderr);
    }
}
#define CHECK(cond, ...) do { n_checks++; if (!(cond)) fail(__VA_ARGS__); } while (0)

/* a module with the head's pivot, azimuth, sign and tool (it knows no tram) */
static int mod_load(mod *m, const char *path, const ned_tram *t)
{
    describe_fn d;
    pinit_fn pi;
    memset(m, 0, sizeof(*m));
    m->h = dlopen(path, RTLD_LAZY | RTLD_LOCAL);
    if (!m->h) { fprintf(stderr, "dlopen %s: %s\n", path, dlerror()); return -1; }
    d = (describe_fn)dlsym(m->h, "kinsDescribe");
    pi = (pinit_fn)dlsym(m->h, "kinsParamsInit");
    if (!d || !pi) { fprintf(stderr, "%s: no kinsDescribe/kinsParamsInit\n", path); return -1; }
    if (d("XYZXAC", NULL, &m->info) || !m->info.ops[0]) { fprintf(stderr, "describe failed\n"); return -1; }
    m->ops = m->info.ops[0];
    if (pi(&m->p, &m->info, "XYZXAC")) { fprintf(stderr, "kinsParamsInit failed\n"); return -1; }
    m->p.geometry[G_PIVOT] = t->pivot;
    m->p.geometry[G_AZ] = t->az;
    m->p.geometry[G_SGN] = t->sgn;
    m->p.geometry[G_TOOL] = t->tool;
    m->p.tool.tran.z = t->tool;
    return 0;
}

/* joints XYZXAC: 0 X, 1 Y, 2 Z, 3 X twin, 4 A, 5 C */
static int fwd(mod *m, const double *j, EmcPose *pos)
{ return m->ops->forward(&m->p, &m->s, j, pos, NULL, NULL); }
static int inv(mod *m, const EmcPose *pos, double *j)
{ return m->ops->inverse(&m->p, &m->s, pos, j, NULL, NULL); }

static int same(double a, double b) { return memcmp(&a, &b, sizeof a) == 0; }
static int same_pose(const EmcPose *a, const EmcPose *b)
{ return memcmp(a, b, sizeof *a) == 0; }

static double urand(double lo, double hi) { return lo + (hi - lo) * drand48(); }

/* the A grid: coarse, both signs, and the C-axis neighbourhood of A' = -dA */
static int a_grid(const ned_tram *t, double *g, int dro)
{
    static const double near[] = { 0, 1e-15, -1e-15, 1e-13, -1e-13, 1e-12, -1e-12,
        5e-12, -5e-12, 1e-10, -1e-10, 9.9e-10, -9.9e-10, 1.01e-9, -1.01e-9,
        1e-8, -1e-8, 1e-6, -1e-6, 1e-4, -1e-4, 1e-2, -1e-2 };
    int n = 0, i;
    double a;
    for (a = -120.0; a <= 120.0; a += 6.7) { g[n++] = a; }
    g[n++] = 0.0; g[n++] = 90.0; g[n++] = -90.0;
    for (i = 0; i < (int)(sizeof near / sizeof near[0]); i++) {
        g[n++] = (dro ? 0.0 : -t->da) + near[i];
        if (dro) { g[n++] = near[i] + 0.0; }
    }
    return n;
}
static int c_grid(double *g)
{
    int n = 0;
    double c;
    for (c = -905.0; c <= 905.0; c += 37.3) { g[n++] = c; }
    g[n++] = 0.0; g[n++] = 180.0; g[n++] = -180.0; g[n++] = 360.0;
    g[n++] = -360.0; g[n++] = 720.0; g[n++] = -720.0; g[n++] = 359.9999999;
    return n;
}

/* real tool direction of commanded (a, c): T * dir(a + dA, c + phi) */
static void real_dir(const ned_tram *t, double a, double c, PmCartesian *d)
{ ned_tram_head_dir(t, a + t->da, c + t->phi, d); ned_tram_turn(t, NED_TRAM_T, d); }
static double vdist(const PmCartesian *a, const PmCartesian *b)
{ return sqrt((a->x-b->x)*(a->x-b->x) + (a->y-b->y)*(a->y-b->y) + (a->z-b->z)*(a->z-b->z)); }
/* direction error in deg */
static double ddeg(const PmCartesian *a, const PmCartesian *b) { return vdist(a, b) / TO_RAD; }

/* ---------------------------------------------------------------- tests */

/* K: the module is bit-identical to the baseline module run with tram 0 */
static void test_kins_bits(mod *o, mod *n, const ned_tram *t)
{
    double ag[200], cg[200];
    int na = a_grid(t, ag, 0), nc = c_grid(cg), i, k, r1, r2;
    cur_test = "K kins bit-identical";
    for (i = 0; i < na; i++) for (k = 0; k < nc; k++) {
        double j[EMCMOT_MAX_JOINTS] = { 0 }, j1[EMCMOT_MAX_JOINTS], j2[EMCMOT_MAX_JOINTS];
        EmcPose p1, p2, q;
        PmRotationMatrix m1, m2;
        double jac1[EMCMOT_MAX_JOINTS][EMCMOT_MAX_AXIS], jac2[EMCMOT_MAX_JOINTS][EMCMOT_MAX_AXIS];
        j[0] = j[3] = urand(-500, 500); j[1] = urand(-300, 300); j[2] = urand(-200, 0);
        j[4] = ag[i]; j[5] = cg[k];
        /* forward, seeded with a nearby pose, a far pose and no pose */
        for (int s = 0; s < 3; s++) {
            memset(&p1, 0, sizeof p1);
            p1.a = s == 0 ? ag[i] + urand(-1, 1) : s == 1 ? urand(-200, 200) : NAN;
            p1.c = s == 0 ? cg[k] + urand(-3, 3) : s == 1 ? urand(-900, 900) : NAN;
            p2 = p1;
            r1 = fwd(o, j, &p1); r2 = fwd(n, j, &p2);
            CHECK(r1 == r2 && same_pose(&p1, &p2), "forward A %.17g C %.17g seed %d: rc %d/%d a %.17g/%.17g c %.17g/%.17g x %.17g/%.17g",
                  j[4], j[5], s, r1, r2, p1.a, p2.a, p1.c, p2.c, p1.tran.x, p2.tran.x);
        }
        /* inverse of a pose, current joints near and far */
        q.tran.x = urand(-500, 500); q.tran.y = urand(-300, 300); q.tran.z = urand(-200, 100);
        q.a = ag[i]; q.c = cg[k]; q.b = q.u = q.v = q.w = 0;
        for (int s = 0; s < 2; s++) {
            memcpy(j1, j, sizeof j);
            j1[4] = s ? urand(-120, 120) : ag[i] + urand(-0.5, 0.5);
            j1[5] = s ? urand(-900, 900) : cg[k] + urand(-2, 2);
            memcpy(j2, j1, sizeof j1);
            r1 = inv(o, &q, j1); r2 = inv(n, &q, j2);
            CHECK(r1 == r2 && memcmp(j1, j2, sizeof j1) == 0, "inverse A %.17g C %.17g: rc %d/%d a %.17g/%.17g c %.17g/%.17g",
                  q.a, q.c, r1, r2, j1[4], j2[4], j1[5], j2[5]);
        }
        /* tool frame and Jacobian */
        r1 = o->ops->tool(&o->p, j, &m1, NULL); r2 = n->ops->tool(&n->p, j, &m2, NULL);
        CHECK(r1 == r2 && memcmp(&m1, &m2, sizeof m1) == 0, "tool frame A %.17g C %.17g", j[4], j[5]);
        memset(jac1, 0, sizeof jac1); memset(jac2, 0, sizeof jac2);
        r1 = o->ops->jacobian(&o->p, j, &q, jac1, NULL); r2 = n->ops->jacobian(&n->p, j, &q, jac2, NULL);
        CHECK(r1 == r2 && memcmp(jac1, jac2, sizeof jac1) == 0, "jacobian A %.17g C %.17g", q.a, q.c);
    }
}

/* T: the maps against the frozen rows of reference_table.h */
static void test_reference(void)
{
    const int n = (int)(sizeof ref_rows / sizeof ref_rows[0]);
    cur_test = "T reference table";
    for (int i = 0; i < n; i++) {
        const struct ref_row *r = &ref_rows[i];
        const ned_tram *t = &ref_heads[r->head];
        ned_tram_seed sd;
        if (r->kind == 0) {           /* jnt -> dro */
            ned_tram_pt cmd = { r->in[0], r->in[1], r->in[2], r->in[3], r->in[4] }, dro;
            ned_tram_cmd_of_jnt(t, &cmd);
            sd.a_cmd = sd.c_cmd = NAN;
            sd.a_dro = r->seed[0]; sd.c_dro = r->seed[1];
            CHECK(ned_tram_fwd(t, &cmd, &sd, &dro) == 0, "row %d: fwd rc", i);
            CHECK(fabs(dro.x - r->out[0]) <= TOL && fabs(dro.y - r->out[1]) <= TOL &&
                  fabs(dro.z - r->out[2]) <= TOL && fabs(dro.a - r->out[3]) <= 1e-10 &&
                  fabs(dro.c - r->out[4]) <= 1e-10,
                  "row %d jnt A %.17g C %.17g: table %.17g %.17g %.17g a %.17g c %.17g / tram %.17g %.17g %.17g a %.17g c %.17g",
                  i, r->in[3], r->in[4], r->out[0], r->out[1], r->out[2], r->out[3], r->out[4],
                  dro.x, dro.y, dro.z, dro.a, dro.c);
        } else {                      /* dro -> jnt */
            ned_tram_pt dro = { r->in[0], r->in[1], r->in[2], r->in[3], r->in[4] }, cmd;
            sd.a_cmd = r->seed[0]; sd.c_cmd = r->seed[1];
            sd.a_dro = sd.c_dro = NAN;
            CHECK(ned_tram_inv(t, &dro, &sd, &cmd) == 0, "row %d: inv rc", i);
            ned_tram_jnt_of_cmd(t, &cmd);
            CHECK(fabs(cmd.x - r->out[0]) <= TOL && fabs(cmd.y - r->out[1]) <= TOL &&
                  fabs(cmd.z - r->out[2]) <= TOL && same(cmd.a, r->out[3]) && same(cmd.c, r->out[4]),
                  "row %d dro A %.17g C %.17g: table j %.17g %.17g %.17g %.17g %.17g / tram^-1 %.17g %.17g %.17g %.17g %.17g",
                  i, r->in[3], r->in[4], r->out[0], r->out[1], r->out[2], r->out[3], r->out[4],
                  cmd.x, cmd.y, cmd.z, cmd.a, cmd.c);
        }
    }
}

/* H: the helpers around the two maps.  Real tool: the tip tram gives and
   the direction of its dro A/C.  Relength: the joints stay.  Turn frame:
   the module's tool frame at cmd angles shifted by (dA, phi), turned by T,
   has the real tool axis as its third column. */
static void test_helpers(mod *m, const ned_tram *t)
{
    cur_test = "H helpers";
    for (int k = 0; k < 2000; k++) {
        ned_tram_pt cmd, dro, moved;
        ned_tram_seed sd = { NAN, NAN, NAN, NAN };
        ned_tram t2 = *t;
        PmCartesian dir, tip, d2, u1, u2;
        PmRotationMatrix rot;
        double j[EMCMOT_MAX_JOINTS] = { 0 };
        cmd.x = urand(-500, 500); cmd.y = urand(-300, 300); cmd.z = urand(-200, 100);
        cmd.a = urand(-120, 120); cmd.c = urand(-900, 900);
        ned_tram_real_tool(t, &cmd, &dir, &tip);
        CHECK(ned_tram_fwd(t, &cmd, &sd, &dro) == 0, "fwd rc");
        CHECK(fabs(tip.x - dro.x) <= TOL && fabs(tip.y - dro.y) <= TOL && fabs(tip.z - dro.z) <= TOL,
              "real tool tip is not tram's");
        ned_tram_head_dir(t, dro.a, dro.c, &d2);
        CHECK(ddeg(&dir, &d2) <= TOL, "real tool direction %.3g deg off the dro A/C", ddeg(&dir, &d2));

        t2.tool = t->tool + urand(-50, 100);
        moved = cmd;
        ned_tram_relength(t, &t2, &moved);
        ned_tram_tip_vec(t, cmd.a, cmd.c, &u1);
        ned_tram_tip_vec(&t2, moved.a, moved.c, &u2);
        CHECK(same(moved.a, cmd.a) && same(moved.c, cmd.c), "relength moved A or C");
        CHECK(fabs((cmd.x - u1.x) - (moved.x - u2.x)) <= TOL && fabs((cmd.y - u1.y) - (moved.y - u2.y)) <= TOL &&
              fabs((cmd.z - ned_tram_len(t) - u1.z) - (moved.z - ned_tram_len(&t2) - u2.z)) <= TOL,
              "relength moved the joints at A %.17g C %.17g", cmd.a, cmd.c);

        j[4] = cmd.a + t->da; j[5] = cmd.c + t->phi;
        CHECK(m->ops->tool(&m->p, j, &rot, NULL) == 0, "tool frame rc");
        ned_tram_turn_frame(t, &rot);
        d2.x = -rot.z.x; d2.y = -rot.z.y; d2.z = -rot.z.z;
        CHECK(ddeg(&dir, &d2) <= TOL, "turned tool frame axis %.3g deg off the real tool", ddeg(&dir, &d2));
    }
}

/* R1: dro -> cmd -> dro, R2: cmd -> dro -> cmd, dense grid. Angles are
   compared as tool directions and as A to TOL, C to TOL scaled by the sine
   of the tilt (C is undefined at the pole of each side), with no lost or
   gained C turn wherever the tilt is above 1e-6 deg; tips to TOL. */
static void test_round_trips(const ned_tram *t)
{
    double ag[200], cg[200];
    int na, nc = c_grid(cg), i, k;
    double worst_dir = 0, worst_tip = 0, worst_a = 0, worst_cw = 0;
    na = a_grid(t, ag, 1);
    cur_test = "R1 dro->cmd->dro";
    for (i = 0; i < na; i++) for (k = 0; k < nc; k++) for (int s = 0; s < 3; s++) {
        ned_tram_pt dro, cmd, dro2;
        ned_tram_seed si, sf;
        PmCartesian d1, d2;
        double e;
        dro.x = urand(-500, 500); dro.y = urand(-300, 300); dro.z = urand(-200, 100);
        dro.a = ag[i]; dro.c = cg[k];
        /* the seed: the commanded angles of a nearby DRO point */
        si.a_dro = dro.a + (s == 2 ? 0.0 : urand(-2, 2));
        si.c_dro = dro.c + (s == 2 ? 0.0 : urand(-5, 5));
        if (s == 2) { si.a_dro = dro.a + 1e-3; }
        {
            ned_tram_seed z = { 0, 0, NAN, NAN };
            ned_tram_pt pn = dro;
            pn.a = si.a_dro; pn.c = si.c_dro;
            z.a_cmd = pn.a; z.c_cmd = pn.c;
            ned_tram_inv(t, &pn, &z, &cmd);           /* seed cmd for that point */
            si.a_cmd = cmd.a + (s == 1 ? urand(-1, 1) : 0.0);
            si.c_cmd = cmd.c + (s == 1 ? 720.0 : 0.0);   /* s 1: two turns away */
        }
        CHECK(ned_tram_inv(t, &dro, &si, &cmd) == 0, "inv rc");
        sf.a_cmd = cmd.a + 1.0; sf.c_cmd = cmd.c + 1.0;  /* no shortcut */
        sf.a_dro = si.a_dro; sf.c_dro = si.c_dro;
        CHECK(ned_tram_fwd(t, &cmd, &sf, &dro2) == 0, "fwd rc");
        ned_tram_head_dir(t, dro.a, dro.c, &d1);
        ned_tram_head_dir(t, dro2.a, dro2.c, &d2);
        e = ddeg(&d1, &d2); if (e > worst_dir) worst_dir = e;
        CHECK(e <= TOL, "dir %.3g deg at dro A %.17g C %.17g", e, dro.a, dro.c);
        e = fmax(fabs(dro.x - dro2.x), fmax(fabs(dro.y - dro2.y), fabs(dro.z - dro2.z)));
        if (e > worst_tip) worst_tip = e;
        CHECK(e <= TOL, "tip %.3g mm at dro A %.17g C %.17g", e, dro.a, dro.c);
        e = fabs(dro.a - dro2.a); if (e > worst_a) worst_a = e;
        CHECK(e <= TOL, "A %.17g -> %.17g (C %.17g)", dro.a, dro2.a, dro.c);
        e = fabs(dro.c - dro2.c) * fabs(sin(TO_RAD * dro.a)); if (e > worst_cw) worst_cw = e;
        CHECK(e <= TOL, "C*sinA %.3g: C %.17g -> %.17g at A %.17g", e, dro.c, dro2.c, dro.a);
        if (fabs(dro.a) > 1e-6) { CHECK(fabs(dro.c - dro2.c) < 1e-3, "C turn: %.17g -> %.17g at A %.17g", dro.c, dro2.c, dro.a); }
    }
    printf("    R1 worst: dir %.3g deg, tip %.3g mm, A %.3g deg, C*sinA %.3g deg\n", worst_dir, worst_tip, worst_a, worst_cw);

    worst_dir = worst_tip = worst_a = worst_cw = 0;
    double band_dir = 0, band_tip = 0, band_a = 0;
    na = a_grid(t, ag, 0);
    cur_test = "R2 cmd->dro->cmd";
    for (i = 0; i < na; i++) for (k = 0; k < nc; k++) for (int s = 0; s < 3; s++) {
        ned_tram_pt cmd, dro, cmd2;
        ned_tram_seed sf, si;
        PmCartesian d1, d2, u1, u2;
        double e, tilt, tol_d, tol_x;
        int band;
        cmd.x = urand(-500, 500); cmd.y = urand(-300, 300); cmd.z = urand(-200, 100);
        cmd.a = ag[i]; cmd.c = cg[k];
        sf.a_cmd = cmd.a + 1.0; sf.c_cmd = cmd.c; sf.a_dro = NAN; sf.c_dro = NAN;
        CHECK(ned_tram_fwd(t, &cmd, &sf, &dro) == 0, "fwd rc");
        /* the seed: the given commanded joints (s 0), a nearby commanded
           point (s 1), or the given ones with the DRO angles moved (s 2) */
        si.a_cmd = cmd.a + (s == 1 ? urand(-0.5, 0.5) : 0.0);
        si.c_cmd = cmd.c + (s == 1 ? urand(-2, 2) : 0.0);
        si.a_dro = dro.a + 0.5; si.c_dro = dro.c;          /* no shortcut */
        CHECK(ned_tram_inv(t, &dro, &si, &cmd2) == 0, "inv rc");
        real_dir(t, cmd.a, cmd.c, &d1);
        real_dir(t, cmd2.a, cmd2.c, &d2);
        /* inside the band where tram^-1 keeps the seed's C (tilt from the C
           axis <= NED_TRAM_POLE_J) a seed other than the given joints may take
           the mirror side with the seed's C: up to 2 POLE_J deg of direction */
        band = ned_tram_leans(t) && fabs(cmd.a + t->da) <= NED_TRAM_POLE_J && s != 0;
        tol_d = band ? 2 * NED_TRAM_POLE_J + TOL : TOL;
        tol_x = band ? ned_tram_len(t) * TO_RAD * 2 * NED_TRAM_POLE_J + TOL : TOL;
        e = ddeg(&d1, &d2);
        if (band) { if (e > band_dir) band_dir = e; } else if (e > worst_dir) worst_dir = e;
        CHECK(e <= tol_d, "dir %.3g deg at cmd A %.17g C %.17g", e, cmd.a, cmd.c);
        /* joints XYZ (what the kins drive) and the real tip */
        ned_tram_tip_vec(t, cmd.a, cmd.c, &u1); ned_tram_tip_vec(t, cmd2.a, cmd2.c, &u2);
        e = fmax(fabs((cmd.x - u1.x) - (cmd2.x - u2.x)), fmax(fabs((cmd.y - u1.y) - (cmd2.y - u2.y)),
                 fabs((cmd.z - u1.z) - (cmd2.z - u2.z))));
        if (band) { if (e > band_tip) band_tip = e; } else if (e > worst_tip) worst_tip = e;
        CHECK(e <= tol_x, "joint XYZ %.3g mm at cmd A %.17g C %.17g", e, cmd.a, cmd.c);
        e = fabs(cmd.a - cmd2.a);
        if (band) { if (e > band_a) band_a = e; } else if (e > worst_a) worst_a = e;
        CHECK(e <= tol_d, "A %.17g -> %.17g (C %.17g, seed %d)", cmd.a, cmd2.a, cmd.c, s);
        tilt = fabs(sin(TO_RAD * (cmd.a + t->da)));         /* angle from the C axis */
        e = fabs(cmd.c - cmd2.c) * tilt; if (e > worst_cw) worst_cw = e;
        CHECK(e <= TOL, "C*sin %.3g: C %.17g -> %.17g at A %.17g", e, cmd.c, cmd2.c, cmd.a);
        if (tilt > TO_RAD * 1e-6) { CHECK(fabs(cmd.c - cmd2.c) < 1e-3, "C turn: %.17g -> %.17g at A %.17g", cmd.c, cmd2.c, cmd.a); }
        /* the given commanded joints as seed: at the C axis C stays exactly */
        if (s == 0 && fabs(cmd.a + t->da) <= 0.5e-9 && ned_tram_leans(t)) {
            CHECK(same(cmd2.c, cmd.c), "pole: C %.17g -> %.17g at A %.17g", cmd.c, cmd2.c, cmd.a);
        }
    }
    printf("    R2 worst: dir %.3g deg, joint XYZ %.3g mm, A %.3g deg, C*sin %.3g deg\n", worst_dir, worst_tip, worst_a, worst_cw);
    printf("    R2 keep-C band, other seed: dir %.3g deg, joint XYZ %.3g mm, A %.3g deg\n", band_dir, band_tip, band_a);
}

/* the C-axis pose itself (DRO = tool along the leaning C axis) */
static void test_pole(const ned_tram *t)
{
    cur_test = "P at the C axis";
    if (!ned_tram_leans(t)) { return; }
    for (int k = 0; k < 400; k++) {
        ned_tram_pt dro, cmd, dro2;
        ned_tram_seed s = { NAN, NAN, NAN, NAN };
        PmCartesian d1, d2;
        double ph, th;
        /* the dro pose of the C axis: tram of cmd A' = -dA at any C' */
        cmd.x = urand(-500, 500); cmd.y = urand(-300, 300); cmd.z = urand(-200, 100);
        cmd.a = -t->da; cmd.c = urand(-900, 900);
        s.a_dro = urand(-5, 5); s.c_dro = urand(-900, 900);
        CHECK(ned_tram_fwd(t, &cmd, &s, &dro) == 0, "fwd rc");
        ned_tram_angles(t, NED_TRAM_T_INV, dro.a, dro.c, &ph, &th);
        CHECK(ph <= 1e-9, "C-axis pose is %.3g deg off the axis", ph);
        s.a_cmd = urand(-1, 1) - t->da; s.c_cmd = urand(-900, 900);
        s.a_dro = dro.a + 1.0; s.c_dro = dro.c;
        CHECK(ned_tram_inv(t, &dro, &s, &cmd) == 0, "inv rc");
        CHECK(fabs(cmd.a + t->da) <= 1e-9, "A' %.17g, want -dA %.17g", cmd.a, -t->da);
        CHECK(same(cmd.c, s.c_cmd), "C' %.17g, want the seed's %.17g", cmd.c, s.c_cmd);
        s.a_cmd = cmd.a + 1; s.c_cmd = cmd.c + 1; s.a_dro = dro.a; s.c_dro = dro.c + 3;
        CHECK(ned_tram_fwd(t, &cmd, &s, &dro2) == 0, "fwd rc");
        ned_tram_head_dir(t, dro.a, dro.c, &d1); ned_tram_head_dir(t, dro2.a, dro2.c, &d2);
        CHECK(ddeg(&d1, &d2) <= TOL, "dir %.3g", ddeg(&d1, &d2));
        CHECK(fabs(dro.x - dro2.x) <= TOL && fabs(dro.y - dro2.y) <= TOL && fabs(dro.z - dro2.z) <= TOL,
              "tip %.3g %.3g %.3g", dro.x - dro2.x, dro.y - dro2.y, dro.z - dro2.z);
    }
}

/* the two DRO forms (a, c) and (-a, c+180) name one tool: same command */
static void test_forms(const ned_tram *t)
{
    cur_test = "F +-A forms";
    for (int k = 0; k < 4000; k++) {
        ned_tram_pt d1, d2, c1, c2;
        ned_tram_seed s;
        d1.x = urand(-500, 500); d1.y = urand(-300, 300); d1.z = urand(-200, 100);
        d1.a = urand(-120, 120); d1.c = urand(-900, 900);
        d2 = d1; d2.a = -d1.a; d2.c = d1.c + 180.0 + 360.0 * (double)((int)urand(-2, 3));
        s.a_cmd = urand(-120, 120); s.c_cmd = urand(-900, 900); s.a_dro = NAN; s.c_dro = NAN;
        CHECK(ned_tram_inv(t, &d1, &s, &c1) == 0 && ned_tram_inv(t, &d2, &s, &c2) == 0, "rc");
        CHECK(fabs(c1.a - c2.a) <= TOL && fabs(c1.c - c2.c) <= TOL && fabs(c1.x - c2.x) <= TOL &&
              fabs(c1.y - c2.y) <= TOL && fabs(c1.z - c2.z) <= TOL,
              "A %.17g C %.17g: cmd A %.17g/%.17g C %.17g/%.17g", d1.a, d1.c, c1.a, c2.a, c1.c, c2.c);
    }
}

/* seed rules */
static void test_seeds(const ned_tram *t)
{
    for (int k = 0; k < 20000; k++) {
        ned_tram_pt dro, cmd, dro2;
        ned_tram_seed s;
        PmCartesian d1, d2;
        double ph, th, aa, ac, cost, cost_alt;
        dro.x = urand(-500, 500); dro.y = urand(-300, 300); dro.z = urand(-200, 100);
        dro.a = urand(-120, 120); dro.c = urand(-900, 900);
        if (k % 7 == 0) { dro.a = 0.0; }
        /* C1: DRO A and C unchanged -> the seed's cmd A and C, bit for bit,
           and the XYZ still the lean-corrected point of those angles */
        cur_test = "C1 DRO A/C unchanged -> cmd A/C unchanged";
        s.a_dro = dro.a; s.c_dro = dro.c;
        s.a_cmd = urand(-120, 120); s.c_cmd = urand(-900, 900);
        if (k % 2) {   /* a consistent pair */
            ned_tram_seed z = { urand(-120, 120), urand(-900, 900), NAN, NAN };
            ned_tram_inv(t, &dro, &z, &cmd);
            s.a_cmd = cmd.a; s.c_cmd = cmd.c;
        }
        CHECK(ned_tram_inv(t, &dro, &s, &cmd) == 0, "rc");
        CHECK(same(cmd.a, s.a_cmd) && same(cmd.c, s.c_cmd), "cmd A %.17g C %.17g, seed %.17g %.17g", cmd.a, cmd.c, s.a_cmd, s.c_cmd);
        CHECK(ned_tram_fwd(t, &cmd, &s, &dro2) == 0, "rc");
        CHECK(same(dro2.a, dro.a) && same(dro2.c, dro.c) && fabs(dro2.x - dro.x) <= TOL &&
              fabs(dro2.y - dro.y) <= TOL && fabs(dro2.z - dro.z) <= TOL, "XYZ back %.3g %.3g %.3g",
              dro2.x - dro.x, dro2.y - dro.y, dro2.z - dro.z);
        /* C2: cmd A and C unchanged -> the seed's DRO A and C, bit for bit */
        cur_test = "C2 cmd A/C unchanged -> DRO A/C unchanged";
        s.a_cmd = cmd.a; s.c_cmd = cmd.c; s.a_dro = urand(-120, 120); s.c_dro = urand(-900, 900);
        CHECK(ned_tram_fwd(t, &cmd, &s, &dro2) == 0 && same(dro2.a, s.a_dro) && same(dro2.c, s.c_dro), "dro A %.17g C %.17g", dro2.a, dro2.c);
        /* C3: shorter turn -- C' within half a turn of the seed's C, and the
           other exact solution (-A' - 2dA, C' + 180 unwrapped next to the
           seed) costs no less; both give the DRO tool direction */
        cur_test = "C3 shortest joint move from the seed";
        s.a_cmd = urand(-120, 120); s.c_cmd = urand(-1800, 1800); s.a_dro = NAN; s.c_dro = NAN;
        CHECK(ned_tram_inv(t, &dro, &s, &cmd) == 0, "rc");
        ned_tram_angles(t, NED_TRAM_T_INV, dro.a, dro.c, &ph, &th);
        if (ph > 1e-6) {
            CHECK(fabs(cmd.c - s.c_cmd) <= 180.0 + 1e-9, "C' %.17g is %.17g from the seed", cmd.c, cmd.c - s.c_cmd);
            aa = (-(cmd.a + t->da)) - t->da;
            ac = cmd.c + 180.0; ac += 360.0 * rint((s.c_cmd - ac) / 360.0);
            cost = fabs(cmd.a - s.a_cmd) + fabs(cmd.c - s.c_cmd);
            cost_alt = fabs(aa - s.a_cmd) + fabs(ac - s.c_cmd);
            CHECK(cost <= cost_alt + 1e-9, "cost %.17g > other %.17g", cost, cost_alt);
            ned_tram_head_dir(t, dro.a, dro.c, &d1);
            real_dir(t, cmd.a, cmd.c, &d2);
            CHECK(ddeg(&d1, &d2) <= TOL, "picked dir %.3g", ddeg(&d1, &d2));
            real_dir(t, aa, ac, &d2);
            CHECK(ddeg(&d1, &d2) <= TOL, "other dir %.3g", ddeg(&d1, &d2));
        }
    }
}

/* tram 0: both maps are the identity, bit for bit */
static void test_identity(void)
{
    ned_tram t0 = { 200, 80, 90, 1, 0, 0, 0, 0 };
    cur_test = "I tram 0 identity";
    for (int k = 0; k < 20000; k++) {
        ned_tram_pt p, q, r;
        ned_tram_seed s = { urand(-9, 9), urand(-9, 9), urand(-9, 9), urand(-9, 9) };
        p.x = urand(-500, 500); p.y = urand(-300, 300); p.z = urand(-200, 100);
        p.a = urand(-120, 120); p.c = urand(-900, 900);
        if (k % 5 == 0) { p.a = 0.0; }
        t0.sgn = (k & 1) ? 1.0 : -1.0; t0.tool = urand(0, 150);
        CHECK(ned_tram_fwd(&t0, &p, &s, &q) == 0 && memcmp(&p, &q, sizeof p) == 0, "fwd not identity");
        CHECK(ned_tram_inv(&t0, &p, &s, &r) == 0 && memcmp(&p, &r, sizeof p) == 0, "inv not identity");
    }
}

/* set K, in its own process */
static int run_kins(const char *new_so, const char *base_so)
{
    static const ned_tram heads[] = {
        /* pivot tool az sgn */
        { 200, 80, 90, 1, 0, 0, 0, 0 },
        { 180, 120, 90, -1, 0, 0, 0, 0 },
        { 220, 0, 0, 1, 0, 0, 0, 0 },
    };
    srand48(12345);
    for (int i = 0; i < (int)(sizeof heads / sizeof heads[0]); i++) {
        mod o, n;
        ned_tram tn = heads[i];
        if (getenv("PLANT_K")) { tn.pivot = nextafter(tn.pivot, 1e9); }
        if (mod_load(&o, base_so, &heads[i]) || mod_load(&n, new_so, &tn)) { return 2; }
        test_kins_bits(&o, &n, &heads[i]);
    }
    printf("set K kins == baseline with tram 0\n    checks %ld, failed %ld\n", n_checks, n_fail);
    fflush(stdout);
    return n_fail ? 1 : 0;
}

static int run_set(const char *name, const ned_tram *t, const char *new_so)
{
    mod n;
    if (mod_load(&n, new_so, t)) { return 2; }
    srand48(12345);
    printf("set %s\n", name);
    test_round_trips(t);
    test_helpers(&n, t);
    if (ned_tram_active(t)) {   /* tram 0 is the identity: no forms, no seeds */
        test_pole(t);
        test_forms(t);
        test_seeds(t);
    }
    printf("    checks %ld, failed %ld\n", n_checks, n_fail);
    fflush(stdout);
    return n_fail ? 1 : 0;
}

/* run fn in a child; its check count comes back through a pipe */
static int in_child(int (*fn)(void *), void *arg, long *total)
{
    int pfd[2], st;
    long c = 0;
    pid_t pid;
    if (pipe(pfd)) { return 2; }
    pid = fork();
    if (pid == 0) {
        int rc;
        close(pfd[0]);
        rc = fn(arg);
        if (write(pfd[1], &n_checks, sizeof n_checks) != sizeof n_checks) { rc = 2; }
        _exit(rc);
    }
    close(pfd[1]);
    if (read(pfd[0], &c, sizeof c) == sizeof c) { *total += c; }
    close(pfd[0]);
    waitpid(pid, &st, 0);
    return WIFEXITED(st) ? WEXITSTATUS(st) : 2;
}

struct set_arg { const char *name; const ned_tram *t; const char *so, *base; };
static int set_child(void *v) { struct set_arg *a = v; return run_set(a->name, a->t, a->so); }
static int kins_child(void *v) { struct set_arg *a = v; return run_kins(a->so, a->base); }

int main(int argc, char **argv)
{
    static const struct { const char *name; ned_tram t; } sets[] = {
        /*            pivot  tool  az   sgn  tx     ty     da     phi */
        { "lean+dA+phi",   { 200, 80, 90, 1, 0.05, -0.03, 0.02, 1.5 } },
        { "big lean, sgn-", { 180, 120, 90, -1, -0.4, 0.25, -0.1, -7 } },
        { "dA/phi only",   { 200, 60, 90, 1, 0, 0, 0.3, 2 } },
        { "lean only",     { 200, 0, 90, 1, 0.1, 0, 0, 0 } },
        { "az 0",          { 220, 40, 0, 1, 0.02, 0.07, -0.05, 30 } },
        { "tram 0",        { 200, 80, 90, 1, 0, 0, 0, 0 } },
    };
    int i, bad = 0;
    long total = 0;
    struct set_arg a;
    if (argc != 2 && argc != 3) { fprintf(stderr, "usage: %s ned_ac_kins.so [baseline.so]\n", argv[0]); return 2; }
    a.so = argv[1];
    a.base = argc == 3 ? argv[2] : NULL;
    if (a.base) {
        if (in_child(kins_child, &a, &total) != 0) { bad++; }
    } else {
        printf("set K kins == baseline with tram 0: SKIPPED, no baseline module given (BASELINE_SO)\n");
    }
    for (i = 0; i < (int)(sizeof sets / sizeof sets[0]); i++) {
        a.name = sets[i].name;
        a.t = &sets[i].t;
        if (in_child(set_child, &a, &total) != 0) { bad++; }
    }
    n_checks = n_fail = 0;
    printf("set reference table\n");
    test_reference();
    printf("    checks %ld, failed %ld\n", n_checks, n_fail);
    total += n_checks;
    if (n_fail) { bad++; }
    srand48(777);
    n_checks = n_fail = 0;
    printf("set tram 0 identity (header only)\n");
    test_identity();
    printf("    checks %ld, failed %ld\n", n_checks, n_fail);
    total += n_checks;
    if (n_fail) { bad++; }
    printf("TOTAL checks %ld, sets failed %d -> %s\n", total, bad, bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}
