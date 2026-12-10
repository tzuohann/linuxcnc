/********************************************************************
* ned_ac_kins.c -- ned swivel-head (A about X, C about Z) tool-tip
* kinematics with an X gantry twin, in the parameter-block form of
* PR #4374 (one kinematics type, kins_single.c supplies the entry points).
* NON-SWITCHABLE BY OPERATOR ORDER (2026-08-06: "never use switchkins.
* remove all possibility"): identity sessions use trivkins inis, tool-tip
* sessions load this module, chosen at launch by run5.sh.
*
* Math lifted from the distro 5axiskins.c (Chris Radek, GPL2) with the
* BC-head yawed to an AC-head via azimuth-offset (90 => A tilts in YZ
* at C=0; the gantry is X-twin). Structure follows maxkins.c.
*
* Pins:
*   ned_ac_kins.pivot-length    A-axis centerline -> spindle gauge line, mm
*                               (the head constant, head_pivot.inc). 250 =
*                               the unfed sentinel, deliberately implausible.
*   ned_ac_kins.tool-length     the tool, along the tool axis; motion sends
*                               the G43 offset, so this pin stays unlinked.
*   ned_ac_kins.azimuth-offset  deg added to C for the tilt azimuth.
*   ned_ac_kins.tilt-sign       +1/-1 physical A vs model.
*   ned_ac_kins.tram-x/-y       C axis out of tram, deg about machine X/Y
*                               (plan 22, USER 2026-11-02). Loaded at HAL
*                               load from head_tram.inc, never written live.
*   ned_ac_kins.tram-cmax       deg, the largest C correction allowed
*   ned_ac_kins.tram-fade       deg of A over which the orientation
*                               correction fades in above vertical;
*                               0 = NO fade (USER 2026-11-30): the exact
*                               correction at every A, cmax unused
*   ned_ac_kins.tram-da         deg, A zero residual: the physical tilt is
*                               A_joint + tram-da (USER 2026-11-30)
*                               NOT redundant with the head_zero.inc A zero:
*                               same kins math, but the A zero also anchors the
*                               A joint limit window (A HERE); tram-da moves only
*                               the physical zero (kept, USER 2026-12-01)
*   ned_ac_kins.tram-phi        deg, C azimuth: the tilt plane at C_joint
*                               0 lies at azimuth tram-phi from the
*                               definition "C=0: A+ tips the tool to +Y"
*
* TRAM (USER + grandixximo 2026-10-10): the joints A', C' are chosen so the
* tilted head T*dir(A',C') points exactly along the programmed A, C; the
* XYZ joints come from the REAL head vector, so the tip is exact everywhere.
* Near vertical the orientation correction fades to 0 (C would swing by
* ~theta/sin A); the tip stays exact there too. The constant pivot term
* P*(T*z - z) is taken out, so every MCS-taught point (G30, puck, rack)
* keeps its place at A=0. tram 0/0 = the module exactly as before.
*
* HEAD MODEL (USER 2026-11-30): the real tool direction for joints A', C' is
*   T(tx, ty) * Rz(C' + phi) * Rx(A' + dA) * (0, 0, -1)
* = T * dir(A' + dA, C' + phi) in head_dir's terms (az 90, tilt-sign 1):
* the C axis carries the A axis, the C axis itself leans by T. dA and phi
* are zero offsets: they shift the joints everywhere, with or without a
* fade, and cause no swing of their own.
*
* tram-fade 0 (USER 2026-11-30, "i don't want to fade the correction at
* all"): the inverse takes, of the two exact joint solutions (A', C') and
* (-A', C'+180), each C unwrapped next to the current C, the one with the
* shortest joint move |dA'| + |dC'| from the CURRENT joints (motion hands
* them in joints[]: control.c fills positions[] from joint->coarse_pos,
* kins_util restores them before every pass; canon's segment sampling seeds
* each sample from the one before). The joint travel plays no part (USER
* 2026-11-30, "i'll live with the limitation for now"): a pose whose
* shortest solution lies past a limit comes back as it is, never the other
* solution and never -1, so canon's travel check (motion_planning/
* segment_cap.cc, 473b7fc308) sees the joint past its limit and refuses the
* line before motion. This is tram_post's Geo.joints short of its limit
* filter. Near vertical C' still swings ~180 deg within +-|tram| of A (the
* planner sees it as an axis and slows), but the joints never step: a move
* through A 0 continues on the other branch. The forward is the closed
* form, the pose representation nearest the previous pose.
*
* coordinates=XYZXAC (module param) maps letters to joints in order;
* the duplicate X carries the gantry pair.
*
* License: GPL Version 2
********************************************************************/

#include <rtapi.h>
#include <rtapi_app.h>
#include <rtapi_math.h>
#include <rtapi_string.h>
#include <hal.h>
#include <emcmotcfg.h>
#include <kins_module.h>
#include <kins_rt.h>

#define DEFAULT_PIVOT_LENGTH 250

static char *coordinates = "XYZXAC";
RTAPI_MP_STRING(coordinates, "Axis letters mapped to joints, e.g. XYZXAC");

static const kins_param_desc ned_params[] = {
    { "pivot-length",   KINS_PARAM_REAL, KINS_IN, 0, {.r = DEFAULT_PIVOT_LENGTH} },
    { "azimuth-offset", KINS_PARAM_REAL, KINS_IN, 0, {.r = 90.0} },
    { "tilt-sign",      KINS_PARAM_REAL, KINS_IN, 0, {.r = 1.0} },
    { "tool-length",    KINS_PARAM_REAL, KINS_IN, 1, {.r = 0.0} },
    { "tram-x",         KINS_PARAM_REAL, KINS_IN, 0, {.r = 0.0} },
    { "tram-y",         KINS_PARAM_REAL, KINS_IN, 0, {.r = 0.0} },
    { "tram-cmax",      KINS_PARAM_REAL, KINS_IN, 0, {.r = 2.0} },
    { "tram-fade",      KINS_PARAM_REAL, KINS_IN, 0, {.r = 30.0} },
    { "tram-da",        KINS_PARAM_REAL, KINS_IN, 0, {.r = 0.0} },
    { "tram-phi",       KINS_PARAM_REAL, KINS_IN, 0, {.r = 0.0} },
};
enum { P_PIVOT_LENGTH, P_AZIMUTH, P_TILT_SIGN, P_TOOL_LENGTH,
       P_TRAM_X, P_TRAM_Y, P_TRAM_CMAX, P_TRAM_FADE, P_TRAM_DA, P_TRAM_PHI };

#define JX (p->joint_of_axis[0])
#define JY (p->joint_of_axis[1])
#define JZ (p->joint_of_axis[2])
#define JA (p->joint_of_axis[3])
#define JB (p->joint_of_axis[4])
#define JC (p->joint_of_axis[5])
#define JU (p->joint_of_axis[6])
#define JV (p->joint_of_axis[7])
#define JW (p->joint_of_axis[8])

#define LEN(p)  ((p)->geometry[P_PIVOT_LENGTH] + (p)->geometry[P_TOOL_LENGTH])
#define SGN(p)  ((p)->geometry[P_TILT_SIGN])
#define AZ(p)   ((p)->geometry[P_AZIMUTH])
#define DA(p)   ((p)->geometry[P_TRAM_DA])
#define PHI(p)  ((p)->geometry[P_TRAM_PHI])
#define TRAMMED(p) ((p)->geometry[P_TRAM_X] != 0.0 || \
                    (p)->geometry[P_TRAM_Y] != 0.0 || \
                    (p)->geometry[P_TRAM_DA] != 0.0 || \
                    (p)->geometry[P_TRAM_PHI] != 0.0)
#define LEANS(p) ((p)->geometry[P_TRAM_X] != 0.0 || (p)->geometry[P_TRAM_Y] != 0.0)
                    /* the C axis leans: pose A0 is not the C axis */
#define TRAM_FLOOR 10.0     /* deg of A: the fade never starts below this */
#define TRAM_FADE_MIN 25.0  /* deg of A: a narrower fade asks C for more than
                               its 16 deg/s2 at 30 deg/s of A (review 2026-11-02:
                               fade 20 -> 16.4, fade 10 -> 50-75 deg/s2) */
#define TRAM_ITERS 30
#define TRAM_TOL   1e-12    /* deg, relative to |C| above 1 deg */
#define NOFADE(p) ((p)->geometry[P_TRAM_FADE] == 0.0)  /* exact everywhere */
#define TRAM_POLE 1e-12     /* deg of tilt below which a direction is vertical
                               and its azimuth undefined (tram_post: 1e-12) */
#define TRAM_POLE_FB 1e-4    /* deg of tilt below which the forward keeps the seed's C (encoder noise) */
#define TRAM_POLE_J 1e-9    /* deg of joint A' from the C axis (A' = -dA) inside
                               which the inverse keeps the CURRENT C joint. The
                               azimuth carries ~3e-15/(A'+dA) deg of rounding
                               (72 deg at <= 1e-12, 8e-4 at 5e-12, 3e-6 at 1e-9);
                               keeping C moves the pose's C <= 6e-7 deg in a
                               round trip; a C count is 2e-4 deg (polefix-2026-12-03) */

/* LATCHED: the tram values in force are taken once, the first time they are
   seen non-zero (run5 sets them at HAL load, before power-on). A later setp
   to a different value would step the joints in one servo period and leave
   canon's planned caps behind, so every call after that returns -1. */
static int tram_latched = 0;
static double tram_l[6];

/* pivot -> tip: s2r(L, C+az, 180 - s*A) of 5axiskins, written out:
   (L sin(sA) cos(C+az), L sin(sA) sin(C+az), -L cos(sA)) */
static void tip_vec(const kins_params *p, double a, double c, PmCartesian *r)
{
    const double L = LEN(p);
    const double ph = TO_RAD * SGN(p) * a, th = TO_RAD * (c + AZ(p));
    r->x =  L * sin(ph) * cos(th);
    r->y =  L * sin(ph) * sin(th);
    r->z = -L * cos(ph);
}

/* unit head direction for (a, c), the same as tip_vec / L */
static void head_dir(const kins_params *p, double a, double c, PmCartesian *d)
{
    const double ph = TO_RAD * SGN(p) * a, th = TO_RAD * (c + AZ(p));
    d->x =  sin(ph) * cos(th);
    d->y =  sin(ph) * sin(th);
    d->z = -cos(ph);
}

/* T = Ry(ty) Rx(tx) (inv = 0) or its inverse Rx(-tx) Ry(-ty) (inv = 1) */
static void tram_turn(const kins_params *p, int inv, PmCartesian *v)
{
    const double tx = TO_RAD * p->geometry[P_TRAM_X];
    const double ty = TO_RAD * p->geometry[P_TRAM_Y];
    double x = v->x, y = v->y, z = v->z, t;
    if (!inv) {
        t = y * cos(tx) - z * sin(tx); z = y * sin(tx) + z * cos(tx); y = t;
        t = x * cos(ty) + z * sin(ty); z = -x * sin(ty) + z * cos(ty); x = t;
    } else {
        t = x * cos(ty) - z * sin(ty); z = x * sin(ty) + z * cos(ty); x = t;
        t = y * cos(tx) + z * sin(tx); z = -y * sin(tx) + z * cos(tx); y = t;
    }
    v->x = x; v->y = y; v->z = z;
}

/* weight of the orientation correction at programmed A: 0 at and near
   vertical, 1 above a0 + fade, C2 smootherstep between. a0 is where the
   exact C correction ~theta/sin A first fits inside cmax, never below
   TRAM_FLOOR, so the correction is bounded and the fade is wide. */
static double tram_w(const kins_params *p, double a)
{
    if (NOFADE(p)) { return 1.0; }   /* tram-fade 0: full correction at every A */
    const double ct = cos(TO_RAD * p->geometry[P_TRAM_X]) *
                      cos(TO_RAD * p->geometry[P_TRAM_Y]);
    const double sth = sqrt(fmax(0.0, 1.0 - ct * ct));
    /* cmax at least twice the lean: below that the exact correction never
       fits and the weight would sit at 0 up to A 90 (review 2026-11-02) */
    const double cmax = fmin(fmax(p->geometry[P_TRAM_CMAX],
                                  2.0 * asin(sth) / TO_RAD), 45.0);
    const double fade = fmax(p->geometry[P_TRAM_FADE], TRAM_FADE_MIN);
    double a0 = asin(fmin(1.0, sth / sin(TO_RAD * cmax))) / TO_RAD, u;
    if (a0 < TRAM_FLOOR) { a0 = TRAM_FLOOR; }
    u = (fabs(a) - a0) / fade;
    if (u <= 0.0) { return 0.0; }
    if (u >= 1.0) { return 1.0; }
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0);
}

/* programmed (a, c) -> joint (*aj, *cj) with a fade: the exact solution
   next to (a, c) of T*dir(aj + dA, cj + phi) = dir(a, c), scaled by the
   weight; the zero offsets dA, phi apply at every weight */
static void tram_joints(const kins_params *p, double a, double c,
                        double *aj, double *cj)
{
    PmCartesian v;
    double w = tram_w(p, a), ph, th, sg = SGN(p), ae, ce;
    *aj = a - DA(p); *cj = c - PHI(p);
    if (w <= 0.0) { return; }
    head_dir(p, a, c, &v);
    tram_turn(p, 1, &v);
    ph = acos(fmax(-1.0, fmin(1.0, -v.z)));          /* [0, pi] */
    if (sg * a < 0.0) {
        ph = -ph;
        th = atan2(-v.y, -v.x);
    } else {
        th = atan2(v.y, v.x);
    }
    ae = ph / TO_RAD / sg;
    ce = th / TO_RAD - AZ(p);
    ce += 360.0 * rint((c - ce) / 360.0);            /* next to c */
    *aj = a - DA(p) + w * (ae - a);
    *cj = c - PHI(p) + w * (ce - c);
}

/* the pivot -> tip vector on the REAL head at joints (aj, cj), less the
   constant pivot term P*(T*u0 - u0), u0 = (0,0,-1): a pure frame shift, so
   at A=0 with no tool the joints match the untrammed module exactly */
static void tram_vec(const kins_params *p, double aj, double cj, PmCartesian *r)
{
    const double L = LEN(p), P = p->geometry[P_PIVOT_LENGTH];
    PmCartesian d, u = { 0.0, 0.0, -1.0 };
    head_dir(p, aj + DA(p), cj + PHI(p), &d);
    tram_turn(p, 0, &d);
    tram_turn(p, 0, &u);
    r->x = L * d.x - P * (u.x - 0.0);
    r->y = L * d.y - P * (u.y - 0.0);
    r->z = L * d.z - P * (u.z + 1.0);
}

/* ---- tram-fade 0 ------------------------------------------------------ */

/* physical angles (*ph >= 0 deg from vertical, *th azimuth deg) of the
   direction v: inv = 1, v = T^-1 dir(a, c) for a programmed pose (the
   direction the joints must give); inv = 0, v = T dir(aj + dA, cj + phi),
   the real tool at joints (the direction the pose must name). Returns
   sin(*ph). At the pole (*ph <= TRAM_POLE) the azimuth is undefined and
   set to the input's own, as tram_post does. atan2 of the sine, not acos,
   keeps full precision near vertical. */
static double tram_angles(const kins_params *p, int inv, double a, double c,
                          double *ph, double *th)
{
    PmCartesian v;
    double sxy;
    if (inv) { head_dir(p, a, c, &v); }
    else     { head_dir(p, a + DA(p), c + PHI(p), &v); }
    tram_turn(p, inv, &v);
    sxy = sqrt(v.x * v.x + v.y * v.y);
    *ph = atan2(sxy, -v.z) / TO_RAD;
    *th = (*ph > TRAM_POLE) ? atan2(v.y, v.x) / TO_RAD
                            : c + AZ(p) + (inv ? 0.0 : PHI(p));
    return sxy;
}

/* USER 2026-11-30: of the two joint solutions of programmed (a, c),
   (ph, th) and (-ph, th+180), each C unwrapped next to the current C, the
   one with the shortest joint move |dA'| + |dC'| from the current joints
   (cur_a, cur_c); the first wins a tie, as in tram_post Geo.joints. The
   joint travel is not consulted ("i'll live with the limitation for now"):
   a solution past a limit is handed back as it is, for canon to refuse.
   At the C axis of a leaning head (tram-x/-y not both 0; ph <= TRAM_POLE_J,
   joint A' within that of -dA) every C gives the same tool: C' stays the
   current C joint (USER 2026-12-03, "the recompute is done correctly"), A'
   the side nearest the current A. Without a lean the axis is pose A0, where
   C' follows the pose's C as before. */
static void tram_pick(const kins_params *p, double a, double c,
                      double cur_a, double cur_c, double *aj, double *cj)
{
    double ph, th, sg = SGN(p), best = -1.0;
    int i;
    tram_angles(p, 1, a, c, &ph, &th);
    for (i = 0; i < 2; i++) {
        double ca = (i ? -ph : ph) / sg - DA(p);
        double cc = (i ? th + 180.0 : th) - AZ(p) - PHI(p), cost;
        cc += 360.0 * rint((cur_c - cc) / 360.0);
        if (ph <= TRAM_POLE_J && LEANS(p)) { cc = cur_c; }   /* the C axis: C stays */
        cost = fabs(ca - cur_a) + fabs(cc - cur_c);
        if (best < 0.0 || cost < best) { best = cost; *aj = ca; *cj = cc; }
    }
}

/* joints (aj, cj) -> the pose (a, c) whose direction is the real tool, in
   the representation (a, c) or (-a, c+180) nearest the seed pose (the
   previous pose motion hands in). A vertical real tool leaves c undefined:
   the seed's c when finite, else the turn count 360*k of C' + phi - Ct0. */
static void tram_pose(const kins_params *p, double aj, double cj,
                      double seed_a, double seed_c, double *a, double *c)
{
    double ph, th, sg = SGN(p), best = -1.0, sxy;
    int i;
    sxy = tram_angles(p, 0, aj, cj, &ph, &th);
    if (!isfinite(seed_c)) {
        double ph0, th0;
        tram_angles(p, 1, 0.0, 0.0, &ph0, &th0);     /* Ct0 = th0 - az */
        seed_c = 360.0 * rint((cj + PHI(p) - (th0 - AZ(p))) / 360.0);
    }
    if (!isfinite(seed_a)) { seed_a = 0.0; }
    for (i = 0; i < 2; i++) {
        double ca = (i ? -ph : ph) / sg;
        double cc = (i ? th + 180.0 : th) - AZ(p), cost;
        cc += 360.0 * rint((seed_c - cc) / 360.0);
        cost = fabs(ca - seed_a) + fabs(cc - seed_c);
        if (best < 0.0 || cost < best) { best = cost; *a = ca; *c = cc; }
    }
    /* vertical: keep the seed's C. ned 2026-12-07: "vertical" to the encoder's
       resolution, not 1e-12: at the pole the step-quantized feedback leaves a
       tilt of ~1e-7 deg whose azimuth is noise (the DRO read C -72.14 with C 0
       commanded). Below TRAM_POLE_FB the seed's C names the tool to that tilt. */
    if (fabs(ph) <= TRAM_POLE_FB) { *c = seed_c; }
}

/* 0 = the tram in the pins is the latched one (or untrammed); -1 = changed */
static int tram_check(const kins_params *p)
{
    const double *g = p->geometry;
    if (!TRAMMED(p) && !tram_latched) { return 0; }
    if (!tram_latched) {
        tram_l[0] = g[P_TRAM_X]; tram_l[1] = g[P_TRAM_Y];
        tram_l[2] = g[P_TRAM_CMAX]; tram_l[3] = g[P_TRAM_FADE];
        tram_l[4] = g[P_TRAM_DA]; tram_l[5] = g[P_TRAM_PHI];
        tram_latched = 1;
        return 0;
    }
    return (g[P_TRAM_X] == tram_l[0] && g[P_TRAM_Y] == tram_l[1] &&
            g[P_TRAM_CMAX] == tram_l[2] && g[P_TRAM_FADE] == tram_l[3] &&
            g[P_TRAM_DA] == tram_l[4] && g[P_TRAM_PHI] == tram_l[5])
           ? 0 : -1;
}

static int ned_forward(const kins_params *p, kins_scratch *s,
                       const double *joints, EmcPose *pos,
                       const KINEMATICS_FORWARD_FLAGS *fflags,
                       KINEMATICS_INVERSE_FLAGS *iflags)
{
    PmCartesian r;
    double a = joints[JA], c = joints[JC];
    (void)s; (void)fflags; (void)iflags;
    int rc = 0;
    if (tram_check(p)) { rc = -1; }
    if (!TRAMMED(p)) {
        tip_vec(p, joints[JA], joints[JC], &r);
    } else if (NOFADE(p)) {
        /* tram-fade 0: the closed form, no iteration; the pose nearest the
           one handed in (motion's previous carte_pos_fb / _cmd) */
        tram_vec(p, joints[JA], joints[JC], &r);
        tram_pose(p, joints[JA], joints[JC], pos->a, pos->c, &a, &c);
        if (!isfinite(a) || !isfinite(c) || !isfinite(r.x) ||
            !isfinite(r.y) || !isfinite(r.z)) {
            return -1;
        }
    } else {
        /* the position comes straight from the joints; only the pose
           (a, c) whose inverse lands on these joints needs solving */
        int k;
        const double tol = TRAM_TOL * fmax(1.0, fabs(joints[JC]));
        tram_vec(p, joints[JA], joints[JC], &r);
        for (k = 0; k < TRAM_ITERS; k++) {
            double aj, cj, da, dc;
            tram_joints(p, a, c, &aj, &cj);
            da = joints[JA] - aj;
            dc = joints[JC] - cj;
            a += da;
            c += dc;
            if (fabs(da) < tol && fabs(dc) < tol) { break; }
        }
        /* not converged: still hand back the best iterate (callers that
           ignore the code then hold a sane pose), and say so */
        if (k == TRAM_ITERS) { rc = -1; }
        if (!isfinite(a) || !isfinite(c) || !isfinite(r.x) ||
            !isfinite(r.y) || !isfinite(r.z)) {
            return -1;
        }
    }
    pos->tran.x = joints[JX] + r.x;
    pos->tran.y = joints[JY] + r.y;
    pos->tran.z = joints[JZ] + LEN(p) + r.z;
    pos->a = a;
    pos->c = c;
    pos->b = (JB != -1) ? joints[JB] : 0;
    pos->u = (JU != -1) ? joints[JU] : 0;
    pos->v = (JV != -1) ? joints[JV] : 0;
    pos->w = (JW != -1) ? joints[JW] : 0;
    return rc;
}

static int ned_inverse(const kins_params *p, kins_scratch *s,
                       const EmcPose *pos, double *joints,
                       const KINEMATICS_INVERSE_FLAGS *iflags,
                       KINEMATICS_FORWARD_FLAGS *fflags)
{
    PmCartesian r;
    EmcPose P;
    double aj = pos->a, cj = pos->c;
    (void)s; (void)iflags; (void)fflags;
    if (tram_check(p)) { return -1; }
    if (!TRAMMED(p)) {
        tip_vec(p, pos->a, pos->c, &r);
    } else {
        if (NOFADE(p)) {
            /* joints[] holds the CURRENT joints on entry (control.c fills
               positions[] from joint->coarse_pos; kins_util restores the
               caller's joints before every pass) */
            tram_pick(p, pos->a, pos->c, joints[JA], joints[JC], &aj, &cj);
        } else {
            tram_joints(p, pos->a, pos->c, &aj, &cj);
        }
        tram_vec(p, aj, cj, &r);
        if (!isfinite(aj) || !isfinite(cj) || !isfinite(r.x) ||
            !isfinite(r.y) || !isfinite(r.z)) {
            return -1;
        }
    }
    P.tran.x = pos->tran.x - r.x;
    P.tran.y = pos->tran.y - r.y;
    P.tran.z = pos->tran.z - LEN(p) - r.z;
    P.a = aj;
    P.c = cj;
    P.b = (JB != -1) ? pos->b : 0;
    P.u = (JU != -1) ? pos->u : 0;
    P.v = (JV != -1) ? pos->v : 0;
    P.w = (JW != -1) ? pos->w : 0;
    /* duplicate-letter support: the gantry X twin gets the same value */
    return kinsPoseToMappedJoints(p, &P, joints);
}

/* kins_ops singular: the tool's angle from the leaning C axis (deg), the
   joint tilt |A' + dA| the inverse gives, from the pose alone.  The only
   singular pose with tram-fade 0 and a lean is the C axis, where C' is
   undefined; without a lean, or with a fade (joints = pose near vertical),
   nothing is reported.  nearest: the pose of the C axis itself (joint
   A' = -dA) in the representation nearest pos. */
static double ned_singular(const kins_params *p, const EmcPose *pos,
                           EmcPose *nearest)
{
    double ph, th;
    if (!(LEANS(p) && NOFADE(p)) || tram_check(p)) { return HUGE_VAL; }
    tram_angles(p, 1, pos->a, pos->c, &ph, &th);
    if (!isfinite(ph)) { return HUGE_VAL; }
    if (nearest) {
        *nearest = *pos;
        tram_pose(p, -DA(p), 0.0, pos->a, pos->c, &nearest->a, &nearest->c);
    }
    return ph;
}

static int ned_jacobian(const kins_params *p, const double *joints,
                        const EmcPose *pos,
                        double jac[EMCMOT_MAX_JOINTS][EMCMOT_MAX_AXIS],
                        const KINEMATICS_INVERSE_FLAGS *iflags)
{
    const double L = LEN(p), sg = SGN(p);
    const double ph = TO_RAD * sg * pos->a, th = TO_RAD * (pos->c + AZ(p));
    const double sp = sin(ph), cp = cos(ph), st = sin(th), ct = cos(th);
    double dP[EMCMOT_MAX_AXIS][EMCMOT_MAX_AXIS];
    int a;
    (void)joints; (void)iflags;
    if (TRAMMED(p)) {
        /* central differences of the inverse, as kins_util does for a
           module without a Jacobian; tram 0/0 keeps the closed form.
           Near the C axis the A and C columns step a hundredth of the
           distance to it (nearvert-2026-12-03): the 1e-3 step would span
           the C' swing there and read a chord. */
        double qp[EMCMOT_MAX_JOINTS], qm[EMCMOT_MAX_JOINTS];
        const double sd = ned_singular(p, pos, NULL);
        const double hac = fmax(1e-12, fmin(KINS_JACOBIAN_STEP, 1e-2 * sd));
        int j;
        for (a = 0; a < EMCMOT_MAX_AXIS; a++) {
            const double h = (a == 3 || a == 5) ? hac : KINS_JACOBIAN_STEP;
            EmcPose q = *pos;
            double *v[EMCMOT_MAX_AXIS] = { &q.tran.x, &q.tran.y, &q.tran.z,
                                           &q.a, &q.b, &q.c, &q.u, &q.v,
                                           &q.w };
            for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
                qp[j] = qm[j] = joints ? joints[j] : 0.0;
            }
            *v[a] += h;
            if (ned_inverse(p, NULL, &q, qp, NULL, NULL)) { return -1; }
            *v[a] -= 2 * h;
            if (ned_inverse(p, NULL, &q, qm, NULL, NULL)) { return -1; }
            for (j = 0; j < EMCMOT_MAX_JOINTS; j++) {
                jac[j][a] = (qp[j] - qm[j]) / (2 * h);
            }
        }
        return 0;
    }
    memset(dP, 0, sizeof(dP));

    /* the computed position of the inverse, P = pose - tip_vec, each row
       that coordinate differentiated by the pose axes (deg for A, C) */
    dP[0][0] = 1;
    dP[0][3] = -L * sg * cp * ct * TO_RAD;
    dP[0][5] =  L * sp * st * TO_RAD;
    dP[1][1] = 1;
    dP[1][3] = -L * sg * cp * st * TO_RAD;
    dP[1][5] = -L * sp * ct * TO_RAD;
    dP[2][2] = 1;
    dP[2][3] = -L * sg * sp * TO_RAD;
    for (a = 3; a < EMCMOT_MAX_AXIS; a++) { dP[a][a] = 1; }

    return kinsJacobianFromMappedAxesP(p, (const double (*)[EMCMOT_MAX_AXIS])dP,
                                       jac);
}

/* Nothing turns the work: the work frame is the machine frame.  The tool
   frame is Rz(C+az) Ry(-sA) Rz(-az): its third column, the tool axis from
   the tip towards the holder, is -tip_vec/L, and at A=0 it is Rz(C) as on
   5axiskins at B=0. With a tram the zero offsets dA, phi are on the joints
   and every column is turned by T. */
static int ned_tool_frame(const kins_params *p, const double *joints,
                          PmRotationMatrix *rot,
                          const KINEMATICS_FORWARD_FLAGS *fflags)
{
    const double ph = TO_RAD * SGN(p) * (joints[JA] + DA(p));
    const double th = TO_RAD * (joints[JC] + PHI(p) + AZ(p)), az = TO_RAD * AZ(p);
    const double sp = sin(ph), cp = cos(ph), st = sin(th), ct = cos(th);
    const double sa = sin(-az), ca = cos(-az);
    /* M1 = Rz(th) Ry(-ph), columns m1x m1y m1z */
    const double m1x[3] = { cp * ct, cp * st, sp };
    const double m1y[3] = { -st, ct, 0 };
    const double m1z[3] = { -sp * ct, -sp * st, cp };
    int i;
    (void)fflags;
    /* M = M1 Rz(-az): x' = ca m1x + sa m1y, y' = -sa m1x + ca m1y, z' = m1z */
    double *cx[3] = { &rot->x.x, &rot->x.y, &rot->x.z };
    double *cy[3] = { &rot->y.x, &rot->y.y, &rot->y.z };
    double *cz[3] = { &rot->z.x, &rot->z.y, &rot->z.z };
    for (i = 0; i < 3; i++) {
        *cx[i] =  ca * m1x[i] + sa * m1y[i];
        *cy[i] = -sa * m1x[i] + ca * m1y[i];
        *cz[i] =  m1z[i];
    }
    if (TRAMMED(p)) {
        /* the real head: every column turned by T */
        tram_turn(p, 0, &rot->x);
        tram_turn(p, 0, &rot->y);
        tram_turn(p, 0, &rot->z);
    }
    return 0;
}

static const kins_ops ned_ops = {
    .forward  = ned_forward,
    .inverse  = ned_inverse,
    .work     = kinsIdentityFrame,
    .tool     = ned_tool_frame,
    .native   = &TOOL_FRAME_SPINDLE,
    .jacobian = ned_jacobian,
    .slides   = 1,          /* the [AXIS_L] box is checked on the carriage */
};

const kins_module_info kins_module = {
    .name                 = "ned_ac_kins",
    .halprefix            = "ned_ac_kins",
    .params               = ned_params,
    .nparams              = sizeof(ned_params)/sizeof(ned_params[0]),
    .required_coordinates = "XYZAC",
    .max_joints           = EMCMOT_MAX_JOINTS,
    .allow_duplicates     = 1,
    .ntypes               = 1,
    .ops                  = { &ned_ops },
};

MODULE_LICENSE("GPL");

static int comp_id;
int rtapi_app_main(void)
{
    comp_id = hal_init("ned_ac_kins");
    if (comp_id < 0) return comp_id;
    if (kinsSingleInit(comp_id, &kins_module, coordinates, KINEMATICS_BOTH)) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "ned_ac_kins: coordinates=%s refused (needs X Y Z A C)\n",
            coordinates);
        hal_exit(comp_id);
        return -1;
    }
    rtapi_print("ned_ac_kins: NON-SWITCHABLE parameter-block tool-tip kins, "
                "coordinates=%s (pivot-length %d until postgui feeds it)\n",
                coordinates, DEFAULT_PIVOT_LENGTH);
    hal_ready(comp_id);
    return 0;
}

void rtapi_app_exit(void) { hal_exit(comp_id); }
