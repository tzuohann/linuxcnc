/********************************************************************
* ned_tram.h -- THE TRAM LAYER -- start here.
*
* ned's head leans (C axis out of square; A and C zero offsets). Three frames:
*   dro  what a program names and the screen shows: the REAL tool direction
*        (A, C) and the real tip (X, Y, Z)
*   cmd  what canon hands motion and the planner; the kins know no tram, so
*        cmd A/C are the joint angles
*   jnt  motor positions: the kins of cmd (ned_ac_kins.c)
* Two maps, both in this header and nowhere else:
*   tram     cmd -> dro   ned_tram_fwd   what the leaning head really does
*   tram^-1  dro -> cmd   ned_tram_inv   picks the shorter joint move from the seed
* A seed is the last matching (cmd A/C, dro A/C) pair; it keeps C turns and
* makes "A/C unchanged in dro" mean "A/C unchanged in cmd".
*
* Where each map is applied:
*   tram^-1  emccanon.cc tram_line / tram_arc / tram_probe / tram_joint_end /
*            RIGID_TAP / SET_TOOL_OFFSET: every point sent to motion. Moves
*            that turn A or C are cut into pieces within TRAM_PATH_TOL.
*   tram     emccanon.cc TRAM_STATUS (called from taskintf.cc emcTrajUpdate):
*            status position/actualPosition/probedPosition become dro; motion's
*            own poses are kept in cmd_position/cmd_actual_position/
*            cmd_probed_position. GUIs read status; the linuxcnc python module
*            offers the maps (tram_dro_of_jnt, tram_jnt_of_dro, tram_tool_of_jnt)
*            for what status does not hold.
*   both     kinematics_user.c kinematicsUserSetTram: the interpreter's kins
*            context (jnt <-> dro) for G53.x, G43, workplane.
* Source of the numbers: [TRAM] in the ini, written by run5.sh from
* configs/params/head_tram.inc, read once by canon (tram_read_ini). No [TRAM]
* or identity kins: the layer is absent.
* Not covered: jogs and MPG (teleop) bypass canon; only the DRO is corrected.
*
* HEAD MODEL: the real tool direction for cmd angles A', C' is
*   T(tx, ty) * Rz(C' + phi) * Rx(A' + dA) * (0, 0, -1)
* = T * dir(A' + dA, C' + phi) in ned_tram_head_dir's terms (az 90,
* tilt-sign 1): the C axis carries the A axis, the C axis itself leans by
* T = Ry(ty) Rx(tx). dA and phi are zero offsets. The real tip is the
* pivot plus the real pivot -> tip vector, less the constant pivot term
* (ned_tram_real_vec), so machine points taught at A0 keep their place.
*
* SEEDS: a ned_tram_seed is one matching pair (cmd A/C, dro A/C), the last
* point the caller mapped. tram^-1 picks, of the two exact solutions, the
* one with the shortest joint move |dA'| + |dC'| from the seed's cmd A/C
* (each C unwrapped next to the seed's C); a call whose dro A and C equal
* the seed's dro A and C returns the seed's cmd A and C unchanged. tram
* gives the form (a, c) / (-a, c+180) nearest the seed's dro A/C; a call
* whose cmd A and C equal the seed's cmd A and C returns the seed's dro A
* and C unchanged. With no tram (tx, ty, dA, phi all 0) both maps return
* their input exactly.
*
* The math is pinned by tests/ned_tram (reference_table.h holds values of
* the kins build the head was validated on).
*
* License: GPL Version 2
********************************************************************/
#ifndef NED_TRAM_H
#define NED_TRAM_H

#include "posemath_types.h"     /* PmCartesian, PmRotationMatrix, TO_RAD */
#ifdef RTAPI
#include "rtapi_math.h"
#else
#include <math.h>
#endif

#define NED_TRAM_POLE 1e-12     /* deg of tilt below which a direction is vertical
                                   and its azimuth undefined */
#define NED_TRAM_POLE_J 1e-9    /* deg of cmd A' from the C axis (A' = -dA) inside
                                   which tram^-1 keeps the seed's C. The azimuth
                                   carries ~3e-15/(A'+dA) deg of rounding (72 deg at
                                   <= 1e-12, 8e-4 at 5e-12, 3e-6 at 1e-9); keeping C
                                   moves the dro C <= 6e-7 deg in a round trip; a
                                   C count is 2e-4 deg */

/* the head; angles in deg, lengths in mm */
typedef struct ned_tram {
    double pivot;   /* pivot-length: A-axis centerline -> gauge line */
    double tool;    /* tool-length along the tool axis */
    double az;      /* azimuth-offset */
    double sgn;     /* tilt-sign */
    double tx, ty;  /* the lean of the C axis */
    double da, phi; /* the A and C zero offsets */
} ned_tram;

/* a point in one frame: XYZ (mm) and the head angles A, C (deg) */
typedef struct ned_tram_pt {
    double x, y, z, a, c;
} ned_tram_pt;

/* one matching pair of cmd and dro head angles (see SEEDS) */
typedef struct ned_tram_seed {
    double a_cmd, c_cmd, a_dro, c_dro;
} ned_tram_seed;

/* which way a direction is turned by the lean */
typedef enum ned_tram_side {
    NED_TRAM_T = 0,         /* by T: a cmd direction becomes the real tool's */
    NED_TRAM_T_INV = 1      /* by T^-1: a dro direction becomes the one cmd must give */
} ned_tram_side;

static inline double ned_tram_len(const ned_tram *t)
{
    return t->pivot + t->tool;
}

/* any tram at all */
static inline int ned_tram_active(const ned_tram *t)
{
    return t->tx != 0.0 || t->ty != 0.0 || t->da != 0.0 || t->phi != 0.0;
}

/* the C axis leans: dro A0 is not the C axis */
static inline int ned_tram_leans(const ned_tram *t)
{
    return t->tx != 0.0 || t->ty != 0.0;
}

/* pivot -> tip of the head without tram: s2r(L, C+az, 180 - s*A) of
   5axiskins, written out: (L sin(sA) cos(C+az), L sin(sA) sin(C+az),
   -L cos(sA)). The kins' own vector. */
static inline void ned_tram_tip_vec(const ned_tram *t, double a, double c,
                                    PmCartesian *r)
{
    const double L = ned_tram_len(t);
    const double ph = TO_RAD * t->sgn * a, th = TO_RAD * (c + t->az);
    r->x =  L * sin(ph) * cos(th);
    r->y =  L * sin(ph) * sin(th);
    r->z = -L * cos(ph);
}

/* unit head direction for (a, c), the same as ned_tram_tip_vec / L */
static inline void ned_tram_head_dir(const ned_tram *t, double a, double c,
                                     PmCartesian *d)
{
    const double ph = TO_RAD * t->sgn * a, th = TO_RAD * (c + t->az);
    d->x =  sin(ph) * cos(th);
    d->y =  sin(ph) * sin(th);
    d->z = -cos(ph);
}

/* v turned by T = Ry(ty) Rx(tx), or by its inverse Rx(-tx) Ry(-ty) */
static inline void ned_tram_turn(const ned_tram *t, ned_tram_side side,
                                 PmCartesian *v)
{
    const double tx = TO_RAD * t->tx;
    const double ty = TO_RAD * t->ty;
    double x = v->x, y = v->y, z = v->z, s;
    if (side == NED_TRAM_T) {
        s = y * cos(tx) - z * sin(tx); z = y * sin(tx) + z * cos(tx); y = s;
        s = x * cos(ty) + z * sin(ty); z = -x * sin(ty) + z * cos(ty); x = s;
    } else {
        s = x * cos(ty) - z * sin(ty); z = x * sin(ty) + z * cos(ty); x = s;
        s = y * cos(tx) + z * sin(tx); z = -y * sin(tx) + z * cos(tx); y = s;
    }
    v->x = x; v->y = y; v->z = z;
}

/* a tool frame of the head without tram, taken at cmd angles shifted by
   (dA, phi), becomes the real head's: every column turned by T */
static inline void ned_tram_turn_frame(const ned_tram *t, PmRotationMatrix *rot)
{
    ned_tram_turn(t, NED_TRAM_T, &rot->x);
    ned_tram_turn(t, NED_TRAM_T, &rot->y);
    ned_tram_turn(t, NED_TRAM_T, &rot->z);
}

/* the pivot -> tip vector of the REAL head at cmd angles (a_cmd, c_cmd),
   less the constant pivot term P*(T*u0 - u0), u0 = (0,0,-1): a pure frame
   shift, so at A=0 with no tool the joints match the head without tram
   exactly */
static inline void ned_tram_real_vec(const ned_tram *t, double a_cmd,
                                     double c_cmd, PmCartesian *r)
{
    const double L = ned_tram_len(t), P = t->pivot;
    PmCartesian d, u = { 0.0, 0.0, -1.0 };
    ned_tram_head_dir(t, a_cmd + t->da, c_cmd + t->phi, &d);
    ned_tram_turn(t, NED_TRAM_T, &d);
    ned_tram_turn(t, NED_TRAM_T, &u);
    r->x = L * d.x - P * (u.x - 0.0);
    r->y = L * d.y - P * (u.y - 0.0);
    r->z = L * d.z - P * (u.z + 1.0);
}

/* the kins' own step on a point's X Y Z, in place (ned_ac_kins.c does the
   same sums): cmd -> jnt and back; A and C are the same in both */
static inline void ned_tram_jnt_of_cmd(const ned_tram *t, ned_tram_pt *p)
{
    PmCartesian u;
    ned_tram_tip_vec(t, p->a, p->c, &u);
    p->x = p->x - u.x;
    p->y = p->y - u.y;
    p->z = p->z - ned_tram_len(t) - u.z;
}

static inline void ned_tram_cmd_of_jnt(const ned_tram *t, ned_tram_pt *p)
{
    PmCartesian u;
    ned_tram_tip_vec(t, p->a, p->c, &u);
    p->x = p->x + u.x;
    p->y = p->y + u.y;
    p->z = p->z + ned_tram_len(t) + u.z;
}

/* the real tool of a cmd point: its tip, and its unit direction when dir
   is not NULL */
static inline void ned_tram_real_tool(const ned_tram *t, const ned_tram_pt *cmd,
                                      PmCartesian *dir, PmCartesian *tip)
{
    PmCartesian r;
    ned_tram_pt j = *cmd;
    ned_tram_jnt_of_cmd(t, &j);
    ned_tram_real_vec(t, cmd->a, cmd->c, &r);         /* jnt -> real tip */
    tip->x = j.x + r.x;
    tip->y = j.y + r.y;
    tip->z = j.z + ned_tram_len(t) + r.z;
    if (dir) {
        ned_tram_head_dir(t, cmd->a + t->da, cmd->c + t->phi, dir);
        ned_tram_turn(t, NED_TRAM_T, dir);
    }
}

/* the cmd point of the same joints after the tool length changes from
   t_old->tool to t_new->tool: moved along the head, A and C unchanged */
static inline void ned_tram_relength(const ned_tram *t_old, const ned_tram *t_new,
                                     ned_tram_pt *cmd)
{
    PmCartesian un, uo;
    ned_tram_tip_vec(t_new, cmd->a, cmd->c, &un);
    ned_tram_tip_vec(t_old, cmd->a, cmd->c, &uo);
    cmd->x += un.x - uo.x;
    cmd->y += un.y - uo.y;
    cmd->z += (ned_tram_len(t_new) + un.z) - (ned_tram_len(t_old) + uo.z);
}

/* physical angles (*ph >= 0 deg from vertical, *th azimuth deg) of a
   direction turned by the lean. NED_TRAM_T_INV: (a, c) is a dro pose and
   the result T^-1 dir(a, c), the direction cmd must give. NED_TRAM_T:
   (a, c) are cmd angles and the result T dir(a + dA, c + phi), the real
   tool. Returns sin(*ph). At the pole (*ph <= NED_TRAM_POLE) the azimuth
   is undefined and set to the input's own. atan2 of the sine, not acos,
   keeps full precision near vertical. */
static inline double ned_tram_angles(const ned_tram *t, ned_tram_side side,
                                     double a, double c, double *ph, double *th)
{
    PmCartesian v;
    double sxy;
    if (side == NED_TRAM_T_INV) { ned_tram_head_dir(t, a, c, &v); }
    else                        { ned_tram_head_dir(t, a + t->da, c + t->phi, &v); }
    ned_tram_turn(t, side, &v);
    sxy = sqrt(v.x * v.x + v.y * v.y);
    *ph = atan2(sxy, -v.z) / TO_RAD;
    *th = (*ph > NED_TRAM_POLE) ? atan2(v.y, v.x) / TO_RAD
                                : c + t->az + (side == NED_TRAM_T_INV ? 0.0 : t->phi);
    return sxy;
}

/* (a, c) and (-a, c + 180) name one tool direction: the form nearest
   (seed_a, seed_c), its C unwrapped next to seed_c; (a, c) wins a tie */
static inline void ned_tram_nearest_form(double a, double c,
                                         double seed_a, double seed_c,
                                         double *a_out, double *c_out)
{
    double best = -1.0;
    int i;
    for (i = 0; i < 2; i++) {
        double ca = i ? -a : a;
        double cc = i ? c + 180.0 : c, cost;
        cc += 360.0 * rint((seed_c - cc) / 360.0);
        cost = fabs(ca - seed_a) + fabs(cc - seed_c);
        if (best < 0.0 || cost < best) { best = cost; *a_out = ca; *c_out = cc; }
    }
}

/* dro (a_dro, c_dro) -> cmd (*a_cmd, *c_cmd): of the two exact solutions
   (ph, th) and (-ph, th+180), each C unwrapped next to seed_c_cmd, the one
   with the shortest joint move |dA'| + |dC'| from the seed; the first wins
   a tie. No joint travel is consulted. At the C axis of a leaning head
   (ph <= NED_TRAM_POLE_J, A' within that of -dA) every C gives the same
   tool: C' stays seed_c_cmd, A' the side nearest seed_a_cmd. Without a
   lean the axis is dro A0, where C' follows the dro C. */
static inline void ned_tram_cmd_ac(const ned_tram *t, double a_dro, double c_dro,
                                   double seed_a_cmd, double seed_c_cmd,
                                   double *a_cmd, double *c_cmd)
{
    double ph, th, sg = t->sgn, best = -1.0;
    int i;
    ned_tram_angles(t, NED_TRAM_T_INV, a_dro, c_dro, &ph, &th);
    for (i = 0; i < 2; i++) {
        double ca = (i ? -ph : ph) / sg - t->da;
        double cc = (i ? th + 180.0 : th) - t->az - t->phi, cost;
        cc += 360.0 * rint((seed_c_cmd - cc) / 360.0);
        if (ph <= NED_TRAM_POLE_J && ned_tram_leans(t)) { cc = seed_c_cmd; }
        cost = fabs(ca - seed_a_cmd) + fabs(cc - seed_c_cmd);
        if (best < 0.0 || cost < best) { best = cost; *a_cmd = ca; *c_cmd = cc; }
    }
}

/* cmd (a_cmd, c_cmd) -> the dro pose (*a_dro, *c_dro) whose direction is
   the real tool, in the form nearest the seed's dro pose. A vertical real
   tool leaves C undefined: the seed's C when finite, else the turn count
   360*k of C' + phi - Ct0, Ct0 the cmd C of dro A0 C0. */
static inline void ned_tram_dro_ac(const ned_tram *t, double a_cmd, double c_cmd,
                                   double seed_a_dro, double seed_c_dro,
                                   double *a_dro, double *c_dro)
{
    double ph, th, sxy;
    sxy = ned_tram_angles(t, NED_TRAM_T, a_cmd, c_cmd, &ph, &th);
    if (!isfinite(seed_c_dro)) {
        double ph0, th0;
        ned_tram_angles(t, NED_TRAM_T_INV, 0.0, 0.0, &ph0, &th0);   /* Ct0 = th0 - az */
        seed_c_dro = 360.0 * rint((c_cmd + t->phi - (th0 - t->az)) / 360.0);
    }
    if (!isfinite(seed_a_dro)) { seed_a_dro = 0.0; }
    ned_tram_nearest_form(ph / t->sgn, th - t->az, seed_a_dro, seed_c_dro, a_dro, c_dro);
    if (sxy <= NED_TRAM_POLE) { *c_dro = seed_c_dro; }    /* vertical: keep the seed's C */
}

static inline int ned_tram_pt_finite(const ned_tram_pt *p)
{
    return isfinite(p->x) && isfinite(p->y) && isfinite(p->z) &&
           isfinite(p->a) && isfinite(p->c);
}

/* tram: cmd -> dro. The real tool direction and tip of the leaning head
   at the joints the kins give for cmd. 0, or -1 when the result is not
   finite (dro is written either way). */
static inline int ned_tram_fwd(const ned_tram *t, const ned_tram_pt *cmd,
                               const ned_tram_seed *seed, ned_tram_pt *dro)
{
    PmCartesian tip;
    double a, c;
    if (!ned_tram_active(t)) { *dro = *cmd; return ned_tram_pt_finite(dro) ? 0 : -1; }
    ned_tram_real_tool(t, cmd, NULL, &tip);
    if (cmd->a == seed->a_cmd && cmd->c == seed->c_cmd) {
        a = seed->a_dro; c = seed->c_dro;             /* angles unchanged */
    } else {
        ned_tram_dro_ac(t, cmd->a, cmd->c, seed->a_dro, seed->c_dro, &a, &c);
    }
    dro->x = tip.x;
    dro->y = tip.y;
    dro->z = tip.z;
    dro->a = a;
    dro->c = c;
    return ned_tram_pt_finite(dro) ? 0 : -1;
}

/* tram^-1: dro -> cmd. The cmd angles whose real tool is the dro
   direction (seeded by the seed's cmd A/C), then the cmd point whose
   joints put the real tip on the dro tip. 0, or -1 when the result is not
   finite (a non-finite seed gives that). */
static inline int ned_tram_inv(const ned_tram *t, const ned_tram_pt *dro,
                               const ned_tram_seed *seed, ned_tram_pt *cmd)
{
    PmCartesian r;
    double a_cmd = seed->a_cmd, c_cmd = seed->c_cmd;
    if (!ned_tram_active(t)) { *cmd = *dro; return ned_tram_pt_finite(cmd) ? 0 : -1; }
    if (!(dro->a == seed->a_dro && dro->c == seed->c_dro)) {   /* else: angles unchanged */
        ned_tram_cmd_ac(t, dro->a, dro->c, seed->a_cmd, seed->c_cmd, &a_cmd, &c_cmd);
    }
    ned_tram_real_vec(t, a_cmd, c_cmd, &r);           /* dro -> jnt */
    cmd->x = dro->x - r.x;
    cmd->y = dro->y - r.y;
    cmd->z = dro->z - ned_tram_len(t) - r.z;
    cmd->a = a_cmd;
    cmd->c = c_cmd;
    ned_tram_cmd_of_jnt(t, cmd);
    return ned_tram_pt_finite(cmd) ? 0 : -1;
}

#endif /* NED_TRAM_H */
