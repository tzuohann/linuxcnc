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
*
* The kins know no tram: pose A and C are the joints. The lean of the head
* and its zero offsets are applied before planning, in canon (see
* ned_tram.h, "THE TRAM LAYER").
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
#include "ned_tram.h"   /* ned_tram_tip_vec */

#define DEFAULT_PIVOT_LENGTH 250

static char *coordinates = "XYZXAC";
RTAPI_MP_STRING(coordinates, "Axis letters mapped to joints, e.g. XYZXAC");

static const kins_param_desc ned_params[] = {
    { "pivot-length",   KINS_PARAM_FLOAT, KINS_IN, 0, DEFAULT_PIVOT_LENGTH },
    { "azimuth-offset", KINS_PARAM_FLOAT, KINS_IN, 0, 90.0 },
    { "tilt-sign",      KINS_PARAM_FLOAT, KINS_IN, 0, 1.0 },
    { "tool-length",    KINS_PARAM_FLOAT, KINS_IN, 1, 0.0 },
};
enum { P_PIVOT_LENGTH, P_AZIMUTH, P_TILT_SIGN, P_TOOL_LENGTH };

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

/* pivot -> tip, the vector ned_tram.h shares with the tram layer */
static void tip_vec(const kins_params *p, double a, double c, PmCartesian *r)
{
    ned_tram t = { 0 };
    t.pivot = p->geometry[P_PIVOT_LENGTH];
    t.tool  = p->geometry[P_TOOL_LENGTH];
    t.az    = AZ(p);
    t.sgn   = SGN(p);
    ned_tram_tip_vec(&t, a, c, r);
}

static int ned_forward(const kins_params *p, kins_scratch *s,
                       const double *joints, EmcPose *pos,
                       const KINEMATICS_FORWARD_FLAGS *fflags,
                       KINEMATICS_INVERSE_FLAGS *iflags)
{
    PmCartesian r;
    (void)s; (void)fflags; (void)iflags;
    tip_vec(p, joints[JA], joints[JC], &r);
    pos->tran.x = joints[JX] + r.x;
    pos->tran.y = joints[JY] + r.y;
    pos->tran.z = joints[JZ] + LEN(p) + r.z;
    pos->a = joints[JA];
    pos->c = joints[JC];
    pos->b = (JB != -1) ? joints[JB] : 0;
    pos->u = (JU != -1) ? joints[JU] : 0;
    pos->v = (JV != -1) ? joints[JV] : 0;
    pos->w = (JW != -1) ? joints[JW] : 0;
    return 0;
}

static int ned_inverse(const kins_params *p, kins_scratch *s,
                       const EmcPose *pos, double *joints,
                       const KINEMATICS_INVERSE_FLAGS *iflags,
                       KINEMATICS_FORWARD_FLAGS *fflags)
{
    PmCartesian r;
    EmcPose P;
    (void)s; (void)iflags; (void)fflags;
    tip_vec(p, pos->a, pos->c, &r);
    P.tran.x = pos->tran.x - r.x;
    P.tran.y = pos->tran.y - r.y;
    P.tran.z = pos->tran.z - LEN(p) - r.z;
    P.a = pos->a;
    P.c = pos->c;
    P.b = (JB != -1) ? pos->b : 0;
    P.u = (JU != -1) ? pos->u : 0;
    P.v = (JV != -1) ? pos->v : 0;
    P.w = (JW != -1) ? pos->w : 0;
    /* duplicate-letter support: the gantry X twin gets the same value */
    return kinsPoseToMappedJoints(p, &P, joints);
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
   5axiskins at B=0. */
static int ned_tool_frame(const kins_params *p, const double *joints,
                          PmRotationMatrix *rot,
                          const KINEMATICS_FORWARD_FLAGS *fflags)
{
    const double ph = TO_RAD * SGN(p) * joints[JA];
    const double th = TO_RAD * (joints[JC] + AZ(p)), az = TO_RAD * AZ(p);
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
