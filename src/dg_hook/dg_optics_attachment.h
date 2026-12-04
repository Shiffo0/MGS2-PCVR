#ifndef DG_OPTICS_ATTACHMENT_H
#define DG_OPTICS_ATTACHMENT_H
#include "dg_optics_model.h"
#include "dg_position_target.h"

/* The calibrated pivot is the point on the item that meets the grip.
   model_to_grip_q rotates item-local axes into grip-local axes (xyzw).
   All XR positions here share the same LOCAL origin and predicted time. */
static int dg_optics_attachment_pose(const double grip_m[3], const double grip_q[4],
        const double pivot_units[3], const double model_to_grip_q[4],
        double metres_per_unit, DG_OPTICS_MODEL_POSE *result) {
    DG_OPTICS_MODEL_POSE pose = {0};
    if (!result || !grip_m || !pivot_units || !grip_q || !model_to_grip_q ||
        !dg_psg_unit_quat(grip_q) || !dg_psg_unit_quat(model_to_grip_q) ||
        !(metres_per_unit >= .000001 && metres_per_unit <= .1)) return 0;
    dg_ik_quat_mul(grip_q,model_to_grip_q,pose.optical_q);
    if (!dg_ik_quat_normalize(pose.optical_q)) return 0;
    for (int i=0;i<3;++i) {
        if (!isfinite(grip_m[i]) || !isfinite(pivot_units[i])) return 0;
        pose.origin[i]=grip_m[i];
    }
    for (int i=0;i<3;++i) {
        double basis_m[3]={0,0,0};
        basis_m[i]=metres_per_unit;
        dg_position_rotate(pose.optical_q,basis_m,pose.model_axes[i]);
        for (int j=0;j<3;++j) pose.origin[j]-=pivot_units[i]*pose.model_axes[i][j];
    }
    for (int i=0;i<3;++i) if (!isfinite(pose.origin[i])) return 0;
    *result=pose;
    return 1;
}

/* Keep the camera horizontal around its optical axis even with a rolled grip.
   At the vertical pole keep the tracked basis, where world up is ambiguous. */
static int dg_optics_orientation(int item,const double aim[4],double q[4])
{
    double rows[3][3],forward[3],horizontal;
    if(!dg_psg_unit_quat(aim))return 0;
    memcpy(q,aim,4*sizeof *q);
    if(!dg_ik_quat_normalize(q))return 0;
    if(item==14)return 1;
    dg_psg_forward(q,forward);
    horizontal=hypot(forward[0],forward[2]);
    if(horizontal<.05)return 1;
    rows[0][0]=-forward[2]/horizontal;
    rows[0][1]=0;
    rows[0][2]=forward[0]/horizontal;
    for(int i=0;i<3;i++)rows[2][i]=-forward[i];
    rows[1][0]=rows[2][1]*rows[0][2];
    rows[1][1]=rows[2][2]*rows[0][0]-rows[2][0]*rows[0][2];
    rows[1][2]=-rows[2][1]*rows[0][0];
    return dg_ik_basis_quat(rows,q);
}

/* Scope contacts the outside of its left tube. Camera contacts the left edge
   of its upright case (POS0 side x=7, depth 18..36). */
static int dg_optics_palm_pose(int item,const double palm[3],const double aim[4],
        double metres_per_unit,DG_OPTICS_MODEL_POSE *out)
{
    static const double scope[3]={16,-92,22},camera[3]={7,-94,27};
    static const double identity[4]={0,0,0,1};
    double q[4];
    return dg_optics_grip_item(item) && dg_optics_orientation(item,aim,q) &&
        dg_optics_attachment_pose(palm,q,item==14?scope:camera,identity,metres_per_unit,out);
}

/* The native Scope carries local +Y downward. Roll around the optical
   centre line so the two drawn oculars exchange places about their midpoint. */
static void dg_optics_draw_roll(int item,DG_OPTICS_MODEL_POSE *pose)
{
    if(item!=14)return;
    const double roll[4]={0,0,1,0};
    for(int k=0;k<3;k++){
        pose->origin[k]+=145.0*pose->model_axes[0][k]-186.0*pose->model_axes[1][k];
        pose->model_axes[0][k]*=-1;
        pose->model_axes[1][k]*=-1;
    }
    dg_ik_quat_mul(pose->optical_q,roll,pose->optical_q);
}

#ifdef DG_OPTICS_LIVE_EDITOR
static int dg_optics_draw_pose(int item,const double palm[3],const double aim[4],
        double metres_per_unit,DG_OPTICS_MODEL_POSE *out)
{
    if(!dg_optics_palm_pose(item,palm,aim,metres_per_unit,out))return 0;
    OpticEdit edit=optic_edit_get(item);
    for(int i=0;i<3;i++)for(int k=0;k<3;k++)
        out->origin[k]+=out->model_axes[i][k]*(.001/metres_per_unit)*edit.shift[i];
    dg_optics_draw_roll(item,out);
    return 1;
}
#endif

static int dg_optics_tracking_pose(int item,const double grip[3],const double aim[4],
        double metres_per_unit,DG_OPTICS_MODEL_POSE *out)
{
    static const double scope_accepted[3]={72.5,-75,12},identity[4]={0,0,0,1};
    if(item==14)
        return dg_optics_attachment_pose(grip,aim,scope_accepted,identity,metres_per_unit,out);
    return dg_optics_palm_pose(item,grip,aim,metres_per_unit,out);
}

/* Axes in model coordinates. The wrist directs the fingers up and across the
   tube on Scope, and along the side of the camera case on Camera. A positive
   knuckle flex from row 0 about row 1 closes inward opposite row 2. */
static void dg_optics_hand_axes(int item,double rows[3][3])
{
    static const double scope[3][3]={{.6,.8,0},{0,0,-1},{-.8,.6,0}};
    static const double camera[3][3]={{0,1,0},{0,0,-1},{-1,0,0}};
    memcpy(rows,item==14?scope:camera,9*sizeof(double));
#ifdef DG_OPTICS_LIVE_EDITOR
    OpticEdit edit=optic_edit_get(item);
    for(int axis=0;axis<3;axis++){
        double rad=edit.wrist[axis]*.017453292519943295;
        double c=cos(rad),s=sin(rad);
        int j=(axis+1)%3,k=(axis+2)%3;
        for(int row=0;row<3;row++){
            double u=rows[row][j],v=rows[row][k];
            rows[row][j]=u*c-v*s;
            rows[row][k]=u*s+v*c;
        }
    }
#endif
}

static int dg_optics_hand_orientation(int item,const double finger[3],const double curl[3],
        const double model_world[4],double wrist[4])
{
    double local[3][3],wanted[3][3],from[4],to[4];
    memcpy(local[0],finger,sizeof local[0]);
    memcpy(local[1],curl,sizeof local[1]);
    for(int i=0;i<3;i++){
        int j=(i+1)%3,k=(i+2)%3;
        local[2][i]=finger[j]*curl[k]-finger[k]*curl[j];
    }
    dg_optics_hand_axes(item,wanted);
    if(!dg_ik_basis_quat(local,from) || !dg_ik_basis_quat(wanted,to))return 0;
    dg_ik_quat_conj(from,from);
    dg_ik_quat_mul(to,from,to);
    dg_ik_quat_mul(model_world,to,wrist);
    return dg_ik_quat_normalize(wrist);
}

static double dg_optics_flex_angle(int item,int joint)
{
    static const double scope[10]={25,31,39,44,43,47,43,45,37,40};
    static const double camera[10]={18,22,10,20,16,29,19,32,22,35};
    return (item==14?scope:camera)[joint];
}

/* Tuck the thumb toward the underside of the Scope. The input is the thumb's
   first bone with the prior correction removed, so holds do not integrate. */
static int dg_optics_scope_thumb(const double rest[3],const double model[4],double world[4])
{
    static const double under[3]={.48,-.8,-.36};
    double target[3],cross[3],length,dot=0,half,axis_length=0;
    length=sqrt(rest[0]*rest[0]+rest[1]*rest[1]+rest[2]*rest[2]);
    if(!(length>1 && length<100))return 0;
    dg_position_rotate(model,under,target);
    for(int i=0;i<3;i++){
        int j=(i+1)%3,k=(i+2)%3;
        cross[i]=(rest[j]*target[k]-rest[k]*target[j])/length;
        axis_length+=cross[i]*cross[i];
        dot+=rest[i]*target[i]/length;
    }
    axis_length=sqrt(axis_length);
    half=.5*fmin(atan2(axis_length,dot),.8);
    if(axis_length<1e-6)return 0;
    for(int i=0;i<3;i++)world[i]=cross[i]*sin(half)/axis_length;
    world[3]=cos(half);
    return 1;
}
#endif
