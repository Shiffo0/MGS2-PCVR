/* A Scope hold begins with the tuned grip applied for one evaluated tick.
   Keep that visible pose relative to the wrist while the idle clip advances. */
#define SCOPE_JOINT_MASK (DG_HAND_POSE_MASK << 17)
static struct {
    ULONGLONG arm,objs,mc,adj;
    unsigned long stream;
    LONG tick;
    int locked;
    OpticEdit edit;
    double local[17][4];
    float saved[17][4],written[17][4];
} scope_hold;

static void scope_hold_release(void)
{
    if(scope_hold.locked && hand_slots_owned(scope_hold.arm,scope_hold.objs,
                                             scope_hold.mc,scope_hold.adj)){
        uint64_t *mask=(uint64_t *)(uintptr_t)(scope_hold.mc+0x38);
        for(int j=0;j<17;j++){
            uint64_t bit=1ull<<(38+j);
            float *slot=(float *)(uintptr_t)(scope_hold.adj+(38+j)*16);
            if((*mask&bit) && !memcmp(slot,scope_hold.written[j],16)){
                memcpy(slot,scope_hold.saved[j],16);
                *mask &= ~bit;
            }
        }
    }
    memset(&scope_hold,0,sizeof scope_hold);
}

static int scope_hold_step(ULONGLONG arm,ULONGLONG pw,const DG_BRIDGE_ARM_TARGET *t)
{
    ULONGLONG objs=*(ULONGLONG *)(uintptr_t)arm,mc=*(ULONGLONG *)(uintptr_t)(arm+8);
    if(!plausible_ptr(mc) || region_end(mc)<mc+0x50)return 0;
    ULONGLONG adj=*(ULONGLONG *)(uintptr_t)(mc+0x48);
    OpticEdit edit=optic_edit_get(14);
    if(!hand_slots_owned(arm,objs,mc,adj))return 0;
    if(scope_hold.arm && (scope_hold.arm!=arm || scope_hold.objs!=objs ||
       scope_hold.mc!=mc || scope_hold.adj!=adj || scope_hold.stream!=t->stream_id ||
       memcmp(&scope_hold.edit,&edit,sizeof edit)))return 0;
    if(!scope_hold.arm){
        if(!grip_fingers_apply(arm,pw,1,2,14,t))return 0;
        scope_hold.arm=arm;scope_hold.objs=objs;scope_hold.mc=mc;scope_hold.adj=adj;
        scope_hold.stream=t->stream_id;scope_hold.tick=g_b.c_ticks;scope_hold.edit=edit;
        return 1;
    }
    if(scope_hold.tick==g_b.c_ticks)return 1;
    int stride=g_b.skel_stride;
    ULONGLONG base=objs+DG_OBJS_ARRAY;
    if(stride<64 || g_b.skel_parents_read<55 || region_end(objs)<base+54ull*stride+64)return 0;
    DG_ADJ_FRAME frame=ADJ_FRAME_LEGACY;
    if(g_b.adjust_frame==1){
        frame.live=1;frame.valid=arm_frame_yaw(*(short *)(uintptr_t)(pw+0x82),frame.q);
        if(!frame.valid)return 0;
    }
    uint64_t *mask=(uint64_t *)(uintptr_t)(mc+0x38);
    uint64_t expected=scope_hold.locked?SCOPE_JOINT_MASK:blade_fingers.mask;
    if(!expected || (*mask&SCOPE_JOINT_MASK)!=expected)return 0;
    float (*slots)[4]=(float (*)[4])(uintptr_t)(adj+38*16);
    double observed[18][4],previous[17][4]={0},pose[17][4],next[17][4];
    float pending[17][4];
    if(!hand_pose_quat(base,10,stride,&frame,observed[0]))return 0;
    for(int j=0;j<17;j++){
        int parent=hand_pose_parents[j];
        if(g_b.skel_parents[38+j]!=(parent==6?10:parent+17) ||
           !hand_pose_quat(base,38+j,stride,&frame,observed[j+1]))return 0;
        previous[j][3]=1;
        if(expected&(1ull<<(38+j))){
            const float *owned=NULL;
            if(scope_hold.locked)owned=scope_hold.written[j];
            else for(int i=0;i<10;i++)if(blade_flex_joints[i]==21+j)owned=blade_fingers.cached[10+i];
            if(!owned || memcmp(owned,slots[j],16))return 0;
            for(int k=0;k<4;k++)previous[j][k]=owned[k];
        }
        if(!scope_hold.locked){
            double inv[4],local[4];
            hand_pose_inv(observed[parent==6?0:parent-20],inv);
            dg_ik_quat_mul(inv,observed[j+1],local);
            if(!adjust_quat_to_world(&frame,local,scope_hold.local[j]))return 0;
        }
        if(!world_quat_to_adjust(&frame,scope_hold.local[j],pose[j]))return 0;
    }
    hand_pose_solve(observed,pose,previous,observed[0],next);
    for(int j=0;j<17;j++){
        if(!dg_ik_quat_normalize(next[j]))return 0;
        for(int k=0;k<4;k++)pending[j][k]=(float)next[j][k];
    }
    if(!scope_hold.locked){
        blade_fingers_release();
        memcpy(scope_hold.saved,slots,sizeof pending);
    }
    memcpy(slots,pending,sizeof pending);memcpy(scope_hold.written,pending,sizeof pending);
    *mask|=SCOPE_JOINT_MASK;scope_hold.locked=1;scope_hold.tick=g_b.c_ticks;
    return 1;
}
