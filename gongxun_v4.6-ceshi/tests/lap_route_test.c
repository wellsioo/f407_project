/* Actual A* + follower, mocked chassis only. Never sends physical motor commands. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "path_follower.h"
#include "chassis_runtime.h"

ChassisRuntime_State_t g_chassis_runtime;
static uint32_t next_sequence;
static float pending_x, pending_y, pending_yaw;
static unsigned stops, storage_departures;
static unsigned pass_zone1_visits;

static bool Issue(float x,float y,float yaw,uint32_t *sequence)
{
    assert(sequence);
    /* 只有在安全点转向完成后，才允许发出到停车中心的命令。 */
    if (x == 150.0f && (y == 150.0f || y == 2250.0f))
        assert(g_path_follower.status == PATH_FOLLOWER_PARKING_TURN);
    if (g_path_follower.stage_index > 0U && g_path_follower.stage_index < 7U &&
        x == (float)PP_START_EXIT_X_MM && y == (float)PP_START_EXIT_Y_MM)
        pass_zone1_visits++;
    pending_x=x;pending_y=y;pending_yaw=yaw;
    *sequence=++next_sequence;
    g_chassis_runtime.active_sequence=*sequence;
    g_chassis_runtime.status=CHASSIS_RUNTIME_RUNNING;
    return true;
}
bool ChassisRuntime_GotoXY(float x,float y,float yaw,uint32_t *sequence)
{return Issue(x,y,yaw,sequence);}
bool ChassisRuntime_GotoXYTransit(float x,float y,float yaw,uint32_t *sequence)
{return Issue(x,y,yaw,sequence);}
bool ChassisRuntime_GotoXYLimited(float x,float y,float yaw,float limit,uint32_t *sequence)
{
    if(g_path_follower.status==PATH_FOLLOWER_EXIT_WAIT_FEEDBACK &&
       g_path_follower.completed_stage==3U) {
        assert(x==2000.0f && y==1200.0f && yaw==0.0f && limit==60.0f);
        storage_departures++;
    }
    if (g_path_follower.status == PATH_FOLLOWER_PARKING_TURN) {
        const PathPlan_StartProfile_t *profile = path_plan_get_start_profile();
        assert(x == profile->park_x_mm && y == profile->park_y_mm);
        assert(yaw == profile->initial_yaw_deg && limit == 60.0f);
        assert(g_chassis_runtime.nav.pose.yaw_deg == yaw);
    }
    return Issue(x,y,yaw,sequence);
}
bool ChassisRuntime_GotoXYLimitedTransit(float x,float y,float yaw,float limit,uint32_t *sequence)
{(void)limit;return Issue(x,y,yaw,sequence);}
bool ChassisRuntime_TurnTo(float yaw,uint32_t *sequence)
{
    float radius = hypotf(PP_ROBOT_SIZE_X_MM, PP_ROBOT_SIZE_Y_MM) * .5f;
    float x = g_chassis_runtime.nav.pose.x_mm, y = g_chassis_runtime.nav.pose.y_mm;
    assert(x > radius && y > radius);
    assert(x + radius < PP_FIELD_SIZE_MM && y + radius < PP_FIELD_SIZE_MM);
    if (g_path_follower.completed_stage == 7U) {
        const PathPlan_StartProfile_t *profile = path_plan_get_start_profile();
        assert(x == profile->exit_x_mm && y == profile->exit_y_mm);
        assert(yaw == profile->initial_yaw_deg);
    }
    return Issue(x,y,yaw,sequence);
}
bool ChassisRuntime_TurnToTransit(float yaw,uint32_t *sequence)
{return ChassisRuntime_TurnTo(yaw,sequence);}
void ChassisRuntime_GetState(ChassisRuntime_State_t *state){*state=g_chassis_runtime;}
void ChassisRuntime_SetEncoderQueryEnabled(bool enabled)
{g_chassis_runtime.encoder_query_enabled=enabled?1U:0U;}
bool ChassisRuntime_Stop(void){stops++;return true;}

static void RunRoute(uint8_t zone,const int *grids,int grid_count)
{
    path_plan_result_t plan;
    const PathPlan_StartProfile_t *profile;
    unsigned i,iterations,actions=0,total=0;
#if PP_TASK_LAPS == 1
    static const unsigned expected[]={0,1,2,3,7};
#else
    static const unsigned expected[]={0,1,2,3,4,5,6,7};
#endif
    assert(path_plan_select_start_zone(zone));
    profile=path_plan_get_start_profile();
    assert(profile->initial_x_mm==150.0f);
    assert(profile->initial_y_mm==(zone==1U ? 135.0f : 2265.0f));
    assert(profile->initial_yaw_deg==(zone==1U ? 90.0f : -90.0f));
    assert(profile->exit_yaw_deg==profile->initial_yaw_deg);
    assert(PP_ROBOT_SIZE_X_MM==270 && PP_ROBOT_SIZE_Y_MM==300);
    path_plan_run(grids,grid_count,&plan);
    for(i=0;i<PP_MAX_STAGES;++i) {
#if PP_TASK_LAPS == 1
        if(i>=4 && i<=6) {
            assert(plan.ok[i]==1 && plan.length[i]==0);
            assert(plan.distance_mm[i]==0 && plan.turn_count[i]==0);
            assert(plan.turn_degrees[i]==0 && plan.total_cost[i]==0);
            continue;
        }
#endif
        assert(plan.ok[i] && plan.length[i]>0);
        {
            unsigned j;
            float distance = 0.0f, previous_yaw = profile->exit_yaw_deg;
            if (i > 0U) assert(path_plan_stage_docking_yaw((int)i - 1, &previous_yaw));
            for (j=0; j<(unsigned)plan.length[i]; ++j) {
                float sx,sy,tx,ty,rsx,rsy,rtx,rty;
                int edge = plan.edge_path[i][j];
                assert(path_plan_stage_edge_points((int)i,edge,&sx,&sy,&tx,&ty));
                assert(path_plan_stage_edge_points((int)i,-edge,&rsx,&rsy,&rtx,&rty));
                assert(sx==rtx && sy==rty && tx==rsx && ty==rsy);
                distance += fabsf(tx-sx)+fabsf(ty-sy);
            }
            /* distance_mm沿用整数毫米统计；起步位姿本身仍保留0.5mm精度。 */
            if(i==0U) distance += (float)(int)(fabsf(profile->exit_x_mm-profile->initial_x_mm)+
                                              fabsf(profile->exit_y_mm-profile->initial_y_mm));
            if (i == 7U) distance += fabsf(profile->park_x_mm - profile->exit_x_mm) +
                                     fabsf(profile->park_y_mm - profile->exit_y_mm);
            assert(fabsf(distance-(float)plan.distance_mm[i])<.01f);
            assert(fabsf(plan.total_cost[i] - distance -
                         plan.turn_count[i]*PP_TURN_START_COST_MM -
                         plan.turn_degrees[i]*PP_TURN_90_COST_MM/90.0f)<.03f);
        }
        total+=(unsigned)plan.length[i];
    }
    memset(&g_chassis_runtime,0,sizeof(g_chassis_runtime));
    next_sequence=stops=storage_departures=0;
    g_chassis_runtime.status=CHASSIS_RUNTIME_IDLE;
    g_chassis_runtime.nav_initialized=1;
    g_chassis_runtime.encoder_query_enabled=1;
    g_chassis_runtime.encoder_valid_mask=CHASSIS_NAV_ENCODER_ALL_VALID;
    g_chassis_runtime.nav.pose.x_mm=profile->initial_x_mm;
    g_chassis_runtime.nav.pose.y_mm=profile->initial_y_mm;
    g_chassis_runtime.nav.pose.yaw_deg=profile->initial_yaw_deg;
    assert(PathFollower_Start(&plan));
    assert(g_path_follower.total_waypoints==total);
    for(iterations=0;iterations<3000 && g_path_follower.status!=PATH_FOLLOWER_DONE;++iterations) {
        g_chassis_runtime.cycle_count++;
        if(g_chassis_runtime.status==CHASSIS_RUNTIME_RUNNING) {
            g_chassis_runtime.nav.pose.x_mm=pending_x;
            g_chassis_runtime.nav.pose.y_mm=pending_y;
            g_chassis_runtime.nav.pose.yaw_deg=pending_yaw;
            g_chassis_runtime.completed_sequence=g_chassis_runtime.active_sequence;
            g_chassis_runtime.status=CHASSIS_RUNTIME_DONE;
        }
        PathFollower_Process();
        assert(g_path_follower.status!=PATH_FOLLOWER_FAULT && !stops);
        if(g_path_follower.status==PATH_FOLLOWER_START_EXIT_MOVING) {
            assert(pending_x==profile->exit_x_mm && pending_y==profile->exit_y_mm);
            assert(pending_yaw==profile->initial_yaw_deg);
        }
#if PP_TASK_LAPS == 1
        assert(g_path_follower.stage_index<4U || g_path_follower.stage_index==7U);
#endif
        if(g_path_follower.status==PATH_FOLLOWER_WAIT_ACTION) {
            assert(actions<sizeof(expected)/sizeof(expected[0]));
            assert(g_path_follower.completed_stage==expected[actions]);
            actions++;
            /* Simulate action sharing UART, then the follower must safely resume queries. */
            if(g_path_follower.completed_stage>=1U && g_path_follower.completed_stage<=6U)
                g_chassis_runtime.encoder_query_enabled=0;
            assert(PathFollower_Continue());
            if(g_path_follower.completed_stage==3U) {
                assert(g_path_follower.status==PATH_FOLLOWER_EXIT_WAIT_FEEDBACK);
                assert(g_path_follower.stage_index==3U); /* No jumping before safe departure. */
            }
        }
    }
    assert(g_path_follower.status==PATH_FOLLOWER_DONE);
    assert(actions==sizeof(expected)/sizeof(expected[0]));
    assert(g_path_follower.completed_waypoints==total && storage_departures==1);
    assert(g_path_follower.completed_stage==7U);
    assert(g_chassis_runtime.nav.pose.x_mm==profile->park_x_mm);
    assert(g_chassis_runtime.nav.pose.y_mm==profile->park_y_mm);
    assert(g_chassis_runtime.nav.pose.yaw_deg == profile->initial_yaw_deg);
}

int main(void)
{
    uint8_t zone;
    int grid;
    for(zone=1;zone<=2;++zone) {
        const int force_pass_grids[2]={7,13}; /* 封4/6号路，强制扫码后绕经1区。 */
        RunRoute(zone,NULL,0);
        for(grid=0;grid<25;++grid) RunRoute(zone,&grid,1);
        pass_zone1_visits=0;
        RunRoute(zone,force_pass_grids,2);
        assert(pass_zone1_visits>0U);
    }
    printf("PASS: laps=%d, 54 full routes; safe start-zone pass-through, no boundary turns, stage-aware costs, 2 start zones, parking at departure yaw and original actions.\n",PP_TASK_LAPS);
    return 0;
}
