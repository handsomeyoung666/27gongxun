#include "navigation_service.h"
#include "field_map.h"
#include "stubs.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static int cancel_analyze;
bool __real_nav_plan_next_turn(const nav_map_t*,const nav_robot_t*,const nav_obstacle_t*,int,int,int,double,double,bool,nav_heading_plan_t*);
bool __wrap_nav_plan_next_turn(const nav_map_t *m,const nav_robot_t *r,const nav_obstacle_t *o,int n,int start,int goal,double entry,double target,bool turn_at_start,nav_heading_plan_t *out){
    const bool ok=__real_nav_plan_next_turn(m,r,o,n,start,goal,entry,target,turn_at_start,out);
    if(cancel_analyze){cancel_analyze=0;nav_service_cancel(NAV_E_SESSION);}
    return ok;
}
static nav_scene_header_t header(uint32_t id,uint8_t count){return (nav_scene_header_t){.scene_id=id,.map_checksum=field_map_checksum(),.zone=1,.coordinate_frame=NAV_COORD_ODOM,.obstacle_count=count,.robot={300,270,10,-180}};}
static void upload(nav_scene_header_t h,const nav_obstacle_t *obs){assert(nav_service_begin(&h,test_now)==0);for(unsigned i=0;i<h.obstacle_count;i++)assert(nav_service_put_obstacle(h.scene_id,(uint8_t)i,&obs[i],test_now)==0);assert(nav_service_commit(h.scene_id,nav_service_scene_checksum(&h,obs),test_now)==0);}
static nav_service_status_t state(uint32_t id){nav_service_status_t s;assert(nav_service_get_status(id,&s)==0);return s;}
static void run(uint32_t id){assert(nav_service_request_plan(id,1,3,test_now)==0);for(int i=0;i<10;i++){test_now+=10;nav_service_process(test_now);}}
static nav_obstacle_t obstacle(double x,double y,double r){
    return (nav_obstacle_t){y-2250,2250-x,r}; /* zone 1: independently stated conversion */
}
static void verify_geometry(void){
    const nav_map_t *fixed=field_map_get();nav_map_t converted;
    nav_start_frame_t frame;nav_point_t p,q;
    assert(!field_map_build_odom(0,&converted));assert(!field_map_get_frame(3,&frame));
    assert(!field_map_to_odom(1,(nav_point_t){NAN,0},&p));
    for(uint8_t zone=1;zone<=2;zone++){
        assert(field_map_get_frame(zone,&frame));assert(field_map_to_odom(zone,frame.origin,&p));assert(p.x==0&&p.y==0);
        assert(field_map_build_odom(zone,&converted));
        assert(converted.bounds.x==(zone==1?-2250:-150)&&converted.bounds.y==-150);
        assert(converted.bounds.w==2400&&converted.bounds.h==2400);
        const nav_point_t example={2050,zone==1?2150:250};
        assert(field_map_to_odom(zone,example,&p)&&p.x==(zone==1?-100:100)&&p.y==200);
        assert(field_map_to_fixed(zone,p,&q)&&q.x==example.x&&q.y==example.y);
        for(int i=0;i<fixed->road_count;i++)for(int j=0;j<fixed->roads[i].count;j++){
            nav_point_t a=fixed->roads[i].points[j],b=converted.roads[i].points[j];
            assert(b.x==a.y-frame.origin.y);assert(b.y==2250-a.x);
        }
        for(int i=0;i<fixed->area_count;i++){
            assert(converted.areas[i].w==fixed->areas[i].h&&converted.areas[i].h==fixed->areas[i].w);
        }
        const double angles[]={-180,-90,0,30,90};
        for(unsigned angle=0;angle<sizeof angles/sizeof angles[0];angle++)for(int kind=0;kind<4;kind++){
            nav_obstacle_t original={kind==1?1650:kind==3?2105:1200,1200,25},local;
            assert(field_map_to_odom(zone,(nav_point_t){original.x,original.y},&p));local=(nav_obstacle_t){p.x,p.y,25};
            const double yaw=angles[angle],map_yaw=fmod(yaw+90+540,360)-180;
            const nav_robot_t robot={300,270,10,yaw},map_robot={300,270,10,map_yaw};
            nav_analysis_t a,b;assert(nav_analyze(fixed,&map_robot,&original,kind?1:0,&a));
            assert(nav_analyze(&converted,&robot,&local,kind?1:0,&b));
            for(int i=0;i<NAV_NODES;i++)assert(a.node_blocked[i]==b.node_blocked[i]);
            for(int i=0;i<fixed->road_count;i++){assert(a.blocked[i]==b.blocked[i]);assert(fabs(a.lengths[i]-b.lengths[i])<1e-7);}
        }
        nav_robot_t robot={300,270,10,0};nav_analysis_t a;
        nav_obstacle_t outside={converted.bounds.x+24,0,25};assert(!nav_analyze(&converted,&robot,&outside,1,&a));
        nav_map_t bad=converted;bad.bounds.w=0;assert(!nav_analyze(&bad,&robot,NULL,0,&a));
    }
}
static void verify_points(uint32_t id,uint8_t stage_index,uint8_t zone){
    nav_stage_result_t stage;assert(nav_service_get_stage(id,stage_index,&stage)==0);
    nav_point_t received[NAV_POINT_CHUNK];uint16_t total;uint8_t count;
    unsigned offset=0;
    do{
        assert(nav_service_get_points(id,stage_index,(uint16_t)offset,received,&total,&count)==0);
        assert(total==(stage.plan.route.ok?(unsigned)stage.plan.route.count+1U:0U));
        for(unsigned j=0;j<count;j++){
            nav_point_t fixed=field_map_get()->nodes[stage.plan.route.nodes[offset+j]];
            assert(received[j].x==fixed.y-(zone==1?2250:150));
            assert(received[j].y==2250-fixed.x);
        }
        offset+=count;
    }while(offset<total);
    assert(nav_service_get_points(id,stage_index,57,received,&total,&count)==PLATFORM_ERR_PARAM);
}

static void verify_heading_plans(void){
    nav_map_t m;assert(field_map_build_odom(1,&m));nav_robot_t robot={300,270,10,0};nav_heading_plan_t plan;
    assert(nav_plan_next_turn(&m,&robot,NULL,0,1,4,0,90,false,&plan));
    assert(plan.route.ok&&plan.turn_index==1&&plan.route.nodes[1]==5&&plan.start_yaw==0&&plan.target_yaw==90);
    nav_obstacle_t obs[4]={obstacle(1020,1280,5),obstacle(2105,2120,25),obstacle(2105,340,25),obstacle(1650,1180,25)};
    nav_analysis_t a,b;assert(nav_analyze(&m,&robot,obs,1,&a));robot.yaw=90;assert(nav_analyze(&m,&robot,obs,1,&b));
    assert(!a.blocked[3]&&!b.blocked[5]);
    assert(nav_plan_next_turn(&m,&robot,obs,1,1,4,0,90,false,&plan));assert(plan.route.ok&&plan.route.nodes[1]==0);
    assert(nav_plan_next_turn(&m,&robot,obs,3,1,4,0,90,false,&plan));assert(plan.route.ok&&plan.route.nodes[1]==5);
    assert(nav_plan_next_turn(&m,&robot,obs,4,1,4,0,90,false,&plan));assert(!plan.route.ok&&plan.turn_index==-1);
    assert(nav_plan_next_turn(&m,&robot,NULL,0,1,4,0,0,false,&plan));assert(plan.route.ok&&plan.turn_index==-1);
    assert(!nav_plan_next_turn(&m,&robot,NULL,0,1,4,NAN,90,false,&plan));
    assert(field_map_target_heading(4,0)==90&&field_map_target_heading(3,90)==-90&&field_map_target_heading(6,-90)==-180);
    for(uint8_t zone=1;zone<=2;zone++){
        assert(field_map_build_odom(zone,&m));nav_obstacle_t safe[2];nav_point_t p;
        /* Local test geometry with two equal lengths, independent of the field defaults. */
        assert(field_map_to_odom(zone,(nav_point_t){1200,370},&m.nodes[3]));
        assert(field_map_to_odom(zone,(nav_point_t){400,1200},&m.nodes[6]));
        assert(field_map_to_odom(zone,(nav_point_t){400,370},&m.nodes[8]));
        for(int i=0;i<m.road_count;i++){
            m.roads[i].points[0]=m.nodes[m.roads[i].a];
            m.roads[i].points[1]=m.nodes[m.roads[i].b];
        }
        const nav_obstacle_t fixed[2]={{440,1600,25},{1170,1550,25}};
        for(int i=0;i<2;i++){assert(field_map_to_odom(zone,(nav_point_t){fixed[i].x,fixed[i].y},&p));safe[i]=(nav_obstacle_t){p.x,p.y,25};}
        assert(nav_plan_next_turn(&m,&robot,safe,2,3,6,-90,-180,false,&plan));assert(plan.route.ok&&plan.route.nodes[1]==8&&fabs(plan.route.length-1630)<1e-7);
        assert(nav_plan_next_turn(&m,&robot,safe,2,3,6,0,0,false,&plan));assert(plan.route.nodes[1]==8);
        assert(nav_plan_next_turn(&m,&robot,NULL,0,3,6,-90,-180,false,&plan));assert(plan.route.nodes[1]==5);
        assert(field_map_to_odom(zone,(nav_point_t){650,650},&p));safe[0]=(nav_obstacle_t){p.x,p.y,25};
        assert(nav_plan_next_turn(&m,&robot,safe,1,3,6,-90,-180,false,&plan));assert(plan.route.nodes[1]==5);
        nav_road_t *e=&m.roads[6];e->count=3;e->points[2]=e->points[1];assert(field_map_to_odom(zone,(nav_point_t){1190,785},&e->points[1]));
        assert(nav_plan_next_turn(&m,&robot,safe,1,3,6,-90,-180,false,&plan));assert(plan.route.nodes[1]==8&&fabs(plan.route.length-1630)<1e-7);
    }
}
static void verify_actions(uint32_t id,uint8_t stage_index,uint8_t zone){
    nav_stage_result_t stage;assert(nav_service_get_stage(id,stage_index,&stage)==0);
    nav_action_t page[NAV_ACTION_CHUNK];uint16_t total;uint8_t count;unsigned offset=0,turns=0;
    const unsigned departure=stage_index==0?1U:0U;
    const unsigned returning=stage_index+1U==NAV_MAX_STAGES?1U:0U;
    do{
        assert(nav_service_get_actions(id,stage_index,(uint16_t)offset,page,&total,&count)==0);
        assert(total==(stage.plan.route.ok?(unsigned)stage.plan.route.count+1U+departure+returning+(stage.plan.turn_index>=0?1U:0U):0U));
        for(unsigned j=0;j<count;j++){
            nav_action_t action=page[j];const unsigned k=offset+j;
            if(k<departure){
                nav_point_t access;assert(field_map_to_odom(zone,field_map_get()->nodes[stage.from],&access));
                assert(action.type==NAV_ACTION_MOVE&&action.yaw==stage.plan.start_yaw);
                assert(action.point.x==access.x&&action.point.y==access.y);
            }
            else if(action.type==NAV_ACTION_TURN){
                assert(k==(unsigned)stage.plan.turn_index+departure);
                nav_point_t turn_point;
                assert(field_map_to_odom(zone,field_map_get()->nodes[stage.plan.route.nodes[stage.plan.turn_index]],&turn_point));
                assert(action.point.x==turn_point.x&&action.point.y==turn_point.y);
                turns++;assert(action.yaw==stage.plan.target_yaw);
            }
            else if(k+1==total){assert(action.type==NAV_ACTION_ARRIVE);assert(action.yaw==stage.plan.target_yaw);}
            else {assert(action.type==NAV_ACTION_MOVE);assert(action.yaw==(k==departure&&stage.plan.turn_index!=0?stage.plan.start_yaw:stage.plan.target_yaw));}
            if(returning&&k+3U==total){
                nav_point_t access;assert(field_map_to_odom(zone,field_map_get()->nodes[stage.to],&access));
                assert(action.type==NAV_ACTION_MOVE&&action.point.x==access.x&&action.point.y==access.y);
            }
            if(returning&&k+2U>=total){
                assert(action.point.x==0.0&&action.point.y==0.0&&action.yaw==stage.plan.target_yaw);
            }
            nav_point_t fixed;assert(field_map_to_fixed(zone,action.point,&fixed));
            assert(isfinite(fixed.x)&&isfinite(fixed.y));
        }
        offset+=count;
    }while(offset<total);
    assert(turns==(stage.plan.route.ok&&stage.plan.turn_index>=0?1U:0U));
    if(total)assert(nav_service_get_actions(id,stage_index,total,page,&total,&count)==PLATFORM_ERR_PARAM);
}

int main(void){
    verify_heading_plans();
    verify_geometry();
    assert(nav_service_init()==0);assert(nav_service_init()==PLATFORM_ERR_ALREADY_INIT);
    assert(field_map_checksum()==0x7d77a904U);
    const nav_map_t *map=field_map_get();
    const nav_area_t storage=map->areas[4], processing=map->areas[5];
    assert(storage.x==0&&storage.y==910&&storage.w==150&&storage.h==580);
    assert(processing.x==910&&processing.y==0&&processing.w==580&&processing.h==150);
    nav_scene_header_t h=header(1,0);upload(h,NULL);assert(state(1).state==NAV_READY);run(1);assert(state(1).state==NAV_DONE&&state(1).completed==8&&state(1).results_valid);
    for(uint8_t i=0;i<8;i++){verify_points(1,i,1);verify_actions(1,i,1);}
    nav_stage_result_t departure;assert(nav_service_get_stage(1,0,&departure)==0);
    assert(departure.from==0&&departure.plan.turn_index==0&&departure.plan.route.count==1);
    int blocked[NAV_MAX_ROADS];uint8_t count;assert(nav_service_get_blocked(1,0,0,blocked,&count)==0&&count==0);
    nav_stage_result_t stage;assert(nav_service_get_stage(1,7,&stage)==0&&stage.plan.route.ok);
    assert(nav_service_request_plan(1,1,3,test_now)==0);assert(nav_service_request_plan(1,0,3,test_now)==PLATFORM_ERR_PARAM);
    nav_obstacle_t obs[64];for(int i=0;i<64;i++)obs[i]=obstacle(1650,1200,25);
    h=header(2,64);upload(h,obs);run(2);assert(state(2).state==NAV_DONE);assert(nav_service_get_blocked(2,0,0,blocked,&count)==0&&count==1&&blocked[0]==4);
    h=header(3,1);obs[0]=obstacle(1200,1200,25);upload(h,obs);run(3);assert(state(3).state==NAV_DONE);assert(nav_service_get_blocked(3,0,0,blocked,&count)==0&&count==4);
    h=header(4,1);obs[0]=obstacle(2105,1200,25);upload(h,obs);run(4);assert(state(4).state==NAV_ERROR&&state(4).error==NAV_E_NO_PATH&&state(4).results_valid&&state(4).failed_mask);
    for(uint8_t i=0;i<8;i++)verify_points(4,i,1);
    h=header(5,1);obs[0]=obstacle(1650,1200,25);assert(nav_service_begin(&h,test_now)==0);assert(nav_service_commit(5,0,test_now)==PLATFORM_ERR_PARAM);assert(state(5).error==NAV_E_INCOMPLETE&&!state(5).results_valid);
    assert(nav_service_put_obstacle(4,0,obs,test_now)==PLATFORM_ERR_PARAM);assert(nav_service_put_obstacle(5,1,obs,test_now)==PLATFORM_ERR_PARAM);assert(nav_service_put_obstacle(5,0,obs,test_now)==0);assert(nav_service_begin(&h,test_now)==0);assert(nav_service_put_obstacle(5,0,obs,test_now)==0);
    const uint32_t crc=nav_service_scene_checksum(&h,obs);assert(nav_service_commit(5,crc,test_now)==0);assert(nav_service_commit(5,crc,test_now)==0);run(5);assert(state(5).state==NAV_DONE);
    h=header(6,1);upload(h,obs);nav_service_cancel(NAV_E_CANCELLED);assert(state(6).state==NAV_CANCELLED);assert(nav_service_request_plan(6,1,3,test_now)!=0);
    h=header(7,1);assert(nav_service_begin(&h,test_now)==0);assert(nav_service_put_obstacle(7,0,obs,test_now)==0);assert(nav_service_commit(7,crc,test_now)==PLATFORM_ERR_PARAM);assert(state(7).error==NAV_E_CHECKSUM&&!state(7).results_valid);
    h=header(8,1);assert(nav_service_begin(&h,test_now)==0);assert(nav_service_put_obstacle(8,0,obs,test_now)==0);obs[0].x++;assert(nav_service_put_obstacle(8,0,obs,test_now)==PLATFORM_ERR_PARAM);assert(state(8).error==NAV_E_INPUT);
    h=header(9,0);assert(nav_service_begin(&h,test_now)==0);test_now+=5000;nav_service_process(test_now);assert(state(9).error==NAV_E_TIMEOUT);assert(nav_service_commit(9,0,test_now)!=0);
    h=header(10,0);upload(h,NULL);assert(nav_service_request_plan(10,1,3,test_now)==0);test_now+=5000;nav_service_process(test_now);assert(state(10).error==NAV_E_TIMEOUT&&!state(10).results_valid);
    h=header(11,0);h.map_checksum++;assert(nav_service_begin(&h,test_now)==PLATFORM_ERR_PARAM);h=header(11,0);h.robot.length=NAN;assert(nav_service_begin(&h,test_now)==PLATFORM_ERR_PARAM);
    h=header(12,0);test_mode=CHASSIS_READY;assert(nav_service_begin(&h,test_now)==PLATFORM_ERR_BUSY);test_mode=CHASSIS_DISARMED;upload(h,NULL);assert(nav_service_request_plan(12,1,3,test_now)==0);test_mode=CHASSIS_ARMING;nav_service_process(test_now);assert(state(12).error==NAV_E_NOT_STATIC);test_mode=CHASSIS_DISARMED;
    h=header(13,0);upload(h,NULL);assert(nav_service_request_plan(13,1,3,test_now)==0);cancel_analyze=1;nav_service_process(test_now);nav_service_process(test_now);assert(state(13).state==NAV_CANCELLED&&!state(13).results_valid);assert(nav_service_get_stage(13,0,&stage)!=0);
    h=header(14,0);h.zone=2;h.robot.yaw=0;upload(h,NULL);run(14);assert(state(14).state==NAV_DONE);assert(nav_service_get_stage(14,0,&stage)==0&&stage.from==2&&stage.plan.turn_index==-1);
    for(uint8_t i=0;i<8;i++){verify_points(14,i,2);verify_actions(14,i,2);}
    h=header(15,0);upload(h,NULL);assert(nav_service_request_plan(15,0,0,test_now)==0);for(int i=0;i<3;i++)nav_service_process(test_now);assert(state(15).state==NAV_DONE&&state(15).total==1);assert(nav_service_get_stage(15,0,&stage)==0&&stage.plan.route.count==0&&stage.plan.route.length==0);
    verify_points(15,0,1);verify_actions(15,0,1);h=header(16,0);h.coordinate_frame=0;assert(nav_service_begin(&h,test_now)==PLATFORM_ERR_PARAM);
    assert(test_motion_calls==0);
    puts("PASS first-next-node heading, rotation clearance ranking only, straight road blockage, actions + signed whole-map transforms, rotation-invariant collisions, paginated odometry paths: atomic upload, 0/64 obstacles, four scenarios, retries, malformed/stale data, checksum, timeouts, cancellation during analysis, both zones, zero-length route; no motion calls");
    return 0;
}
