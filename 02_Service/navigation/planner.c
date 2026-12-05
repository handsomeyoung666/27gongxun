/**
 * @file
 * @brief 车体扫掠碰撞检测 路网寻路和调向节点选择
 */
#include "planner.h"
#include <math.h>
#include <stddef.h>
#define EPS 1e-7 /* 浮点比较容差 */
#define INF 1e100 /* 尚未到达节点的代价 */

/** @brief 计算地图上两点之间的直线距离 */
static double distance(nav_point_t a, nav_point_t b) { return hypot(a.x-b.x,a.y-b.y); }
/** @brief 计算以第一点为起点的两条边的叉积 用于判断转向和内外侧 */
static double cross(nav_point_t a, nav_point_t b, nav_point_t c) { return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x); }
/** @brief 判断有限数值是否落在闭区间内 */
static bool in_range(double v, double lo, double hi) { return isfinite(v) && v>=lo && v<=hi; }
/**
 * @brief 检查路网点是否落在当前坐标系的场界内
 * @param m 提供最小坐标和沿轴尺寸的地图
 * @param p 待检查的路网点
 * @return 横纵坐标均有限且落在包含边界的场地范围内时返回真
 */
static bool valid_point(const nav_map_t *m, nav_point_t p) {
    return in_range(p.x,m->bounds.x,m->bounds.x+m->bounds.w) && in_range(p.y,m->bounds.y,m->bounds.y+m->bounds.h);
}

/**
 * @brief 计算含安全余量的车体矩形在当前坐标系下的四个角
 * @param p 车体中心坐标 单位毫米
 * @param r 车体长宽 安全余量和航向
 * @param out 按逆时针顺序输出车体角点
 */
static void footprint(nav_point_t p, const nav_robot_t *r, nav_point_t out[4]) {
    const double angle=r->yaw*3.14159265358979323846/180.0,c=cos(angle),s=sin(angle);
    const double hx=r->length/2+r->margin,hy=r->width/2+r->margin;
    const double dx[4]={-hx,hx,hx,-hx},dy[4]={-hy,-hy,hy,hy};
    for(int i=0;i<4;i++)out[i]=(nav_point_t){p.x+dx[i]*c-dy[i]*s,p.y+dx[i]*s+dy[i]*c};
}

/**
 * @brief 求车体沿一条直线平移时扫过的凸多边形
 * @param a 平移起点
 * @param b 平移终点
 * @param r 平移期间航向固定的车体参数
 * @param out 输出扫掠范围的角点
 * @return 扫掠多边形角点数
 */
static int swept(nav_point_t a, nav_point_t b, const nav_robot_t *r, nav_point_t out[16]) {
    nav_point_t points[8];footprint(a,r,points);footprint(b,r,points+4);
    /* 先按坐标排序 再从两侧构造包含八个角点的凸包 */
    for(int i=1;i<8;i++) {
        nav_point_t p=points[i];int j=i;
        while(j>0&&(points[j-1].x>p.x||(points[j-1].x==p.x&&points[j-1].y>p.y))){points[j]=points[j-1];j--;}
        points[j]=p;
    }
    int n=0;
    for(int i=0;i<8;i++){while(n>=2&&cross(out[n-2],out[n-1],points[i])<=EPS)n--;out[n++]=points[i];}
    const int lower=n;
    for(int i=6;i>=0;i--){while(n>lower&&cross(out[n-2],out[n-1],points[i])<=EPS)n--;out[n++]=points[i];}
    return n-1;
}

/**
 * @brief 用分离轴判定两个凸多边形是否相交
 * @param a 第一个凸多边形的角点
 * @param na 第一个凸多边形的角点数
 * @param b 第二个凸多边形的角点
 * @param nb 第二个凸多边形的角点数
 * @return 重叠或边界接触时返回真
 */
static bool overlaps(const nav_point_t *a,int na,const nav_point_t *b,int nb) {
    /* 从两个多边形的每条边取法向作为投影轴 */
    for(int shape=0;shape<2;shape++) {
        const nav_point_t *p=shape?b:a;const int n=shape?nb:na;
        for(int i=0;i<n;i++) {
            const nav_point_t u=p[i],v=p[(i+1)%n];const double ax=-(v.y-u.y),ay=v.x-u.x;
            double amin=INF,amax=-INF,bmin=INF,bmax=-INF;
            for(int j=0;j<na;j++){const double d=a[j].x*ax+a[j].y*ay;if(d<amin)amin=d;if(d>amax)amax=d;}
            for(int j=0;j<nb;j++){const double d=b[j].x*ax+b[j].y*ay;if(d<bmin)bmin=d;if(d>bmax)bmax=d;}
            if(amax<bmin-EPS||bmax<amin-EPS)return false;
        }
    }
    return true;
}

/**
 * @brief 判断圆形障碍是否碰到凸多边形
 * @param p 逆时针排列的多边形角点
 * @param n 多边形角点数
 * @param o 圆形障碍
 * @return 圆心在多边形内或圆与边界接触时返回真
 */
static bool circle_overlap(const nav_point_t *p,int n,nav_obstacle_t o) {
    bool inside=true;const nav_point_t center={o.x,o.y};
    for(int i=0;i<n;i++) {
        const nav_point_t a=p[i],b=p[(i+1)%n];const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
        double t=den?((o.x-a.x)*dx+(o.y-a.y)*dy)/den:0;
        if(t<0)t=0;
        if(t>1)t=1;
        if(hypot(o.x-a.x-t*dx,o.y-a.y-t*dy)<=o.r+EPS)return true;
        if(cross(a,b,center)<-EPS)inside=false;
    }
    return inside;
}

/** @brief 已通过碰撞检查的凸扫掠轮廓 到随机圆障碍的最小净间距 */
static double obstacle_clearance(const nav_point_t *p,int n,const nav_obstacle_t *obs,int count) {
    double gap=INF;
    for(int k=0;k<count;k++) {
        double nearest=INF;
        for(int i=0;i<n;i++) {
            const nav_point_t a=p[i],b=p[(i+1)%n];
            const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
            double t=den?((obs[k].x-a.x)*dx+(obs[k].y-a.y)*dy)/den:0;
            t=fmax(0,fmin(1,t));
            nearest=fmin(nearest,hypot(obs[k].x-a.x-t*dx,obs[k].y-a.y-t*dy));
        }
        gap=fmin(gap,nearest-obs[k].r);
    }
    return gap;
}

/**
 * @brief 检查车体轮廓或路段扫掠范围是否被封锁
 * @param m 提供场界和静态禁行区的地图
 * @param p 待检查多边形的角点
 * @param n 多边形角点数
 * @param obs 场景障碍数组
 * @param count 场景障碍数量
 * @return 越出赛场或触及任意禁行区和障碍时返回真
 */
static bool blocked_polygon(const nav_map_t *m,const nav_point_t *p,int n,const nav_obstacle_t *obs,int count) {
    for(int i=0;i<n;i++)if(p[i].x<m->bounds.x-EPS||p[i].y<m->bounds.y-EPS||p[i].x>m->bounds.x+m->bounds.w+EPS||p[i].y>m->bounds.y+m->bounds.h+EPS)return true;
    for(int i=0;i<m->area_count;i++) {
        const nav_area_t r=m->areas[i];const nav_point_t b[4]={{r.x,r.y},{r.x+r.w,r.y},{r.x+r.w,r.y+r.h},{r.x,r.y+r.h}};
        if(overlaps(p,n,b,4))return true;
    }
    for(int i=0;i<count;i++)if(circle_overlap(p,n,obs[i]))return true;
    return false;
}

/** @brief 校验地图并生成路段和节点的通行分析 */
bool nav_analyze(const nav_map_t *m,const nav_robot_t *r,const nav_obstacle_t *obs,int count,nav_analysis_t *out) {
    if(!out)return false;
    *out=(nav_analysis_t){0};
    if(!m||!r||count<0||count>NAV_MAX_OBSTACLES||(count&&!obs)||m->road_count<1||m->road_count>NAV_MAX_ROADS||m->area_count<0||m->area_count>NAV_MAX_AREAS)return false;
    /* 校验场界起点和轴长 允许里程计坐标系中的负起点 */
    if(!isfinite(m->bounds.x)||!isfinite(m->bounds.y)||!in_range(m->bounds.w,1,100000)||!in_range(m->bounds.h,1,100000)||
       !isfinite(m->bounds.x+m->bounds.w)||!isfinite(m->bounds.y+m->bounds.h))return false;
    if(!in_range(r->length,100,500)||!in_range(r->width,100,500)||!in_range(r->margin,0,100)||!in_range(r->yaw,-180,180))return false;
    for(int i=0;i<NAV_NODES;i++)if(!valid_point(m,m->nodes[i]))return false;
    /* 障碍圆和禁行矩形必须完整位于当前场界内 */
    for(int i=0;i<count;i++)if(!in_range(obs[i].r,5,200)||!in_range(obs[i].x,m->bounds.x+obs[i].r,m->bounds.x+m->bounds.w-obs[i].r)||!in_range(obs[i].y,m->bounds.y+obs[i].r,m->bounds.y+m->bounds.h-obs[i].r))return false;
    for(int i=0;i<m->area_count;i++) {
        const nav_area_t a=m->areas[i];
        if(!in_range(a.x,m->bounds.x,m->bounds.x+m->bounds.w)||!in_range(a.y,m->bounds.y,m->bounds.y+m->bounds.h)||
           !in_range(a.w,1,m->bounds.x+m->bounds.w-a.x)||!in_range(a.h,1,m->bounds.y+m->bounds.h-a.y))return false;
    }
    /* 任意一小段扫掠范围被占用时封锁整条路段 */
    for(int i=0;i<m->road_count;i++) {
        const nav_road_t *e=&m->roads[i];
        out->clearances[i]=INF;
        if(e->id<1||e->id>99||e->a<0||e->a>=NAV_NODES||e->b<0||e->b>=NAV_NODES||e->a==e->b||e->count<2||e->count>NAV_MAX_POINTS)return false;
        for(int j=0;j<i;j++)if(m->roads[j].id==e->id)return false;
        if(distance(e->points[0],m->nodes[e->a])>EPS||distance(e->points[e->count-1],m->nodes[e->b])>EPS)return false;
        for(int j=0;j<e->count;j++)if(!valid_point(m,e->points[j]))return false;
        for(int j=1;j<e->count;j++) {
            nav_point_t poly[16];const double length=distance(e->points[j-1],e->points[j]);if(length<EPS)return false;
            const int n=swept(e->points[j-1],e->points[j],r,poly);out->lengths[i]+=length;
            if(blocked_polygon(m,poly,n,obs,count))out->blocked[i]=true;
            else out->clearances[i]=fmin(out->clearances[i],obstacle_clearance(poly,n,obs,count));
        }
    }
    /* 节点可通行性按停车时车体所在范围独立检查 */
    for(int i=0;i<NAV_NODES;i++){nav_point_t poly[4];footprint(m->nodes[i],r,poly);out->node_blocked[i]=blocked_polygon(m,poly,4,obs,count);}
    return true;
}

/** @brief 用路段长度作为代价并以到终点的直线距离引导搜索 */
bool nav_route(const nav_map_t *m,const nav_analysis_t *analysis,int start,int goal,nav_route_t *out) {
    if(!out)return false;
    *out=(nav_route_t){0};
    if(!m||!analysis||start<0||start>=NAV_NODES||goal<0||goal>=NAV_NODES||m->road_count<1||m->road_count>NAV_MAX_ROADS)return false;
    if(analysis->node_blocked[start]||analysis->node_blocked[goal])return false;
    /* 保存累计距离 估计总距离和用于回溯的前驱 */
    double g[NAV_NODES],f[NAV_NODES];bool closed[NAV_NODES]={false};int parent[NAV_NODES],edge[NAV_NODES];
    for(int i=0;i<NAV_NODES;i++){g[i]=INF;f[i]=INF;parent[i]=-1;edge[i]=0;}
    g[start]=0;f[start]=distance(m->nodes[start],m->nodes[goal]);
    for(int it=0;it<NAV_NODES;it++) {
        int u=-1;for(int i=0;i<NAV_NODES;i++)if(!closed[i]&&f[i]<INF&&(u<0||f[i]<f[u]-EPS))u=i;
        if(u<0)return false;
        if(u==goal) {
            /* 从终点回溯到起点 再按车的行进方向填充结果 */
            int current=goal,count=0,reverse_edges[NAV_NODES-1],reverse_nodes[NAV_NODES];reverse_nodes[0]=goal;
            while(current!=start){if(count>=NAV_NODES-1||parent[current]<0)return false;reverse_edges[count]=edge[current];current=parent[current];reverse_nodes[++count]=current;}
            out->ok=true;out->count=count;out->length=g[goal];
            for(int i=0;i<count;i++)out->edges[i]=reverse_edges[count-i-1];
            for(int i=0;i<=count;i++)out->nodes[i]=reverse_nodes[count-i];
            return true;
        }
        closed[u]=true;
        /* 跳过封锁路段 用带符号的路段编号记录行进方向 */
        for(int i=0;i<m->road_count;i++) {
            const nav_road_t *e=&m->roads[i];if(analysis->blocked[i])continue;
            const int v=e->a==u?e->b:e->b==u?e->a:-1;if(v<0||closed[v])continue;
            const double cost=g[u]+analysis->lengths[i];
            if(cost<g[v]-EPS){g[v]=cost;f[v]=cost+distance(m->nodes[v],m->nodes[goal]);parent[v]=u;edge[v]=e->a==u?e->id:-e->id;}
        }
    }
    return false;
}

/** @brief 取一周内的等效航向 将正一百八十度归入负一百八十度 */
double nav_wrap_heading(double yaw) {
    double value=fmod(yaw,360.0);
    if (value>=180.0) value-=360.0;
    if (value< -180.0) value+=360.0;
    return value;
}

/** @brief 路段已分类后 以距离及瓶颈净间距作为词典序代价搜索 */
static bool preferred_route(const nav_map_t *m,const nav_analysis_t *a,int start,int goal,
                            nav_route_t *out,double *gap) {
    *out=(nav_route_t){0};*gap=INF;
    if(a->node_blocked[start]||a->node_blocked[goal])return false;
    double g[NAV_NODES],clear[NAV_NODES];bool closed[NAV_NODES]={false};
    int parent[NAV_NODES],edge[NAV_NODES];
    for(int i=0;i<NAV_NODES;i++){g[i]=INF;clear[i]=-INF;parent[i]=-1;edge[i]=0;}
    g[start]=0;clear[start]=INF;
    for(int it=0;it<NAV_NODES;it++) {
        int u=-1;
        for(int i=0;i<NAV_NODES;i++)if(!closed[i]&&g[i]<INF&&(u<0||g[i]<g[u]-EPS||
            (fabs(g[i]-g[u])<=EPS&&clear[i]>clear[u]+EPS)))u=i;
        if(u<0)return false;
        if(u==goal) {
            int current=goal,n=0,edges[NAV_NODES-1],nodes[NAV_NODES];nodes[0]=goal;
            while(current!=start){if(n>=NAV_NODES-1||parent[current]<0)return false;edges[n]=edge[current];current=parent[current];nodes[++n]=current;}
            out->ok=true;out->count=n;out->length=g[goal];*gap=clear[goal];
            for(int i=0;i<n;i++)out->edges[i]=edges[n-i-1];
            for(int i=0;i<=n;i++)out->nodes[i]=nodes[n-i];
            return true;
        }
        closed[u]=true;
        for(int i=0;i<m->road_count;i++) {
            const nav_road_t *e=&m->roads[i];if(a->blocked[i])continue;
            const int v=e->a==u?e->b:e->b==u?e->a:-1;if(v<0||closed[v])continue;
            const double length=g[u]+a->lengths[i],margin=fmin(clear[u],a->clearances[i]);
            if(length<g[v]-EPS||(fabs(length-g[v])<=EPS&&margin>clear[v]+EPS)) {
                g[v]=length;clear[v]=margin;parent[v]=u;edge[v]=e->a==u?e->id:-e->id;
            }
        }
    }
    return false;
}

/** @brief 转向外接圆到随机障碍的净间距 可选计入静态约束 */
static double turn_clearance(const nav_map_t *m,const nav_robot_t *r,const nav_obstacle_t *obs,
                             int count,int node,bool include_static) {
    const nav_point_t p=m->nodes[node];const double radius=hypot(r->length/2+r->margin,r->width/2+r->margin);
    double gap=INF;
    for(int i=0;i<count;i++)gap=fmin(gap,hypot(p.x-obs[i].x,p.y-obs[i].y)-radius-obs[i].r);
    if(include_static) {
        gap=fmin(gap,fmin(fmin(p.x-m->bounds.x,m->bounds.x+m->bounds.w-p.x),
                         fmin(p.y-m->bounds.y,m->bounds.y+m->bounds.h-p.y))-radius);
        for(int i=0;i<m->area_count;i++) {
            const nav_area_t a=m->areas[i];const double x=fmax(a.x,fmin(p.x,a.x+a.w)),y=fmax(a.y,fmin(p.y,a.y+a.h));
            gap=fmin(gap,hypot(p.x-x,p.y-y)-radius);
        }
    }
    return gap;
}

/** @brief 在满足转向约束的候选路线中选择平移距离最短的一条 */
bool nav_plan_next_turn(const nav_map_t *m,const nav_robot_t *r,const nav_obstacle_t *obs,int count,
    int start,int goal,double start_yaw,double target_yaw,bool turn_at_start,nav_heading_plan_t *out) {
    if (!out) return false;
    *out=(nav_heading_plan_t){.turn_index=-1,.start_yaw=start_yaw,.target_yaw=target_yaw};
    if (!r || start<0 || start>=NAV_NODES || goal<0 || goal>=NAV_NODES ||
        !in_range(start_yaw,-180,180) || !in_range(target_yaw,-180,180)) return false;
    out->start_yaw=nav_wrap_heading(start_yaw);out->target_yaw=nav_wrap_heading(target_yaw);
    /* 按出发和目标航向分别计算车体固定航向下的路段通行性 */
    nav_analysis_t before,after;nav_robot_t robot=*r;robot.yaw=out->start_yaw;
    if (!nav_analyze(m,&robot,obs,count,&before)) return false;
    const bool turns=fabs(nav_wrap_heading(out->target_yaw-out->start_yaw))>EPS;
    if (turns) {
        robot.yaw=out->target_yaw;
        if (!nav_analyze(m,&robot,obs,count,&after)) return false;
    } else after=before;
    for (int i=0;i<m->road_count;i++) {
        if (before.blocked[i]) out->blocked[0]|=UINT32_C(1)<<i;
        if (after.blocked[i]) out->blocked[1]|=UINT32_C(1)<<i;
    }
    double best_gap=-INF,best_turn=-INF;
    if (!turns) { (void)preferred_route(m,&before,start,goal,&out->route,&best_gap);return true; }
    if (before.node_blocked[start] || after.node_blocked[goal]) return true;
    if (turn_at_start) {
        /* 停车位出库后在接入点调向 全部路网按目标航向通行 */
        if (preferred_route(m,&after,start,goal,&out->route,&best_gap)) out->turn_index=0;
        return true;
    }
    /* 枚举可通行的首条路段 再按目标航向规划余下路段 */
    for (int i=0;i<m->road_count;i++) {
        const nav_road_t *first=&m->roads[i];
        const int next=first->a==start?first->b:first->b==start?first->a:-1;
        if (next<0 || next==goal || before.blocked[i]) continue;
        nav_route_t rest;
        double tail_gap;
        if (!preferred_route(m,&after,next,goal,&rest,&tail_gap)) continue;
        const double length=before.lengths[i]+rest.length;
        const double gap=fmin(fmin(before.clearances[i],tail_gap),turn_clearance(m,r,obs,count,next,false));
        const double turn=turn_clearance(m,r,obs,count,next,true);
        if(out->route.ok&&(length>out->route.length+EPS||
            (fabs(length-out->route.length)<=EPS&&(gap<best_gap-EPS||
             (fabs(gap-best_gap)<=EPS&&turn<=best_turn+EPS)))))continue;
        best_gap=gap;best_turn=turn;
        /* 将首条路段与调向后的最短路径拼接为完整路线 */
        out->route=(nav_route_t){.ok=true,.count=rest.count+1,.length=length};
        out->route.nodes[0]=start;out->route.edges[0]=first->a==start?first->id:-first->id;
        for (int j=0;j<=rest.count;j++) out->route.nodes[j+1]=rest.nodes[j];
        for (int j=0;j<rest.count;j++) out->route.edges[j+1]=rest.edges[j];
        out->turn_index=1;
    }
    return true;
}
