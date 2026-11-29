/* Offline planning reference. No hardware I/O. Keep geometry in sync with core/planner.c. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.Planner = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';
  const EPS = 1e-7;
  const clone = value => JSON.parse(JSON.stringify(value));
  const MAP_VERSION = 'reference-2027-v6';
  const ROAD_PAIRS = [[0,1],[1,2],[0,4],[1,5],[2,3],[4,5],[5,3],[4,7],[5,6],[3,8],[7,6],[6,8]];
  const PREVIOUS_NODES = {
    'reference-2027-v3': [[2100,2050],[2100,1160],[2100,350],[1200,370],[1170,2060],[1200,1200],[400,1200],[400,2080],[400,370]],
    'reference-2027-v4': [[2105,2120],[2105,1200],[2105,340],[1200,370],[1200,2120],[1200,1200],[360,1200],[320,2120],[320,370]],
    'reference-2027-v5': [[2105,2120],[2105,1200],[2105,340],[1200,370],[1200,2120],[1200,1200],[360,1200],[320,2120],[320,340]],
  };
  const atPoint = (p,[x,y]) => p&&p.x===x&&p.y===y;
  function stationAreas() {
    return [
      {x:0,y:910,w:150,h:580,name:'暂存工位禁行区'},
      {x:910,y:0,w:580,h:150,name:'粗加工工位禁行区'}
    ];
  }
  function defaultScene() {
    const nodes = [
      {id:0,x:2105,y:2120,name:'1区接入'}, {id:1,x:2105,y:1200,name:'扫码接近'},
      {id:2,x:2105,y:340,name:'2区接入'}, {id:3,x:1200,y:360,name:'加工接近'},
      {id:4,x:1200,y:2120,name:'原料接近'}, {id:5,x:1200,y:1200,name:'中心路口'},
      {id:6,x:360,y:1200,name:'暂存接近'}, {id:7,x:320,y:2120,name:'左上路口'},
      {id:8,x:320,y:340,name:'左下路口'}
    ];
    return {schema:'27gongxun.scene.v1',zone:1,mode:'mission',target:3,
      robot:{length:290,width:270,margin:0,yaw:-90}, obstacles:[],
      map:{version:MAP_VERSION,size:2400,nodes,
        edges:ROAD_PAIRS.map(([a,b],i)=>({id:i+1,a,b,points:[{x:nodes[a].x,y:nodes[a].y},{x:nodes[b].x,y:nodes[b].y}]})),
        forbidden:[
          {x:550,y:550,w:450,h:450,name:'黄色禁行区'}, {x:1400,y:550,w:450,h:450,name:'黄色禁行区'},
          {x:550,y:1400,w:450,h:450,name:'黄色禁行区'}, {x:1400,y:1400,w:450,h:450,name:'黄色禁行区'},
          ...stationAreas()
        ]}
    };
  }
  function upgradeCornerAccess(map) {
    if(!Array.isArray(map.nodes)||!Array.isArray(map.edges))return false;
    const node=map.nodes[8],from3=map.nodes[3],from6=map.nodes[6];
    if(!node||node.id!==8||node.x!==300||node.y!==350||!from3||from3.x!==1200||from3.y!==370||!from6||from6.x!==400||from6.y!==1200)return false;
    const connected=map.edges.filter(e=>e&&(e.a===8||e.b===8));
    if(connected.length!==2)return false;
    const matches=(id,a)=>connected.some(e=>e.id===id&&e.a===a&&e.b===8&&Array.isArray(e.points)&&e.points.length===2&&
      e.points[0]&&e.points[0].x===map.nodes[a].x&&e.points[0].y===map.nodes[a].y&&
      e.points[1]&&e.points[1].x===300&&e.points[1].y===350);
    if(!matches(10,3)||!matches(12,6))return false;
    node.x=400;node.y=370;
    for(const edge of connected)edge.points[1]={x:400,y:370};
    return true;
  }

  function isPreviousRoadNetwork(map) {
    const nodes=PREVIOUS_NODES[map.version];
    if(!Array.isArray(nodes)||!Array.isArray(map.nodes)||map.nodes.length!==nodes.length||
       !Array.isArray(map.edges)||map.edges.length!==ROAD_PAIRS.length)return false;
    return nodes.every((point,i)=>atPoint(map.nodes[i],point)&&map.nodes[i].id===i)&&
      ROAD_PAIRS.every(([a,b],i)=>{
        const edge=map.edges[i];
        return edge&&edge.id===i+1&&edge.a===a&&edge.b===b&&Array.isArray(edge.points)&&edge.points.length===2&&
          atPoint(edge.points[0],nodes[a])&&atPoint(edge.points[1],nodes[b]);
      });
  }

  function upgradeScene(input) {
    const scene=clone(input),map=scene&&scene.map;
    if(!map)return scene;
    if(map.version==='reference-2027-v1'){
      if(!upgradeCornerAccess(map))return scene;
      map.version='reference-2027-v2';
    }
    if(map.version==='reference-2027-v2'&&Array.isArray(map.forbidden)){
      const left=map.forbidden.findIndex(a=>a&&a.x===0&&a.y===0&&a.w===150&&a.h===2400&&a.name==='左侧工位带（保守参考）');
      const bottom=map.forbidden.findIndex(a=>a&&a.x===150&&a.y===0&&a.w===1340&&a.h===150&&a.name==='下侧工位带（保守参考）');
      if(left>=0&&bottom>=0){
        const [storage,processing]=stationAreas();
        map.forbidden[left]=storage;
        map.forbidden[bottom]=processing;
        map.version='reference-2027-v3';
      }
    }

    if(isPreviousRoadNetwork(map)){
      const next=defaultScene().map;
      for(let i=0;i<map.nodes.length;i++){
        map.nodes[i].x=next.nodes[i].x;
        map.nodes[i].y=next.nodes[i].y;
      }
      for(let i=0;i<map.edges.length;i++)map.edges[i].points=next.edges[i].points;
      map.version=MAP_VERSION;
    }
    return scene;
  }
  function finite(value,lo,hi,label) {
    if(typeof value!=='number'||!Number.isFinite(value)||value<lo||value>hi) throw new Error(label+'超出范围');
    return value;
  }
  function integer(value,lo,hi,label) {
    finite(value,lo,hi,label); if(!Number.isInteger(value)) throw new Error(label+'必须是整数'); return value;
  }
  function label(value) {
    if(typeof value!=='string'||!value.trim()||value.length>48) throw new Error('名称须为1～48个字符');
    return value;
  }
  function validate(input) {
    if(!input||input.schema!=='27gongxun.scene.v1') throw new Error('场景格式或版本不支持');
    const m=input.map,r=input.robot;
    if(!m||!r) throw new Error('缺少地图或车身参数');
    if(m.size!==2400) throw new Error('当前版本只支持2400 mm场地');
    if(!Array.isArray(m.nodes)||m.nodes.length!==9) throw new Error('当前任务要求9个节点');
    const nodes=m.nodes.map((n,i)=>{
      if(!n||n.id!==i) throw new Error('节点编号必须按0～8排列');
      return {id:i,x:finite(n.x,0,2400,'节点X'),y:finite(n.y,0,2400,'节点Y'),name:label(n.name)};
    });
    if(!Array.isArray(m.edges)||!m.edges.length||m.edges.length>32) throw new Error('道路数量须为1～32');
    const edgeIds=new Set();
    const edges=m.edges.map(e=>{
      if(!e) throw new Error('道路无效');
      const id=integer(e.id,1,99,'道路编号'),a=integer(e.a,0,8,'道路起点'),b=integer(e.b,0,8,'道路终点');
      if(edgeIds.has(id)||a===b) throw new Error('道路编号重复或起终点相同');
      edgeIds.add(id);
      if(!Array.isArray(e.points)||e.points.length<2||e.points.length>8) throw new Error('道路轨迹点须为2～8个');
      const points=e.points.map(p=>({x:finite(p.x,0,2400,'轨迹X'),y:finite(p.y,0,2400,'轨迹Y')}));
      if(distance(points[0],nodes[a])>EPS||distance(points[points.length-1],nodes[b])>EPS) throw new Error('道路轨迹端点与节点不一致');
      for(let j=1;j<points.length;j++) if(distance(points[j-1],points[j])<EPS) throw new Error('道路含重复轨迹点');
      return {id,a,b,points};
    });
    if(!Array.isArray(m.forbidden)||m.forbidden.length>16) throw new Error('禁行区域最多16个');
    const forbidden=m.forbidden.map(f=>{
      const x=finite(f.x,0,2400,'禁行区X'),y=finite(f.y,0,2400,'禁行区Y');
      return {x,y,w:finite(f.w,1,2400-x,'禁行区宽'),h:finite(f.h,1,2400-y,'禁行区高'),name:label(f.name)};
    });
    if(!Array.isArray(input.obstacles)||input.obstacles.length>64) throw new Error('障碍物最多64个');
    const ids=new Set();
    const obstacles=input.obstacles.map(o=>{
      const id=integer(o.id,1,999999,'障碍编号'),radius=finite(o.r,5,200,'障碍半径');
      if(ids.has(id)) throw new Error('障碍编号重复'); ids.add(id);
      return {id,x:finite(o.x,radius,2400-radius,'障碍X'),y:finite(o.y,radius,2400-radius,'障碍Y'),r:radius};
    });
    if(!['mission','single'].includes(input.mode)) throw new Error('规划模式无效');
    return {schema:input.schema,zone:integer(input.zone,1,2,'起始区'),mode:input.mode,
      target:integer(input.target,0,8,'目标节点'),
      robot:{length:finite(r.length,100,500,'车身长'),width:finite(r.width,100,500,'车身宽'),
        margin:finite(r.margin,0,100,'余量'),yaw:finite(r.yaw,-180,180,'固定航向')},
      obstacles,map:{version:label(m.version),size:2400,nodes,edges,forbidden}};
  }
  function distance(a,b) {return Math.hypot(a.x-b.x,a.y-b.y);}
  function cross(a,b,c) {return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
  function hull(points) {
    const sorted=points.slice().sort((a,b)=>a.x-b.x||a.y-b.y);
    const lower=[],upper=[];
    for(const p of sorted) {while(lower.length>=2&&cross(lower[lower.length-2],lower[lower.length-1],p)<=EPS)lower.pop();lower.push(p);}
    for(let i=sorted.length-1;i>=0;i--) {const p=sorted[i];while(upper.length>=2&&cross(upper[upper.length-2],upper[upper.length-1],p)<=EPS)upper.pop();upper.push(p);}
    lower.pop();upper.pop();return lower.concat(upper);
  }
  function footprint(p,robot) {
    const rad=robot.yaw*Math.PI/180,c=Math.cos(rad),s=Math.sin(rad);
    const hx=robot.length/2+robot.margin,hy=robot.width/2+robot.margin;
    return [[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]].map(([x,y])=>({x:p.x+x*c-y*s,y:p.y+x*s+y*c}));
  }
  function swept(a,b,robot) {return hull(footprint(a,robot).concat(footprint(b,robot)));}
  function rectangle(rect) {return [{x:rect.x,y:rect.y},{x:rect.x+rect.w,y:rect.y},{x:rect.x+rect.w,y:rect.y+rect.h},{x:rect.x,y:rect.y+rect.h}];}
  function polygonsOverlap(a,b) {
    for(const poly of [a,b]) for(let i=0;i<poly.length;i++) {
      const p=poly[i],q=poly[(i+1)%poly.length],axis={x:-(q.y-p.y),y:q.x-p.x};
      const pa=a.map(v=>v.x*axis.x+v.y*axis.y),pb=b.map(v=>v.x*axis.x+v.y*axis.y);
      if(Math.max(...pa)<Math.min(...pb)-EPS||Math.max(...pb)<Math.min(...pa)-EPS)return false;
    }
    return true;
  }
  function pointSegmentDistance(p,a,b) {
    const dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
    const t=den?Math.max(0,Math.min(1,((p.x-a.x)*dx+(p.y-a.y)*dy)/den)):0;
    return Math.hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);
  }
  function circleOverlap(poly,o) {
    let inside=true;
    for(let i=0;i<poly.length;i++) {
      const a=poly[i],b=poly[(i+1)%poly.length];
      if(cross(a,b,o)<-EPS)inside=false;
      if(pointSegmentDistance(o,a,b)<=o.r+EPS)return true;
    }
    return inside;
  }
  function classify(scene) {
    return scene.map.edges.map(edge=>{
      const reasons=new Set();let length=0;const envelopes=[];
      for(let i=1;i<edge.points.length;i++) {
        const a=edge.points[i-1],b=edge.points[i],poly=swept(a,b,scene.robot);
        envelopes.push(poly);length+=distance(a,b);
        if(poly.some(p=>p.x<-EPS||p.y<-EPS||p.x>2400+EPS||p.y>2400+EPS))reasons.add('车身包络越出场界');
        scene.map.forbidden.forEach((f,j)=>{if(polygonsOverlap(poly,rectangle(f)))reasons.add('禁行区 '+(j+1)+'：'+f.name);});
        scene.obstacles.forEach(o=>{if(circleOverlap(poly,o))reasons.add('障碍 #'+o.id);});
      }
      return {...edge,length,blocked:reasons.size>0,reasons:[...reasons],envelopes};
    });
  }
  function astar(nodes,roads,start,goal) {
    const n=nodes.length,g=Array(n).fill(Infinity),f=Array(n).fill(Infinity),closed=Array(n).fill(false),parent=Array(n).fill(null);
    g[start]=0;f[start]=distance(nodes[start],nodes[goal]);
    for(let iteration=0;iteration<n;iteration++) {
      let u=-1;
      for(let i=0;i<n;i++) if(!closed[i]&&Number.isFinite(f[i])&&(u<0||f[i]<f[u]-EPS))u=i;
      if(u<0)break;
      if(u===goal) {
        const nodePath=[goal],edgePath=[],points=[];let current=goal;
        while(current!==start) {const p=parent[current];if(!p)return {ok:false,reason:'路径重建失败'};edgePath.unshift(p.signed);nodePath.unshift(p.from);current=p.from;}
        if(!edgePath.length)points.push({x:nodes[start].x,y:nodes[start].y});
        for(const signed of edgePath) {
          const road=roads.find(e=>e.id===Math.abs(signed)),part=signed>0?road.points:road.points.slice().reverse();
          points.push(...part.slice(points.length?1:0).map(p=>({...p})));
        }
        return {ok:true,nodes:nodePath,edges:edgePath,points,distance:g[goal]};
      }
      closed[u]=true;
      for(const edge of roads) {
        if(edge.blocked)continue;
        const v=edge.a===u?edge.b:edge.b===u?edge.a:-1;
        if(v<0||closed[v])continue;
        const cost=g[u]+edge.length;
        if(cost<g[v]-EPS){g[v]=cost;f[v]=cost+distance(nodes[v],nodes[goal]);parent[v]={from:u,signed:edge.a===u?edge.id:-edge.id};}
      }
    }
    return {ok:false,reason:'起点与目标之间无可通行道路',nodes:[],edges:[],points:[],distance:0};
  }
  function plan(input) {
    const scene=validate(input),roads=classify(scene),start=scene.zone===1?0:2;
    const chain=scene.mode==='mission'?[start,1,4,3,6,4,3,6,start]:[start,scene.target];
    const stages=[];
    for(let i=1;i<chain.length;i++) {
      const from=chain[i-1],to=chain[i];
      // A zero-length action still requires a geometrically valid footprint.
      const poly=footprint(scene.map.nodes[from],scene.robot);
      const invalidAtSame=from===to&&(poly.some(p=>p.x<0||p.y<0||p.x>2400||p.y>2400)||
        scene.obstacles.some(o=>circleOverlap(poly,o))||scene.map.forbidden.some(r=>polygonsOverlap(poly,rectangle(r))));
      const route=invalidAtSame?{ok:false,reason:'起终点车身包络被占用',nodes:[],edges:[],points:[],distance:0}:astar(scene.map.nodes,roads,from,to);
      stages.push({...route,index:i-1,from,to});
    }
    const ok=stages.every(s=>s.ok);
    return {scene,roads,stages,ok,total:stages.reduce((sum,s)=>sum+(s.ok?s.distance:0),0),
      blocked:roads.filter(e=>e.blocked).map(e=>e.id),failed:stages.filter(s=>!s.ok).map(s=>s.index)};
  }
  return {defaultScene,upgradeScene,validate,plan,classify,astar,footprint,swept,polygonsOverlap,circleOverlap,clone,distance};
});
