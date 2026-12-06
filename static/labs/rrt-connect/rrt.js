
(() => {
  const root = document.getElementById('two-link-rrt');
  const [arm, space] = root.querySelectorAll('canvas');
  const button = root.querySelector('button');
  const status = root.querySelector('[role=status]');
  const start = [-0.9, 0.15], goal = [0.9, 0.15], obstacle = [0.98, 0];
  const trees = [[{q:start,parent:-1}], [{q:goal,parent:-1}]];
  const bounds = [1.6, 2.5];
  const dist = (a,b) => Math.hypot(a[0]-b[0],a[1]-b[1]);
  const mix = (a,b,t) => a.map((x,i)=>x+(b[i]-x)*t);
  function joints([a,b]) {
    const elbow = [0.75*Math.cos(a),0.75*Math.sin(a)];
    return [[0,0],elbow,[elbow[0]+0.65*Math.cos(a+b),elbow[1]+0.65*Math.sin(a+b)]];
  }
  function collides(q) {
    const p = joints(q);
    return p.slice(1).some((b,i) => {
      const a = p[i], dx=b[0]-a[0], dy=b[1]-a[1];
      const t=Math.max(0,Math.min(1,((obstacle[0]-a[0])*dx+(obstacle[1]-a[1])*dy)/(dx*dx+dy*dy)));
      return dist(mix(a,b,t),obstacle)<=0.16;
    });
  }
  function blocked(a,b) {
    const count=Math.max(1,Math.ceil(dist(a,b)/0.02));
    for(let i=1;i<=count;i++) {
      const q=mix(a,b,i/count);
      if(collides(q)) return q;
    }
    return null;
  }
  let seed=42, step=0, last=null, path=[];
  function random() {
    seed=(Math.imul(seed,1664525)+1013904223)>>>0;
    return seed/4294967296;
  }
  let phase=0, active=0, target=null, parent=0, timer=null;
  const detail=root.querySelector('#detail');
  const auto=root.querySelector('#auto');
  const names=['起点树','终点树'];
  const phases=['随机采样','扩展当前树','寻找连接起点','尝试连接一步','交换两棵树'];
  const poseText=q=>'('+q.map(v=>v.toFixed(2)).join(', ')+') rad';
  function nearest(tree,q) {
    return tree.reduce((best,node,i)=>dist(node.q,q)<dist(tree[best].q,q)?i:best,0);
  }
  function extension(tree,index,q) {
    const near=tree[index].q;
    const distance=dist(near,q);
    const reached=distance<=0.4;
    const next=reached?q:mix(near,q,0.4/distance);
    const hit=blocked(near,next);
    if(!hit && distance>0) tree.push({q:next,parent:index});
    return {near,next,hit,reached,index:!hit&&distance>0?tree.length-1:index};
  }
  function backtrack(tree,index) {
    const result=[];
    for(let i=index;i>=0;i=tree[i].parent) result.push(tree[i].q);
    return result;
  }
  function advance() {
    if(path.length) return;
    const current=trees[active], other=trees[1-active];
    const label=phases[phase];
    let explanation, nextPhase;
    if(phase===0) {
      step++;
      last={sample:bounds.map(limit=>(2*random()-1)*limit),tree:active};
      explanation=names[active]+'在关节限位内抽取 '+poseText(last.sample)+'，橙色叉号表示本轮样本。';
      nextPhase=1;
    } else if(phase===1) {
      const edge=extension(current,nearest(current,last.sample),last.sample);
      Object.assign(last,edge,{aim:last.sample});
      target=edge.next;
      explanation='从'+names[active]+'最近的节点 '+poseText(edge.near)+' 朝样本迈一步，最多 0.4 rad。'+(edge.hit?'沿途碰撞，舍弃这条边。':'检查通过，新节点为 '+poseText(target)+'。');
      nextPhase=edge.hit?4:2;
    } else if(phase===2) {
      parent=nearest(other,target);
      last={sample:last.sample,tree:1-active,near:other[parent].q,aim:target};
      explanation=names[1-active]+'找到离新节点最近的姿态 '+poseText(last.near)+'。它将一直朝 '+poseText(target)+' 前进，本轮无需再随机采样。';
      nextPhase=3;
    } else if(phase===3) {
      const edge=extension(other,parent,target);
      Object.assign(last,edge);
      parent=edge.index;
      if(edge.hit) {
        explanation='连接这一步时碰到障碍。另一棵树保留此前通过检查的所有连边。';
        nextPhase=4;
      } else if(edge.reached) {
        const fromActive=backtrack(current,nearest(current,target));
        const fromOther=backtrack(other,parent);
        const [fromStart,fromGoal]=active===0?[fromActive,fromOther]:[fromOther,fromActive];
        path=fromStart.reverse().concat(fromGoal.slice(1));
        explanation='两棵树在 '+poseText(target)+' 相遇。沿两侧父节点回溯并拼接，绿色线就是起点到终点的路径。';
      } else {
        explanation='连接这一步通过了碰撞检查，已加入'+names[1-active]+'。下一步继续朝同一目标走。';
        nextPhase=3;
      }
    } else {
      active=1-active;
      last=null;
      explanation='下一轮由'+names[active]+'负责随机采样和扩展，另一棵树负责尝试连接。';
      nextPhase=0;
    }
    status.textContent='第 '+step+' 轮 · '+label+' · 起点树 '+trees[0].length+' / 终点树 '+trees[1].length;
    detail.textContent=explanation;
    if(path.length) {button.textContent='已找到路径'; button.disabled=true; stop(); auto.disabled=true;}
    else {phase=nextPhase; button.textContent='下一步 · '+phases[phase];}
    draw();
  }
  function stop() {
    clearInterval(timer); timer=null; auto.textContent='自动播放';
  }
  auto.addEventListener('click',()=>{
    if(timer!==null) stop();
    else {auto.textContent='暂停'; timer=setInterval(advance,180); advance();}
  });
  root.querySelector('#reset').addEventListener('click',()=>{
    stop(); seed=42; step=0; phase=0; last=null; path=[]; active=0; trees.forEach(tree=>tree.length=1);
    button.disabled=false; auto.disabled=false; button.textContent='下一步 · 随机采样';
    status.textContent='准备开始 · 两棵树各有一个根节点'; detail.textContent='点击下一步，抽取第一组关节角度。'; draw();
  });
  const config = ([a,b])=>[40+(a+1.6)*280/3.2,260-(b+2.5)*220/5];
  const world = ([x,y])=>[67+100*x,145-100*y];
  const collisionCells=[];
  for(let a=-1.58;a<1.6;a+=0.04) for(let b=-2.475;b<2.5;b+=0.05) {
    if(collides([a,b])) collisionCells.push(config([a,b]));
  }
  function draw() {
    const style=getComputedStyle(root);
    const color=name=>style.getPropertyValue('--'+name).trim()||'currentColor';
    const ink=color('foreground'), muted=color('muted-foreground'), blue=color('blue'),
      red=color('red'), green=color('green'), orange=color('orange'), purple=color('purple');
    const colors=[blue,purple];
    function line(c,points,stroke,width=1,dash=[]) {
      c.beginPath(); c.setLineDash(dash); c.strokeStyle=stroke; c.lineWidth=width;
      points.forEach(([x,y],i)=>i?c.lineTo(x,y):c.moveTo(x,y));
      c.stroke(); c.setLineDash([]);
    }
    function dot(c,[x,y],r,fill) {
      c.beginPath(); c.fillStyle=fill; c.arc(x,y,r,0,Math.PI*2); c.fill();
    }
    function label(c,value,[x,y],fill=ink) {
      c.fillStyle=fill; c.font='14px system-ui'; c.fillText(value,x,y);
    }
    const w=arm.getContext('2d'), c=space.getContext('2d');
    for(const view of [w,c]) view.clearRect(0,0,340,300);
    label(w,'工作空间',[12,22]); label(c,'关节角空间',[40,22]);
    line(w,[[14,145],[324,145]],muted); line(w,[[67,33],[67,254]],muted);
    const [ox,oy]=world(obstacle);
    w.beginPath(); w.fillStyle=red; w.ellipse(ox,oy,16,16,0,0,Math.PI*2); w.fill();
    label(w,'障碍物',[ox-20,oy+33],red);
    const pose=path.length?goal:last?(last.hit||last.next||last.near||start):start;
    const points=joints(pose).map(world), armColor=last?.hit?red:colors[last?.tree??0];
    line(w,points,armColor,5);
    points.forEach(p=>dot(w,p,4,ink));
    label(w,'姿态 ('+pose.map(v=>v.toFixed(2)).join(', ')+') rad',[12,281]);
    c.save(); c.globalAlpha=0.22; c.fillStyle=red;
    collisionCells.forEach(([x,y])=>c.fillRect(x-1.75,y-1.1,3.5,2.2)); c.restore();
    line(c,[[40,40],[40,260],[320,260]],muted);
    label(c,'q₁ (rad)',[250,283]); label(c,'q₂',[10,48]);
    label(c,'−1.6',[35,281],muted); label(c,'1.6',[300,281],muted);
    label(c,'2.5',[10,65],muted); label(c,'−2.5',[4,257],muted);
    trees.forEach((tree,t)=>tree.forEach((node,i)=>{
      if(i) line(c,[tree[node.parent].q,node.q].map(config),colors[t]);
      dot(c,config(node.q),2,colors[t]);
    }));
    if(last) {
      if(last.near) line(c,[last.near,last.aim].map(config),muted,1,[4,4]);
      if(last.next) line(c,[last.near,last.next].map(config),last.hit?red:colors[last.tree],3);
      const [x,y]=config(last.sample);
      line(c,[[x-4,y-4],[x+4,y+4]],orange,2);
      line(c,[[x-4,y+4],[x+4,y-4]],orange,2);
      if(last.hit) dot(c,config(last.hit),4,red);
    }
    if(path.length) line(c,path.map(config),green,3);
    for(const [pose,name] of [[start,'起点'],[goal,'终点']]) {
      const [x,y]=config(pose); dot(c,[x,y],4,ink); label(c,name,[x+6,y-7]);
    }
  }
  button.addEventListener('click',advance);

  draw();
})();
