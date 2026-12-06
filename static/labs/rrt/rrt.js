
(() => {
  const root = document.getElementById('two-link-rrt');
  const [arm, space] = root.querySelectorAll('canvas');
  const button = root.querySelector('button');
  const status = root.querySelector('[role=status]');
  const start = [-0.9, 0.15], goal = [0.9, 0.15], obstacle = [0.98, 0];
  const nodes = [{q:start,parent:-1}];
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
  let phase=0, nearest=0, timer=null;
  const detail=root.querySelector('#detail');
  const auto=root.querySelector('#auto');
  const phases=['随机采样','寻找最近节点','朝样本扩展','沿边检查碰撞','更新树并尝试连接'];
  const poseText=q=>'('+q.map(v=>v.toFixed(2)).join(', ')+') rad';
  function advance() {
    if(path.length) return;
    let explanation;
    if(phase===0) {
      step++;
      last={sample:bounds.map(limit=>(2*random()-1)*limit)};
      explanation='在两个关节的限位内独立均匀采样，得到 '+poseText(last.sample)+'。橙色叉号给出探索方向。';
    } else if(phase===1) {
      nearest=0;
      for(let i=1;i<nodes.length;i++) if(dist(nodes[i].q,last.sample)<dist(nodes[nearest].q,last.sample)) nearest=i;
      last.near=nodes[nearest].q;
      explanation='比较样本和树上各节点的欧氏距离，选中 '+poseText(last.near)+' 作为本轮扩展的起点。';
    } else if(phase===2) {
      last.next=mix(last.near,last.sample,Math.min(1,0.4/dist(last.near,last.sample)));
      explanation='从最近节点沿虚线向样本前进，最远走 0.4 rad，得到候选姿态 '+poseText(last.next)+'。';
    } else if(phase===3) {
      last.hit=blocked(last.near,last.next);
      explanation='沿这条边每隔最多 0.02 rad 检查一次两段连杆。'+(last.hit?'检测到碰撞，左图显示碰撞姿态。':'所有检查点均通过。');
    } else {
      if(last.hit) {
        explanation='这条边碰撞，舍弃候选节点，树保持原样。';
      } else {
        nodes.push({q:last.next,parent:nearest});
        explanation='将候选节点和父节点之间的连边加入树。';
        if(dist(last.next,goal)<=0.4) {
          if(!blocked(last.next,goal)) {
            path=[goal];
            for(let i=nodes.length-1;i>=0;i=nodes[i].parent) path.push(nodes[i].q);
            explanation+='最后一段也通过碰撞检查。沿父节点回溯得到绿色路径。';
          } else explanation+='已接近终点，但最后一段碰撞，继续搜索。';
        } else explanation+='当前节点离终点超过一个扩展步长，继续采样。';
      }
    }
    status.textContent='第 '+step+' 轮 · '+phases[phase]+' · '+nodes.length+' 个树节点';
    detail.textContent=explanation;
    phase=(phase+1)%5;
    button.textContent='下一步 · '+phases[phase];
    if(path.length) {button.disabled=true; stop(); auto.disabled=true;}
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
    stop(); seed=42; step=0; phase=0; last=null; path=[]; nodes.length=1;
    button.disabled=false; auto.disabled=false; button.textContent='下一步 · 随机采样';
    status.textContent='准备开始 · 树只有起点'; detail.textContent='点击下一步，抽取第一组关节角度。'; draw();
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
      red=color('red'), green=color('green'), orange=color('orange');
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
    const points=joints(pose).map(world), armColor=last?.hit?red:blue;
    line(w,points,armColor,5);
    points.forEach(p=>dot(w,p,4,ink));
    label(w,'姿态 ('+pose.map(v=>v.toFixed(2)).join(', ')+') rad',[12,281]);
    c.save(); c.globalAlpha=0.22; c.fillStyle=red;
    collisionCells.forEach(([x,y])=>c.fillRect(x-1.75,y-1.1,3.5,2.2)); c.restore();
    line(c,[[40,40],[40,260],[320,260]],muted);
    label(c,'q₁ (rad)',[250,283]); label(c,'q₂',[10,48]);
    label(c,'−1.6',[35,281],muted); label(c,'1.6',[300,281],muted);
    label(c,'2.5',[10,65],muted); label(c,'−2.5',[4,257],muted);
    nodes.forEach((node,i)=>{
      if(i) line(c,[nodes[node.parent].q,node.q].map(config),blue);
      dot(c,config(node.q),2,blue);
    });
    if(last) {
      if(last.near) line(c,[last.near,last.sample].map(config),muted,1,[4,4]);
      if(last.next) line(c,[last.near,last.next].map(config),last.hit?red:blue,3);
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
