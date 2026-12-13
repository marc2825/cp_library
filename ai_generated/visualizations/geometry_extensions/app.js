(function () {
  'use strict';
  const model=window.GeometryExtensionsModel,$=id=>document.getElementById(id);
  let state=null,index=0,timer=null;
  const moved=window.MovedVisualizations,kept=model.modes.filter(mode=>moved.kept('geometry_extensions',mode.id));
  if(moved.redirect('geometry_extensions'))return;
  // すべての図解を計算幾何の新しいページへ移した。移した先の一覧だけを出す
  if(!kept.length){
    const list=document.createElement('ul');list.id='moved-list';
    for(const mode of model.modes){
      const target=moved.target('geometry_extensions',mode.id);if(!target)continue;
      const item=document.createElement('li'),link=document.createElement('a');
      link.href=`../${target}/index.html#${encodeURIComponent(moved.renamed('geometry_extensions',mode.id))}`;link.textContent=mode.title;
      item.append(link,` → ${moved.NAMES[target]||target}`);list.append(item);
    }
    const notice=document.createElement('section');notice.className='controls';notice.id='moved-notice';
    const heading=document.createElement('h2');heading.textContent='図解を移した先';
    notice.append(heading,list);
    document.querySelector('.intro').textContent=`このページの図解 ${model.modes.length} 件は、分野ごとの新しい図解ページへ移しました。下の一覧から開けます。`;
    document.querySelector('.layout').replaceWith(notice);
    return;
  }
  for(const mode of kept){const option=document.createElement('option');option.value=mode.id;option.textContent=mode.title;$('mode').append(option);}
  function stop(){if(timer!==null)clearInterval(timer);timer=null;$('play').textContent='再生';}
  function render(){
    if(!state)return;
    const step=state.steps[index];$('step-count').textContent=`${index+1} / ${state.steps.length}`;
    $('progress').max=state.steps.length-1;$('progress').value=index;
    $('step-title').textContent=step.title;$('detail').textContent=step.detail;$('values').replaceChildren();
    for(const value of (step.values||[])){
      const card=document.createElement('div'),label=document.createElement('span'),number=document.createElement('span');
      card.className='value-card';label.className='value-label';number.className='value-number';
      label.textContent=value.label;number.textContent=value.value;card.append(label,number);$('values').append(card);
    }
    drawState(step);
    $('diagram').replaceChildren();
    if(step.columns.length){
      const table=document.createElement('table'),head=document.createElement('tr');
      for(const value of step.columns){const cell=document.createElement('th');cell.textContent=String(value);head.append(cell);}table.append(head);
      for(const row of step.rows){const tr=document.createElement('tr');for(const value of row){const cell=document.createElement('td');cell.textContent=String(value);tr.append(cell);}table.append(tr);}
      $('diagram').append(table);
    }
    $('result').textContent=JSON.stringify(state.result,null,2);
    $('first').disabled=$('previous').disabled=index===0;$('next').disabled=$('finish').disabled=index===state.steps.length-1;
  }
  function drawState(step){
    const box=$('forest');box.replaceChildren();const scene=step.scene||{};
    const ns='http://www.w3.org/2000/svg',svg=document.createElementNS(ns,'svg');
    const W=Math.max(320,Math.min(780,box.clientWidth||640)),H=Math.min(480,Math.max(320,W*0.65)),pad=34;
    svg.setAttribute('viewBox',`0 0 ${W} ${H}`);svg.setAttribute('role','img');svg.setAttribute('aria-label','点・辺・領域と構成の途中');
    const p=[...(scene.points||[]),...(scene.polygons||[]).flat(),...(scene.segments||[]).flat()];
    for(const [x,y,r]of scene.circles||[])p.push([x-r,y-r],[x+r,y+r]);
    if(!p.length)p.push([-1,-1],[5,4]);let minX=Math.min(...p.map(p=>p[0])),maxX=Math.max(...p.map(p=>p[0])),minY=Math.min(...p.map(p=>p[1])),maxY=Math.max(...p.map(p=>p[1]));
    const scale=Math.min((W-2*pad)/Math.max(1,maxX-minX),(H-2*pad)/Math.max(1,maxY-minY));
    const cx=(minX+maxX)/2,cy=(minY+maxY)/2,X=x=>W/2+(x-cx)*scale,Y=y=>H/2-(y-cy)*scale;
    const el=(tag,attrs,text)=>{const e=document.createElementNS(ns,tag);for(const[k,v]of Object.entries(attrs))e.setAttribute(k,v);if(text!==undefined)e.textContent=text;svg.append(e);return e;};
    const grid=Math.pow(10,Math.floor(Math.log10(Math.max(1,maxX-minX,maxY-minY)/6)));
    for(let x=Math.ceil(minX/grid)*grid;x<=maxX+grid/2;x+=grid){el('line',{x1:X(x),y1:pad,x2:X(x),y2:H-pad,stroke:'#e5ece9','stroke-width':1});}
    for(let y=Math.ceil(minY/grid)*grid;y<=maxY+grid/2;y+=grid){el('line',{x1:pad,y1:Y(y),x2:W-pad,y2:Y(y),stroke:'#e5ece9','stroke-width':1});}
    if(minX<=0&&maxX>=0)el('line',{x1:X(0),y1:pad,x2:X(0),y2:H-pad,stroke:'#98aba6','stroke-width':1.3});
    if(minY<=0&&maxY>=0)el('line',{x1:pad,y1:Y(0),x2:W-pad,y2:Y(0),stroke:'#98aba6','stroke-width':1.3});
    const colors=['#168175','#a66c10','#3372a4','#986788','#627a34'];
    (scene.polygons||[]).forEach((poly,i)=>el(poly.length>=3?'polygon':'polyline',{points:poly.map(([x,y])=>`${X(x)},${Y(y)}`).join(' '),fill:poly.length>=3?colors[i%colors.length]:'none','fill-opacity':0.13,stroke:colors[i%colors.length],'stroke-width':2}));
    (scene.circles||[]).forEach(([x,y,r],i)=>el('circle',{cx:X(x),cy:Y(y),r:Math.max(1,r*scale),fill:colors[i%colors.length],'fill-opacity':0.08,stroke:colors[i%colors.length],'stroke-width':2}));
    for(const arc of scene.arcs||[]){const [x,y,r]=arc.circle,poly=[];const count=Math.max(2,Math.ceil((arc.right-arc.left)*20));for(let i=0;i<=count;i++){const t=arc.left+(arc.right-arc.left)*i/count;poly.push([X(x+r*Math.cos(t)),Y(y+r*Math.sin(t))]);}el('polyline',{points:poly.map(p=>p.join(',')).join(' '),fill:'none',stroke:'#c5780a','stroke-width':5});}
    for(const [a,b]of scene.segments||[])el('line',{x1:X(a[0]),y1:Y(a[1]),x2:X(b[0]),y2:Y(b[1]),stroke:'#ad6a13','stroke-width':2.5});
    (scene.points||[]).forEach(([x,y],i)=>{el('circle',{cx:X(x),cy:Y(y),r:3.5,fill:'#163f49'});if((scene.points||[]).length<=32)el('text',{x:X(x)+6,y:Y(y)-7,'font-size':12,fill:'#163f49'},i);});
    el('text',{x:12,y:H-8,'font-size':11,fill:'#597570'},`x: ${Number(minX.toPrecision(3))} … ${Number(maxX.toPrecision(3))} / y: ${Number(minY.toPrecision(3))} … ${Number(maxY.toPrecision(3))}`);box.append(svg);
  }
  function run(){stop();try{state=model.trace($('mode').value,JSON.parse($('input').value));index=0;$('input-error').textContent='';render();}
    catch(error){$('input-error').textContent=error.message;}}
  function select(){
    stop();const selected=model.modes.find(x=>x.id===$('mode').value);
    $('title').textContent=selected.title;$('doc-link').href=`../../docs/${selected.doc}`;
    $('input').value=JSON.stringify(selected.sample,null,2);run();
  }
  $('mode').addEventListener('change',()=>{history.replaceState(null,'',`#${$('mode').value}`);select();});
  $('run').addEventListener('click',run);$('sample').addEventListener('click',select);
  for(const [id,move] of [['first',()=>0],['previous',()=>Math.max(0,index-1)],['next',()=>Math.min(state.steps.length-1,index+1)],['finish',()=>state.steps.length-1]]){
    $(id).addEventListener('click',()=>{stop();if(state){index=move();render();}});
  }
  $('play').addEventListener('click',()=>{
    if(timer!==null){stop();return;}if(!state)return;
    if(index===state.steps.length-1)index=0;render();$('play').textContent='停止';
    timer=setInterval(()=>{index=Math.min(index+1,state.steps.length-1);render();if(index===state.steps.length-1)stop();},650);
  });
  function fromHash(){if(moved.redirect('geometry_extensions'))return;const id=location.hash.slice(1);$('mode').value=kept.some(x=>x.id===id)?id:kept[0].id;select();}
  window.addEventListener('hashchange',fromHash);window.addEventListener('resize',()=>{if(state)drawState(state.steps[index]);});fromHash();
})();
