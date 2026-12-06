(function () {
  'use strict';
  const model=window.NumberTheoryExtensionsModel,$=id=>document.getElementById(id);
  // 分野ごとの新しいページへ移したモードは選択肢から外し、古い URL は移した先へ転送する（../assets/moved.js）
  const moved=window.MovedVisualizations;
  if(moved.redirect('number_theory_extensions'))return;
  // すべての図解を分野ごとの新しいページへ移した。移した先の一覧だけを出す
  const all=model.modes.map(mode=>[mode.id,mode.title]);
  if(!all.some(([key])=>moved.kept('number_theory_extensions',key))){
    const list=document.createElement('ul');list.id='moved-list';
    for(const [key,title] of all){
      const target=moved.target('number_theory_extensions',key);if(!target)continue;
      const item=document.createElement('li'),link=document.createElement('a');
      link.href=`../${target}/index.html#${encodeURIComponent(moved.renamed('number_theory_extensions',key))}`;link.textContent=title;
      item.append(link,` → ${moved.NAMES[target]||target}`);list.append(item);
    }
    const notice=document.createElement('section');notice.className='controls';notice.id='moved-notice';
    const heading=document.createElement('h2');heading.textContent='図解を移した先';
    notice.append(heading,list);
    document.querySelector('.intro').textContent=`このページの図解 ${all.length} 件は、分野ごとの新しい図解ページへ移しました。下の一覧から開けます。`;
    document.querySelector('.layout').replaceWith(notice);
    return;
  }
  const keptModes=model.modes.filter(mode=>moved.kept('number_theory_extensions',mode.id));
  let state=null,index=0,timer=null;
  for(const mode of keptModes){const option=document.createElement('option');option.value=mode.id;option.textContent=mode.title;$('mode').append(option);}
  function stop(){if(timer!==null)clearInterval(timer);timer=null;$('play').textContent='再生';}
  function render(){
    if(!state)return;
    const step=state.steps[index];$('step-count').textContent=`${index+1} / ${state.steps.length}`;
    $('progress').max=state.steps.length-1;$('progress').value=index;
    $('step-title').textContent=step.title;$('detail').textContent=step.detail;$('values').replaceChildren();
    for(const value of step.values){
      const card=document.createElement('div'),label=document.createElement('span'),number=document.createElement('span');
      card.className='value-card';label.className='value-label';number.className='value-number';
      label.textContent=value.label;number.textContent=value.value;card.append(label,number);$('values').append(card);
    }
    if(step.plot)drawPlot(step.plot);else drawGraph(step.state);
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
  function drawPlot(points){
    const box=$('forest');box.replaceChildren();
    const ns='http://www.w3.org/2000/svg',svg=document.createElementNS(ns,'svg');
    svg.setAttribute('viewBox','0 0 560 300');svg.setAttribute('role','img');svg.setAttribute('aria-label','整数点とその値');
    const low=Math.min(...points.map(p=>p[1])),high=Math.max(...points.map(p=>p[1]));
    const x=v=>45+(v-points[0][0])*480/(points.at(-1)[0]-points[0][0]||1),y=v=>250-(v-low)*210/(high-low||1);
    const element=(tag,attrs,text)=>{const e=document.createElementNS(ns,tag);for(const [k,v]of Object.entries(attrs))e.setAttribute(k,v);if(text!==undefined)e.textContent=text;svg.append(e);return e;};
    element('line',{x1:45,y1:250,x2:525,y2:250,stroke:'#aebdce'});
    element('polyline',{points:points.map(p=>`${x(p[0])},${y(p[1])}`).join(' '),fill:'none',stroke:'#276ab0','stroke-width':3});
    for(const p of points)element('circle',{cx:x(p[0]),cy:y(p[1]),r:2.5,fill:'#276ab0'});
    element('text',{x:45,y:280,'text-anchor':'middle',fill:'#253e55'},points[0][0]);element('text',{x:525,y:280,'text-anchor':'middle',fill:'#253e55'},points.at(-1)[0]);
    element('text',{x:15,y:35,fill:'#253e55'},high);element('text',{x:15,y:250,fill:'#253e55'},low);box.append(svg);
  }
  function drawGraph(){ $('forest').replaceChildren(); }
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
  function fromHash(){if(moved.redirect('number_theory_extensions'))return;const id=location.hash.slice(1);$('mode').value=keptModes.some(x=>x.id===id)?id:keptModes[0].id;select();}
  window.addEventListener('hashchange',fromHash);fromHash();
})();
