(function () {
  'use strict';
  const moved=window.MovedVisualizations;
  if(moved.redirect('polynomial_extensions'))return;
  const model=window.PolynomialExtensionsModel,$=id=>document.getElementById(id);
  const modes=model.modes.filter(mode=>moved.kept('polynomial_extensions',mode.id));
  let state=null,index=0,timer=null;
  for(const mode of modes){const option=document.createElement('option');option.value=mode.id;option.textContent=mode.title;$('mode').append(option);}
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
    drawCoefficients(step.rows);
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
  function drawCoefficients(rows){
    const box=$('forest');box.replaceChildren();
    const ns='http://www.w3.org/2000/svg',svg=document.createElementNS(ns,'svg');
    const values=rows.slice(0,16),width=Math.max(480,values.length*100);
    svg.setAttribute('viewBox',`0 0 ${width} 100`);svg.setAttribute('role','img');svg.setAttribute('aria-label','係数の添字と値');
    const el=(tag,attrs,text)=>{const e=document.createElementNS(ns,tag);for(const[k,v]of Object.entries(attrs))e.setAttribute(k,v);if(text!==undefined)e.textContent=text;svg.append(e);};
    values.forEach((row,i)=>{const x=i*100+4;el('rect',{x,y:8,width:92,height:78,rx:7,fill:i===values.length-1?'#ffe6a6':'#e3f0ff',stroke:'#7b9ab8'});el('text',{x:x+46,y:30,'text-anchor':'middle','font-size':12,fill:'#253e55'},row[0]);const text=String(row[1]);el('text',{x:x+46,y:60,'text-anchor':'middle','font-size':text.length>10?9:12,fill:'#163a5f'},text.length>13?text.slice(0,10)+'…':text);});box.append(svg);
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
  function fromHash(){if(moved.redirect('polynomial_extensions'))return;const id=location.hash.slice(1);$('mode').value=modes.some(x=>x.id===id)?id:modes[0].id;select();}
  window.addEventListener('hashchange',fromHash);fromHash();
})();
