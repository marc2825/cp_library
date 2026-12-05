(function () {
  'use strict';
  const model=window.FoundationStructuresModel,$=id=>document.getElementById(id);
  let state=null,index=0,timer=null;
  const moved=window.MovedVisualizations,kept=model.modes.filter(mode=>moved.kept('foundation_structures',mode.id));
  if(moved.redirect('foundation_structures'))return;
  for(const mode of kept){const option=document.createElement('option');option.value=mode.id;option.textContent=mode.title;$('mode').append(option);}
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
    $('diagram').replaceChildren();
    if(step.slots){
      const row=document.createElement('div');row.className='buckets';
      step.slots.forEach((slot,i)=>{
        const cell=document.createElement('div');cell.className='bucket'+(slot===false?' deleted':'')+(i===step.active?' active':'');
        const label=document.createElement('small');label.textContent=`slot ${i}`;cell.append(label);
        const text=document.createElement('span');text.textContent=slot===null?'空':slot===false?'削除済み':`${slot[0]}: ${slot[1]}`;cell.append(text);row.append(cell);
      });$('diagram').append(row);
    }
    if(step.arcs){
      const table=document.createElement('table'),head=document.createElement('tr');
      for(const name of ['arc','from','to','cost','edge ID','rev']){const th=document.createElement('th');th.textContent=name;head.append(th);}table.append(head);
      step.arcs.forEach((arc,i)=>{const tr=document.createElement('tr');for(const value of [i,...(arc||['—','—','—','—','—'])]){const td=document.createElement('td');td.textContent=String(value);tr.append(td);}table.append(tr);});$('diagram').append(table);
    }
    $('result').textContent=JSON.stringify(state.result,null,2);
    $('first').disabled=$('previous').disabled=index===0;$('next').disabled=$('finish').disabled=index===state.steps.length-1;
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
  function fromHash(){if(moved.redirect('foundation_structures'))return;const id=location.hash.slice(1);$('mode').value=kept.some(x=>x.id===id)?id:kept[0].id;select();}
  window.addEventListener('hashchange',fromHash);fromHash();
})();
