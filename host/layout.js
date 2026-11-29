/* Single-screen desktop layout. Moves existing controls; creates no device actions. */
(function(){
  'use strict';
  const $=id=>document.getElementById(id),controls=document.querySelector('.controls');
  const quick=document.createElement('div');quick.className='quick-controls';
  quick.append($('mode-state'),document.querySelector('.arm-row'));
  document.querySelector('.topbar').insertBefore(quick,document.querySelector('.connection'));
  const source=document.querySelector('.field-source');document.querySelector('.odom>.card-head').insertBefore(source,document.querySelector('.odom>.card-head>.card-actions'));
  const stageSelect=document.createElement('label');stageSelect.className='field-stage-label';stageSelect.innerHTML='显示路段<select id="field-stage-select" aria-label="当前显示任务段"></select>';
  for(const button of document.querySelectorAll('#field-stages button'))stageSelect.querySelector('select').append(new Option(button.textContent,button.dataset.fieldStage,false,button.getAttribute('aria-pressed')==='true'));
  $('field-plan').before(stageSelect);
  const summary=document.createElement('div');summary.className='field-task-summary';summary.innerHTML='<h3>离线任务路段</h3>';
  summary.append($('field-stages'));$('field-settings').prepend(summary);
  $('field-settings').append($('field-detail'));
  const sections=[...controls.children],motion=sections.slice(0,2),field=sections.find(s=>s.classList.contains('field-side'));
  const motors=document.querySelector('.diagnostics'),tuning=document.querySelector('.tune');
  const tabs=document.createElement('div');tabs.className='console-tabs';tabs.setAttribute('role','tablist');tabs.setAttribute('aria-label','调试面板');
  const definitions=[['control','底盘控制',motion],['field','场地调试',[field]],['motors','电机诊断',[motors]],['tuning','运动参数',[tuning]]];
  controls.prepend(tabs);
  function select(id,focus=false){
    for(const [key] of definitions){const active=key===id,b=$('tab-'+key);b.setAttribute('aria-selected',String(active));b.tabIndex=active?0:-1;$('panel-'+key).hidden=!active;}
    if(focus)$('tab-'+id).focus();
  }
  for(const [id,label,children] of definitions){
    const b=document.createElement('button');b.type='button';b.id='tab-'+id;b.setAttribute('role','tab');b.setAttribute('aria-controls','panel-'+id);b.textContent=label;tabs.append(b);
    const panel=document.createElement('div');panel.id='panel-'+id;panel.className='console-panel';panel.setAttribute('role','tabpanel');panel.setAttribute('aria-labelledby',b.id);panel.append(...children);controls.append(panel);
    b.addEventListener('click',()=>select(id));
    b.addEventListener('keydown',event=>{if(!['ArrowLeft','ArrowRight','Home','End'].includes(event.key))return;event.preventDefault();event.stopPropagation();let i=definitions.findIndex(d=>d[0]===id);i=event.key==='Home'?0:event.key==='End'?definitions.length-1:(i+(event.key==='ArrowRight'?1:-1)+definitions.length)%definitions.length;select(definitions[i][0],true);});
  }
  select('control');
  new ResizeObserver(entries=>{const height=entries[0].contentRect.height;if(height>0)$('field-map').style.setProperty('--field-label-size',Math.max(43,11*2700/height)+'px');}).observe($('field-map'));
})();
