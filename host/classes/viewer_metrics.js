//[1]: 실행 순서에 맞춘 성능 지표와 측정 단위
const startupSteps=[
  ['startup.options_and_modules','옵션·모듈 로딩'],['startup.discover','J20 장치 탐색'],
  ['startup.mode_setup','모드 설정'],['startup.mode_check','모드 확인'],
  ['startup.anchor_layout','앵커 배치 확인'],['startup.networks','신경망 로딩'],['logging.open','로그 열기']
];
const timingHeader=['단계','최소','평균','최대','건수'];
const endToEnd='blink.first_receive_to_fix';

function metric(value,unit,digits){
  return Number.isFinite(value)?(digits===undefined?value.toLocaleString():value.toFixed(digits))+unit:'—';
}

function metricTable(title,columns,rows,{wide=false,groups=null}={}){
  const section=document.createElement('section');
  section.className='metrics-group'+(wide?' metrics-wide':'');
  section.dataset.columns=JSON.stringify(columns);
  const heading=document.createElement('h3');
  heading.textContent=title;
  section.append(heading);
  const scrolling=document.createElement('div');
  scrolling.className='metrics-scroll';
  const table=document.createElement('table');
  table.setAttribute('aria-label',title);
  if(groups){
    table.className='metrics-traffic';
    for(const span of [1,...groups.map(()=>3)]){
      const columnGroup=document.createElement('colgroup');
      columnGroup.span=span;
      table.append(columnGroup);
    }
  }else if(columns===timingHeader)table.className='metrics-timing';
  const head=table.createTHead();

  function header(row,label,scope){
    const cell=document.createElement('th');
    cell.scope=scope;
    cell.textContent=label;
    row.append(cell);
    return cell;
  }
  if(groups){
    const groupRow=head.insertRow();
    header(groupRow,columns[0],'col').rowSpan=2;
    for(const name of groups)header(groupRow,name,'colgroup').colSpan=3;
  }
  const headers=head.insertRow();
  for(const label of (groups?columns.slice(1):columns))header(headers,label,'col');
  const body=table.createTBody();
  for(const [label,...values] of rows){
    const row=body.insertRow();
    if(label==='전체' || label==='Raspberry Pi')row.className='metrics-total';
    header(row,label,'row');
    for(const value of values)row.insertCell().textContent=value;
  }
  scrolling.append(table);
  section.append(scrolling);
  return section;
}

function timingValues(row){
  return ['min_ms','mean_ms','max_ms'].map(key=>metric(row?.[key],'ms',3)).concat(metric(row?.count,'건'));
}

function timingTable(title,steps,durations){
  return [title,timingHeader,steps.map(([key,label])=>[label,...timingValues(durations[key])])];
}

function updateMetricTables(details,tables){
  const content=details.querySelector('.metrics-content');
  let grid=content.firstElementChild;
  if(!grid?.classList.contains('metrics-grid')){
    grid=document.createElement('div');
    grid.className='metrics-grid';
    content.replaceChildren(grid);
  }
  for(const [index,[title,columns,rows,options,note]] of tables.entries()){
    let section=grid.children[index];
    const body=section?.querySelector('tbody');
    const sameRows=section?.firstElementChild.textContent===title && body?.rows.length===rows.length &&
      section.dataset.columns===JSON.stringify(columns) &&
      rows.every((row,i)=>body.rows[i].cells.length===row.length && body.rows[i].cells[0].textContent===row[0]);
    if(sameRows){
      rows.forEach((row,i)=>{
        for(let j=1;j<row.length;j++){
          const cell=body.rows[i].cells[j];
          if(cell.textContent!==row[j])cell.textContent=row[j];
        }
      });
    }else{
      const replacement=metricTable(title,columns,rows,options);
      if(section)section.replaceWith(replacement);
      else grid.append(replacement);
      section=replacement;
    }
    let footer=section.querySelector('.metrics-note');
    if(note!==undefined){
      if(!footer){
        footer=document.createElement('p');
        footer.className='metrics-note';
        section.append(footer);
      }
      if(footer.textContent!==note)footer.textContent=note;
    }else footer?.remove();
  }
  while(grid.children.length>tables.length)grid.lastElementChild.remove();
}

function setupSystemStatus(panel){
  // 그래프 요청 및 계측 설정과 독립적으로 보이는 동안만 1초마다 읽는다.
  panel.hidden=false;
  let pending=false, timer;
  async function poll(){
    clearTimeout(timer);
    if(pending || document.hidden || !metricVisible(panel))return;
    pending=true;
    try{
      const response=await fetch('/system',{cache:'no-store',signal:AbortSignal.timeout(3000)});
      if(!response.ok)throw new Error(response.status);
      const s=await response.json();
      const cpu=s.cpu_pct===null?'측정 중':metric(s.cpu_pct,'%',1);
      const temperature=s.cpu_temp_c===null?'미지원':metric(s.cpu_temp_c,' °C',1);
      const ram=s.ram_total>0 && Number.isFinite(s.ram_used)
        ?metric(s.ram_used/s.ram_total*100,'%',1)+' · '+(s.ram_used/2**30).toFixed(1)+' / '+(s.ram_total/2**30).toFixed(1)+' GiB'
        :'—';
      const roles=s.process_cpu_by_role;
      const roleRows=roles && ['usb','compute','output'].some(key=>Object.hasOwn(roles,key))
        ?[['USB·동기화 CPU',roles.usb],['계산 CPU',roles.compute],
           ...(Object.hasOwn(roles,'nn')?[['신경망 CPU',roles.nn]]:[]),['웹·로깅 CPU',roles.output]]
          .map(([label,value])=>[label,value===null?'측정 중':metric(value,'%',1)])
        :[];
      updateMetricTables(panel,[['시스템 · 1초 간격',['항목','사용량'],[
        ['CPU 부하',cpu],['CPU 온도',temperature],['시스템 RAM',ram],
        ['프로그램 전체 CPU',s.process_cpu_pct===null?'측정 중':metric(s.process_cpu_pct,'%',1)],
        ...roleRows,
        ['프로그램 전체 RAM',Number.isFinite(s.process_rss)?metric(s.process_rss/2**20,' MiB',1):'—']
      ],{wide:true},'프로세스 CPU는 코어 1개당 100%로 합산합니다. 아래는 최근 1.25초 동안 이 프로그램이 실행된 코어의 전체 사용률입니다.']]);
      const section=panel.querySelector('.metrics-group');
      let cores=section.querySelector('.cpu-cores');
      if(!cores){
        cores=document.createElement('div');
        cores.className='cpu-cores';
        cores.setAttribute('aria-label','논리 CPU 코어별 사용량');
        section.append(cores);
      }
      const values=Array.isArray(s.cpu_cores_pct)?s.cpu_cores_pct:[];
      const ids=Array.isArray(s.active_cpu_ids)?s.active_cpu_ids.filter(id=>Number.isInteger(id) && id>=0):[];
      cores.style.display=ids.length?'':'none';
      if(cores.children.length!==ids.length){
        cores.replaceChildren(...ids.map(()=>{
          const item=document.createElement('div');
          item.className='cpu-core';
          const label=document.createElement('span');
          const value=document.createElement('span');
          const bar=document.createElement('div');
          bar.className='cpu-core-bar';
          bar.append(document.createElement('div'));
          item.append(label,value,bar);
          return item;
        }));
      }
      ids.forEach((id,i)=>{
        const value=values[id];
        const item=cores.children[i];
        item.children[0].textContent='CPU'+id;
        item.children[1].textContent=metric(value,'%',1);
        item.children[2].firstElementChild.style.width=(Number.isFinite(value)?Math.max(0,Math.min(100,value)):0)+'%';
      });
    }catch{
      metricsMessage(panel,'호스트 상태를 확인할 수 없습니다. 다시 연결하는 중입니다.');
    }finally{
      pending=false;
      if(metricVisible(panel) && !document.hidden)timer=setTimeout(poll,1000);
    }
  }
  panel.closest('aside').addEventListener('columnopen',poll);
  hostMetrics.addEventListener('toggle',poll);
  panel.ontoggle=poll;
  document.addEventListener('visibilitychange',poll);
  poll();
}

function metricsMessage(details,message){
  const content=details.querySelector('.metrics-content');
  if(content.firstElementChild?.tagName==='P' && content.textContent===message)return;
  const p=document.createElement('p');
  p.textContent=message;
  content.replaceChildren(p);
}

function renderStartup(details,snapshot,anchors){
  const e=snapshot.elapsed_ms;
  const ms=value=>metric(value,'ms',3);
  const checkpoints=[['전체',ms(e.runtime_start),ms(e.first_report),ms(e.first_measurement),ms(e.first_fix)]];
  for(const name of anchors){
    checkpoints.push([name,'—',ms(e['first_report.'+name]),ms(e['first_measurement.'+name]),'—']);
  }
  updateMetricTables(details,[
    timingTable('준비 단계',startupSteps,snapshot.durations),
    ['첫 이벤트 · 프로그램 시작 기준',['범위','수신 시작','첫 수신','첫 측정','첫 좌표'],checkpoints]
  ]);
}

function renderRuntime(details,snapshot,anchors){
  const stages=snapshot.durations;
  const layerRows=prefix=>Object.keys(stages).filter(k=>k.startsWith(prefix))
    .map(k=>[k,k.slice(prefix.length).replace(/\.py$/,'')]);
  const groups=[
    ['수신 보고 처리',anchors.map(name=>['report.'+name,name])],
    ['동기화',[['synchronization.match','Sync 매칭'],['synchronization.clocks','시계 보정값 준비'],['synchronization.sensors','원본 센서·추론 매칭']]],
    ['분석 & 측위',[['positioning.prepare','거리 준비'],['positioning.solve','기본 좌표 계산'],
                  ['positioning.comparison','비교 좌표 계산']]],
    ['Solver 필터링',layerRows('solver.')],
    ['측위 결과 필터링',layerRows('post.')],
    ['필터 적용 좌표',[['positioning.filtered','거리 기반 재계산'],['positioning.chain','필터 전체 · 재계산 포함']]],
    ['IMU 필터링 · 앵커',layerRows('imu.anchor.layer.')],
    ['IMU 필터링 · 태그',layerRows('imu.tag.layer.')],
    ['IMU · 표본당',[['imu.anchor.filter','앵커 필터 전체'],['imu.anchor.speed','앵커 속력 추정'],
      ['imu.tag.filter','태그 필터 전체'],['imu.tag.speed','태그 속력 추정'],['imu.tag.zero','자동 영점 검사']]],
    ['후속 처리',[['postprocessing.process','UI 상태 계산']]],
    ['성능 분석',[['performance.observe_sample','성능 집계 갱신'],['performance.snapshot','성능 스냅샷']]],
    ['저장',[['logging.write_sample','로그 버퍼 쓰기'],['logging.flush','로그 버퍼 비우기']]]
  ];
  const networks=Object.entries(snapshot.networks??{});
  for(const [name] of networks){
    const labels={queue:'큐 대기',decode:'I/Q 복원',predict:'모델 추론',output:'출력 검증',total:'모델 전체'};
    const steps=layerRows('network.'+name+'.').map(([k,label])=>
      [k,labels[label]??label.replace(/^layer\.(\d+)\./,'전처리 $1 · ')]);
    groups.push(['CIR 신경망 · '+name,steps]);
  }
  const tables=groups.filter(([,steps])=>steps.length).map(([title,steps])=>timingTable(title,steps,stages));
  if(networks.length){
    tables.push(['신경망 처리 현황',['모델','대기·실행','완료','생략','실패'],
      networks.map(([name,v])=>[name+(v.enabled?'':' · 꺼짐'),
        ...['pending','completed','dropped','failed'].map(key=>metric(v[key],'건'))]),{},
      '한 계산 스레드가 각 표본에 모델을 순차 적용합니다. 생략 건수에는 이전 버전의 로그도 표시됩니다.']);
    for(const [name,v] of networks){
      tables.push(['추론 출력 · '+name,['항목','값'],[
        ['파라미터',metric(Number.isFinite(v.parameter_bytes)?v.parameter_bytes/1e6:null,' MB',2)],
        ['MAC · 앵커 · Blink',v.source||'—'],['출력 형식',v.outputs||'—'],['최근 오류',v.error||'—']
      ],{wide:true}]);
    }
  }
  const known=new Set([...startupSteps,...groups.flatMap(group=>group[1])].map(step=>step[0]));
  known.add(endToEnd);
  const custom=Object.keys(stages).filter(key=>!known.has(key)).map(key=>[key,key]);
  if(custom.length)tables.push(timingTable('추가 단계',custom,stages));
  const overall=stages[endToEnd];
  tables.push(['측위 지연',['구간','최근 1건','최소','평균','최대','건수'],
               [['첫 보고 수신 → 기본 좌표 완성',metric(overall?.last_ms,'ms',3),...timingValues(overall)]],
               {wide:true}]);
  updateMetricTables(details,tables);
}

//[2]: 모듈 시계로 계측한 시간과 누적 건수. 호스트의 J20 통계와 구분한다.
function renderModules(details,modules){
  const tags=Object.keys(modules).filter(name=>/^TAG[0-9]*$/.test(name)).sort((a,b)=>a.localeCompare(b,'en',{numeric:true}));
  const anchors=Object.keys(modules).filter(name=>name.startsWith('RX'));
  const tables=[];
  if(anchors.length){
    const stages=[['cir_us','CIR 읽기'],['ready_us','수신 재개'],['wait_us','IMU 처리'],
                  ['queued_us','USB 큐 적재'],['done_us','USB 완료']];
    for(const [index,stat] of ['평균','P99'].entries()){
      const rows=stages.map(([key,label])=>[label,...anchors.map(name=>metric(modules[name][key]?.[index],'\u00a0µs'))]);
      tables.push(['최근 1초 · '+stat,['단계',...anchors],rows,{},
        index===0?'수신 재개·USB 큐 적재·USB 완료는 수신 인터럽트 처리 시작부터 잰 누적 시간입니다.':undefined]);
    }
    const counts=[['records','계측'],['cir_captured','CIR 성공'],['cir_request','CIR 요청'],
                  ['queue_fail','큐 실패'],['drops','계측 누락']];
    tables.push(['앵커 누적',['항목',...anchors],
      counts.map(([key,label])=>[label,...anchors.map(name=>metric(modules[name][key],'건'))])]);
  }
  if(tags.length){
    const counts=[['records','계측'],['tx_failed','송신 실패'],['tx_late','시각 경과'],
                  ['tx_rejected','예약 거절'],['drops','계측 누락']];
    tables.push(['태그 누적',['항목',...tags],
      counts.map(([key,label])=>[label,...tags.map(name=>metric(modules[name][key],'건'))])]);
  }
  updateMetricTables(details,tables);
}

//[3]: Pi 수신은 앵커 송신 방향으로 표시
function renderCommunication(details,data){
  const speeds=values=>[1,0,2].map(index=>metric(values?.[index],'KB/s',3));
  const ports=Object.entries(data.ports);
  const values=ports.map(([name,port])=>['UWB '+name,...speeds(port.rx),...speeds(port.tx)]);
  values.unshift(['Raspberry Pi',...speeds(data.pi.tx),...speeds(data.pi.rx)]);
  const note=Object.keys(data.queues).length?
    'Blink 조합 대기 '+metric(data.queues.assembling??data.queues.blinks,'건')+' · 동기화 완료 버퍼 '+metric(data.queues.work??data.queues.fixes,'건'):undefined;
  const tables=[
    ['송수신 속도 · '+data.window_s+'초 이동 평균',
     ['장치','최소','최근 평균','최대','최소','최근 평균','최대'],values,{wide:true,groups:['송신','수신']}],
    ['수신 빈도 · 최근 '+data.window_s+'초',['앵커','CIR','Blink 보고','IMU 포함 Blink'],
     ports.map(([name,port])=>[name,...[0,1,2].map(index=>metric(port.reports?.[index],'건/s',1))]),{},
     '모든 태그의 보고를 합산합니다. IMU 포함 Blink는 표본 수가 아닌 보고 건수입니다.'],
    ['Pi 수신 버퍼',['앵커','J20 대기','J20 최대','줄 조립','조립 최대'],
     ports.map(([name,port])=>[name,...[0,1,2,3].map(index=>metric(port.buffers?.[index],'B'))]),{},note]
  ];
  const q=data.queues;
  if(q.work!=null){
    tables.push(['Blink 처리',['항목','건수'],[
      ['조합 대기','assembling'],['동기화 완료 버퍼','work'],['최대 대기','peak'],['BINLOG 쓰기 대기','writer'],
      ['좌표 완료','complete'],['자동 스킵','skipped'],['측위 미결합','unpaired'],['추론 누락으로 제외','rejected']
    ].map(([label,key])=>[label,metric(q[key],'건')]),{},'계산 중인 관측의 수신 후 경과 시간 '+metric(q.busy_ms,' ms')]);
  }
  const t=data.timing;
  if(t){
    const us=value=>metric(value,' µs',1);
    const ms=value=>metric(value/1000,' ms',2);
    const names=ports.map(([name])=>name);
    tables.push(['J20 읽기 · 직전 집계',['앵커','읽기','평균 간격','최대 간격'],
      names.map(name=>{
        const s=t.stages[name];
        return [name,metric(s?.read?.[0]??0,'회'),ms(s?.interval?.[1]),ms(s?.interval?.[2])];
      }),{},'집계 '+metric(t.span_s,'초',2)+' · 데이터가 들어온 읽기 시작 시각 기준, 수신 대기 포함']);
    if(t.buffers)tables.push(['J20 대기 · 직전 집계',['앵커','4,095B 이상','마지막 읽기 후'],
      names.map(name=>[name,metric(t.buffers[name]?.[1],'회'),metric(t.buffers[name]?.[2],' ms',1)]),
      {},'읽기 직전 대기량이 4,095B 이상이었던 횟수입니다.']);
    const steps=[['read','읽기'],['dispatch','청크 처리'],['lock_wait','잠금 대기'],['lock_hold','잠금 보유'],
                 ['position','측위 보고'],['cir','CIR'],['anchor_imu','앵커 IMU'],['tag_imu','태그 IMU']];
    for(const i of [1,2]){
      tables.push(['수신 처리 · '+(i===1?'평균':'최대'),['단계',...names],
        steps.map(([key,label])=>[label,...names.map(name=>us(t.stages[name]?.[key]?.[i]))]),{wide:true},
        i===1?'청크 처리에는 보고 해석과 동기화가 포함됩니다.':undefined]);
    }
    const host=[['synchronization.match','Sync 매칭'],['positioning.prepare','거리 계산'],
                ['positioning.solve','좌표 계산'],['positioning.chain','측위 필터'],
                ['blink.compute','Blink 계산 전체'],
                ['blink.receive_to_output','최초 수신 → 처리 종료']];
    tables.push(['동기화·측위 · 직전 집계',['단계','실행','평균'],
      host.map(([key,label])=>{
        const row=t.stages.host?.[key];
        return [label,metric(row?.[0]??0,'회'),us(row?.[1])];
      }),{},'Sync 대기 합계 '+metric(t.sync_pending,'건')+' · 개별 대기열 최대 '+metric(t.sync_peak,'건')]);
  }
  updateMetricTables(details,tables);
}
