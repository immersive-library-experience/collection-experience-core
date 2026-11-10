namespace CollectionKit.Lidar

open System
open System.IO
open System.Net
open System.Text
open System.Text.Json
open System.Threading

/// What the pipeline saw in one scan, for the live view
type ViewFrame =
    { Seq: int64
      RateHz: float
      Nodes: int
      /// x, y pairs (plane mm) of every return inside the view window
      Points: float32[]
      Foreground: PlanePoint[]
      Blobs: Blob list
      Large: Blob list
      /// groups of returns that are no pointer candidate, with the reason
      Rejected: (Blob * Reject) list
      /// returns taken for reflections: behind a nearer object
      Shadowed: PlanePoint[]
      /// returns left out by the mask kept from the last calibration: known to return by themselves
      Masked: PlanePoint[]
      Tracks: Tracker.Track list }

/// A page on http://localhost:<port>/ that draws what the lidar sees: for hanging and aligning the
/// sensor (where is "down", does the plane clear the mullions, is it parallel to the glass), for
/// setting the surfaces, and for watching pointers. Local only; it never blocks the scan loop.
type LiveView(port: int, getConfig: unit -> Config, status: unit -> SourceStatus, calibration: CalibrationController, saveCalibration: unit -> Result<string, string>, reference: ReferenceMonitor, trial: TrialController) =
    let listener = new HttpListener()
    let gate = obj ()
    let mutable frame: ViewFrame option = None
    let mutable alignment: AlignmentReport list = []
    // what POST /quit does: set by the program to its clean shutdown (scan stopped, motor at rest)
    let mutable quitHandler: unit -> unit = ignore
    let mutable referenceReport: ReferenceReport option = None
    let mutable stopping = false

    let page =
        """<!doctype html><html lang="nl"><head><meta charset="utf-8"><title>Lidar live</title>
<style>html,body{margin:0;height:100%;background:#14161a;color:#d9dde3;font:13px system-ui,sans-serif}
#bar{position:fixed;left:0;top:0;right:0;padding:8px 12px;background:#1d2026;display:flex;gap:16px;align-items:center;flex-wrap:wrap}
#bar b{color:#fff;font-weight:600}#align,#ref{padding:2px 8px}#align.bad,#ref.bad{background:#a32d2d;color:#fff}#align.ok,#ref.ok{color:#5dcaa5}button{font:inherit;background:#2b303a;color:#d9dde3;border:1px solid #3a4150;padding:3px 10px;cursor:pointer}
button.on{background:#d85a30;border-color:#d85a30;color:#fff}#hover{margin-left:auto;font-variant-numeric:tabular-nums;color:#9aa3b2}
canvas{display:block;width:100vw;height:100vh}</style></head><body>
<div id="bar"><b>Lidar live</b><span id="status">verbinden...</span>
<button id="fit" class="on">scherm</button><button id="wide">overzicht</button><a href="/calibrate" style="color:#9aa3b2">kalibreren</a><a href="/trial" style="color:#9aa3b2">bereikproef</a><span id="align"></span><span id="ref"></span><button id="cap" title="leg vast wat de lidar nu buiten het scherm ziet, als maat voor later">referentie vastleggen</button><span id="hover"></span></div>
<canvas id="c"></canvas><script>
const c=document.getElementById('c'),g=c.getContext('2d');let s=null,wide=false,mouse=null;
const fit=document.getElementById('fit'),wd=document.getElementById('wide');
fit.onclick=()=>{wide=false;fit.className='on';wd.className=''};wd.onclick=()=>{wide=true;wd.className='on';fit.className=''};
c.onmousemove=e=>{mouse=[e.clientX,e.clientY]};c.onmouseleave=()=>{mouse=null};
document.getElementById('cap').onclick=async()=>{if(!confirm('Hangt de sensor goed en is het scherm gekalibreerd? Dan wordt wat hij nu ziet de maat waartegen "verschoven" gemeten wordt.'))return;
 await fetch('/reference/capture',{method:'POST'})};
function view(){let b={x0:-3000,x1:3000,y0:-500,y1:4000};
 if(!wide&&s&&s.surfaces.length){b={x0:1e9,x1:-1e9,y0:1e9,y1:-1e9};
  for(const f of s.surfaces){b.x0=Math.min(b.x0,f.roi[0]);b.x1=Math.max(b.x1,f.roi[1]);b.y0=Math.min(b.y0,f.roi[2]);b.y1=Math.max(b.y1,f.roi[3])}
  const m=300;b.x0-=m;b.x1+=m;b.y0-=m;b.y1+=m}
 const top=44,w=c.width,h=c.height-top,k=Math.min(w/(b.x1-b.x0),h/(b.y1-b.y0));
 const ox=(w-(b.x1-b.x0)*k)/2,oy=top+(h-(b.y1-b.y0)*k)/2;
 return{k,X:x=>ox+(x-b.x0)*k,Y:y=>oy+(y-b.y0)*k,ix:px=>(px-ox)/k+b.x0,iy:py=>(py-oy)/k+b.y0,b}}
function draw(){c.width=innerWidth;c.height=innerHeight;g.clearRect(0,0,c.width,c.height);const v=view();
 g.lineWidth=1;g.strokeStyle='#23272f';g.fillStyle='#5b6473';g.font='11px system-ui';
 for(let x=Math.ceil(v.b.x0/500)*500;x<=v.b.x1;x+=500){g.beginPath();g.moveTo(v.X(x),v.Y(v.b.y0));g.lineTo(v.X(x),v.Y(v.b.y1));g.stroke();g.fillText(x,v.X(x)+3,c.height-6)}
 for(let y=Math.ceil(v.b.y0/500)*500;y<=v.b.y1;y+=500){g.beginPath();g.moveTo(v.X(v.b.x0),v.Y(y));g.lineTo(v.X(v.b.x1),v.Y(y));g.stroke();g.fillText(y,4,v.Y(y)-3)}
 if(!s){requestAnimationFrame(draw);return}
 g.strokeStyle='#1d9e75';g.lineWidth=1.5;g.fillStyle='#1d9e75';g.font='12px system-ui';
 for(const f of s.surfaces){g.strokeRect(v.X(f.roi[0]),v.Y(f.roi[2]),(f.roi[1]-f.roi[0])*v.k,(f.roi[3]-f.roi[2])*v.k);g.fillText(f.name,v.X(f.roi[0])+4,v.Y(f.roi[2])-5)}
 g.fillStyle='rgba(226,75,74,0.35)';for(const r of s.alignment){const h=r.cellMm*v.k;for(let i=0;i<r.cells.length;i+=2)g.fillRect(v.X(r.cells[i])-h/2,v.Y(r.cells[i+1])-h/2,h,h)}
 g.fillStyle='rgba(93,202,165,0.55)';const rp=s.reference.points;for(let i=0;i<rp.length;i+=2)g.fillRect(v.X(rp[i])-1.5,v.Y(rp[i+1])-1.5,3,3);
 g.fillStyle='#7d8798';const p=s.points;for(let i=0;i<p.length;i+=2)g.fillRect(v.X(p[i])-1,v.Y(p[i+1])-1,2,2);
 g.fillStyle='#4a5468';const mk=s.masked;for(let i=0;i<mk.length;i+=2)g.fillRect(v.X(mk[i])-1.5,v.Y(mk[i+1])-1.5,3,3);
 g.fillStyle='#f0997b';const q=s.foreground;for(let i=0;i<q.length;i+=2)g.fillRect(v.X(q[i])-1.5,v.Y(q[i+1])-1.5,3,3);
 g.strokeStyle='#b07cf0';g.lineWidth=1.5;const gh=s.ghosts;for(let i=0;i<gh.length;i+=2){const x=v.X(gh[i]),y=v.Y(gh[i+1]);g.beginPath();g.moveTo(x-3,y-3);g.lineTo(x+3,y+3);g.moveTo(x-3,y+3);g.lineTo(x+3,y-3);g.stroke()}
 g.strokeStyle='#7d8798';g.fillStyle='#9aa3b2';g.lineWidth=1;g.setLineDash([3,3]);for(const b of s.rejected){g.beginPath();g.arc(v.X(b[0]),v.Y(b[1]),7,0,7);g.stroke();g.fillText(b[4]==='fewPoints'?'te weinig punten ('+b[3]+')':'te smal ('+b[2]+' mm in '+b[3]+' punten)',v.X(b[0])+10,v.Y(b[1])-8)}g.setLineDash([]);
 g.strokeStyle='#efb23a';g.lineWidth=1;for(const b of s.large){g.beginPath();g.arc(v.X(b[0]),v.Y(b[1]),Math.max(6,b[2]*v.k/2),0,7);g.stroke()}
 g.strokeStyle='#f0997b';for(const b of s.blobs){g.beginPath();g.arc(v.X(b[0]),v.Y(b[1]),Math.max(5,b[2]*v.k/2),0,7);g.stroke()}
 for(const t of s.tracks){g.strokeStyle=t.stuck?'#7d8798':t.confirmed?'#fff':'#5b6473';g.lineWidth=2;g.beginPath();g.arc(v.X(t.x),v.Y(t.y),11,0,7);g.stroke();
  g.fillStyle='#fff';g.fillText('#'+t.id+(t.stuck?' vast':'')+'  u '+t.u.toFixed(3)+'  v '+t.v.toFixed(3),v.X(t.x)+15,v.Y(t.y)+4)}
 g.fillStyle='#d85a30';g.beginPath();g.arc(v.X(0),v.Y(0),5,0,7);g.fill();
 const st=s.status;document.getElementById('status').textContent=st.state+(st.device?' · '+st.device:'')+(st.mode?' · '+st.mode:'')+' · '+s.rateHz.toFixed(1)+' Hz · '+s.nodes+' punten · '+s.tracks.filter(t=>t.confirmed&&!t.stuck).length+' pointers'+(s.ghosts.length?' · '+(s.ghosts.length/2)+' spiegelingen weggelaten':'')+(s.masked.length?' · masker houdt '+(s.masked.length/2)+' punten buiten':'')+' · crc '+st.checksumErrors+' · herverbonden '+st.reconnects+(st.lastError?' · '+st.lastError:'');
 const al=document.getElementById('align');if(!s.alignment.length){al.textContent='uitlijning: meten...';al.className=''}else{const bad=s.alignment.filter(r=>r.state!=='clear');
  if(!bad.length){al.textContent='uitlijning: vlak vrij';al.className='ok'}else{al.className='bad';al.textContent=bad.map(r=>{const n=r.staticPerTurn.toFixed(0)+' vaste punten/omw';
   const e=r.extent,w='x '+e[0]+' tot '+e[1]+', y '+e[2]+' tot '+e[3]+' mm';
   if(r.state==='objects')return r.surface+': iets staat in het scanvlak bij '+w+' ('+n+')';
   return r.surface+': VASTE PUNTEN VERSPREID OVER HET SCHERM, '+w+' ('+n+', '+r.sectorsX+'/8 breedte, '+r.sectorsY+'/8 hoogte) - het scanvlak raakt waarschijnlijk het oppervlak: sensor scheef?'}).join(' | ')}}
 const rf=document.getElementById('ref'),R=s.reference,num=R.touchErrorMm.toFixed(0)+' mm naast het doel ('+Math.abs(R.rotationDeg).toFixed(1)+'° '+(R.rotationDeg>=0?'met':'tegen')+' de klok, '+R.dxMm.toFixed(0)+' mm rechts, '+R.dyMm.toFixed(0)+' mm omlaag)';
 if(R.pending){rf.className='';rf.textContent='referentie: wordt vastgelegd...'}
 else if(R.state==='measuring'){rf.className='';rf.textContent='referentie: meten...'}
 else if(R.state==='none'){rf.className='';rf.textContent='referentie: nog geen'}
 else if(R.state==='ok'){rf.className='ok';rf.textContent='sensor op zijn plek ('+R.touchErrorMm.toFixed(0)+' mm)'}
 else if(R.state==='moved'){rf.className='bad';rf.textContent='SENSOR VERSCHOVEN: een tik valt tot '+num}
 else{rf.className='bad';rf.textContent='OMGEVING NIET HERKEND ('+(R.matched*100).toFixed(0)+'% van de referentie): sensor ver verschoven, of de omgeving is veranderd'}
 if(mouse){const x=v.ix(mouse[0]),y=v.iy(mouse[1]),d=Math.hypot(x,y);let th=Math.atan2(x,y)*180/Math.PI;let a=s.mount.clockwise?s.mount.zeroAngleDeg-th:s.mount.zeroAngleDeg+th;a=((a%360)+360)%360;
  document.getElementById('hover').textContent='x '+x.toFixed(0)+'  y '+y.toFixed(0)+' mm · afstand '+d.toFixed(0)+' mm · lidarhoek '+a.toFixed(1)+'°'}
 requestAnimationFrame(draw)}
async function poll(){try{const r=await fetch('state.json',{cache:'no-store'});s=await r.json()}catch(e){document.getElementById('status').textContent='geen verbinding met de service'}setTimeout(poll,100)}
poll();draw();</script></body></html>"""

    let calibratePage =
        """<!doctype html><html lang="nl"><head><meta charset="utf-8"><title>Lidar kalibratie</title>
<style>html,body{margin:0;height:100%;background:#0e1013;color:#e6e9ee;font:16px/1.5 system-ui,sans-serif;overflow:hidden}
canvas{position:fixed;left:0;top:0;width:100vw;height:100vh;z-index:0}
#panel{z-index:3;position:fixed;left:50%;top:50%;transform:translate(-50%,-50%);background:#1d2026;border:1px solid #3a4150;padding:24px 28px;max-width:660px}
#panel h1{font-size:20px;margin:0 0 10px;font-weight:600}#panel p{margin:8px 0}
button{font:inherit;padding:8px 18px;margin:14px 8px 0 0;background:#d85a30;border:0;color:#fff;cursor:pointer}
button.alt{background:#2b303a;border:1px solid #3a4150;color:#d9dde3}select{font:inherit;background:#2b303a;color:#e6e9ee;border:1px solid #3a4150;padding:4px 8px}
table{border-collapse:collapse;margin-top:8px;font-variant-numeric:tabular-nums}td,th{padding:2px 16px 2px 0;text-align:right}th{color:#9aa3b2;font-weight:500}
.bad{color:#f09595}.ok{color:#5dcaa5}.muted{color:#9aa3b2}
#hint{z-index:2;position:fixed;left:0;right:0;bottom:7vh;text-align:center;font-size:22px;color:#c9ced8;pointer-events:none}</style></head><body>
<canvas id="c"></canvas><div id="hint"></div><div id="panel"></div><script>
const q=new URLSearchParams(location.search),points=q.get('points')||'',allowWindow=q.get('allowWindow')==='1';
let surface=q.get('surface')||'',st=null,shown='',note='';
const c=document.getElementById('c'),g=c.getContext('2d'),panel=document.getElementById('panel'),hint=document.getElementById('hint');
async function post(p){const r=await fetch(p,{method:'POST'});return r.json()}
// full screen = the browser says so (requestFullscreen worked), or the window covers the screen (F11). outerWidth/outerHeight
// are not affected by page zoom; innerWidth is, so a page zoomed to 125 % on a laptop was refused for no reason.
function full(){if(allowWindow||document.fullscreenElement)return true;const near=(a,b)=>Math.abs(a-b)<8;
 return (near(outerWidth,screen.width)&&near(outerHeight,screen.height))||(near(innerWidth,screen.width)&&near(innerHeight,screen.height))}
async function begin(){const pick=document.getElementById('pick');if(pick)surface=pick.value;
 if(!allowWindow&&document.documentElement.requestFullscreen){try{await document.documentElement.requestFullscreen()}catch(e){}}
 await new Promise(r=>setTimeout(r,500));
 if(!full()){note='Het venster is niet schermvullend ('+innerWidth+'×'+innerHeight+' binnen, '+outerWidth+'×'+outerHeight+' buiten, scherm '+screen.width+'×'+screen.height+'). Druk op F11 en kies opnieuw Start; staat de pagina ingezoomd, dan eerst Ctrl+0.';shown='';return}
 note='';const r=await post('/calibrate/start?surface='+encodeURIComponent(surface)+(points?'&points='+points:''));if(!r.ok){note=r.message;shown=''}}
async function cancel(){await post('/calibrate/cancel');note='';shown=''}
async function save(){const r=await post('/calibrate/save');note=r.ok?'Opgeslagen in lidar.json (vorige versie: '+r.message+'). De service laadt de nieuwe waarden vanzelf.':'Niet opgeslagen: '+r.message;shown='';
 if(r.ok&&document.fullscreenElement){try{await document.exitFullscreen()}catch(e){}}}
function show(key,html){if(shown!==key){panel.hidden=false;panel.innerHTML=html;shown=key}}
function hide(){if(shown!=='-'){panel.hidden=true;shown='-'}}
function target(u,v,p,lifting){const x=u*c.width,y=v*c.height;g.strokeStyle='#5b6473';g.lineWidth=2;g.beginPath();g.moveTo(x-70,y);g.lineTo(x+70,y);g.moveTo(x,y-70);g.lineTo(x,y+70);g.stroke();
 g.strokeStyle='#e6e9ee';g.lineWidth=3;g.beginPath();g.arc(x,y,36,0,7);g.stroke();
 if(p>0){g.strokeStyle=lifting?'#5dcaa5':'#d85a30';g.lineWidth=8;g.beginPath();g.arc(x,y,36,-Math.PI/2,-Math.PI/2+p*2*Math.PI);g.stroke()}
 g.fillStyle='#d85a30';g.beginPath();g.arc(x,y,5,0,7);g.fill()}
function mark(u,v){const m=5,x=Math.max(m,Math.min(c.width-m,u*c.width)),y=Math.max(m,Math.min(c.height-m,v*c.height));return[x,y,u<0||u>1||v<0||v>1]}
function live(){const L=st.live;if(!L)return;g.font='13px system-ui';g.textBaseline='alphabetic';
 g.fillStyle='#3a4150';for(let i=0;i<L.masked.length;i+=2){const[x,y]=mark(L.masked[i],L.masked[i+1]);g.fillRect(x-2,y-2,4,4)}
 g.fillStyle='#8fb4d9';for(let i=0;i<L.points.length;i+=2){const[x,y,o]=mark(L.points[i],L.points[i+1]);if(o){g.fillRect(x-4,y-4,8,8)}else g.fillRect(x-2,y-2,4,4)}
 g.strokeStyle='#b07cf0';g.lineWidth=2;for(let i=0;i<L.ghosts.length;i+=2){const[x,y]=mark(L.ghosts[i],L.ghosts[i+1]);g.beginPath();g.moveTo(x-5,y-5);g.lineTo(x+5,y+5);g.moveTo(x-5,y+5);g.lineTo(x+5,y-5);g.stroke()}
 g.lineWidth=1.5;g.setLineDash([4,4]);g.strokeStyle='#9aa3b2';g.fillStyle='#9aa3b2';
 for(const b of L.rejected){const[x,y]=mark(b[0],b[1]);g.beginPath();g.arc(x,y,16,0,7);g.stroke();g.fillText(b[4]==='fewPoints'?'te weinig punten ('+b[2]+')':'te smal ('+b[3]+' mm in '+b[2]+' punten)',x+20,y-10)}
 g.strokeStyle='#efb23a';g.fillStyle='#efb23a';for(const b of L.large){const[x,y]=mark(b[0],b[1]);g.beginPath();g.arc(x,y,26,0,7);g.stroke();g.fillText('te breed voor een vinger ('+b[3]+' mm)',x+30,y-10)}
 g.setLineDash([]);g.strokeStyle='#f0997b';g.lineWidth=2;for(const b of L.blobs){const[x,y]=mark(b[0],b[1]);g.beginPath();g.arc(x,y,20,0,7);g.stroke()}
 for(const t of L.tracks){const[x,y]=mark(t[0],t[1]),why=t[5]?'telt niet mee: was er al, of ligt in het masker':t[4]?'ligt vast: een voorwerp':!t[3]?'nog niet bevestigd':t[6]?'deze vinger wordt gemeten':'vinger';
  g.strokeStyle=t[5]||t[4]?'#7d8798':t[3]?'#ffffff':'#9aa3b2';g.lineWidth=3;g.beginPath();g.arc(x,y,27,0,7);g.stroke();g.fillStyle=g.strokeStyle;g.fillText('#'+t[2]+' '+why,x+32,y+5)}
 const n=L.points.length/2,parts=['lidar ziet '+n+' punt'+(n===1?'':'en')+' in het schermvlak'];
 if(L.ghosts.length)parts.push((L.ghosts.length/2)+' spiegeling'+(L.ghosts.length===2?'':'en')+' weggelaten');
 if(L.masked.length)parts.push((L.masked.length/2)+' in het masker');
 for(const b of L.blobs.slice(0,2))parts.push('vinger: '+b[2]+' punten, '+b[3]+' mm breed');if(L.blobs.length>2)parts.push('en nog '+(L.blobs.length-2)+' vingers');
 if(st.phase==='holding')parts.push(L.settling?'vinger gezien, zoekt zijn plek':'stil: '+L.held+' van de '+L.needed+' nodige omwentelingen (venster '+L.holdScans+')');
 g.fillStyle='#9aa3b2';g.fillText(parts.join('  ·  '),16,c.height-30);g.fillStyle='#5b6473';g.fillText('blauw = wat de lidar ziet · paars kruis = spiegeling · oranje ring = vinger · witte ring = gevolgd · plaatsen volgens de huidige instelling van het schermvlak',16,c.height-12)}
function draw(){c.width=innerWidth;c.height=innerHeight;g.clearRect(0,0,c.width,c.height);hint.textContent='';
 if(!st){requestAnimationFrame(draw);return}
 const ph=st.phase;if(ph!=='done')live();
 if(ph==='idle'){const opts=st.surfaces.map(n=>'<option'+(n===surface?' selected':'')+'>'+n+'</option>').join('');
  show('idle'+note,'<h1>Tik-kalibratie</h1><p>Zet dit venster op het scherm achter het glas. Na Start wordt het schermvullend en verschijnen er '+(points||st.points)+' doelen, een voor een.</p><p>Eerst meet de service twee seconden wat er vanzelf in beeld is (handen weg): dat wordt gemaskeerd en kan geen doel raken. Raak daarna elk doel aan door het glas en houd je vinger stil tot de ring vol is (ruim een seconde; de eerste tellen waarin je vinger zijn plek zoekt tellen niet mee). Haal je vinger weg voor het volgende doel.</p>'+(st.surfaces.length>1?'<p>Schermvlak: <select id="pick">'+opts+'</select></p>':'')+(note?'<p class="bad">'+note+'</p>':'')+'<button onclick="begin()">Start</button> <a class="muted" href="/">terug naar de live view</a>')}
 else if(ph==='masking'){hide();const x=c.width/2,y=c.height/2;g.strokeStyle='#3a4150';g.lineWidth=10;g.beginPath();g.arc(x,y,70,0,7);g.stroke();
  g.strokeStyle='#d85a30';g.beginPath();g.arc(x,y,70,-Math.PI/2,-Math.PI/2+st.progress*2*Math.PI);g.stroke();
  hint.textContent='Handen weg van het glas: de service meet wat er vanzelf in beeld is, zodat dat straks niet voor een vinger doorgaat'}
 else if(ph==='waiting'||ph==='holding'||ph==='lifting'){hide();
  for(const d of st.done){g.fillStyle='#1d9e75';g.beginPath();g.arc(d[0]*c.width,d[1]*c.height,7,0,7);g.fill()}
  target(st.target[0],st.target[1],st.progress,ph==='lifting');
  hint.textContent='Doel '+(st.index+1)+' van '+st.total+': '+(ph==='lifting'?'goed zo, haal je vinger weg':ph==='holding'?'houd stil...':st.nearPrevious?'je vinger ligt nog bij een vorig doel: ga naar het nieuwe doel':'raak het doel aan en houd je vinger stil')+(st.maskedCells?'  ·  masker: '+(st.maskedShare*100).toFixed(0)+'% van het vlak':'')}
 else if(ph==='done'){const s=st.solution,rows=s.points.map((p,i)=>'<tr><td>'+(i+1)+'</td><td>'+p.x+'</td><td>'+p.y+'</td><td class="'+(p.errorMm>40?'bad':'')+'">'+p.errorMm.toFixed(1)+'</td><td class="'+(p.spreadMm>15?'bad':'muted')+'">'+p.spreadMm.toFixed(1)+'</td><td class="muted">'+p.scans+'</td></tr>').join('');
  show('done','<h1>Kalibratie '+st.surface+'</h1><p class="'+(s.good?'ok':'bad')+'">Restfout: rms '+s.rmsMm.toFixed(1)+' mm, grootste '+s.maxMm.toFixed(1)+' mm'+(s.good?'':' - dat is veel: een tik naast het doel, of de sensor bewoog. Doe het liever opnieuw.')+'</p><p>Gemeten beeld: '+s.widthMm.toFixed(0)+' x '+s.heightMm.toFixed(0)+' mm. Draaiing: bovenrand '+s.rotationDeg.toFixed(1)+'° (± '+s.rotationSigmaDeg.toFixed(1)+'), linkerrand '+s.rotationVDeg.toFixed(1)+'° (± '+s.rotationVSigmaDeg.toFixed(1)+')'+(s.size?'<br>Echt beeld '+s.size.pictureW+' x '+s.size.pictureH+' mm: breedte '+(s.size.widthPct>=0?'+':'')+s.size.widthPct.toFixed(1)+'%, hoogte '+(s.size.heightPct>=0?'+':'')+s.size.heightPct.toFixed(1)+'%. Als star geheel (draaien en schuiven, niet rekken) past het met '+s.size.rigidRmsMm.toFixed(1)+' mm rms bij '+s.size.rigidRotationDeg.toFixed(1)+'°.'+(Math.abs(s.size.rangeOffsetMm)>=3&&s.size.offsetRmsMm<0.85*s.size.rigidRmsMm?' Een vaste afstandsfout van de lidar van '+(s.size.rangeOffsetMm>0?'+':'')+s.size.rangeOffsetMm+' mm verklaart dat het best ('+s.size.offsetRmsMm.toFixed(1)+' mm rms'+(s.size.topWidthMm&&s.size.bottomWidthMm?'; bovenste rij '+s.size.topWidthMm+' mm breed, onderste '+s.size.bottomWidthMm:'')+').':''):'')+(s.mirrored?' - gespiegeld: "clockwise" in lidar.json staat verkeerd om (de kalibratie compenseert het)':'')+'.<br><span class="muted">Klopt de beeldmaat met je scherm? Nieuw schermvlak: x '+s.roi[0]+' tot '+s.roi[1]+', y '+s.roi[2]+' tot '+s.roi[3]+' mm.</span></p><table><tr><th>doel</th><th>x mm</th><th>y mm</th><th>fout mm</th><th title="hoeveel de meting rond die plek zwierf tijdens het stilhouden">ruis mm</th><th>omw.</th></tr>'+rows+'</table><button onclick="save()">Opslaan</button><button class="alt" onclick="begin()">Opnieuw</button><button class="alt" onclick="cancel()">Annuleren</button>')}
 else if(ph==='failed'){const why=st.reason==='planeNotFree'?(st.share*100).toFixed(0)+'% van het schermvlak geeft vanzelf punten: het scanvlak is niet vrij. Kijk in de live view waar (de uitlijnregel en de rode cellen), maak het vlak vrij en begin opnieuw.'
   :st.reason==='nobodyTouched'?'Doel '+st.target+' is binnen '+st.seconds.toFixed(0)+' seconden niet aangeraakt.'
   :'De tikken liggen op een lijn of zijn met te weinig: daar is geen scherm uit af te leiden.';
  show('failed'+st.reason,'<h1>Kalibratie gestopt</h1><p class="bad">'+why+'</p><button onclick="begin()">Opnieuw</button><button class="alt" onclick="cancel()">Sluiten</button>')}
 requestAnimationFrame(draw)}
async function poll(){try{const r=await fetch('/calibrate/state.json',{cache:'no-store'});st=await r.json();if(!surface&&st.surfaces.length)surface=st.surfaces[0]}catch(e){hint.textContent='geen verbinding met de service'}setTimeout(poll,100)}
poll();draw();</script></body></html>"""

    let calibrationJson () =
        use stream = new MemoryStream()

        (use w = new Utf8JsonWriter(stream)
         let config = getConfig ()
         w.WriteStartObject()
         w.WriteStartArray "surfaces"

         for s in config.Surfaces do
             w.WriteStringValue s.Name

         w.WriteEndArray()
         w.WriteNumber("points", config.Calibration.Points)
         let session = calibration.Session
         // what the lidar sees right now, laid over the screen as the surface is set today (its
         // roi or the calibration it has): while tapping it shows whether the finger is seen at
         // all, and what else is
         let surface =
             match session with
             | Some s -> config.Surfaces |> List.tryFind (fun x -> x.Name = s.Surface)
             | None -> config.Surfaces |> List.tryHead

         match surface, (if (status ()).State = Streaming then lock gate (fun () -> frame) else None) with
         | Some surface, Some f ->
             let active = session |> Option.filter (fun s -> s.Active)
             let masked (x: float) (y: float) = match active with Some s -> Calibration.isMasked config.Calibration s x y | None -> false
             let mine (x: float) (y: float) = match active with Some s -> s.Area.Contains(x, y) | None -> surface.Roi.Contains(x, y)

             let pair (x: float) (y: float) =
                 let u, v = Geometry.onSurface surface x y
                 w.WriteNumberValue(Math.Round(u, 4))
                 w.WriteNumberValue(Math.Round(v, 4))

             w.WriteStartObject "live"
             w.WriteStartArray "points"

             for p in f.Foreground do
                 if mine p.X p.Y && not (masked p.X p.Y) then pair p.X p.Y

             w.WriteEndArray()
             w.WriteStartArray "masked"

             for p in f.Foreground do
                 if mine p.X p.Y && masked p.X p.Y then pair p.X p.Y

             for p in f.Masked do
                 if mine p.X p.Y then pair p.X p.Y

             w.WriteEndArray()
             w.WriteStartArray "ghosts"

             for p in f.Shadowed do
                 if mine p.X p.Y then pair p.X p.Y

             w.WriteEndArray()

             let group (name: string) (list: (Blob * string) list) =
                 w.WriteStartArray name

                 for b, reason in list do
                     if mine b.X b.Y then
                         w.WriteStartArray()
                         pair b.X b.Y
                         w.WriteNumberValue b.Points
                         w.WriteNumberValue(Math.Round b.WidthMm)
                         w.WriteStringValue reason
                         w.WriteEndArray()

                 w.WriteEndArray()

             group "blobs" (f.Blobs |> List.map (fun b -> b, ""))
             group "large" (f.Large |> List.map (fun b -> b, "wide"))
             group "rejected" (f.Rejected |> List.map (fun (b, r) -> b, Reject.name r))
             let holding, held, settling =
                 match active |> Option.map (fun s -> s.Phase) with
                 | Some(Calibration.Holding hold) ->
                     let _, _, together, _ = Calibration.rest config.Calibration hold.Positions
                     Some hold.TrackId, together, hold.Positions.IsEmpty
                 | _ -> None, 0, false
             w.WriteStartArray "tracks"

             for t in f.Tracks do
                 if t.Surface.Name = surface.Name then
                     let ignored = match active with Some s -> s.Ignore.Contains t.Id || masked t.X t.Y | None -> false
                     w.WriteStartArray()
                     pair t.X t.Y
                     w.WriteNumberValue t.Id
                     w.WriteNumberValue(if t.Confirmed then 1 else 0)
                     w.WriteNumberValue(if t.Stuck then 1 else 0)
                     w.WriteNumberValue(if ignored then 1 else 0)
                     w.WriteNumberValue(if holding = Some t.Id then 1 else 0)
                     w.WriteEndArray()

             w.WriteEndArray()
             w.WriteNumber("held", held)
             w.WriteNumber("needed", Calibration.needed config.Calibration)
             w.WriteBoolean("settling", settling)
             w.WriteNumber("holdScans", config.Calibration.HoldScans)
             w.WriteEndObject()
         | _ -> ()

         match session with
         | None -> w.WriteString("phase", "idle")
         | Some session ->
             w.WriteString("surface", session.Surface)
             w.WriteNumber("index", min session.Index (session.Targets.Length - 1))
             w.WriteNumber("total", session.Targets.Length)
             w.WriteNumber("progress", session.Progress(config.Calibration, calibration.Time))
             w.WriteNumber("maskedShare", Math.Round(session.MaskedShare, 3))
             w.WriteNumber("maskedCells", session.Mask.Count)
             w.WriteBoolean("nearPrevious", session.NearPrevious)
             let u, v = session.Targets[min session.Index (session.Targets.Length - 1)]
             w.WriteStartArray "target"
             w.WriteNumberValue u
             w.WriteNumberValue v
             w.WriteEndArray()
             w.WriteStartArray "done"

             for sample in session.Samples do
                 w.WriteStartArray()
                 w.WriteNumberValue sample.U
                 w.WriteNumberValue sample.V
                 w.WriteEndArray()

             w.WriteEndArray()

             match session.Phase with
             | Calibration.Masking -> w.WriteString("phase", "masking")
             | Calibration.Waiting -> w.WriteString("phase", "waiting")
             | Calibration.Holding _ -> w.WriteString("phase", "holding")
             | Calibration.Lifting _ -> w.WriteString("phase", "lifting")
             | Calibration.Failed reason ->
                 w.WriteString("phase", "failed")
                 w.WriteString("message", Calibration.describeFailure reason)

                 match reason with
                 | Calibration.PlaneNotFree share ->
                     w.WriteString("reason", "planeNotFree")
                     w.WriteNumber("share", Math.Round(share, 3))
                 | Calibration.NobodyTouched(target, seconds) ->
                     w.WriteString("reason", "nobodyTouched")
                     w.WriteNumber("target", target)
                     w.WriteNumber("seconds", seconds)
                 | Calibration.Unsolvable _ -> w.WriteString("reason", "unsolvable")
             | Calibration.Finished solution ->
                 w.WriteString("phase", "done")
                 w.WriteStartObject "solution"
                 w.WriteBoolean("good", solution.Good)
                 w.WriteNumber("rmsMm", Math.Round(solution.RmsMm, 2))
                 w.WriteNumber("maxMm", Math.Round(solution.MaxMm, 2))
                 w.WriteNumber("widthMm", Math.Round(solution.WidthMm, 1))
                 w.WriteNumber("heightMm", Math.Round(solution.HeightMm, 1))
                 w.WriteNumber("rotationDeg", Math.Round(solution.RotationDeg, 2))
                 w.WriteNumber("rotationVDeg", Math.Round(solution.RotationVDeg, 2))
                 w.WriteNumber("rotationSigmaDeg", Math.Round(solution.RotationSigmaDeg, 2))
                 w.WriteNumber("rotationVSigmaDeg", Math.Round(solution.RotationVSigmaDeg, 2))

                 match config.Surfaces |> List.tryFind (fun x -> x.Name = session.Surface) |> Option.bind (fun x -> x.PictureMm) |> Option.bind (fun size -> Calibration.sizeCheck size solution) with
                 | Some check ->
                     w.WriteStartObject "size"
                     w.WriteNumber("pictureW", fst check.PictureMm)
                     w.WriteNumber("pictureH", snd check.PictureMm)
                     w.WriteNumber("widthPct", Math.Round(check.WidthPct, 1))
                     w.WriteNumber("heightPct", Math.Round(check.HeightPct, 1))
                     w.WriteNumber("rigidRotationDeg", Math.Round(check.RigidRotationDeg, 2))
                     w.WriteNumber("rigidRmsMm", Math.Round(check.RigidRmsMm, 1))
                     w.WriteNumber("rangeOffsetMm", check.RangeOffsetMm)
                     w.WriteNumber("offsetRmsMm", Math.Round(check.OffsetRmsMm, 1))
                     check.TopWidthMm |> Option.iter (fun v -> w.WriteNumber("topWidthMm", Math.Round v))
                     check.BottomWidthMm |> Option.iter (fun v -> w.WriteNumber("bottomWidthMm", Math.Round v))
                     w.WriteEndObject()
                 | None -> ()
                 w.WriteBoolean("mirrored", solution.Mirrored)
                 w.WriteStartArray "roi"

                 for e in [ solution.Roi.XMin; solution.Roi.XMax; solution.Roi.YMin; solution.Roi.YMax ] do
                     w.WriteNumberValue e

                 w.WriteEndArray()
                 w.WriteStartArray "coefficients"

                 for k in solution.Coefficients do
                     w.WriteNumberValue k

                 w.WriteEndArray()
                 w.WriteStartArray "points"

                 for p in solution.Points do
                     w.WriteStartObject()
                     w.WriteNumber("u", p.Sample.U)
                     w.WriteNumber("v", p.Sample.V)
                     w.WriteNumber("x", Math.Round p.Sample.X)
                     w.WriteNumber("y", Math.Round p.Sample.Y)
                     w.WriteNumber("errorMm", Math.Round(p.ErrorMm, 2))
                     w.WriteNumber("spreadMm", Math.Round(p.Sample.SpreadMm, 1))
                     w.WriteNumber("scans", p.Sample.Scans)
                     w.WriteEndObject()

                 w.WriteEndArray()
                 w.WriteEndObject()

         w.WriteEndObject())

        stream.ToArray()

    let trialPage =
        """<!doctype html><html lang="nl"><head><meta charset="utf-8"><title>Bereikproef</title>
<style>html,body{margin:0;height:100%;background:#0b0d12;color:#e6e9ee;font:16px system-ui,sans-serif;overflow:hidden}
canvas{position:fixed;inset:0;width:100%;height:100%}
#panel{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;overflow:auto}#panel[hidden]{display:none}
#box{max-width:760px;padding:28px 34px;background:#151922;border:1px solid #2a3140;border-radius:10px}
h1{font-size:24px;margin:0 0 12px}p{line-height:1.45;color:#c5cad3}label{display:block;margin:10px 0 3px;color:#9aa3b2;font-size:13px}
input,select{background:#0b0d12;color:#e6e9ee;border:1px solid #3a4150;border-radius:6px;padding:7px 9px;font:inherit;width:150px}
.row{display:flex;gap:18px;flex-wrap:wrap}button{margin:18px 10px 0 0;padding:10px 20px;border:0;border-radius:6px;background:#d85a30;color:#fff;font:inherit;cursor:pointer}
table{border-collapse:collapse;margin-top:10px}td,th{padding:4px 12px;border-bottom:1px solid #2a3140;text-align:right}th{color:#9aa3b2;font-weight:500}
.bad{color:#f0997b}.ok{color:#5dcaa5}.muted{color:#7d8798}a{color:#9aa3b2}
#hint{position:fixed;left:0;right:0;bottom:18px;text-align:center;color:#9aa3b2;font-size:18px;pointer-events:none}</style></head>
<body><canvas id="c"></canvas><div id="panel"><div id="box"></div></div><div id="hint"></div>
<script>
const c=document.getElementById('c'),g=c.getContext('2d'),panel=document.getElementById('panel'),box=document.getElementById('box'),hint=document.getElementById('hint');
let st=null,shown='',reported=-1,note='';
const mem=k=>localStorage.getItem('trial.'+k)||'',keep=(k,v)=>localStorage.setItem('trial.'+k,v);
async function post(u){const r=await fetch(u,{method:'POST'});return r.json()}
function show(key,html){if(shown!==key){panel.hidden=false;box.innerHTML=html;shown=key}}
function hide(){if(shown!=='-'){panel.hidden=true;shown='-'}}
async function begin(){const v=id=>document.getElementById(id).value.trim();
 const q={surface:v('surface'),code:v('code'),height:v('height'),bottom:v('bottom'),note:v('note'),rows:v('rows'),cols:v('cols')};
 for(const k of ['bottom','rows','cols','surface'])keep(k,q[k]);
 if(!q.code||!q.height||!q.bottom){note='Vul een code, de lengte en de hoogte van de onderrand in.';shown='';return}
 if(document.documentElement.requestFullscreen){try{await document.documentElement.requestFullscreen()}catch(e){}}
 await new Promise(r=>setTimeout(r,400));reported=-1;
 const r=await post('/trial/start?'+new URLSearchParams(q));note=r.ok?'':r.message;shown=''}
async function cancel(){await post('/trial/cancel');note='';shown='';if(document.fullscreenElement){try{await document.exitFullscreen()}catch(e){}}}
addEventListener('keydown',e=>{if(!st||st.phase==='idle'||st.phase==='done')return;if(e.code==='Space'){e.preventDefault();post('/trial/skip')}else if(e.code==='Escape'){cancel()}});
function target(u,v){const x=u*c.width,y=v*c.height;g.strokeStyle='#5b6473';g.lineWidth=2;g.beginPath();g.moveTo(x-80,y);g.lineTo(x+80,y);g.moveTo(x,y-80);g.lineTo(x,y+80);g.stroke();
 g.strokeStyle='#ffffff';g.lineWidth=5;g.beginPath();g.arc(x,y,44,0,7);g.stroke();g.fillStyle='#d85a30';g.beginPath();g.arc(x,y,14,0,7);g.fill()}
function draw(){c.width=innerWidth;c.height=innerHeight;g.clearRect(0,0,c.width,c.height);hint.textContent='';
 if(!st){requestAnimationFrame(draw);return}
 if(st.phase==='idle'){const opts=st.surfaces.map(n=>'<option'+(n===mem('surface')?' selected':'')+'>'+n+'</option>').join('');
  show('idle'+note,'<h1>Bereikproef</h1><p>Wie kan waar bij, hoe snel en hoe precies? Zet dit venster op het scherm achter het glas. Na Start verschijnen de doelen een voor een, in willekeurige volgorde. De deelnemer tikt ze aan; <b>spatie</b> = kan er niet bij, <b>Esc</b> = stoppen. Zolang de proef loopt krijgt de Explorer de tikken van dit schermvlak niet.</p><p class="muted">Geen namen: een code die je zelf verzint. De uitkomst komt als bestand in '+st.dir+'.</p>'
   +'<div class="row"><div><label>Schermvlak</label><select id="surface">'+opts+'</select></div><div><label>Code deelnemer</label><input id="code" placeholder="P01"></div><div><label>Lengte (cm)</label><input id="height" type="number" min="50" max="250"></div></div>'
   +'<div class="row"><div><label>Onderrand beeld boven de vloer (cm)</label><input id="bottom" type="number" step="0.5" value="'+(mem('bottom')||'')+'"></div><div><label>Opmerking (kind, rolstoel, links...)</label><input id="note" style="width:260px"></div></div>'
   +'<div class="row"><div><label>Rijen</label><input id="rows" type="number" min="1" max="8" value="'+(mem('rows')||st.rows)+'"></div><div><label>Kolommen</label><input id="cols" type="number" min="1" max="10" value="'+(mem('cols')||st.cols)+'"></div></div>'
   +(note?'<p class="bad">'+note+'</p>':'')+'<button onclick="begin()">Start</button> <a href="/">terug naar de live view</a>')}
 else if(st.phase==='showing'){hide();target(st.target[0],st.target[1]);if(reported!==st.index){reported=st.index;post('/trial/shown?index='+st.index)}
  hint.textContent='Doel '+(st.index+1)+' van '+st.total+'  ·  spatie = kan er niet bij  ·  Esc = stoppen'}
 else if(st.phase==='pausing'){hide();const l=st.last;if(l){g.fillStyle=l.outcome==='hit'?'#1d9e75':l.outcome==='miss'?'#efb23a':'#7d8798';g.beginPath();g.arc(l.u*c.width,l.v*c.height,16,0,7);g.fill()}
  hint.textContent='Doel '+(st.index+1)+' van '+st.total}
 else if(st.phase==='done'){const rows=st.bands.map(b=>'<tr><td>'+b.low+' - '+(b.low+st.bandCm)+' cm</td><td>'+b.touched+' van '+b.total+'</td><td>'+(b.seconds==null?'-':b.seconds.toFixed(2)+' s')+'</td><td>'+(b.errorMm==null?'-':b.errorMm.toFixed(0)+' mm')+'</td></tr>').join('');
  show('done','<h1>Bereikproef '+st.participant+' ('+st.heightCm+' cm)</h1><p>'+st.counts.hit+' raak, '+st.counts.miss+' ernaast, '+st.counts.timeout+' niet aangeraakt, '+st.counts.skipped+' buiten bereik.</p><table><tr><th>hoogte boven de vloer</th><th>aangeraakt</th><th>mediaan tijd</th><th>mediaan fout</th></tr>'+rows+'</table><p class="'+(st.saved.ok?'ok':'bad')+'">'+(st.saved.ok?'Bewaard: '+st.saved.message:'Niet bewaard: '+st.saved.message)+'</p><button onclick="cancel()">Volgende deelnemer</button>')}
 requestAnimationFrame(draw)}
async function poll(){try{const r=await fetch('/trial/state.json',{cache:'no-store'});st=await r.json()}catch(e){hint.textContent='geen verbinding met de service'}setTimeout(poll,40)}
poll();draw();</script></body></html>"""

    let trialJson () =
        trial.Polled()
        let config = getConfig ()
        use stream = new MemoryStream()

        (use w = new Utf8JsonWriter(stream)
         w.WriteStartObject()
         w.WriteString("dir", trial.Directory)
         w.WriteStartArray "surfaces"

         for s in config.Surfaces do
             w.WriteStringValue s.Name

         w.WriteEndArray()
         w.WriteNumber("rows", TrialSettings.defaults.Rows)
         w.WriteNumber("cols", TrialSettings.defaults.Cols)

         match trial.Session with
         | None -> w.WriteString("phase", "idle")
         | Some session ->
             w.WriteNumber("total", session.Targets.Length)
             w.WriteString("participant", session.Participant.Code)
             w.WriteNumber("heightCm", session.Participant.HeightCm)

             match session.Phase with
             | Trial.Showing(index, _, _) ->
                 w.WriteString("phase", "showing")
                 w.WriteNumber("index", index)
                 w.WriteStartArray "target"
                 w.WriteNumberValue(fst session.Targets[index])
                 w.WriteNumberValue(snd session.Targets[index])
                 w.WriteEndArray()
             | Trial.Pausing(next, _) ->
                 w.WriteString("phase", "pausing")
                 w.WriteNumber("index", next)

                 match List.tryLast session.Results with
                 | Some r ->
                     w.WriteStartObject "last"
                     w.WriteNumber("u", r.U)
                     w.WriteNumber("v", r.V)
                     w.WriteString("outcome", TrialOutcome.name r.Outcome)
                     w.WriteEndObject()
                 | None -> ()
             | Trial.Finished ->
                 w.WriteString("phase", "done")
                 let count (o: TrialOutcome) = session.Results |> List.filter (fun r -> r.Outcome = o) |> List.length
                 w.WriteStartObject "counts"
                 w.WriteNumber("hit", count Hit)
                 w.WriteNumber("miss", count Miss)
                 w.WriteNumber("timeout", count TimedOut)
                 w.WriteNumber("skipped", count Skipped)
                 w.WriteEndObject()
                 let bandCm = 10.0
                 w.WriteNumber("bandCm", bandCm)
                 w.WriteStartArray "bands"

                 let median (values: float list) =
                     match List.sort values with
                     | [] -> None
                     | sorted -> Some sorted[sorted.Length / 2]

                 let optional (name: string) (value: float option) =
                     match value with
                     | Some v -> w.WriteNumber(name, v)
                     | None -> w.WriteNull name

                 for low, touched, total in Trial.bands bandCm session.Results do
                     let inBand = session.Results |> List.filter (fun r -> floor (r.HeightCm / bandCm) * bandCm = low)
                     w.WriteStartObject()
                     w.WriteNumber("low", low)
                     w.WriteNumber("touched", touched)
                     w.WriteNumber("total", total)
                     optional "seconds" (median (inBand |> List.choose (fun r -> r.Seconds)))
                     optional "errorMm" (median (inBand |> List.choose (fun r -> r.ErrorMm)))
                     w.WriteEndObject()

                 w.WriteEndArray()
                 w.WriteStartObject "saved"

                 match trial.Saved with
                 | Some(Ok path) ->
                     w.WriteBoolean("ok", true)
                     w.WriteString("message", path)
                 | Some(Error message) ->
                     w.WriteBoolean("ok", false)
                     w.WriteString("message", message)
                 | None ->
                     w.WriteBoolean("ok", false)
                     w.WriteString("message", "nog niet")

                 w.WriteEndObject()

         w.WriteEndObject())

        stream.ToArray()

    let answer (ok: bool) (message: string) =
        use stream = new MemoryStream()

        (use w = new Utf8JsonWriter(stream)
         w.WriteStartObject()
         w.WriteBoolean("ok", ok)
         w.WriteString("message", message)
         w.WriteEndObject())

        stream.ToArray()

    let stateJson () =
        use stream = new MemoryStream()

        (use w = new Utf8JsonWriter(stream)
         let config = getConfig ()
         let st = status ()
         w.WriteStartObject()
         w.WriteStartObject "status"
         w.WriteString("state", SourceState.name st.State)
         w.WriteString("port", st.Port)
         w.WriteString("device", (match st.Device with Some d -> d.ModelName | None -> ""))
         w.WriteString("mode", (match st.Mode with Some m -> m.Name | None -> ""))
         w.WriteNumber("checksumErrors", st.ChecksumErrors)
         w.WriteNumber("reconnects", st.Reconnects)
         w.WriteString("lastError", (if st.State = Streaming then "" else st.LastError))
         w.WriteEndObject()
         w.WriteStartObject "mount"
         w.WriteNumber("zeroAngleDeg", config.Mount.ZeroAngleDeg)
         w.WriteBoolean("clockwise", config.Mount.Clockwise)
         w.WriteEndObject()
         w.WriteStartArray "surfaces"

         for s in config.Surfaces do
             w.WriteStartObject()
             w.WriteString("name", s.Name)
             w.WriteStartArray "roi"

             for v in [ s.Roi.XMin; s.Roi.XMax; s.Roi.YMin; s.Roi.YMax ] do
                 w.WriteNumberValue v

             w.WriteEndArray()
             w.WriteEndObject()

         w.WriteEndArray()
         w.WriteStartArray "alignment"

         for r in lock gate (fun () -> alignment) do
             w.WriteStartObject()
             w.WriteString("surface", r.Surface)
             w.WriteString("state", AlignmentState.name r.State)
             w.WriteNumber("staticPerTurn", Math.Round(r.StaticPerTurn, 1))
             w.WriteNumber("cellMm", r.CellMm)
             w.WriteStartArray "extent"

             for e in [ r.Extent.XMin; r.Extent.XMax; r.Extent.YMin; r.Extent.YMax ] do
                 w.WriteNumberValue(Math.Round e)

             w.WriteEndArray()
             w.WriteNumber("sectorsX", r.SectorsX)
             w.WriteNumber("sectorsY", r.SectorsY)
             w.WriteStartArray "cells"

             for x, y in r.Cells do
                 w.WriteNumberValue(Math.Round x)
                 w.WriteNumberValue(Math.Round y)

             w.WriteEndArray()
             w.WriteEndObject()

         w.WriteEndArray()
         // the reference: the verdict, and the stored points so a mismatch shows to the eye
         w.WriteStartObject "reference"
         let report = lock gate (fun () -> referenceReport)
         w.WriteString("state", (match report with Some r -> ReferenceState.name r.State | None -> "measuring"))
         w.WriteBoolean("pending", reference.CapturePending)
         w.WriteNumber("rotationDeg", (match report with Some r -> Math.Round(r.RotationDeg, 2) | None -> 0.0))
         w.WriteNumber("dxMm", (match report with Some r -> Math.Round r.DxMm | None -> 0.0))
         w.WriteNumber("dyMm", (match report with Some r -> Math.Round r.DyMm | None -> 0.0))
         w.WriteNumber("touchErrorMm", (match report with Some r -> Math.Round(r.TouchErrorMm, 1) | None -> 0.0))
         w.WriteNumber("matched", (match report with Some r -> Math.Round(r.Matched, 2) | None -> 0.0))
         w.WriteString("captured", (match reference.Reference with Some(_, at) -> at | None -> ""))
         w.WriteStartArray "points"

         match reference.Reference with
         | Some(profile, _) ->
             for polar in profile do
                 let x, y = Reference.toPlane config.Mount polar

                 if abs x <= 3500.0 && y >= -600.0 && y <= 4500.0 then
                     w.WriteNumberValue(Math.Round x)
                     w.WriteNumberValue(Math.Round y)
         | None -> ()

         w.WriteEndArray()
         w.WriteEndObject()
         let f = lock gate (fun () -> frame)
         // a frame from a source that stopped streaming is history, not what the lidar sees now
         let f = if st.State = Streaming then f else None
         w.WriteNumber("rateHz", (match f with Some f -> f.RateHz | None -> 0.0))
         w.WriteNumber("nodes", (match f with Some f -> f.Nodes | None -> 0))
         w.WriteStartArray "points"

         match f with
         | Some f ->
             for v in f.Points do
                 w.WriteNumberValue(Math.Round(float v))
         | None -> ()

         w.WriteEndArray()
         w.WriteStartArray "foreground"

         match f with
         | Some f ->
             for p in f.Foreground do
                 w.WriteNumberValue(Math.Round p.X)
                 w.WriteNumberValue(Math.Round p.Y)
         | None -> ()

         w.WriteEndArray()

         let blobs (name: string) (list: Blob list) =
             w.WriteStartArray name

             for b in list do
                 w.WriteStartArray()
                 w.WriteNumberValue(Math.Round b.X)
                 w.WriteNumberValue(Math.Round b.Y)
                 w.WriteNumberValue(Math.Round b.WidthMm)
                 w.WriteNumberValue b.Points
                 w.WriteEndArray()

             w.WriteEndArray()

         blobs "blobs" (match f with Some f -> f.Blobs | None -> [])
         blobs "large" (match f with Some f -> f.Large | None -> [])
         w.WriteStartArray "ghosts"

         match f with
         | Some f ->
             for p in f.Shadowed do
                 w.WriteNumberValue(Math.Round p.X)
                 w.WriteNumberValue(Math.Round p.Y)
         | None -> ()

         w.WriteEndArray()
         w.WriteStartArray "masked"

         match f with
         | Some f ->
             for p in f.Masked do
                 w.WriteNumberValue(Math.Round p.X)
                 w.WriteNumberValue(Math.Round p.Y)
         | None -> ()

         w.WriteEndArray()
         w.WriteStartArray "rejected"

         match f with
         | Some f ->
             for b, reason in f.Rejected do
                 w.WriteStartArray()
                 w.WriteNumberValue(Math.Round b.X)
                 w.WriteNumberValue(Math.Round b.Y)
                 w.WriteNumberValue(Math.Round b.WidthMm)
                 w.WriteNumberValue b.Points
                 w.WriteStringValue(Reject.name reason)
                 w.WriteEndArray()
         | None -> ()

         w.WriteEndArray()
         w.WriteStartArray "tracks"

         match f with
         | Some f ->
             for t in f.Tracks do
                 let u, v = Geometry.toSurface t.Surface t.HeldX t.HeldY
                 w.WriteStartObject()
                 w.WriteNumber("id", t.Id)
                 w.WriteNumber("x", Math.Round t.HeldX)
                 w.WriteNumber("y", Math.Round t.HeldY)
                 w.WriteNumber("u", Math.Round(u, 4))
                 w.WriteNumber("v", Math.Round(v, 4))
                 w.WriteBoolean("confirmed", t.Confirmed)
                 w.WriteBoolean("stuck", t.Stuck)
                 w.WriteString("surface", t.Surface.Name)
                 w.WriteEndObject()
         | None -> ()

         w.WriteEndArray()
         w.WriteEndObject())

        stream.ToArray()

    let serve (context: HttpListenerContext) =
        try
            let path = context.Request.Url.AbsolutePath

            let posted = context.Request.HttpMethod = "POST"

            let body, contentType =
                if path = "/state.json" then
                    stateJson (), "application/json"
                elif path = "/" || path = "/index.html" then
                    Encoding.UTF8.GetBytes page, "text/html; charset=utf-8"
                elif path = "/calibrate" then
                    Encoding.UTF8.GetBytes calibratePage, "text/html; charset=utf-8"
                elif path = "/calibrate/state.json" then
                    calibrationJson (), "application/json"
                elif posted && path = "/calibrate/start" then
                    let config = getConfig ()
                    let name = context.Request.QueryString["surface"]

                    let points =
                        match Int32.TryParse(context.Request.QueryString["points"]) with
                        | true, n when n = 5 || n = 9 -> n
                        | _ -> config.Calibration.Points

                    match config.Surfaces |> List.tryFind (fun s -> s.Name = name) with
                    | Some surface ->
                        let m = config.Calibration.MarginMm
                        let area = { XMin = surface.Roi.XMin - m; XMax = surface.Roi.XMax + m; YMin = surface.Roi.YMin - m; YMax = surface.Roi.YMax + m }
                        calibration.Start({ config.Calibration with Points = points }, name, area)
                        Log.info $"calibration of {name} started ({points} targets)"
                        answer true "started", "application/json"
                    | None -> answer false $"there is no surface \"{name}\" in lidar.json", "application/json"
                elif posted && path = "/calibrate/cancel" then
                    calibration.Cancel()
                    answer true "cancelled", "application/json"
                elif path = "/trial" then
                    Encoding.UTF8.GetBytes trialPage, "text/html; charset=utf-8"
                elif path = "/trial/state.json" then
                    trialJson (), "application/json"
                elif posted && path = "/trial/start" then
                    let config = getConfig ()
                    let q = context.Request.QueryString
                    let text (key: string) = if isNull q[key] then "" else q[key].Trim()

                    let number (key: string) =
                        match Double.TryParse(text key, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                        | true, v -> Some v
                        | _ -> None

                    let body =
                        match config.Surfaces |> List.tryFind (fun s -> s.Name = text "surface"), number "height", number "bottom" with
                        | None, _, _ -> answer false ("there is no surface \"" + text "surface" + "\" in lidar.json")
                        | _ when calibration.ActiveSurface.IsSome -> answer false "a calibration is running"
                        | _ when text "code" = "" -> answer false "a participant code is needed"
                        | Some surface, Some height, Some bottom when height >= 50.0 && height <= 250.0 && bottom >= 0.0 && bottom <= 400.0 ->
                            let d = TrialSettings.defaults

                            let within (lo: int) (hi: int) (fallback: int) (key: string) =
                                match number key with
                                | Some v when int v >= lo && int v <= hi -> int v
                                | _ -> fallback

                            let settings = { d with Rows = within 1 8 d.Rows "rows"; Cols = within 1 10 d.Cols "cols" }
                            trial.Start(settings, surface, { Code = text "code"; HeightCm = int height; Note = text "note" }, bottom)
                            Log.info $"reach trial on {surface.Name} started: {settings.Rows} x {settings.Cols} targets"
                            answer true "started"
                        | _ -> answer false "height (50 to 250 cm) and the lower edge of the picture above the floor (0 to 400 cm) are needed"

                    body, "application/json"
                elif posted && path = "/trial/shown" then
                    (match Int32.TryParse(context.Request.QueryString["index"]) with
                     | true, index -> trial.Shown index
                     | _ -> ())

                    answer true "noted", "application/json"
                elif posted && path = "/trial/skip" then
                    trial.Skip()
                    answer true "skipped", "application/json"
                elif posted && path = "/trial/cancel" then
                    trial.Cancel()
                    answer true "cancelled", "application/json"
                elif posted && path = "/quit" then
                    quitHandler ()
                    answer true "stopping", "application/json"
                elif posted && path = "/reference/capture" then
                    reference.RequestCapture "asked on the live view"
                    answer true "the next window becomes the reference", "application/json"
                elif posted && path = "/calibrate/save" then
                    (match saveCalibration () with
                     | Ok backup -> answer true backup
                     | Error message -> answer false message),
                    "application/json"
                else
                    [||], ""

            if contentType = "" then
                context.Response.StatusCode <- 404
            else
                context.Response.ContentType <- contentType
                context.Response.Headers["Cache-Control"] <- "no-store"
                context.Response.ContentLength64 <- int64 body.Length
                context.Response.OutputStream.Write(body, 0, body.Length)

            context.Response.Close()
        with _ ->
            try
                context.Response.Abort()
            with _ ->
                ()

    /// The latest scan, from the pipeline thread. Cheap: one reference swap.
    member _.Publish(f: ViewFrame) = lock gate (fun () -> frame <- Some f)

    /// Called on POST /quit (local only): the program stops the way Ctrl+C stops it, so the
    /// lidar gets its stop command and the motor comes to rest. A killed process leaves it spinning.
    member _.OnQuit with set (handler: unit -> unit) = quitHandler <- handler

    /// The latest alignment verdicts, one per surface
    member _.PublishAlignment(reports: AlignmentReport list) = lock gate (fun () -> alignment <- reports)

    /// The latest "has the sensor moved" verdict
    member _.PublishReference(report: ReferenceReport) = lock gate (fun () -> referenceReport <- Some report)

    member _.Start() =
        listener.Prefixes.Add $"http://localhost:{port}/"
        listener.Start()

        let worker =
            Thread(
                (fun () ->
                    while not stopping do
                        try
                            serve (listener.GetContext())
                        with _ ->
                            if not stopping then Thread.Sleep 50),
                IsBackground = true,
                Name = "lidar-view"
            )

        worker.Start()
        Log.info $"live view on http://localhost:{port}/"

    interface IDisposable with
        member _.Dispose() =
            stopping <- true

            try
                listener.Close()
            with _ ->
                ()
