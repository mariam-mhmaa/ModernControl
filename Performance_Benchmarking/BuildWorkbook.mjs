import {SpreadsheetFile,Workbook} from '@oai/artifact-tool';
import fs from 'node:fs/promises';
const tabs=JSON.parse(await fs.readFile('Evidence/Verification/bookdata.json','utf8')), wb=Workbook.create(), base='Evidence/Verification/';
const sheets={},fmt=[],check=[],dir='outputs/Furuta_20261213/';
for(const n of ['Summary',...tabs.map(t=>t[0])]) sheets[n]=wb.worksheets.add(n);
const col=i=>i>26?col(Math.floor((i-1)/26))+String.fromCharCode(65+(i-1)%26):String.fromCharCode(64+i);
const ref=(n,key,i)=>{let j=tabs.find(t=>t[0]===n)[3].indexOf(key);if(j<0)throw Error(key);return '='+n+'!'+col(j+2)+(i+7)};
const font={name:"Helvetica Neue",size:10,color:"#233B50"};
function setup(s,title,note,heads,n){
 let end=col(heads.length+1),last=n+6,r=q=>s.getRange(q);s.showGridLines=false;
 let body=r("B2:"+end+last);body.format.font=font;body.format.verticalAlignment="center";r("A1:A"+last).format.columnWidth=2.83203125;
 r("B2").values=[[title]];r("B3").values=[[s.name]];r("B5").values=[[note]];
 r("B5").format.font={...font,italic:true};let tr=r('B2:'+end+2);
 tr.format.font={...font,bold:true,size:14};tr.format.rowHeight=21;tr.format.borders={bottom:{style:"thin",color:"#ACC3D2"}};
 let hdr=r("B6:"+end+"6");hdr.values=[heads];hdr.format.fill="#F2F2F2";hdr.format.font={...font,bold:true};hdr.format.horizontalAlignment="center";r('B6:'+end+last).format.rowHeight=14;
 r('C7:'+end+last).format.horizontalAlignment='right';
 if(s.name!=='Summary'){s.freezePanes.freezeRows(6);s.freezePanes.freezeColumns(3)}
 let role=['Summary','Repeats'].includes(s.name)?'--print-output':'--print-input';fmt.push(role,s.name);check.push('--title',s.name+'!B2:'+end+'2','--gutter',s.name+'!A','--neutral-header',s.name+'!B6:'+end+'6');
}
const long={IAE_rad_s:'IAE (rad s)',ISE_rad2_s:'ISE (rad² s)',ITAE_rad_s2:'ITAE (rad s²)',Torque_Nm:'Pulse (N m)',Damping_Nms:'Arm damping (N m s/rad)',PeakU:'Peak |u|',RmsU:'RMS u',Passed:'Passed',StopCause:'Stop cause',Reentries:'Pulse retries',FullClip_s:'Full clip (s)',ArmAfter_deg:'Post-pulse arm (deg)',MarginAfter_deg:'Margin (deg)',Arm10to20_deg:'Arm peak (deg)',ArmCaptureRate_rad_s:'Capture arm rate (rad/s)',Run:'Run ID',SampleSD:'Sample SD',MaxTraceDelta:'Max trace difference'};
function label(x){return long[x]??x.replace('ChangePct_','Change % ').replace('_rad_s',' (rad/s)').replace('_kgm2',' (kg m²)').replace('_Nms',' (N m s/rad)').replace(/_(deg|kg|s|V|J|pct)$/,(a,v)=>' ('+(v=='pct'?'%':v)+')').replace(/([a-z])([A-Z])/g,'$1 $2')}
for(const [n,title,note,keys,rows] of tabs){
 let s=sheets[n],heads=keys.map(label);setup(s,title,note,heads,rows.length);
 let data=rows.map(row=>row.map(v=>v===null?'n.a.':v));s.getRangeByIndexes(6,1,rows.length,keys.length).values=data;
 keys.forEach((f,i)=>{
  const range=s.getRangeByIndexes(6,i+1,rows.length,1),nums=rows.map(r=>r[i]).filter(x=>typeof x==='number'),w=Math.max(15,i===0?24:0,heads[i].length*1.26+3,...data.map(r=>typeof r[i]==='string'?r[i].length*1.16+4:0));
  range.format.columnWidth=w;
  if(nums.length){let form=nums.every(Number.isInteger)?'0':/kgm2|_J|Damping|rad2|ITAE|Mean_deg/.test(f)||n==='Repeats'?'0.000000E+00':/Torque|Mass|RMS|_rad_s/.test(f)?'0.00000':'0.0000';range.setNumberFormat(form)}
  if(f==='Passed')range.conditionalFormats.add('cellIs',{operator:'equal',formula:0,format:{fill:'#FCE4DA',font:{bold:true,color:'#953921'}}});
 });
}
const s=sheets.Summary,heads=['Controller','Settling (s)','RMS (deg)','Peak (deg)','Recovery (s)','RMS (V)','0.0035 N m','0.004 N m'];
setup(s,'Furuta controller comparison','Nominal settling and residual RMS. Peak, recovery and RMS voltage use the standard pulse. Final columns show strong-pulse outcomes.',heads,4);
s.getRange("B6:I20").format.columnWidth=17;s.getRange('B6:B20').format.columnWidth=23;
s.getRange('B7:I10').formulas=[0,1,2,3].map(i=>[ref('Balance','Controller',i),ref('Balance','Settling_s',i),ref('Balance','PendRMS_deg',i),ref('Pulse','Peak_deg',i),ref('Pulse','Recovery_s',i),ref('Effort','RMS_V',i+8),ref('Strong','Event',i),ref('Strong','Event',i+4)]);
s.getRange('C7:G10').setNumberFormat('0.0000');s.getRange('H7:I10').conditionalFormats.add('containsText',{text:'SAFE_STOP',format:{fill:'#FCE4DA',font:{bold:true,color:'#953921'}}});
const notes=['PP denotes pole placement. Re-swing means that the controller recaptured upright. SAFE_STOP means that the arm tripped the guard.','Settling and recovery require the pendulum to stay within one degree. Recovery starts at the end of the 100 ms pulse.','Simulation outputs use 5 ms controller samples. A value of 1 means true and 0 means false. n.a. indicates an undefined or inapplicable result.','The Runs sheet contains 64 tests. The independent final check of the zero-disturbance default is excluded.'];
s.getRange('B12:B15').values=notes.map(v=>[v]);s.getRange('B12:I15').format.font=font;s.getRange('B12:I15').format.rowHeight=14;
const input=sheets.Balance.getRange('I7'),old=input.values;input.values=[[.777]];wb.recalculate();if(s.getRange('C7').values[0][0]!==.777)throw Error('link check');input.values=old;wb.recalculate();
console.log((await wb.inspect({kind:'table',range:'Summary!B6:I10',include:'values,formulas',maxChars:900})).ndjson)
console.log((await wb.inspect({kind:'match',searchTerm:'#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!|#NULL!',options:{useRegex:true,maxResults:5},maxChars:300})).ndjson);
for(let n of Object.keys(sheets)){
 let img=await wb.render({sheetName:n,range:n==='Summary'?'A1:I16':'A1:I10',format:'png',scale:1});await fs.writeFile(base+n+'.png',new Uint8Array(await img.arrayBuffer()))
}
await fs.mkdir(dir,{recursive:true});await (await SpreadsheetFile.exportXlsx(wb)).save(dir+'Benchmark.xlsx');
await fs.writeFile(base+'options.json',JSON.stringify({fmt,check}));
