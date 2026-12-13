from pathlib import Path
import json,subprocess,sys,zipfile,xml.etree.ElementTree as ET
from PIL import Image
v=Path('Evidence/Verification');opts=json.loads((v/'options.json').read_text())
f=Path('outputs/Furuta_20261213/Benchmark.xlsx')
for cmd,args in [('set_default_font',['--middle']+opts['fmt']),('check_style',['--middle']+opts['fmt']+opts['check']),('check_formulas',['--direct-link','Summary!B7:I10']),('check_worksheet_order',[])]:
 p=subprocess.run([sys.executable,'-c',"import os,runpy,sys;sys.argv=sys.argv[1:];sys.path.insert(0,os.path.dirname(sys.argv[0]));os.fchmod=getattr(os,'fchmod',lambda *_:None);runpy.run_path(sys.argv[0],run_name='__main__')",sys.argv[1]+'/container_tools/'+cmd+'.py',str(f)]+args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 (v/(cmd+'.log')).write_bytes(p.stdout);print(cmd,p.returncode,p.stdout[:600])
imgs=['Summary']+[t[0] for t in json.loads((v/'bookdata.json').read_text())]
sheet=Image.new('RGB',(1460,1510),'#dce3e9')
for i,name in enumerate(imgs):
 im=Image.open(v/(name+'.png')).convert('RGB');im.thumbnail((725,244));sheet.paste(im,(730*(i%2),250*(i//2)))
sheet.save(v/'workbook.png')
with zipfile.ZipFile(f) as z:
 for j in range(12):
  el=ET.fromstring(z.read('xl/worksheets/sheet%d.xml'%(j+1)))
  assert not el.findall('.//{*}c[@t="e"]')
  if j==0:print('linked summary',len(el.findall('.//{*}f')))
  if j==6:print('frozen panes', [e.attrib for e in el.iter() if e.tag.endswith('}pane')])

