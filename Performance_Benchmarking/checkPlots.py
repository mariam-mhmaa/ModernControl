from pathlib import Path
from PIL import Image,ImageOps
import subprocess,sys
from pypdf import PdfReader
o=Path("Evidence/Verification")
pages=sorted(Path("Figures/PDF").glob("*.pdf"))
for j in range(0,len(pages),4):
 sheet=Image.new("RGB",(1440,1160),"#d5dce2")
 for k,p in enumerate(pages[j:j+4]):
  assert len(PdfReader(str(p)).pages)==1
  dst=o/"pdf_preview"
  subprocess.run([sys.argv[1],"-singlefile","-scale-to","710","-png",str(p),str(dst)],check=True)
  im=Image.open(dst.with_suffix(".png")).convert("RGB")
  sheet.paste(im,((k%2)*720,580*(k//2)))
  q=Image.open(Path('Figures/PNG')/(p.stem+'.png'))
  print(p.stem, q.size,q.info.get("dpi"))
  assert Path('Figures/FIG',p.stem+'.fig').stat().st_size>10000
 sheet.save(o/('overview%d.png'%j))

