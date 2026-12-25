from pathlib import Path
import subprocess,csv,tempfile
exe=Path(tempfile.gettempdir())/'kepler_gate.exe'
labels={'safe_ambient':1,'drone':2,'water':3}
for split in ('val','test'):
 files=sorted(Path('E:/deppcraft/GlassBreakDetection/Models/conv2d-small-subavg-winner/predictions/sessions').glob('*_'+split+'/**/*.tf.cm'))
 assert len(files)==4
 for f in files:
  with f.open() as fp:
   data=''.join(f"{round(1000*float(r['Start']))} {labels[r['Predicted']]}\n" for r in csv.DictReader(fp))
  name=f.parents[1].name
  result=subprocess.run([exe],input=data,text=True,capture_output=True,check=True).stdout.strip()
  print(name,result or 'quiet')
  assert result==('' if name.startswith('safe') else '1000 '+str(labels[name.split('_')[0]]))
